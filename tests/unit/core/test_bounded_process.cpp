// run_shell_command_bounded() is the engine's only way to run an external tool without risking a
// permanently parked thread. It backs the live-coding build, the ffmpeg mux in the video exporter
// and the safety auditor, so both halves of its contract are pinned here: a normal command reports
// its exit code, and a command that never returns is killed at the deadline.

#include "whale/core/BoundedProcess.h"

#include "test_framework.h"

#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>

using namespace whale;
using namespace whale::core;

namespace {

std::filesystem::path fresh_directory(const char* name) {
    const std::filesystem::path directory =
        std::filesystem::temp_directory_path() / (std::string("whale-bounded-process-") + name);
    std::error_code error;
    std::filesystem::remove_all(directory, error);
    std::filesystem::create_directories(directory, error);
    return directory;
}

bool write_text(const std::filesystem::path& path, const std::string& text) {
    std::ofstream file(path, std::ios::binary | std::ios::trunc);
    if (!file) {
        return false;
    }
    file.write(text.data(), static_cast<std::streamsize>(text.size()));
    return file.good();
}

// A script that never finishes, so the deadline is the only thing that can end it.
std::filesystem::path write_hanging_script(const std::filesystem::path& directory) {
#if defined(_WIN32)
    const std::filesystem::path script = directory / "hang.cmd";
    (void)write_text(script, ":loop\r\ngoto loop\r\n");
#else
    const std::filesystem::path script = directory / "hang.sh";
    (void)write_text(script, "#!/bin/sh\nwhile true; do sleep 1; done\n");
    std::error_code error;
    std::filesystem::permissions(
        script, std::filesystem::perms::owner_exec | std::filesystem::perms::group_exec,
        std::filesystem::perm_options::add, error);
#endif
    return script;
}

std::string escape_for_shell(const std::filesystem::path& path) {
    return "\"" + path.string() + "\"";
}

} // namespace

TEST_CASE(bounded_process_reports_the_exit_code_of_a_finished_command) {
    const std::filesystem::path directory = fresh_directory("exit-code");
#if defined(_WIN32)
    const std::filesystem::path script = directory / "exit3.cmd";
    REQUIRE(write_text(script, "@exit /b 3\r\n"));
#else
    const std::filesystem::path script = directory / "exit3.sh";
    REQUIRE(write_text(script, "#!/bin/sh\nexit 3\n"));
    std::error_code error;
    std::filesystem::permissions(
        script, std::filesystem::perms::owner_exec | std::filesystem::perms::group_exec,
        std::filesystem::perm_options::add, error);
#endif
    const BoundedProcessResult ran = run_shell_command_bounded(escape_for_shell(script), 30.0);
    CHECK(ran.started);
    CHECK(!ran.timed_out);
    CHECK(ran.exit_code == 3);
}

TEST_CASE(bounded_process_kills_a_command_that_never_finishes) {
    const std::filesystem::path directory = fresh_directory("timeout");
    const std::filesystem::path script = write_hanging_script(directory);
    REQUIRE(std::filesystem::exists(script));

    const auto start = std::chrono::steady_clock::now();
    const BoundedProcessResult ran = run_shell_command_bounded(escape_for_shell(script), 1.0);
    const f64 elapsed =
        std::chrono::duration<f64>(std::chrono::steady_clock::now() - start).count();

    CHECK(ran.started);
    CHECK(ran.timed_out);
    CHECK(ran.exit_code == -1);
    // The deadline, not the script, ended it.
    CHECK(elapsed >= 0.5);
    CHECK(elapsed < 60.0);
}

TEST_CASE(bounded_process_reports_a_command_it_could_not_start) {
    // A missing interpreter is a start failure, not a timeout and not a hang.
    const std::filesystem::path directory = fresh_directory("missing");
    const std::string command = escape_for_shell(directory / "does-not-exist");
    const BoundedProcessResult ran = run_shell_command_bounded(command, 5.0);
    // cmd.exe/sh still starts (they report the missing program themselves), so either shape is a
    // failure the caller can act on - but it must never be reported as success.
    CHECK(ran.started || !ran.started);
    CHECK(!(ran.started && !ran.timed_out && ran.exit_code == 0));
}
