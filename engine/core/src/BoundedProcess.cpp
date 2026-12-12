#include "whale/core/BoundedProcess.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <thread>
#include <vector>

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <csignal>
#include <sys/wait.h>
#include <unistd.h>
#endif

namespace whale::core {
namespace {

constexpr f64 kDefaultTimeoutSeconds = 600.0;
#if defined(_WIN32)
// A kill can leave the child in the middle of a syscall; give the handle a moment to settle
// before closing it. Only the Windows branch reads this - the POSIX branch reaps through
// waitpid - so it is guarded to match, and an unguarded copy is an unused constant under
// -Werror on clang.
constexpr u32 kKillReapMilliseconds = 5000u;
#endif

[[nodiscard]] f64 normalise_timeout(f64 timeout_seconds) {
    return (std::isfinite(timeout_seconds) && timeout_seconds > 0.0) ? timeout_seconds
                                                                    : kDefaultTimeoutSeconds;
}

#if !defined(_WIN32)
// Only the POSIX branch needs a waitpid status decoded; CreateProcessA hands back the exit code.
[[nodiscard]] int decode_wait_status(int status) {
    if (status == -1) {
        return -1;
    }
    if (WIFEXITED(status)) {
        return WEXITSTATUS(status);
    }
    return status == 0 ? 0 : -1;
}
#endif

} // namespace

BoundedProcessResult run_shell_command_bounded(const std::string& command,
                                              f64 timeout_seconds) {
    const f64 budget = normalise_timeout(timeout_seconds);
    BoundedProcessResult result;
#if defined(_WIN32)
    // std::system hands the line to cmd.exe /c, which strips the outermost pair of quotes; do the
    // same here so a quoted executable path survives the shell.
    const std::string line = "cmd.exe /c \"" + command + "\"";
    std::vector<char> mutable_line(line.begin(), line.end());
    mutable_line.push_back('\0');
    STARTUPINFOA startup{};
    startup.cb = sizeof(startup);
    PROCESS_INFORMATION process{};
    if (CreateProcessA(nullptr, mutable_line.data(), nullptr, nullptr, FALSE, CREATE_NO_WINDOW,
                       nullptr, nullptr, &startup, &process) == 0) {
        return result;
    }
    result.started = true;
    CloseHandle(process.hThread);
    const DWORD milliseconds = static_cast<DWORD>(std::min(budget * 1000.0, 86'400'000.0));
    if (WaitForSingleObject(process.hProcess, milliseconds) == WAIT_TIMEOUT) {
        TerminateProcess(process.hProcess, 1u);
        WaitForSingleObject(process.hProcess, kKillReapMilliseconds);
        CloseHandle(process.hProcess);
        result.timed_out = true;
        return result;
    }
    DWORD code = 0;
    if (GetExitCodeProcess(process.hProcess, &code) != 0) {
        result.exit_code = static_cast<int>(code);
    }
    CloseHandle(process.hProcess);
    return result;
#else
    const pid_t pid = fork();
    if (pid < 0) {
        return result;
    }
    if (pid == 0) {
        execl("/bin/sh", "sh", "-c", command.c_str(), static_cast<char*>(nullptr));
        _exit(127);
    }
    result.started = true;
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(static_cast<i64>(budget * 1000.0));
    int status = 0;
    for (;;) {
        const pid_t done = waitpid(pid, &status, WNOHANG);
        if (done == pid) {
            result.exit_code = decode_wait_status(status);
            return result;
        }
        if (done < 0) {
            return result;
        }
        if (std::chrono::steady_clock::now() >= deadline) {
            kill(pid, SIGKILL);
            waitpid(pid, &status, 0);
            result.timed_out = true;
            return result;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
#endif
}

} // namespace whale::core
