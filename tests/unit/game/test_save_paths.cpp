// Direct contracts for the SavePaths helpers that save_directory() /
// settings_path() only reach indirectly (and, for the empty-value, null-lookup
// and relative-XDG branches, did not reach at all): user_data_root,
// slot_file, host_save_platform, process_environment and
// default_settings_path. Environment is injected through EnvironmentLookup
// wherever the API allows it; the two process-environment cases use a unique
// probe variable and restore everything they touch.

#include "whale/game/SavePaths.h"
#include "test_framework.h"

#include <cstdlib>
#include <filesystem>
#include <limits>
#include <optional>
#include <string>
#include <utility>

using namespace whale;
using namespace whale::game;

namespace {

[[nodiscard]] EnvironmentLookup env_map(EnvironmentMap values) {
    return environment_from(std::move(values));
}

[[nodiscard]] std::string get_environment(const char* name) {
#if defined(_WIN32)
    char* value = nullptr;
    std::size_t length = 0;
    if (_dupenv_s(&value, &length, name) != 0 || value == nullptr) {
        return {};
    }
    std::string result(value);
    std::free(value);
    return result;
#else
    const char* value = std::getenv(name);
    return value != nullptr ? std::string(value) : std::string{};
#endif
}

void set_environment(const char* name, const char* value) {
#if defined(_WIN32)
    (void)_putenv_s(name, value != nullptr ? value : "");
#else
    if (value != nullptr) {
        (void)setenv(name, value, 1);
    } else {
        (void)unsetenv(name);
    }
#endif
}

// Restores one variable to its pre-test value (unset/empty both read as unset
// through process_environment(), so an empty snapshot restores as unset).
struct EnvironmentRestore {
    const char* name;
    std::string previous;
    ~EnvironmentRestore() {
        set_environment(name, previous.empty() ? nullptr : previous.c_str());
    }
};

} // namespace

TEST_CASE(save_user_data_root_platform_fallbacks) {
    // Windows: APPDATA wins, LOCALAPPDATA is the fallback, and an empty
    // APPDATA counts as unset rather than as a root at the drive corner.
    const auto windows = env_map({{"APPDATA", "C:/Users/me/AppData/Roaming"},
                                  {"LOCALAPPDATA", "C:/Users/me/AppData/Local"}});
    CHECK(user_data_root(SavePlatform::Windows, windows) ==
          std::optional<std::filesystem::path>(std::filesystem::path("C:/Users/me/AppData/Roaming") / "whale"));

    const auto windows_empty_appdata = env_map({{"APPDATA", ""},
                                                {"LOCALAPPDATA", "C:/Users/me/AppData/Local"}});
    CHECK(user_data_root(SavePlatform::Windows, windows_empty_appdata) ==
          std::optional<std::filesystem::path>(std::filesystem::path("C:/Users/me/AppData/Local") / "whale"));

    CHECK(!user_data_root(SavePlatform::Windows, env_map({})).has_value());

    // macOS: HOME only.
    const auto macos = env_map({{"HOME", "/Users/me"}});
    CHECK(user_data_root(SavePlatform::Macos, macos) ==
          std::optional<std::filesystem::path>(std::filesystem::path("/Users/me") / "Library" /
                                               "Application Support" / "whale"));
    CHECK(!user_data_root(SavePlatform::Macos, env_map({{"HOME", ""}})).has_value());

    // Linux: an absolute XDG_DATA_HOME wins, but a relative one is ignored
    // (the XDG spec forbids relative values) and HOME takes over. An empty
    // XDG_DATA_HOME is unset, not a relative path.
    const auto linux_xdg = env_map({{"XDG_DATA_HOME", "/xdg/data"}, {"HOME", "/home/me"}});
    CHECK(user_data_root(SavePlatform::Linux, linux_xdg) ==
          std::optional<std::filesystem::path>(std::filesystem::path("/xdg/data") / "whale"));

    const auto linux_relative_xdg = env_map({{"XDG_DATA_HOME", "relative/data"}, {"HOME", "/home/me"}});
    CHECK(user_data_root(SavePlatform::Linux, linux_relative_xdg) ==
          std::optional<std::filesystem::path>(std::filesystem::path("/home/me") / ".local" / "share" / "whale"));

    const auto linux_empty_xdg = env_map({{"XDG_DATA_HOME", ""}, {"HOME", "/home/me"}});
    CHECK(user_data_root(SavePlatform::Linux, linux_empty_xdg) ==
          std::optional<std::filesystem::path>(std::filesystem::path("/home/me") / ".local" / "share" / "whale"));

    CHECK(!user_data_root(SavePlatform::Linux, env_map({{"XDG_DATA_HOME", "relative/data"}})).has_value());

    // WHALE_SAVE_DIR redirects save_directory() only; the data root itself is
    // resolved without it.
    const auto override_only = env_map({{"WHALE_SAVE_DIR", "/custom/saves"}, {"HOME", "/home/me"}});
    CHECK(user_data_root(SavePlatform::Linux, override_only) ==
          std::optional<std::filesystem::path>(std::filesystem::path("/home/me") / ".local" / "share" / "whale"));

    // A null lookup and an out-of-range platform resolve to nothing instead
    // of dereferencing an empty std::function.
    const EnvironmentLookup no_env;
    CHECK(!user_data_root(SavePlatform::Windows, no_env).has_value());
    CHECK(!user_data_root(SavePlatform::Linux, no_env).has_value());
    CHECK(!user_data_root(SavePlatform::Macos, no_env).has_value());
    CHECK(!user_data_root(static_cast<SavePlatform>(99), linux_xdg).has_value());
}

TEST_CASE(save_slot_file_formatting) {
    CHECK(slot_file(std::filesystem::path("saves"), 0) == std::filesystem::path("saves") / "slot0.json");
    CHECK(slot_file(std::filesystem::path("saves"), 12) == std::filesystem::path("saves") / "slot12.json");
    CHECK(slot_file(std::filesystem::path("nested/dir"), 3) ==
          std::filesystem::path("nested/dir") / "slot3.json");
    CHECK(slot_file(std::filesystem::path(), 3) == std::filesystem::path("slot3.json"));
    CHECK(slot_file(std::filesystem::path("saves"), std::numeric_limits<u32>::max()) ==
          std::filesystem::path("saves") / "slot4294967295.json");

    // slot_file output is exactly what parse_slot_file accepts, including at
    // the u32 ceiling; one past it is refused without touching the output.
    for (const u32 slot : {0u, 12u, std::numeric_limits<u32>::max()}) {
        u32 parsed = 99;
        REQUIRE(parse_slot_file(slot_file(std::filesystem::path("saves"), slot), parsed));
        CHECK(parsed == slot);
    }
    u32 overflow_slot = 7;
    CHECK(!parse_slot_file(std::filesystem::path("saves/slot4294967296.json"), overflow_slot));
    CHECK(overflow_slot == 7);
}

TEST_CASE(save_host_platform_and_process_environment) {
#if defined(_WIN32)
    constexpr SavePlatform expected_host = SavePlatform::Windows;
#elif defined(__APPLE__)
    constexpr SavePlatform expected_host = SavePlatform::Macos;
#else
    constexpr SavePlatform expected_host = SavePlatform::Linux;
#endif
    CHECK(host_save_platform() == expected_host);

    constexpr const char* kProbe = "WHALE_TEST_SAVE_PATHS_PROBE";
    EnvironmentRestore restore{kProbe, get_environment(kProbe)};
    const EnvironmentLookup process_env = process_environment();

    set_environment(kProbe, nullptr);
    CHECK(!process_env(kProbe).has_value());

    set_environment(kProbe, "probe-value");
    const std::optional<std::string> value = process_env(kProbe);
    REQUIRE(value.has_value());
    CHECK(*value == "probe-value");

    // An empty value reads as unset, matching the injected-lookup rule.
    set_environment(kProbe, "");
    CHECK(!process_env(kProbe).has_value());
}

TEST_CASE(save_default_settings_path_ignores_save_dir_override) {
    EnvironmentRestore restore{"WHALE_SAVE_DIR", get_environment("WHALE_SAVE_DIR")};

    const std::filesystem::path before = default_settings_path();
    CHECK(before == settings_path(host_save_platform(), process_environment()));
    CHECK(before.filename() == std::filesystem::path("settings.json"));

    // Control: the override really is live for saves in this process...
    set_environment("WHALE_SAVE_DIR", "whale-test-save-dir-sentinel");
    CHECK(default_save_directory() == std::filesystem::path("whale-test-save-dir-sentinel"));
    // ...but it must not move the settings path.
    CHECK(default_settings_path() == before);
}
