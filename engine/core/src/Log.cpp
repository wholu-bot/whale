#include "whale/core/Log.h"

#include <array>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <mutex>
#include <string>
#include <vector>

#if defined(_WIN32)
#define NOMINMAX
#include <windows.h>
#include <io.h>
#include <stdio.h>
#else
#include <unistd.h>
#endif

namespace whale {
namespace {

constexpr u32 kRecentCapacity = kLogRecentDefaultCapacity;

std::mutex g_log_mutex;
std::mutex g_sink_mutex;
std::string g_application_name = "whale";
std::atomic<LogLevel> g_minimum_level{LogLevel::Info};
bool g_color_enabled = false;

// Rotating file sink state. Guarded by g_log_mutex.
std::FILE* g_log_file = nullptr;
std::string g_log_path;
u64 g_log_max_bytes = 5u * 1024u * 1024u;
u32 g_log_max_files = 2;
u64 g_log_file_size = 0;

// Bounded ring of recent lines. Guarded by g_log_mutex.
std::array<std::array<char, kLogRecentLineCapacity>, kRecentCapacity> g_recent_lines{};
u32 g_recent_count = 0;
u32 g_recent_next = 0;

struct SinkEntry {
    LogSink sink = nullptr;
    void* user = nullptr;
};
std::vector<SinkEntry> g_sinks;

[[nodiscard]] const char* level_name(LogLevel level) noexcept {
    switch (level) {
    case LogLevel::Trace: return "trace";
    case LogLevel::Debug: return "debug";
    case LogLevel::Info: return "info";
    case LogLevel::Warn: return "warn";
    case LogLevel::Error: return "error";
    case LogLevel::Fatal: return "fatal";
    case LogLevel::Off: return "off";
    }
    return "unknown";
}

[[nodiscard]] const char* level_color(LogLevel level) noexcept {
    switch (level) {
    case LogLevel::Trace: return "\x1b[90m";
    case LogLevel::Debug: return "\x1b[36m";
    case LogLevel::Info: return "\x1b[32m";
    case LogLevel::Warn: return "\x1b[33m";
    case LogLevel::Error: return "\x1b[31m";
    case LogLevel::Fatal: return "\x1b[1;31m";
    case LogLevel::Off: return "";
    }
    return "";
}

[[nodiscard]] bool stdout_is_terminal() noexcept {
#if defined(_WIN32)
    return _isatty(_fileno(stdout)) != 0;
#else
    return isatty(fileno(stdout)) != 0;
#endif
}

[[nodiscard]] std::string timestamp() {
    const auto now = std::chrono::system_clock::now();
    const std::time_t seconds = std::chrono::system_clock::to_time_t(now);
    const auto milliseconds =
        std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()) % 1000;

    std::tm local{};
#if defined(_WIN32)
    localtime_s(&local, &seconds);
#else
    localtime_r(&seconds, &local);
#endif

    std::array<char, 32> date{};
    std::strftime(date.data(), date.size(), "%Y-%m-%d %H:%M:%S", &local);
    return std::format("{}.{:03}",
                       std::string_view(date.data()),
                       static_cast<int>(milliseconds.count()));
}

void append_recent_line_locked(std::string_view line) noexcept {
    while (!line.empty() && (line.back() == '\n' || line.back() == '\r')) {
        line.remove_suffix(1);
    }

    std::array<char, kLogRecentLineCapacity>& slot = g_recent_lines[g_recent_next];
    slot.fill('\0');
    const usize length = line.size() < (kLogRecentLineCapacity - 1)
                             ? line.size()
                             : (kLogRecentLineCapacity - 1);
    if (length > 0) {
        std::memcpy(slot.data(), line.data(), length);
    }

    g_recent_next = (g_recent_next + 1) % kRecentCapacity;
    if (g_recent_count < kRecentCapacity) {
        ++g_recent_count;
    }
}

[[nodiscard]] std::string backup_path(const std::string& path, u32 index) {
    return std::format("{}.{}", path, index);
}

void close_file_locked() noexcept {
    if (g_log_file != nullptr) {
        std::fclose(g_log_file);
        g_log_file = nullptr;
    }
    g_log_path.clear();
    g_log_file_size = 0;
}

[[nodiscard]] std::FILE* open_append_file(const std::string& path) noexcept {
#if defined(_WIN32)
    std::FILE* file = nullptr;
    if (fopen_s(&file, path.c_str(), "ab") != 0) {
        return nullptr;
    }
    return file;
#else
    return std::fopen(path.c_str(), "ab");
#endif
}

// Full-width (64-bit) file-position helpers. The C runtime's fseek/ftell use a
// 32-bit long on Windows and fail or wrap for files past 2 GiB; use the large-file
// variants there so the tracked size never narrows to int/long.
//

// here. Preserve the full-width
// POSIX lseek return value instead of truncating it to int.
[[nodiscard]] bool seek_file_to_end(std::FILE* file) noexcept {
#if defined(_WIN32)
    return _fseeki64(file, 0, SEEK_END) == 0;
#else
    return fseeko(file, 0, SEEK_END) == 0;
#endif
}

[[nodiscard]] u64 current_log_position_bytes(std::FILE* file) noexcept {
    if (file == nullptr) {
        return 0;
    }
#if defined(_WIN32)
    const auto position = _ftelli64(file);
#else
    const auto position = ftello(file);
#endif
    return position > 0 ? static_cast<u64>(position) : 0;
}

void open_active_file_locked() noexcept {
    g_log_file = open_append_file(g_log_path);
    if (g_log_file == nullptr) {
        return;
    }
    if (seek_file_to_end(g_log_file)) {
        g_log_file_size = current_log_position_bytes(g_log_file);
    } else {
        g_log_file_size = 0;
    }
}

void rotate_file_locked() {
    if (g_log_file != nullptr) {
        std::fclose(g_log_file);
        g_log_file = nullptr;
    }

    if (g_log_max_files <= 1) {
        std::remove(g_log_path.c_str());
        g_log_file_size = 0;
        open_active_file_locked();
        return;
    }

    std::remove(backup_path(g_log_path, g_log_max_files - 1).c_str());
    for (u32 index = g_log_max_files - 1; index > 1; --index) {
        const std::string from = backup_path(g_log_path, index - 1);
        const std::string to = backup_path(g_log_path, index);
        std::remove(to.c_str());
        std::rename(from.c_str(), to.c_str());
    }
    const std::string first_backup = backup_path(g_log_path, 1);
    std::remove(first_backup.c_str());
    std::rename(g_log_path.c_str(), first_backup.c_str());

    g_log_file_size = 0;
    open_active_file_locked();
}

} // namespace

void log_init(std::string_view application_name, LogLevel minimum_level) {
    std::lock_guard lock(g_log_mutex);
    g_application_name = std::string(application_name);
    g_minimum_level.store(minimum_level, std::memory_order_relaxed);
    g_color_enabled = stdout_is_terminal();
}

void log_shutdown() {
    std::lock_guard lock(g_log_mutex);
    g_color_enabled = false;
    close_file_locked();
}

void log_set_level(LogLevel level) noexcept {
    g_minimum_level.store(level, std::memory_order_relaxed);
}

LogLevel log_level() noexcept {
    return g_minimum_level.load(std::memory_order_relaxed);
}

void log_add_sink(LogSink sink, void* user) {
    if (sink == nullptr) {
        return;
    }
    std::lock_guard lock(g_sink_mutex);
    g_sinks.push_back({sink, user});
}

void log_remove_sink(LogSink sink) {
    std::lock_guard lock(g_sink_mutex);
    for (auto it = g_sinks.begin(); it != g_sinks.end(); ++it) {
        if (it->sink == sink) {
            g_sinks.erase(it);
            return;
        }
    }
}

bool log_open_file(const LogFileOptions& options) {
    if (options.path.empty()) {
        return false;
    }

    std::lock_guard lock(g_log_mutex);
    close_file_locked();

    g_log_path = std::string(options.path);
    g_log_max_bytes = options.max_bytes == 0 ? 1 : options.max_bytes;
    g_log_max_files = options.max_files == 0 ? 1 : options.max_files;

    open_active_file_locked();
    if (g_log_file == nullptr) {
        g_log_path.clear();
        return false;
    }

    // An existing file that is already at the limit rotates on the first line.
    return true;
}

void log_close_file() {
    std::lock_guard lock(g_log_mutex);
    close_file_locked();
}

void log_flush() noexcept {
    if (!g_log_mutex.try_lock()) {
        return;
    }
    if (g_log_file != nullptr) {
        std::fflush(g_log_file);
    }
    g_log_mutex.unlock();
}

std::string log_file_path() {
    std::lock_guard lock(g_log_mutex);
    return g_log_path;
}

u64 log_probe_file_length_bytes(std::FILE* file) noexcept {
    return seek_file_to_end(file) ? current_log_position_bytes(file) : 0;
}

u64 log_file_tracked_size_bytes() noexcept {
    std::lock_guard lock(g_log_mutex);
    return g_log_file_size;
}

u32 log_copy_recent_lines(LogRecentLine* out, u32 capacity) noexcept {
    if (out == nullptr || capacity == 0) {
        return 0;
    }
    if (!g_log_mutex.try_lock()) {
        return 0;
    }

    const u32 count = g_recent_count < capacity ? g_recent_count : capacity;
    const u32 first = (g_recent_next + kRecentCapacity - count) % kRecentCapacity;
    for (u32 index = 0; index < count; ++index) {
        const u32 source = (first + index) % kRecentCapacity;
        std::memcpy(out[index].data(), g_recent_lines[source].data(), kLogRecentLineCapacity);
    }

    g_log_mutex.unlock();
    return count;
}

std::vector<std::string> log_recent_lines(u32 max_lines) {
    const u32 capacity = max_lines < kRecentCapacity ? max_lines : kRecentCapacity;
    std::vector<LogRecentLine> buffer(capacity);
    const u32 count = log_copy_recent_lines(buffer.data(), capacity);
    std::vector<std::string> lines;
    lines.reserve(count);
    for (u32 index = 0; index < count; ++index) {
        lines.emplace_back(buffer[index].data());
    }
    return lines;
}

void log_reset_recent_lines() {
    std::lock_guard lock(g_log_mutex);
    g_recent_count = 0;
    g_recent_next = 0;
    for (auto& line : g_recent_lines) {
        line.fill('\0');
    }
}

void log_write(LogLevel level, std::string_view category, std::string_view message) {
    if (level < log_level() || level == LogLevel::Off) {
        return;
    }

    {
        std::lock_guard lock(g_log_mutex);

        const std::string line = std::format("[{}] [{}] [{}] [{}] {}\n",
                                             timestamp(),
                                             g_application_name,
                                             level_name(level),
                                             category.empty() ? "general" : category,
                                             message);

        if (g_color_enabled) {
            std::fputs(level_color(level), stdout);
            std::fputs(line.c_str(), stdout);
            std::fputs("\x1b[0m", stdout);
        } else {
            std::fputs(line.c_str(), stdout);
        }
        std::fflush(stdout);

        if (g_log_file != nullptr) {
            const u64 line_size = static_cast<u64>(line.size());
            if (g_log_file_size > 0 && g_log_file_size + line_size > g_log_max_bytes) {
                rotate_file_locked();
            }
            if (g_log_file != nullptr) {
                const usize written = std::fwrite(line.data(), 1, line.size(), g_log_file);
                g_log_file_size += static_cast<u64>(written);
                std::fflush(g_log_file);
            }
        }

        append_recent_line_locked(line);

#if defined(_WIN32)
        OutputDebugStringA(line.c_str());
#endif
    }

    std::vector<SinkEntry> sinks;
    {
        std::lock_guard lock(g_sink_mutex);
        sinks = g_sinks;
    }
    for (const SinkEntry& entry : sinks) {
        if (entry.sink != nullptr) {
            entry.sink(level, category, message, entry.user);
        }
    }
}

} // namespace whale

// ==== Unitconv.cpp (merged into Log) ====


namespace whale::measure {
namespace {

// Per-unit type table, in enum order (engine parity layout).
constexpr std::array<UnitType, static_cast<usize>(Unit::Unspecified)> kUnitTypes = {
    UnitType::Distance, UnitType::Distance, UnitType::Distance, UnitType::Distance,
    UnitType::Distance, UnitType::Distance, UnitType::Distance, UnitType::Distance,
    UnitType::Distance, UnitType::Distance,

    UnitType::Angle, UnitType::Angle,

    UnitType::Speed, UnitType::Speed, UnitType::Speed, UnitType::Speed,

    UnitType::AngularSpeed, UnitType::AngularSpeed,

    UnitType::Acceleration, UnitType::Acceleration,

    UnitType::Temperature, UnitType::Temperature, UnitType::Temperature,

    UnitType::Mass, UnitType::Mass, UnitType::Mass, UnitType::Mass, UnitType::Mass,
    UnitType::Mass, UnitType::Mass, UnitType::Mass,

    UnitType::Density, UnitType::Density, UnitType::Density, UnitType::Density,

    UnitType::Force, UnitType::Force, UnitType::Force, UnitType::Force,

    UnitType::Torque, UnitType::Torque,

    UnitType::Impulse, UnitType::PositionalImpulse, UnitType::PositionalImpulse,

    UnitType::Loudness,

    UnitType::Frequency, UnitType::Frequency, UnitType::Frequency, UnitType::Frequency,
    UnitType::Frequency,

    UnitType::DataSize, UnitType::DataSize, UnitType::DataSize, UnitType::DataSize,
    UnitType::DataSize,

    UnitType::LuminousFlux, UnitType::LuminousIntensity, UnitType::Illuminance,
    UnitType::Luminance, UnitType::Luminance, UnitType::ExposureValue,

    UnitType::Time, UnitType::Time, UnitType::Time, UnitType::Time, UnitType::Time,
    UnitType::Time, UnitType::Time, UnitType::Time, UnitType::Time,

    UnitType::PixelDensity,

    UnitType::Multipliers, UnitType::Multipliers,

    UnitType::Stress, UnitType::Stress, UnitType::Stress, UnitType::Stress,

    UnitType::Area, UnitType::Area, UnitType::Area,
};

constexpr std::array<std::string_view, static_cast<usize>(Unit::Unspecified)> kUnitNames = {
    "Micrometers", "Millimeters", "Centimeters", "Meters", "Kilometers",
    "Inches", "Feet", "Yards", "Miles", "Lightyears",
    "Degrees", "Radians",
    "CentimetersPerSecond", "MetersPerSecond", "KilometersPerHour", "MilesPerHour",
    "DegreesPerSecond", "RadiansPerSecond",
    "CentimetersPerSecondSquared", "MetersPerSecondSquared",
    "Celsius", "Farenheit", "Kelvin",
    "Micrograms", "Milligrams", "Grams", "Kilograms", "MetricTons",
    "Ounces", "Pounds", "Stones",
    "GramsPerCubicCentimeter", "GramsPerCubicMeter",
    "KilogramsPerCubicCentimeter", "KilogramsPerCubicMeter",
    "Newtons", "PoundsForce", "KilogramsForce", "KilogramCentimetersPerSecondSquared",
    "NewtonMeters", "KilogramCentimetersSquaredPerSecondSquared",
    "NewtonSeconds", "KilogramCentimeters", "KilogramMeters",
    "Decibels",
    "Hertz", "Kilohertz", "Megahertz", "Gigahertz", "RevolutionsPerMinute",
    "Bytes", "Kilobytes", "Megabytes", "Gigabytes", "Terabytes",
    "Lumens", "Candela", "Lux", "CandelaPerMeterSquared", "Nits", "EV",
    "Nanoseconds", "Microseconds", "Milliseconds", "Seconds", "Minutes",
    "Hours", "Days", "Months", "Years",
    "ppi",
    "Percent",
    "Times",
    "Pascals", "KiloPascals", "MegaPascals", "GigaPascals",
    "SquareCentimeters", "SquareMeters", "SquareKilometers",
};

constexpr std::array<std::string_view, static_cast<usize>(Unit::Unspecified)> kDisplayStrings = {
    "µm", "mm", "cm", "m", "km",
    "in", "ft", "yd", "mi", "ly",
    "°", "rad",
    "cm/s", "m/s", "km/h", "mi/h",
    "deg/s", "rad/s",
    "cm/s²", "m/s²",
    "°C", "°F", "K",
    "µg", "mg", "g", "kg", "t",
    "oz", "lb", "st",
    "g/cm³", "g/m³", "kg/cm³", "kg/m³",
    "N", "lbf", "kgf", "kgcm/s²",
    "Nm", "kgcm²/s²",
    "Ns", "kgcm", "kgm",
    "dB",
    "Hz", "KHz", "MHz", "GHz", "rpm",
    "B", "KiB", "MiB", "GiB", "TiB",
    "lm", "cd", "lux", "cd/m2", "nt", "EV",
    "ns", "µs", "ms", "s", "min", "hr", "dy", "mth", "yr",
    "ppi",
    "%",
    "x",
    "Pa", "kPa", "MPa", "GPa",
    "cm²", "m²", "km²",
};

constexpr f64 kPi = 3.14159265358979323846;

f64 distance_factor(Unit unit) noexcept {
    switch (unit) {
        case Unit::Micrometers: return 0.000001;
        case Unit::Millimeters: return 0.001;
        case Unit::Centimeters: return 0.01;
        case Unit::Kilometers: return 1000.0;
        case Unit::Lightyears: return 9.4605284e15;
        case Unit::Miles: return 1760.0 * 3.0 * 12.0 / 39.3700787;
        case Unit::Yards: return 3.0 * 12.0 / 39.3700787;
        case Unit::Feet: return 12.0 / 39.3700787;
        case Unit::Inches: return 1.0 / 39.3700787;
        default: return 1.0; // Meters (and anything else)
    }
}

f64 angle_factor(Unit unit) noexcept {
    return unit == Unit::Radians ? 180.0 / kPi : 1.0;
}

f64 speed_factor(Unit unit) noexcept {
    switch (unit) {
        case Unit::CentimetersPerSecond: return 0.036;
        case Unit::MetersPerSecond: return 3.6;
        case Unit::MilesPerHour: return distance_factor(Unit::Miles) / 1000.0;
        default: return 1.0; // km/h
    }
}

f64 angular_speed_factor(Unit unit) noexcept {
    return unit == Unit::RadiansPerSecond ? 180.0 / kPi : 1.0;
}

f64 acceleration_factor(Unit unit) noexcept {
    return unit == Unit::CentimetersPerSecondSquared ? 0.01 : 1.0;
}

f64 mass_factor(Unit unit) noexcept {
    switch (unit) {
        case Unit::Micrograms: return 0.000001;
        case Unit::Milligrams: return 0.001;
        case Unit::Kilograms: return 1000.0;
        case Unit::MetricTons: return 1000000.0;
        case Unit::Stones: return 14.0 * 16.0 * 28.3495;
        case Unit::Pounds: return 16.0 * 28.3495;
        case Unit::Ounces: return 28.3495;
        default: return 1.0; // grams
    }
}

f64 density_factor(Unit unit) noexcept {
    switch (unit) {
        case Unit::GramsPerCubicMeter: return 0.000001;
        case Unit::KilogramsPerCubicCentimeter: return 1000.0;
        case Unit::KilogramsPerCubicMeter: return 0.001;
        default: return 1.0; // g/cm^3
    }
}

f64 force_factor(Unit unit) noexcept {
    switch (unit) {
        case Unit::PoundsForce: return 4.44822162;
        case Unit::KilogramsForce: return 9.80665;
        case Unit::KilogramCentimetersPerSecondSquared: return 0.01;
        default: return 1.0; // Newtons
    }
}

f64 torque_factor(Unit unit) noexcept {
    return unit == Unit::KilogramCentimetersSquaredPerSecondSquared ? 0.0001 : 1.0;
}

f64 positional_impulse_factor(Unit unit) noexcept {
    return unit == Unit::KilogramCentimeters ? 0.01 : 1.0;
}

f64 frequency_factor(Unit unit) noexcept {
    switch (unit) {
        case Unit::Hertz: return 0.001;
        case Unit::Megahertz: return 1000.0;
        case Unit::Gigahertz: return 1000000.0;
        case Unit::RevolutionsPerMinute: return 0.001 / 60.0;
        default: return 1.0; // kHz
    }
}

f64 data_size_factor(Unit unit) noexcept {
    switch (unit) {
        case Unit::Bytes: return 1.0 / (1024.0 * 1024.0);
        case Unit::Kilobytes: return 1.0 / 1024.0;
        case Unit::Gigabytes: return 1024.0;
        case Unit::Terabytes: return 1024.0 * 1024.0;
        default: return 1.0; // MiB
    }
}

f64 time_factor(Unit unit) noexcept {
    switch (unit) {
        case Unit::Months: return (365.242 * 24.0) / 12.0;
        case Unit::Years: return 365.242 * 24.0;
        case Unit::Days: return 24.0;
        case Unit::Nanoseconds: return 1.0 / (1000.0 * 1000.0 * 1000.0 * 60.0 * 60.0);
        case Unit::Microseconds: return 1.0 / (1000.0 * 1000.0 * 60.0 * 60.0);
        case Unit::Milliseconds: return 1.0 / (1000.0 * 60.0 * 60.0);
        case Unit::Seconds: return 1.0 / 3600.0;
        case Unit::Minutes: return 1.0 / 60.0;
        default: return 1.0; // hours
    }
}

f64 multiplier_factor(Unit unit) noexcept {
    return unit == Unit::Percentage ? 0.01 : 1.0;
}

f64 stress_factor(Unit unit) noexcept {
    switch (unit) {
        case Unit::GigaPascals: return 1e9;
        case Unit::MegaPascals: return 1e6;
        case Unit::KiloPascals: return 1000.0;
        default: return 1.0;
    }
}

f64 area_factor(Unit unit) noexcept {
    switch (unit) {
        case Unit::SquareKilometers: return 1000000.0;
        case Unit::SquareCentimeters: return 0.0001;
        default: return 1.0;
    }
}

[[nodiscard]] bool ascii_equal_insensitive(std::string_view a, std::string_view b) noexcept {
    if (a.size() != b.size()) {
        return false;
    }
    for (usize i = 0; i < a.size(); ++i) {
        char ca = a[i];
        char cb = b[i];
        if (ca >= 'A' && ca <= 'Z') {
            ca = static_cast<char>(ca - 'A' + 'a');
        }
        if (cb >= 'A' && cb <= 'Z') {
            cb = static_cast<char>(cb - 'A' + 'a');
        }
        if (ca != cb) {
            return false;
        }
    }
    return true;
}

} // namespace

UnitType unit_type_of(Unit unit) noexcept {
    if (unit == Unit::Unspecified) {
        return UnitType::NumberOf;
    }
    return kUnitTypes[static_cast<usize>(unit)];
}

bool are_units_compatible(Unit from, Unit to) noexcept {
    return from == Unit::Unspecified || to == Unit::Unspecified ||
           unit_type_of(from) == unit_type_of(to);
}

bool is_unit_of_type(Unit unit, UnitType type) noexcept {
    return unit != Unit::Unspecified && unit_type_of(unit) == type;
}

std::string_view unit_name(Unit unit) noexcept {
    if (unit == Unit::Unspecified) {
        return "Unspecified";
    }
    return kUnitNames[static_cast<usize>(unit)];
}

std::string_view display_string(Unit unit) noexcept {
    if (unit == Unit::Unspecified) {
        return "";
    }
    return kDisplayStrings[static_cast<usize>(unit)];
}

std::optional<Unit> unit_from_string(std::string_view text) noexcept {
    if (text.empty()) {
        return std::nullopt;
    }
    for (usize i = 0; i < kUnitNames.size(); ++i) {
        if (ascii_equal_insensitive(text, kUnitNames[i]) ||
            ascii_equal_insensitive(text, kDisplayStrings[i])) {
            return static_cast<Unit>(i);
        }
    }
    return std::nullopt;
}

f64 convert(f64 value, Unit from, Unit to) noexcept {
    if (!are_units_compatible(from, to) || from == Unit::Unspecified ||
        to == Unit::Unspecified || from == to) {
        return value;
    }
    switch (unit_type_of(from)) {
        case UnitType::Distance:
            return value * distance_factor(from) / distance_factor(to);
        case UnitType::Angle:
            return value * angle_factor(from) / angle_factor(to);
        case UnitType::Speed:
            return value * speed_factor(from) / speed_factor(to);
        case UnitType::AngularSpeed:
            return value * angular_speed_factor(from) / angular_speed_factor(to);
        case UnitType::Acceleration:
            return value * acceleration_factor(from) / acceleration_factor(to);
        case UnitType::Mass:
            return value * mass_factor(from) / mass_factor(to);
        case UnitType::Density:
            return value * density_factor(from) / density_factor(to);
        case UnitType::Force:
            return value * force_factor(from) / force_factor(to);
        case UnitType::Torque:
            return value * torque_factor(from) / torque_factor(to);
        case UnitType::PositionalImpulse:
            return value * positional_impulse_factor(from) / positional_impulse_factor(to);
        case UnitType::Frequency:
            return value * frequency_factor(from) / frequency_factor(to);
        case UnitType::DataSize:
            return value * data_size_factor(from) / data_size_factor(to);
        case UnitType::Time:
            return value * time_factor(from) / time_factor(to);
        case UnitType::Multipliers:
            return value * multiplier_factor(from) / multiplier_factor(to);
        case UnitType::Stress:
            return value * stress_factor(from) / stress_factor(to);
        case UnitType::Area:
            return value * area_factor(from) / area_factor(to);
        case UnitType::Temperature: {
            f64 kelvin = value;
            if (from == Unit::Celsius) {
                kelvin = value + 273.15;
            } else if (from == Unit::Farenheit) {
                kelvin = (value + 459.67) * 5.0 / 9.0;
            }
            if (to == Unit::Celsius) {
                return kelvin - 273.15;
            }
            if (to == Unit::Farenheit) {
                return kelvin * 9.0 / 5.0 - 459.67;
            }
            return kelvin;
        }
        default:
            // Single-unit types and Luminance: engine passes the
            // value through unchanged.
            return value;
    }
}

std::optional<f64> try_convert(f64 value, Unit from, Unit to) noexcept {
    if (!are_units_compatible(from, to)) {
        return std::nullopt;
    }
    return convert(value, from, to);
}

} // namespace whale::measure

// ==== Measure.cpp (merged into Log) ====


namespace whale::measure {
namespace {

std::string format_scaled(f64 value, const char* suffix) {
    char buffer[64];
    std::snprintf(buffer, sizeof(buffer), "%.3f", value);
    std::string text(buffer);
    if (text.find('.') != std::string::npos) {
        while (!text.empty() && text.back() == '0') {
            text.pop_back();
        }
        if (!text.empty() && text.back() == '.') {
            text.pop_back();
        }
    }
    // Avoid "-0" from tiny negative durations rounding to zero.
    if (text == "-0") {
        text = "0";
    }
    text.push_back(' ');
    text += suffix;
    return text;
}

} // namespace

std::string format_bytes(u64 bytes, bool binary) {
    const f64 base = binary ? 1024.0 : 1000.0;
    const char* const binary_units[] = {"B", "KiB", "MiB", "GiB", "TiB", "PiB", "EiB"};
    const char* const decimal_units[] = {"B", "kB", "MB", "GB", "TB", "PB", "EB"};
    const char* const* units = binary ? binary_units : decimal_units;

    f64 value = static_cast<f64>(bytes);
    int unit = 0;
    while (unit < 6 && value >= base) {
        value /= base;
        ++unit;
    }
    char buffer[64];
    std::snprintf(buffer, sizeof(buffer), "%.2f", value);
    std::string text(buffer);
    if (text.find('.') != std::string::npos) {
        while (!text.empty() && text.back() == '0') {
            text.pop_back();
        }
        if (!text.empty() && text.back() == '.') {
            text.pop_back();
        }
    }
    return text + " " + units[unit];
}

std::string format_duration_ms(i64 milliseconds) {
    const bool negative = milliseconds < 0;
    const u64 magnitude =
        negative ? static_cast<u64>(-(milliseconds + 1)) + 1u : static_cast<u64>(milliseconds);
    const f64 value = static_cast<f64>(magnitude);

    std::string body;
    if (magnitude < 1000u) {
        body = format_scaled(value, "ms");
    } else if (magnitude < 60000u) {
        body = format_scaled(value / 1000.0, "s");
    } else if (magnitude < 3600000u) {
        body = format_scaled(value / 60000.0, "min");
    } else {
        body = format_scaled(value / 3600000.0, "h");
    }
    return negative ? "-" + body : body;
}

} // namespace whale::measure

// ==== Version.cpp (merged into Log) ====


namespace whale::version {
namespace {

bool is_digit(char c) { return c >= '0' && c <= '9'; }

bool is_identifier_char(char c) {
    return (c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || c == '-';
}

bool parse_core_number(std::string_view& text, u64& out) {
    if (text.empty() || !is_digit(text.front())) {
        return false;
    }
    u64 value = 0;
    while (!text.empty() && is_digit(text.front())) {
        const u64 digit = static_cast<u64>(text.front() - '0');
        if (value > (std::numeric_limits<u64>::max() - digit) / 10u) {
            return false;
        }
        value = value * 10u + digit;
        text.remove_prefix(1);
    }
    out = value;
    return true;
}

// Parses a dot-separated identifier list. `numeric_leading_zero_ok`
// distinguishes build metadata (leading zeros allowed) from prerelease.
bool parse_identifiers(std::string_view text, bool numeric_leading_zero_ok, std::string& out) {
    if (text.empty()) {
        return false;
    }
    out.clear();
    usize start = 0;
    while (start <= text.size()) {
        const usize dot = text.find('.', start);
        const std::string_view part =
            dot == std::string_view::npos ? text.substr(start) : text.substr(start, dot - start);
        if (part.empty()) {
            return false;
        }
        bool numeric = true;
        for (const char c : part) {
            if (!is_identifier_char(c)) {
                return false;
            }
            if (!is_digit(c)) {
                numeric = false;
            }
        }
        if (numeric && !numeric_leading_zero_ok && part.size() > 1 && part.front() == '0') {
            return false;
        }
        if (!out.empty()) {
            out.push_back('.');
        }
        out.append(part);
        if (dot == std::string_view::npos) {
            break;
        }
        start = dot + 1;
        if (start > text.size()) {
            return false;
        }
    }
    return true;
}

std::vector<std::string_view> split_identifiers(std::string_view text) {
    std::vector<std::string_view> parts;
    usize start = 0;
    while (start <= text.size()) {
        const usize dot = text.find('.', start);
        if (dot == std::string_view::npos) {
            parts.push_back(text.substr(start));
            break;
        }
        parts.push_back(text.substr(start, dot - start));
        start = dot + 1;
    }
    return parts;
}

bool is_numeric_identifier(std::string_view text) {
    if (text.empty()) {
        return false;
    }
    for (const char c : text) {
        if (!is_digit(c)) {
            return false;
        }
    }
    return true;
}

// Numeric identifier comparison without overflow: strip leading zeros
// (valid prerelease numerics have none, but be forgiving), then longer
// digit string wins, then lexicographic.
int compare_numeric(std::string_view lhs, std::string_view rhs) {
    while (lhs.size() > 1 && lhs.front() == '0') {
        lhs.remove_prefix(1);
    }
    while (rhs.size() > 1 && rhs.front() == '0') {
        rhs.remove_prefix(1);
    }
    if (lhs.size() != rhs.size()) {
        return lhs.size() < rhs.size() ? -1 : 1;
    }
    if (lhs == rhs) {
        return 0;
    }
    return lhs < rhs ? -1 : 1;
}

} // namespace

std::string Version::to_string() const {
    std::string out = std::to_string(major) + "." + std::to_string(minor) + "." +
                      std::to_string(patch);
    if (!prerelease.empty()) {
        out.push_back('-');
        out += prerelease;
    }
    if (!build.empty()) {
        out.push_back('+');
        out += build;
    }
    return out;
}

int compare(const Version& lhs, const Version& rhs) {
    if (lhs.major != rhs.major) {
        return lhs.major < rhs.major ? -1 : 1;
    }
    if (lhs.minor != rhs.minor) {
        return lhs.minor < rhs.minor ? -1 : 1;
    }
    if (lhs.patch != rhs.patch) {
        return lhs.patch < rhs.patch ? -1 : 1;
    }
    if (lhs.prerelease.empty() && rhs.prerelease.empty()) {
        return 0;
    }
    if (lhs.prerelease.empty()) {
        return 1;
    }
    if (rhs.prerelease.empty()) {
        return -1;
    }
    const std::vector<std::string_view> left = split_identifiers(lhs.prerelease);
    const std::vector<std::string_view> right = split_identifiers(rhs.prerelease);
    const usize common = std::min(left.size(), right.size());
    for (usize i = 0; i < common; ++i) {
        const bool lhs_numeric = is_numeric_identifier(left[i]);
        const bool rhs_numeric = is_numeric_identifier(right[i]);
        if (lhs_numeric && rhs_numeric) {
            const int cmp = compare_numeric(left[i], right[i]);
            if (cmp != 0) {
                return cmp;
            }
        } else if (lhs_numeric != rhs_numeric) {
            return lhs_numeric ? -1 : 1;
        } else if (left[i] != right[i]) {
            return left[i] < right[i] ? -1 : 1;
        }
    }
    if (left.size() == right.size()) {
        return 0;
    }
    return left.size() < right.size() ? -1 : 1;
}

bool operator<(const Version& lhs, const Version& rhs) { return compare(lhs, rhs) < 0; }
bool operator<=(const Version& lhs, const Version& rhs) { return compare(lhs, rhs) <= 0; }
bool operator>(const Version& lhs, const Version& rhs) { return compare(lhs, rhs) > 0; }
bool operator>=(const Version& lhs, const Version& rhs) { return compare(lhs, rhs) >= 0; }

std::optional<Version> parse(std::string_view text) {
    Version version;
    std::string_view rest = text;

    const auto core_number = [&](u64& out) {
        if (rest.empty() || !is_digit(rest.front())) {
            return false;
        }
        return parse_core_number(rest, out);
    };
    // Leading-zero check needs the digit run before parse_core_number
    // consumes it: peek first.
    const auto peek_leading_zero = [&]() {
        usize i = 0;
        while (i < rest.size() && is_digit(rest[i])) {
            ++i;
        }
        return i > 1 && rest.front() == '0';
    };
    if (peek_leading_zero() || !core_number(version.major)) {
        return std::nullopt;
    }
    if (rest.empty() || rest.front() != '.') {
        return std::nullopt;
    }
    rest.remove_prefix(1);
    if (peek_leading_zero() || !core_number(version.minor)) {
        return std::nullopt;
    }
    if (rest.empty() || rest.front() != '.') {
        return std::nullopt;
    }
    rest.remove_prefix(1);
    if (peek_leading_zero() || !core_number(version.patch)) {
        return std::nullopt;
    }

    if (!rest.empty() && rest.front() == '-') {
        rest.remove_prefix(1);
        const usize plus = rest.find('+');
        const std::string_view pre = plus == std::string_view::npos ? rest : rest.substr(0, plus);
        if (!parse_identifiers(pre, false, version.prerelease)) {
            return std::nullopt;
        }
        rest = plus == std::string_view::npos ? std::string_view{} : rest.substr(plus);
    }
    if (!rest.empty() && rest.front() == '+') {
        rest.remove_prefix(1);
        if (!parse_identifiers(rest, true, version.build)) {
            return std::nullopt;
        }
        rest = {};
    }
    if (!rest.empty()) {
        return std::nullopt;
    }
    return version;
}

} // namespace whale::version

