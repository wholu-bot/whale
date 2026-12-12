#pragma once

#include <array>
#include <atomic>
#include <cstdio>
#include <format>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "whale/core/Config.h"
#include <cstdint>
#include <optional>

namespace whale {

enum class LogLevel : u8 {
    Trace = 0,
    Debug = 1,
    Info = 2,
    Warn = 3,
    Error = 4,
    Fatal = 5,
    Off = 6,
};

void log_init(std::string_view application_name, LogLevel minimum_level = LogLevel::Info);
void log_shutdown();

void log_set_level(LogLevel level) noexcept;
[[nodiscard]] LogLevel log_level() noexcept;

// Optional observation hook for developer consoles. Sinks are called on the
// logging thread, outside the internal log mutex but potentially concurrently;
// implementations must synchronize their own state and must not log recursively.
using LogSink = void (*)(LogLevel level, std::string_view category, std::string_view message,
                         void* user);
void log_add_sink(LogSink sink, void* user);
void log_remove_sink(LogSink sink);

// Optional rotating file sink. The console sink always stays active. The file
// format is identical to the console line (without ANSI escapes). Rotation
// keeps `max_files` files: the active path plus `<path>.1`, `<path>.2`, ...
// Each file is bounded by `max_bytes` before a new line triggers rotation.
struct LogFileOptions {
    std::string_view path;
    u64 max_bytes = 5u * 1024u * 1024u;
    u32 max_files = 2;
};

// Opens or replaces the file sink. Returns false when the file cannot be
// created; logging continues on the console. Safe to call more than once.
[[nodiscard]] bool log_open_file(const LogFileOptions& options);
void log_close_file();
// Flushes the file sink without throwing. Uses try-lock so a crash handler can
// call it even if the faulting thread already holds the log mutex.
void log_flush() noexcept;
// Path of the active file, or an empty string when no file sink is open.
[[nodiscard]] std::string log_file_path();

// Test hooks for the rotating file sink's full-width (64-bit) position tracking.
// `log_probe_file_length_bytes` seeks `file` to end and returns its byte length via the
// platform's large-file API (_ftelli64 on Windows, ftello on POSIX);
// `log_file_tracked_size_bytes` returns the size the sink currently uses for its rotation
// threshold. They exist so tests can prove no 32-bit truncation happens past 2 GiB;
// production logging never needs to call them directly.
[[nodiscard]] u64 log_probe_file_length_bytes(std::FILE* file) noexcept;
[[nodiscard]] u64 log_file_tracked_size_bytes() noexcept;

// Fixed-size copy of the most recent log lines, oldest first. Each entry is a
// NUL-terminated line without the trailing newline, truncated to
// kLogRecentLineCapacity - 1 bytes. Intended for crash reports and diagnostics.
inline constexpr u32 kLogRecentLineCapacity = 512;
inline constexpr u32 kLogRecentDefaultCapacity = 200;
using LogRecentLine = std::array<char, kLogRecentLineCapacity>;
u32 log_copy_recent_lines(LogRecentLine* out, u32 capacity) noexcept;
[[nodiscard]] std::vector<std::string> log_recent_lines(u32 max_lines = kLogRecentDefaultCapacity);
// Test hook: clears the recent-line ring without touching the file sink.
void log_reset_recent_lines();

// Thread-safe. Writes one formatted line to stdout, the file sink (when open),
// the recent-line ring, and, on Windows, the debugger.
void log_write(LogLevel level, std::string_view category, std::string_view message);

template <typename... Args>
void log(LogLevel level,
         std::string_view category,
         std::format_string<Args...> format,
         Args&&... args) {
    if (level < log_level() || level == LogLevel::Off) {
        return;
    }
    log_write(level, category, std::format(format, std::forward<Args>(args)...));
}


// ==== measure (merged into Log.h) ====

// Measure: numbers a human can read, for logs, HUDs, and file sizes.
//
// format_bytes renders a byte count in the largest fitting unit
// (binary KiB/MiB/... by default, decimal kB/MB/... on request) with at
// most two decimals, trailing zeros trimmed: "512 B", "1.5 KiB",
// "1 MiB", "12.34 MiB".
//
// format_duration_ms renders milliseconds in the largest fitting unit
// (ms, s, min, h) with up to three decimals trimmed the same way:
// "999 ms", "1.5 s", "2 min", "1.25 h". Negative durations keep their
// sign.



namespace measure {

[[nodiscard]] std::string format_bytes(u64 bytes, bool binary = true);
[[nodiscard]] std::string format_duration_ms(i64 milliseconds);

} // namespace whale::measure


// Unitconv: typed unit conversion in the spirit of the
// engine's FUnitConversion -- a sequential unit enum grouped
// by physical type, per-type unification factors to a base
// unit, and convert() between compatible units. (This joins
// whale::measure, which handles human-readable formatting;
// conversion and formatting are the two halves of the engine's
// unit system.)
//
// Semantics carried over from the engine version:
//  - Units are zero-indexed and sequential, grouped by type
//    and ordered by magnitude within each group; Unspecified
//    is last and matches everything (compatible with all).
//  - convert() multiplies by unification_factor(from) /
//    unification_factor(to) per type (base: m, degrees, km/h,
//    deg/s, m/s^2, g, g/cm^3, N, N m, kg m (positional), kHz,
//    MiB, hours, Pa, m^2). Temperature goes through Kelvin
//    affinely: +273.15, and Fahrenheit via (v + 459.67) * 5/9.
//  - Incompatible units: convert() returns the value unchanged
//    (the engine's documented behaviour), while
//    are_units_compatible() reports false.
//  - Types with a single unit (and Luminance, which the engine
//    leaves unconverted) pass through numerically.
//
// Own deviations, documented:
//  - try_convert() returns std::nullopt for incompatible pairs
//    (convert() keeps the engine's pass-through).
//  - unit_from_string() matches the canonical name table and
//    display abbreviations case-insensitively; the engine's
//    wider alias list (superscript forms like "cm^2", spelled
//    aliases) is not carried over.
//  - The expression parser, display-settings delegates, and
//    best-fit quantization/display-unit selection are omitted
//    (formatting lives in whale::measure; see Measure.h).



namespace measure {

// Must stay zero-indexed, sequential, grouped by type and
// ordered by magnitude within each group (engine parity).
enum class Unit : u8 {
    // Distance
    Micrometers, Millimeters, Centimeters, Meters, Kilometers,
    Inches, Feet, Yards, Miles, Lightyears,
    // Angle
    Degrees, Radians,
    // Speed
    CentimetersPerSecond, MetersPerSecond, KilometersPerHour, MilesPerHour,
    // Angular speed
    DegreesPerSecond, RadiansPerSecond,
    // Acceleration
    CentimetersPerSecondSquared, MetersPerSecondSquared,
    // Temperature
    Celsius, Farenheit, Kelvin,
    // Mass
    Micrograms, Milligrams, Grams, Kilograms, MetricTons,
    Ounces, Pounds, Stones,
    // Density
    GramsPerCubicCentimeter, GramsPerCubicMeter,
    KilogramsPerCubicCentimeter, KilogramsPerCubicMeter,
    // Force
    Newtons, PoundsForce, KilogramsForce, KilogramCentimetersPerSecondSquared,
    // Torque
    NewtonMeters, KilogramCentimetersSquaredPerSecondSquared,
    // Impulse
    NewtonSeconds, KilogramCentimeters, KilogramMeters,
    // Loudness
    Decibels,
    // Frequency
    Hertz, Kilohertz, Megahertz, Gigahertz, RevolutionsPerMinute,
    // Data size
    Bytes, Kilobytes, Megabytes, Gigabytes, Terabytes,
    // Luminous flux / intensity / illuminance / luminance / exposure
    Lumens, Candela, Lux, CandelaPerMeter2, Nit, ExposureValue,
    // Time
    Nanoseconds, Microseconds, Milliseconds, Seconds, Minutes, Hours, Days, Months, Years,
    // Pixel density
    PixelsPerInch,
    // Percentage and multiplier
    Percentage, Multiplier,
    // Stress
    Pascals, KiloPascals, MegaPascals, GigaPascals,
    // Area
    SquareCentimeters, SquareMeters, SquareKilometers,
    // Symbolic entry, not specifiable
    Unspecified,
};

enum class UnitType {
    Distance, Angle, Speed, AngularSpeed, Acceleration, Temperature,
    Mass, Density, Force, Torque, Impulse, PositionalImpulse, Loudness,
    Frequency, DataSize, LuminousFlux, LuminousIntensity, Illuminance,
    Luminance, Time, PixelDensity, Multipliers, ExposureValue, Stress,
    Area,
    NumberOf,
};

[[nodiscard]] UnitType unit_type_of(Unit unit) noexcept;
[[nodiscard]] bool are_units_compatible(Unit from, Unit to) noexcept;
[[nodiscard]] bool is_unit_of_type(Unit unit, UnitType type) noexcept;

// Canonical name ("Meters", "KilometersPerHour", ...) and the
// short display abbreviation ("m", "km/h", ...). Unspecified
// yields "Unspecified" / "" respectively.
[[nodiscard]] std::string_view unit_name(Unit unit) noexcept;
[[nodiscard]] std::string_view display_string(Unit unit) noexcept;

// Case-insensitive lookup by canonical name or abbreviation.
[[nodiscard]] std::optional<Unit> unit_from_string(std::string_view text) noexcept;

// Engine-parity conversion: incompatible or Unspecified pairs
// return the value unchanged.
[[nodiscard]] f64 convert(f64 value, Unit from, Unit to) noexcept;

// Strict variant: nullopt when the units are incompatible.
[[nodiscard]] std::optional<f64> try_convert(f64 value, Unit from, Unit to) noexcept;

// A numeric value tagged with its unit (the FNumericUnit shape,
// double-based). Equality follows the engine: unspecified
// compares raw values, compatible units convert, incompatible
// pairs are never equal.
struct UnitValue {
    f64 value = 0.0;
    Unit unit = Unit::Unspecified;

    [[nodiscard]] std::optional<UnitValue> convert_to(Unit to) const noexcept {
        const std::optional<f64> converted = try_convert(value, unit, to);
        if (!converted.has_value()) {
            return std::nullopt;
        }
        return UnitValue{*converted, to};
    }

    friend bool operator==(const UnitValue& lhs, const UnitValue& rhs) noexcept {
        if (lhs.unit != Unit::Unspecified && rhs.unit != Unit::Unspecified) {
            if (lhs.unit == rhs.unit) {
                return lhs.value == rhs.value;
            }
            if (are_units_compatible(lhs.unit, rhs.unit)) {
                return lhs.value == convert(rhs.value, rhs.unit, lhs.unit);
            }
            return false;
        }
        return lhs.value == rhs.value;
    }
    friend bool operator!=(const UnitValue& lhs, const UnitValue& rhs) noexcept {
        return !(lhs == rhs);
    }
};

} // namespace whale::measure


// ==== version (merged into Log.h) ====

// Version: semantic versions, parsed strictly and compared by the rules.
//
// Grammar: MAJOR.MINOR.PATCH[-prerelease][+build]
//  - Core numbers are decimal without leading zeros.
//  - Prerelease identifiers are dot-separated [0-9A-Za-z-], numeric ones
//    without leading zeros; build identifiers allow leading zeros.
//  - Precedence follows semver: core numerically, then a version *with*
//    a prerelease ranks below the same version without; identifiers
//    compare numerically when both are numeric (numeric < alphanumeric),
//    lexically otherwise, and a shorter identifier list ranks below a
//    longer one with an equal prefix. Build metadata never affects
//    precedence.



namespace version {

struct Version {
    u64 major = 0;
    u64 minor = 0;
    u64 patch = 0;
    std::string prerelease; // canonical dot-joined identifiers, empty = release
    std::string build;      // metadata, ignored for precedence

    [[nodiscard]] bool is_prerelease() const { return !prerelease.empty(); }
    [[nodiscard]] std::string to_string() const;

    bool operator==(const Version& other) const {
        return major == other.major && minor == other.minor && patch == other.patch &&
               prerelease == other.prerelease && build == other.build;
    }
    bool operator!=(const Version& other) const { return !(*this == other); }
};

// -1/0/+1 precedence comparison (build metadata ignored).
[[nodiscard]] int compare(const Version& lhs, const Version& rhs);

[[nodiscard]] bool operator<(const Version& lhs, const Version& rhs);
[[nodiscard]] bool operator<=(const Version& lhs, const Version& rhs);
[[nodiscard]] bool operator>(const Version& lhs, const Version& rhs);
[[nodiscard]] bool operator>=(const Version& lhs, const Version& rhs);

// Strict parse; nullopt on any grammar violation.
[[nodiscard]] std::optional<Version> parse(std::string_view text);

} // namespace whale::version


} // namespace whale

#define WHALE_LOG_TRACE(category, ...) ::whale::log(::whale::LogLevel::Trace, (category), __VA_ARGS__)
#define WHALE_LOG_DEBUG(category, ...) ::whale::log(::whale::LogLevel::Debug, (category), __VA_ARGS__)
#define WHALE_LOG_INFO(category, ...) ::whale::log(::whale::LogLevel::Info, (category), __VA_ARGS__)
#define WHALE_LOG_WARN(category, ...) ::whale::log(::whale::LogLevel::Warn, (category), __VA_ARGS__)
#define WHALE_LOG_ERROR(category, ...) ::whale::log(::whale::LogLevel::Error, (category), __VA_ARGS__)
#define WHALE_LOG_FATAL(category, ...) ::whale::log(::whale::LogLevel::Fatal, (category), __VA_ARGS__)
