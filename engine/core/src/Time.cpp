#include "whale/core/Time.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <numeric>

// ==== Calendar.cpp (merged into Time) ====


namespace whale::calendar {
namespace {

constexpr i64 kTicksPerSecond = 10000000LL;
constexpr i64 kTicksPerMinute = 600000000LL;
constexpr i64 kTicksPerHour = 36000000000LL;
constexpr i64 kTicksPerDay = 864000000000LL;

// Days from 1970-01-01 to 0001-01-01 offset: days_from_civil(1970) == 0
// and days_from_civil(1,1,1) == -719162, so ticks-since-year-1 days are
// civil-days + 719162.
constexpr i64 kCivilDayOffset = 719162;

i64 floor_div(i64 a, i64 b) {
    i64 q = a / b;
    if ((a % b != 0) && ((a < 0) != (b < 0))) {
        --q;
    }
    return q;
}

// Hinnant's days_from_civil, returning days since 1970-01-01.
i64 days_from_civil(i64 y, u32 m, u32 d) {
    y -= m <= 2 ? 1 : 0;
    const i64 era = floor_div(y, 400);
    const u32 yoe = static_cast<u32>(y - era * 400);           // [0, 399]
    const u32 mp = m > 2 ? m - 3 : m + 9;                      // [0, 11]
    const u32 doy = (153 * mp + 2) / 5 + d - 1;                // [0, 365]
    const u32 doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;     // [0, 146096]
    return era * 146097 + static_cast<i64>(doe) - 719468;
}

struct Civil {
    i32 year = 0;
    u32 month = 0;
    u32 day = 0;
};

Civil civil_from_days(i64 z_since_year1) {
    i64 z = z_since_year1 - kCivilDayOffset + 719468;
    const i64 era = floor_div(z, 146097);
    const u32 doe = static_cast<u32>(z - era * 146097);        // [0, 146096]
    const u32 yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    i64 y = static_cast<i64>(yoe) + era * 400;
    const u32 doy = doe - (365 * yoe + yoe / 4 - yoe / 100);   // [0, 365]
    const u32 mp = (5 * doy + 2) / 153;                        // [0, 11]
    const u32 d = doy - (153 * mp + 2) / 5 + 1;                // [1, 31]
    const u32 m = mp < 10 ? mp + 3 : mp - 9;                   // [1, 12]
    y += m <= 2 ? 1 : 0;
    return Civil{static_cast<i32>(y), m, d};
}

void split_ticks(i64 ticks, i64& days, i64& remainder) {
    days = floor_div(ticks, kTicksPerDay);
    remainder = ticks - days * kTicksPerDay;
}

bool parse_digits(std::string_view text, u32& out) {
    if (text.empty()) {
        return false;
    }
    u32 value = 0;
    for (const char c : text) {
        if (c < '0' || c > '9') {
            return false;
        }
        value = value * 10u + static_cast<u32>(c - '0');
    }
    out = value;
    return true;
}

} // namespace

i64 Duration::saturating_scale(i64 value, i64 scale) {
    if (value > std::numeric_limits<i64>::max() / scale) {
        return std::numeric_limits<i64>::max();
    }
    if (value < std::numeric_limits<i64>::min() / scale) {
        return std::numeric_limits<i64>::min();
    }
    return value * scale;
}

Duration Duration::from_seconds(f64 seconds) {
    if (!std::isfinite(seconds)) {
        return Duration{0};
    }
    const f64 scaled = seconds * static_cast<f64>(kTicksPerSecond);
    if (scaled >= static_cast<f64>(std::numeric_limits<i64>::max())) {
        return Duration{std::numeric_limits<i64>::max()};
    }
    if (scaled <= static_cast<f64>(std::numeric_limits<i64>::min())) {
        return Duration{std::numeric_limits<i64>::min()};
    }
    return Duration{static_cast<i64>(std::llround(scaled))};
}

Duration::Breakdown Duration::breakdown() const {
    Breakdown out;
    u64 magnitude = 0;
    if (ticks < 0) {
        out.negative = true;
        magnitude = static_cast<u64>(-(ticks + 1)) + 1u;
    } else {
        magnitude = static_cast<u64>(ticks);
    }
    const u64 per_day = static_cast<u64>(kTicksPerDay);
    out.days = static_cast<i64>(magnitude / per_day);
    u64 rest = magnitude % per_day;
    out.hours = static_cast<i64>(rest / static_cast<u64>(kTicksPerHour));
    rest %= static_cast<u64>(kTicksPerHour);
    out.minutes = static_cast<i64>(rest / static_cast<u64>(kTicksPerMinute));
    rest %= static_cast<u64>(kTicksPerMinute);
    out.seconds = static_cast<i64>(rest / static_cast<u64>(kTicksPerSecond));
    rest %= static_cast<u64>(kTicksPerSecond);
    out.milliseconds = static_cast<i64>(rest / 10000u);
    return out;
}

bool is_leap_year(i32 year) {
    return (year % 4 == 0 && year % 100 != 0) || year % 400 == 0;
}

u32 days_in_month(i32 year, u32 month) {
    static constexpr u32 kDays[] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
    if (month < 1 || month > 12) {
        return 0;
    }
    if (month == 2 && is_leap_year(year)) {
        return 29;
    }
    return kDays[month - 1];
}

std::optional<DateTime> DateTime::from_civil(i32 year, u32 month, u32 day, u32 hour, u32 minute,
                                             u32 second, u32 millisecond) {
    if (year < 1 || year > 9999 || month < 1 || month > 12 ||
        day < 1 || day > days_in_month(year, month) || hour > 23 || minute > 59 ||
        second > 59 || millisecond > 999) {
        return std::nullopt;
    }
    const i64 days = days_from_civil(year, month, day) + kCivilDayOffset;
    const i64 ticks = days * kTicksPerDay + static_cast<i64>(hour) * kTicksPerHour +
                      static_cast<i64>(minute) * kTicksPerMinute +
                      static_cast<i64>(second) * kTicksPerSecond +
                      static_cast<i64>(millisecond) * 10000;
    return DateTime{ticks};
}

namespace {

Civil civil_of(i64 ticks) {
    i64 days = 0;
    i64 remainder = 0;
    split_ticks(ticks, days, remainder);
    (void)remainder;
    return civil_from_days(days);
}

u32 time_part(i64 ticks, i64 unit) {
    i64 days = 0;
    i64 remainder = 0;
    split_ticks(ticks, days, remainder);
    (void)days;
    return static_cast<u32>(remainder / unit);
}

} // namespace

i32 DateTime::year() const { return civil_of(ticks).year; }
u32 DateTime::month() const { return civil_of(ticks).month; }
u32 DateTime::day() const { return civil_of(ticks).day; }
u32 DateTime::hour() const { return time_part(ticks, kTicksPerHour); }
u32 DateTime::minute() const { return time_part(ticks, kTicksPerMinute) % 60u; }
u32 DateTime::second() const { return time_part(ticks, kTicksPerSecond) % 60u; }
u32 DateTime::millisecond() const {
    i64 days = 0;
    i64 remainder = 0;
    split_ticks(ticks, days, remainder);
    (void)days;
    return static_cast<u32>((remainder / 10000) % 1000);
}

Weekday DateTime::weekday() const {
    const i64 days = floor_div(ticks, kTicksPerDay);
    const i64 wrapped = ((days % 7) + 7) % 7;
    return static_cast<Weekday>(wrapped);
}

std::string DateTime::to_iso_string() const {
    char buffer[48];
    std::snprintf(buffer, sizeof(buffer), "%04d-%02u-%02uT%02u:%02u:%02u.%03u", year(), month(),
                  day(), hour(), minute(), second(), millisecond());
    return buffer;
}

std::optional<DateTime> parse_iso(std::string_view text) {
    if (text.size() < 10 || text[4] != '-' || text[7] != '-') {
        return std::nullopt;
    }
    u32 year = 0;
    u32 month = 0;
    u32 day = 0;
    if (!parse_digits(text.substr(0, 4), year) || !parse_digits(text.substr(5, 2), month) ||
        !parse_digits(text.substr(8, 2), day)) {
        return std::nullopt;
    }
    u32 hour = 0;
    u32 minute = 0;
    u32 second = 0;
    u32 millisecond = 0;
    if (text.size() == 10) {
        return DateTime::from_civil(static_cast<i32>(year), month, day);
    }
    if (text.size() < 19 || text[10] != 'T' || text[13] != ':' || text[16] != ':') {
        return std::nullopt;
    }
    if (!parse_digits(text.substr(11, 2), hour) || !parse_digits(text.substr(14, 2), minute) ||
        !parse_digits(text.substr(17, 2), second)) {
        return std::nullopt;
    }
    if (text.size() == 19) {
        return DateTime::from_civil(static_cast<i32>(year), month, day, hour, minute, second);
    }
    if (text.size() != 23 || text[19] != '.') {
        return std::nullopt;
    }
    if (!parse_digits(text.substr(20, 3), millisecond)) {
        return std::nullopt;
    }
    return DateTime::from_civil(static_cast<i32>(year), month, day, hour, minute, second,
                                millisecond);
}

} // namespace whale::calendar

// ==== Musical.cpp (merged into Time) ====


namespace whale::musical {
namespace {

// Floor division/modulo for possibly-negative numerators (positive
// denominator guaranteed by callers).
i64 floor_div(i64 a, i64 b) {
    i64 q = a / b;
    if ((a % b != 0) && ((a < 0) != (b < 0))) {
        --q;
    }
    return q;
}

i64 floor_mod(i64 a, i64 b) { return a - floor_div(a, b) * b; }

bool usable_tempo(f64 bpm) { return std::isfinite(bpm) && bpm > 0.0; }

} // namespace

i64 MusicalTime::total_ticks() const {
    if (!is_valid()) {
        return 0;
    }
    return static_cast<i64>(bar) * ticks_per_bar + tick_in_bar;
}

MusicalTime MusicalTime::from_total_ticks(i64 total, i32 ticks_per_bar, i32 ticks_per_beat) {
    MusicalTime out;
    out.ticks_per_bar = ticks_per_bar;
    out.ticks_per_beat = ticks_per_beat;
    if (ticks_per_bar <= 0) {
        return out;
    }
    out.bar = static_cast<i32>(floor_div(total, ticks_per_bar));
    out.tick_in_bar = static_cast<i32>(floor_mod(total, ticks_per_bar));
    return out;
}

MusicalTime MusicalTime::normalized() const {
    if (!is_valid()) {
        return *this;
    }
    return from_total_ticks(total_ticks(), ticks_per_bar, ticks_per_beat);
}

f64 MusicalTime::fractional_bar() const {
    if (!is_valid()) {
        return 0.0;
    }
    return static_cast<f64>(bar) +
           static_cast<f64>(tick_in_bar) / static_cast<f64>(ticks_per_bar);
}

f64 MusicalTime::fractional_beat_in_bar() const {
    if (!is_valid()) {
        return 0.0;
    }
    return static_cast<f64>(tick_in_bar) / static_cast<f64>(ticks_per_beat);
}

f64 MusicalTime::seconds_at_tempo(f64 beats_per_minute) const {
    if (!is_valid() || !usable_tempo(beats_per_minute)) {
        return 0.0;
    }
    const f64 beats = static_cast<f64>(total_ticks()) / static_cast<f64>(ticks_per_beat);
    return beats * (60.0 / beats_per_minute);
}

MusicalTime MusicalTime::from_seconds(f64 seconds, f64 beats_per_minute, i32 ticks_per_bar,
                                      i32 ticks_per_beat) {
    MusicalTime out;
    out.ticks_per_bar = ticks_per_bar;
    out.ticks_per_beat = ticks_per_beat;
    if (!usable_tempo(beats_per_minute) || !std::isfinite(seconds) || ticks_per_bar <= 0 ||
        ticks_per_beat <= 0) {
        return out;
    }
    const f64 beats = seconds * beats_per_minute / 60.0;
    const i64 ticks = static_cast<i64>(std::llround(beats * static_cast<f64>(ticks_per_beat)));
    return from_total_ticks(ticks, ticks_per_bar, ticks_per_beat);
}

MusicalTime MusicalTime::floored_to_bar() const {
    MusicalTime out = *this;
    out.tick_in_bar = 0;
    return out;
}

MusicalTime MusicalTime::floored_to_beat() const {
    MusicalTime out = normalized();
    if (!out.is_valid()) {
        return out;
    }
    const i32 whole_beats = out.tick_in_bar / out.ticks_per_beat;
    out.tick_in_bar = whole_beats * out.ticks_per_beat;
    return out;
}

bool MusicalTime::is_on_beat() const {
    if (!is_valid()) {
        return false;
    }
    return tick_in_bar % ticks_per_beat == 0;
}

MusicalTime MusicalTime::next_beat() const {
    if (!is_valid()) {
        return *this;
    }
    const MusicalTime base = floored_to_beat();
    return base + ticks_per_beat;
}

MusicalTime MusicalTime::operator+(i64 ticks) const {
    if (!is_valid()) {
        return *this;
    }
    return from_total_ticks(total_ticks() + ticks, ticks_per_bar, ticks_per_beat);
}

MusicalTime MusicalTime::operator-(i64 ticks) const { return *this + (-ticks); }

std::string MusicalTime::to_string() const {
    return std::to_string(bar) + "." + std::to_string(tick_in_bar);
}

} // namespace whale::musical

// ==== Qtime.cpp (merged into Time) ====

namespace whale::qtime {

QualifiedFrameTime QualifiedFrameTime::from_timecode(const frametime::Timecode& timecode,
                                                     const frametime::FrameRate& rate) {
    frametime::FrameTime time{timecode.to_frame_number(rate), timecode.subframe};
    return QualifiedFrameTime{time, rate};
}

} // namespace whale::qtime

// ==== Framevalue.cpp (merged into Time) ====

// Header-only templates; this translation unit exists so the library
// has a source file like its siblings and so the header is compiled
// standalone in TU isolation.

// ==== Frametime.cpp (merged into Time) ====


namespace whale::frametime {
namespace {

constexpr i64 kI32Min = -2147483648LL;
constexpr i64 kI32Max = 2147483647LL;

i32 clamp_to_i32(i64 value) {
    return static_cast<i32>(std::clamp(value, kI32Min, kI32Max));
}

f32 sanitize_subframe(f32 value) {
    if (!std::isfinite(value)) {
        return 0.0f;
    }
    return std::clamp(value, 0.0f, FrameTime::max_subframe);
}

bool finite_f64(f64 value) { return std::isfinite(value); }

// Strict unsigned/signed integer parse of a digit run.
bool parse_i64(std::string_view text, i64& out) {
    if (text.empty()) {
        return false;
    }
    std::size_t i = 0;
    bool negative = false;
    if (text[0] == '-') {
        negative = true;
        i = 1;
        if (text.size() == 1) {
            return false;
        }
    }
    i64 value = 0;
    for (; i < text.size(); ++i) {
        const char c = text[i];
        if (c < '0' || c > '9') {
            return false;
        }
        value = value * 10 + (c - '0');
        if (value > 4000000000LL) {
            return false;
        }
    }
    out = negative ? -value : value;
    return true;
}

std::string_view trim(std::string_view text) {
    while (!text.empty() && (text.front() == ' ' || text.front() == '\t')) {
        text.remove_prefix(1);
    }
    while (!text.empty() && (text.back() == ' ' || text.back() == '\t')) {
        text.remove_suffix(1);
    }
    return text;
}

} // namespace

FrameTime::FrameTime(FrameNumber in_frame, f32 in_subframe)
    : frame(in_frame), subframe(sanitize_subframe(in_subframe)) {}

FrameTime FrameTime::from_decimal(f64 decimal_frames) {
    if (!finite_f64(decimal_frames)) {
        return FrameTime{};
    }
    const f64 floored = std::floor(decimal_frames);
    const i64 frame_ll = static_cast<i64>(std::clamp(floored, static_cast<f64>(kI32Min),
                                                     static_cast<f64>(kI32Max)));
    const f32 frac = sanitize_subframe(static_cast<f32>(decimal_frames - floored));
    return FrameTime{FrameNumber{clamp_to_i32(frame_ll)}, frac};
}

FrameNumber FrameTime::ceil_to_frame() const {
    if (subframe == 0.0f) {
        return frame;
    }
    return FrameNumber{clamp_to_i32(static_cast<i64>(frame.value) + 1)};
}

FrameNumber FrameTime::round_to_frame() const {
    if (subframe < 0.5f) {
        return frame;
    }
    return FrameNumber{clamp_to_i32(static_cast<i64>(frame.value) + 1)};
}

FrameTime FrameTime::operator%(const FrameTime& other) const {
    const f64 divisor = other.as_decimal();
    if (!(divisor > 0.0)) {
        return *this;
    }
    FrameTime result = *this;
    for (int guard = 0; guard < 1000000 && result >= other; ++guard) {
        result = result - other;
    }
    return result;
}

FrameTime FrameTime::operator*(f64 scalar) const {
    if (!finite_f64(scalar)) {
        return *this;
    }
    return from_decimal(as_decimal() * scalar);
}

FrameTime FrameTime::operator/(f64 scalar) const {
    if (!finite_f64(scalar) || scalar == 0.0) {
        return *this;
    }
    return from_decimal(as_decimal() / scalar);
}

f64 FrameRate::as_decimal() const {
    if (!is_valid()) {
        return 0.0;
    }
    return static_cast<f64>(numerator) / static_cast<f64>(denominator);
}

f64 FrameRate::as_interval() const {
    if (denominator <= 0) {
        return 0.0;
    }
    if (numerator == 0) {
        return std::numeric_limits<f64>::infinity();
    }
    if (numerator < 0) {
        return 0.0;
    }
    return static_cast<f64>(denominator) / static_cast<f64>(numerator);
}

f64 FrameRate::as_seconds(const FrameTime& time) const {
    if (!is_valid()) {
        return 0.0;
    }
    return time.as_decimal() * static_cast<f64>(denominator) / static_cast<f64>(numerator);
}

FrameTime FrameRate::as_frame_time(f64 seconds) const {
    if (!is_valid() || !finite_f64(seconds)) {
        return FrameTime{};
    }
    return FrameTime::from_decimal(seconds * as_decimal());
}

FrameNumber FrameRate::as_frame_number(f64 seconds) const {
    return as_frame_time(seconds).floor_to_frame();
}

f64 FrameRate::max_seconds() const {
    if (!is_valid()) {
        return 0.0;
    }
    return static_cast<f64>(kI32Max) / as_decimal();
}

FrameRate FrameRate::reduced() const {
    if (!is_valid()) {
        return *this;
    }
    const i32 g = std::gcd(numerator, denominator);
    if (g <= 1) {
        return *this;
    }
    return FrameRate{numerator / g, denominator / g};
}

bool FrameRate::is_multiple_of(const FrameRate& other) const {
    if (!is_valid() || !other.is_valid()) {
        return false;
    }
    const i64 common_a = static_cast<i64>(numerator) * other.denominator;
    const i64 common_b = static_cast<i64>(other.numerator) * denominator;
    // this / other == common_a / common_b must be a positive integer.
    return common_b > 0 && common_a >= common_b && common_a % common_b == 0;
}

std::string FrameRate::to_string() const {
    return std::to_string(numerator) + "/" + std::to_string(denominator);
}

std::optional<FrameRate> FrameRate::parse(std::string_view text) {
    text = trim(text);
    if (text.empty()) {
        return std::nullopt;
    }
    const std::size_t slash = text.find('/');
    if (slash != std::string_view::npos) {
        i64 num = 0;
        i64 den = 0;
        if (!parse_i64(trim(text.substr(0, slash)), num) ||
            !parse_i64(trim(text.substr(slash + 1)), den)) {
            return std::nullopt;
        }
        if (num < 0 || num > kI32Max || den <= 0 || den > kI32Max) {
            return std::nullopt;
        }
        if (num == 0) {
            return std::nullopt;
        }
        return FrameRate{static_cast<i32>(num), static_cast<i32>(den)};
    }
    // Plain decimal fps: parse strictly, then rationalize to /1000.
    f64 value = 0.0;
    std::size_t consumed = 0;
    try {
        const std::string copy(text);
        value = std::stod(copy, &consumed);
        if (consumed != copy.size()) {
            return std::nullopt;
        }
    } catch (...) {
        return std::nullopt;
    }
    if (!finite_f64(value) || value <= 0.0) {
        return std::nullopt;
    }
    const i64 milli = static_cast<i64>(std::llround(value * 1000.0));
    if (milli <= 0 || milli > kI32Max) {
        return std::nullopt;
    }
    return FrameRate{static_cast<i32>(milli), 1000}.reduced();
}

FrameRate operator*(const FrameRate& a, const FrameRate& b) {
    const i64 num = static_cast<i64>(a.numerator) * b.numerator;
    const i64 den = static_cast<i64>(a.denominator) * b.denominator;
    return FrameRate{clamp_to_i32(num), clamp_to_i32(den)};
}

FrameRate operator/(const FrameRate& a, const FrameRate& b) {
    if (b.numerator == 0) {
        return FrameRate{0, 0};
    }
    const i64 num = static_cast<i64>(a.numerator) * b.denominator;
    const i64 den = static_cast<i64>(a.denominator) * b.numerator;
    return FrameRate{clamp_to_i32(num), clamp_to_i32(den)};
}

FrameTime transform_time(const FrameTime& source, const FrameRate& source_rate,
                         const FrameRate& destination_rate) {
    if (!source_rate.is_valid() || !destination_rate.is_valid()) {
        return source;
    }
    if (source_rate == destination_rate) {
        return source;
    }
    const f64 seconds = source_rate.as_seconds(source);
    return destination_rate.as_frame_time(seconds);
}

FrameTime snap_time(const FrameTime& source, const FrameRate& source_rate,
                    const FrameRate& snap_rate) {
    const FrameTime snapped = transform_time(source, source_rate, snap_rate);
    const FrameTime rounded{snapped.round_to_frame(), 0.0f};
    FrameTime back = transform_time(rounded, snap_rate, source_rate);
    // Conversions go through seconds in double; a result landing a
    // hair below a whole frame (61.9999999) is that whole frame, and
    // a hair above (62.0000001) is whole too.
    if (back.subframe > 0.999999f) {
        back = FrameTime{back.frame + FrameNumber{1}, 0.0f};
    } else if (back.subframe < 1e-6f) {
        back = FrameTime{back.frame, 0.0f};
    }
    return back;
}

bool Timecode::is_valid() const {
    return std::abs(minutes) <= 59 && std::abs(seconds) <= 59 &&
           std::isfinite(subframe) && subframe >= 0.0f;
}

bool Timecode::is_drop_supported(const FrameRate& rate) {
    if (!rate.is_valid()) {
        return false;
    }
    const f64 fps = rate.as_decimal();
    return std::abs(fps - 30000.0 / 1001.0) < 0.001 || std::abs(fps - 60000.0 / 1001.0) < 0.001;
}

namespace {

i64 trunc_div(i64 a, i64 b) { return b == 0 ? 0 : a / b; }

} // namespace

Timecode Timecode::from_frame_number(FrameNumber frame, const FrameRate& rate, bool drop) {
    Timecode out;
    if (!rate.is_valid()) {
        return out;
    }
    const i64 fps = static_cast<i64>(std::ceil(rate.as_decimal()));
    if (fps <= 0) {
        return out;
    }
    const i64 frames_per_minute = fps * 60;
    const i64 frames_per_hour = frames_per_minute * 60;
    const bool use_drop = drop && is_drop_supported(rate);
    i64 offset = frame.value;
    if (use_drop) {
        const i64 drop_count = fps <= 30 ? 2 : 4;
        const i64 true_per_10min =
            static_cast<i64>(std::floor(600.0 * rate.as_decimal()));
        if (true_per_10min > 0) {
            const i64 magnitude = offset < 0 ? -offset : offset;
            const i64 skipped_blocks = magnitude / true_per_10min;
            const i64 skipped_total = skipped_blocks * 9 * drop_count;
            const i64 remainder = magnitude % true_per_10min;
            i64 added = skipped_total;
            if (remainder >= drop_count) {
                const i64 true_per_minute =
                    static_cast<i64>(std::floor(60.0 * rate.as_decimal()));
                if (true_per_minute > 0) {
                    const i64 minute_of_ten = (remainder - drop_count) / true_per_minute;
                    added += drop_count * minute_of_ten;
                }
            }
            offset = magnitude + added;
            if (frame.value < 0) {
                offset = -offset;
            }
        }
    }
    out.hours = clamp_to_i32(trunc_div(offset, frames_per_hour));
    out.minutes = clamp_to_i32(trunc_div(offset, frames_per_minute) % 60);
    out.seconds = clamp_to_i32(trunc_div(offset, fps) % 60);
    out.frames = clamp_to_i32(offset % fps);
    out.drop_frame = use_drop;
    return out;
}

Timecode Timecode::from_frame_time(const FrameTime& time, const FrameRate& rate, bool drop) {
    Timecode out = from_frame_number(time.floor_to_frame(), rate, drop);
    out.subframe = time.subframe;
    return out;
}

Timecode Timecode::from_seconds(f64 seconds, const FrameRate& rate, bool drop,
                                bool rollover_24h) {
    if (!finite_f64(seconds) || !rate.is_valid()) {
        return Timecode{};
    }
    f64 adjusted = seconds;
    if (rollover_24h) {
        adjusted = std::fmod(std::fmod(seconds, 86400.0) + 86400.0, 86400.0);
    }
    const i64 rounded_frames = static_cast<i64>(std::llround(adjusted * rate.as_decimal()));
    return from_frame_number(FrameNumber{clamp_to_i32(rounded_frames)}, rate, drop);
}

FrameNumber Timecode::to_frame_number(const FrameRate& rate) const {
    if (!rate.is_valid()) {
        return FrameNumber{};
    }
    const i64 fps = static_cast<i64>(std::ceil(rate.as_decimal()));
    if (fps <= 0) {
        return FrameNumber{};
    }
    const i64 frames_per_minute = fps * 60;
    const i64 frames_per_hour = frames_per_minute * 60;

    i64 safe_seconds = static_cast<i64>(seconds) + trunc_div(frames, fps);
    i64 safe_frames = static_cast<i64>(frames) % fps;
    i64 safe_minutes = static_cast<i64>(minutes) + trunc_div(safe_seconds, 60);
    safe_seconds %= 60;
    i64 safe_hours = static_cast<i64>(hours) + trunc_div(safe_minutes, 60);
    safe_minutes %= 60;

    i64 total = safe_hours * frames_per_hour + safe_minutes * frames_per_minute +
                safe_seconds * fps + safe_frames;
    if (drop_frame) {
        const i64 drop_count = fps <= 30 ? 2 : 4;
        const i64 total_minutes = safe_hours * 60 + safe_minutes;
        const i64 dropped = drop_count * (total_minutes - total_minutes / 10);
        total -= dropped;
    }
    return FrameNumber{clamp_to_i32(total)};
}

namespace {

std::string two_digits(i32 value) {
    std::string out = std::to_string(value);
    if (out.size() == 1) {
        out = "0" + out;
    }
    return out;
}

} // namespace

std::string Timecode::to_string(bool force_sign) const {
    const bool negative = hours < 0 || minutes < 0 || seconds < 0 || frames < 0;
    std::string out;
    if (negative) {
        out.push_back('-');
    } else if (force_sign) {
        out.push_back('+');
    }
    const auto field = [](i32 v) { return two_digits(std::abs(v)); };
    out += field(hours);
    out.push_back(':');
    out += field(minutes);
    out.push_back(':');
    out += field(seconds);
    out.push_back(drop_frame ? ';' : ':');
    out += field(frames);
    return out;
}

std::optional<Timecode> Timecode::parse(std::string_view text) {
    text = trim(text);
    if (text.empty()) {
        return std::nullopt;
    }
    bool negative = false;
    if (text.front() == '-') {
        negative = true;
        text.remove_prefix(1);
    } else if (text.front() == '+') {
        text.remove_prefix(1);
    }
    // Tokenize numbers and separators.
    i64 fields[4] = {0, 0, 0, 0};
    char separators[3] = {0, 0, 0};
    std::size_t pos = 0;
    int field_count = 0;
    while (pos < text.size() && field_count < 4) {
        std::size_t end = pos;
        while (end < text.size() && text[end] >= '0' && text[end] <= '9') {
            ++end;
        }
        if (end == pos) {
            return std::nullopt;
        }
        i64 value = 0;
        if (!parse_i64(text.substr(pos, end - pos), value)) {
            return std::nullopt;
        }
        fields[field_count++] = value;
        pos = end;
        if (field_count >= 4 || pos >= text.size()) {
            break;
        }
        const char sep = text[pos];
        if (sep != ':' && sep != ';' && sep != '.') {
            return std::nullopt;
        }
        separators[field_count - 1] = sep;
        ++pos;
        if (pos >= text.size()) {
            return std::nullopt;
        }
    }
    if (field_count != 4) {
        return std::nullopt;
    }
    bool any_semicolon = separators[0] == ';' || separators[1] == ';' || separators[2] == ';';
    bool all_dots = separators[0] == '.' && separators[1] == '.' && separators[2] == '.';
    f32 subframe = 0.0f;
    if (pos < text.size()) {
        // Optional ".frac" subframe suffix, only after ':'/';' forms.
        if (text[pos] != '.' || all_dots) {
            return std::nullopt;
        }
        ++pos;
        const std::size_t frac_begin = pos;
        while (pos < text.size() && text[pos] >= '0' && text[pos] <= '9') {
            ++pos;
        }
        if (pos == frac_begin || pos != text.size()) {
            return std::nullopt;
        }
        i64 frac_value = 0;
        if (!parse_i64(text.substr(frac_begin, pos - frac_begin), frac_value)) {
            return std::nullopt;
        }
        f64 scale = 1.0;
        for (std::size_t i = frac_begin; i < pos; ++i) {
            scale *= 0.1;
        }
        subframe = static_cast<f32>(static_cast<f64>(frac_value) * scale);
        if (subframe >= 1.0f) {
            return std::nullopt;
        }
    }
    Timecode out;
    const i64 sign = negative ? -1 : 1;
    out.hours = clamp_to_i32(sign * fields[0]);
    out.minutes = clamp_to_i32(sign * fields[1]);
    out.seconds = clamp_to_i32(sign * fields[2]);
    out.frames = clamp_to_i32(sign * fields[3]);
    out.subframe = subframe;
    out.drop_frame = any_semicolon || all_dots;
    return out;
}

} // namespace whale::frametime

// ==== Permnames.cpp (merged into Time) ====


namespace whale::permnames {

bool PermissionList::add_to(List& list, std::string_view owner, std::string_view item) {
    Owners& owners = list[std::string{item}];
    const auto it = std::find(owners.begin(), owners.end(), owner);
    if (it != owners.end()) {
        return false;
    }
    owners.emplace_back(owner);
    return true;
}

bool PermissionList::remove_from(List& list, std::string_view owner, std::string_view item) {
    const auto entry_it = list.find(std::string{item});
    if (entry_it == list.end()) {
        return false;
    }
    Owners& owners = entry_it->second;
    const auto it = std::find(owners.begin(), owners.end(), owner);
    if (it == owners.end()) {
        return false;
    }
    owners.erase(it);
    if (owners.empty()) {
        list.erase(entry_it);
    }
    return true;
}

bool PermissionList::append_list(List& into, const List& from) {
    bool changed = false;
    for (const auto& [item, owners] : from) {
        for (const std::string& owner : owners) {
            changed = add_to(into, owner, item) || changed;
        }
    }
    return changed;
}

bool PermissionList::add_deny(std::string_view owner, std::string_view item) {
    return add_to(deny_, owner, item);
}

bool PermissionList::add_allow(std::string_view owner, std::string_view item) {
    return add_to(allow_, owner, item);
}

bool PermissionList::remove_deny(std::string_view owner, std::string_view item) {
    return remove_from(deny_, owner, item);
}

bool PermissionList::remove_allow(std::string_view owner, std::string_view item) {
    return remove_from(allow_, owner, item);
}

bool PermissionList::add_deny_all(std::string_view owner) {
    const auto it = std::find(deny_all_.begin(), deny_all_.end(), owner);
    if (it != deny_all_.end()) {
        return false;
    }
    deny_all_.emplace_back(owner);
    return true;
}

bool PermissionList::unregister_owner(std::string_view owner) {
    bool changed = false;
    const auto stripowners = [&](List& list) {
        for (auto it = list.begin(); it != list.end();) {
            Owners& owners = it->second;
            const auto found = std::find(owners.begin(), owners.end(), owner);
            if (found == owners.end()) {
                ++it;
                continue;
            }
            owners.erase(found);
            changed = true;
            if (owners.empty()) {
                it = list.erase(it);
            } else {
                ++it;
            }
        }
    };
    stripowners(deny_);
    stripowners(allow_);
    const auto deny_it = std::find(deny_all_.begin(), deny_all_.end(), owner);
    if (deny_it != deny_all_.end()) {
        deny_all_.erase(deny_it);
        changed = true;
    }
    return changed;
}

bool PermissionList::unregister_owners(std::span<const std::string> owners) {
    bool changed = false;
    for (const std::string& owner : owners) {
        changed = unregister_owner(owner) || changed;
    }
    return changed;
}

bool PermissionList::append(const PermissionList& other) {
    bool changed = append_list(deny_, other.deny_);
    changed = append_list(allow_, other.allow_) || changed;
    for (const std::string& owner : other.deny_all_) {
        changed = add_deny_all(owner) || changed;
    }
    return changed;
}

bool PermissionList::passes_filter(std::string_view item) const {
    if (!deny_all_.empty() || deny_.contains(std::string{item})) {
        return false;
    }
    if (!allow_.empty() && !allow_.contains(std::string{item})) {
        return false;
    }
    return true;
}

bool PermissionList::has_filtering() const {
    return !deny_.empty() || !allow_.empty() || !deny_all_.empty();
}

std::vector<std::string> PermissionList::owner_names() const {
    std::vector<std::string> out;
    const auto collect = [&out](const List& list) {
        for (const auto& entry : list) {
            for (const std::string& owner : entry.second) {
                if (std::find(out.begin(), out.end(), owner) == out.end()) {
                    out.push_back(owner);
                }
            }
        }
    };
    collect(deny_);
    collect(allow_);
    for (const std::string& owner : deny_all_) {
        if (std::find(out.begin(), out.end(), owner) == out.end()) {
            out.push_back(owner);
        }
    }
    std::sort(out.begin(), out.end());
    return out;
}

} // namespace whale::permnames

// ==== Netguid.cpp (merged into Time) ====

namespace whale::netguid {

std::optional<u64> decode_packed_u64(std::span<const u8>& rest) noexcept {
    u64 value = 0;
    for (int byte_index = 0; byte_index < 10; ++byte_index) {
        if (rest.empty()) {
            return std::nullopt; // truncated (continuation promised more)
        }
        const u8 byte = rest.front();
        const u64 payload = static_cast<u64>(byte >> 1u);
        if (byte_index == 9 && payload > 1) {
            return std::nullopt; // bits beyond 63 in the tenth byte
        }
        value |= payload << (7 * byte_index);
        rest = rest.subspan(1);
        if ((byte & 1u) == 0) {
            return value;
        }
        if (byte_index == 9) {
            return std::nullopt; // continuation past the tenth byte
        }
    }
    return std::nullopt;
}

} // namespace whale::netguid

// ==== Steady.cpp (merged into Time) ====


namespace whale::steady {
namespace {

f64 finite_or_zero(f64 value) { return std::isfinite(value) ? value : 0.0; }

f64 non_negative(f64 value) { return std::max(finite_or_zero(value), 0.0); }

} // namespace

void Debouncer::trigger(f64 now_seconds) {
    const f64 now = finite_or_zero(now_seconds);
    last_ = pending_ ? std::max(last_, now) : now;
    pending_ = true;
}

bool Debouncer::poll(f64 now_seconds) {
    if (!pending_) {
        return false;
    }
    if (finite_or_zero(now_seconds) - last_ >= non_negative(quiet_)) {
        pending_ = false;
        return true;
    }
    return false;
}

f64 Debouncer::remaining(f64 now_seconds) const {
    if (!pending_) {
        return 0.0;
    }
    const f64 left = last_ + non_negative(quiet_) - finite_or_zero(now_seconds);
    return std::max(left, 0.0);
}

bool Throttle::try_acquire(f64 now_seconds) {
    const f64 now = finite_or_zero(now_seconds);
    if (!has_stamp_ || now - last_ >= non_negative(interval_)) {
        last_ = now;
        has_stamp_ = true;
        return true;
    }
    return false;
}

f64 Throttle::time_until_available(f64 now_seconds) const {
    if (!has_stamp_) {
        return 0.0;
    }
    const f64 elapsed = finite_or_zero(now_seconds) - last_;
    if (elapsed < 0.0) {
        return non_negative(interval_);
    }
    return std::max(non_negative(interval_) - elapsed, 0.0);
}

} // namespace whale::steady

