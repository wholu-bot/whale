#pragma once

#include <chrono>

#include "whale/core/Config.h"
#include <cstddef>
#include <map>
#include <optional>
#include <span>
#include <string_view>
#include <string>
#include <utility>
#include <vector>

namespace whale {

// Monotonic wall-clock measurement. Never goes backwards.
class Clock {
public:
    Clock() { reset(); }

    void reset() { start_ = std::chrono::steady_clock::now(); }

    [[nodiscard]] f64 elapsed_seconds() const {
        const auto now = std::chrono::steady_clock::now();
        return std::chrono::duration<f64>(now - start_).count();
    }

    [[nodiscard]] f64 elapsed_milliseconds() const { return elapsed_seconds() * 1000.0; }

private:
    std::chrono::steady_clock::time_point start_{};
};

// Per-frame delta time with a smoothed value for display and a raw value for simulation.
class FrameTimer {
public:
    void tick() {
        const f64 now = clock_.elapsed_seconds();
        raw_delta_seconds_ = now - last_time_seconds_;
        last_time_seconds_ = now;
        total_seconds_ = now;

        // Exponential smoothing; keeps the HUD readable without hiding spikes in raw_delta.
        constexpr f64 kSmoothing = 0.1;
        smoothed_delta_seconds_ =
            (smoothed_delta_seconds_ <= 0.0)
                ? raw_delta_seconds_
                : smoothed_delta_seconds_ + (raw_delta_seconds_ - smoothed_delta_seconds_) * kSmoothing;

        ++frame_index_;
    }

    [[nodiscard]] f64 raw_delta_seconds() const { return raw_delta_seconds_; }
    [[nodiscard]] f64 smoothed_delta_seconds() const { return smoothed_delta_seconds_; }
    [[nodiscard]] f64 total_seconds() const { return total_seconds_; }
    [[nodiscard]] u64 frame_index() const { return frame_index_; }

    [[nodiscard]] f64 raw_fps() const {
        return raw_delta_seconds_ > 0.0 ? 1.0 / raw_delta_seconds_ : 0.0;
    }

private:
    Clock clock_{};
    f64 last_time_seconds_ = 0.0;
    f64 raw_delta_seconds_ = 0.0;
    f64 smoothed_delta_seconds_ = 0.0;
    f64 total_seconds_ = 0.0;
    u64 frame_index_ = 0;
};


// ==== calendar (merged into Time.h) ====

// Calendar: Gregorian dates and durations in 100-nanosecond ticks.
//
// Like the engine date types this is modelled on, a DateTime is a count
// of 100 ns ticks since midnight 0001-01-01 (a Monday in the proleptic
// Gregorian calendar), covering years 1..9999 for civil construction.
// A Duration is a (possibly negative) tick count between two instants.
//
// Civil conversion uses the standard days-from-civil algorithm; leap
// years follow the Gregorian rule (divisible by 4, except centuries not
// divisible by 400). ISO text form is YYYY-MM-DDTHH:MM:SS.mmm with the
// time part optional on parse but always emitted on format.



namespace calendar {

enum class Weekday : u8 {
    Monday = 0,
    Tuesday,
    Wednesday,
    Thursday,
    Friday,
    Saturday,
    Sunday,
};

[[nodiscard]] bool is_leap_year(i32 year);
[[nodiscard]] u32 days_in_month(i32 year, u32 month); // month 1..12, else 0

struct Duration {
    i64 ticks = 0; // 100 ns units

    [[nodiscard]] static Duration from_milliseconds(i64 ms) {
        return Duration{saturating_scale(ms, 10000)};
    }
    [[nodiscard]] static Duration from_seconds(f64 seconds);
    [[nodiscard]] static Duration from_minutes(i64 minutes) {
        return Duration{saturating_scale(minutes, 600000000)};
    }
    [[nodiscard]] static Duration from_hours(i64 hours) {
        return Duration{saturating_scale(hours, 36000000000LL)};
    }
    [[nodiscard]] static Duration from_days(i64 days) {
        return Duration{saturating_scale(days, 864000000000LL)};
    }

    [[nodiscard]] i64 total_milliseconds() const { return ticks / 10000; }
    [[nodiscard]] f64 total_seconds() const {
        return static_cast<f64>(ticks) / 10000000.0;
    }
    [[nodiscard]] bool is_negative() const { return ticks < 0; }

    struct Breakdown {
        bool negative = false;
        i64 days = 0;
        i64 hours = 0;
        i64 minutes = 0;
        i64 seconds = 0;
        i64 milliseconds = 0;
    };
    [[nodiscard]] Breakdown breakdown() const;

    Duration operator-() const { return Duration{-ticks}; }
    Duration& operator+=(Duration other) {
        ticks += other.ticks;
        return *this;
    }
    Duration& operator-=(Duration other) {
        ticks -= other.ticks;
        return *this;
    }

    bool operator==(const Duration& other) const { return ticks == other.ticks; }
    bool operator!=(const Duration& other) const { return ticks != other.ticks; }
    bool operator<(const Duration& other) const { return ticks < other.ticks; }
    bool operator<=(const Duration& other) const { return ticks <= other.ticks; }
    bool operator>(const Duration& other) const { return ticks > other.ticks; }
    bool operator>=(const Duration& other) const { return ticks >= other.ticks; }

private:
    static i64 saturating_scale(i64 value, i64 scale);
};

inline Duration operator+(Duration lhs, Duration rhs) {
    lhs += rhs;
    return lhs;
}
inline Duration operator-(Duration lhs, Duration rhs) {
    lhs -= rhs;
    return lhs;
}

struct DateTime {
    i64 ticks = 0; // 100 ns since 0001-01-01 00:00:00

    [[nodiscard]] static std::optional<DateTime> from_civil(i32 year, u32 month, u32 day,
                                                            u32 hour = 0, u32 minute = 0,
                                                            u32 second = 0, u32 millisecond = 0);
    [[nodiscard]] static DateTime from_ticks(i64 ticks) { return DateTime{ticks}; }

    [[nodiscard]] i32 year() const;
    [[nodiscard]] u32 month() const;
    [[nodiscard]] u32 day() const;
    [[nodiscard]] u32 hour() const;
    [[nodiscard]] u32 minute() const;
    [[nodiscard]] u32 second() const;
    [[nodiscard]] u32 millisecond() const;
    [[nodiscard]] Weekday weekday() const;

    [[nodiscard]] std::string to_iso_string() const;

    DateTime& operator+=(Duration delta) {
        ticks += delta.ticks;
        return *this;
    }
    DateTime& operator-=(Duration delta) {
        ticks -= delta.ticks;
        return *this;
    }

    bool operator==(const DateTime& other) const { return ticks == other.ticks; }
    bool operator!=(const DateTime& other) const { return ticks != other.ticks; }
    bool operator<(const DateTime& other) const { return ticks < other.ticks; }
    bool operator<=(const DateTime& other) const { return ticks <= other.ticks; }
    bool operator>(const DateTime& other) const { return ticks > other.ticks; }
    bool operator>=(const DateTime& other) const { return ticks >= other.ticks; }
};

inline DateTime operator+(DateTime value, Duration delta) {
    value += delta;
    return value;
}
inline DateTime operator-(DateTime value, Duration delta) {
    value -= delta;
    return value;
}
inline Duration operator-(const DateTime& lhs, const DateTime& rhs) {
    return Duration{lhs.ticks - rhs.ticks};
}

// Strict ISO parse: YYYY-MM-DD with optional THH:MM:SS[.mmm].
[[nodiscard]] std::optional<DateTime> parse_iso(std::string_view text);

} // namespace whale::calendar


// ==== musical (merged into Time.h) ====

// Musical: position inside a score as a bar number plus a tick
// offset within the bar (960 ticks per quarter note by default, so
// a 4/4 bar is 3840 ticks). The stored tick may overflow the bar or
// go negative; normalized() folds it back into [0, ticks_per_bar)
// with floor semantics. Comparisons are lexicographic on
// (bar, tick), equality ignores the meter fields. Seconds enter and
// leave through a BPM tempo; non-positive or non-finite tempos fail
// safe to 0 / the zero time.



namespace musical {

inline constexpr i32 kTicksPerQuarterNote = 960;

struct MusicalTime {
    i32 bar = 0;
    i32 tick_in_bar = 0;
    i32 ticks_per_bar = 4 * kTicksPerQuarterNote;
    i32 ticks_per_beat = kTicksPerQuarterNote;

    MusicalTime() = default;
    MusicalTime(i32 in_bar, i32 in_tick_in_bar = 0,
                i32 in_ticks_per_bar = 4 * kTicksPerQuarterNote,
                i32 in_ticks_per_beat = kTicksPerQuarterNote)
        : bar(in_bar), tick_in_bar(in_tick_in_bar), ticks_per_bar(in_ticks_per_bar),
          ticks_per_beat(in_ticks_per_beat) {}

    [[nodiscard]] bool is_valid() const { return ticks_per_bar > 0 && ticks_per_beat > 0; }

    // Absolute tick position (0 when the meter is invalid).
    [[nodiscard]] i64 total_ticks() const;
    // Builds from an absolute tick count with floor semantics, so
    // tick_in_bar lands in [0, ticks_per_bar).
    [[nodiscard]] static MusicalTime from_total_ticks(
        i64 total, i32 ticks_per_bar = 4 * kTicksPerQuarterNote,
        i32 ticks_per_beat = kTicksPerQuarterNote);

    // Same position with tick_in_bar folded into [0, ticks_per_bar).
    [[nodiscard]] MusicalTime normalized() const;

    // Fractional positions (0 when invalid).
    [[nodiscard]] f64 fractional_bar() const;
    [[nodiscard]] f64 fractional_beat_in_bar() const;

    // Tempo conversions (bpm <= 0 or non-finite reads as no tempo).
    [[nodiscard]] f64 seconds_at_tempo(f64 beats_per_minute) const;
    [[nodiscard]] static MusicalTime from_seconds(
        f64 seconds, f64 beats_per_minute, i32 ticks_per_bar = 4 * kTicksPerQuarterNote,
        i32 ticks_per_beat = kTicksPerQuarterNote);

    [[nodiscard]] MusicalTime floored_to_bar() const;
    [[nodiscard]] MusicalTime floored_to_beat() const;
    [[nodiscard]] bool is_on_beat() const;
    // Smallest beat boundary strictly after this position.
    [[nodiscard]] MusicalTime next_beat() const;

    [[nodiscard]] MusicalTime operator+(i64 ticks) const;
    [[nodiscard]] MusicalTime operator-(i64 ticks) const;
    MusicalTime& operator+=(i64 ticks) {
        *this = *this + ticks;
        return *this;
    }
    MusicalTime& operator-=(i64 ticks) {
        *this = *this - ticks;
        return *this;
    }
    // Fractional-bar difference (this minus other).
    [[nodiscard]] f64 operator-(const MusicalTime& other) const {
        return fractional_bar() - other.fractional_bar();
    }

    [[nodiscard]] std::string to_string() const;

    friend bool operator==(const MusicalTime& a, const MusicalTime& b) {
        return a.bar == b.bar && a.tick_in_bar == b.tick_in_bar;
    }
    friend bool operator!=(const MusicalTime& a, const MusicalTime& b) { return !(a == b); }
    friend bool operator<(const MusicalTime& a, const MusicalTime& b) {
        return a.bar < b.bar || (a.bar == b.bar && a.tick_in_bar < b.tick_in_bar);
    }
    friend bool operator<=(const MusicalTime& a, const MusicalTime& b) {
        return a.bar < b.bar || (a.bar == b.bar && a.tick_in_bar <= b.tick_in_bar);
    }
    friend bool operator>(const MusicalTime& a, const MusicalTime& b) { return b < a; }
    friend bool operator>=(const MusicalTime& a, const MusicalTime& b) { return !(a < b); }
};

} // namespace whale::musical


// ==== frametime (merged into Time.h) ====

// Frametime: the frame-based time family — a strong frame number, a
// frame time with sub-frame fraction, a rational frame rate, and
// HH:MM:SS:FF timecodes (drop-frame included).
//
// Conventions: subframes always live in [0, 1) attached to the frame
// number below them (so frame -10 with subframe 0.25 is decimal
// -9.75). Frame arithmetic saturates at the i32 edges. FrameRate
// defaults to 60000/1 and is valid only with positive numerator and
// denominator; invalid rates convert to 0 (documented per method)
// instead of dividing by zero. Drop-frame display is applied only
// at NTSC rates (30000/1001, 60000/1001); elsewhere timecodes are
// non-drop by construction.



namespace frametime {

struct FrameNumber {
    i32 value = 0;

    [[nodiscard]] constexpr FrameNumber operator+(const FrameNumber& other) const {
        const i64 sum = static_cast<i64>(value) + other.value;
        return FrameNumber{clamp_i32(sum)};
    }
    [[nodiscard]] constexpr FrameNumber operator-(const FrameNumber& other) const {
        const i64 diff = static_cast<i64>(value) - other.value;
        return FrameNumber{clamp_i32(diff)};
    }
    [[nodiscard]] constexpr FrameNumber operator-() const {
        return FrameNumber{clamp_i32(-static_cast<i64>(value))};
    }
    FrameNumber& operator+=(const FrameNumber& other) {
        *this = *this + other;
        return *this;
    }
    FrameNumber& operator-=(const FrameNumber& other) {
        *this = *this - other;
        return *this;
    }

    friend constexpr bool operator==(FrameNumber a, FrameNumber b) { return a.value == b.value; }
    friend constexpr bool operator!=(FrameNumber a, FrameNumber b) { return a.value != b.value; }
    friend constexpr bool operator<(FrameNumber a, FrameNumber b) { return a.value < b.value; }
    friend constexpr bool operator<=(FrameNumber a, FrameNumber b) { return a.value <= b.value; }
    friend constexpr bool operator>(FrameNumber a, FrameNumber b) { return a.value > b.value; }
    friend constexpr bool operator>=(FrameNumber a, FrameNumber b) { return a.value >= b.value; }

private:
    [[nodiscard]] static constexpr i32 clamp_i32(i64 v) {
        return v < -2147483648LL ? i32_min() : (v > 2147483647LL ? i32_max() : static_cast<i32>(v));
    }
    [[nodiscard]] static constexpr i32 i32_min() { return -2147483647 - 1; }
    [[nodiscard]] static constexpr i32 i32_max() { return 2147483647; }
};

struct FrameTime {
    FrameNumber frame{};
    f32 subframe = 0.0f; // always in [0, 1)

    static constexpr f32 max_subframe = 0.99999994f; // largest float < 1

    FrameTime() = default;
    FrameTime(FrameNumber in_frame, f32 in_subframe);
    explicit FrameTime(FrameNumber in_frame) : frame(in_frame) {}

    [[nodiscard]] static FrameTime from_decimal(f64 decimal_frames);

    [[nodiscard]] FrameNumber floor_to_frame() const { return frame; }
    [[nodiscard]] FrameNumber ceil_to_frame() const;
    [[nodiscard]] FrameNumber round_to_frame() const;
    [[nodiscard]] f64 as_decimal() const {
        return static_cast<f64>(frame.value) + static_cast<f64>(subframe);
    }

    FrameTime operator+(const FrameTime& other) const {
        return from_decimal(as_decimal() + other.as_decimal());
    }
    FrameTime operator-(const FrameTime& other) const {
        return from_decimal(as_decimal() - other.as_decimal());
    }
    FrameTime operator-() const { return from_decimal(-as_decimal()); }
    FrameTime& operator+=(const FrameTime& other) {
        *this = *this + other;
        return *this;
    }
    FrameTime& operator-=(const FrameTime& other) {
        *this = *this - other;
        return *this;
    }
    // Repeated-subtraction remainder in [0, b) for positive b;
    // a itself when b <= 0 or after the safety cap.
    FrameTime operator%(const FrameTime& other) const;
    FrameTime operator*(f64 scalar) const;
    FrameTime operator/(f64 scalar) const;

    friend bool operator==(const FrameTime& a, const FrameTime& b) {
        return a.frame == b.frame && a.subframe == b.subframe;
    }
    friend bool operator!=(const FrameTime& a, const FrameTime& b) { return !(a == b); }
    friend bool operator<(const FrameTime& a, const FrameTime& b) {
        return a.frame < b.frame || (a.frame == b.frame && a.subframe < b.subframe);
    }
    friend bool operator<=(const FrameTime& a, const FrameTime& b) {
        return a.frame < b.frame || (a.frame == b.frame && a.subframe <= b.subframe);
    }
    friend bool operator>(const FrameTime& a, const FrameTime& b) { return b < a; }
    friend bool operator>=(const FrameTime& a, const FrameTime& b) { return !(a < b); }
};

struct FrameRate {
    i32 numerator = 60000;
    i32 denominator = 1;

    [[nodiscard]] bool is_valid() const { return numerator > 0 && denominator > 0; }
    [[nodiscard]] f64 as_decimal() const;
    [[nodiscard]] f64 as_interval() const;
    [[nodiscard]] f64 as_seconds(const FrameTime& time) const;
    [[nodiscard]] FrameTime as_frame_time(f64 seconds) const;
    [[nodiscard]] FrameNumber as_frame_number(f64 seconds) const;
    [[nodiscard]] f64 max_seconds() const;

    [[nodiscard]] FrameRate reciprocal() const { return FrameRate{denominator, numerator}; }
    // Reduced by gcd (invalid rates pass through unchanged).
    [[nodiscard]] FrameRate reduced() const;

    [[nodiscard]] bool is_multiple_of(const FrameRate& other) const;
    [[nodiscard]] bool is_factor_of(const FrameRate& other) const { return other.is_multiple_of(*this); }

    [[nodiscard]] std::string to_string() const;
    // "num/den" or a plain decimal ("29.97" -> 29970/1000 reduced).
    [[nodiscard]] static std::optional<FrameRate> parse(std::string_view text);

    friend bool operator==(const FrameRate& a, const FrameRate& b) {
        return a.numerator == b.numerator && a.denominator == b.denominator;
    }
    friend bool operator!=(const FrameRate& a, const FrameRate& b) { return !(a == b); }
    // Rate arithmetic saturates at the i32 edges; dividing by a
    // zero-numerator rate yields the invalid rate {0, 0}.
    friend FrameRate operator*(const FrameRate& a, const FrameRate& b);
    friend FrameRate operator/(const FrameRate& a, const FrameRate& b);
};

// Converts a frame time between rates (invalid rates: unchanged).
[[nodiscard]] FrameTime transform_time(const FrameTime& source, const FrameRate& source_rate,
                                       const FrameRate& destination_rate);
// Snaps to whole frames of snap_rate, expressed back in source_rate.
[[nodiscard]] FrameTime snap_time(const FrameTime& source, const FrameRate& source_rate,
                                  const FrameRate& snap_rate);

struct Timecode {
    i32 hours = 0;
    i32 minutes = 0;
    i32 seconds = 0;
    i32 frames = 0;
    f32 subframe = 0.0f;
    bool drop_frame = false;

    [[nodiscard]] bool is_valid() const;
    [[nodiscard]] FrameNumber to_frame_number(const FrameRate& rate) const;
    [[nodiscard]] std::string to_string(bool force_sign = false) const;

    [[nodiscard]] static Timecode from_frame_number(FrameNumber frame, const FrameRate& rate,
                                                    bool drop);
    [[nodiscard]] static Timecode from_frame_time(const FrameTime& time, const FrameRate& rate,
                                                  bool drop);
    [[nodiscard]] static Timecode from_seconds(f64 seconds, const FrameRate& rate, bool drop,
                                               bool rollover_24h);
    // HH:MM:SS:FF / HH:MM:SS;FF with optional .subframe suffix and an
    // optional leading '-'. All-'.' and any-';' separators imply
    // drop-frame.
    [[nodiscard]] static std::optional<Timecode> parse(std::string_view text);
    [[nodiscard]] static bool is_drop_supported(const FrameRate& rate);

    friend bool operator==(const Timecode& a, const Timecode& b) {
        return a.hours == b.hours && a.minutes == b.minutes && a.seconds == b.seconds &&
               a.frames == b.frames && a.subframe == b.subframe && a.drop_frame == b.drop_frame;
    }
    friend bool operator!=(const Timecode& a, const Timecode& b) { return !(a == b); }
};

} // namespace whale::frametime


// ==== qtime (merged into Time.h) ====

// Qtime: a frame time together with the rate that gives it meaning.
// The default is frame 0 at 24 fps. Conversions go through seconds
// (via frametime::transform_time), so cross-rate results preserve
// real time, not frame counts. Timecode conversion applies
// drop-frame only at NTSC rates (see frametime).


namespace qtime {

struct QualifiedFrameTime {
    frametime::FrameTime time{};
    frametime::FrameRate rate{24, 1};

    QualifiedFrameTime() = default;
    QualifiedFrameTime(frametime::FrameTime in_time, frametime::FrameRate in_rate)
        : time(in_time), rate(in_rate) {}

    // From a timecode at the given rate (subframe carried through).
    [[nodiscard]] static QualifiedFrameTime from_timecode(const frametime::Timecode& timecode,
                                                          const frametime::FrameRate& rate);

    [[nodiscard]] bool is_valid() const { return rate.is_valid(); }
    [[nodiscard]] f64 as_seconds() const { return rate.as_seconds(time); }

    // Same instant expressed at another rate.
    [[nodiscard]] frametime::FrameTime convert_to(const frametime::FrameRate& desired) const {
        return frametime::transform_time(time, rate, desired);
    }
    [[nodiscard]] QualifiedFrameTime converted_to(const frametime::FrameRate& desired) const {
        return QualifiedFrameTime{convert_to(desired), desired};
    }
    // Snapped to whole frames of snap_rate, expressed back here.
    [[nodiscard]] QualifiedFrameTime snapped_to(const frametime::FrameRate& snap_rate) const {
        return QualifiedFrameTime{frametime::snap_time(time, rate, snap_rate), rate};
    }

    [[nodiscard]] frametime::Timecode to_timecode(bool drop) const {
        return frametime::Timecode::from_frame_time(time, rate, drop);
    }
    // Drop-frame is used only when the rate supports it.
    [[nodiscard]] frametime::Timecode to_timecode() const {
        return to_timecode(frametime::Timecode::is_drop_supported(rate));
    }

    friend bool operator==(const QualifiedFrameTime& a, const QualifiedFrameTime& b) {
        return a.time == b.time && a.rate == b.rate;
    }
    friend bool operator!=(const QualifiedFrameTime& a, const QualifiedFrameTime& b) {
        return !(a == b);
    }
};

} // namespace whale::qtime


// ==== framevalue (merged into Time.h) ====

// Framevalue: a cached value stamped with the frame it was computed
// on. When the frame counter moves on, the entry is stale and must
// be recomputed — the classic per-frame memoization pattern. The
// frame number is passed explicitly (no globals), which keeps the
// type testable and usable with any frame source.
//
// Copying preserves the stamp (unlike the engine original, whose
// stamp comes from a global counter and restamps on copy).



namespace framevalue {

template <typename T>
struct FrameValue {
    FrameValue() = default;
    FrameValue(const T& value, u64 frame) : frame_set_(frame), value_(value) {}
    FrameValue(T&& value, u64 frame) : frame_set_(frame), value_(std::move(value)) {}

    void set(const T& value, u64 frame) {
        value_ = value;
        frame_set_ = frame;
    }
    void set(T&& value, u64 frame) {
        value_ = std::move(value);
        frame_set_ = frame;
    }
    void reset() {
        value_.reset();
        frame_set_ = 0;
    }

    [[nodiscard]] bool has_value() const { return value_.has_value(); }
    [[nodiscard]] u64 frame_set() const { return frame_set_; }
    // Stamped this frame, whether or not a value is present.
    [[nodiscard]] bool was_set_this_frame(u64 frame) const { return frame_set_ == frame; }
    // Present and stamped this frame.
    [[nodiscard]] bool is_current(u64 frame) const {
        return value_.has_value() && frame_set_ == frame;
    }

    [[nodiscard]] const T* get_if_current(u64 frame) const {
        return is_current(frame) ? &*value_ : nullptr;
    }
    [[nodiscard]] T* get_if_current(u64 frame) {
        return is_current(frame) ? &*value_ : nullptr;
    }

    // Returns the cached value when current; otherwise computes,
    // stores, and returns it. The factory runs at most once per
    // frame stamp.
    template <typename Factory>
    const T& get_or_compute(u64 frame, Factory&& factory) {
        if (!is_current(frame)) {
            value_ = factory();
            frame_set_ = frame;
        }
        return *value_;
    }

private:
    u64 frame_set_ = 0;
    std::optional<T> value_;
};

} // namespace whale::framevalue


// ==== permnames (merged into Time.h) ====

// Permnames: filtering names by owner-tracked allow/deny lists,
// in the spirit of the engine's name permission list. Matching is
// exact. An item is filtered out when it sits on the deny list, or
// when a deny-all is active, or when an allow list is active and
// the item is not on it. Every mutation reports whether the filter
// state actually changed, and owners can be unregistered wholesale
// (e.g. when a plugin unloads).



namespace permnames {

class PermissionList {
public:
    using Owners = std::vector<std::string>;
    using List = std::map<std::string, Owners>;

    // Each returns true when the filter state changed.
    bool add_deny(std::string_view owner, std::string_view item);
    bool add_allow(std::string_view owner, std::string_view item);
    bool remove_deny(std::string_view owner, std::string_view item);
    bool remove_allow(std::string_view owner, std::string_view item);
    bool add_deny_all(std::string_view owner);
    bool unregister_owner(std::string_view owner);
    bool unregister_owners(std::span<const std::string> owners);
    bool append(const PermissionList& other);

    [[nodiscard]] bool passes_filter(std::string_view item) const;
    [[nodiscard]] bool has_filtering() const;
    [[nodiscard]] bool is_deny_all() const { return !deny_all_.empty(); }
    [[nodiscard]] std::vector<std::string> owner_names() const;

    [[nodiscard]] const List& deny_list() const { return deny_; }
    [[nodiscard]] const List& allow_list() const { return allow_; }
    [[nodiscard]] const std::vector<std::string>& deny_all_owners() const { return deny_all_; }

private:
    static bool add_to(List& list, std::string_view owner, std::string_view item);
    static bool remove_from(List& list, std::string_view owner, std::string_view item);
    static bool append_list(List& into, const List& from);

    List deny_;
    List allow_;
    std::vector<std::string> deny_all_;
};

} // namespace whale::permnames


// ==== netguid (merged into Time.h) ====

// Netguid: network object identifiers. The id packs an index in
// the high bits and a static/dynamic flag in bit 0: static ids are
// odd, dynamic ids are even and non-zero, 0 is invalid, and 1 is
// the valid-but-unassigned default. Serialization uses the packed
// variable-length u64 format (7 payload bits per byte shifted up
// by one, continuation flag in bit 0), compatible with the engine
// archive format.



namespace netguid {

// Encodes value into out (at most 10 bytes); returns bytes written.
inline constexpr std::size_t encode_packed_u64(u64 value, u8* out) noexcept {
    std::size_t written = 0;
    while (true) {
        u8 byte = static_cast<u8>(value & 0x7Full);
        value >>= 7u;
        byte = static_cast<u8>(byte << 1u);
        if (value != 0) {
            byte = static_cast<u8>(byte | 1u);
            out[written++] = byte;
        } else {
            out[written++] = byte;
            return written;
        }
    }
}

// Decodes one packed u64, advancing rest past it. Nullopt on a
// truncated sequence, more than 10 bytes, or payload bits beyond
// bit 63 in the tenth byte.
[[nodiscard]] std::optional<u64> decode_packed_u64(std::span<const u8>& rest) noexcept;

struct NetGuid {
    u64 object_id = 0;

    [[nodiscard]] static constexpr NetGuid create_from_index(u64 index, bool is_static) noexcept {
        // Saturates instead of overflowing the shifted index.
        constexpr u64 kMaxIndex = static_cast<u64>(~0ull >> 1u);
        if (index > kMaxIndex) {
            index = kMaxIndex;
        }
        return NetGuid{(index << 1u) | (is_static ? 1ull : 0ull)};
    }
    [[nodiscard]] static constexpr NetGuid get_default() noexcept {
        return create_from_index(0, true);
    }

    [[nodiscard]] constexpr u64 index() const noexcept { return object_id >> 1u; }
    [[nodiscard]] constexpr bool is_valid() const noexcept { return object_id > 0; }
    [[nodiscard]] constexpr bool is_static() const noexcept { return (object_id & 1ull) != 0; }
    [[nodiscard]] constexpr bool is_dynamic() const noexcept { return is_valid() && !is_static(); }
    [[nodiscard]] constexpr bool is_default() const noexcept { return object_id == 1; }
    void reset() noexcept { object_id = 0; }

    [[nodiscard]] std::string to_string() const { return std::to_string(object_id); }

    // Writes the packed form; returns bytes written or nullopt when
    // the destination span is too small.
    [[nodiscard]] std::optional<std::size_t> serialize_packed(std::span<u8> out) const noexcept {
        u8 buffer[10];
        const std::size_t written = encode_packed_u64(object_id, buffer);
        if (out.size() < written) {
            return std::nullopt;
        }
        for (std::size_t i = 0; i < written; ++i) {
            out[i] = buffer[i];
        }
        return written;
    }
    // Reads one packed guid, advancing rest.
    [[nodiscard]] static std::optional<NetGuid> deserialize_packed(
        std::span<const u8>& rest) noexcept {
        const auto value = decode_packed_u64(rest);
        if (!value.has_value()) {
            return std::nullopt;
        }
        return NetGuid{*value};
    }

    friend constexpr bool operator==(const NetGuid& a, const NetGuid& b) noexcept {
        return a.object_id == b.object_id;
    }
    friend constexpr bool operator!=(const NetGuid& a, const NetGuid& b) noexcept {
        return !(a == b);
    }
    friend constexpr bool operator<(const NetGuid& a, const NetGuid& b) noexcept {
        return a.object_id < b.object_id;
    }
};

} // namespace whale::netguid


// ==== steady (merged into Time.h) ====

// Steady: rate-shaping for event streams — wait for quiet, or space out
// the action.
//
// Debouncer (trailing edge): trigger() records activity; poll() answers
// true exactly once, when the stream has been quiet for the configured
// span since the last trigger. Classic uses: resize/layout settling,
// search-as-you-type, save-on-idle.
//
// Throttle (leading edge): try_acquire() admits one action per interval
// and refuses the rest until the window passes. Classic uses: click
// guards, autosave pacing, network pings.
//
// Time is caller-fed (seconds, monotonic expected; a rewound clock simply
// holds the later stamp, so nothing ever fires early). Intervals clamp
// to >= 0; non-finite times read as 0.


namespace steady {

class Debouncer {
public:
    explicit Debouncer(f64 quiet_seconds = 0.0) : quiet_(quiet_seconds) {}

    void trigger(f64 now_seconds);
    // True once, on the first poll at/after last trigger + quiet span.
    [[nodiscard]] bool poll(f64 now_seconds);
    void cancel() { pending_ = false; }
    [[nodiscard]] bool pending() const { return pending_; }
    // Seconds until it would fire (0 when idle or overdue).
    [[nodiscard]] f64 remaining(f64 now_seconds) const;

private:
    f64 quiet_ = 0.0;
    f64 last_ = 0.0;
    bool pending_ = false;
};

class Throttle {
public:
    explicit Throttle(f64 interval_seconds = 0.0) : interval_(interval_seconds) {}

    // True (and restamps) when a new action may start now.
    bool try_acquire(f64 now_seconds);
    [[nodiscard]] f64 time_until_available(f64 now_seconds) const;
    void reset() { has_stamp_ = false; }

private:
    f64 interval_ = 0.0;
    f64 last_ = 0.0;
    bool has_stamp_ = false;
};

} // namespace whale::steady


} // namespace whale
