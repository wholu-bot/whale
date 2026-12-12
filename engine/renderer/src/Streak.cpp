#include "whale/streak/Streak.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace whale::streak {
namespace {

constexpr f64 kPi = 3.14159265358979323846;
constexpr f64 kTwoPi = 2.0 * kPi;

f64 finite_or_zero(f64 value) { return std::isfinite(value) ? value : 0.0; }

f64 finite_or_zero(f32 value) { return finite_or_zero(static_cast<f64>(value)); }

// A double rounded to float without ever producing a non-finite float.
f32 to_f32(f64 value) {
    if (std::isnan(value)) {
        return 0.0f;
    }
    constexpr f64 kMax = static_cast<f64>(std::numeric_limits<f32>::max());
    return static_cast<f32>(std::clamp(value, -kMax, kMax));
}

PolarVelocity clean(const PolarVelocity& velocity) {
    return {to_f32(finite_or_zero(velocity.length)), to_f32(finite_or_zero(velocity.angle))};
}

f64 relative_angle_d(f64 first_angle, f64 second_angle) {
    // Fold the separation onto the circle, then onto [0, pi]: directions at
    // +pi and -pi, a whole turn apart in the raw numbers, land at 0.
    f64 difference = std::fmod(std::fabs(first_angle - second_angle), kTwoPi);
    if (difference > kPi) {
        difference = kTwoPi - difference;
    }
    return difference;
}

} // namespace

PolarVelocity cartesian_to_polar(Vec2 velocity) {
    const f64 x = finite_or_zero(velocity.x);
    const f64 y = finite_or_zero(velocity.y);
    const f64 length = std::hypot(x, y);
    // A still velocity has no direction; angle 0 is the answer the range
    // algebra compares for free, and it keeps the conversion finite -- the
    // underlying atan2 would be 0/0 there.
    const f64 angle = length > 0.0 ? std::atan2(y, x) : 0.0;
    return {to_f32(length), to_f32(angle)};
}

Vec2 polar_to_cartesian(PolarVelocity velocity) {
    const f64 length = finite_or_zero(velocity.length);
    const f64 angle = finite_or_zero(velocity.angle);
    return {to_f32(length * std::cos(angle)), to_f32(length * std::sin(angle))};
}

f32 polar_relative_angle(f32 first_angle, f32 second_angle) {
    return to_f32(relative_angle_d(finite_or_zero(first_angle), finite_or_zero(second_angle)));
}

PolarVelocity max_polar_velocity(PolarVelocity first, PolarVelocity second) {
    const PolarVelocity a = clean(first);
    const PolarVelocity b = clean(second);
    return a.length > b.length ? a : b;
}

PolarVelocity max_polar_velocity(PolarVelocity first, PolarVelocity second, PolarVelocity third) {
    return max_polar_velocity(max_polar_velocity(first, second), third);
}

PolarVelocity min_polar_velocity(PolarVelocity first, PolarVelocity second) {
    const PolarVelocity a = clean(first);
    const PolarVelocity b = clean(second);
    return a.length > b.length ? b : a;
}

Vec4 min_max_length_polar(Vec4 first, Vec4 second) {
    const PolarVelocity first_min = clean({first.x, first.y});
    const PolarVelocity first_max = clean({first.z, first.w});
    const PolarVelocity second_min = clean({second.x, second.y});
    const PolarVelocity second_max = clean({second.z, second.w});
    const PolarVelocity smallest = first_min.length < second_min.length ? first_min : second_min;
    const PolarVelocity largest = first_max.length > second_max.length ? first_max : second_max;
    return {smallest.length, smallest.angle, largest.length, largest.angle};
}

VelocityRange setup_polar_velocity_range(PolarVelocity velocity) {
    const PolarVelocity value = clean(velocity);
    return {value, PolarVelocity{}, value};
}

VelocityRange reduce_polar_velocity_range(const VelocityRange& first, const VelocityRange& second) {
    VelocityRange result;
    result.max0 = max_polar_velocity(first.max0, second.max0);
    if (polar_relative_angle(first.max0.angle, second.max0.angle) < k_same_direction_angle) {
        // The two longest velocities are one streak: neither is a second
        // maximum, so the merged second maximum is an existing one.
        result.max1 = max_polar_velocity(first.max1, second.max1);
    } else {
        // The shorter longest is the longest velocity known to travel a
        // different way from the merged longest, so it stands against both
        // existing second maxima.
        result.max1 = max_polar_velocity(min_polar_velocity(first.max0, second.max0), first.max1,
                                         second.max1);
    }
    result.min = min_polar_velocity(first.min, second.min);
    return result;
}

VelocityRange cartesian_range_to_polar(const CartesianVelocityRange& range) {
    return {cartesian_to_polar(range.max0), cartesian_to_polar(range.max1),
            cartesian_to_polar(range.min)};
}

CartesianVelocityRange polar_range_to_cartesian(const VelocityRange& range) {
    return {polar_to_cartesian(range.max0), polar_to_cartesian(range.max1),
            polar_to_cartesian(range.min)};
}

PolarVelocity polar_velocity_for_flatten(Vec2 velocity, f32 scale, f32 velocity_max) {
    const f64 scaled_x = finite_or_zero(velocity.x) * finite_or_zero(scale);
    const f64 scaled_y = finite_or_zero(velocity.y) * finite_or_zero(scale);
    const f64 length = std::hypot(scaled_x, scaled_y);
    const f64 angle = length > 0.0 ? std::atan2(scaled_y, scaled_x) : 0.0;
    const f64 clamped = std::min(length, std::max(0.0, finite_or_zero(velocity_max)));
    return {to_f32(clamped), to_f32(angle)};
}

VelocityRange velocity_range_for_flatten(Vec2 velocity, f32 scale, f32 velocity_max) {
    return setup_polar_velocity_range(polar_velocity_for_flatten(velocity, scale, velocity_max));
}

VelocityRange velocity_range_for_tile(std::span<const Vec2> velocities, f32 scale,
                                      f32 velocity_max) {
    if (velocities.empty()) {
        return {};
    }
    VelocityRange range = velocity_range_for_flatten(velocities.front(), scale, velocity_max);
    for (const Vec2& velocity : velocities.subspan(1)) {
        range = reduce_polar_velocity_range(
            range, velocity_range_for_flatten(velocity, scale, velocity_max));
    }
    return range;
}

} // namespace whale::streak
