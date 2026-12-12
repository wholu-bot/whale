#include "whale/apex/Apex.h"

#include <algorithm>
#include <cmath>

namespace whale::apex {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 non_negative(f32 value) { return std::fmax(finite_or_zero(value), 0.0f); }

} // namespace

f32 target_exposure(f32 average_luminance, f32 min_luminance, f32 max_luminance) {
    const f32 floor_value = std::fmax(non_negative(min_luminance), 1.0e-6f);
    const f32 ceiling = std::fmax(non_negative(max_luminance), floor_value);
    const f32 clamped = std::clamp(non_negative(average_luminance), floor_value, ceiling);
    return clamped / kMiddleGrey;
}

f32 exposure_value(f32 average_luminance, f32 luminance_max) {
    const f32 average = non_negative(average_luminance);
    const f32 ceiling = std::fmax(non_negative(luminance_max), 1.0e-6f);
    return std::log2(std::fmax((average / kMiddleGrey) / ceiling, 1.0e-30f));
}

f32 exposure_scale(f32 exposure) {
    return 1.0f / std::fmax(non_negative(exposure), 1.0e-4f);
}

f32 exponential_step(f32 current, f32 target, f32 frame_time, f32 speed, f32 m) {
    const f32 time = std::fmax(non_negative(frame_time), 0.0f);
    const f32 rate = non_negative(speed);
    const f32 overshoot = std::fmax(finite_or_zero(m), 0.0f);
    // 1 - 2^(-t*rate): the fraction of the remaining distance to close. At a rate
    // of one stop per second, a second closes half of what is left.
    const f32 factor = 1.0f - std::exp2(-time * rate);
    return finite_or_zero(current) + (finite_or_zero(target) - finite_or_zero(current)) * factor *
                                           overshoot;
}

f32 linear_step(f32 current, f32 target, f32 frame_time, f32 speed) {
    const f32 time = std::fmax(non_negative(frame_time), 0.0f);
    const f32 offset = time * non_negative(speed);
    const f32 from = finite_or_zero(current);
    const f32 to = finite_or_zero(target);
    if (from < to) {
        return std::fmin(to, from + offset);
    }
    return std::fmax(to, from - offset);
}

f32 adapt_exposure(f32 old_exposure, f32 target_exposure_value, f32 frame_time,
                   const Adaptation& adaptation) {
    const f32 from = non_negative(old_exposure);
    const f32 to = non_negative(target_exposure_value);
    if (from <= 0.0f || to <= 0.0f) {
        return std::fmax(from, to);
    }
    // The whole approach runs in stops, where every step is the same size whatever
    // the exposure level.
    const f32 log_from = std::log2(from);
    const f32 log_to = std::log2(to);
    const f32 log_difference = log_to - log_from;
    const f32 distance = std::fabs(log_difference);
    const bool brightening = log_difference > 0.0f;

    const f32 speed = brightening ? non_negative(adaptation.speed_up)
                                  : non_negative(adaptation.speed_down);
    const f32 overshoot =
        brightening ? std::fmax(finite_or_zero(adaptation.exponential_up_m), 0.0f)
                    : std::fmax(finite_or_zero(adaptation.exponential_down_m), 0.0f);
    // Exponential for a small remaining distance, linear for a large one. The
    // switch is a distance, not a change in kind, because both run in stops.
    const f32 exponential = exponential_step(log_from, log_to, frame_time, speed, overshoot);
    const f32 linear = linear_step(log_from, log_to, frame_time, speed);
    const f32 log_adapted =
        distance > std::fmax(finite_or_zero(adaptation.start_distance), 0.0f) ? linear : exponential;

    // No clamp on the way out: the target is already clamped, and clamping the
    // approach is what makes a transition between two ranges snap.
    const f32 adapted = std::exp2(std::clamp(log_adapted, -64.0f, 64.0f));
    const f32 forced = std::clamp(finite_or_zero(adaptation.force_target), 0.0f, 1.0f);
    return adapted + (to - adapted) * forced;
}

f32 blend_exposure(f32 exposure, f32 alpha) {
    const f32 value = non_negative(exposure);
    const f32 mix = std::clamp(finite_or_zero(alpha), 0.0f, 1.0f);
    // Alpha of zero multiplies by one, alpha of one divides it out entirely: a
    // geometric interpolation in log space rather than a linear one.
    const f32 scale = std::exp(-mix * std::log(std::fmax(value, 1.0e-30f)));
    return std::clamp(scale, 0.0f, 1.0e30f);
}

} // namespace whale::apex