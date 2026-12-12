#include "whale/orb/Orb.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace whale::orb {
namespace {

constexpr f64 kPi = 3.14159265358979323846;
constexpr f64 kTwoPi = 2.0 * kPi;

// A 3-vector in double precision: the closed forms are evaluated here so the
// small-sharpness limits keep their digits, and rounded once on the way out.
struct DVec3 {
    f64 x = 0.0;
    f64 y = 0.0;
    f64 z = 0.0;
};

f64 finite_or_zero(f64 value) { return std::isfinite(value) ? value : 0.0; }

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 clamp01(f32 value) { return std::clamp(finite_or_zero(value), 0.0f, 1.0f); }

f64 clamp_cosine(f64 value) { return std::clamp(finite_or_zero(value), -1.0, 1.0); }

// The exponential, fenced so a degenerate exponent cannot overflow into an
// infinity three steps downstream.
f64 safe_exp(f64 value) {
    return std::exp(std::clamp(finite_or_zero(value), -745.0, 709.0));
}

// A double rounded to float without ever producing a non-finite float.
f32 to_f32(f64 value) {
    if (std::isnan(value)) {
        return 0.0f;
    }
    constexpr f64 kMax = static_cast<f64>(std::numeric_limits<f32>::max());
    return static_cast<f32>(std::clamp(value, -kMax, kMax));
}

DVec3 to_dvec(const Vec3& value) {
    return {static_cast<f64>(finite_or_zero(value.x)), static_cast<f64>(finite_or_zero(value.y)),
            static_cast<f64>(finite_or_zero(value.z))};
}

Vec3 to_vec3(const DVec3& value) {
    return {to_f32(value.x), to_f32(value.y), to_f32(value.z)};
}

f64 dot_d(const DVec3& first, const DVec3& second) {
    return first.x * second.x + first.y * second.y + first.z * second.z;
}

f64 length_d(const DVec3& value) { return std::sqrt(dot_d(value, value)); }

// A unit vector along `value`, or `fallback` when there is no direction to
// speak of.
DVec3 safe_unit_or(const DVec3& value, const DVec3& fallback) {
    const f64 magnitude = length_d(value);
    if (!(magnitude > 1.0e-12)) {
        return fallback;
    }
    return {value.x / magnitude, value.y / magnitude, value.z / magnitude};
}

// The integral of a lobe in double precision, written through `expm1` so the
// uniform limit keeps its accuracy: `2*pi*a/L * (1 - exp(-2L))`, tending to
// `4*pi*a` as `L` vanishes.
f64 integral_d(f64 sharpness, f64 amplitude) {
    if (sharpness == 0.0) {
        return 4.0 * kPi * amplitude;
    }
    return kTwoPi * amplitude / sharpness * (-std::expm1(-2.0 * sharpness));
}

// The amplitude a lobe of the given sharpness needs to integrate to one. The
// uniform limit is `1/(4*pi)`.
f64 unit_amplitude(f64 sharpness) {
    if (sharpness == 0.0) {
        return 1.0 / (4.0 * kPi);
    }
    const f64 factor = -std::expm1(-2.0 * sharpness);
    if (factor == 0.0 || !std::isfinite(factor)) {
        return 1.0 / (4.0 * kPi);
    }
    return sharpness / (kTwoPi * factor);
}

// The first moment of a unit lobe along its axis, as a fraction of its
// integral: `coth(L) - 1/L`. It is odd in `L`, zero for a uniform lobe, and
// tends to one as the lobe sharpens.
f64 moment_factor(f64 sharpness) {
    if (sharpness == 0.0) {
        return 0.0;
    }
    if (std::fabs(sharpness) < 1.0e-3) {
        // The series keeps the digits the difference of two large numbers
        // would lose: L/3 - L^3/45 + 2L^5/945 - ...
        const f64 squared = sharpness * sharpness;
        return sharpness *
               (1.0 / 3.0 + squared * (-1.0 / 45.0 + squared * (2.0 / 945.0 - squared / 4725.0)));
    }
    if (sharpness > 20.0) {
        return 1.0 - 1.0 / sharpness;
    }
    if (sharpness < -20.0) {
        return -1.0 - 1.0 / sharpness;
    }
    return 1.0 / std::tanh(sharpness) - 1.0 / sharpness;
}

// The lobe with the given integral and first moment, in double precision. The
// public entry point and `add` share it so a sum is not rounded twice.
Lobe lobe_from_moment_d(const DVec3& moment, f64 value) {
    const f64 magnitude = length_d(moment);
    if (!(magnitude > 1.0e-12)) {
        // No direction to speak of: the uniform lobe of this integral.
        return Lobe{Vec3{0.0f, 0.0f, 1.0f}, 0.0f, to_f32(value / (4.0 * kPi))};
    }
    const DVec3 axis{moment.x / magnitude, moment.y / magnitude, moment.z / magnitude};
    // The denominator is fenced at the spike limit, and the numerator is
    // fenced with it, so a moment longer than any positive lobe can have
    // still lands on the same spike instead of turning inside out.
    const f64 squared = std::min(magnitude * magnitude, 0.9999);
    const f64 sharpness = magnitude * (3.0 - squared) / (1.0 - squared);
    const f64 amplitude = value * unit_amplitude(sharpness);
    return Lobe{to_vec3(axis), to_f32(sharpness), to_f32(amplitude)};
}

// The two lobes' sharpness vectors summed, and its length.
f64 summed_sharpness_length(const Lobe& first, const Lobe& second, DVec3& summed) {
    const f64 first_sharpness = static_cast<f64>(finite_or_zero(first.sharpness));
    const f64 second_sharpness = static_cast<f64>(finite_or_zero(second.sharpness));
    const DVec3 first_axis = to_dvec(first.axis);
    const DVec3 second_axis = to_dvec(second.axis);
    summed = {first_sharpness * first_axis.x + second_sharpness * second_axis.x,
              first_sharpness * first_axis.y + second_sharpness * second_axis.y,
              first_sharpness * first_axis.z + second_sharpness * second_axis.z};
    return length_d(summed);
}

} // namespace

f32 evaluate(const Lobe& lobe, const Vec3& direction) {
    const f64 sharpness = static_cast<f64>(finite_or_zero(lobe.sharpness));
    const f64 amplitude = static_cast<f64>(finite_or_zero(lobe.amplitude));
    // Both vectors are unit by convention; the cosine is clamped so rounding
    // past the pole cannot push the exponent positive for a sharp lobe.
    const f64 cosine = clamp_cosine(dot_d(to_dvec(lobe.axis), to_dvec(direction)));
    return to_f32(amplitude * safe_exp(sharpness * (cosine - 1.0)));
}

f32 integral(const Lobe& lobe) {
    return to_f32(integral_d(static_cast<f64>(finite_or_zero(lobe.sharpness)),
                             static_cast<f64>(finite_or_zero(lobe.amplitude))));
}

Lobe normalized(const Lobe& lobe) {
    const f64 sharpness = static_cast<f64>(finite_or_zero(lobe.sharpness));
    return Lobe{Vec3{finite_or_zero(lobe.axis.x), finite_or_zero(lobe.axis.y),
                     finite_or_zero(lobe.axis.z)},
                finite_or_zero(lobe.sharpness), to_f32(unit_amplitude(sharpness))};
}

Lobe multiply(const Lobe& first, const Lobe& second) {
    const f64 first_sharpness = static_cast<f64>(finite_or_zero(first.sharpness));
    const f64 second_sharpness = static_cast<f64>(finite_or_zero(second.sharpness));
    const f64 first_amplitude = static_cast<f64>(finite_or_zero(first.amplitude));
    const f64 second_amplitude = static_cast<f64>(finite_or_zero(second.amplitude));

    DVec3 summed{};
    const f64 magnitude = summed_sharpness_length(first, second, summed);
    if (!(magnitude > 1.0e-12)) {
        // The sharpness vectors cancelled: the product is the uniform lobe
        // of the two heights dimmed by both falloffs.
        const DVec3 axis = safe_unit_or(to_dvec(first.axis), {0.0, 0.0, 1.0});
        return Lobe{to_vec3(axis), 0.0f,
                    to_f32(first_amplitude * second_amplitude *
                           safe_exp(-first_sharpness - second_sharpness))};
    }
    const DVec3 axis{summed.x / magnitude, summed.y / magnitude, summed.z / magnitude};
    return Lobe{to_vec3(axis), to_f32(magnitude),
                to_f32(first_amplitude * second_amplitude *
                       safe_exp(magnitude - first_sharpness - second_sharpness))};
}

f32 dot(const Lobe& first, const Lobe& second) {
    const f64 first_sharpness = static_cast<f64>(finite_or_zero(first.sharpness));
    const f64 second_sharpness = static_cast<f64>(finite_or_zero(second.sharpness));
    const f64 first_amplitude = static_cast<f64>(finite_or_zero(first.amplitude));
    const f64 second_amplitude = static_cast<f64>(finite_or_zero(second.amplitude));

    DVec3 summed{};
    const f64 magnitude = summed_sharpness_length(first, second, summed);
    const f64 amplitudes = first_amplitude * second_amplitude;
    if (!(magnitude > 1.0e-12)) {
        // The product lobe is uniform here, and a uniform lobe of height h
        // integrates to 4*pi*h.
        return to_f32(4.0 * kPi * amplitudes * safe_exp(-first_sharpness - second_sharpness));
    }
    return to_f32(kTwoPi * amplitudes *
                  safe_exp(magnitude - first_sharpness - second_sharpness) *
                  (-std::expm1(-2.0 * magnitude)) / magnitude);
}

Lobe convolve(const Lobe& lobe, const Lobe& kernel) {
    const f64 sharpness = static_cast<f64>(finite_or_zero(lobe.sharpness));
    const f64 kernel_sharpness = static_cast<f64>(finite_or_zero(kernel.sharpness));
    const f64 amplitude = static_cast<f64>(finite_or_zero(lobe.amplitude));
    const f64 kernel_amplitude = static_cast<f64>(finite_or_zero(kernel.amplitude));
    const DVec3 axis = safe_unit_or(to_dvec(lobe.axis), {0.0, 0.0, 1.0});

    const f64 sum = sharpness + kernel_sharpness;
    if (sum == 0.0) {
        if (sharpness == 0.0 && kernel_sharpness == 0.0) {
            // Two uniform lobes convolve to the uniform lobe of 4*pi times
            // the product of the heights.
            return Lobe{to_vec3(axis), 0.0f, to_f32(4.0 * kPi * amplitude * kernel_amplitude)};
        }
        // Sharpnesses that cancel have no lobe of this form; the zero lobe
        // is the safe stand-in.
        return Lobe{to_vec3(axis), 0.0f, 0.0f};
    }
    return Lobe{to_vec3(axis), to_f32(sharpness * kernel_sharpness / sum),
                to_f32(kTwoPi * amplitude * kernel_amplitude / sum)};
}

Lobe from_moment(const Vec3& moment, f32 value) {
    return lobe_from_moment_d(to_dvec(moment), static_cast<f64>(finite_or_zero(value)));
}

Lobe add(const Lobe& first, const Lobe& second) {
    const f64 first_sharpness = static_cast<f64>(finite_or_zero(first.sharpness));
    const f64 second_sharpness = static_cast<f64>(finite_or_zero(second.sharpness));
    const DVec3 first_axis = to_dvec(first.axis);
    const DVec3 second_axis = to_dvec(second.axis);
    const f64 first_factor = moment_factor(first_sharpness);
    const f64 second_factor = moment_factor(second_sharpness);
    const DVec3 first_moment{first_axis.x * first_factor, first_axis.y * first_factor,
                             first_axis.z * first_factor};
    const DVec3 second_moment{second_axis.x * second_factor, second_axis.y * second_factor,
                              second_axis.z * second_factor};
    const f64 first_weight = integral_d(first_sharpness, static_cast<f64>(finite_or_zero(first.amplitude)));
    const f64 second_weight = integral_d(second_sharpness, static_cast<f64>(finite_or_zero(second.amplitude)));
    const f64 total_weight = first_weight + second_weight;
    if (!(std::fabs(total_weight) > 0.0) || !std::isfinite(total_weight)) {
        return Lobe{Vec3{0.0f, 0.0f, 1.0f}, 0.0f, 0.0f};
    }
    const DVec3 moment{(first_moment.x * first_weight + second_moment.x * second_weight) / total_weight,
                       (first_moment.y * first_weight + second_moment.y * second_weight) / total_weight,
                       (first_moment.z * first_weight + second_moment.z * second_weight) / total_weight};
    return lobe_from_moment_d(moment, total_weight);
}

f32 cone_angle(const Lobe& lobe) {
    const f64 sharpness = static_cast<f64>(finite_or_zero(lobe.sharpness));
    if (!(sharpness > 0.0)) {
        return static_cast<f32>(kPi);
    }
    const f64 angle = std::sqrt(2.0 / sharpness);
    return to_f32(std::min(angle, kPi));
}

f32 dot_cosine_lobe(const Lobe& lobe, const Vec3& normal) {
    const f64 sharpness = static_cast<f64>(finite_or_zero(lobe.sharpness));
    if (!(sharpness > 0.0)) {
        // The uniform normalized lobe answers every normal with a quarter.
        return 0.25f;
    }
    const f64 cosine = clamp_cosine(dot_d(to_dvec(lobe.axis), to_dvec(normal)));

    constexpr f64 kC0 = 0.36;
    constexpr f64 kC1 = 0.25 / kC0;
    const f64 exponential = safe_exp(-sharpness);
    const f64 exponential_squared = exponential * exponential;
    const f64 reciprocal = 1.0 / sharpness;

    const f64 scale = 1.0 + 2.0 * exponential_squared - reciprocal;
    const f64 bias = (exponential - exponential_squared) * reciprocal - exponential_squared;

    const f64 root = std::sqrt(std::max(0.0, 1.0 - scale));
    const f64 weighted = kC0 * cosine;
    const f64 allowance = kC1 * root;
    f64 shaped = 0.0;
    if (root > 1.0e-12 && std::fabs(weighted) <= allowance) {
        const f64 sum = weighted + allowance;
        shaped = sum * sum / root;
    } else {
        shaped = static_cast<f64>(clamp01(static_cast<f32>(cosine)));
    }
    return to_f32(scale * shaped + bias);
}

Lobe clamped_cosine_lobe(const Vec3& normal) {
    const DVec3 axis = safe_unit_or(to_dvec(normal), {0.0, 0.0, 1.0});
    return Lobe{to_vec3(axis), 2.133f, 1.17f};
}

Lobe hemisphere_lobe(const Vec3& normal) {
    const DVec3 axis = safe_unit_or(to_dvec(normal), {0.0, 0.0, 1.0});
    constexpr f64 kSharpness = 0.81;
    const f64 amplitude = kSharpness / (-std::expm1(-2.0 * kSharpness));
    return Lobe{to_vec3(axis), static_cast<f32>(kSharpness), to_f32(amplitude)};
}

Lobe bent_normal_ao_lobe(const Vec3& bent_normal, f32 ambient_occlusion) {
    const DVec3 axis = safe_unit_or(to_dvec(bent_normal), {0.0, 0.0, 1.0});
    const f64 occlusion = static_cast<f64>(clamp01(ambient_occlusion));
    if (!(occlusion > 0.0)) {
        return Lobe{to_vec3(axis), 0.0f, 0.0f};
    }
    constexpr f64 kHemisphereSharpness = 0.81;
    const f64 amplitude = kHemisphereSharpness / (-std::expm1(-2.0 * kHemisphereSharpness));
    const f64 sharpness = (0.75 + 1.25 * std::sqrt(1.0 - occlusion)) / occlusion;
    return Lobe{to_vec3(axis), to_f32(sharpness), to_f32(amplitude)};
}

} // namespace whale::orb
