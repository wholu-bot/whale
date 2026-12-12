#include "whale/rebound/Rebound.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace whale::rebound {
namespace {

constexpr f64 kPi = 3.14159265358979323846;

// The fence the rescale's denominators carry: a share that small would turn
// the albedo term into an amplifier, so it is read as this instead.
constexpr f64 kDenominatorFence = 1.0e-5;

f64 finite_or_zero(f64 value) { return std::isfinite(value) ? value : 0.0; }
f64 finite_or_zero(f32 value) { return finite_or_zero(static_cast<f64>(value)); }

f64 clamp01(f64 value) { return std::clamp(finite_or_zero(value), 0.0, 1.0); }

// A double rounded to float without ever producing a non-finite float.
f32 to_f32(f64 value) {
    if (std::isnan(value)) {
        return 0.0f;
    }
    constexpr f64 kMax = static_cast<f64>(std::numeric_limits<f32>::max());
    return static_cast<f32>(std::clamp(value, -kMax, kMax));
}

// A 3-vector in double precision, with non-finite components read as zero, so
// the specular geometry keeps its digits and cannot overflow a float square.
struct DVec3 {
    f64 x = 0.0;
    f64 y = 0.0;
    f64 z = 0.0;
};

DVec3 clean(const Vec3& value) {
    return {finite_or_zero(value.x), finite_or_zero(value.y), finite_or_zero(value.z)};
}

f64 dot_d(const DVec3& first, const DVec3& second) {
    return first.x * second.x + first.y * second.y + first.z * second.z;
}

// A unit vector along `value`, or `fallback` when there is no direction to
// speak of.
DVec3 unit_or(const DVec3& value, const DVec3& fallback) {
    const f64 magnitude = std::sqrt(dot_d(value, value));
    if (!(magnitude > 1.0e-12)) {
        return fallback;
    }
    return {value.x / magnitude, value.y / magnitude, value.z / magnitude};
}

// Both shares take an already-clamped occlusion factor, so every root and
// power below is of a number in [0, 1].
f64 bounce0_d(f64 occlusion) {
    // ao * (1 + (1 - ao) / (2 * sqrt(sqrt(1 - ao)))) with the quotient folded
    // to (1 - ao)^(3/4) / 2: identical for ao < 1, and at ao = 1 it takes the
    // limit the quotient hides, which is exactly one instead of 0/0.
    if (occlusion >= 1.0) {
        return 1.0;
    }
    return occlusion * (1.0 + 0.5 * std::pow(1.0 - occlusion, 0.75));
}

f64 bounce1_d(f64 occlusion) {
    constexpr f64 kScale = 27.576937094210385;
    constexpr f64 kDecay = 3.3364392003423804;
    return kScale * occlusion * std::pow(1.0 - occlusion, 1.5) *
           std::exp(-kDecay * std::sqrt(std::sqrt(occlusion)));
}

f64 channel_rescale(f64 diffuse, f64 first, f64 second, f64 tau) {
    return first + diffuse / std::max(1.0 - diffuse * tau, kDenominatorFence) * second;
}

// A cone half-angle or an axis separation, as a magnitude in double.
f64 clean_angle(f32 value) { return std::max(0.0, finite_or_zero(value)); }

f64 cone_cone_d(f64 first, f64 second, f64 separation) {
    const f64 wider = std::max(first, second);
    const f64 narrower = std::min(first, second);
    const f64 difference = wider - narrower;
    if (!(narrower > 0.0)) {
        // A zero-width cone is a ray: it meets the other cone exactly when its
        // axis falls inside it, and the ramp between the cones has no width
        // left to soften.
        return separation <= wider ? 1.0 : 0.0;
    }
    // The crossing runs from the cones nesting (separation at the difference
    // of the half-angles) to their pulling apart (separation at the sum); the
    // run's width is the sum less the difference, twice the narrower cone.
    const f64 run = first + second - difference;
    const f64 x = 1.0 - std::clamp((separation - difference) / run, 0.0, 1.0);
    // The Hermite smoothstep of the remaining overlap.
    return x * x * (3.0 - 2.0 * x);
}

} // namespace

f32 bounce0_rescale(f32 ambient_occlusion) {
    return to_f32(bounce0_d(clamp01(finite_or_zero(ambient_occlusion))));
}

f32 bounce1_rescale(f32 ambient_occlusion) {
    return to_f32(bounce1_d(clamp01(finite_or_zero(ambient_occlusion))));
}

Vec3 distant_illumination_rescale(Vec3 diffuse, f32 ambient_occlusion) {
    const f64 occlusion = clamp01(finite_or_zero(ambient_occlusion));
    const f64 first = bounce0_d(occlusion);
    const f64 second = bounce1_d(occlusion);
    const f64 tau = 1.0 - second / std::max(1.0 - first, kDenominatorFence);
    return Vec3{to_f32(channel_rescale(finite_or_zero(diffuse.x), first, second, tau)),
                to_f32(channel_rescale(finite_or_zero(diffuse.y), first, second, tau)),
                to_f32(channel_rescale(finite_or_zero(diffuse.z), first, second, tau))};
}

f32 cone_cone_intersection(f32 first, f32 second, f32 separation) {
    return to_f32(cone_cone_d(clean_angle(first), clean_angle(second), clean_angle(separation)));
}

f32 specular_occlusion(Vec3 normal, f32 roughness, f32 ambient_occlusion, Vec3 view,
                       Vec3 bent_normal_occlusion) {
    const f64 occlusion = clamp01(finite_or_zero(ambient_occlusion));
    // The reflection cone never narrows below a tenth of the hemisphere, the
    // same floor the unoccluded cone's fade is measured against below.
    const f64 reflection_angle = std::max(finite_or_zero(roughness), 0.1) * kPi;
    const f64 unoccluded_angle = occlusion * kPi;

    // The reflection of the incoming view direction about the normal:
    // reflect(-view, normal), with both directions read as unit vectors.
    const DVec3 unit_normal = unit_or(clean(normal), {0.0, 0.0, 1.0});
    const DVec3 unit_view = unit_or(clean(view), {0.0, 0.0, 1.0});
    const DVec3 incident{-unit_view.x, -unit_view.y, -unit_view.z};
    const f64 incident_dot = dot_d(unit_normal, incident);
    const DVec3 reflection{incident.x - 2.0 * incident_dot * unit_normal.x,
                           incident.y - 2.0 * incident_dot * unit_normal.y,
                           incident.z - 2.0 * incident_dot * unit_normal.z};

    // The bent vector's length is the occlusion factor, so this quotient is
    // the cosine between the bent direction and the reflection, fenced where
    // the factor itself is too small to divide by.
    const f64 cosine = std::clamp(
        dot_d(clean(bent_normal_occlusion), reflection) / std::max(occlusion, 0.001), -1.0, 1.0);
    const f64 angle_between = std::acos(cosine);

    f64 result = cone_cone_d(reflection_angle, unoccluded_angle, angle_between);
    // Close to full occlusion the bent direction is mostly noise, so the
    // answer fades out across the last fraction of the unoccluded cone.
    result *= clamp01((unoccluded_angle - 0.1) / 0.2);
    return to_f32(result);
}

} // namespace whale::rebound
