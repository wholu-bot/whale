#include "whale/refrac/Refrac.h"

#include <algorithm>
#include <cmath>

namespace whale::refrac {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 safemax(f32 value, f32 floor_value) {
    return std::fmax(finite_or_zero(value), floor_value);
}

} // namespace

Vec3 reflect(const Vec3& incident, const Vec3& normal) {
    Vec3 direction{finite_or_zero(incident.x), finite_or_zero(incident.y),
                   finite_or_zero(incident.z)};
    Vec3 surface_normal{finite_or_zero(normal.x), finite_or_zero(normal.y),
                        finite_or_zero(normal.z)};
    const f32 incident_length = std::sqrt(direction.x * direction.x + direction.y * direction.y +
                                          direction.z * direction.z);
    const f32 normal_length = std::sqrt(surface_normal.x * surface_normal.x +
                                        surface_normal.y * surface_normal.y +
                                        surface_normal.z * surface_normal.z);
    if (!(incident_length > 1.0e-9f) || !(normal_length > 1.0e-9f)) {
        // Nothing to reflect about: answer with the incident direction, so a
        // degenerate input still returns a usable vector.
        return direction * (1.0f / safemax(incident_length, 1.0e-9f));
    }
    direction = direction * (1.0f / incident_length);
    surface_normal = surface_normal * (1.0f / normal_length);
    const f32 cosine = dot(direction, surface_normal);
    return direction - surface_normal * (2.0f * cosine);
}

bool can_refract(f32 cosine, f32 eta) {
    const f32 index = safemax(eta, 1.0e-4f);
    const f32 c = std::clamp(finite_or_zero(cosine), -1.0f, 1.0f);
    const f32 transmitted_squared = 1.0f - index * index * (1.0f - c * c);
    return transmitted_squared >= 0.0f;
}

RefractResult refract(const Vec3& incident, const Vec3& normal, f32 eta) {
    RefractResult result;
    Vec3 direction{finite_or_zero(incident.x), finite_or_zero(incident.y),
                   finite_or_zero(incident.z)};
    Vec3 surface_normal{finite_or_zero(normal.x), finite_or_zero(normal.y),
                        finite_or_zero(normal.z)};
    const f32 incident_length = std::sqrt(direction.x * direction.x + direction.y * direction.y +
                                          direction.z * direction.z);
    const f32 normal_length = std::sqrt(surface_normal.x * surface_normal.x +
                                        surface_normal.y * surface_normal.y +
                                        surface_normal.z * surface_normal.z);
    if (!(incident_length > 1.0e-9f) || !(normal_length > 1.0e-9f)) {
        result.direction = direction * (1.0f / safemax(incident_length, 1.0e-9f));
        return result;
    }
    direction = direction * (1.0f / incident_length);
    surface_normal = surface_normal * (1.0f / normal_length);
    const f32 index = safemax(eta, 1.0e-4f);

    // `direction` points toward the surface and `normal` points back toward the
    // side it came from, so the transmitted vector continues on the far side.
    const f32 cosine = dot(direction, surface_normal);
    const f32 transmitted_squared = 1.0f - index * index * (1.0f - cosine * cosine);

    if (transmitted_squared < 0.0f) {
        // The ray cannot cross: total internal reflection. Answer with the
        // reflected direction and say so, so the caller does not blend twice.
        result.direction = reflect(direction, surface_normal);
        result.total_internal_reflection = true;
        return result;
    }

    result.direction = direction * index -
                       surface_normal * (index * cosine + std::sqrt(transmitted_squared));
    // The formula is only unit-length to within float error; normalize so a
    // caller that chains refractions does not drift.
    const f32 length = std::sqrt(result.direction.x * result.direction.x +
                                 result.direction.y * result.direction.y +
                                 result.direction.z * result.direction.z);
    if (length > 1.0e-9f) {
        result.direction = result.direction * (1.0f / length);
    }
    return result;
}

f32 bilateral_tolerance(f32 depth_slope_x, f32 depth_slope_y) {
    // The tolerance is the steepest of the surface's own depth gradient, which
    // is what lets a wave's near edge be accepted without accepting the cliff
    // behind it.
    return std::max(std::fabs(finite_or_zero(depth_slope_x)),
                    std::fabs(finite_or_zero(depth_slope_y)));
}

BilateralResult bilateral_depth(const DepthGather& gather, Vec2 texel, f32 surface_depth,
                               f32 tolerance) {
    BilateralResult result;

    // The fractional texel position, clamped into [0, 1) so a texel sitting
    // exactly on a boundary does not wrap.
    const f32 fx = std::clamp(finite_or_zero(texel.x) - std::floor(finite_or_zero(texel.x)), 0.0f,
                              1.0f - 1.0e-7f);
    const f32 fy = std::clamp(finite_or_zero(texel.y) - std::floor(finite_or_zero(texel.y)), 0.0f,
                              1.0f - 1.0e-7f);

    // Standard bilinear weights. They sum to one by construction, so a uniform
    // accepted field reconstructs to itself.
    result.weights[0] = (1.0f - fx) * fy;
    result.weights[1] = fx * fy;
    result.weights[2] = fx * (1.0f - fy);
    result.weights[3] = (1.0f - fx) * (1.0f - fy);

    const f32 surface = std::fmax(finite_or_zero(surface_depth), 0.0f);
    const f32 window = std::fmax(finite_or_zero(tolerance), 0.0f);

    // A tap survives when it describes something at or behind the surface, and
    // when it describes see-through material at all.
    for (usize i = 0; i < 4u; ++i) {
        const f32 tap = std::fmax(finite_or_zero(gather.depth(i)), 0.0f);
        if (!gather.is_refractive[i] || tap + window < surface) {
            result.weights[i] = 0.0f;
        }
    }

    f32 sum = 0.0f;
    for (const f32 weight : result.weights) {
        sum += weight;
    }
    if (!(sum > 1.0e-5f)) {
        // Nothing usable: report the failure rather than dividing by a number
        // that would turn a mask of zeros into a single bogus sample.
        result.weights = {0.0f, 0.0f, 0.0f, 0.0f};
        result.valid = false;
        return result;
    }

    const f32 inverse_sum = 1.0f / sum;
    for (f32& weight : result.weights) {
        weight *= inverse_sum;
    }

    f32 reconstructed = 0.0f;
    for (usize i = 0; i < 4u; ++i) {
        reconstructed += std::fmax(finite_or_zero(gather.depth(i)), 0.0f) * result.weights[i];
    }
    result.scene_depth = reconstructed;
    result.valid = true;
    return result;
}

} // namespace whale::refrac