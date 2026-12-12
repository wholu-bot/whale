#include "whale/parallax/Parallax.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace whale::parallax {
namespace {

bool finite_vec(const Vec3& value) {
    return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
}

// The exit parameter along one axis of the unit box: the furthest of the two
// plane intersections along the axis, `max((-1 - pos), (1 - pos)) / dir`.
// A zero direction never exits through this pair of faces, so its exit is
// +infinity and the axis does not limit the overall exit.
f32 axis_exit(f32 direction, f32 pos) {
    if (direction == 0.0f) {
        return std::numeric_limits<f32>::infinity();
    }
    const f32 inv = 1.0f / direction;
    return std::max(inv * (-1.0f - pos), inv * (1.0f - pos));
}

// The exit parameter from `local_pos` in the unit box along `local_direction`:
// the closest of the three per-axis exits. The caller screens out a zero or
// non-finite local direction, for which no axis exit exists.
f32 box_exit(const Vec3& local_direction, const Vec3& local_pos) {
    return std::min(axis_exit(local_direction.x, local_pos.x),
                    std::min(axis_exit(local_direction.y, local_pos.y),
                             axis_exit(local_direction.z, local_pos.z)));
}

f32 smoothstep01(f32 x) {
    const f32 t = std::clamp(x, 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

// The shared walk behind the two box lookups: the exit parameter is solved
// in local unit space and applied to the world ray as-is, and the hit is
// returned relative to the capture centre plus offset. `floor_parameter`
// floors the exit before the walk (the diffuse variant); the caller has
// already screened the local direction.
Vec3 box_walk(const Vec3& direction, const Vec3& world_position, const Vec3& capture_position,
              const Vec3& local_direction, const Vec3& box_local_pos, const Vec3& capture_offset,
              f32 floor_parameter) {
    f32 parameter = box_exit(local_direction, box_local_pos);
    parameter = std::max(parameter, floor_parameter);
    const Vec3 hit = world_position + direction * parameter;
    return hit - (capture_position + capture_offset);
}

bool usable_local_direction(const Vec3& local_direction) {
    return finite_vec(local_direction) &&
           !(local_direction.x == 0.0f && local_direction.y == 0.0f && local_direction.z == 0.0f);
}

} // namespace

Vec3 Mat3::apply(const Vec3& value) const {
    return Vec3{dot(row_x, value), dot(row_y, value), dot(row_z, value)};
}

f32 manhattan_distance_to_box(const Vec3& mins, const Vec3& maxs, const Vec3& point) {
    // Per axis: the excess past the near face when below it, plus the excess
    // past the far face when above it. Summed over the axes this is the L1
    // distance to the box -- clamp the point into the box and the per-axis
    // differences are exactly these excesses -- not the Euclidean length of
    // the difference vector.
    const f32 axes_min[3] = {mins.x, mins.y, mins.z};
    const f32 axes_max[3] = {maxs.x, maxs.y, maxs.z};
    const f32 axes_pt[3] = {point.x, point.y, point.z};
    f32 distance = 0.0f;
    for (int axis = 0; axis < 3; ++axis) {
        if (axes_pt[axis] < axes_min[axis]) {
            distance += std::fabs(axes_pt[axis] - axes_min[axis]);
        }
        if (axes_pt[axis] > axes_max[axis]) {
            distance += std::fabs(axes_pt[axis] - axes_max[axis]);
        }
    }
    return distance;
}

f32 box_capture_falloff(const Vec3& local_pos, const Vec3& extents, f32 transition_distance,
                        f32 normal_adjust) {
    if (!finite_vec(local_pos) || !finite_vec(extents) || !std::isfinite(transition_distance) ||
        !std::isfinite(normal_adjust)) {
        return 0.0f;
    }
    // Shrink the box by the transition distance so the fade completes inside
    // the influence volume rather than straddling its boundary.
    const f32 shrink = 0.5f * (transition_distance + normal_adjust);
    const Vec3 shrunk{extents.x - shrink, extents.y - shrink, extents.z - shrink};
    const Vec3 mins{-shrunk.x, -shrunk.y, -shrunk.z};
    const f32 distance = manhattan_distance_to_box(mins, shrunk, local_pos);
    const f32 edge = std::max(0.7f * transition_distance, 0.0001f);
    return 1.0f - smoothstep01(distance / edge);
}

f32 sphere_capture_falloff(f32 normalized_distance) {
    if (!std::isfinite(normalized_distance)) {
        return 0.0f;
    }
    // The smoothstep written out so the edge order (full below 0.6, gone at
    // 1) does not depend on a reversed-edge smoothstep: saturating
    // `2.5*d - 1.5` maps [0.6, 1] onto [0, 1].
    const f32 t = std::clamp(2.5f * normalized_distance - 1.5f, 0.0f, 1.0f);
    return 1.0f - t * t * (3.0f - 2.0f * t);
}

Vec3 box_capture_lookup(const Vec3& reflection, const Vec3& world_position,
                        const Vec3& capture_position, const Mat3& world_to_local,
                        const Vec3& box_local_pos, const Vec3& capture_offset) {
    const Vec3 local_direction = world_to_local.apply(reflection);
    if (!usable_local_direction(local_direction) || !finite_vec(box_local_pos)) {
        return reflection;
    }
    return box_walk(reflection, world_position, capture_position, local_direction, box_local_pos,
                    capture_offset, -std::numeric_limits<f32>::infinity());
}

Vec3 box_capture_lookup_diffuse(const Vec3& normal, const Vec3& world_position,
                                const Vec3& capture_position, const Mat3& world_to_local,
                                const Vec3& box_local_pos, const Vec3& capture_offset) {
    const Vec3 local_direction = world_to_local.apply(normal);
    if (!usable_local_direction(local_direction) || !finite_vec(box_local_pos)) {
        return normal;
    }
    return box_walk(normal, world_position, capture_position, local_direction, box_local_pos,
                    capture_offset, k_diffuse_min_parameter);
}

Vec3 sphere_capture_lookup(const Vec3& reflection, const Vec3& world_position,
                           const Vec3& capture_position, f32 radius, const Vec3& capture_offset) {
    const Vec3 local_position = world_position - capture_position;
    // Quadratic in the ray parameter with the leading coefficient fixed at
    // one: `reflection` is assumed unit, so a = dot(reflection, reflection)
    // is taken as 1 rather than computed.
    const f32 b = dot(reflection, local_position);
    const f32 c = dot(local_position, local_position) - radius * radius;
    const f32 determinant = b * b - c;
    if (!(determinant >= 0.0f)) {
        return reflection;
    }
    const f32 far_parameter = std::sqrt(determinant) - b;
    const Vec3 hit = world_position + reflection * far_parameter;
    return hit - (capture_position + capture_offset);
}

Vec3 ellipsoid_capture_lookup(const Vec3& reflection, const Vec3& world_position,
                              const Vec3& capture_position, const Mat3& world_to_local,
                              const Vec3& ellipsoid_local_pos, const Vec3& capture_offset) {
    const Vec3 local_direction = world_to_local.apply(reflection);
    // The general quadratic against the unit sphere in local space:
    // a = |local direction|^2, b = local pos . local direction,
    // c = |local pos|^2 - 1.
    const f32 a = dot(local_direction, local_direction);
    if (!std::isfinite(a) || !(a > 0.0f)) {
        return reflection;
    }
    const f32 b = dot(ellipsoid_local_pos, local_direction);
    const f32 c = dot(ellipsoid_local_pos, ellipsoid_local_pos) - 1.0f;
    const f32 determinant = b * b - a * c;
    if (!(determinant >= 0.0f)) {
        return reflection;
    }
    const f32 far_parameter = (std::sqrt(determinant) - b) / a;
    const Vec3 hit = world_position + reflection * far_parameter;
    return hit - (capture_position + capture_offset);
}

} // namespace whale::parallax
