#include "whale/cowl/Cowl.h"

#include <algorithm>
#include <cmath>

namespace whale::cowl {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

// A physical length: non-finite reads as nothing there, negative as zero.
f32 clean_length(f32 value) { return std::max(0.0f, finite_or_zero(value)); }

Vec2 clean_vec2(Vec2 value) { return {finite_or_zero(value.x), finite_or_zero(value.y)}; }

Vec3 clean_vec3(Vec3 value) {
    return {finite_or_zero(value.x), finite_or_zero(value.y), finite_or_zero(value.z)};
}

// The no-crossing answer of the cylinder test: a height a tube of any sane
// length cannot reach, so every comparison against the rim reads "past it".
f32 no_hit_height(f32 barrel_length) { return barrel_length - 1.0e20f; }

// |CoC| below this many pixels is a point, not a disc: the factor that would
// map its pixel offsets onto the rim plane is a division by a whisper, and
// the disc it describes is smaller than any pixel it could darken.
constexpr f32 kPointCocPixels = 1.0e-6f;

struct FlagAngles {
    f32 sin_pitch = 0.0f;
    f32 cos_pitch = 1.0f;
    f32 sin_roll = 0.0f;
    f32 cos_roll = 1.0f;
};

FlagAngles flag_angles(const MatteBoxFlag& flag) {
    const f32 pitch = finite_or_zero(flag.pitch);
    const f32 roll = finite_or_zero(flag.roll);
    return {std::sin(pitch), std::cos(pitch), std::sin(roll), std::cos(roll)};
}

} // namespace

f32 cylinder_hit_height(Vec2 ray_origin_xy, Vec3 ray_direction, f32 barrel_radius,
                        f32 barrel_length) {
    const f32 radius = clean_length(barrel_radius);
    const f32 length = clean_length(barrel_length);
    const Vec2 origin = clean_vec2(ray_origin_xy);
    const Vec3 direction = clean_vec3(ray_direction);

    // The ray against the circle in the aperture plane: |origin + t*dir_xy|
    // equals the radius at two heights, and the crossing that matters is the
    // one the ray reaches first on its way out -- read as a height along the
    // axis, t * dir.z, because the origin already sits in the aperture plane.
    const Vec2 dir_xy{direction.x, direction.y};
    const f32 a = dot(dir_xy, dir_xy);
    if (!(a > 0.0f)) {
        // Running along the axis: the circle is never crossed, inside or out.
        return no_hit_height(length);
    }
    const f32 b = 2.0f * dot(dir_xy, origin);
    const f32 c = dot(origin, origin) - radius * radius;
    const f32 determinant = b * b - 4.0f * a * c;
    if (!std::isfinite(determinant) || determinant < 0.0f) {
        return no_hit_height(length);
    }

    const f32 root = std::sqrt(determinant);
    const f32 inv_2a = 1.0f / (2.0f * a);
    const f32 t1 = (-b + root) * inv_2a;
    const f32 t2 = (-b - root) * inv_2a;

    // The lower of the two forward crossings' heights, with a backwards or
    // absent crossing standing in at the sentinel height.
    const f32 height1 = t1 > 0.0f ? t1 * direction.z : 1.0e20f;
    const f32 height2 = t2 > 0.0f ? t2 * direction.z : 1.0e20f;
    const f32 hit = length - std::min(height1, height2);
    return std::isfinite(hit) ? hit : no_hit_height(length);
}

BarrelProjection project_barrel(const Barrel& barrel, Vec2 bokeh_centre_clip, f32 coc_radius,
                                f32 focus, f32 coc_infinity_radius) {
    const f32 radius = clean_length(barrel.radius);
    const f32 length = clean_length(barrel.length);
    const Vec2 sensor{clean_length(barrel.sensor_size.x), clean_length(barrel.sensor_size.y)};
    const f32 aperture = clean_length(barrel.aperture);
    const f32 image_distance = clean_length(barrel.lens_image_distance);
    const Vec2 clip = clean_vec2(bokeh_centre_clip);
    const f32 coc = finite_or_zero(coc_radius);
    const f32 coc_infinity = clean_length(coc_infinity_radius);
    const f32 focus_distance = clean_length(focus);

    // The sample depth behind the CoC, inverted from the thin-lens shape: a
    // CoC at its infinity value is a sample infinitely far away, where the
    // disc at the rim keeps the aperture's own radius. Everywhere else the
    // radius shrinks by the barrel radius over the sample depth.
    f32 radius_at_rim = 0.5f * aperture;
    if (coc_infinity > 0.0f) {
        const f32 denominator = 1.0f - coc / coc_infinity;
        if (denominator != 0.0f) {
            const f32 sample_depth = focus_distance / denominator;
            if (sample_depth != 0.0f && std::isfinite(sample_depth)) {
                const f32 shrunk = radius_at_rim * (1.0f - radius / sample_depth);
                if (std::isfinite(shrunk)) {
                    radius_at_rim = shrunk;
                }
            }
        }
    }

    // The factor is negative by construction -- a ratio over the CoC's
    // magnitude -- for foreground and background alike.
    const f32 magnitude = std::fabs(coc);
    f32 factor = magnitude > kPointCocPixels ? -radius_at_rim / magnitude : 0.0f;
    if (!std::isfinite(factor)) {
        factor = 0.0f;
    }

    // The centre rides the chief ray out to the rim plane: the sensor offset
    // of the disc centre, scaled by how far the rim sits along the image
    // distance, mirrored by the lens.
    const f32 image_scale = image_distance > 0.0f ? length / image_distance : 0.0f;
    const f32 scale = std::isfinite(image_scale) ? image_scale : 0.0f;
    const Vec2 centre{-clip.x * sensor.x * 0.5f * scale, -clip.y * sensor.y * 0.5f * scale};
    return {clean_vec2(centre), factor};
}

Vec2 barrel_end_position(Vec2 pixel_offset, const BarrelProjection& projection) {
    const Vec2 centre = clean_vec2(projection.centre_at_barrel_end);
    const Vec2 offset = clean_vec2(pixel_offset);
    const f32 factor = finite_or_zero(projection.factor);
    return clean_vec2(centre + offset * factor);
}

f32 barrel_visibility(Vec2 pixel_offset, const BarrelProjection& projection, f32 barrel_radius) {
    const f32 radius = clean_length(barrel_radius);
    const Vec2 sample = barrel_end_position(pixel_offset, projection);
    return dot(sample, sample) < radius * radius ? 1.0f : 0.0f;
}

f32 matte_box_flag_visibility(Vec3 ray_origin, Vec3 ray_direction, f32 barrel_radius,
                              f32 barrel_length, const MatteBoxFlag& flag) {
    const f32 length = clean_length(flag.plane_length);
    if (!(length > 0.0f)) {
        return 1.0f;
    }
    const f32 radius = clean_length(barrel_radius);
    const f32 rim = clean_length(barrel_length);
    const Vec3 origin = clean_vec3(ray_origin);
    const Vec3 direction = clean_vec3(ray_direction);
    const FlagAngles angles = flag_angles(flag);

    // The panel's plane: the normal at the flag's pitch and roll, through the
    // hinge line where the panel leaves the rim.
    const Vec3 normal{angles.cos_roll * angles.sin_pitch, angles.sin_roll * angles.sin_pitch,
                      angles.cos_pitch};
    const f32 plane_distance = angles.sin_pitch * radius + angles.cos_pitch * rim;

    const f32 hit_angle = dot(normal, direction);
    if (hit_angle == 0.0f || !std::isfinite(hit_angle)) {
        return 1.0f;
    }
    const f32 hit = (-dot(normal, origin) + plane_distance) / hit_angle;
    if (!(hit > 0.0f)) {
        return 1.0f;
    }

    // Taken only where the plane is met between the rim and the far edge --
    // beyond the edge the panel has already ended, this side of the rim the
    // ray is still inside the tube.
    const f32 hit_z = origin.z + hit * direction.z;
    const bool occluded = rim < hit_z && hit_z < rim + angles.sin_pitch * length;
    return occluded ? 0.0f : 1.0f;
}

ProjectedMatteBoxFlag project_matte_box_flag(Vec3 object_direction, f32 barrel_radius,
                                             f32 barrel_length, const MatteBoxFlag& flag) {
    const f32 radius = clean_length(barrel_radius);
    const f32 rim = clean_length(barrel_length);
    const f32 length = clean_length(flag.plane_length);
    const FlagAngles angles = flag_angles(flag);
    const Vec3 direction = clean_vec3(object_direction);

    // The flag's far corner: inset from the rim radius by the panel's reach
    // along its plane, and forward of the rim by the same reach's axial part.
    const Vec3 flag_point{angles.cos_roll * (radius - angles.cos_pitch * length),
                          angles.sin_roll * (radius - angles.cos_pitch * length),
                          rim + length * angles.sin_pitch};

    // Walk that corner back along the object's direction to the rim plane. A
    // direction with no forward component never arrives; the walk is skipped
    // and the corner itself stands in.
    f32 step = 0.0f;
    if (direction.z != 0.0f) {
        const f32 candidate = (length * angles.sin_pitch) / direction.z;
        if (std::isfinite(candidate)) {
            step = candidate;
        }
    }
    const Vec3 projected = flag_point - direction * step;
    const Vec2 barrel_point = clean_vec2({projected.x, projected.y});

    // The projected edge runs across the normal, along the panel: this is the
    // normal crossed with the barrel axis, which needs only the normal's xy.
    const Vec2 edge_direction{angles.sin_roll * angles.sin_pitch,
                              -angles.cos_roll * angles.sin_pitch};
    return {barrel_point, clean_vec2(edge_direction)};
}

f32 projected_matte_box_flag_visibility(Vec2 sample_position_at_barrel_end,
                                        const ProjectedMatteBoxFlag& flag) {
    const Vec2 sample = clean_vec2(sample_position_at_barrel_end);
    const Vec2 point = clean_vec2(flag.barrel_point);
    const Vec2 edge = clean_vec2(flag.edge_direction);

    // Which side of the edge line the sample sits on, as a signed cross: the
    // hinge side reads negative and is taken, the far side positive and seen,
    // and the line itself counts as taken.
    const Vec2 delta = sample - point;
    const f32 angle = delta.x * edge.y - delta.y * edge.x;
    return angle > 0.0f ? 1.0f : 0.0f;
}

} // namespace whale::cowl
