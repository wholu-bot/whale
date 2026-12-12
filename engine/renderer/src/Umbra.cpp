#include "whale/umbra/Umbra.h"

#include <algorithm>
#include <cmath>

namespace whale::umbra {
namespace {

constexpr f32 kPi = 3.14159265358979323846f;

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

// The length of a vector.
f32 length_of(const Vec3& value) {
    return std::sqrt(value.x * value.x + value.y * value.y + value.z * value.z);
}

// The lateral extent of one world unit at this depth, in pixels, for each screen
// axis. This is the conversion that keeps the radius a distance: a texel on a near
// surface and a texel on a far one are not the same amount of world, and measuring
// in texels is what makes occlusion detach from geometry as the camera pulls back.
Vec2 pixels_per_world_unit(const relief::Eye& eye, const relief::DepthField& field, f32 depth) {
    const f32 tan_y = std::fmax(finite_or_zero(eye.tan_half_fov_y), 1.0e-9f);
    const f32 tan_x = tan_y * std::fmax(finite_or_zero(eye.aspect), 1.0e-9f);
    const f32 z = std::fmax(depth, 1.0e-9f);
    const f32 width = static_cast<f32>(std::max(field.width, 1));
    const f32 height = static_cast<f32>(std::max(field.height, 1));
    return Vec2{width / (2.0f * tan_x * z), height / (2.0f * tan_y * z)};
}

} // namespace

std::vector<Vec2> wedge_directions(u32 count) {
    std::vector<Vec2> directions;
    const u32 total = std::max(count, 1u);
    directions.reserve(total);
    // A half turn is enough: the opposite half is the same wedge from the other
    // side, so sampling both would spend the budget twice on the same geometry.
    for (u32 i = 0; i < total; ++i) {
        const f32 angle = kPi * static_cast<f32>(i) / static_cast<f32>(total);
        directions.push_back(Vec2{std::cos(angle), std::sin(angle)});
    }
    return directions;
}

f32 horizon_angle(const relief::DepthField& field, const relief::Eye& eye, ivec::IVec2 pixel,
                  const Vec3& shading_position, const Vec3& surface_normal, f32 direction_x,
                  f32 direction_y, f32 radius_world, f32 halo_scale) {
    const Vec2 scale = pixels_per_world_unit(eye, field, shading_position.z);
    const f32 offset_x = direction_x * radius_world * scale.x;
    const f32 offset_y = direction_y * radius_world * scale.y;
    // The wedge takes a sample either side of the shading point, so the offset is
    // applied in both directions and the pair is averaged later.
    f32 best = 0.0f;
    for (const f32 side : {-1.0f, 1.0f}) {
        const f32 sample_x_f = static_cast<f32>(pixel.x) + side * offset_x;
        const f32 sample_y_f = static_cast<f32>(pixel.y) + side * offset_y;
        // Bilinear-free nearest lookup: the sample is at a fractional position
        // because the offset is a world distance converted through the eye.
        const ivec::IVec2 sample_pixel{static_cast<i32>(std::floor(sample_x_f)),
                                       static_cast<i32>(std::floor(sample_y_f))};
        const f32 sample_depth = relief::linear_depth(eye, relief::sample_depth(field, sample_pixel));
        const Vec3 sample_position = relief::view_position(eye, field, sample_pixel, sample_depth);
        Vec3 delta = sample_position - shading_position;
        const f32 distance = length_of(delta);
        if (distance <= 1.0e-9f) {
            // The sample is the shading point: it can tell us nothing about what is
            // above it.
            continue;
        }
        // Halo: a sample across a silhouette is a sample of the background, so it is
        // attenuated by its distance rather than allowed to cast as much as a near
        // one would.
        const f32 halo = halo_scale > 0.0f
                             ? std::clamp(1.0f - distance * halo_scale, 0.0f, 1.0f)
                             : 1.0f;
        const f32 rise = dot(delta, surface_normal) / distance;
        best = std::fmax(best, std::clamp(rise, 0.0f, 1.0f) * halo);
    }
    // The elevation whose sine is `best`, clamped to the horizon. A sample level
    // with the surface gives an elevation of zero and blocks nothing.
    return std::asin(std::clamp(best, 0.0f, 1.0f));
}

Occlusion ambient_occlusion(const relief::DepthField& field, const relief::Eye& eye,
                             ivec::IVec2 pixel, const Params& params) {
    Occlusion result;
    if (field.width <= 0 || field.height <= 0 ||
        field.depth.size() !=
            static_cast<usize>(field.width) * static_cast<usize>(field.height)) {
        return result;
    }
    const u32 count = std::max(params.directions, 1u);
    const f32 radius = std::fmax(finite_or_zero(params.radius_world), 0.0f);
    if (radius <= 0.0f) {
        // No reach, so nothing is found: the sky is fully visible.
        return result;
    }

    const f32 depth = relief::linear_depth(eye, relief::sample_depth(field, pixel));
    const Vec3 shading_position = relief::view_position(eye, field, pixel, depth);
    Vec3 surface_normal{0.0f, 0.0f, -1.0f};
    if (params.use_surface_normal) {
        const Vec3 reconstructed = relief::reconstruct_normal(field, eye, pixel);
        // A reconstruction that found no local orientation falls back to the plane
        // facing the camera, which is wrong on a wall but never invents structure
        // that is not there.
        const bool found = length_of(reconstructed) > 0.5f;
        if (found) {
            surface_normal = reconstructed;
        }
    }

    const std::vector<Vec2> directions = wedge_directions(count);
    f32 visible = 0.0f;
    Vec3 unoccluded{0.0f, 0.0f, 0.0f};
    for (const Vec2& direction : directions) {
        // The wedge's own measurement is the horizon in this direction; the two
        // samples either side of the shading point are the wedge's two edges.
        const f32 elevation =
            horizon_angle(field, eye, pixel, shading_position, surface_normal, direction.x,
                          direction.y, radius, params.halo_scale);
        // Sky visible above that elevation, weighted by cosine: the sine of the
        // elevation. Level blocks nothing, at the horizon blocks everything.
        visible += 1.0f - std::sin(elevation);
        // The unoccluded direction is the direction of the surface's own normal,
        // pushed away from wherever the occlusion is -- the average of what is left.
        unoccluded.x += direction.x * (1.0f - std::sin(elevation));
        unoccluded.y += direction.y * (1.0f - std::sin(elevation));
    }
    result.factor = std::clamp(visible / static_cast<f32>(count), 0.0f, 1.0f);
    const f32 unoccluded_length = length_of(unoccluded);
    if (unoccluded_length > 1.0e-9f) {
        result.direction = Vec3{unoccluded.x / unoccluded_length, unoccluded.y / unoccluded_length,
                                unoccluded.z / unoccluded_length};
    }
    return result;
}

} // namespace whale::umbra