#include "whale/relief/Relief.h"

#include <algorithm>
#include <cmath>

namespace whale::relief {
namespace {

// Below this, a cross product is a direction nobody should normalise.
constexpr f32 kMinArea = 1.0e-12f;

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 clamped_depth(const Eye& eye) {
    // A degenerate eye has no projection, so it reports no surface at all.
    return std::fmax(finite_or_zero(eye.near_plane), 1.0e-6f);
}

} // namespace

f32 linear_depth(const Eye& eye, f32 depth) {
    if (eye.depth_is_linear) {
        return std::fmax(finite_or_zero(depth), 0.0f);
    }
    // Normalized: zero at the near plane, one at the far plane. Inverting it is a
    // divide, and the two directions are exact inverses for any eye, which the
    // tests check rather than assume.
    const f32 near = clamped_depth(eye);
    const f32 far = std::fmax(finite_or_zero(eye.far_plane), near + 1.0e-6f);
    const f32 fraction = std::clamp(finite_or_zero(depth), 0.0f, 1.0f);
    return near * far / std::fmax(far - fraction * (far - near), 1.0e-9f);
}

f32 normalised_depth(const Eye& eye, f32 distance) {
    if (eye.depth_is_linear) {
        return std::fmax(finite_or_zero(distance), 0.0f);
    }
    const f32 near = clamped_depth(eye);
    const f32 far = std::fmax(finite_or_zero(eye.far_plane), near + 1.0e-6f);
    const f32 z = std::fmax(finite_or_zero(distance), near);
    return (far - near * far / z) / (far - near);
}

f32 sample_depth(const DepthField& field, ivec::IVec2 pixel) {
    if (field.width <= 0 || field.height <= 0 ||
        field.depth.size() !=
            static_cast<usize>(field.width) * static_cast<usize>(field.height)) {
        return 0.0f;
    }
    const int x = std::clamp(pixel.x, 0, field.width - 1);
    const int y = std::clamp(pixel.y, 0, field.height - 1);
    return field.depth[static_cast<usize>(y) * static_cast<usize>(field.width) +
                       static_cast<usize>(x)];
}

Vec3 view_position(const Eye& eye, const DepthField& field, ivec::IVec2 pixel, f32 distance) {
    const f32 tan_y = std::fmax(finite_or_zero(eye.tan_half_fov_y), 1.0e-9f);
    const f32 tan_x = tan_y * std::fmax(finite_or_zero(eye.aspect), 1.0e-9f);
    const f32 width = static_cast<f32>(std::max(field.width, 1));
    const f32 height = static_cast<f32>(std::max(field.height, 1));
    // Screen coordinates to eye ray: x grows right, y grows *down*, so the top of
    // the buffer is the top of the eye.
    const f32 ndc_x = (static_cast<f32>(pixel.x) + 0.5f) / width * 2.0f - 1.0f;
    const f32 ndc_y = 1.0f - (static_cast<f32>(pixel.y) + 0.5f) / height * 2.0f;
    const f32 z = std::fmax(finite_or_zero(distance), 0.0f);
    return Vec3{ndc_x * tan_x * z, ndc_y * tan_y * z, z};
}

bool read_forward_step(f32 left, f32 mid, f32 right) {
    // The smaller-magnitude step is the one that stays on the near surface. A tie
    // reads forward, so a flat neighbourhood keeps a stable choice.
    const f32 to_left = finite_or_zero(mid) - finite_or_zero(left);
    const f32 to_right = finite_or_zero(right) - finite_or_zero(mid);
    return std::fabs(to_right) <= std::fabs(to_left);
}

Vec3 reconstruct_normal(const DepthField& field, const Eye& eye, ivec::IVec2 pixel) {
    if (field.width <= 0 || field.height <= 0 ||
        field.depth.size() !=
            static_cast<usize>(field.width) * static_cast<usize>(field.height)) {
        return Vec3{0.0f, 0.0f, 0.0f};
    }
    // All five reads are converted to view distance first, so the steps that
    // decide the silhouette case are measured in the quantity the reconstruction
    // actually uses, rather than in a normalised range where a step near the far
    // plane is invisible.
    const f32 mid_z = linear_depth(eye, sample_depth(field, pixel));
    const f32 left_z = linear_depth(eye, sample_depth(field, ivec::IVec2{pixel.x - 1, pixel.y}));
    const f32 right_z = linear_depth(eye, sample_depth(field, ivec::IVec2{pixel.x + 1, pixel.y}));
    const f32 top_z = linear_depth(eye, sample_depth(field, ivec::IVec2{pixel.x, pixel.y - 1}));
    const f32 bottom_z = linear_depth(eye, sample_depth(field, ivec::IVec2{pixel.x, pixel.y + 1}));

    const Vec3 mid = view_position(eye, field, pixel, mid_z);

    // Which side of each axis to read. The smaller-magnitude step is the one that
    // stays on the surface being looked at: at a silhouette one step is small and
    // one crosses the edge into whatever is behind, and the small one belongs to
    // the near surface.
    const f32 to_left = mid_z - left_z;
    const f32 to_right = right_z - mid_z;
    const f32 to_top = mid_z - top_z;
    const f32 to_bottom = bottom_z - mid_z;
    const bool read_right = std::fabs(to_right) <= std::fabs(to_left);
    const bool read_bottom = std::fabs(to_bottom) <= std::fabs(to_top);

    // Build each edge from the neighbour that won, and flip it so it still points
    // along the pixel axis. Two things this buys over applying the winning step at
    // the opposite position:
    //
    //   * the edge's length is the neighbour's real length, so a smooth surface
    //     reconstructs exactly however steep it is. Applying the winning step at the
    //     other position systematically shortens (or lengthens) the edge by however
    //     much the two candidate steps differ, and on any slope they always differ;
    //   * the cross product's winding never depends on which side won, so the
    //     normal cannot flip sign between one texel and the next.
    const Vec3 right_edge = read_right
                                ? view_position(eye, field, ivec::IVec2{pixel.x + 1, pixel.y},
                                                right_z) -
                                      mid
                                : mid - view_position(eye, field, ivec::IVec2{pixel.x - 1, pixel.y},
                                                      left_z);
    const Vec3 down_edge = read_bottom
                               ? view_position(eye, field, ivec::IVec2{pixel.x, pixel.y + 1},
                                               bottom_z) -
                                     mid
                               : mid - view_position(eye, field, ivec::IVec2{pixel.x, pixel.y - 1},
                                                     top_z);

    const Vec3 area = cross(right_edge, down_edge);
    const f32 length = std::sqrt(area.x * area.x + area.y * area.y + area.z * area.z);
    if (!std::isfinite(length) || length < kMinArea) {
        // No local orientation: there is no surface here, and a caller screening
        // zero against the light is getting the right answer.
        return Vec3{0.0f, 0.0f, 0.0f};
    }
    return Vec3{area.x / length, area.y / length, area.z / length};
}

} // namespace whale::relief