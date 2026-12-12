#pragma once

// Relief: the surface's shape, recovered from a depth buffer.
//
// A depth buffer stores a distance, and every screen-space effect that cares about
// a surface's shape -- ambient occlusion, screen-space reflections, deferred
// lighting, edge detection -- needs the surface's *normal*. When there is no
// normal buffer to sample, the normal has to come out of the depths around the
// pixel: unproject the pixel and its neighbours and take the cross product of the
// two local edges.
//
// That works, and it is fragile in exactly one place. A silhouette is a step in
// the depth buffer, and a naive centred difference across it averages a front
// surface with whatever is behind it, producing a normal that points at neither.
// The reference's answer is to take, in each axis, whichever of the two candidate
// steps has the *smaller magnitude*: the small step stays on the surface being
// looked at, and the large one crosses the edge into the background. The result is
// a normal that belongs to the front surface even where the front surface ends.
//
// Two other details decide whether the reconstruction is honest at all:
//
//   * unprojecting uses the eye the depth was rendered with. A depth is meaningless
//     without the field of view it was seen through, so the eye is part of the
//     input and not a default.
//   * a flat region, or a region whose neighbours are all at the same distance,
//     has no local orientation. It reports a zero normal rather than a
//     normalisation of a zero-length cross product, because a caller screening
//     zero against the light is getting the right answer: there is no surface.
//
// The tests generate depth from *known* geometry -- planes whose normals are
// written down before the buffer exists, and a sphere -- and then check the
// reconstruction against that geometry, which is the only way to tell a
// reconstruction bug from a test that was written to agree with the code.

#include "whale/core/Config.h"
#include "whale/math/Vec.h"

#include <vector>

namespace whale::relief {

// A depth buffer, row-major, one distance per pixel in the buffer's own
// convention. An empty buffer reports every pixel as unlit background.
struct DepthField {
    int width = 0;
    int height = 0;
    std::vector<f32> depth{};
};

// The eye the depth was rendered with. Every length is in world units, and the
// field of view is the *vertical* tangent of half the angle.
struct Eye {
    f32 tan_half_fov_y = 1.0f; // tan(half the vertical field of view)
    f32 aspect = 1.0f;        // width over height
    f32 near_plane = 0.1f;    // the closest distance that survives projection
    f32 far_plane = 1000.0f;  // the distance the normalised range saturates at
    // True: the buffer holds view-space distance. False: the buffer holds a
    // normalised distance that is zero at the near plane and one at the far
    // plane, which is what a hardware depth buffer stores.
    bool depth_is_linear = true;
};

// View-space distance for a depth in the buffer's convention. The normalised form
// is not linear in distance, so a caller that reads one must convert before doing
// any arithmetic -- which is what this is for.
[[nodiscard]] f32 linear_depth(const Eye& eye, f32 depth);

// The buffer's own convention for a view-space distance: the exact inverse of
// `linear_depth`, for any eye.
[[nodiscard]] f32 normalised_depth(const Eye& eye, f32 distance);

// Reads a depth, clamping an out-of-range pixel to the border texel so a
// reconstruction near the edge reads the surface rather than nothing.
[[nodiscard]] f32 sample_depth(const DepthField& field, ivec::IVec2 pixel);

// The view-space position of a pixel at a distance, against the field it was
// sampled from. `pixel` may be off by one, which is what lets the neighbour edges
// be evaluated at their own texel centres.
[[nodiscard]] Vec3 view_position(const Eye& eye, const DepthField& field, ivec::IVec2 pixel,
                                 f32 distance);

// Which of the two candidate steps in an axis belongs to the surface being looked
// at: true reads the forward neighbour (the right one in x, the lower one in y),
// false reads the backward one. The smaller-magnitude step is the one that stays
// on the near surface; the larger one crosses a silhouette into whatever is
// behind. Reporting the *side* rather than the step is what lets the edge be built
// from the neighbour that won, which is what keeps the reconstruction exact on a
// slope instead of applying the winning step at the opposite position.
[[nodiscard]] bool read_forward_step(f32 left, f32 mid, f32 right);

// The reconstructed surface normal, in view space. Zero where the pixel has no
// local orientation -- an empty buffer, a flat neighbourhood, or a neighbourhood
// whose two edges are parallel.
//
// Convention: the eye sits at the origin and the scene lies along +z, so the
// normal that faces the eye has a negative z. That is the outward direction a
// screen-space effect wants -- it is the one with dot(normal, eye_direction) > 0
// where eye_direction points from the surface back towards the eye. A caller
// working in eye space with the camera looking down -z negates it.
[[nodiscard]] Vec3 reconstruct_normal(const DepthField& field, const Eye& eye, ivec::IVec2 pixel);

} // namespace whale::relief