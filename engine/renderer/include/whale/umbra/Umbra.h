#pragma once

// Umbra: how much of the sky a surface can see, measured from the depth buffer.
//
// Ambient light does not arrive along the normal; it arrives from the whole
// hemisphere, and anything between the surface and that hemisphere removes a
// share of it. The share is the ambient occlusion factor: one where the whole sky
// is visible, zero where the surface is pressed into a corner. Every indirect
// lighting term in a renderer is this factor multiplied by something.
//
// The measurement is a wedge. Pick a direction across the screen, take a sample
// either side of the shading point, and each sample says how high above the
// surface's plane it sits -- its elevation. The sky visible above that elevation,
// weighted by the cosine of the angle (because light at a shallow angle arrives
// at a shallow angle), is the sine of the elevation. So a sample that sits level
// with the surface blocks nothing, and a sample at the horizon blocks everything,
// and the wedge is the average of the two sides.
//
// Three things decide whether the measurement means anything:
//
//   * the offsets must be laid out in *world* distance, not texels. A fixed texel
//     step is a metre on a near surface and a centimetre on a far one, which is
//     exactly the artefact that makes screen-space occlusion detach from geometry
//     as the camera pulls back. Converting through the eye is what keeps the
//     radius physical.
//   * a surface's own orientation has to come from somewhere. Where a normal is
//     available the elevation is measured against it; without one the fallback is
//     the plane facing the camera, which is wrong on a wall but never invents
//     structure that is not there.
//   * a sample across a silhouette is a sample of the background, so the halo
//     attenuates distant samples instead of letting them cast.
//
// The tests build the geometry they need -- a plane, a pit, a wall at a known
// distance -- and check the factor against the share of sky that geometry actually
// leaves, which is the only way to tell an occlusion bug from a test written to
// agree with the implementation.

#include "whale/core/Config.h"
#include "whale/math/Vec.h"
#include "whale/relief/Relief.h"

#include <vector>

namespace whale::umbra {

// What one measurement produces.
struct Occlusion {
    // One minus the share of the sky the surface can see: one where nothing
    // occludes, zero where nothing is visible.
    f32 factor = 1.0f;
    // The average direction the *unoccluded* sky is in, unit length, or zero when
    // nothing is visible. A caller lighting with this gets a directional ambient
    // term that leans away from the corner the surface is in, instead of the same
    // flat term everywhere.
    Vec3 direction{0.0f, 0.0f, 0.0f};
};

// How to measure.
struct Params {
    // How many directions around the pixel. Every direction is two samples, so this
    // is the sample budget halved.
    u32 directions = 8u;
    // How far from the shading point to reach, in world units. This is a distance,
    // not a texel count, and it is converted through the eye at the shading point's
    // own depth.
    f32 radius_world = 1.0f;
    // One over the distance at which a sample's halo fades out, in world units.
    // Zero disables the falloff and lets a far sample cast as much as a near one.
    f32 halo_scale = 0.0f;
    // Read the surface's own orientation from the geometry around the pixel, rather
    // than assuming the plane facing the camera.
    bool use_surface_normal = true;
};

// The occlusion at one pixel. A pixel with no depth reports nothing occluded,
// because there is no surface to shade.
[[nodiscard]] Occlusion ambient_occlusion(const relief::DepthField& field, const relief::Eye& eye,
                                          ivec::IVec2 pixel, const Params& params);

// The highest elevation in one direction, in radians above the surface's plane,
// clamped to the horizon. This is what the wedge averages, and it is exposed so a
// caller can build its own integral from it.
[[nodiscard]] f32 horizon_angle(const relief::DepthField& field, const relief::Eye& eye,
                                ivec::IVec2 pixel, const Vec3& shading_position,
                                const Vec3& surface_normal, f32 direction_x, f32 direction_y,
                                f32 radius_world, f32 halo_scale);

// The directions the wedge samples, in screen space, unit length. Direction 0 is
// across the x axis, and they turn through a half turn -- the opposite half is the
// same wedge seen from the other side.
[[nodiscard]] std::vector<Vec2> wedge_directions(u32 count);

} // namespace whale::umbra