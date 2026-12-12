#pragma once

// Murk: how murky the water is on the way to the light.
//
// A shadow map tells a renderer where the light *reached*, which is the wrong
// question for a thin translucent thing. Wax, a leaf, a marble slab: the light
// gets through, but less of it than through air, and the amount less depends on
// how far it travelled inside the material. That distance is the object's
// *thickness along the light* -- the receiver's depth minus the nearest occluder's
// -- and it is not a distance anybody stores.
//
// The chain from a depth difference to a shading term is short, and every link in
// it is a place where a wrong constant silently ruins a surface:
//
//   * thickness is a difference of two depths, and depths are not linear in
//     distance, so the whole model inherits whatever approximation the caller's
//     depth conversion makes. That is documented rather than hidden.
//   * the thickness becomes an optical depth by scaling with the material's
//     extinction, and then it is *biased* along the surface's normal, because a
//     receiver that is almost edge-on to the light has a very short real path and
//     a very long projected one. Without the bias, a blade of grass lit from the
//     side goes black.
//   * a backwards path -- an occluder nearer than the receiver -- is guarded
//     rather than allowed to produce a negative thickness, because a negative
//     optical depth is a light *gain* and the surface glows.
//   * the result is clamped to a small range with a floor above zero, because the
//     whole thing is tuned by eye over that range and outside it the falloff stops
//     being the one anyone looked at.
//
// The measured quantity is then averaged over a Poisson disk, which is what keeps
// a single-sample estimate from turning every shadow-map texel into a visible
// square of different murk. The disk this module ships is the reference's own, and
// it has a property worth pinning rather than assuming: it is *not* contained in
// the unit disc, which is why the sample counts are cumulative slices of a longer
// list rather than a radius the caller chooses.

#include "whale/core/Config.h"
#include "whale/math/Vec.h"

#include <vector>

namespace whale::murk {

// How far past the unit disc the shipped disk reaches. Not a tunable, a fact about
// the data, and pinned by a test so a "fix" to the disk is visible.
constexpr f32 kDiskRadius = 1.272683f;

// The optical depths the shaded range covers: below the floor a surface is clear,
// above the ceiling it is black, and the floor is never zero because a fully
// saturated term renders as a hard hole rather than a gradient.
constexpr f32 kMinOpticalDepth = 0.15f;
constexpr f32 kMaxOpticalDepth = 5.0f;
// The offset added after the range is applied, which is what keeps a fully
// saturated optical depth from reading as zero transmittance.
constexpr f32 kOpticalDepthOffset = 0.25f;
// The reference's own factor on the normal bias, halved from the parameter a caller
// supplies. One place to change it.
constexpr f32 kNormalBiasScale = 0.5f;

// The distance light travels through the object towards the light: the receiver's
// depth minus the nearest occluder's. Negative when the occluder is in front of the
// receiver, which is not a translucent path at all.
[[nodiscard]] f32 thickness(f32 receiver_depth, f32 occluder_depth);

// The optical depth that thickness implies. `extinction` scales the material's
// absorption per unit distance, `normal_bias` is the bias along the surface
// normal, and `no_l` is how face-on the surface is to the light.
[[nodiscard]] f32 optical_depth(f32 thickness, f32 extinction, f32 normal_bias, f32 no_l);

// The receiver's depth pulled back along its normal by the bias, projected onto
// the light direction. Applying the projection directly is exact for a planar
// offset, which is what the bias is.
[[nodiscard]] f32 shrink_depth(f32 receiver_depth, f32 normal_bias, f32 light_dot_normal);

// The reference's Poisson kernel. The first entry is a lone point at the centre and
// the rest arrive in rings, so the cumulative slices read as increasingly dense
// coverings of the same disc.
[[nodiscard]] std::vector<Vec2> poisson_disk();

// How many samples a quality level averages over: 1, 2, 4, 8, 16, 32. Levels past
// the last take the whole kernel, which is 63.
[[nodiscard]] u32 sample_count(u32 quality);

// The mean optical depth over a slice of the kernel, given the receiver's depth and
// one occluder depth per kernel entry.
[[nodiscard]] f32 average_optical_depth(const std::vector<f32>& occluder_depths, f32 receiver_depth,
                                        f32 extinction, f32 normal_bias, f32 no_l, u32 quality);

// An optical depth as a shadow mask: one minus the fraction of the range it takes.
// The mask is what a shadow buffer can actually store in one channel.
[[nodiscard]] f32 shadow_mask(f32 optical_depth, f32 max_optical_depth);

// The optical depth back out of a mask: the exact inverse, for any maximum.
[[nodiscard]] f32 optical_depth_from_mask(f32 mask, f32 max_optical_depth);

} // namespace whale::murk