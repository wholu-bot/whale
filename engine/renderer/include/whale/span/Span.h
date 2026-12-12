#pragma once

// Span: how far a physical length reaches across a subsurface texture.
//
// A subsurface profile is authored in millimetres -- a diffusion length is a
// distance light walks inside skin. A renderer addresses a texture in normalised
// coordinates. The bridge between the two is not a constant: it bends with the
// surface's distance from the camera, with the profile's own radius scale, with
// the world's unit size, and with how much of the viewport the texture was
// allocated at. Get it wrong and a skin tuned at arm's length turns to plastic at
// three metres, or a filter that was twelve texels wide becomes a four-texel
// smudge after the render scale drops.
//
// The projection is therefore written as a *pair* of quantities -- texture-space
// length per millimetre, and its exact reciprocal -- and both come out of the
// same one derivation, so a length projected up and back returns the length it
// started as. That round trip is the property the tests lean on hardest.
//
// Two measures of "how big is one texel" exist, and they are not the same
// number. The reciprocal alone answers "how many millimetres fit in one
// normalised unit", which is what a sampler needs to turn a texture offset into
// a physical length. The average with the texture's own extent answers "how many
// millimetres does one texel of the scene cover at this depth", which is what a
// filter needs when it wants to size itself to the object rather than to the
// buffer. They differ by the axis's texel count, and conflating them is how a
// filter ends up sized to the buffer's resolution instead of to the object's
// diffusion length.
//
// The diffusion profile's own cumulative sum is the last piece: how much of a
// profile's energy lies inside a given radius is what tells a cheap filter it
// has captured enough, and how much further it has left to go.
//
// Everything here is graphics-independent: the round trip, the depth scaling,
// the render-scale behaviour, the per-texel average and the cumulative sum's
// monotonicity can all be pinned by tests without a device.

#include "whale/core/Config.h"
#include "whale/math/Vec.h"

namespace whale::span {

// The projection of a physical length onto the subsurface texture. Every length
// is in world units, every resolution in texels.
struct Projection {
    f32 world_unit_scale = 1.0f; // centimetres per world unit (the profile's world scale)
    f32 radius_scale = 1.0f;     // the profile's radius scale times the view's projection scale
    f32 depth = 100.0f;          // eye distance to the surface being shaded
    f32 viewport_width = 1920.0f; // the width the scene was rendered at
    f32 extent_width = 1920.0f;  // the width of the subsurface texture
    f32 extent_height = 1080.0f; // the height of the subsurface texture
};

// Texture-space length per millimetre, per screen axis. This is the forward
// projection: a radius in millimetres times this is a texture-space offset.
// Multiplying it by a texture's own extent gives texels per millimetre.
[[nodiscard]] Vec2 offset_per_millimetre(const Projection& projection);

// Millimetres per texture-space unit, per screen axis. The exact reciprocal of
// the forward projection, which is what a caller uses to turn a measured offset
// back into a physical length.
[[nodiscard]] Vec2 millimetres_per_offset(const Projection& projection);

// How many millimetres one texel of the *scene's* resolution covers at this
// depth. Averaging the two axes rather than picking one is more stable, because
// the two axes disagree whenever the texture is not square -- which is always.
// Note that the texture allocation's own size cancels out of this measure: a
// filter is sized in the resolution it was authored against, not in the
// resolution the copy happens to be allocated at.
[[nodiscard]] f32 millimetres_per_texel(const Projection& projection);

// How much of the viewport the allocation covers. Dynamic resolution changes
// this, and a filter that ignores it smears when the scale drops.
[[nodiscard]] f32 render_scale(const Projection& projection);

// ---------------------------------------------------------------------------------------------
// The radial diffusion cumulative sum
// ---------------------------------------------------------------------------------------------

// How much of a diffusion profile's energy lies within a given radius:
//   F(r) = 1 - 0.25 * exp(-r/d) - 0.75 * exp(-r/(3d))
// It is monotone, bounded and saturating, because the profile is normalised.
// `mean_free_path_mm` is the (scaled) distance light travels inside the
// material; `radius_mm` is the distance being asked about.
[[nodiscard]] f32 diffusion_cdf(f32 mean_free_path_mm, f32 radius_mm);

} // namespace whale::span