#pragma once

// Halation: the light a lens smears.
//
// Real glass is not a pinhole. Light that is bright enough scatters inside the
// lens barrel and the coating layers and lands somewhere else in the frame, and
// that stray light is why a street lamp at night blooms into a disc, why a
// bright specular has a wide coloured haze around it, and why an anime
// character's eyes can carry a soft star-shaped glow that no real lens makes.
//
// The model has four pieces, and they are separable because they answer
// separate questions:
//
//   Bokeh    -- what shape the scattered light lands in. A disc, because a
//               round aperture is what most lenses have. The kernel is
//               normalized so it moves light without inventing or destroying
//               it: a uniform image is a fixed point.
//   Gate     -- when light blooms at all. Below a threshold nothing scatters,
//               so a mid-grey wall stays clean and only highlights flare. The
//               gate ramps smoothly rather than switching, because a step in
//               brightness is far more visible than a smooth one.
//   Tiling   -- how the smear reaches far across the frame without costing a
//               huge kernel. The frame is cut into tiles, each tile carries
//               one kernel-wide sample, and the footprint doubles per pass.
//   Glare    -- the wide-angle haze that does not care where the light is.
//
// Everything is graphics-independent: the kernel integral, the gate's
// continuity, the tiling's coverage and the energy bound can all be pinned by
// tests without a device.

#include "whale/core/Config.h"
#include "whale/math/Vec.h"

namespace whale::halation {

// ---------------------------------------------------------------------------------------------
// Bokeh
// ---------------------------------------------------------------------------------------------

// One aperture's light-catching shape. `radius` is in texels; `softness` is
// 0 for a hard-edged disc and 1 for one faded almost to nothing at the rim;
// `core` concentrates extra weight in the middle, which is what gives the
// "onion ring" look of a catadioptric lens.
struct BokehDisc {
    f32 radius_texels = 8.0f;
    f32 softness = 0.35f;
    f32 core = 0.0f;
};

// Weight the disc gives to a texel `offset` away from its centre, in texels.
// The kernel integrates to one over the disc, so a uniform input stays
// uniform. A non-positive radius is an aperture that catches nothing: there is
// no bloom to apply, and the weight is zero rather than a division by zero.
[[nodiscard]] f32 bokeh_weight(const BokehDisc& disc, Vec2 offset_texels);

// The analytic integral of the raw disc shape, exposed so the normalization
// can be checked rather than trusted.
[[nodiscard]] f32 bokeh_normalization(const BokehDisc& disc);

// ---------------------------------------------------------------------------------------------
// Gate
// ---------------------------------------------------------------------------------------------

// Brightness above which light starts to bloom, and how soft that knee is. A
// zero knee is a hard switch; a large one ramps from below the threshold.
struct BloomGate {
    f32 threshold = 1.0f;
    f32 knee = 0.6f;
    f32 gain = 1.0f; // how much of the blooming light reaches the frame
};

// 0 below the threshold, ramping to `gain` above it, and continuous across
// the knee so the seam cannot be seen.
[[nodiscard]] f32 bloom_gate(const BloomGate& gate, f32 luminance);

// ---------------------------------------------------------------------------------------------
// Tiling
// ---------------------------------------------------------------------------------------------

// The frame cut into tiles, each of which carries one kernel-wide sample of
// the source.
struct BloomLayout {
    u32 columns = 8u;
    u32 rows = 8u;
    u32 tile_texels = 16u; // texels per tile along each axis
};

// The source texel the tile's single sample reads, with the read clamped into
// the source so a tile on the border cannot reach outside it.
[[nodiscard]] Vec2 bloom_tile_sample(const BloomLayout& layout, u32 tile_index,
                                     Vec2 source_texels, Vec2 uv_min, Vec2 uv_max);

// How wide the quad is widened by, for one tile. A dark tile keeps its
// footprint; a bright one widens it by the kernel, which is what lets a
// single sample cover the whole footprint.
[[nodiscard]] Vec2 bloom_quad_offset(const BloomLayout& layout, const BloomGate& gate,
                                     f32 luminance, Vec2 inverse_viewport);

// The sample footprint doubles per pass, which is what lets a short chain of
// passes cover a very wide frame.
[[nodiscard]] f32 bloom_spread(u32 pass_index, f32 base_kernel_texels);

// The peak side length of the kernel footprint a pass covers, in texels.
[[nodiscard]] f32 bloom_pass_extent(u32 pass_index, f32 base_kernel_texels,
                                    const BloomLayout& layout);

// ---------------------------------------------------------------------------------------------
// Glare
// ---------------------------------------------------------------------------------------------

// The wide-angle haze: light spread so far that it lands roughly uniformly
// across the frame, which is what makes a bright sky wash out a photo's
// corners. Returns the haze colour to add, not a replacement for the image.
[[nodiscard]] Vec3 veiling_glare(const Vec3& colour, const BloomGate& gate, f32 average_luminance);

} // namespace whale::halation