#pragma once

// Gloss: authorial highlight-response tables for stylized and physical surfaces.
//
// A "highlight response" is the reflectance a surface returns for a given pair of
// angular coordinates. Trading it in a small 2D table buys two things a closed-form
// BRDF cannot express:
//
//   * authored control: anime read their shape from a curve, so a thin crescent of
//     highlight at the tangent, or a six-pointed star, is a texture edit and not a
//     shader rewrite. Photoreal work uses the same table at high roughness, where
//     the shape degenerates gracefully into the physical lobe it replaces.
//
//   * a single sampling seam: direct lighting indexes the table by the shading
//     angles, and the environment path indexes a *convolved* copy by (NoV, roughness).
//     One table therefore serves spot lights, sky light and image lighting without
//     a second code path.
//
// Two parameterizations are supported, because the useful axes depend on what the
// highlight means:
//
//   ViewLight  -- (NoV, NoL). Natural for lights: the response is how the surface
//                 answers a light arriving at an angle to a viewer at an angle.
//   HalfVector -- (VoH, NoH). Natural for image lighting and for the environment
//                 convolution, which integrates over half-vector directions.
//
// The convolution is a Monte-Carlo integral of the response over the visible
// hemisphere, importance sampling the visible-GGX normal distribution, so a rough
// surface's environment response is the profile smeared by the correct roughness
// rather than a mip of the authored table.
//
// The density the convolution samples against is the visible-normal density:
//
//     pdf(h) = D(h) * G1(v) * max(0, VoH) / NoV
//     G1(v)  = 2*NoV / (NoV + sqrt(NoV^2*(1-a2) + a2))
//
// The last two factors are not decoration. The GGX form is normalised against
// *projected* area -- integral(D * NoH) over the hemisphere is one, not
// integral(D) -- so a density written without the visibility over-counts by one
// over itself. It is exactly one on axis, which is where the naive form looks
// right, and 2.55x at a grazing view on a rough surface. This was measured, not
// reasoned: the density without the factor integrates to 2.546 where the view is
// tilted, and with it to 1.000 at every (linear roughness, NoV) pair tested. The
// unit tests pin both numbers, so losing the factor again is a test failure
// rather than a slow drift.
//
// What made this hard to see is that the sampler and a wrong density can agree in
// shape while disagreeing in normalisation, and a marginal comparison cannot tell
// the two apart. The check that does is E[1/pdf] over the sampler's own draws,
// which lands on the *area of the region the sampler draws from* -- 2*pi on axis,
// where that region is the whole visible cap, and less where it is not. The
// module's own stratified samples make that measurement reproducible on any
// machine, and `gloss_pdf_and_sampler_agree_on_axis` keeps it under test.
//
// Three approaches were measured and rejected, recorded so they are not retried
// blind: replacing the sampler with a view-aligned cap construction (off by
// orders of magnitude), unstretching by dividing the tangent axes rather than
// multiplying (returns non-unit vectors; half of all samples report pdf <= 0),
// and exact rejection sampling from the NDF sampler (its acceptance ratio is
// unbounded as the half vector approaches the horizon).

#include "whale/core/Config.h"
#include "whale/math/Vec.h"

#include <vector>

namespace whale::gloss {

// Which angular pair the table is indexed by.
enum class AxisPair : u32 {
    ViewLight = 0, // u = NoV, v = NoL
    HalfVector = 1, // u = VoH, v = NoH
};

// ---------------------------------------------------------------------------------------------
// Tables
// ---------------------------------------------------------------------------------------------

// A resolution x resolution reflectance table, row-major (cells[y * width + x]).
struct HighlightTable {
    u32 width = 0;
    u32 height = 0;
    std::vector<Vec3> cells;
};

// A 1D response curve over the [0, 1] angle axis. Stops are sorted by position on
// construction; duplicate positions are fine (later ones win).
struct ResponseCurve {
    std::vector<Vec3> stops;
};

// One highlight response as authored: a curve along the view axis and a curve along
// the light axis. The table it generates is the product, which is the whole point:
// a response that separates into a view term and a light term is one curve edit away
// from being right, and the direct-lighting path can evaluate it as a pair of 1D
// lookups when the table is not yet uploaded.
struct HighlightResponse {
    ResponseCurve view{};
    ResponseCurve light{};
};

// Nearest fetch with clamping, as the shading path samples the table. Coordinates
// outside [0, 1] clamp to the border texel, so a grazing sample cannot wrap.
[[nodiscard]] Vec3 evaluate_highlight(const HighlightTable& table, f32 u, f32 v);

// Bilinear fetch over a curve, clamped at both ends. Used for the view/light axes.
[[nodiscard]] Vec3 sample_curve(const ResponseCurve& curve, f32 t);

// Builds the light-path table as view(u) * light(v). A constant view curve of 1
// reproduces the light curve exactly; a constant light curve of 1 reproduces the
// view curve exactly.
[[nodiscard]] HighlightTable build_direct_table(const HighlightResponse& response, u32 size);

// ---------------------------------------------------------------------------------------------
// Environment convolution
// ---------------------------------------------------------------------------------------------

// Hammersley point for sample `index` of `count`, in [0, 1) x [0, 1). The x axis is
// stratified; the y axis is the bit-reversed radical inverse, which is what fills
// the 2D samples low-discrepancy without a texture.
[[nodiscard]] Vec2 hammersley(u32 index, u32 count);

// One visible-GGX importance sample: the half vector with its pdf.
struct DirectionalSample {
    Vec3 half{0.0f, 0.0f, 1.0f};
    f32 pdf = 0.0f;
};

// Isotropic visible-GGX VNDF sampler (spherical caps). `view` must be a unit vector
// in the shading frame, i.e. its z component is NoV. `alpha` is the linear
// roughness (squared perceptual roughness).
[[nodiscard]] DirectionalSample sample_visible_ggx(Vec2 e, f32 alpha, Vec3 view);
[[nodiscard]] f32 visible_ggx_pdf(Vec3 view, Vec3 half, f32 alpha);

// Convolves the authored table into an environment response indexed by
// (NoV, roughness), where `roughness` is the linear roughness. `samples` is the
// Monte-Carlo budget; 64..256 is plenty for a 32x32 table.
[[nodiscard]] HighlightTable convolve_environment(const HighlightTable& table, u32 size,
                                                  u32 samples);

// ---------------------------------------------------------------------------------------------
// Sampling seam
// ---------------------------------------------------------------------------------------------

// Samples a profile at a shading point. The pair decides which axes are read; the
// other two angles are ignored, which is what keeps a misconfigured profile from
// producing a silently invalid lookup.
[[nodiscard]] Vec3 evaluate_highlight(const HighlightTable& table, AxisPair pair, f32 no_v,
                                      f32 no_l, f32 vo_h, f32 no_h);

// ---------------------------------------------------------------------------------------------
// Registry
// ---------------------------------------------------------------------------------------------

// Profile ids carry the parameterization in their sign, so a single signed id is
// enough to find both the table and how it is indexed. Positive selects ViewLight,
// negative selects HalfVector.
[[nodiscard]] i32 pack_profile_id(u32 index, AxisPair pair);
[[nodiscard]] u32 unpack_profile_index(i32 id);
[[nodiscard]] AxisPair unpack_profile_axis(i32 id);

// A registered profile: the table plus how it is indexed.
struct ProfileEntry {
    HighlightTable table{};
    AxisPair pair = AxisPair::ViewLight;
};

} // namespace whale::gloss