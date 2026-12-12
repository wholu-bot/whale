#pragma once

// Strand: fiber scattering for hair, fur, and brush.
//
// A thin fibre does not shade like a surface. Light entering the glassy
// cylinder is refracted, guided along it, and re-emitted some angle away;
// the visible result is not one specular highlight but a family of them,
// because the light took different numbers of internal bounces:
//
//   Mirror  -- straight off the front of the fibre. Tight, tells you where
//              the light is.
//   Through -- one internal total reflection before it leaves, tinted by the
//              path it walked. The soft band that reads as "sheen".
//   ThroughAndOut -- two internal reflections. A wide, coloured glow hugging
//              the strand, which is what hair's coloured backlighting is.
//
// The third path is why a hair colour has to be authored as an *absorption*
// rather than as a base colour: the pigment is the medium, so each bounce
// multiplies the light by exp(-sigma * path). This module therefore stores
// pigmentation as absorption and converts at the edges, so an author can
// still reason in colours.
//
// The longitudinal response is a logistic-secant fitted to a Gaussian rather
// than a Gaussian itself: the logistic is cheap, and the fit is what lets a
// single high-lobe shape survive the periodic wrap in the azimuthal
// direction without ringing.
//
// Everything here is graphics-independent: the CPU mirror exists so the
// lobe balance, the caustic suppression, and the colour round trips can be
// pinned down by tests without a device. Evaluation and sampling share one
// preparation step so the two cannot drift apart.

#include "whale/core/Config.h"
#include "whale/math/Vec.h"

namespace whale::strand {

// Which internal paths light takes. A mask: any subset can be evaluated, which
// is what lets a path tracer evaluate one lobe at a time and a rasterizer
// evaluate all three.
enum class Lobe : u32 {
    Mirror = 0x1u,
    Through = 0x2u,
    ThroughAndOut = 0x4u,
    Adaptive = 0x20u,
};

// Every specular path, as the rasterizer would request.
inline constexpr u32 kAllLobes = static_cast<u32>(Lobe::Mirror) | static_cast<u32>(Lobe::Through) |
                                 static_cast<u32>(Lobe::ThroughAndOut);

// How light is scattered, in the language the fibre uses. `pigmentation` is
// the base colour as an author writes it; `roughness` is the longitudinal
// spread of each lobe and `area` adds to it for a fibre the light crosses
// obliquely.
struct StrandMaterial {
    Vec3 pigmentation{0.5f, 0.4f, 0.3f};
    f32 roughness = 0.2f;
    f32 specular = 1.0f;
    f32 area = 0.0f;
};

// The orientation a strand shades in. The basis is
//   lateral     -- perpendicular to the strand, in the viewing plane
//   viewerward  -- perpendicular to both, pointing toward the viewer
//   tangent     -- along the strand, toward its root
struct FibreFrame {
    Vec3 lateral{1.0f, 0.0f, 0.0f};
    Vec3 viewerward{0.0f, 1.0f, 0.0f};
    Vec3 tangent{0.0f, 0.0f, 1.0f};
};

// Basis in which the strand's tangent is +Z and the viewer is in the YZ plane.
[[nodiscard]] FibreFrame fibre_frame(const Vec3& tangent, const Vec3& viewer);

// World -> fibre and back. Round trips exactly.
[[nodiscard]] Vec3 into_fibre_frame(const FibreFrame& frame, const Vec3& world);
[[nodiscard]] Vec3 out_of_fibre_frame(const FibreFrame& frame, const Vec3& fibre);

// ---------------------------------------------------------------------------------------------
// Pigmentation
// ---------------------------------------------------------------------------------------------
//
// The pigment is absorption, so a *lighter* colour is a *weaker* absorption.
// The conversion is deliberately not the plain logarithm: it is fitted so an
// author can dial a colour and get a plausible fibre back.

[[nodiscard]] Vec3 pigmentation_to_absorption(const Vec3& pigmentation);
[[nodiscard]] Vec3 absorption_to_pigmentation(const Vec3& absorption);

// Melanin + dye composition of a natural fibre. Both are 0..1; `dye` is a
// colour tint. This is the physical path, the one a groom uses.
[[nodiscard]] Vec3 fibre_pigmentation_from_biology(f32 melanin, f32 redness, const Vec3& dye);

// ---------------------------------------------------------------------------------------------
// Angular distributions
// ---------------------------------------------------------------------------------------------

// Gaussian-to-logistic width constant, sqrt(pi / 8).
inline constexpr f32 kGaussianToLogistic = 0.626657069f;

// Logistic distribution renormalised to [-pi, pi] so it integrates to one.
// `inverse_width` is 1 / width.
[[nodiscard]] f32 trimmed_logistic(f32 angle, f32 inverse_width);

// Inverse of the above.
[[nodiscard]] f32 sample_trimmed_logistic(f32 unit, f32 width);

// The longitudinal lobe: a Gaussian represented as a trimmed logistic in a
// plain (unwrapped) angle, which is what a lobe along the fibre needs.
[[nodiscard]] f32 longitudinal_lobe(f32 angle_offset, f32 width);

// The azimuthal lobe: the same curve wrapped, so a lobe near pi keeps half of
// its area on each side of the seam.
[[nodiscard]] f32 azimuthal_lobe(f32 angle, f32 inverse_width);

// Angle-space helpers.
[[nodiscard]] f32 gaussian_sample(f32 unit, f32 width);
[[nodiscard]] f32 cosine_from_sine(f32 sine);
[[nodiscard]] f32 fast_inverse_sine(f32 sine);

// ---------------------------------------------------------------------------------------------
// Lobe selection
// ---------------------------------------------------------------------------------------------

// Robust MIS weight: w(a,b) + w(b,a) == 1 for every positive input, including
// 0/0 and inf/inf.
[[nodiscard]] f32 balanced_mis_weight(f32 pdf, f32 other_pdf);

// CDF and pdf over the three lobes, chosen by how much colour each
// contributes. A lobe that contributes nothing costs nothing to sample.
[[nodiscard]] Vec2 lobe_selection_cdf(const Vec3& mirror, const Vec3& through,
                                      const Vec3& through_and_out);
[[nodiscard]] Vec3 lobe_selection_pdf(const Vec2& cdf);

// Accumulates one lobe into a combined weight and pdf with the balance
// heuristic. This is the only honest way to mix several candidate lobes when
// the caller does not know which one the sampler picked.
void add_lobe_with_mis(Vec3& weight, f32& pdf, const Vec3& lobe_weight, f32 lobe_pdf, f32 lobe_prob);

// Rescales a random number drawn from [lower, upper) back to [0, 1), which is
// what lets one uniform feed several lobes.
[[nodiscard]] f32 rescale_random(f32 value, f32 lower, f32 upper);

// ---------------------------------------------------------------------------------------------
// Shared preparation
// ---------------------------------------------------------------------------------------------

// The fibre's fixed shading data, shared by evaluation and sampling so the
// two cannot drift apart.
struct FibreData {
    Vec3 absorption{};
    f32 spread = 0.2f;    // the lobe width, the roughness itself
    f32 f0 = 0.08f;       // normal-incidence reflectance of the cylinder
    f32 eta = 1.55f;
    f32 eta2 = 1.55f * 1.55f;

    f32 sine_outward = 0.0f;   // sin of the view angle off the tangent
    f32 cosine_outward = 1.0f; // cos of that angle
    f32 theta_outward = 0.0f;  // that angle in radians

    Vec2 lobe_cdf{};  // selection CDF, in the lobe order mirror/through/through-and-out
    Vec3 lobe_pdf{}; // the per-lobe selection probability
};

// The direction-dependent half of the setup. The azimuth is measured from the
// viewer's own azimuth, which the fibre frame puts at zero.
struct FibreAngles {
    f32 theta_inward = 0.0f;
    f32 cosine_inward = 1.0f;
    f32 inv_cosine_inward = 1.0f;
    f32 theta_half = 0.0f;   // (theta_o + theta_i) / 2
    f32 theta_split = 0.0f;  // (theta_o - theta_i) / 2
    f32 cosine_split = 1.0f;
    f32 phi = 0.0f;
    f32 cosine_phi = 1.0f;
    f32 cosine_phi_half = 1.0f;
    f32 sine_phi_half = 0.0f;
    f32 view_dot_light = 0.0f;
    f32 inv_eta_prime = 1.0f;
    f32 inv_cosine_theta_t = 1.0f;
    bool outside_caustic = true;
};

[[nodiscard]] FibreData prepare_fibre_data(const Vec3& fibre_viewer, const StrandMaterial& material);
[[nodiscard]] FibreAngles prepare_fibre_angles(const FibreData& data, const Vec3& fibre_viewer,
                                               const Vec3& fibre_light);

// ---------------------------------------------------------------------------------------------
// Evaluation
// ---------------------------------------------------------------------------------------------

// Reflectance of a fibre for one viewer, one light and a set of lobes. The
// returned value is the fibre's response in the viewing direction; multiply
// by the light's radiance and cos(theta_i) outside.
[[nodiscard]] Vec3 evaluate_strand(const StrandMaterial& material, const Vec3& tangent,
                                   const Vec3& viewer, const Vec3& light, u32 lobes,
                                   f32 area = 0.0f);

// ---------------------------------------------------------------------------------------------
// Sampling
// ---------------------------------------------------------------------------------------------

// Draws a scattering direction out of `rand` in the fibre frame. The three
// components of `rand` are independent uniforms; `chosen_lobe` receives the
// bit of the lobe the sample came from when it is not null, which is what a
// path tracer needs in order to weight the sample.
[[nodiscard]] Vec3 sample_lobe_direction(const FibreData& data, Vec3 rand, u32* chosen_lobe);

// Reflectance of a fibre for one viewer, one light and a set of lobes. The
// returned value is the fibre's response in the viewing direction; multiply
// by the light's radiance and cos(theta_i) outside.
struct StrandSample {
    Vec3 direction{0.0f, 0.0f, 1.0f}; // world-space scattering direction
    Vec3 weight{};                   // the fibre's response times its MIS weight
    f32 pdf = 0.0f;                  // probability density of `direction`
};

// Samples the fibre. The direction, the combined lobe weight and the pdf all
// come out together, because the pdf and the weight have to describe the same
// sample or the estimator is biased.
[[nodiscard]] StrandSample sample_strand(const StrandMaterial& material, const Vec3& tangent,
                                         const Vec3& viewer, Vec3 rand);

} // namespace whale::strand