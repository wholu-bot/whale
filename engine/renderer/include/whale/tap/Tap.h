#pragma once

// Tap: the tap table a skin filter walks, and the profile it is cut from.
//
// Light that enters skin does not come back out where it went in. It wanders,
// and the distance it wanders is the whole reason a lit ear looks red at its
// rim and a lit fingertip glows through its nail: the response is a blurred copy
// of the shaded surface, offset by however far the light travelled, and tinted by
// which colours travelled further before being absorbed.
//
// That response is a radial function with a sharp centre and a long tail, and a
// renderer has to turn it into one of two things. A fixed quality filter wants a
// *table*: N taps, each a signed distance and a per-channel weight, laid out from
// the centre outwards so the pass can walk it once and mirror the result. A
// stochastic path wants a *draw*: one distance, sampled with the profile's own
// cumulative sum inverted so the radial distribution matches. Both come from the
// same function, and both are here so they cannot drift apart.
//
// The table has three details that are easy to get wrong and expensive to get
// wrong:
//
//   * The taps are spaced by the *square* of the distance, not the distance. A
//     linear spacing crowds samples into the tail, where almost no energy lives,
//     and starves the centre, where most of it does. Squaring is what buys the
//     centre resolution out of the same tap budget.
//   * The weights are the integral of the profile across each tap's cell, not the
//     value at its centre. Sampling the value instead of the integral loses
//     energy whenever the profile is curved, and this profile is strongly curved.
//   * The table is half-normalized. Its taps sum to one half plus the centre
//     tap's own half share, and approach one half only as the taps crowd in. The
//     exact identity is `2 * sum(taps) - centre == 1` per channel, which is what
//     a consumer has to normalise by -- assuming unity is what makes a filter
//     that returns the wrong amount of light, and assuming one half makes it
//     return *less* than that.
//
// Everything here is graphics-independent: the profile's shape, the three fitted
// scalings, the analytic inverse of the cumulative sum, and the table's
// normalisation can all be pinned by tests without a device.

#include "whale/core/Config.h"
#include "whale/math/Vec.h"
#include "whale/span/Span.h"

#include <vector>

namespace whale::tap {

// The build refuses to lay out a table wider than this many taps on a side,
// because the working array is a fixed stack scratch in the reference build and
// a table past it would have to allocate.
constexpr u32 kMaxTableTaps = 64;

// The reference's sample-position exponent: taps sit at the square of the
// distance.
constexpr f32 kOffsetExponent = 2.0f;

// A tap's position is stored multiplied by this. The physical distance between
// taps and the distance the profile was integrated over differ by this factor,
// and keeping it named is what stops the two from silently swapping.
constexpr f32 kPositionScale = 2.0f;

// How far from one the uniform draw is clamped. Without it the inverse of the
// cumulative sum runs off to infinity and every downstream division by the
// sampled distance stops being finite.
constexpr f32 kDrawClamp = 1.0e-5f;

// Which of the three fitted mean-free-path scalings to apply to the surface
// albedo. They are three empirical answers to "how much further does light
// travel than the distance it entered with", fitted against Monte Carlo, and
// they disagree by tens of percent -- so the choice is part of the profile, not
// a constant.
enum class Scaling : u32 {
    // Light entered perpendicular to the surface.
    Perpendicular = 0,
    // Light arrived through a rough, diffuse surface.
    DiffuseSurface = 1,
    // The spectral fit; the one the separable filter is tuned against.
    SearchLight = 2,
};

// A diffusion profile, per channel. The mean free path is in millimetres, which
// is what a skin profile is authored in.
struct Profile {
    Vec3 surface_albedo{0.5f, 0.5f, 0.5f};
    Vec3 diffuse_mean_free_path_mm{1.0f, 1.0f, 1.0f};
    // The authoring radius the table's taps are scaled by. A tap's *position* is
    // dimensionless until it is multiplied by this.
    f32 scatter_radius_mm = 10.0f;
};

// One tap: a signed distance from the centre and a per-channel weight. A negative
// offset is the mirrored half of a positive one, so a table only needs the
// positive side plus the centre.
struct Tap {
    f32 offset_mm = 0.0f;
    Vec3 weight{0.0f, 0.0f, 0.0f};
};

// A laid-out table: the centre tap first, then the positive offsets in increasing
// distance. The weights sum to one *half* per channel, because the pass that
// consumes this table visits both sides of the centre.
struct TapTable {
    std::vector<Tap> taps{};
};

// How much further light travels than the distance its mean free path says, for a
// given surface albedo and the chosen model.
[[nodiscard]] f32 scaling_factor(f32 surface_albedo, Scaling scaling);

// The same, every channel at once. Each channel has its own albedo, which is why
// one radius produces three answers.
[[nodiscard]] Vec3 scaling_factor(const Vec3& surface_albedo, Scaling scaling);

// The radial falloff: how much light leaves at a given radius, per channel. This
// is the sharp-centre, long-tail function everything else here is built from. A
// channel whose mean free path is zero absorbs everything it is given and
// returns nothing at any radius.
[[nodiscard]] f32 falloff(f32 radius_mm, f32 surface_albedo, f32 scaling,
                          f32 diffuse_mean_free_path_mm);

// The same falloff, every channel at once. Each channel has its own mean free
// path, which is why a single radius produces three different answers.
[[nodiscard]] Vec3 falloff(f32 radius_mm, const Vec3& surface_albedo, const Vec3& scaling,
                           const Vec3& diffuse_mean_free_path_mm);

// The radial response: how much of the light that entered within a radius still
// comes back, per channel, integrated from that radius outwards. This is the
// quantity a thick transmissive slab needs, because what survives a thickness is
// not the falloff at that thickness.
[[nodiscard]] f32 response(f32 radius_mm, f32 surface_albedo, f32 scaling,
                           f32 diffuse_mean_free_path_mm);

// The same response, every channel at once.
[[nodiscard]] Vec3 response(f32 radius_mm, const Vec3& surface_albedo, const Vec3& scaling,
                            const Vec3& diffuse_mean_free_path_mm);

// A distance drawn from the profile's own cumulative sum. `scaled_mean_free_path_mm`
// is the mean free path *after* the albedo scaling has been applied -- that is the
// divisor the cumulative sum's argument is measured against, and it is the same
// value `span::diffusion_cdf` expects, so the two round trip exactly. Passing the
// same uniform twice returns the same distance, and the draw is denser where the
// profile puts its energy, which is the whole point of inverting the sum rather
// than scaling a uniform.
[[nodiscard]] f32 radius_from_uniform(f32 scaled_mean_free_path_mm, f32 uniform);

// The same draw for one channel of a profile, with the scaling applied here rather
// than by the caller. Safer than dividing twice and hoping.
[[nodiscard]] f32 radius_from_uniform(const Profile& profile, u32 channel, Scaling scaling,
                                      f32 uniform);

// Lays out the table by integrating the profile's *cumulative sum* across each
// tap's bin, rather than weighting a sample taken at the tap's position. The two
// layouts quantise differently, and the difference is not cosmetic:
//
//   * sampling at a position leaves an error proportional to the profile's
//     curvature across the cell, which for a sharp skin profile is most of the
//     error in the table;
//   * integrating the cumulative sum leaves an error proportional to the cell's
//     width, and the bins it integrates are contiguous, so the weights telescope
//     and the table's total is exactly the sum at the outer edge -- a number that
//     can be checked against the profile without trusting the layout at all.
//
// The weights are additionally normalised by the cumulative sum at the outer
// radius, which makes the energy self-limiting: a profile too short to reach the
// last tap gives a table that sums to *less than one*, which is the honest
// answer, instead of a table of zeros dressed up as a filter.
//
// The stored position is twice the bin's inner radius, in millimetres. The
// reference converts that to a step in its own texture space with a further
// (radius, world scale, radius scale) factor; that conversion is the projection
// module's job and is deliberately not repeated here.
[[nodiscard]] TapTable build_binned_table(const Profile& profile, u32 non_mirrored_taps,
                                          Scaling scaling);

// Lays out the table. `non_mirrored_taps` is the number of taps on one side
// including the centre, so a request of 5 makes a 9-tap working set folded into
// 5. The request is clamped to what the build will lay out, and a table that
// cannot be built at all is empty rather than malformed.
[[nodiscard]] TapTable build_tap_table(const Profile& profile, u32 non_mirrored_taps,
                                       Scaling scaling);

// How many taps the working set spans for a given request, which is what decides
// the reference's own range switch: a wide working set needs a wider span to
// keep the same density at the far end.
[[nodiscard]] f32 table_span(u32 non_mirrored_taps);

} // namespace whale::tap