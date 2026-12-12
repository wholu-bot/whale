#pragma once

// Iris: local exposure -- how much each region's own brightness is compressed
// toward the middle grey, and how much of its detail survives the compression.
//
// A global automatic exposure has one scale for the whole frame. It has to
// choose between clipping the highlights and lifting the shadows, and whatever
// it chooses is wrong somewhere: a bright window in a dim room either blows out
// or forces the room down with it. Local exposure is the spatial counterpart.
// Each neighbourhood gets its own small correction, based on how bright that
// neighbourhood is on average, so a bright region is pulled down toward the
// middle grey and a dark region is lifted toward it, each by an amount that
// depends on its own average rather than the frame's.
//
// This is deliberately distinct from the global adaptation in `apex`. Apex
// answers *where* the whole frame's single exposure settles and *how fast* it
// gets there over time. Iris answers neither of those: it takes the exposure
// scale it is handed, works per pixel from a grid of neighbourhood averages,
// and returns a residual multiplier. The two compose -- the global exposure
// supplies `exposure_scale` and anchors `log_middle_grey`; iris supplies the
// local remainder -- and neither module reaches into the other's job.
//
// The pipeline for one pixel, in log2 (stop) units throughout:
//
//   * The pixel's log luminance is placed on a histogram axis -- a linear map
//     from stops to a position in [0, 1] over the working luminance window.
//   * That position selects between two neighbouring slices of a bilateral
//     grid: 32 slices spread along the luminance axis, each holding an
//     accumulated (sum, count) for the samples that fell in it. The two slice
//     pairs are linearly interpolated, so a pixel between slices reads a
//     blend of its neighbours instead of snapping to one bucket.
//   * The interpolated pair gives the neighbourhood's mean log luminance.
//     The mean is blended with a blurred luminance (how much of each is the
//     neighbourhood-wide average and how much is the wider blur is a caller
//     choice, `blurred_luminance_blend`), and shifted by log2 of the global
//     exposure scale. That is the pixel's *base* log luminance: where its
//     region sits once the global exposure is applied.
//   * The base is compressed toward the middle grey. Within a threshold
//     distance of the middle grey it is left alone; beyond a second, higher
//     threshold it is scaled by a contrast factor below one, so distant
//     highlights and shadows are reeled in. Highlights and shadows carry
//     separate thresholds and separate scales.
//   * The local multiplier is the compressed base minus a blend of the
//     pixel's own log luminance and its base, exponentiated. The blend is
//     `detail_strength`: at one, the multiplier depends only on the region
//     (detail is preserved exactly, because the pixel's own value cancels
//     out); at zero, the multiplier is per-pixel (the region's compression is
//     applied to the pixel itself, detail and all).
//
// The grid is handed in as a plain accessor value: an array of 32 slices, no
// texture, no device. Building the grid -- splatting a neighbourhood's pixels
// into slices -- is the caller's work and outside this module; sampling it,
// the contrast curve, and the detail blend are the module's.
//
// Stored slices and the pre-exposure. A slice's `sum` is not the plain sum of
// log luminances: it accumulates `log_luminance - k_grid_pre_exposure` per
// unit count. The subtraction keeps the stored sums in a modest range when a
// slice holds many samples, and the sampler adds the pre-exposure back:
// the sampled pair is `(sum + k_grid_pre_exposure * count, count)`, whose
// ratio is the neighbourhood mean. A caller accumulating a grid by hand adds
// `log_luminance - k_grid_pre_exposure` to `sum` and the sample's weight to
// `count`.
//
// Three edge decisions, stated once here because the functions below all
// inherit them:
//
//   * The contrast blend factor is written with an explicit clamp, never as
//     a library smoothstep with its edges reversed. The factor is one at and
//     below the low threshold, zero at and above the high threshold, and the
//     cubic `t*t*(3 - 2*t)` between them, with
//     `t = clamp((high - |centered|) / (high - low), 0, 1)`. Reversed-edge
//     smoothstep behaviour is exactly the thing that varies between
//     libraries, so it is spelled out instead.
//   * The slice position is clamped to [0, k_grid_depth - 1] at both ends.
//     The lower end is the only end a bare `max(position, 0)` would need;
//     the upper end is clamped here as a deliberate choice: a luminance past
//     the top of the window reads the top slice (position 31, lower slice
//     30 at full weight) rather than walking off the end of the grid.
//   * Thresholds assume low below high, and the assumption is enforced
//     rather than trusted: each threshold is clamped to be non-negative,
//     and the interval width `high - low` is floored at
//     `k_threshold_width_floor`, so a high at or below its low becomes a
//     transition one floor-width above the low. The identity core (up to
//     the low threshold) survives the guard untouched, and the curve stays
//     continuous -- it just turns around very quickly just past the low.
//
// The curve's shape is worth stating plainly, because it is not monotone for
// every setting. Up to the low threshold the base passes through unchanged;
// past the high threshold it runs at the contrast scale's slope. In between,
// the offset term that carries the identity core fades out. When the fade is
// squeezed into a narrow interval while the contrast scale is small, that
// fading offset outweighs the rising base and the curve folds back on
// itself over the interval -- continuous, but decreasing. Sensible settings
// (a transition interval at least comparable to the low threshold, and a
// contrast scale not far below one) keep it monotone; this module evaluates
// the formula as written instead of silently repairing a setting that folds.
//
// Guards: non-finite scalar inputs read as zero, except that a non-finite
// contrast scale reads as one (no compression) and a non-positive or
// non-finite exposure scale reads as one (no log shift). Blend and detail
// factors clamp to [0, 1]. A histogram mapping whose scale is not positive
// and finite is degenerate: the forward map collapses to the bias and the
// inverse returns zero rather than dividing by it. Exponentiated results
// clamp their log2 argument to [-64, 64] so they stay finite.

#include "whale/core/Config.h"

#include <array>

namespace whale::iris {

// The number of slices along the luminance axis.
inline constexpr usize k_grid_depth = 32;

// The per-count offset subtracted from a slice's accumulated sum when it is
// stored, and added back when it is sampled. See the module note.
inline constexpr f32 k_grid_pre_exposure = 4.0f;

// Below this interpolated count a grid slice is treated as empty and the
// base luminance falls back to the blurred luminance. The comparison is
// strict: a count of exactly this value uses the grid.
inline constexpr f32 k_min_grid_count = 0.001f;

// The smallest interval between a low threshold and its high threshold. See
// the module note on threshold guards.
inline constexpr f32 k_threshold_width_floor = 1.0e-4f;

// A linear map from log luminance (stops) to a histogram position, and back:
// position = log_luminance * scale + bias. The defaults span the working
// window [-12, 20] stops onto [0, 1]: a scale of 1/32 and a bias of 12/32.
struct HistogramMapping {
    f32 scale = 1.0f / 32.0f;
    f32 bias = 0.375f;
};

// One slice of the bilateral grid, in stored form: `sum` accumulates
// `log_luminance - k_grid_pre_exposure` per unit `count`, so the slice's
// mean log luminance is `(sum + k_grid_pre_exposure * count) / count`.
struct GridSlice {
    f32 sum = 0.0f;
    f32 count = 0.0f;
};

// The bilateral grid for one neighbourhood: 32 slices along the luminance
// axis, indexed by `bilateral_slice_position`. The accessor mirrors the
// gathered-array structs elsewhere in the renderer -- untrapped indexing,
// the caller keeps the index in range (the sampler clamps its own index).
struct BilateralGrid {
    std::array<GridSlice, k_grid_depth> slices{};

    [[nodiscard]] GridSlice& slice(usize index) { return slices[index]; }
    [[nodiscard]] const GridSlice& slice(usize index) const { return slices[index]; }
};

// Where a log luminance falls between two slices: `lower` is the slice
// below the position (0..k_grid_depth-2) and `alpha` is the weight on the
// slice above it, so the two weights `1 - alpha` and `alpha` always sum to
// one. A position clamped to the top of the grid reports the last pair at
// full upper weight.
struct SlicePosition {
    usize lower = 0;
    f32 alpha = 0.0f;
};

// An interpolated grid sample, in the same stored form as a slice: the
// neighbourhood's (sum, count) pair with the pre-exposure still multiplied
// through `weighted_sum`, so the mean log luminance is
// `weighted_sum / count` (when `count` clears `k_min_grid_count`).
struct GridSample {
    f32 weighted_sum = 0.0f;
    f32 count = 0.0f;
};

// The local-exposure settings: the contrast curve for highlights and for
// shadows (each a contrast scale, a low threshold where compression starts,
// and a high threshold where it reaches full strength, all in stops from
// the middle grey), the detail blend, the blurred-luminance blend, and the
// middle grey in log2 units. The defaults are neutral: a contrast scale of
// one passes the base through unchanged whatever the thresholds say.
struct Settings {
    f32 highlight_contrast_scale = 1.0f;
    f32 shadow_contrast_scale = 1.0f;
    f32 highlight_threshold = 0.0f;
    f32 shadow_threshold = 0.0f;
    f32 highlight_threshold_high = 0.0f;
    f32 shadow_threshold_high = 0.0f;
    f32 detail_strength = 0.0f;
    f32 blurred_luminance_blend = 0.0f;
    // log2(0.18): the 18% grey card, in stops.
    f32 log_middle_grey = -2.4739312f;
};

// The histogram position of a log luminance: `log_luminance * scale + bias`,
// unclamped -- positions outside [0, 1] are how an out-of-window luminance
// reports, and the slice sampler is what clamps them into the grid.
[[nodiscard]] f32 histogram_position_from_log_luminance(f32 log_luminance,
                                                       const HistogramMapping& mapping);

// The inverse map: the log luminance at a histogram position,
// `(position - bias) / scale`. A degenerate mapping (scale not positive and
// finite) returns zero.
[[nodiscard]] f32 log_luminance_from_histogram_position(f32 histogram_position,
                                                        const HistogramMapping& mapping);

// The histogram position of a luminance (not its log): the forward map of
// log2(luminance), with the luminance floored so a black pixel reports a
// finite position far below the window instead of one at -infinity.
[[nodiscard]] f32 histogram_position_from_luminance(f32 luminance,
                                                    const HistogramMapping& mapping);

// The luminance at a histogram position: exp2 of the inverse map, with the
// exponent clamped to [-64, 64] so the result stays finite.
[[nodiscard]] f32 luminance_from_histogram_position(f32 histogram_position,
                                                    const HistogramMapping& mapping);

// The slice position of a log luminance: the histogram position scaled onto
// [0, k_grid_depth - 1], clamped to that range at both ends (see the module
// note), split into a lower slice and the weight on the slice above it.
[[nodiscard]] SlicePosition bilateral_slice_position(f32 log_luminance,
                                                     const HistogramMapping& mapping);

// The interpolated grid sample at a log luminance: the two neighbouring
// slice pairs lerped by the position's alpha, returned as
// `(sum + k_grid_pre_exposure * count, count)` over the interpolated pair.
[[nodiscard]] GridSample sample_bilateral_grid(const BilateralGrid& grid, f32 log_luminance,
                                               const HistogramMapping& mapping);

// The base log luminance from a bilateral mean and a blurred luminance:
// `bilateral` blended toward `blurred` by the settings' blurred blend, then
// shifted by log2(`exposure_scale`) -- zero blend reads the bilateral mean
// alone, one reads the blurred value alone.
[[nodiscard]] f32 base_log_luminance(f32 bilateral_lum, f32 blurred_lum, f32 exposure_scale,
                                     const Settings& settings);

// The base log luminance for a pixel, from the grid: the neighbourhood mean
// sampled at the pixel's log luminance, falling back to the blurred
// luminance when the sampled count is below `k_min_grid_count` (a slice the
// neighbourhood barely touched still has to answer with *something*), then
// blended and shifted as in `base_log_luminance`.
[[nodiscard]] f32 base_log_luminance_from_grid(const BilateralGrid& grid, f32 log_luminance,
                                               f32 blurred_lum, const HistogramMapping& mapping,
                                               f32 exposure_scale, const Settings& settings);

// The base log luminance compressed toward the middle grey: unchanged while
// it sits within the low threshold of the middle grey, scaled by the
// relevant contrast scale once past the high threshold, with the cubic
// blend (written out with an explicit clamp, per the module note) carrying
// the offset between the two regimes. Highlights (base above the middle
// grey) and shadows use their own thresholds and scales and never see each
// other's.
[[nodiscard]] f32 compressed_base_log_luminance(f32 base_log_lum, const Settings& settings);

// The log2 of the local multiplier: the compressed base minus the pixel's
// log luminance blended toward its base by `detail_strength`. At a detail
// strength of one the pixel's own luminance cancels and only the region's
// compression remains; at zero the compression is taken against the pixel
// itself.
[[nodiscard]] f32 log_local_exposure(f32 log_lum, f32 base_log_lum, const Settings& settings);

// The local multiplier itself: exp2 of `log_local_exposure`, with the
// exponent clamped to [-64, 64] so the result stays finite.
[[nodiscard]] f32 local_exposure(f32 log_lum, f32 base_log_lum, const Settings& settings);

// The whole pipeline for one pixel: sample its neighbourhood grid at its
// log luminance, form the base, and return the local multiplier -- the
// composition of `base_log_luminance_from_grid` and `local_exposure`.
[[nodiscard]] f32 local_exposure_from_grid(const BilateralGrid& grid, f32 log_luminance,
                                           f32 blurred_lum, const HistogramMapping& mapping,
                                           f32 exposure_scale, const Settings& settings);

} // namespace whale::iris
