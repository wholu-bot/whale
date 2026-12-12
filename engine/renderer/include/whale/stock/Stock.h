#pragma once

// Stock: a parameterised filmic curve in the log domain -- one per-channel
// curve shaped by five numbers (slope, toe, shoulder, black clip, white
// clip), anchored so scene grey 0.18 maps to display grey 0.18.
//
// This is a tone operator of the same family as the ACES-fitted, AgX and
// Neutral operators in `whale/renderer/ColorPipeline.h`, offered as a
// parallel choice: it does not replace or modify any of them. Where those
// operators work through working-space matrices, this curve is purely
// per-channel. A grey input therefore stays grey exactly (the same scalar
// curve in every channel), and a saturated colour has each channel
// compressed independently towards the white asymptote. There is no
// highlight desaturation towards white or towards the grey axis, and no
// gamut working space, so a saturated primary keeps its saturation as it
// brightens and its hue shifts only through the curve's nonlinearity --
// visibly different highlight colour from a matrix-based display transform,
// by design. The shoulder also does not saturate at 1: it approaches
// `1 + white_clip`, so a bright channel can sit slightly above 1 and only
// the output stage decides what that means.
//
// The curve, in log10 space with `L = log10(max(0, x))`:
//
//   * straight segment `slope * (L + straight_match)`, of slope `slope`;
//   * toe segment `-black_clip + 2*toe_scale /
//     (1 + exp((-2*slope/toe_scale) * (L - toe_match)))`, where
//     `toe_scale = 1 + black_clip - toe`, used below `toe_match`;
//   * shoulder segment `1 + white_clip - 2*shoulder_scale /
//     (1 + exp((2*slope/shoulder_scale) * (L - shoulder_match)))`, where
//     `shoulder_scale = 1 + white_clip - shoulder`, used above
//     `shoulder_match`.
//
// The match points are solved, not chosen. `straight_match` and
// `shoulder_match` place the straight segment so that it passes through
// `(log10(0.18), 0.18)`'s companions: the straight segment equals
// `1 - toe` at `toe_match` and `shoulder` at `shoulder_match`. Each curved
// branch also passes through its own match value with derivative `slope`
// there (in log space), so branch and straight segment meet C0 and C1 at
// both joins. `toe_match` itself is solved so the toe segment reaches 0.18
// at grey when the toe is not too large; for `toe > 0.8` grey is placed on
// the straight segment instead (see the guards below).
//
// The two branches are blended with the smoothstep of
// `(L - toe_match) / (shoulder_match - toe_match)`, flipped when
// `shoulder_match < toe_match`. That inverted order is not an error: it is
// the order two of the standard presets below land in (Legacy and ACES),
// and the flip is what makes the blend run from the toe branch at
// `shoulder_match` to the shoulder branch at `toe_match` there. In that
// case the blended curve at a match point is the *other* branch's value
// (toe at `shoulder_match`, shoulder at `toe_match`), still C0 and C1
// across the join because the smoothstep's derivative vanishes at its
// endpoints, but no longer equal to `1 - toe` / `shoulder` or to derivative
// `slope` at the joins. The branch curves themselves keep those values;
// only the blend between them changes. The result is floored at zero.
//
// Measured against an independent double-precision oracle of the same
// definitions (see the unit test): in f32 the grey point lands within
// 3.7e-8 of 0.18 for every preset, the curve agrees with the oracle to
// within 1.2e-7 absolute on a log grid over [1e-4, 1e4], and the bisection
// inverse below round-trips to within 4.0e-3 relative on that grid -- the
// loose end is the shoulder tail, where the curve is nearly flat in log
// space and float rounding in the output amplifies into the recovered
// input. The inverse is derived by bisection on this module's own curve
// (no closed form is assumed): it brackets in log10 space and halves the
// bracket against the forward curve, so its accuracy is whatever the
// forward curve's conditioning allows, as measured above.
//
// Guards for degenerate parameters, following the house convention for CPU
// transfer oracles, and otherwise deduced from where each quantity is used:
//
//   * A non-finite linear input reads as zero, and the input is floored at
//     zero before the logarithm. At `x = 0` the curve returns the toe low
//     asymptote floored at zero, `-black_clip` (or `-black_clip +
//     2*toe_scale` when `toe_scale` is negative, where the asymptotes swap),
//     which is the limit the toe segment reaches as `x -> 0+`.
//   * A non-finite parameter reads as zero, field by field.
//   * `slope <= 0` (after that zeroing) leaves no straight segment and
//     every match solve divides by it, so the curve degrades to the
//     identity on `max(0, x)` -- and its inverse likewise -- rather than
//     reversing or producing NaN.
//   * The toe solve needs `(1 + bt) / (1 - bt)` positive and
//     `toe_scale != 0`, where `bt = (0.18 + black_clip) / toe_scale - 1`;
//     outside that, or when `toe > 0.8`, `toe_match` falls back to the
//     straight-segment solve, which anchors grey on the straight segment.
//   * `toe_scale == 0` collapses the toe segment to the flat value
//     `-black_clip`; `shoulder_scale == 0` collapses the shoulder to
//     `1 + white_clip`. Negative scales keep their formula: the asymptotes
//     swap ends, but with `slope > 0` the branch derivative stays positive.
//   * `shoulder_match == toe_match` would divide by zero in the blend
//     weight; the weight is then the step `L > toe_match`, the limit of
//     both the normal and the inverted blend as the interval closes.
//   * The inverse reads a non-finite or non-positive display value as 0
//     (nothing at or below the forward curve's low end has a preimage other
//     than black), and a value at or above the shoulder asymptote returns
//     the top of its log bracket, the largest input the bracket holds.

#include "whale/core/Config.h"
#include "whale/math/Vec.h"

namespace whale::stock {

// The five numbers that shape the curve. The defaults are the ACES preset.
struct Params {
    f32 slope = 0.91f;
    f32 toe = 0.53f;
    f32 shoulder = 0.23f;
    f32 black_clip = 0.0f;
    f32 white_clip = 0.035f;
};

// Standard preset rows for the family, in (slope, toe, shoulder, black
// clip, white clip) order. `kAces` is the `Params` default above.
inline constexpr Params kUncharted{0.63f, 0.55f, 0.47f, 0.0f, 0.01f};
inline constexpr Params kHable{0.65f, 0.63f, 0.45f, 0.0f, 0.0f};
inline constexpr Params kLegacy{0.98f, 0.30f, 0.22f, 0.0f, 0.025f};
inline constexpr Params kAces{0.91f, 0.53f, 0.23f, 0.0f, 0.035f};

// The anchored grey: input 0.18 maps to output 0.18 in both match solves.
inline constexpr f32 kGreyPoint = 0.18f;

// The per-channel filmic curve: a scene-linear channel value becomes a
// display-referred value on the same curve for every channel. The output
// approaches `1 + white_clip` (not 1) for very large inputs and is floored
// at zero; see the header for the degenerate-parameter guards.
[[nodiscard]] f32 filmic_curve(f32 linear, const Params& params);

// Componentwise form, exactly the scalar curve applied per channel.
[[nodiscard]] Vec3 filmic_curve(Vec3 linear, const Params& params);

// The inverse curve, derived by bisection on `filmic_curve` in log10 space
// (see the header): a display value becomes the scene-linear value that
// maps to it. Display values at or below the curve's low end return black;
// values at or above the shoulder asymptote return the top of the search
// bracket.
[[nodiscard]] f32 filmic_curve_inverse(f32 display, const Params& params);

// Componentwise form, exactly the scalar inverse applied per channel.
[[nodiscard]] Vec3 filmic_curve_inverse(Vec3 display, const Params& params);

} // namespace whale::stock
