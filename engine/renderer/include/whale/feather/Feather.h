#pragma once

// Feather: antialiased alpha-test coverage from screen-space derivatives.
//
// The hard cutout in the PBR shader discards a fragment outright when its
// sampled alpha falls below the cutoff (shaders/glsl/pbr.frag: `base.a <
// material.alpha_cutoff`). At grazing angles and distance that binary edge
// shimmers: a pixel is either fully foliage or fully sky from one frame to
// the next. This module replaces the step with a coverage value — the
// fraction of the pixel the above-threshold region plausibly fills — so
// alpha-tested foliage, decals and signs blend at their edges instead.
//
// The formula is ported from Unreal Engine's `AntialiasedTextureMask`
// (Engine/Shaders/Private/Common.ush:1477-1523):
//
//     Result = saturate(Threshold
//                       + (Sample - Threshold) / (Width * max(|ddx|, |ddy|)))
//
// with `WidthConst = 1` in the source (line 1483; fragments of 1..1.5 are
// suggested there). UE lines 1515-1520 are the core kept here: the gradient
// magnitude is the Chebyshev (max-component) length, not the Euclidean one,
// and the result is saturated to [0, 1]. Measured against an exact polygon
// oracle (linear field over the pixel square, swept over gradient angle),
// the Chebyshev choice deviates from true coverage by at most 0.125 at
// t = 0.5 (worst at a 45-degree gradient; an axis-aligned gradient is
// exact). A Euclidean-length variant would deviate by at most 0.043 — the
// max() is UE's documented cheap approximation (Common.ush:1505), kept
// verbatim so Whale matches the source behaviour.
//
// Two pinned properties follow from the source formula and are easy to
// misread as bugs:
//
//   * Anchor: when `value == threshold` the result is the threshold itself,
//     not 0.5. True coverage of a half-plane through the pixel centre is
//     0.5, so for threshold != 0.5 the formula carries a |t - 0.5| bias at
//     the centre (measured: total error vs exact coverage reaches 0.28 at
//     t = 0.25/0.75 and 0.5 at t = 0/1). That bias is inherited from UE
//     unchanged; the tests pin it explicitly.
//
//   * Zero gradient: the source divides by zero. The limit as the gradient
//     tends to 0+ is a hard step at the threshold (+inf above, -inf below,
//     saturating to 1/0), while the anchor point stays at the threshold for
//     every positive gradient. The port implements exactly that extension:
//     gradient 0 returns 1 above the threshold, 0 below it, and the
//     threshold itself at it.
//
// `width` is the transition width in pixels (UE's WidthConst): the
// unsaturated band spans `width * max(|ddx|, |ddy|)` of value around the
// threshold — measured over an expanded pixel cell, the coverage matches
// the exact area for axis-aligned gradients at every width. (Along the
// true gradient direction at 45 degrees the perpendicular band is
// width/sqrt(2) pixels, a consequence of the Chebyshev length above.)
//
// Channel selection is deliberately not part of this module. UE folds it
// into the function (MaskConst/dot at lines 1480/1510; the LDR overload at
// 1529-1552 is a duplicate kept out for the same reason), but Whale's
// caller already works on a scalar — `base.a` in pbr.frag — so the caller
// extracts the channel and supplies its screen-space derivatives (DDX/DDY
// intrinsics, replaced here by plain `ddx`/`ddy` arguments). Passing
// `material.alpha_cutoff` as `threshold` keeps the semantics of the shader
// cutout it replaces.
//
// Inputs follow the house convention: non-finite value, derivative and
// threshold components read as zero, and a non-positive or non-finite
// `width` reads as the UE default of 1 pixel, so corrupt parameters degrade
// to a plain threshold comparison instead of poisoning the frame. The
// threshold itself is not clamped to [0, 1] (UE does not clamp it either);
// the saturated result absorbs out-of-range thresholds.

#include "whale/core/Config.h"

namespace whale::feather {

// Antialiased coverage for one scalar sample: `value` is the sampled
// channel (e.g. alpha), `ddx`/`ddy` its per-pixel screen-space derivatives,
// `threshold` the alpha cutoff the hard test compared against, and `width`
// the transition width in pixels (default 1, the UE WidthConst).
[[nodiscard]] f32 antialiased_mask(f32 value, f32 ddx, f32 ddy, f32 threshold, f32 width = 1.0f);

} // namespace whale::feather
