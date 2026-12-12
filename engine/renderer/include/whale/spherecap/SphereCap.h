#pragma once

// SphereCap: the largest half-vector cosine a spherical light can reach.
//
// A spherical source does not shine from one direction: from the shading
// point it covers a *cap* of directions, every direction within the angular
// radius `alpha` of the direction to its centre. A microfacet specular lobe
// reads the half-vector cosine `NoH` of the centre direction, but the light
// that actually produces the highlight may come from anywhere in the cap, so
// the centre value both under-reads the highlight and lets `NoH` sit above
// what any direction in the cap can produce. This module replaces the centre
// cosines with the cosines of the cap direction that maximises `NoH` --
// the most aligned half-vector the source can be seen through.
//
// Two constructions are provided, selected by `newton_iteration`:
//
//   * plain -- the cap-boundary direction closest to the perfect-reflection
//     direction, reached by rotating the centre direction towards it by
//     exactly `alpha` in their common plane. The perpendicular components
//     below are that rotation written in cosines only.
//   * refined -- one rotation step beyond the plain direction, in the plane
//     spanned by the rotation direction and the binormal of the
//     (normal, view, light) frame, solving for the angle that stationarises
//     `NoH` along the cap boundary. It is a single Newton step from the
//     plain direction, not an iteration to convergence.
//
// Measured against an independent brute-force maximisation over the cap
// (grid plus pattern refinement, in the tests) on a 500-point grid of
// geometries (`NoV` in {0.05...1}, `NoL` in {-0.3...0.9}, four azimuths,
// `sin_alpha` in {0.05...1}): neither construction ever exceeds the true
// maximum (the largest signed error is the brute force's own 1.3e-8 miss at
// a sharp peak), because both evaluate a real direction in the cap. The
// plain construction is monotone in `sin_alpha` and never below the point
// value on that grid. The refined construction is far more accurate away
// from grazing views -- worst error 0.0152 for `NoV >= 0.55` and 7.9e-6 for
// `NoV >= 0.8`, against 0.0733 and 0.0108 for the plain one -- but at grazing
// views (`NoV` near 0.05..0.3) its one step can overshoot: on the same grid
// it under-reads by up to 0.95, falls below the point value in 18 cases, and
// loses monotonicity in `sin_alpha`. Callers that need the guarantee use the
// plain form; callers that need the accuracy at ordinary views use the
// refined one. The tests pin both behaviours, so the flaw is a measured
// property of this module rather than a surprise.
//
// Conventions. `sin_alpha` is the sine of the angular radius `alpha` -- for
// a spherical source of radius `r` whose centre is at distance `d` from the
// shading point, `r / d` while the point is outside the source. It clamps
// into [0, 1]: zero is a point light and returns the point frame unchanged.
// A value above one -- a shading point inside the source sphere, where
// `r / d` stops being a sine -- saturates to one and reads as the
// hemisphere cap of a touching source (`d = r`), *not* as the whole sphere
// of directions an interior point would see; that saturation is a guard,
// and a caller that truly surrounds the point must not rely on it.
//
// The cosines are signed: `no_l` may be negative when the centre direction
// is below the horizon but the cap still reaches above it, which is the
// case this clamp exists for, so none of them saturate at zero; they clamp
// into [-1, 1] and non-finite values read as 0. `no_h` and `vo_h` saturate
// into [0, 1], as the half-vector cosines they are.
//
// When the perfect-reflection direction already lies inside the cap
// (`RoL = 2*NoL*NoV - VoL >= cos(alpha)`), the maximum is `NoH = 1` with
// `VoH = |NoV|`; the frame then keeps the centre `no_l`/`vo_l`, because the
// specular term that reads this result weights by the centre light cosine
// while the half-vector cosine is the clamped one.
//
// Degenerate corners, all returning finite frames: the reflection direction
// antipodal to the centre direction (`RoL` at -1, where the rotation
// direction's perpendicular component vanishes and the closed form divides
// by it) returns the point frame unchanged; `vo_l = -1` (view opposite the
// effective light, so the half-vector is undefined) reads `no_h = vo_h = 0`;
// a non-finite refined step falls back to the plain direction.

#include "whale/core/Config.h"

namespace whale::spherecap {

// The shading cosines of one (effective) light direction: the cosines
// against the normal and the view, and the half-vector cosines derived
// from them. `no_l` and `vo_l` are signed; `no_h` and `vo_h` saturate.
struct Frame {
    f32 no_l = 0.0f;
    f32 no_v = 0.0f;
    f32 vo_l = 0.0f;
    f32 no_h = 0.0f;
    f32 vo_h = 0.0f;
};

// The point-light frame: the cosines as given (cleaned per the module note),
// with `no_h`/`vo_h` derived from their sums. This is the `sin_alpha = 0`
// case of `sphere_cap_frame`.
[[nodiscard]] Frame point_frame(f32 no_v, f32 no_l, f32 vo_l);

// The cap-clamped frame for a spherical source whose angular radius has
// sine `sin_alpha`: the effective light direction is moved to the cap
// direction described in the module note, and `no_h`/`vo_h` are recomputed
// from it (saturated). `newton_iteration` selects the refined construction.
[[nodiscard]] Frame sphere_cap_frame(f32 no_v, f32 no_l, f32 vo_l, f32 sin_alpha,
                                     bool newton_iteration);

// The clamped `NoH` alone: the `no_h` of `sphere_cap_frame` with the same
// arguments, for callers that weight a specular lobe by the largest
// half-vector cosine the source can reach and keep their own direction.
[[nodiscard]] f32 sphere_max_no_h(f32 no_v, f32 no_l, f32 vo_l, f32 sin_alpha,
                                  bool newton_iteration);

} // namespace whale::spherecap
