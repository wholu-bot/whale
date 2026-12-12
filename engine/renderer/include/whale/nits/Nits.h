#pragma once

// Nits: absolute-luminance transfer functions -- PQ (ST 2084) and HLG
// (BT.2100), both directions, plus the HLG OOTF.
//
// The sRGB pair in `whale/renderer/ColorPipeline.h` covers the SDR display
// path: scene linear in, encoded code out, with the decode clamped into
// [0, 1] and the encode floored at zero. This module is the HDR counterpart.
// It keeps the same naming convention -- `*_encode` turns linear light into
// a signal code, `*_decode` turns a signal code back into linear light --
// and adds the unit to the name where a transfer function has two natural
// linear scales:
//
//   * `_normalized` -- linear luminance divided by the PQ signal maximum,
//     so 1.0 means 10000 cd/m^2 (nits) and the code and the linear value
//     both live in the nominal [0, 1] signal range;
//   * `_nits` -- absolute luminance in cd/m^2, the quantity a display's
//     peak-brightness setting is quoted in.
//
// PQ is absolute by construction: one code value always means the same
// number of nits, so the studio monitors' calibration *is* the transfer
// function. Code 0 is 0 nits, code 1 is 10000 nits. Two corners of the
// formula are worth knowing. There is a dead zone at the bottom: codes
// below `c1^m2` (about 7.3e-7) decode to exactly zero, and encoding zero
// linear light returns that same 7.3e-7 code -- it decodes straight back
// to zero, so the round trip through black is exact even though the code
// is not. And the encode does not clamp above one, mirroring
// `srgb_encode`: a linear input past the signal maximum extrapolates to a
// code past 1 (towards an asymptote near 2) instead of saturating; a real
// display signal clamps to [0, 1] at the output stage.
//
// HLG is relative: the code is a scene-referred signal and the linear
// value is scene linear normalised so that a full-range scene signal is
// 1.0. Turning it into displayed nits needs the display's peak luminance
// and system gamma -- the OOTF below. The OETF pair itself is odd: negative
// linear values (out-of-gamut scene colours) encode through the sign/abs
// branch -- `hlg_encode(-x) == -hlg_encode(x)` exactly in float, and
// likewise for the decode -- and neither direction clamps its magnitude,
// so the odd extension composes with the round trip on both sides of zero.
//
// Measured in f32 on a 2000-point log grid over [1e-6, 1] (double oracle in
// the tests): the PQ code round trip drifts at most 1.3e-5 relative, the PQ
// linear round trip at most 8.9e-5 relative (the large power amplifies
// float rounding on the way through the code), and the HLG round trips in
// both directions at most 3.6e-7 relative.
//
// HLG breakpoint. The two branches meet at linear 1/12 (code 0.5). Both
// branches give code 0.5 there, and the derivative is continuous too --
// 3.0 from below and above for the encode, 1/3 for the decode -- because
// the constants are built that way (`b = 1 - 4a`, `c = 0.5 - a*log(4a)`):
// in the double oracle the branch values agree to under 1e-16 and the
// one-sided derivatives to under 1e-15. What a finite difference sees at
// the breakpoint is ordinary truncation (the jump shrinks proportionally
// to the step), not a kink in the curve; the tests pin both facts.
//
// OOTF. `hlg_decode_with_ootf` is the full BT.2100 HLG EOTF: inverse OETF,
// then `peak * Ys^(gamma-1) * E` with `Ys` the BT.2020 luminance of the
// decoded colour (weights 0.2627, 0.6780, 0.0593). The gain is a single
// scalar per pixel, so hue direction is preserved: a grey input stays the
// same grey, only brighter, and a colour input scales uniformly in every
// channel. Black (and any colour whose luminance is not positive) returns
// black -- the `Ys > 0` guard keeps the power away from a non-positive
// base. At the reference defaults (1000 nits, gamma 1.2) a full-range grey
// signal displays at exactly the peak.
//
// Guards, following the house convention for CPU transfer oracles:
// non-finite inputs read as zero everywhere. PQ codes clamp into [0, 1]
// before decoding; PQ linear inputs floor at zero before encoding. HLG
// magnitudes saturate only at overflow distance (linear beyond 1e30,
// codes beyond about 15), far outside the signal range, so every finite
// input returns a finite output. For the OOTF a non-finite or negative
// peak reads as zero (black) and a non-finite system gamma reads as 1.0
// (no gain shaping); a non-finite gain also reads as zero rather than
// propagating.

#include "whale/core/Config.h"
#include "whale/math/Vec.h"

namespace whale::nits {

// The PQ (ST 2084) signal maximum: code 1.0 is this many nits.
inline constexpr f32 kPqWhiteNits = 10000.0f;

// Reference-display defaults for the HLG OOTF: a 1000-nit peak and the
// BT.2100 reference system gamma.
inline constexpr f32 kHlgDefaultPeakNits = 1000.0f;
inline constexpr f32 kHlgDefaultSystemGamma = 1.2f;

// ST 2084 inverse EOTF, normalised units: a PQ code in [0, 1] (clamped)
// becomes linear luminance as a fraction of `kPqWhiteNits`.
[[nodiscard]] f32 pq_decode_normalized(f32 pq_code);

// ST 2084 inverse EOTF, absolute units: a PQ code in [0, 1] (clamped)
// becomes luminance in nits (cd/m^2), 0 at code 0 and `kPqWhiteNits` at
// code 1.
[[nodiscard]] f32 pq_decode_nits(f32 pq_code);

// ST 2084 EOTF inverse companion, normalised units: linear luminance as a
// fraction of `kPqWhiteNits` becomes a PQ code. Negative and non-finite
// inputs read as zero linear (the dead-zone code, which decodes back to
// zero); inputs above 1 extrapolate past code 1, like `srgb_encode`.
[[nodiscard]] f32 pq_encode_normalized(f32 linear_normalized);

// ST 2084 forward transform, absolute units: luminance in nits becomes a
// PQ code.
[[nodiscard]] f32 pq_encode_nits(f32 nits);

// BT.2100 HLG inverse OETF: a scene-linear normalised value (full-range
// scene signal is 1.0; negative values are the odd extension) becomes its
// signal code E'.
[[nodiscard]] f32 hlg_encode(f32 linear);

// BT.2100 HLG OETF inverse: a signal code E' (negative values are the odd
// extension) becomes scene-linear normalised light.
[[nodiscard]] f32 hlg_decode(f32 encoded);

// Full BT.2100 HLG EOTF: inverse OETF, then the OOTF gain
// `peak_luminance * Ys^(system_gamma-1)` with `Ys` the BT.2020 luminance
// of the decoded colour. Returns absolute luminance in nits. A decoded
// luminance that is not positive returns black.
[[nodiscard]] Vec3 hlg_decode_with_ootf(Vec3 encoded,
                                        f32 peak_luminance = kHlgDefaultPeakNits,
                                        f32 system_gamma = kHlgDefaultSystemGamma);

// Componentwise forms, exactly the scalar transform applied per channel.
[[nodiscard]] Vec3 pq_decode_normalized(Vec3 pq_code);
[[nodiscard]] Vec3 pq_decode_nits(Vec3 pq_code);
[[nodiscard]] Vec3 pq_encode_normalized(Vec3 linear_normalized);
[[nodiscard]] Vec3 pq_encode_nits(Vec3 nits);
[[nodiscard]] Vec3 hlg_encode(Vec3 linear);
[[nodiscard]] Vec3 hlg_decode(Vec3 encoded);

} // namespace whale::nits
