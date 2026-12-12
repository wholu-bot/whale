#pragma once

// Rebound: giving back the indirect light an occlusion factor appears to take,
// and keeping a reflection out of the occluded part of the sky.
//
// An ambient occlusion factor is a one-bounce answer. It says what share of the
// hemisphere arrives directly, and a shading path that simply multiplies by it
// throws away the rest of the story: light that reached the occluder, bounced
// off it, and so reached the surface anyway. The longer the light path gets,
// the more real energy a plain multiplication loses, and the loss is worst
// exactly where the occlusion is strongest and the single factor looks most
// convincing. This module's diffuse half puts that energy back with a fitted
// rescale: two curves of the occlusion factor describe how much of the direct
// term survives and how much returns by way of a further bounce, and the
// surface's own albedo decides how much of the returning share it keeps, which
// is the part the geometry of multibounce transport actually depends on.
//
// The specular half answers the mirror question. A bent normal says the light
// that gets through arrives from one side of the sky -- a cone of half-angle
// `ao * pi` about the bent direction -- while a rough reflection gathers light
// from a cone of its own, `max(roughness, 0.1) * pi` wide about the reflection
// vector. How much specular survives is how much those two cones overlap, and
// the overlap of two cones on a sphere is answered here with a smooth angular
// ramp: full when one cone sits inside the other, nothing when they pull
// apart, and a Hermite falloff in between.
//
// Conventions. The ambient occlusion factor is clamped to [0, 1] wherever it
// enters, and a non-finite factor reads as zero. Diffuse components are read
// as given (the physical range is [0, 1]); a non-finite component reads as
// zero. Cone angles are magnitudes: a negative or non-finite angle reads as
// zero. The specular entry point expects unit normal and view vectors and
// normalizes anything else; a degenerate normal or view reads as +Z.

#include "whale/core/Config.h"
#include "whale/math/Vec.h"

namespace whale::rebound {

// The first rescaled share of an occlusion factor `ao`:
//
//     ao * (1 + (1 - ao)^(3/4) / 2)
//
// Zero at `ao = 0` and one at `ao = 1`, rising between them -- and overshooting
// near the top: above an `ao` of roughly 0.95 the curve climbs past one, peaks
// at about 1.0061 near `ao = 0.983`, and settles back to exactly one at full
// visibility. The overshoot is in the fitted curve itself, not an artefact of
// evaluating it, and it is preserved rather than clamped away.
[[nodiscard]] f32 bounce0_rescale(f32 ambient_occlusion);

// The second rescaled share, the part that arrives by way of a further bounce:
//
//     27.576937094210385 * ao * (1 - ao)^1.5 * exp(-3.3364392003423804 * ao^(1/4))
//
// Zero at both ends -- nothing returns when nothing arrives, and nothing needs
// returning when everything does -- with a single hump peaking at about 0.4254
// near `ao = 0.222`.
[[nodiscard]] f32 bounce1_rescale(f32 ambient_occlusion);

// The occlusion factor `ao` remapped for distant illumination, per channel of
// the surface's `diffuse` albedo:
//
//     F0 + diffuse / max(1 - diffuse * Tau, 1e-5) * F1,
//     Tau = 1 - F1 / max(1 - F0, 1e-5)
//
// where `F0` and `F1` are the two rescaled shares above. The anchors are the
// transport in miniature. A black surface keeps only the first share. A white
// surface returns one at every occlusion -- the bounce chain hands back exactly
// what the occlusion removed -- except inside the first curve's overshoot band
// near full visibility, where it peaks a few thousandths over. At `ao = 0` the
// result is zero on every channel; at `ao = 1` it is one.
[[nodiscard]] Vec3 distant_illumination_rescale(Vec3 diffuse, f32 ambient_occlusion);

// How much two cones on the sphere overlap, given their half-angles `first`
// and `second` and the angle `separation` between their axes. One when the
// narrower cone's axis lies inside the wider cone (`separation` no more than
// the difference of the half-angles), zero once the cones pull apart
// (`separation` at least the sum), and a smoothstep falloff between the two:
// with `x = 1 - (separation - |first - second|) / (2 * min(first, second))`
// clamped to [0, 1], the result is `x^2 * (3 - 2x)`, so the midpoint of the
// crossing answers exactly one half.
//
// A zero half-angle is a ray rather than a cone: it meets the other cone when
// the separation is no more than the other half-angle, and two rays meet only
// when coaxial. The result always lies in [0, 1].
[[nodiscard]] f32 cone_cone_intersection(f32 first, f32 second, f32 separation);

// The specular share that survives the occlusion described by a bent normal.
//
// `bent_normal_occlusion` is the bent direction scaled by `ao` -- its length
// carries the occlusion factor -- so dividing its alignment with the reflection
// vector by `ao` (fenced at 0.001) recovers the cosine of the angle between
// the bent direction and the reflection of `view` about `normal`. That angle
// feeds the cone overlap between the reflection cone, of half-angle
// `max(roughness, 0.1) * pi`, and the unoccluded cone, of half-angle
// `ao * pi` about the bent direction.
//
// Near complete occlusion the bent direction itself stops meaning anything, so
// the result is faded to zero as `ao * pi` falls below 0.3 radians: the fade is
// `clamp((ao * pi - 0.1) / 0.2, 0, 1)`, gone by `ao` of about 0.032 and full
// from about 0.0955. `roughness` is expected in [0, 1]; values below the 0.1
// floor widen nothing, and a non-finite roughness reads as zero, hence as the
// floor. The result always lies in [0, 1].
[[nodiscard]] f32 specular_occlusion(Vec3 normal, f32 roughness, f32 ambient_occlusion, Vec3 view,
                                     Vec3 bent_normal_occlusion);

} // namespace whale::rebound
