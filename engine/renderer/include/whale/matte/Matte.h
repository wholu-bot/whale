#pragma once

// Matte: rough diffuse BRDFs for a dielectric surface whose microfacets each
// scatter diffusely -- the response of chalk, plaster, unglazed ceramic and
// worn paint, where the surface is neither flat Lambert nor a Burley lobe.
//
// Two fitted models are provided, plus a wrapper that drives one of them with
// the material's roughness the way a GGX-normalled rough surface needs:
//
//  - gotanda: a fitted lobe built from a Fresnel-like view factor, a light
//    factor, a view-dependent back-scatter term and a forward/back branch on
//    the sign of `cos_ri = VoL - NoV * NoL`. At `NoV = NoL = VoH = 1` and
//    roughness 0 it reads exactly `albedo * 1.008 / pi` (the light factor, view factor and
//    back-scatter terms are 1, 1 and 0 there, and the lobe scale is
//    `21/20 * (1 - 0.04)`).
//
//  - eon: an energy-shaped rough diffuse. A single-channel shaping term
//    scales the single-scattering part, and a multiple-scattering remainder
//    is added back through the albedo itself, so the directional albedo
//    stays close to the albedo at every view angle. It is *not* reciprocal:
//    the multiple-scattering remainder is shaped by the view cosine only, so
//    swapping view and light changes the value. Measured on a white albedo,
//    the swap changes the BRDF by at most about 0.065 (at roughness 1, one
//    cosine 0 and the other 1); it is exactly reciprocal at roughness 0 and
//    whenever `NoV == NoL`.
//
//  - ggx_rough: the rough-surface wrapper. It derives `VoL` from `VoH`,
//    saturates its cosines, and evaluates the energy-shaped model at the
//    effective roughness `roughness * 0.4 * retro_weight`. The 0.4 band is
//    the range where that model tracks a ground-truth GGX-microfacet diffuse
//    lobe; `retro_weight` 0 therefore reads as plain Lambert at any roughness.
//
// Energy, measured by hemisphere quadrature of `f * NoL` over the light
// direction (Gauss-Legendre in `NoL` by azimuth, white albedo): the
// energy-shaped model's directional albedo peaks at about 1.020 (roughness
// 1, grazing view) -- close to, but not strictly under, one, so no test
// asserts a hard unit bound. The fitted model's white directional albedo
// peaks at about 1.060 under the same quadrature. Neither lobe is clamped
// to a unit albedo here; callers that need a furnace bound apply their own.
//
// Both fitted lobes can dip below zero in a corner of their domain (the
// fitted model at grazing light seen against the view, roughness near 0;
// the energy-shaped bracket for cosine triples no pair of directions can
// produce). The lobe bracket saturates at zero before the albedo is applied,
// so a non-negative albedo never yields a negative BRDF from this module.
// The fitted model's dip, unclamped, bottoms out near -0.009 in BRDF units;
// the clamp only ever touches that small region.
//
// Conventions. `roughness` is the *perceptual* material roughness in [0, 1]
// -- the same scale the material parameters and the lustre diffuse models
// use -- clamped to that range, with non-finite reading as 0. It is not an
// alpha or alpha2: the fitted model squares it internally
// (`a = roughness^2`, `a2 = a^2`), and the energy-shaped model uses it
// linearly. Zero is a meaningful endpoint here (the energy-shaped model at
// roughness 0 is exactly Lambert, and the fitted model's normal-incidence
// anchor above is at roughness 0), so there is deliberately no roughness
// floor: the 0.045 floor the specular GGX path applies exists because a
// specular density is singular at zero width, which neither diffuse lobe is.
//
// Cosines: `no_v`, `no_l` and `vo_h` saturate into [0, 1]; `vo_l` is the
// signed cosine between view and light directions and clamps into [-1, 1]
// (it is legitimately negative for opposed directions). Non-finite cosines
// read as 0. `albedo` components are cleaned of non-finite values but not
// range-clamped. `retro_weight` clamps into [0, 1].
//
// The energy-shaped model's shaping term divides by
// `max(NoV, NoL)` guarded below at 1e-6. At the double-grazing corner
// `NoV = NoL = 0` with `VoL > 0` that guard is what bounds the term, and the
// BRDF there is large but finite (about 2.5e5 at roughness 1, white albedo);
// its contribution under a hemisphere integral stays finite because the
// `NoL` factor cancels the singularity. Callers evaluating that exact corner
// pointwise should expect the large value, not a clamped one.

#include "whale/core/Config.h"
#include "whale/math/Vec.h"

namespace whale::matte {

// The fitted rough-diffuse lobe. `vo_h` is the cosine between the view
// direction and the half-vector; `vo_l` is derived from it as
// `2 * VoH^2 - 1`. Returns a BRDF value (multiply by the incoming radiance
// and by `NoL` for outgoing light). See the module note for the roughness
// convention, the signs the lobes saturate at, and the normal-incidence
// anchor at roughness 0.
[[nodiscard]] Vec3 gotanda(const Vec3& albedo, f32 roughness, f32 no_v, f32 no_l, f32 vo_h);

// The energy-shaped rough-diffuse lobe, from cosines only: `vo_l` is the
// signed cosine between the view and light directions. Not reciprocal in
// `no_v`/`no_l` (see the module note); exactly Lambert (`albedo / pi`) at
// roughness 0 for every cosine triple.
[[nodiscard]] Vec3 eon(const Vec3& albedo, f32 roughness, f32 no_v, f32 no_l, f32 vo_l);

// The GGX-rough wrapper: the energy-shaped lobe at the effective roughness
// `0.4 * roughness * retro_weight`, with `vo_l` derived from the saturated
// `vo_h` as `2 * VoH^2 - 1`. `no_h` is saturated and then unused by this
// form -- it is kept in the signature so a half-vector caller can pass its
// cosines without repacking. `retro_weight` 0 is plain Lambert; 1 maps the
// full material roughness into the [0, 0.4] band.
[[nodiscard]] Vec3 ggx_rough(const Vec3& albedo, f32 roughness, f32 no_v, f32 no_l, f32 vo_h, f32 no_h,
                             f32 retro_weight);

} // namespace whale::matte
