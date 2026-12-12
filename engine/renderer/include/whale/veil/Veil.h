#pragma once

// Veil: what a medium looks like, independent of how it shades.
//
// A participating medium can be described two ways, and they are not the same
// number. The *albedo* is the fraction of light the medium scatters rather than
// absorbs -- one if every photon that enters eventually leaves, zero if the
// medium is pure ink. The *base colour* is what a surface actually returns when
// lit, and it is much darker than the albedo for any real medium, because a
// photon that scatters might be sent back out the way it came or off to the
// side, and an isotropic measurement sees none of that.
//
// The relation between the two is the Kulla-Conty conversion, fitted against
// Monte-Carlo transport. It is what an artist dials: base colour, because that
// is what they can see. It is what a simulation needs: albedo, because that is
// what the transport equation conserves. Getting either from the other is the
// whole point of this module, and the fit comes with a closed-form inverse, so
// the round trip is exact rather than iterative.
//
// The rest of the parameterization follows from the mean free path -- the
// average distance light travels before interacting -- which is the reciprocal
// of the extinction coefficient, and from which the scattering and absorption
// coefficients come. A transparent object authored as "this colour at this
// thickness" is the same medium read backwards.
//
// Everything is graphics-independent: the round trip, the coefficient
// identities, the endpoint behaviour, and the slab directional albedo can all be
// pinned by tests without a device.

#include "whale/core/Config.h"
#include "whale/math/Vec.h"

namespace whale::veil {

// A medium described every way at once, so a caller can read whichever
// parameterization it needs without recomputing.
struct MediumParams {
    Vec3 scattering{};      // sigma_s, inverse metres
    Vec3 absorption{};      // sigma_a, inverse metres
    Vec3 extinction{};      // sigma_t = sigma_s + sigma_a
    Vec3 mean_free_path{};   // 1 / sigma_t, metres
    Vec3 albedo{};           // sigma_s / sigma_t
    Vec3 base_colour{};      // what a lit surface returns, 0..1
};

// ---------------------------------------------------------------------------------------------
// Albedo <-> base colour
// ---------------------------------------------------------------------------------------------

// The reflectance a lit surface of this medium returns. Monotone in the albedo,
// and identity at both ends: a medium that scatters nothing returns nothing, and
// one that scatters everything returns everything.
[[nodiscard]] Vec3 base_colour_from_albedo(const Vec3& albedo, f32 anisotropy = 0.0f);

// The inverse. Closed form, so the pair round trips exactly instead of being
// solved per channel.
[[nodiscard]] Vec3 albedo_from_base_colour(const Vec3& base_colour, f32 anisotropy = 0.0f);

// ---------------------------------------------------------------------------------------------
// From the mean free path
// ---------------------------------------------------------------------------------------------

// A medium from the fraction of light it scatters and the distance light
// travels before interacting. A zero mean free path is an opaque medium: the
// extinction coefficient is floored rather than divided by.
[[nodiscard]] MediumParams medium_from_albedo(const Vec3& albedo, const Vec3& mean_free_path);

// The same, from what a lit surface returns rather than from the scattering
// fraction. This is the authoring path: dial a colour and a distance.
[[nodiscard]] MediumParams medium_from_base_colour(const Vec3& base_colour,
                                                    const Vec3& mean_free_path);

// ---------------------------------------------------------------------------------------------
// From a measured transmittance
// ---------------------------------------------------------------------------------------------

// What a slab of this medium transmits. Equivalent to exp(-extinction*thickness), so
// the pair is exact.
[[nodiscard]] Vec3 transmittance_from_extinction(const Vec3& extinction, f32 thickness);

// The same through the mean free path.
[[nodiscard]] Vec3 transmittance_from_mean_free_path(const Vec3& mean_free_path, f32 thickness);

// What a measured transmittance over a known thickness says about the medium.
// Both are clamped at a floor rather than dividing by a zero thickness.
[[nodiscard]] Vec3 extinction_from_transmittance(const Vec3& transmittance, f32 thickness);
[[nodiscard]] Vec3 mean_free_path_from_transmittance(const Vec3& transmittance, f32 thickness);

// ---------------------------------------------------------------------------------------------
// Slab directional albedo
// ---------------------------------------------------------------------------------------------

// Fade that takes the fitted slab response to zero for the two extremes it
// cannot describe: a medium too dark to scatter anything, and one whose mean
// free path runs past the range the fit was measured over.
[[nodiscard]] Vec3 slab_directional_albedo_fade(const Vec3& base_colour,
                                                const Vec3& mean_free_path);

// Directional albedo of a one-metre slab of this medium for a punctual light,
// from Imageworks' measurement fit. It is what makes a thin fog bank tinted
// rather than colourless.
[[nodiscard]] Vec3 slab_punctual_directional_albedo(const MediumParams& medium);

// Directional albedo of the same one-metre slab, but for environment light:
// radiance arriving uniformly from the whole hemisphere rather than from one
// direction. This is not the punctual number rescaled -- it is a separate
// measurement fit with its own coefficients, and for a conservative medium it
// is several times larger, because a hemisphere of incoming light keeps
// re-illuminating the slab after every scatter. The closed-form (ALU) fit
// drops the view and light angles entirely, so the result depends only on the
// base colour and the mean free path, like the punctual fit.
//
// The coefficients are a transcribed empirical fit, not a derivation: they were
// fitted to measurements over a base-colour range of 0.1 to 1, are only valid
// for a mean free path of at least 0.01 metres (the input is clamped to that),
// and are faded to zero outside the measured range by
// slab_directional_albedo_fade. They should therefore be trusted to the
// accuracy of a fit against transport, not to the last digit.
//
// This returns the raw directional albedo for a uniform hemisphere radiance of
// one. An environment-lighting integrator that folds in a spherical-harmonic
// diffuse term (which integrates the cosine over the hemisphere to pi, where
// the fit's uniform hemisphere integrates to 2*pi) still has to apply that
// split-sum factor of (1/pi)*(2*pi) = 2 itself; the scaled value can exceed
// one and is not itself an albedo.
[[nodiscard]] Vec3 slab_env_directional_albedo(const MediumParams& medium);

} // namespace whale::veil