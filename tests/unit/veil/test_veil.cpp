#include "whale/veil/Veil.h"
#include "test_framework.h"

#include <cmath>
#include <limits>

namespace {

using namespace whale;
using namespace whale::veil;

} // namespace

TEST_CASE(veil_base_colour_tracks_albedo) {
    // An artist dials base colour; a simulation needs albedo. The two are not
    // the same number: a medium that scatters half its light returns far less
    // than half, because isotropic measurement sees none of the multiple
    // scattering that goes sideways or backwards.
    for (const f32 albedo : {0.1f, 0.25f, 0.5f, 0.75f, 0.9f}) {
        const Vec3 one{albedo, albedo, albedo};
        const Vec3 base = base_colour_from_albedo(one);
        // Monotone in the albedo.
        Vec3 below{albedo - 0.05f, albedo - 0.05f, albedo - 0.05f};
        below.x = std::fmax(below.x, 0.0f);
        below.y = std::fmax(below.y, 0.0f);
        below.z = std::fmax(below.z, 0.0f);
        Vec3 above{albedo + 0.05f, albedo + 0.05f, albedo + 0.05f};
        above.x = std::fmin(above.x, 1.0f);
        above.y = std::fmin(above.y, 1.0f);
        above.z = std::fmin(above.z, 1.0f);
        if (above.x > below.x) {
            CHECK(base.x > base_colour_from_albedo(below).x);
            CHECK(base.x < base_colour_from_albedo(above).x);
        }
        // Darker than the albedo for any real medium, and inside [0, 1].
        CHECK(base.x <= albedo + 1e-6f);
        CHECK(base.x >= 0.0f);
        CHECK(base.x <= 1.0f);
    }
    // Identity at both ends: nothing scatters nothing; everything scatters
    // everything.
    CHECK_NEAR(base_colour_from_albedo(Vec3{0.0f, 0.0f, 0.0f}).x, 0.0f, 1e-6f);
    CHECK_NEAR(base_colour_from_albedo(Vec3{1.0f, 1.0f, 1.0f}).x, 1.0f, 1e-6f);
    CHECK_NEAR(base_colour_from_albedo(Vec3{1.0f, 1.0f, 1.0f}).z, 1.0f, 1e-6f);
    // A mid grey scatters far less than it returns.
    CHECK(base_colour_from_albedo(Vec3{0.5f, 0.5f, 0.5f}).x < 0.5f);
}

TEST_CASE(veil_albedo_round_trips) {
    // The fit has a closed-form inverse, so the pair round trips exactly instead
    // of being solved iteratively per channel.
    for (const f32 albedo : {0.05f, 0.2f, 0.4f, 0.6f, 0.8f, 0.95f}) {
        for (const f32 anisotropy : {0.0f, 0.25f, 0.6f}) {
            const Vec3 one{albedo, albedo, albedo};
            const Vec3 base = base_colour_from_albedo(one, anisotropy);
            const Vec3 back = albedo_from_base_colour(base, anisotropy);
            CHECK_NEAR(back.x, albedo, 2.0e-3f);
        }
    }
    // The two directions are also consistent about which is darker.
    const Vec3 half{0.5f, 0.5f, 0.5f};
    const Vec3 base_half = base_colour_from_albedo(half);
    CHECK(albedo_from_base_colour(base_half).x <= 0.5f + 2.0e-3f);
    CHECK(albedo_from_base_colour(base_half).x >= 0.5f - 2.0e-3f);
    // Endpoints.
    CHECK_NEAR(albedo_from_base_colour(Vec3{0.0f, 0.0f, 0.0f}).x, 0.0f, 1e-3f);
    CHECK_NEAR(albedo_from_base_colour(Vec3{1.0f, 1.0f, 1.0f}).x, 1.0f, 1e-3f);
}

TEST_CASE(veil_coefficients_follow_the_mean_free_path) {
    // The mean free path is the reciprocal of extinction, the scattering
    // coefficient is the albedo times it, and the absorption coefficient is the
    // remainder. Those identities are what make a medium an energy account.
    const Vec3 albedo{0.6f, 0.3f, 0.1f};
    const Vec3 path{1.0f, 2.0f, 4.0f};
    const MediumParams medium = medium_from_albedo(albedo, path);
    CHECK_NEAR(medium.extinction.x, 1.0f, 1e-6f);
    CHECK_NEAR(medium.extinction.y, 0.5f, 1e-6f);
    CHECK_NEAR(medium.extinction.z, 0.25f, 1e-6f);
    CHECK_NEAR(medium.mean_free_path.x, 1.0f, 1e-6f);
    CHECK_NEAR(medium.scattering.x, 0.6f, 1e-6f);
    CHECK_NEAR(medium.absorption.x, 0.4f, 1e-6f);
    // Scattering plus absorption is extinction, per channel.
    for (u32 i = 0; i < 3u; ++i) {
        const f32 s = i == 0 ? medium.scattering.x : (i == 1 ? medium.scattering.y : medium.scattering.z);
        const f32 a = i == 0 ? medium.absorption.x : (i == 1 ? medium.absorption.y : medium.absorption.z);
        const f32 e = i == 0 ? medium.extinction.x : (i == 1 ? medium.extinction.y : medium.extinction.z);
        CHECK_NEAR(s + a, e, 1e-5f);
        CHECK(a >= 0.0f);
        CHECK(s >= 0.0f);
        CHECK(s <= e + 1e-6f);
    }
    // A zero path is an opaque medium, not a division by zero.
    const MediumParams opaque = medium_from_albedo(albedo, Vec3{0.0f, 0.0f, 0.0f});
    CHECK(std::isfinite(opaque.extinction.x));
    CHECK(opaque.absorption.x >= 0.0f);
    // A longer path means a lower extinction coefficient.
    CHECK(medium_from_albedo(albedo, Vec3{8.0f, 8.0f, 8.0f}).extinction.x < medium.extinction.x);
}

TEST_CASE(veil_transmittance_conversions_round_trip) {
    // What a measured transmittance over a known thickness says about the medium
    // must agree with the medium's own exponential decay.
    const Vec3 extinction{0.3f, 0.6f, 1.2f};
    const f32 thickness = 5.0f;
    const Vec3 measured = transmittance_from_extinction(extinction, thickness);
    CHECK(measured.x > measured.z);
    const Vec3 back = extinction_from_transmittance(measured, thickness);
    CHECK_NEAR(back.x, extinction.x, 1e-4f);
    CHECK_NEAR(back.y, extinction.y, 1e-4f);
    CHECK_NEAR(back.z, extinction.z, 1e-4f);
    // The same through the mean free path.
    const Vec3 path{2.0f, 4.0f, 6.0f};
    const Vec3 through = transmittance_from_mean_free_path(path, thickness);
    const Vec3 path_back = mean_free_path_from_transmittance(through, thickness);
    CHECK_NEAR(path_back.x, path.x, 1e-4f);
    // A zero thickness transmits everything.
    CHECK_NEAR(transmittance_from_extinction(extinction, 0.0f).x, 1.0f, 1e-6f);
    // A zero extinction transmits everything; a huge one transmits nothing.
    CHECK_NEAR(transmittance_from_extinction(Vec3{1e-9f, 1e-9f, 1e-9f}, 1.0f).x, 1.0f, 1e-5f);
    CHECK(transmittance_from_extinction(Vec3{1e6f, 1e6f, 1e6f}, 1.0f).x < 1.0e-3f);
    // The reciprocal paths do not divide by zero.
    CHECK(std::isfinite(extinction_from_transmittance(Vec3{0.0f, 0.0f, 0.0f}, 0.0f).x));
    CHECK(std::isfinite(transmittance_from_mean_free_path(Vec3{0.0f, 0.0f, 0.0f}, 1.0f).x));
}

TEST_CASE(veil_slab_directional_albedo_is_fitted_and_faded) {
    // The slab's directional albedo is what makes a thin fog bank tinted rather
    // than colourless. The fit is only valid in its measured range, so the fade
    // takes the two extremes it cannot describe to zero.
    const Vec3 path{0.01f, 0.01f, 0.01f};
    const Vec3 dark{0.0f, 0.0f, 0.0f};
    // A medium that scatters nothing returns nothing, however far light travels.
    CHECK_NEAR(slab_directional_albedo_fade(dark, path).x, 0.0f, 1e-6f);
    const Vec3 white{1.0f, 1.0f, 1.0f};
    // A medium with a mean free path past the last measured sample also returns
    // nothing.
    CHECK_NEAR(slab_directional_albedo_fade(white, Vec3{2000.0f, 2000.0f, 2000.0f}).x, 0.0f, 1e-6f);
    // In between it is positive and bounded.
    const Vec3 middle{0.5f, 0.5f, 0.5f};
    const Vec3 middle_fade = slab_directional_albedo_fade(middle, path);
    CHECK(middle_fade.x > 0.0f);
    CHECK(middle_fade.x <= 1.0f);
    // The dark fade ramps from nothing at black to full strength at ten percent
    // and then saturates, so a brighter base colour does not keep adding.
    CHECK_NEAR(slab_directional_albedo_fade(Vec3{0.0f, 0.0f, 0.0f}, path).x, 0.0f, 1e-6f);
    CHECK_NEAR(slab_directional_albedo_fade(Vec3{0.05f, 0.05f, 0.05f}, path).x, 0.5f, 1e-6f);
    CHECK_NEAR(slab_directional_albedo_fade(Vec3{0.1f, 0.1f, 0.1f}, path).x, 1.0f, 1e-6f);
    CHECK_NEAR(slab_directional_albedo_fade(Vec3{0.8f, 0.8f, 0.8f}, path).x, 1.0f, 1e-6f);
    CHECK(slab_directional_albedo_fade(Vec3{0.05f, 0.05f, 0.05f}, path).x <
          slab_directional_albedo_fade(Vec3{0.1f, 0.1f, 0.1f}, path).x);
    CHECK(std::isfinite(slab_directional_albedo_fade(middle, Vec3{0.0f, 0.0f, 0.0f}).x));
}

TEST_CASE(veil_slab_punctual_directional_albedo_is_bounded) {
    // A one-metre slab of a real medium returns a small, tinted amount of a
    // punctual light; the whole fit is bounded by the medium's own albedo.
    const MediumParams medium =
        medium_from_base_colour(Vec3{0.6f, 0.5f, 0.4f}, Vec3{0.1f, 0.1f, 0.1f});
    const Vec3 da = slab_punctual_directional_albedo(medium);
    for (const f32 value : {da.x, da.y, da.z}) {
        CHECK(value >= 0.0f);
        CHECK(value <= 1.0f);
        CHECK(std::isfinite(value));
    }
    // A longer mean free path gives a dimmer slab, over the measured range.
    const MediumParams short_path =
        medium_from_base_colour(Vec3{0.6f, 0.5f, 0.4f}, Vec3{0.02f, 0.02f, 0.02f});
    const MediumParams long_path =
        medium_from_base_colour(Vec3{0.6f, 0.5f, 0.4f}, Vec3{2.0f, 2.0f, 2.0f});
    CHECK(slab_punctual_directional_albedo(short_path).x >
          slab_punctual_directional_albedo(long_path).x);
    // A darker medium gives a dimmer slab.
    const MediumParams darker =
        medium_from_base_colour(Vec3{0.15f, 0.12f, 0.1f}, Vec3{0.1f, 0.1f, 0.1f});
    CHECK(slab_punctual_directional_albedo(darker).x <
          slab_punctual_directional_albedo(medium).x);
    // A very short path is clamped rather than evaluated out of range.
    const MediumParams tiny =
        medium_from_base_colour(Vec3{0.6f, 0.5f, 0.4f}, Vec3{1e-9f, 1e-9f, 1e-9f});
    const Vec3 tiny_da = slab_punctual_directional_albedo(tiny);
    CHECK(std::isfinite(tiny_da.x));
    CHECK(tiny_da.x >= 0.0f);
}

TEST_CASE(veil_slab_env_directional_albedo_matches_hemisphere_quadrature) {
    // Independent oracle, with none of the fit's coefficients in it: a uniform
    // hemisphere of unit radiance falls on a one-metre slab, and the radiance
    // scattered straight back out along the normal in a single scattering is
    // the double integral over depth and incoming cosine. In the optically
    // thin limit multiple scattering is a correction rather than the main
    // event, so the fit and this quadrature should agree to tens of percent --
    // no tighter, because the fit interpolates between measured curves in
    // base colour and the quadrature omits multiple scattering entirely,
    // which even a thin slab's grazing rays make noticeable.
    const auto single_scatter_radiance = [](const MediumParams& medium) {
        constexpr u32 kSteps = 200u;
        const f32 sigma_t = medium.extinction.x;
        const f32 sigma_s = medium.scattering.x;
        f32 total = 0.0f;
        for (u32 iz = 0; iz < kSteps; ++iz) {
            const f32 z = (static_cast<f32>(iz) + 0.5f) / static_cast<f32>(kSteps);
            f32 incident = 0.0f;
            for (u32 imu = 0; imu < kSteps; ++imu) {
                const f32 mu = (static_cast<f32>(imu) + 0.5f) / static_cast<f32>(kSteps);
                incident += std::exp(-sigma_t * z / mu);
            }
            incident /= static_cast<f32>(kSteps);
            // Isotropic phase 1/(4*pi) over the incoming azimuth gives the 1/2;
            // the view direction is the normal, so its path is just z.
            total += sigma_s * 0.5f * incident * std::exp(-sigma_t * z) /
                     static_cast<f32>(kSteps);
        }
        return total;
    };

    for (const f32 base_colour : {1.0f, 0.5f}) {
        const Vec3 one{base_colour, base_colour, base_colour};
        // One-metre slab at ten metres' mean free path: optical depth 0.1.
        const MediumParams medium =
            medium_from_base_colour(one, Vec3{10.0f, 10.0f, 10.0f});
        const f32 quadrature = single_scatter_radiance(medium);
        const f32 env = slab_env_directional_albedo(medium).x;
        CHECK(quadrature > 0.0f);
        CHECK(env > 0.65f * quadrature);
        CHECK(env < 1.45f * quadrature);
        // Not the punctual number: a hemisphere of light returns several
        // times what a single direction does.
        CHECK(env > slab_punctual_directional_albedo(medium).x);
    }

    // Optically thick, the same quadrature must fall far behind: photons the
    // single-scattering integral sends out of the slab scatter again instead,
    // and a conservative thick slab ends up returning close to the incident
    // radiance itself, which no single scattering can reach.
    const MediumParams thick =
        medium_from_base_colour(Vec3{1.0f, 1.0f, 1.0f}, Vec3{0.1f, 0.1f, 0.1f});
    const f32 thick_env = slab_env_directional_albedo(thick).x;
    CHECK(thick_env > 3.0f * single_scatter_radiance(thick));
    CHECK(thick_env > 0.75f);
}

TEST_CASE(veil_slab_env_directional_albedo_limits_and_monotonicity) {
    // The physically correct extremes for a reflectance-like quantity: a
    // medium that scatters nothing (base colour zero) or that is transparent
    // over the slab (mean free path past the measured range) returns nothing,
    // while an optically thick conservative slab returns essentially all of
    // the uniform incident radiance. That is the opposite end from
    // transmittance, which tends to one as the optical depth goes to zero;
    // only in the thick limit do the two meet, env + direct transmittance
    // tending to one, so that cross-check is asserted there and nowhere else.
    const MediumParams thick_white =
        medium_from_base_colour(Vec3{1.0f, 1.0f, 1.0f}, Vec3{0.01f, 0.01f, 0.01f});
    const f32 thick_env = slab_env_directional_albedo(thick_white).x;
    CHECK(thick_env > 0.9f);
    CHECK(thick_env <= 1.0f);
    const f32 direct = transmittance_from_mean_free_path(Vec3{0.01f, 0.01f, 0.01f}, 1.0f).x;
    CHECK(thick_env + direct > 0.9f);

    const MediumParams black =
        medium_from_base_colour(Vec3{0.0f, 0.0f, 0.0f}, Vec3{0.1f, 0.1f, 0.1f});
    CHECK_NEAR(slab_env_directional_albedo(black).x, 0.0f, 1e-6f);
    const MediumParams transparent =
        medium_from_base_colour(Vec3{1.0f, 1.0f, 1.0f}, Vec3{2000.0f, 2000.0f, 2000.0f});
    CHECK_NEAR(slab_env_directional_albedo(transparent).x, 0.0f, 1e-6f);

    // Monotone decreasing in the mean free path at fixed base colour, and
    // monotone increasing in the base colour at fixed mean free path, over
    // the range the fit was measured on.
    f32 previous = slab_env_directional_albedo(medium_from_base_colour(
                                                  Vec3{0.5f, 0.5f, 0.5f}, Vec3{0.05f, 0.05f, 0.05f}))
                       .x;
    for (const f32 path : {0.2f, 1.0f, 5.0f, 20.0f}) {
        const f32 value = slab_env_directional_albedo(medium_from_base_colour(
                                                          Vec3{0.5f, 0.5f, 0.5f}, Vec3{path, path, path}))
                              .x;
        CHECK(value < previous);
        previous = value;
    }
    previous = slab_env_directional_albedo(
                   medium_from_base_colour(Vec3{0.1f, 0.1f, 0.1f}, Vec3{1.0f, 1.0f, 1.0f}))
                   .x;
    for (const f32 base_colour : {0.3f, 0.5f, 0.8f, 1.0f}) {
        const Vec3 one{base_colour, base_colour, base_colour};
        const f32 value =
            slab_env_directional_albedo(medium_from_base_colour(one, Vec3{1.0f, 1.0f, 1.0f})).x;
        CHECK(value > previous);
        previous = value;
    }

    // Bounded and finite across the range, including a path below the clamp.
    for (const f32 base_colour : {0.0f, 0.25f, 0.6f, 1.0f}) {
        for (const f32 path : {1e-9f, 0.01f, 0.5f, 5.0f, 100.0f}) {
            const Vec3 one{base_colour, base_colour, base_colour};
            const f32 value = slab_env_directional_albedo(
                                  medium_from_base_colour(one, Vec3{path, path, path}))
                                  .x;
            CHECK(std::isfinite(value));
            CHECK(value >= 0.0f);
            CHECK(value <= 1.0f);
        }
    }
}

TEST_CASE(veil_is_deterministic_and_finite) {
    for (const f32 albedo : {0.0f, 0.25f, 0.5f, 0.9f, 1.0f}) {
        for (const f32 anisotropy : {0.0f, 0.3f, 0.9f}) {
            const Vec3 one{albedo, albedo, albedo};
            const Vec3 first = base_colour_from_albedo(one, anisotropy);
            for (u32 i = 0; i < 4u; ++i) {
                CHECK_NEAR(base_colour_from_albedo(one, anisotropy).x, first.x, 0.0f);
            }
            CHECK(std::isfinite(first.x));
            CHECK(first.x >= 0.0f);
            CHECK(first.x <= 1.0f);
        }
    }
    // Non-finite inputs stay finite everywhere.
    CHECK(std::isfinite(base_colour_from_albedo(Vec3{std::numeric_limits<f32>::quiet_NaN(), 1.0f,
                                                    1.0f})
                            .x));
    CHECK(std::isfinite(albedo_from_base_colour(Vec3{-1.0f, 0.0f, 2.0f}).x));
    const MediumParams broken = medium_from_albedo(Vec3{-1.0f, 0.0f, 3.0f},
                                                  Vec3{std::numeric_limits<f32>::quiet_NaN(), -1.0f,
                                                       0.0f});
    CHECK(std::isfinite(broken.extinction.x));
    CHECK(std::isfinite(broken.scattering.y));
    CHECK(std::isfinite(broken.absorption.z));
    CHECK(broken.scattering.x <= broken.extinction.x + 1e-6f);
}