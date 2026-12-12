#include "whale/renderer/Atmosphere.h"
#include "whale/renderer/LightDirection.h"
#include "whale/renderer/VolumetricFog.h"
#include "test_framework.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

using namespace whale;

namespace {

f32 ratio_red_blue(const Vec3& color) {
    return color.x / std::max(color.z, 1.0e-6f);
}

} // namespace

TEST_CASE(atmosphere_transmittance_is_bounded_and_sorted) {
    const renderer::AtmosphereParams atmosphere;
    const Vec3 zenith = renderer::transmittance_to_top(0.002f, 1.0f, atmosphere);
    const Vec3 horizon = renderer::transmittance_to_top(0.002f, 0.02f, atmosphere);

    for (const Vec3* value : {&zenith, &horizon}) {
        CHECK(value->x > 0.0f && value->x <= 1.0f);
        CHECK(value->y > 0.0f && value->y <= 1.0f);
        CHECK(value->z > 0.0f && value->z <= 1.0f);
        // Rayleigh scattering is strongest in blue, so red survives best.
        CHECK(value->x >= value->y);
        CHECK(value->y >= value->z);
    }
    // A longer path through the atmosphere transmits less light.
    CHECK(horizon.x < zenith.x);
    CHECK(horizon.y < zenith.y);
    CHECK(horizon.z < zenith.z);
    // Below the geometric horizon the planet blocks the sun completely.
    CHECK(renderer::transmittance_to_top(0.002f, -0.05f, atmosphere).x == 0.0f);
}

TEST_CASE(atmosphere_sunset_is_redder_than_noon) {
    const renderer::AtmosphereParams atmosphere;
    const Vec3 noon = renderer::transmittance_to_top(0.002f, 0.85f, atmosphere);
    const Vec3 sunset = renderer::transmittance_to_top(0.002f, 0.02f, atmosphere);

    CHECK(ratio_red_blue(noon) < 1.6f);
    CHECK(ratio_red_blue(sunset) > 2.0f);
    CHECK(sunset.x > sunset.y);
    CHECK(sunset.y > sunset.z);
}

TEST_CASE(atmosphere_transmittance_lut_roundtrip) {
    const renderer::AtmosphereParams atmosphere;
    const f32 heights[] = {0.0f, 0.002f, 0.1f, 1.0f, 8.0f, 30.0f, 59.0f};
    const f32 cosines[] = {0.0f, 0.05f, 0.2f, 0.5f, 0.8f, 0.95f, 1.0f};

    for (const f32 height : heights) {
        for (const f32 cosine : cosines) {
            const Vec2 uv = renderer::transmittance_lut_uv(height, cosine, atmosphere);
            CHECK(uv.x >= 0.0f && uv.x <= 1.0f);
            CHECK(uv.y >= 0.0f && uv.y <= 1.0f);

            f32 recovered_height = 0.0f;
            f32 recovered_cosine = 0.0f;
            renderer::transmittance_lut_params(uv, atmosphere, recovered_height, recovered_cosine);
            CHECK_NEAR(recovered_height, height, 1.0e-3);
            CHECK_NEAR(recovered_cosine, cosine, 1.0e-3);
        }
    }
}

TEST_CASE(atmosphere_phase_functions_are_positive) {
    for (f32 cosine = -1.0f; cosine <= 1.0f; cosine += 0.125f) {
        CHECK(renderer::rayleigh_phase(cosine) > 0.0f);
        CHECK(renderer::mie_phase_cornette_shanks(0.8f, cosine) > 0.0f);
    }
    // Forward scattering dominates at g = 0.8.
    CHECK(renderer::mie_phase_cornette_shanks(0.8f, 1.0f) > renderer::mie_phase_cornette_shanks(0.8f, -1.0f));
}

TEST_CASE(time_of_day_sun_path) {
    renderer::TimeOfDay time;
    time.hours = 6.0f;
    const renderer::SunLighting sunrise = time.evaluate();
    time.hours = 12.0f;
    const renderer::SunLighting noon = time.evaluate();
    time.hours = 18.0f;
    const renderer::SunLighting sunset = time.evaluate();
    time.hours = 0.0f;
    const renderer::SunLighting midnight = time.evaluate();

    // +X east, +Y up, +Z south; equinox at 35 degrees north.
    CHECK(sunrise.direction.x > 0.95f);
    CHECK(std::abs(sunrise.direction.y) < 0.02f);
    CHECK(sunset.direction.x < -0.95f);
    CHECK(std::abs(sunset.direction.y) < 0.02f);
    CHECK(noon.direction.y > 0.80f);
    CHECK(noon.direction.z > 0.5f);
    CHECK(midnight.direction.y < -0.8f);
    CHECK(noon.elevation_degrees > sunrise.elevation_degrees);
}

TEST_CASE(time_of_day_light_intensity) {
    renderer::TimeOfDay time;
    time.hours = 12.0f;
    const renderer::SunLighting noon = time.evaluate();
    time.hours = 17.9f;
    const renderer::SunLighting sunset = time.evaluate();
    time.hours = 1.0f;
    const renderer::SunLighting night = time.evaluate();

    CHECK(noon.illuminance > 10.0f);
    CHECK(noon.direct_intensity > 1.5f);
    CHECK(noon.transmittance_luminance > 0.5f);
    CHECK(sunset.illuminance < noon.illuminance);
    CHECK(sunset.illuminance > 0.0f);
    CHECK(ratio_red_blue(sunset.color) > ratio_red_blue(noon.color));
    CHECK(night.illuminance == 0.0f);
    CHECK(night.direct_intensity == 0.0f);
    CHECK(night.color.x == 0.0f);
}

TEST_CASE(froxel_grid_mapping_is_monotonic_and_invertible) {
    renderer::FroxelGrid grid;
    CHECK(grid.valid());
    CHECK(grid.atlas_width() == 1280u);
    CHECK(grid.atlas_height() == 720u);

    f32 previous = grid.slice_boundary(0);
    CHECK_NEAR(previous, grid.near_m, 1.0e-6);
    for (u32 slice = 1; slice <= grid.slices; ++slice) {
        const f32 boundary = grid.slice_boundary(slice);
        CHECK(boundary > previous);
        previous = boundary;
    }
    CHECK_NEAR(previous, grid.far_m, 1.0e-3);

    for (u32 slice = 0; slice < grid.slices; ++slice) {
        // Slices are exponential in distance, so the half-slice coordinate is the geometric
        // midpoint, not the arithmetic one.
        const f32 mid = std::sqrt(grid.slice_boundary(slice) * grid.slice_boundary(slice + 1));
        const f32 coordinate = grid.slice_coordinate(mid);
        CHECK_NEAR(coordinate, static_cast<f32>(slice) + 0.5f, 1.0e-2);
    }

    // Every slice maps inside the atlas and into its own tile.
    for (u32 slice = 0; slice < grid.slices; ++slice) {
        const Vec2 uv = grid.atlas_uv(static_cast<f32>(grid.width / 2u), static_cast<f32>(grid.height / 2u),
                                      static_cast<f32>(slice));
        CHECK(uv.x > 0.0f && uv.x < 1.0f);
        CHECK(uv.y > 0.0f && uv.y < 1.0f);
    }
}

TEST_CASE(height_fog_optical_depth_responds_to_altitude_and_distance) {
    renderer::HeightFogParams fog;
    const f32 ground = renderer::height_fog_optical_depth(0.0f, 0.0f, 100.0f, fog);
    const f32 high = renderer::height_fog_optical_depth(500.0f, 0.0f, 100.0f, fog);

    CHECK(ground > 0.0f);
    CHECK(high < ground);
    CHECK(renderer::height_fog_optical_depth(0.0f, 0.0f, 0.0f, fog) == 0.0f);
    CHECK(renderer::height_fog_optical_depth(0.0f, 0.0f, 200.0f, fog) > ground);
    // Looking down must not integrate through the planet.
    const f32 down = renderer::height_fog_optical_depth(10.0f, -1.0f, 1000.0f, fog);
    const f32 down_short = renderer::height_fog_optical_depth(10.0f, -1.0f, 10.0f, fog);
    CHECK_NEAR(down, down_short, 1.0e-4);
}

TEST_CASE(reference_sky_is_smooth_and_colour_correct) {
    renderer::TimeOfDay time;
    time.hours = 12.0f;
    const renderer::SunLighting noon = time.evaluate();
    const Vec3 zenith = renderer::reference_sky_radiance({0.0f, 1.0f, 0.0f}, noon);

    CHECK(zenith.x >= 0.0f);
    CHECK(zenith.y >= 0.0f);
    CHECK(zenith.z >= 0.0f);
    CHECK(zenith.z > zenith.x); // blue zenith from Rayleigh scattering
    CHECK(noon.transmittance_luminance > 0.0f);

    // A vertical scan of the sky must be finite and free of steps: the second difference is a
    // direct banding detector for the single-scattering integral.
    time.hours = 17.9f;
    const renderer::SunLighting sunset = time.evaluate();
    std::vector<f32> samples;
    for (u32 index = 0; index < 48; ++index) {
        const f32 elevation = 0.02f + 0.96f * static_cast<f32>(index) / 47.0f;
        const Vec3 direction = normalize(Vec3{sunset.direction.x, elevation, sunset.direction.z});
        const Vec3 radiance = renderer::reference_sky_radiance(direction, sunset, {}, 0.002f, 40);
        CHECK(std::isfinite(radiance.x));
        CHECK(std::isfinite(radiance.y));
        CHECK(std::isfinite(radiance.z));
        samples.push_back(radiance.x * 0.2126f + radiance.y * 0.7152f + radiance.z * 0.0722f);
    }
    f32 max_sample = 0.0f;
    for (const f32 sample : samples) {
        max_sample = std::max(max_sample, sample);
    }
    CHECK(max_sample > 0.0f);
    f32 max_second_difference = 0.0f;
    for (usize index = 1; index + 1 < samples.size(); ++index) {
        max_second_difference = std::max(
            max_second_difference, std::abs(samples[index - 1] - 2.0f * samples[index] + samples[index + 1]));
    }
    CHECK(max_second_difference <= max_sample * 0.35f);

    // The horizon toward the setting sun is much redder than the zenith.
    const Vec3 horizon_direction = normalize(Vec3{sunset.direction.x, 0.015f, sunset.direction.z});
    const Vec3 sunset_horizon = renderer::reference_sky_radiance(horizon_direction, sunset, {}, 0.002f, 48);
    const Vec3 sunset_zenith = renderer::reference_sky_radiance({0.0f, 1.0f, 0.0f}, sunset, {}, 0.002f, 48);
    CHECK(ratio_red_blue(sunset_horizon) > ratio_red_blue(sunset_zenith));
}

TEST_CASE(light_direction_guard_is_finite_and_documented) {
    using renderer::light_direction_valid;
    using renderer::safe_light_direction;
    constexpr f32 kNaN = std::numeric_limits<f32>::quiet_NaN();
    constexpr f32 kInf = std::numeric_limits<f32>::infinity();

    const auto finite_unit = [](const Vec3& value) {
        return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z) &&
               std::fabs(length(value) - 1.0f) < 1.0e-5f;
    };

    // A valid direction keeps its orientation.
    const Vec3 up{0.0f, 2.0f, 0.0f};
    CHECK(light_direction_valid(up));
    CHECK_NEAR(safe_light_direction(up).y, 1.0f, 1.0e-6f);

    // Zero, near-zero, NaN and infinite vectors are invalid and fall back to +Y.
    const Vec3 zero{};
    const Vec3 tiny{1.0e-8f, 0.0f, 0.0f};
    const Vec3 nan{kNaN, 0.0f, 0.0f};
    const Vec3 inf{0.0f, kInf, 0.0f};
    for (const Vec3& invalid : {zero, tiny, nan, inf}) {
        CHECK(!light_direction_valid(invalid));
        const Vec3 guarded = safe_light_direction(invalid);
        CHECK(finite_unit(guarded));
        CHECK_NEAR(guarded.y, 1.0f, 1.0e-6f);
    }

    // A caller-supplied fallback is honoured, and a degenerate fallback still cannot emit NaN.
    const Vec3 fallback{-1.0f, 0.0f, 0.0f};
    CHECK_NEAR(safe_light_direction(zero, fallback).x, -1.0f, 1.0e-6f);
    CHECK(finite_unit(safe_light_direction(nan, zero)));

    // The volumetric fog upload uses the same guard on FogFrameParams::sun.direction.
    CHECK(finite_unit(renderer::fog_sun_direction(zero)));
    CHECK(finite_unit(renderer::fog_sun_direction(nan)));
    CHECK_NEAR(renderer::fog_sun_direction({0.0f, 0.0f, 4.0f}).z, 1.0f, 1.0e-6f);
}

TEST_CASE(fog_sun_direction_guard_is_finite) {
    // FogFrameParams::sun.direction is uploaded through fog_sun_direction(). A zero or NaN
    // direction must produce a finite unit vector, never the NaN that normalize() returned.
    constexpr f32 kNaN = std::numeric_limits<f32>::quiet_NaN();
    for (const Vec3& invalid : {Vec3{}, Vec3{kNaN, 0.0f, 0.0f}, Vec3{0.0f, kNaN, 0.0f}}) {
        const Vec3 guarded = renderer::fog_sun_direction(invalid);
        CHECK(std::isfinite(guarded.x));
        CHECK(std::isfinite(guarded.y));
        CHECK(std::isfinite(guarded.z));
        CHECK_NEAR(length(guarded), 1.0f, 1.0e-5f);
        CHECK_NEAR(guarded.y, 1.0f, 1.0e-6f);
    }
    const Vec3 valid = renderer::fog_sun_direction({0.0f, 0.0f, 2.0f});
    CHECK_NEAR(valid.z, 1.0f, 1.0e-6f);
}

// The four ray/medium primitives below are only exercised through the transmittance
// and sky integrals above, whose assertions are qualitative (bounded, ordered,
// smooth). Those integrals cannot pin the per-function contracts, so they are
// checked here against hand-derived ray/sphere geometry and the medium model
// documented in Atmosphere.h / atmosphere.glsl, using custom radii and custom
// medium coefficients rather than the Earth defaults.

TEST_CASE(atmosphere_height_at_matches_law_of_cosines) {
    const f32 bottom = 100.0f;
    // At t = 0 the point is the ray origin, whatever the direction cosine.
    CHECK_NEAR(renderer::atmosphere_height_at(110.0f, 0.3f, 0.0f, bottom), 10.0f, 1.0e-6f);
    CHECK_NEAR(renderer::atmosphere_height_at(110.0f, -0.7f, 0.0f, bottom), 10.0f, 1.0e-6f);
    // Radially outward: height grows one-for-one with distance travelled.
    CHECK_NEAR(renderer::atmosphere_height_at(105.0f, 1.0f, 7.0f, bottom), 12.0f, 1.0e-6f);
    for (const f32 t : {0.0f, 1.5f, 40.0f}) {
        CHECK_NEAR(renderer::atmosphere_height_at(103.0f, 1.0f, t, bottom) - 3.0f, t, 1.0e-4f);
    }
    // Straight at the centre: radius is |r - t| until the centre is passed.
    CHECK_NEAR(renderer::atmosphere_height_at(110.0f, -1.0f, 4.0f, bottom), 6.0f, 1.0e-6f);
    CHECK_NEAR(renderer::atmosphere_height_at(110.0f, -1.0f, 110.0f, bottom), -100.0f, 1.0e-4f);
    // Tangent ray: radius is the hypotenuse sqrt(r^2 + t^2) (30-40-50 triangle).
    CHECK_NEAR(renderer::atmosphere_height_at(30.0f, 0.0f, 40.0f, 26.0f), 24.0f, 1.0e-6f);
    // General case by hand: r^2 + t^2 + 2rt*mu = 100^2 + 50^2 + 2*100*50*0.6 = 18500.
    CHECK_NEAR(renderer::atmosphere_height_at(100.0f, 0.6f, 50.0f, 90.0f),
               static_cast<f32>(std::sqrt(18500.0) - 90.0), 5.0e-3f);
}

TEST_CASE(atmosphere_ray_top_distance_matches_ray_sphere_geometry) {
    // Straight up: the remaining radial distance to the top sphere.
    CHECK_NEAR(renderer::ray_top_distance(100.0f, 1.0f, 130.0f), 30.0f, 1.0e-6f);
    // Tangent: sqrt(top^2 - r^2) = sqrt(130^2 - 120^2) = sqrt(2500) = 50.
    CHECK_NEAR(renderer::ray_top_distance(120.0f, 0.0f, 130.0f), 50.0f, 1.0e-6f);
    // Straight down exits through the far side of the top sphere at r + top.
    CHECK_NEAR(renderer::ray_top_distance(120.0f, -1.0f, 130.0f), 250.0f, 1.0e-6f);
    // General case by hand: -r*mu + sqrt(top^2 - r^2 (1 - mu^2))
    // = -30 + sqrt(80^2 - 50^2 * 0.64) = -30 + sqrt(4800).
    CHECK_NEAR(renderer::ray_top_distance(50.0f, 0.6f, 80.0f),
               static_cast<f32>(std::sqrt(4800.0) - 30.0), 1.0e-4f);
    // Outside the sphere and aimed sideways, the ray never reaches its top surface:
    // a miss is negative. Outside and aimed away there is no positive exit distance.
    CHECK(renderer::ray_top_distance(140.0f, 0.0f, 130.0f) < 0.0f);
    CHECK(renderer::ray_top_distance(140.0f, 1.0f, 130.0f) <= 0.0f);
    // Cross-check: the point at the returned distance lies on the top sphere, i.e.
    // its height above a bottom radius of 100 is top - bottom = 60.
    for (const f32 mu : {-1.0f, -0.5f, 0.0f, 0.5f, 1.0f}) {
        const f32 t = renderer::ray_top_distance(102.0f, mu, 160.0f);
        CHECK(t >= 0.0f);
        CHECK_NEAR(renderer::atmosphere_height_at(102.0f, mu, t, 100.0f), 60.0f, 5.0e-3f);
    }
}

TEST_CASE(atmosphere_ray_ground_distance_matches_ray_sphere_geometry) {
    const f32 bottom = 100.0f;
    // Upward and tangent rays from above the surface never reach it.
    CHECK(renderer::ray_ground_distance(130.0f, 1.0f, bottom) < 0.0f);
    CHECK(renderer::ray_ground_distance(130.0f, 0.0f, bottom) < 0.0f);
    // Straight down: the surface is r - bottom below the origin.
    CHECK_NEAR(renderer::ray_ground_distance(130.0f, -1.0f, bottom), 30.0f, 1.0e-6f);
    CHECK_NEAR(renderer::ray_ground_distance(102.0f, -1.0f, bottom), 2.0f, 1.0e-6f);
    // Slanted hit by hand: impact parameter 50 * sqrt(1 - 0.6^2) = 40 < bottom 41,
    // discriminant 41^2 - 40^2 = 81, near root = 30 - 9 = 21.
    CHECK_NEAR(renderer::ray_ground_distance(50.0f, -0.6f, 41.0f), 21.0f, 1.0e-4f);
    // Grazing hit: impact parameter equals the radius (40), so the discriminant is
    // zero and the ray touches the surface at t = 30 (sqrt(50^2 + 30^2 - 2*50*30*0.6) = 40).
    // The tolerance is loose because a zero discriminant is ill-conditioned: the
    // f32 rounding of mu = -0.6 alone perturbs sqrt(discriminant) by ~0.01.
    CHECK_NEAR(renderer::ray_ground_distance(50.0f, -0.6f, 40.0f), 30.0f, 2.0e-2f);
    // Slanted miss: impact parameter 40 > bottom 30, the ray passes over the planet.
    CHECK(renderer::ray_ground_distance(50.0f, -0.6f, 30.0f) < 0.0f);
    // Cross-check: at a returned hit distance the height above the surface is zero.
    // Every mu here has impact parameter 50 * sqrt(1 - mu^2) below the radius 41.
    for (const f32 mu : {-1.0f, -0.8f, -0.6f}) {
        const f32 t = renderer::ray_ground_distance(50.0f, mu, 41.0f);
        CHECK(t > 0.0f);
        CHECK_NEAR(renderer::atmosphere_height_at(50.0f, mu, t, 41.0f), 0.0f, 5.0e-3f);
    }
}

TEST_CASE(atmosphere_medium_matches_exponential_falloff_and_ozone_triangle) {
    // Distinct per-channel coefficients and scale heights chosen for this test, so
    // every expectation below is derived from these fields, not shipped defaults.
    renderer::AtmosphereParams params;
    params.rayleigh_scattering = {0.8f, 0.4f, 0.2f};
    params.mie_scattering = {0.10f, 0.20f, 0.30f};
    params.mie_extinction = {0.05f, 0.06f, 0.07f};
    params.rayleigh_scale_height_km = 2.0f;
    params.mie_scale_height_km = 1.0f;
    params.ozone_absorption = {0.30f, 0.20f, 0.10f};
    params.ozone_center_km = 10.0f;
    params.ozone_half_width_km = 4.0f;

    // Independent expectation from the documented model: exponential density per
    // scale height, a triangular ozone layer, scattering = Rayleigh + Mie, and
    // extinction = scattering + Mie extinction + ozone absorption.
    const auto expected = [&params](f64 height_km) {
        const f64 h = std::max(height_km, 0.0);
        const f64 density_rayleigh = std::exp(-h / params.rayleigh_scale_height_km);
        const f64 density_mie = std::exp(-h / params.mie_scale_height_km);
        const f64 ozone = std::max(0.0, 1.0 - std::abs(h - params.ozone_center_km) /
                                             params.ozone_half_width_km);
        struct Medium {
            f64 rayleigh[3];
            f64 mie[3];
            f64 scattering[3];
            f64 extinction[3];
        };
        const f64 rayleigh_in[3] = {0.8, 0.4, 0.2};
        const f64 mie_in[3] = {0.10, 0.20, 0.30};
        const f64 mie_ext_in[3] = {0.05, 0.06, 0.07};
        const f64 ozone_in[3] = {0.30, 0.20, 0.10};
        Medium medium{};
        for (int channel = 0; channel < 3; ++channel) {
            medium.rayleigh[channel] = rayleigh_in[channel] * density_rayleigh;
            medium.mie[channel] = mie_in[channel] * density_mie;
            medium.scattering[channel] = medium.rayleigh[channel] + medium.mie[channel];
            medium.extinction[channel] = medium.scattering[channel] +
                                         mie_ext_in[channel] * density_mie +
                                         ozone_in[channel] * ozone;
        }
        return medium;
    };
    const auto check_medium = [&expected](f32 height_km, const renderer::AtmosphereMedium& medium) {
        const auto want = expected(height_km);
        const f32 got_rayleigh[3] = {medium.rayleigh_scattering.x, medium.rayleigh_scattering.y,
                                     medium.rayleigh_scattering.z};
        const f32 got_mie[3] = {medium.mie_scattering.x, medium.mie_scattering.y, medium.mie_scattering.z};
        const f32 got_scattering[3] = {medium.scattering.x, medium.scattering.y, medium.scattering.z};
        const f32 got_extinction[3] = {medium.extinction.x, medium.extinction.y, medium.extinction.z};
        for (int channel = 0; channel < 3; ++channel) {
            CHECK_NEAR(got_rayleigh[channel], want.rayleigh[channel], 1.0e-6);
            CHECK_NEAR(got_mie[channel], want.mie[channel], 1.0e-6);
            CHECK_NEAR(got_scattering[channel], want.scattering[channel], 1.0e-6);
            CHECK_NEAR(got_extinction[channel], want.extinction[channel], 1.0e-6);
            // Scattering is, by definition, only the Rayleigh + Mie parts.
            CHECK_NEAR(got_scattering[channel], got_rayleigh[channel] + got_mie[channel], 1.0e-7f);
        }
    };

    // Hand anchors independent of the helper: at the surface both densities are 1
    // and the custom ozone layer (centre 10, half-width 4) contributes nothing.
    const renderer::AtmosphereMedium surface = renderer::sample_atmosphere_medium(0.0f, params);
    CHECK_NEAR(surface.scattering.x, 0.9f, 1.0e-6f);
    CHECK_NEAR(surface.scattering.y, 0.6f, 1.0e-6f);
    CHECK_NEAR(surface.scattering.z, 0.5f, 1.0e-6f);
    CHECK_NEAR(surface.extinction.x, 0.95f, 1.0e-6f);
    CHECK_NEAR(surface.extinction.y, 0.66f, 1.0e-6f);
    CHECK_NEAR(surface.extinction.z, 0.57f, 1.0e-6f);
    // At h = 2 ln 2 the Rayleigh density is exactly 1/2 and the Mie density 1/4.
    const renderer::AtmosphereMedium halved =
        renderer::sample_atmosphere_medium(1.38629436112f, params);
    CHECK_NEAR(halved.scattering.x, 0.425f, 1.0e-5f);
    CHECK_NEAR(halved.scattering.y, 0.25f, 1.0e-5f);
    CHECK_NEAR(halved.scattering.z, 0.175f, 1.0e-5f);
    CHECK_NEAR(halved.extinction.x, 0.4375f, 1.0e-5f);

    // Heights spanning the ozone triangle: below it, both flanks, its centre and
    // peak edge, and well above it where every density has decayed away.
    for (const f32 height : {0.0f, 1.0f, 2.0f, 6.0f, 8.0f, 10.0f, 12.0f, 14.0f, 20.0f}) {
        check_medium(height, renderer::sample_atmosphere_medium(height, params));
    }

    // The triangular ozone term is symmetric about its centre and strongest there:
    // the extinction excess over scattering + Mie extinction is the ozone part.
    const auto ozone_excess = [&params](f32 height_km) {
        const renderer::AtmosphereMedium medium = renderer::sample_atmosphere_medium(height_km, params);
        const f64 density_mie = std::exp(-static_cast<f64>(height_km) / params.mie_scale_height_km);
        const f64 excess_x = static_cast<f64>(medium.extinction.x) - medium.scattering.x -
                             params.mie_extinction.x * density_mie;
        return excess_x;
    };
    CHECK_NEAR(ozone_excess(8.0f), ozone_excess(12.0f), 1.0e-6);
    CHECK_NEAR(ozone_excess(10.0f), 0.30, 1.0e-6);
    CHECK_NEAR(ozone_excess(6.0f), 0.0, 1.0e-6);
    CHECK_NEAR(ozone_excess(14.0f), 0.0, 1.0e-6);

    // Densities fall monotonically with height, and extinction never drops below
    // scattering while every absorption coefficient here is positive.
    f32 previous_rayleigh = std::numeric_limits<f32>::max();
    for (const f32 height : {0.0f, 1.0f, 2.0f, 4.0f, 8.0f}) {
        const renderer::AtmosphereMedium medium = renderer::sample_atmosphere_medium(height, params);
        CHECK(medium.rayleigh_scattering.x < previous_rayleigh);
        previous_rayleigh = medium.rayleigh_scattering.x;
        CHECK(medium.extinction.x >= medium.scattering.x);
        CHECK(medium.extinction.y >= medium.scattering.y);
        CHECK(medium.extinction.z >= medium.scattering.z);
    }
}
