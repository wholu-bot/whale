#include "test_framework.h"
#include "whale/renderer/PbrMath.h"
#include "whale/renderer/PostReference.h"
#include "whale/renderer/PostStack.h"
#include "whale/renderer/ScreenSpace.h"
#include "whale/renderer/StyleProfile.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <set>
#include <string>
#include <vector>

// Consolidated feature tests by host area. Each former
// per-feature test file keeps its own namespace section below:
// its TEST_CASE names, helpers and anonymous-namespace fixtures
// stay scoped exactly as they were when standalone.

// ==== amber (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_amber {


namespace {

using namespace whale;
using namespace whale::amber;

constexpr f64 kPi = 3.14159265358979323846;

f64 expected_profile(f64 d, f64 r) {
    return (std::exp(-r / d) + std::exp(-r / (3.0 * d))) / (8.0 * kPi * d * r);
}

} // namespace

TEST_CASE(amber_profile_matches_the_burley_formula) {
    for (const f32 d : {0.25f, 1.0f, 2.5f}) {
        for (const f32 r : {0.1f, 0.5f, 1.0f, 3.0f, 10.0f}) {
            CHECK_NEAR(diffuse_profile(d, r), static_cast<f32>(expected_profile(d, r)), 1e-6);
        }
    }
}

TEST_CASE(amber_profile_is_normalized_over_the_disc) {
    // Integral of R(r) * 2*pi*r dr from 0..60*d should be ~1: the profile
    // redistributes energy by diffusion length, never creates it.
    for (const f64 d : {0.3, 1.0, 3.0}) {
        const f64 r_max = 60.0 * d;
        const int steps = 20000;
        const f64 dr = r_max / steps;
        f64 integral = 0.0;
        for (int i = 0; i <= steps; ++i) {
            const f64 r = dr * static_cast<f64>(i);
            // The r -> 0 limit of R(r)*2*pi*r is (1 + 1)/(4d) = 1/(2d).
            const f64 integrand =
                r <= 0.0 ? 1.0 / (2.0 * d) : expected_profile(d, r) * 2.0 * kPi * r;
            const f64 weight = (i == 0 || i == steps) ? 0.5 : 1.0;
            integral += weight * integrand * dr;
        }
        CHECK_NEAR(integral, 1.0, 0.01);
    }
}

TEST_CASE(amber_profile_decays_and_spreads_with_diffusion) {
    // Monotone decay in radius.
    f32 previous = diffuse_profile(1.0f, 0.05f);
    for (f32 r = 0.1f; r <= 5.0f; r += 0.1f) {
        const f32 value = diffuse_profile(1.0f, r);
        CHECK(value <= previous + 1e-9f);
        CHECK(value >= 0.0f);
        previous = value;
    }
    // At small radius a short diffusion length is brighter (energy is
    // concentrated); at large radius the long one wins (energy travelled).
    CHECK(diffuse_profile(0.5f, 0.1f) > diffuse_profile(2.0f, 0.1f));
    CHECK(diffuse_profile(2.0f, 8.0f) > diffuse_profile(0.5f, 8.0f));
}

TEST_CASE(amber_dipole_reflectance_is_per_channel) {
    const Vec3 albedo{0.9f, 0.5f, 0.3f};
    // Skin-like: red diffuses farthest.
    const Vec3 diffusion{2.0f, 0.8f, 0.4f};
    const Vec3 at_far = dipole_reflectance(albedo, diffusion, 4.0f);
    const Vec3 expected{static_cast<f32>(albedo.x * expected_profile(2.0, 4.0)),
                        static_cast<f32>(albedo.y * expected_profile(0.8, 4.0)),
                        static_cast<f32>(albedo.z * expected_profile(0.4, 4.0))};
    CHECK_NEAR(at_far.x, expected.x, 1e-6);
    CHECK_NEAR(at_far.y, expected.y, 1e-6);
    CHECK_NEAR(at_far.z, expected.z, 1e-6);
    // Far from entry the long-diffusion red channel dominates the tail.
    CHECK(at_far.x / albedo.x > at_far.z / albedo.z);
}

TEST_CASE(amber_guards_stay_finite) {
    CHECK(std::isfinite(diffuse_profile(1.0f, 0.0f)));
    CHECK(std::isfinite(diffuse_profile(0.0f, 1.0f)));
    CHECK(std::isfinite(diffuse_profile(-2.0f, -1.0f)));
    CHECK(std::isfinite(diffuse_profile(std::numeric_limits<f32>::quiet_NaN(), 1.0f)));
    const Vec3 value = dipole_reflectance(Vec3{1, 1, 1}, Vec3{0, 0, 0}, 0.0f);
    CHECK(std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z));
}

TEST_CASE(amber_dipole_wrap_widens_with_travel) {
    // No travel inside the material: plain saturating cosine.
    CHECK_NEAR(dipole_wrap(0.0f, 1.0f, 0.0f), 0.0, 1e-7);
    CHECK_NEAR(dipole_wrap(0.5f, 1.0f, 0.0f), 0.5, 1e-7);
    CHECK_NEAR(dipole_wrap(-1.0f, 1.0f, 0.0f), 0.0, 1e-7);
    // Travel equal to the diffusion length: wrap = 1, terminator lifts.
    CHECK_NEAR(dipole_wrap(0.0f, 1.0f, 1.0f), 0.5, 1e-7);
    CHECK_NEAR(dipole_wrap(-0.5f, 1.0f, 1.0f), 0.25, 1e-7);
    // Far travel saturates the wrap at 1 (hemisphere-wide leak).
    CHECK_NEAR(dipole_wrap(0.0f, 1.0f, 50.0f), 0.5, 1e-7);
    // Short diffusion length leaks more for the same travel.
    CHECK(dipole_wrap(0.0f, 0.25f, 0.5f) > dipole_wrap(0.0f, 2.0f, 0.5f));
    // Zero/negative diffusion disables the widening instead of dividing.
    CHECK_NEAR(dipole_wrap(0.25f, 0.0f, 1.0f), 0.25, 1e-7);
    CHECK(std::isfinite(dipole_wrap(std::numeric_limits<f32>::quiet_NaN(), 1.0f, 1.0f)));
}

// ---------------------------------------------------------------------------------------------
// Subsurface profile (skin diffusion + separable kernel)
// ---------------------------------------------------------------------------------------------

f64 expected_scaling_factor(f64 albedo, u32 model) {
    switch (model) {
    case 0:
        return 1.85 - albedo + 7.0 * std::pow(std::fabs(albedo - 0.8), 3.0);
    case 1:
        return 1.9 - albedo + 3.5 * std::pow(albedo - 0.8, 2.0);
    default:
        return 3.5 + 100.0 * std::pow(albedo - 0.33, 4.0);
    }
}

TEST_CASE(amber_scaling_factor_matches_the_three_models) {
    for (const f32 albedo : {0.1f, 0.35f, 0.6f, 0.8f, 1.0f}) {
        for (const ScalingModel model : {ScalingModel::Perpendicular, ScalingModel::DiffuseSurface,
                                         ScalingModel::SearchLight}) {
            CHECK_NEAR(scaling_factor(albedo, model),
                       static_cast<f32>(expected_scaling_factor(albedo, static_cast<u32>(model))),
                       1e-5);
        }
    }
    // The channel-wise form is the scalar form applied per component.
    const Vec3 value = scaling_factor(Vec3{0.2f, 0.5f, 0.9f});
    CHECK_NEAR(value.x, scaling_factor(0.2f), 1e-6);
    CHECK_NEAR(value.y, scaling_factor(0.5f), 1e-6);
    CHECK_NEAR(value.z, scaling_factor(0.9f), 1e-6);
}

TEST_CASE(amber_diffusion_profile_is_r_times_the_dipole) {
    // Distance-weighted diffusion with the SearchLight scaling factor setting the effective
    // diffusion length d = l / s per channel: albedo * (exp(-r/d) + exp(-r/3d)) / (8*pi*d),
    // one term per channel, dominated by the channel's own mean free path.
    const Vec3 albedo{0.8f, 0.6f, 0.4f};
    const Vec3 mfp{1.0f, 2.0f, 4.0f};
    const Vec3 value = diffusion_profile_rr(albedo, mfp, 1.0f);
    const Vec3 s = scaling_factor(albedo, ScalingModel::SearchLight);
    CHECK_NEAR(value.x,
               static_cast<f32>(0.8 * (std::exp(-s.x) + std::exp(-s.x / 3.0)) * s.x /
                                (8.0 * kPi)),
               1e-6);
    CHECK_NEAR(value.y,
               static_cast<f32>(0.6 * (std::exp(-s.y / 2.0) + std::exp(-s.y / 6.0)) *
                                (s.y / 2.0) / (8.0 * kPi)),
               1e-6);
    // Zero radius is the profile's finite centre-tap limit, albedo * 2*s / (8*pi*l).
    CHECK_NEAR(diffusion_profile_rr(albedo, mfp, 0.0f).x,
               static_cast<f32>(0.8 * 2.0 * s.x / (8.0 * kPi)), 1e-6);
    // Further out the long-diffusion red channel dominates the tail.
    const Vec3 far = diffusion_profile_rr(albedo, mfp, 8.0f);
    CHECK(far.z > far.x);
    CHECK(std::isfinite(diffusion_profile_rr(Vec3{-1.0f, 2.0f, 0.0f}, Vec3{0.0f, 0.0f, 0.0f},
                                             std::numeric_limits<f32>::quiet_NaN()).x));
}

TEST_CASE(amber_transmission_decays_and_respects_the_perpendicular_model) {
    const Vec3 albedo{0.9f, 0.6f, 0.3f};
    const Vec3 mfp{1.0f, 1.0f, 1.0f};
    f32 previous = transmission_profile(albedo, mfp, 0.0f).x;
    CHECK(previous > 0.0f);
    for (f32 depth = 0.25f; depth <= 5.0f; depth += 0.25f) {
        const f32 value = transmission_profile(albedo, mfp, depth).x;
        CHECK(value <= previous + 1e-6f);
        CHECK(value >= 0.0f);
        previous = value;
    }
    // At equal albedo (so equal scaling factors), the channel with the longer mean free
    // path passes more at the same optical depth.
    const Vec3 value =
        transmission_profile(Vec3{0.6f, 0.6f, 0.6f}, Vec3{1.0f, 2.0f, 4.0f}, 2.0f);
    CHECK(value.z > value.x);
}

TEST_CASE(amber_diffusion_cdf_is_monotone_and_invertible) {
    const f32 l = 2.0f;
    CHECK_NEAR(diffusion_cdf(l, 0.0f), 0.0f, 1e-6);
    CHECK(diffusion_cdf(l, 5.0f) < 1.0f);
    float previous = diffusion_cdf(l, 0.0f);
    for (f32 r = 0.1f; r <= 30.0f; r += 0.1f) {
        const f32 value = diffusion_cdf(l, r);
        CHECK(value >= previous - 1e-6f);
        CHECK(value <= 1.0f);
        previous = value;
    }
    // The analytic inverse reproduces the CDF it came from.
    for (const f32 u : {0.05f, 0.25f, 0.5f, 0.75f, 0.95f}) {
        const f32 radius = diffusion_radius_from_cdf(l, u);
        CHECK_NEAR(diffusion_cdf(l, radius), u, 5e-3);
    }
    CHECK_NEAR(diffusion_radius_from_cdf(l, 0.0f), 0.0f, 1e-6);
    CHECK(std::isfinite(diffusion_radius_from_cdf(0.0f, 0.5f)));
}

TEST_CASE(amber_separable_kernel_is_normalized_and_mirrored) {
    const SkinProfile profile;
    for (const u32 taps : {2u, 5u, 13u, 32u}) {
        const std::vector<KernelTap> kernel = build_separable_kernel(profile, taps);
        CHECK(kernel.size() == taps);
        CHECK(kernel.front().offset_mm == 0.0f);
        // Offsets strictly grow.
        for (usize i = 2; i < kernel.size(); ++i) {
            CHECK(kernel[i].offset_mm > kernel[i - 1].offset_mm - 1e-6f);
        }
        // Half-kernel normalization: the emitted taps sum to 1/2 per channel; the
        // both-sided blur mirrors them, restoring unit total weight.
        f32 sum[3] = {0.0f, 0.0f, 0.0f};
        for (const KernelTap& tap : kernel) {
            sum[0] += tap.weight.x;
            sum[1] += tap.weight.y;
            sum[2] += tap.weight.z;
        }
        CHECK_NEAR(sum[0], 0.5f, 1e-4);
        CHECK_NEAR(sum[1], 0.5f, 1e-4);
        CHECK_NEAR(sum[2], 0.5f, 1e-4);
        // The centre tap carries the largest share.
        CHECK(kernel.front().weight.x >= kernel.back().weight.x);
    }
    // Red diffuses farthest, so its kernel is the widest.
    SkinProfile skin;
    skin.surface_albedo = Vec3{0.9f, 0.7f, 0.5f};
    skin.mean_free_path_mm = Vec3{4.0f, 2.0f, 1.0f};
    const std::vector<KernelTap> wide = build_separable_kernel(skin, 13);
    const f32 blue_centre = wide.front().weight.z;
    const f32 red_centre = wide.front().weight.x;
    CHECK(red_centre < blue_centre);
}

TEST_CASE(amber_transmission_lut_fades_to_black_at_the_tail) {
    const SkinProfile profile;
    const std::vector<TransmissionSample> lut = build_transmission_lut(profile, 32);
    CHECK(lut.size() == 32);
    CHECK(lut.front().opacity >= lut.back().opacity);
    // Monotone decay in opacity and non-negative colour.
    float previous_opacity = lut[0].opacity;
    for (u32 i = 1; i < lut.size(); ++i) {
        CHECK(lut[i].opacity <= previous_opacity + 1e-6f);
        previous_opacity = lut[i].opacity;
        CHECK(lut[i].colour.x >= 0.0f);
        CHECK(lut[i].colour.y >= 0.0f);
        CHECK(lut[i].colour.z >= 0.0f);
    }
    // The last sample must be black so thick geometry contributes nothing.
    CHECK(lut.back().colour.x == 0.0f);
    CHECK(lut.back().colour.y == 0.0f);
    CHECK(lut.back().colour.z == 0.0f);
    CHECK(lut.back().opacity == 0.0f);
}

TEST_CASE(amber_dual_specular_fades_with_opacity) {
    const DualSpecular full = dual_specular(0.6f, 1.0f, 0.5f, 0.25f, 0.3f);
    CHECK_NEAR(full.mix, 0.3f, 1e-6);
    // Both lobes stay within the material roughness range at full opacity.
    CHECK(full.roughness0 >= 0.02f);
    CHECK(full.roughness1 <= 0.6f + 1e-6f);
    // Below the threshold both lobes collapse onto the material roughness.
    const DualSpecular faded = dual_specular(0.6f, 0.02f, 0.5f, 0.25f, 0.3f);
    CHECK_NEAR(faded.roughness0, 0.6f, 1e-6);
    CHECK_NEAR(faded.roughness1, 0.6f, 1e-6);
    CHECK(std::isfinite(dual_specular(std::numeric_limits<f32>::quiet_NaN(), -1.0f, 99.0f, -1.0f,
                                      0.5f).roughness0));
}

TEST_CASE(amber_separable_blur_conserves_a_flat_skin_image) {
    const int width = 16;
    const int height = 16;
    const std::vector<KernelTap> kernel = build_separable_kernel(SkinProfile{}, 5);
    std::vector<SkinSample> input(static_cast<usize>(width) * static_cast<usize>(height));
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            SkinSample& s = input[static_cast<usize>(y) * static_cast<usize>(width) +
                                 static_cast<usize>(x)];
            s.colour = Vec3{0.6f, 0.5f, 0.4f};
            s.depth = 10.0f;
            s.profile_id = 3;
        }
    }
    const std::vector<SkinSample> blurred =
        separable_blur(input, width, height, kernel, Vec2{1.0f, 0.0f}, 4.0f, 1.0f, Vec3{1, 1, 1});
    // A constant image is a fixed point of a normalized kernel.
    for (const SkinSample& s : blurred) {
        CHECK_NEAR(s.colour.x, 0.6f, 1e-4);
        CHECK_NEAR(s.colour.y, 0.5f, 1e-4);
        CHECK_NEAR(s.colour.z, 0.4f, 1e-4);
        CHECK(s.profile_id == 3);
        CHECK_NEAR(s.depth, 10.0f, 1e-5);
    }
}

TEST_CASE(amber_separable_blur_spreads_a_hot_pixel_without_dark_halo) {
    const int width = 16;
    const int height = 16;
    const std::vector<KernelTap> kernel = build_separable_kernel(SkinProfile{}, 5);
    std::vector<SkinSample> input(static_cast<usize>(width) * static_cast<usize>(height));
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            SkinSample& s = input[static_cast<usize>(y) * static_cast<usize>(width) +
                                  static_cast<usize>(x)];
            s.colour = Vec3{0.2f, 0.2f, 0.2f};
            s.depth = 10.0f;
            s.profile_id = 1;
        }
    }
    input[8 * width + 8].colour = Vec3{1.0f, 1.0f, 1.0f};
    const std::vector<SkinSample> blurred =
        separable_blur(input, width, height, kernel, Vec2{1.0f, 0.0f}, 4.0f, 1.0f, Vec3{1, 1, 1});
    // The kernel's first off-centre tap lands 8px out at this reach, so the hot pixel's
    // energy shows up in the centre tap (dimmed from 1.0) and at that tap position;
    // pixels between taps keep the background level - no dark halo anywhere.
    CHECK(blurred[8 * width + 0].colour.x > 0.2f + 0.1f);
    CHECK(blurred[8 * width + 8].colour.x < 1.0f);
    CHECK(blurred[8 * width + 7].colour.x >= 0.2f - 1e-6f);
    CHECK(blurred[8 * width + 9].colour.x >= 0.2f - 1e-6f);
    // Total energy is conserved (normalized kernel over an all-valid image).
    float before = 0.0f;
    float after = 0.0f;
    for (usize i = 0; i < input.size(); ++i) {
        before += input[i].colour.x;
        after += blurred[i].colour.x;
    }
    CHECK_NEAR(after, before, 2.0e-3f);
    // A hole in the mask removes those samples from the sum, so the skin does not darken.
    std::vector<SkinSample> holey = input;
    holey[8 * width + 7].profile_id = 0;
    holey[8 * width + 9].profile_id = 0;
    const std::vector<SkinSample> hole_result =
        separable_blur(holey, width, height, kernel, Vec2{1.0f, 0.0f}, 4.0f, 1.0f, Vec3{1, 1, 1});
    CHECK(hole_result[8 * width + 8].colour.x >= blurred[8 * width + 8].colour.x - 1e-5f);
}

TEST_CASE(amber_separable_blur_rejects_discontinuous_depth) {
    const int width = 16;
    const int height = 16;
    const std::vector<KernelTap> kernel = build_separable_kernel(SkinProfile{}, 13);
    std::vector<SkinSample> input(static_cast<usize>(width) * static_cast<usize>(height));
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            SkinSample& s = input[static_cast<usize>(y) * static_cast<usize>(width) +
                                  static_cast<usize>(x)];
            s.colour = Vec3{0.2f, 0.2f, 0.2f};
            s.depth = 10.0f;
            s.profile_id = 1;
        }
    }
    // A bright wall three metres in front at x >= 12.
    for (int x = 12; x < width; ++x) {
        input[static_cast<usize>(8) * static_cast<usize>(width) + static_cast<usize>(x)].colour =
            Vec3{1.0f, 1.0f, 1.0f};
        input[static_cast<usize>(8) * static_cast<usize>(width) + static_cast<usize>(x)].depth = 7.0f;
    }
    const std::vector<SkinSample> Rejected =
        separable_blur(input, width, height, kernel, Vec2{1.0f, 0.0f}, 6.0f, 1.0f, Vec3{1, 1, 1},
                       40000.0f);
    const std::vector<SkinSample> bleed = separable_blur(input, width, height, kernel,
                                                        Vec2{1.0f, 0.0f}, 6.0f, 1.0f,
                                                        Vec3{0.25f, 0.25f, 0.25f});
    // With a depth rejection the skin pixel keeps its colour; a boundary bleed only tints.
    CHECK(Rejected[8 * width + 8].colour.x < 0.35f);
    CHECK(bleed[8 * width + 8].colour.x >= Rejected[8 * width + 8].colour.x);
}

TEST_CASE(amber_parameter_packing_round_trips) {
    CHECK_NEAR(decode_world_unit_scale(encode_world_unit_scale(0.35f)), 0.35f, 1e-5);
    const Vec3 mfp{0.2f, 0.5f, 0.9f};
    const Vec3 piped = decode_mean_free_path(encode_mean_free_path(mfp));
    CHECK_NEAR(piped.x, mfp.x, 1e-4);
    CHECK_NEAR(piped.y, mfp.y, 1e-4);
    CHECK_NEAR(piped.z, mfp.z, 1e-4);
    CHECK_NEAR(decode_scattering_distribution(encode_scattering_distribution(-0.7f)), -0.7f, 1e-6);
    CHECK_NEAR(decode_scattering_distribution(encode_scattering_distribution(0.0f)), 0.0f, 1e-6);
    CHECK(decode_scattering_distribution(encode_scattering_distribution(-1.0f)) >= -1.0f - 1e-6f);
    CHECK_NEAR(decode_extinction_scale(encode_extinction_scale(12.0f)), 12.0f, 1e-4);
    // Encoded values stay in the [0, 1] texture range.
    CHECK(encode_world_unit_scale(50.0f) <= 1.0f);
    CHECK(encode_mean_free_path(Vec3{500.0f, 1.0f, 0.0f}).x <= 1.0f);
    CHECK(encode_extinction_scale(100.0f) <= 1.0f);
    // Scattering distribution is centred on 0.5 so -1..1 maps to 0..1.
    CHECK_NEAR(encode_scattering_distribution(0.0f), 0.5f, 1e-6);
}

} // namespace test_amber

// ==== bayer (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_bayer {


namespace {

using namespace whale;
using namespace whale::bayer;

} // namespace

TEST_CASE(bayer_matrix_is_a_permutation_with_known_corners) {
    // 2x2 tile: [[0,2],[3,1]] normalized as (rank + 0.5) / 4.
    CHECK_NEAR(threshold_at(0, 0, 2), 0.125, 1e-7);
    CHECK_NEAR(threshold_at(1, 0, 2), 0.625, 1e-7);
    CHECK_NEAR(threshold_at(0, 1, 2), 0.875, 1e-7);
    CHECK_NEAR(threshold_at(1, 1, 2), 0.375, 1e-7);
    // 4x4 first row is 0, 8, 2, 10 -> /16 centers.
    CHECK_NEAR(threshold_at(0, 0, 4), 0.5 / 16.0, 1e-7);
    CHECK_NEAR(threshold_at(1, 0, 4), 8.5 / 16.0, 1e-7);
    CHECK_NEAR(threshold_at(2, 0, 4), 2.5 / 16.0, 1e-7);
    CHECK_NEAR(threshold_at(3, 0, 4), 10.5 / 16.0, 1e-7);

    for (const int size : {2, 4, 8, 16}) {
        std::set<int> ranks;
        for (int y = 0; y < size; ++y) {
            for (int x = 0; x < size; ++x) {
                const f32 threshold = threshold_at(x, y, size);
                CHECK(threshold > 0.0f && threshold < 1.0f);
                const int rank = static_cast<int>(std::floor(threshold * static_cast<f32>(size * size)));
                ranks.insert(rank);
            }
        }
        CHECK(ranks.size() == static_cast<usize>(size * size));
    }

    // Coordinates wrap; invalid sizes fall back to 4.
    CHECK_NEAR(threshold_at(4, 0, 4), threshold_at(0, 0, 4), 1e-7);
    CHECK_NEAR(threshold_at(-1, -1, 4), threshold_at(3, 3, 4), 1e-7);
    CHECK_NEAR(threshold_at(1, 1, 3), threshold_at(1, 1, 4), 1e-7);
    CHECK_NEAR(threshold_at(1, 1, 0), threshold_at(1, 1, 4), 1e-7);
}

TEST_CASE(bayer_dithered_quantize_flips_near_boundaries) {
    // Mid value, 2 levels: low thresholds round down, high ones up.
    CHECK_NEAR(dithered_quantize(0.5f, 2, 0.0f), 0.0, 1e-7);
    CHECK_NEAR(dithered_quantize(0.5f, 2, 1.0f), 1.0, 1e-7);
    CHECK_NEAR(dithered_quantize(0.5f, 2, 0.5f), 1.0, 1e-7);
    // Well inside a band the dither does not move the result.
    CHECK_NEAR(dithered_quantize(0.05f, 2, 0.0f), 0.0, 1e-7);
    CHECK_NEAR(dithered_quantize(0.95f, 2, 1.0f), 1.0, 1e-7);
    // Identity below 2 levels, saturation outside.
    CHECK_NEAR(dithered_quantize(0.37f, 1, 0.9f), 0.37, 1e-7);
    CHECK_NEAR(dithered_quantize(1.7f, 4, 0.5f), 1.0, 1e-7);
    CHECK_NEAR(dithered_quantize(-0.2f, 4, 0.5f), 0.0, 1e-7);
}

TEST_CASE(bayer_image_dither_matches_the_tone_on_average) {
    // Constant mid-grey, 2 levels, 4x4 tile: exactly half the tile rounds
    // up (thresholds >= 0.5), so a 16x16 image is half white.
    std::vector<Vec3> image(16 * 16, Vec3{0.5f, 0.5f, 0.5f});
    apply_dithered_posterize(image, 16, 16, 2, 4);
    int white = 0;
    for (const Vec3& pixel : image) {
        CHECK(pixel.x == 0.0f || pixel.x == 1.0f);
        if (pixel.x > 0.5f) {
            ++white;
        }
    }
    CHECK(white == 128);

    // The pattern tiles: pixel (x+4, y) matches pixel (x, y).
    CHECK_NEAR(image[static_cast<usize>(0 * 16 + 6)].x, image[static_cast<usize>(0 * 16 + 2)].x,
               0.0);
    CHECK_NEAR(image[static_cast<usize>(5 * 16 + 4)].x, image[static_cast<usize>(5 * 16 + 0)].x,
               0.0);
}

TEST_CASE(bayer_image_levels_and_guards) {
    // 4 levels on a ramp: every output is one of the 4 steps.
    std::vector<Vec3> ramp(8 * 2);
    for (int y = 0; y < 2; ++y) {
        for (int x = 0; x < 8; ++x) {
            const f32 v = static_cast<f32>(x) / 7.0f;
            ramp[static_cast<usize>(y * 8 + x)] = Vec3{v, v, v};
        }
    }
    apply_dithered_posterize(ramp, 8, 2, 4, 8);
    for (const Vec3& pixel : ramp) {
        const f32 scaled = pixel.x * 3.0f;
        CHECK_NEAR(scaled, std::floor(scaled + 0.5f), 1e-6);
    }

    // Size mismatch leaves the buffer alone.
    std::vector<Vec3> guarded{Vec3{0.33f, 0.33f, 0.33f}};
    apply_dithered_posterize(guarded, 4, 4, 4, 4);
    CHECK_NEAR(guarded[0].x, 0.33, 1e-7);
}

} // namespace test_bayer

// ==== braid (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_braid {


namespace {

using namespace whale;
using namespace whale::braid;

Array<u8> encode_or_empty(const Value& value) {
    Array<u8> out;
    Error error;
    CHECK(encode_value(value, out, &error));
    return out;
}

bool bytes_equal(const Array<u8>& actual, std::vector<u8> expected) {
    if (actual.size() != expected.size()) {
        return false;
    }
    for (usize index = 0; index < actual.size(); ++index) {
        if (actual[index] != expected[index]) {
            return false;
        }
    }
    return true;
}

Value sample_tree() {
    Value::Table root;
    root.emplace_back("name", Value::text("whale"));
    root.emplace_back("hp", Value::integer(42));
    root.emplace_back("alive", Value::boolean(true));
    root.emplace_back("nothing", Value::null());
    root.emplace_back("ratio", Value::real(0.25));
    root.emplace_back("raw", Value::blob(Value::Blob{0xDE, 0xAD, 0xBE, 0xEF}));
    Value::List scores{Value::integer(-1), Value::integer(0), Value::integer(1)};
    root.emplace_back("scores", Value::list(std::move(scores)));
    Value inner = Value::table(Value::Table{});
    CHECK(inner.set("deep", Value::integer(-7)));
    root.emplace_back("inner", std::move(inner));
    return Value::table(std::move(root));
}

} // namespace

TEST_CASE(braid_scalar_golden_bytes) {
    CHECK(bytes_equal(encode_or_empty(Value::null()), {0x00}));
    CHECK(bytes_equal(encode_or_empty(Value::boolean(false)), {0x01, 0x00}));
    CHECK(bytes_equal(encode_or_empty(Value::boolean(true)), {0x01, 0x01}));
    CHECK(bytes_equal(encode_or_empty(Value::integer(0)), {0x02, 0x00}));
    // Zigzag: 1 -> 2, -1 -> 1, -2 -> 3.
    CHECK(bytes_equal(encode_or_empty(Value::integer(1)), {0x02, 0x02}));
    CHECK(bytes_equal(encode_or_empty(Value::integer(-1)), {0x02, 0x01}));
    CHECK(bytes_equal(encode_or_empty(Value::integer(-2)), {0x02, 0x03}));
    CHECK(bytes_equal(encode_or_empty(Value::text("hi")), {0x04, 0x02, 'h', 'i'}));
    CHECK(bytes_equal(encode_or_empty(Value::text("")), {0x04, 0x00}));
    // 1.0 is 0x3FF0000000000000, little-endian.
    CHECK(bytes_equal(encode_or_empty(Value::real(1.0)),
                      {0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xF0, 0x3F}));
    CHECK(bytes_equal(encode_or_empty(Value::blob(Value::Blob{0xAA})), {0x05, 0x01, 0xAA}));
}

TEST_CASE(braid_int_boundaries_round_trip) {
    const i64 values[] = {0,
                          1,
                          -1,
                          63,
                          64,
                          -64,
                          -65,
                          300,
                          -300,
                          1LL << 40,
                          -(1LL << 40),
                          std::numeric_limits<i64>::max(),
                          std::numeric_limits<i64>::min()};
    for (const i64 expected : values) {
        const Array<u8> encoded = encode_or_empty(Value::integer(expected));
        Value decoded;
        Error error;
        REQUIRE(decode_value(std::span<const u8>(encoded.data(), encoded.size()), decoded, {}, &error));
        CHECK(decoded.is_int());
        CHECK(decoded.as_int() == expected);
    }
}

TEST_CASE(braid_nested_tree_round_trip) {
    const Value expected = sample_tree();
    const Array<u8> encoded = encode_or_empty(expected);
    Value decoded;
    Error error;
    REQUIRE(decode_value(std::span<const u8>(encoded.data(), encoded.size()), decoded, {}, &error));
    CHECK(decoded == expected);

    const Value* hp = decoded.find("hp");
    REQUIRE(hp != nullptr);
    CHECK(hp->as_int() == 42);
    const Value* inner = decoded.find("inner");
    REQUIRE(inner != nullptr);
    const Value* deep = inner->find("deep");
    REQUIRE(deep != nullptr);
    CHECK(deep->as_int() == -7);
    CHECK(decoded.find("missing") == nullptr);
    // Re-encoding the decoded tree reproduces the canonical bytes exactly.
    CHECK(bytes_equal(encode_or_empty(decoded),
                      std::vector<u8>(encoded.data(), encoded.data() + encoded.size())));
}

TEST_CASE(braid_table_keys_encode_in_sorted_order) {
    Value::Table table;
    table.emplace_back("b", Value::integer(1));
    table.emplace_back("a", Value::integer(2));
    const Array<u8> encoded = encode_or_empty(Value::table(table));
    CHECK(bytes_equal(encoded, {0x07, 0x02, 0x01, 'a', 0x02, 0x04, 0x01, 'b', 0x02, 0x02}));
}

TEST_CASE(braid_set_keeps_table_sorted_and_replaces) {
    Value table = Value::table(Value::Table{});
    CHECK(table.set("b", Value::integer(1)));
    CHECK(table.set("a", Value::integer(2)));
    CHECK(table.set("b", Value::integer(3)));
    REQUIRE(table.is_table());
    CHECK(table.as_table().size() == 2);
    CHECK(table.as_table()[0].first == "a");
    CHECK(table.as_table()[1].first == "b");
    const Value* b = table.find("b");
    REQUIRE(b != nullptr);
    CHECK(b->as_int() == 3);
    // set/push on the wrong kind refuse without changing the value.
    Value scalar = Value::integer(5);
    CHECK(!scalar.set("x", Value::null()));
    CHECK(!scalar.push(Value::null()));
    CHECK(scalar.find("x") == nullptr);
}

TEST_CASE(braid_every_proper_prefix_is_truncated) {
    const Array<u8> encoded = encode_or_empty(sample_tree());
    for (usize length = 0; length < encoded.size(); ++length) {
        Value decoded;
        Error error;
        const bool ok =
            decode_value(std::span<const u8>(encoded.data(), length), decoded, {}, &error);
        CHECK(!ok);
        CHECK(error.code == ErrorCode::Truncated);
    }
}

TEST_CASE(braid_rejects_bad_tag_bad_bool_and_trailing) {
    Value decoded;
    Error error;
    const std::vector<u8> bad_tag{0x7F};
    CHECK(!decode_value(bad_tag, decoded, {}, &error));
    CHECK(error.code == ErrorCode::BadTag);
    CHECK(error.offset == 0);

    const std::vector<u8> bad_bool{0x01, 0x02};
    CHECK(!decode_value(bad_bool, decoded, {}, &error));
    CHECK(error.code == ErrorCode::BadTag);
    CHECK(error.offset == 1);

    const std::vector<u8> trailing{0x00, 0x00};
    CHECK(!decode_value(trailing, decoded, {}, &error));
    CHECK(error.code == ErrorCode::TrailingData);
    CHECK(error.offset == 1);

    // With a consumed out-parameter the first value decodes and frames the rest.
    usize consumed = 0;
    REQUIRE(decode_value(trailing, decoded, {}, &error, &consumed));
    CHECK(consumed == 1);
    CHECK(decoded.is_null());
}

TEST_CASE(braid_rejects_overlong_varints_and_bad_text) {
    Value decoded;
    Error error;
    // Integer 0 written in two bytes instead of one.
    const std::vector<u8> overlong{0x02, 0x80, 0x00};
    CHECK(!decode_value(overlong, decoded, {}, &error));
    CHECK(error.code == ErrorCode::NonCanonical);

    const std::vector<u8> bad_utf8{0x04, 0x01, 0xFF};
    CHECK(!decode_value(bad_utf8, decoded, {}, &error));
    CHECK(error.code == ErrorCode::InvalidText);

    // Overlong UTF-8 form of 'a' (0xC1 0x81) is rejected too.
    const std::vector<u8> overlong_utf8{0x04, 0x02, 0xC1, 0x81};
    CHECK(!decode_value(overlong_utf8, decoded, {}, &error));
    CHECK(error.code == ErrorCode::InvalidText);
}

TEST_CASE(braid_rejects_duplicate_table_keys) {
    Value decoded;
    Error error;
    // {"a": null, "a": null}, hand-assembled.
    const std::vector<u8> bytes{0x07, 0x02, 0x01, 'a', 0x00, 0x01, 'a', 0x00};
    CHECK(!decode_value(bytes, decoded, {}, &error));
    CHECK(error.code == ErrorCode::DuplicateKey);

    // The encoder refuses the same shape built by hand.
    Value::Table table;
    table.emplace_back("a", Value::null());
    table.emplace_back("a", Value::null());
    Array<u8> out;
    CHECK(!encode_value(Value::table(table), out, &error));
    CHECK(error.code == ErrorCode::DuplicateKey);
    CHECK(out.empty());
}

TEST_CASE(braid_refuses_non_finite_reals) {
    Array<u8> out;
    Error error;
    CHECK(!encode_value(Value::real(std::numeric_limits<f64>::quiet_NaN()), out, &error));
    CHECK(error.code == ErrorCode::NotFinite);
    CHECK(out.empty());
    CHECK(!encode_value(Value::real(std::numeric_limits<f64>::infinity()), out, &error));
    CHECK(error.code == ErrorCode::NotFinite);

    // A hand-assembled NaN payload is refused on the way in as well:
    // tag 0x03 + the quiet-NaN bit pattern 0x7FF8000000000000 little-endian.
    const std::vector<u8> nan_bytes{0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xF8, 0x7F};
    Value decoded;
    CHECK(!decode_value(nan_bytes, decoded, {}, &error));
    CHECK(error.code == ErrorCode::NotFinite);
}

TEST_CASE(braid_depth_and_item_budgets) {
    // 200 nested single-element lists around a null.
    std::vector<u8> deep;
    for (int index = 0; index < 200; ++index) {
        deep.push_back(0x06);
        deep.push_back(0x01);
    }
    deep.push_back(0x00);
    Value decoded;
    Error error;
    CHECK(!decode_value(deep, decoded, {}, &error));
    CHECK(error.code == ErrorCode::TooDeep);

    DecodeLimits generous;
    generous.max_depth = 512;
    REQUIRE(decode_value(deep, decoded, generous, &error));
    const Value* cursor = &decoded;
    for (int index = 0; index < 200; ++index) {
        REQUIRE(cursor->is_list());
        REQUIRE(cursor->as_list().size() == 1);
        cursor = &cursor->as_list()[0];
    }
    CHECK(cursor->is_null());

    // A five-element list under a three-item budget refuses.
    const Array<u8> list = encode_or_empty(
        Value::list(Value::List{Value::null(), Value::null(), Value::null(), Value::null(), Value::null()}));
    DecodeLimits tiny;
    tiny.max_items = 3;
    CHECK(!decode_value(std::span<const u8>(list.data(), list.size()), decoded, tiny, &error));
    CHECK(error.code == ErrorCode::TooLarge);
}

TEST_CASE(braid_real_round_trip_preserves_bits) {
    const f64 values[] = {0.0, -0.0, 1.5, -2.25, 1e300, 5e-324};
    for (const f64 expected : values) {
        const Array<u8> encoded = encode_or_empty(Value::real(expected));
        Value decoded;
        Error error;
        REQUIRE(decode_value(std::span<const u8>(encoded.data(), encoded.size()), decoded, {}, &error));
        CHECK(decoded.is_real());
        const Array<u8> again = encode_or_empty(decoded);
        CHECK(bytes_equal(again, std::vector<u8>(encoded.data(), encoded.data() + encoded.size())));
        CHECK(std::signbit(decoded.as_real()) == std::signbit(expected));
    }
}

TEST_CASE(braid_container_misuse_is_refused_by_accessors) {
    Value text = Value::text("not a list");
    CHECK(!text.push(Value::integer(1)));
    CHECK(text.set("k", Value::null()) == false);
    Value list = Value::list(Value::List{});
    CHECK(list.push(Value::integer(9)));
    REQUIRE(list.as_list().size() == 1);
    CHECK(list.as_list()[0].as_int() == 9);
    CHECK(list.find("k") == nullptr);
}

} // namespace test_braid

// ==== canopy (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_canopy {


namespace {

using namespace whale;
using namespace whale::canopy;

constexpr f32 kPi = 3.14159265358979323846f;

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

} // namespace

TEST_CASE(canopy_beer_attenuation) {
    check_near_vec(beer_attenuation(Vec3{2.0f, 1.0f, 0.5f}, 0.0f), Vec3{1, 1, 1}, 1e-7f);
    // exp(-ln2) = 0.5 per unit channel scaling.
    check_near_vec(beer_attenuation(Vec3{0.69314718f, 0.0f, 1.3862944f}, 1.0f),
                   Vec3{0.5f, 1.0f, 0.25f}, 1e-6f);
    // Doubling thickness squares the attenuation.
    const Vec3 absorption{0.4f, 0.2f, 0.1f};
    const Vec3 twice = beer_attenuation(absorption, 4.0f);
    const Vec3 once = beer_attenuation(absorption, 2.0f);
    check_near_vec(twice, once * once, 1e-6f);
    // Negative/non-finite thickness reads as zero depth; negative
    // absorption clamps to zero (no gain medium).
    check_near_vec(beer_attenuation(absorption, -3.0f), Vec3{1, 1, 1}, 1e-7f);
    check_near_vec(beer_attenuation(Vec3{-1.0f, -2.0f, -3.0f}, 5.0f), Vec3{1, 1, 1}, 1e-7f);
    check_near_vec(beer_attenuation(absorption, std::numeric_limits<f32>::quiet_NaN()), Vec3{1, 1, 1},
                   1e-7f);
}

TEST_CASE(canopy_backlight_factor) {
    CHECK_NEAR(backlight_factor(1.0f, 2.0f), 1.0, 1e-7);
    CHECK_NEAR(backlight_factor(0.0f, 2.0f), 0.0, 1e-7);
    CHECK_NEAR(backlight_factor(0.5f, 2.0f), 0.25, 1e-7);
    CHECK_NEAR(backlight_factor(0.5f, 1.0f), 0.5, 1e-7);
    CHECK_NEAR(backlight_factor(0.25f, 3.0f), 1.0 / 64.0, 1e-7);
    // Cosines saturate; exponent clamps.
    CHECK_NEAR(backlight_factor(7.0f, 2.0f), 1.0, 1e-7);
    CHECK_NEAR(backlight_factor(-1.0f, 2.0f), 0.0, 1e-7);
    CHECK_NEAR(backlight_factor(0.9f, 100.0f), backlight_factor(0.9f, 32.0f), 1e-7);
    // Wider exponent keeps more glow off-axis.
    CHECK(backlight_factor(0.5f, 0.5f) > backlight_factor(0.5f, 4.0f));
}

TEST_CASE(canopy_translucency_brdf_composes) {
    const Vec3 leaf{0.8f, 1.0f, 0.6f};
    // No absorption, exact backlight: the leaf colour itself.
    check_near_vec(translucency_brdf(leaf, Vec3{0, 0, 0}, 3.0f, 1.0f, 2.0f), leaf, 1e-7f);
    // Side-on: no transmission at any thickness.
    check_near_vec(translucency_brdf(leaf, Vec3{0, 0, 0}, 3.0f, 0.0f, 2.0f), Vec3{0, 0, 0}, 1e-7f);
    // Half-aligned with exponent 2 quarters the term, then absorption.
    const f32 half = std::exp(-0.69314718f);
    check_near_vec(translucency_brdf(leaf, Vec3{0.69314718f, 0.0f, 0.0f}, 1.0f, 0.5f, 2.0f),
                   Vec3{leaf.x * half * 0.25f, leaf.y * 0.25f, leaf.z * 0.25f}, 1e-6f);
}

TEST_CASE(canopy_shade_leaf_backlit_and_front_lit) {
    const Vec3 albedo{0.2f, 0.5f, 0.2f};
    const Vec3 light{1.0f, 0.95f, 0.8f};
    const Vec3 leaf{0.3f, 0.9f, 0.3f};
    const Vec3 absorption{0.0f, 0.0f, 0.0f};

    // Backlit: diffuse side dark (wrap 0, NdotL -1), translucency carries it.
    check_near_vec(shade_leaf(albedo, light, leaf, absorption, 1.0f, -1.0f, 0.0f, 1.0f, 2.0f),
                   light * leaf, 1e-7f);
    // Front-lit: no backlight alignment, pure wrapped diffuse.
    check_near_vec(shade_leaf(albedo, light, leaf, absorption, 1.0f, 1.0f, 0.0f, 0.0f, 2.0f),
                   light * (albedo / kPi), 1e-7f);
    // Wrap keeps a readable floor on the dark side.
    const Vec3 wrapped = shade_leaf(albedo, light, leaf, absorption, 1.0f, -0.5f, 0.5f, 0.0f, 2.0f);
    check_near_vec(wrapped, light * (albedo * (0.0f / kPi)), 1e-7f);
    const Vec3 half_wrapped = shade_leaf(albedo, light, leaf, absorption, 1.0f, 0.0f, 0.5f, 0.0f, 2.0f);
    check_near_vec(half_wrapped, light * (albedo * ((0.5f / 1.5f) / kPi)), 1e-7f);
}

TEST_CASE(canopy_outputs_stay_finite_and_bounded) {
    const Vec3 leaf{0.4f, 0.8f, 0.3f};
    for (f32 thickness : {0.0f, 0.5f, 2.0f, 10.0f}) {
        for (f32 alignment : {-1.0f, 0.0f, 0.3f, 0.7f, 1.0f}) {
            const Vec3 value =
                translucency_brdf(leaf, Vec3{0.8f, 0.2f, 0.6f}, thickness, alignment, 3.0f);
            CHECK(std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z));
            CHECK(value.x >= 0.0f && value.x <= leaf.x + 1e-7f);
            CHECK(value.y >= 0.0f && value.y <= leaf.y + 1e-7f);
            CHECK(value.z >= 0.0f && value.z <= leaf.z + 1e-7f);
        }
    }
}

} // namespace test_canopy

// ==== chime (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_chime {


namespace {

using namespace whale;
using namespace whale::chime;

} // namespace

TEST_CASE(chime_one_shot_fires_once_at_its_deadline) {
    Scheduler scheduler;
    int fires = 0;
    Handle handle = scheduler.after(2.0, [&](Handle) { ++fires; });
    CHECK(handle.is_valid());
    CHECK(scheduler.is_active(handle));
    CHECK(scheduler.pending_count() == 1);

    CHECK(scheduler.tick(1.0) == 0);
    CHECK(fires == 0);
    CHECK(scheduler.tick(2.0) == 1);
    CHECK(fires == 1);
    CHECK(!scheduler.is_active(handle));
    CHECK(scheduler.pending_count() == 0);
    // A fired one-shot never fires again, however far time runs.
    CHECK(scheduler.tick(100.0) == 0);
    CHECK(fires == 1);
    CHECK(!scheduler.cancel(handle));
}

TEST_CASE(chime_zero_delay_is_due_on_the_next_tick) {
    Scheduler scheduler;
    bool fired = false;
    REQUIRE(scheduler.after(0.0, [&](Handle) { fired = true; }).is_valid());
    CHECK(!fired);
    CHECK(scheduler.tick(scheduler.now()) == 1);
    CHECK(fired);
}

TEST_CASE(chime_fires_in_deadline_then_creation_order) {
    Scheduler scheduler;
    std::vector<int> order;
    CHECK(scheduler.after(1.0, [&](Handle) { order.push_back(2); }).is_valid());
    CHECK(scheduler.after(0.5, [&](Handle) { order.push_back(1); }).is_valid());
    CHECK(scheduler.after(1.0, [&](Handle) { order.push_back(3); }).is_valid());
    CHECK(scheduler.tick(1.0) == 3);
    REQUIRE(order.size() == 3);
    CHECK(order[0] == 1);
    CHECK(order[1] == 2);
    CHECK(order[2] == 3);
}

TEST_CASE(chime_cancel_before_and_after_fire) {
    Scheduler scheduler;
    int fires = 0;
    Handle handle = scheduler.after(1.0, [&](Handle) { ++fires; });
    CHECK(scheduler.cancel(handle));
    CHECK(!scheduler.cancel(handle));
    CHECK(!scheduler.is_active(handle));
    CHECK(scheduler.tick(5.0) == 0);
    CHECK(fires == 0);

    Handle never = scheduler.after(1.0, [&](Handle) { ++fires; });
    CHECK(scheduler.cancel(never));
    // A stale handle from before a slot recycle must not validate again.
    Handle recycled = scheduler.after(1.0, [&](Handle) { ++fires; });
    CHECK(recycled.is_valid());
    CHECK(recycled != never);
    CHECK(!scheduler.is_active(never));
    CHECK(!scheduler.cancel(never));
    CHECK(scheduler.is_active(recycled));
}

TEST_CASE(chime_repeating_keeps_its_phase) {
    Scheduler scheduler;
    std::vector<f64> fire_times;
    Handle handle = scheduler.every(0.5, [&](Handle) { fire_times.push_back(scheduler.now()); });
    CHECK(handle.is_valid());

    CHECK(scheduler.tick(0.6) == 1); // due at 0.5, fired late at 0.6
    CHECK(scheduler.tick(1.1) == 1); // due at 1.0 (phase), not 1.1 (tick + interval)
    REQUIRE(scheduler.next_deadline().has_value());
    CHECK(*scheduler.next_deadline() == 1.5);
    CHECK(scheduler.tick(1.49) == 0);
    CHECK(scheduler.tick(1.5) == 1);
    REQUIRE(fire_times.size() == 3);
    CHECK(fire_times[0] == 0.6);
    CHECK(fire_times[1] == 1.1);
    CHECK(fire_times[2] == 1.5);
}

TEST_CASE(chime_repeating_skips_missed_beats_after_a_jump) {
    Scheduler scheduler;
    int fires = 0;
    CHECK(scheduler.every(1.0, [&](Handle) { ++fires; }).is_valid());
    CHECK(scheduler.tick(0.0) == 0);
    // One firing for the whole jump, not ten catch-up bursts.
    CHECK(scheduler.tick(10.5) == 1);
    CHECK(fires == 1);
    REQUIRE(scheduler.next_deadline().has_value());
    CHECK(*scheduler.next_deadline() == 11.0);
    CHECK(scheduler.tick(11.0) == 1);
    CHECK(fires == 2);
}

TEST_CASE(chime_repeating_can_cancel_itself) {
    Scheduler scheduler;
    int fires = 0;
    bool cancel_result = false;
    Handle handle = scheduler.every(1.0, [&](Handle self) {
        ++fires;
        cancel_result = scheduler.cancel(self);
    });
    CHECK(scheduler.tick(1.0) == 1);
    CHECK(cancel_result);
    CHECK(!scheduler.is_active(handle));
    CHECK(scheduler.tick(10.0) == 0);
    CHECK(fires == 1);
}

TEST_CASE(chime_callback_scheduling_waits_for_the_next_tick) {
    Scheduler scheduler;
    std::vector<int> order;
    CHECK(scheduler.after(0.0, [&](Handle) {
              order.push_back(1);
              // Due immediately (zero delay at the current scheduler time),
              // but this tick's due set was snapshotted before it existed.
              CHECK(scheduler.after(0.0, [&](Handle) { order.push_back(2); }).is_valid());
          })
              .is_valid());
    CHECK(scheduler.tick(0.0) == 1);
    REQUIRE(order.size() == 1);
    CHECK(scheduler.tick(scheduler.now()) == 1);
    REQUIRE(order.size() == 2);
    CHECK(order[1] == 2);
}

TEST_CASE(chime_cancelling_a_due_timer_from_a_callback_prevents_it) {
    Scheduler scheduler;
    std::vector<int> order;
    Handle victim{};
    CHECK(scheduler.after(1.0, [&](Handle) {
              order.push_back(1);
              CHECK(scheduler.cancel(victim));
          })
              .is_valid());
    victim = scheduler.after(1.0, [&](Handle) { order.push_back(2); });
    CHECK(scheduler.tick(1.0) == 1);
    REQUIRE(order.size() == 1);
    CHECK(order[0] == 1);
    CHECK(!scheduler.is_active(victim));
}

TEST_CASE(chime_one_shot_handle_is_inactive_inside_its_callback) {
    Scheduler scheduler;
    bool active_inside = true;
    Handle handle{};
    handle = scheduler.after(0.0, [&](Handle self) { active_inside = scheduler.is_active(self); });
    CHECK(scheduler.tick(0.0) == 1);
    CHECK(!active_inside);
    CHECK(!scheduler.is_active(handle));
}

TEST_CASE(chime_rejects_invalid_arguments) {
    Scheduler scheduler;
    const auto callback = [](Handle) {};
    CHECK(!scheduler.after(-1.0, callback).is_valid());
    CHECK(!scheduler.after(std::numeric_limits<f64>::quiet_NaN(), callback).is_valid());
    CHECK(!scheduler.after(std::numeric_limits<f64>::infinity(), callback).is_valid());
    CHECK(!scheduler.after(1.0, nullptr).is_valid());
    CHECK(!scheduler.every(0.0, callback).is_valid());
    CHECK(!scheduler.every(-0.5, callback).is_valid());
    CHECK(!scheduler.every(std::numeric_limits<f64>::infinity(), callback).is_valid());
    CHECK(scheduler.pending_count() == 0);
    CHECK(!scheduler.reset(kInvalidHandle, 1.0));
    CHECK(scheduler.advance(-1.0) == 0);
    CHECK(scheduler.now() == 0.0);
}

TEST_CASE(chime_reset_rearms_a_live_timer) {
    Scheduler scheduler;
    int fires = 0;
    Handle handle = scheduler.after(5.0, [&](Handle) { ++fires; });
    CHECK(scheduler.tick(4.0) == 0);
    CHECK(scheduler.reset(handle, 2.0));
    REQUIRE(scheduler.next_deadline().has_value());
    CHECK(*scheduler.next_deadline() == 6.0);
    CHECK(scheduler.tick(5.0) == 0); // the original deadline no longer applies
    CHECK(scheduler.tick(6.0) == 1);
    CHECK(fires == 1);
    CHECK(!scheduler.reset(handle, 1.0)); // fired handles cannot re-arm
    CHECK(!scheduler.reset(handle, -1.0));
}

TEST_CASE(chime_time_never_runs_backwards) {
    Scheduler scheduler;
    int fires = 0;
    CHECK(scheduler.after(1.0, [&](Handle) { ++fires; }).is_valid());
    CHECK(scheduler.tick(5.0) == 1);
    CHECK(scheduler.tick(2.0) == 0);
    CHECK(scheduler.now() == 5.0);
    // New timers arm from the (held) scheduler clock, not the rewound tick.
    CHECK(scheduler.after(1.0, [&](Handle) { ++fires; }).is_valid());
    REQUIRE(scheduler.next_deadline().has_value());
    CHECK(*scheduler.next_deadline() == 6.0);
    CHECK(scheduler.advance(1.0) == 1);
    CHECK(fires == 2);
    CHECK(scheduler.now() == 6.0);
}

TEST_CASE(chime_clear_retires_everything) {
    Scheduler scheduler;
    int fires = 0;
    Handle first = scheduler.after(1.0, [&](Handle) { ++fires; });
    Handle second = scheduler.every(1.0, [&](Handle) { ++fires; });
    CHECK(scheduler.pending_count() == 2);
    scheduler.clear();
    CHECK(scheduler.pending_count() == 0);
    CHECK(!scheduler.next_deadline().has_value());
    CHECK(!scheduler.is_active(first));
    CHECK(!scheduler.is_active(second));
    CHECK(!scheduler.cancel(first));
    CHECK(scheduler.tick(100.0) == 0);
    CHECK(fires == 0);
    // The scheduler stays usable after a clear.
    CHECK(scheduler.after(0.0, [&](Handle) { ++fires; }).is_valid());
    CHECK(scheduler.tick(scheduler.now()) == 1);
    CHECK(fires == 1);
}

} // namespace test_chime

// ==== chunky (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_chunky {


namespace {

using namespace whale;
using namespace whale::chunky;

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

const Vec3& pixel_at(const std::vector<Vec3>& image, int width, int x, int y) {
    return image[static_cast<usize>(y * width + x)];
}

} // namespace

TEST_CASE(chunky_block_one_is_identity) {
    std::vector<Vec3> image(4 * 3);
    for (usize i = 0; i < image.size(); ++i) {
        image[i] = Vec3{static_cast<f32>(i) / 12.0f, 0.2f, 0.9f};
    }
    const std::vector<Vec3> before = image;
    apply_pixelate(image, 4, 3, 1);
    for (usize i = 0; i < image.size(); ++i) {
        check_near_vec(image[i], before[i], 1e-7f);
    }
    // Block sizes below 1 clamp to 1.
    apply_pixelate(image, 4, 3, 0);
    for (usize i = 0; i < image.size(); ++i) {
        check_near_vec(image[i], before[i], 1e-7f);
    }
}

TEST_CASE(chunky_quadrants_keep_their_colour) {
    // 4x4 made of four constant 2x2 quadrants, pixelated at block 2: the
    // averages are the quadrant colours themselves.
    const Vec3 quadrants[2][2] = {{Vec3{1, 0, 0}, Vec3{0, 1, 0}}, {Vec3{0, 0, 1}, Vec3{1, 1, 1}}};
    std::vector<Vec3> image(4 * 4);
    for (int y = 0; y < 4; ++y) {
        for (int x = 0; x < 4; ++x) {
            image[static_cast<usize>(y * 4 + x)] = quadrants[y / 2][x / 2];
        }
    }
    apply_pixelate(image, 4, 4, 2);
    for (int y = 0; y < 4; ++y) {
        for (int x = 0; x < 4; ++x) {
            check_near_vec(pixel_at(image, 4, x, y), quadrants[y / 2][x / 2], 1e-7f);
        }
    }
}

TEST_CASE(chunky_block_average_means_the_block_tone) {
    // One 2x2 block: white, black, red, blue -> mean (0.5, 0.25, 0.5).
    const std::vector<Vec3> image{Vec3{1, 1, 1}, Vec3{0, 0, 0}, Vec3{1, 0, 0}, Vec3{0, 0, 1}};
    for (int y = 0; y < 2; ++y) {
        for (int x = 0; x < 2; ++x) {
            check_near_vec(block_average(image, 2, 2, x, y, 2), Vec3{0.5f, 0.25f, 0.5f}, 1e-7f);
        }
    }
    // Ramp: every pixel in a block shares the block mean exactly.
    std::vector<Vec3> ramp(8 * 2);
    for (int y = 0; y < 2; ++y) {
        for (int x = 0; x < 8; ++x) {
            ramp[static_cast<usize>(y * 8 + x)] = Vec3{static_cast<f32>(x) / 7.0f, 0.0f, 0.0f};
        }
    }
    apply_pixelate(ramp, 8, 2, 4);
    // First block covers x=0..3: mean of {0, 1/7, 2/7, 3/7} = 1.5/7.
    for (int x = 0; x < 4; ++x) {
        CHECK_NEAR(pixel_at(ramp, 8, x, 0).x, 1.5f / 7.0f, 1e-7);
    }
    // Second block covers x=4..7: mean of {4,5,6,7}/7 = 5.5/7.
    for (int x = 4; x < 8; ++x) {
        CHECK_NEAR(pixel_at(ramp, 8, x, 1).x, 5.5f / 7.0f, 1e-7);
    }
}

TEST_CASE(chunky_edge_blocks_and_whole_image_block) {
    // 5x1 ramp with block 2: last block is a single column (its own tone).
    std::vector<Vec3> image{Vec3{0, 0, 0}, Vec3{0.2f, 0.2f, 0.2f}, Vec3{0.4f, 0.4f, 0.4f},
                            Vec3{0.6f, 0.6f, 0.6f}, Vec3{1.0f, 1.0f, 1.0f}};
    apply_pixelate(image, 5, 1, 2);
    CHECK_NEAR(image[0].x, 0.1, 1e-7);
    CHECK_NEAR(image[1].x, 0.1, 1e-7);
    CHECK_NEAR(image[4].x, 1.0, 1e-7);
    // Block larger than the image flattens to the global mean.
    std::vector<Vec3> whole{Vec3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}, Vec3{1, 1, 1}};
    apply_pixelate(whole, 2, 2, 16);
    for (const Vec3& pixel : whole) {
        check_near_vec(pixel, Vec3{0.5f, 0.5f, 0.5f}, 1e-7f);
    }
    // Guards.
    check_near_vec(block_average({}, 0, 0, 0, 0, 2), Vec3{0, 0, 0}, 1e-7f);
    std::vector<Vec3> guarded{Vec3{0.5f, 0.5f, 0.5f}};
    apply_pixelate(guarded, 4, 4, 2);
    check_near_vec(guarded[0], Vec3{0.5f, 0.5f, 0.5f}, 1e-7f);
}

} // namespace test_chunky

// ==== eclipse (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_eclipse {


namespace {

using namespace whale;
using namespace whale::eclipse;

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

} // namespace

TEST_CASE(eclipse_solarize_curve_shape) {
    // Below the knee: identity. Above: mirrored.
    CHECK_NEAR(solarize_value(0.25f, 0.5f), 0.25, 1e-7);
    CHECK_NEAR(solarize_value(0.75f, 0.5f), 0.25, 1e-7);
    CHECK_NEAR(solarize_value(1.0f, 0.5f), 0.0, 1e-7);
    CHECK_NEAR(solarize_value(0.0f, 0.5f), 0.0, 1e-7);
    // At threshold 0.5 the curve is continuous.
    CHECK_NEAR(solarize_value(0.5f, 0.5f), 0.5, 1e-7);
    // Threshold 0: full negative everywhere.
    CHECK_NEAR(solarize_value(0.3f, 0.0f), 0.7, 1e-7);
    // Threshold 1: only pure white maps (to 0); everything else identity.
    CHECK_NEAR(solarize_value(0.99f, 1.0f), 0.99, 1e-7);
    CHECK_NEAR(solarize_value(1.0f, 1.0f), 0.0, 1e-7);
    // Involution above the knee applied twice returns the value when the
    // second application still lands above the knee: 0.8 -> 0.2 -> (below
    // knee at 0.5) stays 0.2. Documented behaviour, not an involution.
    CHECK_NEAR(solarize_value(solarize_value(0.8f, 0.5f), 0.5f), 0.2, 1e-7);
}

TEST_CASE(eclipse_amount_blends_the_dose) {
    CHECK_NEAR(solarize_value(0.8f, 0.5f, 0.0f), 0.8, 1e-7);
    CHECK_NEAR(solarize_value(0.8f, 0.5f, 1.0f), 0.2, 1e-7);
    CHECK_NEAR(solarize_value(0.8f, 0.5f, 0.5f), 0.5, 1e-7);
    // Amount saturates.
    CHECK_NEAR(solarize_value(0.8f, 0.5f, 7.0f), 0.2, 1e-7);
    CHECK_NEAR(solarize_value(0.8f, 0.5f, -1.0f), 0.8, 1e-7);
    // Below-knee values never move regardless of dose.
    CHECK_NEAR(solarize_value(0.2f, 0.5f, 1.0f), 0.2, 1e-7);
}

TEST_CASE(eclipse_color_and_image_forms) {
    // Per-channel: red above knee inverts, green below stays, blue inverts.
    check_near_vec(solarize_color(Vec3{0.9f, 0.1f, 0.6f}, 0.5f), Vec3{0.1f, 0.1f, 0.4f}, 1e-7f);
    check_near_vec(solarize_color(Vec3{0.9f, 0.1f, 0.6f}, 0.5f, 0.0f), Vec3{0.9f, 0.1f, 0.6f},
                   1e-7f);

    std::vector<Vec3> image{Vec3{0.25f, 0.25f, 0.25f}, Vec3{0.75f, 0.75f, 0.75f}};
    apply_solarize(image, 2, 1, 0.5f);
    check_near_vec(image[0], Vec3{0.25f, 0.25f, 0.25f}, 1e-7f);
    check_near_vec(image[1], Vec3{0.25f, 0.25f, 0.25f}, 1e-7f);

    // Guards: mismatch untouched, non-finite saturates to 0.
    std::vector<Vec3> guarded{Vec3{0.4f, 0.4f, 0.4f}};
    apply_solarize(guarded, 4, 4, 0.5f);
    check_near_vec(guarded[0], Vec3{0.4f, 0.4f, 0.4f}, 1e-7f);
    CHECK_NEAR(solarize_value(std::numeric_limits<f32>::quiet_NaN(), 0.5f), 0.0, 1e-7);
    check_near_vec(solarize_color(Vec3{std::numeric_limits<f32>::infinity(), 0.5f, 0.5f}, 0.5f),
                   Vec3{0.0f, 0.5f, 0.5f}, 1e-7f);
}

TEST_CASE(eclipse_ramp_folds_at_the_knee) {
    // A linear ramp solarized at 0.5 folds back on itself: values rise to
    // the knee then mirror down — the signature contour bands.
    std::vector<Vec3> ramp(9);
    for (int i = 0; i < 9; ++i) {
        ramp[static_cast<usize>(i)] = Vec3{static_cast<f32>(i) / 8.0f, 0.5f, 0.5f};
    }
    apply_solarize(ramp, 9, 1, 0.5f);
    const f32 expected[9] = {0.0f, 0.125f, 0.25f, 0.375f, 0.5f, 0.375f, 0.25f, 0.125f, 0.0f};
    for (int i = 0; i < 9; ++i) {
        CHECK_NEAR(ramp[static_cast<usize>(i)].x, expected[i], 1e-7);
        // Green/blue sit exactly on the knee and never move.
        CHECK_NEAR(ramp[static_cast<usize>(i)].y, 0.5, 1e-7);
    }
}

} // namespace test_eclipse

// ==== emboss (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_emboss {


namespace {

using namespace whale;
using namespace whale::emboss;

constexpr f32 kPi = 3.14159265358979323846f;

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

const Vec3& pixel_at(const std::vector<Vec3>& image, int width, int x, int y) {
    return image[static_cast<usize>(y * width + x)];
}

} // namespace

TEST_CASE(emboss_kernel_is_antisymmetric_and_directional) {
    for (const f32 angle : {0.0f, 0.7f, kPi * 0.5f, 2.4f}) {
        const Kernel3 kernel = emboss_kernel(angle, 1.3f);
        f32 total = 0.0f;
        for (const f32 weight : kernel) {
            total += weight;
        }
        CHECK_NEAR(total, 0.0, 1e-6);
        CHECK_NEAR(kernel[4], 0.0, 1e-7); // centre tap
    }
    // Light from the right (angle 0): the right neighbour (index 5) gets
    // weight -strength, the left neighbour (index 3) gets +strength.
    const Kernel3 from_right = emboss_kernel(0.0f, 1.0f);
    CHECK_NEAR(from_right[5], -1.0, 1e-7);
    CHECK_NEAR(from_right[3], 1.0, 1e-7);
    // Diagonal neighbours weigh 1/sqrt(2) axial through both normalizations.
    CHECK_NEAR(from_right[8], -0.5, 1e-7); // (dx=1, dy=1): -1 * (1/sqrt2) / sqrt2
    // Rotating the light by pi flips every weight.
    const Kernel3 from_left = emboss_kernel(kPi, 1.0f);
    for (int i = 0; i < 9; ++i) {
        CHECK_NEAR(from_right[static_cast<usize>(i)], -from_left[static_cast<usize>(i)], 1e-6);
    }
}

TEST_CASE(emboss_flat_image_is_the_bias_grey) {
    std::vector<Vec3> image(5 * 4, Vec3{0.3f, 0.6f, 0.9f});
    apply_emboss(image, 5, 4, 0.6f, 2.0f, 0.5f);
    for (const Vec3& pixel : image) {
        // Zero-sum kernel (clamped edges preserve constancy): only bias.
        check_near_vec(pixel, Vec3{0.5f, 0.5f, 0.5f}, 1e-6f);
    }
    // A different bias shifts the relief background.
    std::vector<Vec3> lifted(3 * 3, Vec3{0.8f, 0.8f, 0.8f});
    apply_emboss(lifted, 3, 3, 0.0f, 1.0f, 0.25f);
    check_near_vec(lifted[4], Vec3{0.25f, 0.25f, 0.25f}, 1e-6f);
}

TEST_CASE(emboss_ramp_relief_polarities) {
    // A linear ramp I = x/8 has a constant slope. The zero-sum kernel
    // reads that slope as: sum_k w_k * (x + dx_k)/8 = (sum w_k*dx_k)/8 =
    // -4/8 = -0.5 per unit strength for light from the right (angle 0),
    // so the interior sits at bias - 0.5*strength. Reversing the light
    // reverses the relief. (A hard step is the wrong probe here: the
    // derivative kernel responds identically on both boundary pixels.)
    const int width = 9;
    const int height = 5;
    const auto ramp = [&] {
        std::vector<Vec3> image(static_cast<usize>(width * height));
        for (int y = 0; y < height; ++y) {
            for (int x = 0; x < width; ++x) {
                const f32 shade = static_cast<f32>(x) / 8.0f;
                image[static_cast<usize>(y * width + x)] = Vec3{shade, shade, shade};
            }
        }
        return image;
    };

    std::vector<Vec3> image = ramp();
    apply_emboss(image, width, height, 0.0f, 0.5f, 0.5f);
    // Interior: 0.5 - 0.5 * 0.5 = 0.25.
    CHECK_NEAR(pixel_at(image, width, 4, 2).x, 0.25, 1e-6);
    CHECK_NEAR(pixel_at(image, width, 2, 1).x, 0.25, 1e-6);

    std::vector<Vec3> flipped = ramp();
    apply_emboss(flipped, width, height, kPi, 0.5f, 0.5f);
    CHECK_NEAR(pixel_at(flipped, width, 4, 2).x, 0.75, 1e-6);

    // Flat fields keep the bias grey under either light.
    std::vector<Vec3> flat(static_cast<usize>(width * height), Vec3{0.7f, 0.7f, 0.7f});
    apply_emboss(flat, width, height, 0.0f, 0.5f, 0.5f);
    CHECK_NEAR(pixel_at(flat, width, 4, 2).x, 0.5, 1e-6);
}

TEST_CASE(emboss_convolution_identity_sharpen_and_guards) {
    const int width = 5;
    const int height = 5;
    std::vector<Vec3> image(static_cast<usize>(width * height), Vec3{0, 0, 0});
    image[static_cast<usize>(2 * width + 2)] = Vec3{1, 1, 1};

    // Identity kernel reproduces the input.
    const Kernel3 identity{0, 0, 0, 0, 1, 0, 0, 0, 0};
    check_near_vec(convolve_pixel(image, width, height, 2, 2, identity, 1.0f, 0.0f), Vec3{1, 1, 1},
                   1e-7f);
    check_near_vec(convolve_pixel(image, width, height, 0, 0, identity, 1.0f, 0.0f), Vec3{0, 0, 0},
                   1e-7f);

    // Sharpen (centre 5, axial -1): centre overshoots that clamps to 1,
    // axial neighbours go negative -> clamp 0.
    const Kernel3 sharpen{0, -1, 0, -1, 5, -1, 0, -1, 0};
    std::vector<Vec3> sharpened = image;
    apply_convolution(sharpened, width, height, sharpen, 1.0f, 0.0f);
    check_near_vec(pixel_at(sharpened, width, 2, 2), Vec3{1, 1, 1}, 1e-7f);
    check_near_vec(pixel_at(sharpened, width, 1, 2), Vec3{0, 0, 0}, 1e-7f);

    // Scale/bias apply after the sum.
    check_near_vec(convolve_pixel(image, width, height, 2, 2, identity, 0.5f, 0.25f),
                   Vec3{0.75f, 0.75f, 0.75f}, 1e-7f);

    // Guards: invalid image is black.
    check_near_vec(convolve_pixel({}, 0, 0, 0, 0, identity, 1.0f, 0.0f), Vec3{0, 0, 0}, 1e-7f);
}

} // namespace test_emboss

// ==== equalize (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_equalize {


namespace {

using namespace whale;
using namespace whale::equalize;

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

const Vec3& pixel_at(const std::vector<Vec3>& image, int width, int x, int y) {
    return image[static_cast<usize>(y * width + x)];
}

} // namespace

TEST_CASE(equalize_cdf_of_two_tones) {
    // Half black, half white: CDF jumps to 0.5 at bin 0 and 1.0 at bin 255.
    std::vector<Vec3> image(8 * 2);
    for (int y = 0; y < 2; ++y) {
        for (int x = 0; x < 8; ++x) {
            const f32 shade = x < 4 ? 0.0f : 1.0f;
            image[static_cast<usize>(y * 8 + x)] = Vec3{shade, shade, shade};
        }
    }
    const auto cdf = luminance_cdf(image);
    CHECK_NEAR(cdf[0], 0.5, 1e-7);
    CHECK_NEAR(cdf[128], 0.5, 1e-7);
    CHECK_NEAR(cdf[255], 1.0, 1e-7);
    CHECK_NEAR(equalized_luminance(0.0f, cdf), 0.5, 1e-7);
    CHECK_NEAR(equalized_luminance(1.0f, cdf), 1.0, 1e-7);
    CHECK(luminance_cdf({})[0] == 0.0f);
}

TEST_CASE(equalize_two_tone_image_maps_black_to_midgrey) {
    std::vector<Vec3> image(8 * 2);
    for (int y = 0; y < 2; ++y) {
        for (int x = 0; x < 8; ++x) {
            const f32 shade = x < 4 ? 0.0f : 1.0f;
            image[static_cast<usize>(y * 8 + x)] = Vec3{shade, shade, shade};
        }
    }
    apply_equalize(image, 8, 2);
    // Black side: CDF height 0.5 as neutral grey; white side stays white.
    check_near_vec(pixel_at(image, 8, 0, 0), Vec3{0.5f, 0.5f, 0.5f}, 1e-7f);
    check_near_vec(pixel_at(image, 8, 7, 0), Vec3{1, 1, 1}, 1e-7f);
}

TEST_CASE(equalize_full_ramp_is_near_identity) {
    // 256 distinct greys: CDF at bin b is (b+1)/256, mapped luminance
    // lands within one bin of the source.
    std::vector<Vec3> image(256);
    for (int i = 0; i < 256; ++i) {
        const f32 v = static_cast<f32>(i) / 255.0f;
        image[static_cast<usize>(i)] = Vec3{v, v, v};
    }
    apply_equalize(image, 256, 1);
    for (int i = 0; i < 256; ++i) {
        CHECK_NEAR(image[static_cast<usize>(i)].x, static_cast<f32>(i) / 255.0f, 0.02);
    }
}

TEST_CASE(equalize_dark_skewed_image_gains_contrast) {
    // Fifteen pixels at 0.1 and one at 0.9: the dark mass maps up to the
    // CDF height at its bin (15/16), brightening dramatically.
    std::vector<Vec3> image(16, Vec3{0.1f, 0.1f, 0.1f});
    image[15] = Vec3{0.9f, 0.9f, 0.9f};
    apply_equalize(image, 16, 1);
    CHECK(image[0].x > 0.8f);
    // The brightest pixel sits at CDF 1.0, so it maps to full white.
    CHECK_NEAR(image[15].x, 1.0, 1e-6);

    // Hue preserved: a pure red pixel keeps its channel ratios when scaled.
    std::vector<Vec3> tinted{Vec3{0.5f, 0.25f, 0.0f}, Vec3{0.05f, 0.05f, 0.05f}};
    apply_equalize(tinted, 2, 1);
    CHECK_NEAR(tinted[0].x / tinted[0].y, 2.0, 1e-5);
}

TEST_CASE(equalize_guards) {
    std::vector<Vec3> guarded{Vec3{0.5f, 0.5f, 0.5f}};
    apply_equalize(guarded, 4, 4);
    check_near_vec(guarded[0], Vec3{0.5f, 0.5f, 0.5f}, 1e-7f);
    // Constant image: the single occupied bin has CDF 1, so it maps to
    // white (documented degenerate behaviour of equalization).
    std::vector<Vec3> flat(4 * 4, Vec3{0.3f, 0.3f, 0.3f});
    apply_equalize(flat, 4, 4);
    check_near_vec(flat[0], Vec3{1, 1, 1}, 1e-6f);
}

} // namespace test_equalize

// ==== fisheye (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_fisheye {


namespace {

using namespace whale;
using namespace whale::fisheye;

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

} // namespace

TEST_CASE(fisheye_zero_coefficients_are_identity) {
    const int width = 21;
    const int height = 9;
    for (const int y : {0, 4, 8}) {
        for (const int x : {0, 5, 10, 20}) {
            const Vec2 pos = distort_position(width, height, static_cast<f32>(x), static_cast<f32>(y),
                                              0.0f, 0.0f);
            CHECK_NEAR(pos.x, static_cast<f32>(x), 1e-6);
            CHECK_NEAR(pos.y, static_cast<f32>(y), 1e-6);
        }
    }
    std::vector<Vec3> image(static_cast<usize>(width * height));
    for (usize i = 0; i < image.size(); ++i) {
        image[i] = Vec3{static_cast<f32>(i % 13) / 12.0f, 0.3f, 0.7f};
    }
    const std::vector<Vec3> before = image;
    apply_distortion(image, width, height, 0.0f, 0.0f);
    for (usize i = 0; i < image.size(); ++i) {
        check_near_vec(image[i], before[i], 1e-6f);
    }
}

TEST_CASE(fisheye_centre_is_fixed_and_scaling_is_radial) {
    const int width = 21;
    const int height = 21;
    // Centre (10,10) never moves, any coefficients.
    for (const f32 k1 : {-0.5f, 0.0f, 0.4f}) {
        const Vec2 center = distort_position(width, height, 10.0f, 10.0f, k1, 0.25f);
        CHECK_NEAR(center.x, 10.0, 1e-6);
        CHECK_NEAR(center.y, 10.0, 1e-6);
    }
    // Point (20,10): n = (1, 0), r2 = 1, k1 = 0.5, k2 = 0 -> scale 1.5,
    // sample x = 10 + 10 * 1.5 = 25 (outside; the sampler clamps).
    const Vec2 edge = distort_position(width, height, 20.0f, 10.0f, 0.5f, 0.0f);
    CHECK_NEAR(edge.x, 25.0, 1e-5);
    CHECK_NEAR(edge.y, 10.0, 1e-6);
    // Barrel (negative k1) pulls samples inward.
    const Vec2 barrel = distort_position(width, height, 20.0f, 10.0f, -0.3f, 0.0f);
    CHECK_NEAR(barrel.x, 17.0, 1e-5);
    // k2 contributes at r2^2: scale = 1 + 0.25 at the edge midpoint.
    const Vec2 quartic = distort_position(width, height, 20.0f, 10.0f, 0.0f, 0.25f);
    CHECK_NEAR(quartic.x, 22.5, 1e-5);
}

TEST_CASE(fisheye_barrel_magnifies_the_centre) {
    // Horizontal ramp R = x/(w-1). Barrel distortion (k1 < 0) samples
    // inward, so off-centre pixels read values shifted toward centre:
    // on the right side R drops below the source ramp.
    const int width = 21;
    const int height = 5;
    std::vector<Vec3> image(static_cast<usize>(width * height));
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            image[static_cast<usize>(y * width + x)] =
                Vec3{static_cast<f32>(x) / 20.0f, 0.5f, 0.5f};
        }
    }
    apply_distortion(image, width, height, -0.4f, 0.0f);
    const Vec3 right = image[static_cast<usize>(2 * width + 18)];
    CHECK(right.x < 18.0f / 20.0f);
    CHECK(right.x > 0.5f);
    // Pincushion does the opposite.
    std::vector<Vec3> pinched(static_cast<usize>(width * height));
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            pinched[static_cast<usize>(y * width + x)] = Vec3{static_cast<f32>(x) / 20.0f, 0.5f, 0.5f};
        }
    }
    apply_distortion(pinched, width, height, 0.4f, 0.0f);
    CHECK(pinched[static_cast<usize>(2 * width + 15)].x > 15.0f / 20.0f);
}

TEST_CASE(fisheye_constant_image_and_guards) {
    std::vector<Vec3> flat(7 * 7, Vec3{0.2f, 0.4f, 0.9f});
    apply_distortion(flat, 7, 7, -0.6f, 0.3f);
    for (const Vec3& pixel : flat) {
        check_near_vec(pixel, Vec3{0.2f, 0.4f, 0.9f}, 1e-7f);
    }
    std::vector<Vec3> guarded{Vec3{0.5f, 0.5f, 0.5f}};
    apply_distortion(guarded, 4, 4, 0.5f, 0.0f);
    check_near_vec(guarded[0], Vec3{0.5f, 0.5f, 0.5f}, 1e-7f);
    // Non-finite coefficients read as zero (identity).
    const Vec2 pos = distort_position(11, 11, 8.0f, 5.0f,
                                      std::numeric_limits<f32>::quiet_NaN(), 0.0f);
    CHECK_NEAR(pos.x, 8.0, 1e-6);
    CHECK(std::isfinite(distort_position(0, 0, 0.0f, 0.0f, 1.0f, 1.0f).x));
}

} // namespace test_fisheye

// ==== flare (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_flare {


namespace {

using namespace whale;
using namespace whale::flare;

} // namespace

TEST_CASE(flare_gaussian_basics) {
    CHECK_NEAR(gaussian(0.0f, 2.0f), 1.0, 1e-7);
    CHECK_NEAR(gaussian(2.0f, 2.0f), std::exp(-0.5f), 1e-7);
    CHECK_NEAR(gaussian(6.0f, 2.0f), std::exp(-4.5f), 1e-7);
    CHECK_NEAR(gaussian(1.0f, 0.0f), 0.0, 1e-7);
    CHECK_NEAR(gaussian(1.0f, -3.0f), 0.0, 1e-7);
}

TEST_CASE(flare_ghost_positions_mirror_through_centre) {
    const Vec2 source{0.75f, 0.5f};
    // First ghost with step 1 mirrors through the centre: (0.25, 0.5).
    const Vec2 first = ghost_position(source, 1.0f, 0);
    CHECK_NEAR(first.x, 0.25, 1e-7);
    CHECK_NEAR(first.y, 0.5, 1e-7);
    // Centre source ghosts sit on the centre.
    const Vec2 centered = ghost_position(Vec2{0.5f, 0.5f}, 1.3f, 2);
    CHECK_NEAR(centered.x, 0.5, 1e-7);
    CHECK_NEAR(centered.y, 0.5, 1e-7);
    // Collinearity: ghost lies on the source-centre line. Source (0.8,0.6),
    // step 1.5 -> centre + (centre-source)*1.5 = (0.05, 0.35).
    const Vec2 third = ghost_position(Vec2{0.8f, 0.6f}, 1.5f, 0);
    CHECK_NEAR(third.x, 0.05, 1e-7);
    CHECK_NEAR(third.y, 0.35, 1e-7);
    // Second ghost with step 2 lands at centre + (centre-source)*4.
    const Vec2 second = ghost_position(source, 2.0f, 1);
    CHECK_NEAR(second.x, -0.5, 1e-7);
    // Negative index clamps to the first ghost.
    const Vec2 clamped = ghost_position(source, 1.0f, -5);
    CHECK_NEAR(clamped.x, first.x, 1e-7);
}

TEST_CASE(flare_halo_and_ghosts_appear_over_black) {
    const int width = 15;
    const int height = 9;
    std::vector<Vec3> image(static_cast<usize>(width * height), Vec3{0, 0, 0});
    const Vec3 tint{1.0f, 0.9f, 0.7f};
    // Source at uv (0.75, 0.5) -> pixel x = 11.25, mirror ghost at x = 3.75.
    apply_flare(image, width, height, Vec2{0.75f, 0.5f}, 1.0f, tint, 2.0f, 0.5f, 1.0f, 1);

    const Vec3& at_source = image[static_cast<usize>(4 * width + 11)];
    const Vec3& at_ghost = image[static_cast<usize>(4 * width + 3)];
    const Vec3& far_away = image[static_cast<usize>(0)];
    CHECK(at_source.x > 0.8f);
    // Ghost: 0.5 strength * 0.6 decay * gaussian(~0.25px) ~ 0.3.
    CHECK(at_ghost.x > 0.2f && at_ghost.x < 0.45f);
    CHECK(at_ghost.x < at_source.x);
    CHECK_NEAR(far_away.x, 0.0, 1e-3);
    // Tint ratios ride along in the halo.
    CHECK_NEAR(at_source.y / at_source.x, 0.9, 1e-5);
}

TEST_CASE(flare_zero_intensity_and_guards) {
    std::vector<Vec3> image(4 * 4, Vec3{0.25f, 0.25f, 0.25f});
    apply_flare(image, 4, 4, Vec2{0.5f, 0.5f}, 0.0f, Vec3{1, 1, 1}, 2.0f, 0.5f, 1.0f, 2);
    for (const Vec3& pixel : image) {
        CHECK_NEAR(pixel.x, 0.25, 1e-7);
    }
    // Size mismatch leaves the buffer alone.
    apply_flare(image, 8, 8, Vec2{0.5f, 0.5f}, 1.0f, Vec3{1, 1, 1}, 2.0f, 0.5f, 1.0f, 2);
    for (const Vec3& pixel : image) {
        CHECK_NEAR(pixel.x, 0.25, 1e-7);
    }
    // flare_at on an empty frame is black, never NaN.
    const Vec3 empty = flare_at(0, 0, 0, 0, Vec2{0.5f, 0.5f}, 1.0f, Vec3{1, 1, 1}, 2.0f, 0.5f, 1.0f, 1);
    CHECK_NEAR(empty.x, 0.0, 1e-7);
}

} // namespace test_flare

// ==== fringe (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_fringe {


namespace {

using namespace whale;
using namespace whale::fringe;

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

} // namespace

TEST_CASE(fringe_zero_amount_is_identity) {
    std::vector<Vec3> image(5 * 4);
    for (usize i = 0; i < image.size(); ++i) {
        image[i] = Vec3{static_cast<f32>(i) / 20.0f, 0.25f, 1.0f - static_cast<f32>(i) / 40.0f};
    }
    const std::vector<Vec3> before = image;
    apply_chromatic_aberration(image, 5, 4, 0.0f);
    for (usize i = 0; i < image.size(); ++i) {
        check_near_vec(image[i], before[i], 1e-7f);
    }
    // Non-finite amount also reads as identity.
    apply_chromatic_aberration(image, 5, 4, std::numeric_limits<f32>::quiet_NaN());
    for (usize i = 0; i < image.size(); ++i) {
        check_near_vec(image[i], before[i], 1e-7f);
    }
}

TEST_CASE(fringe_channels_split_radially) {
    // R grows with x, B falls with x; on the right side red must sample
    // further right (brighter) and blue further left (brighter too, since
    // blue decreases with x), while green stays true.
    const int width = 21;
    const int height = 5;
    std::vector<Vec3> image(static_cast<usize>(width * height));
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const f32 fx = static_cast<f32>(x) / static_cast<f32>(width - 1);
            image[static_cast<usize>(y * width + x)] = Vec3{fx, 0.5f, 1.0f - fx};
        }
    }
    apply_chromatic_aberration(image, width, height, 0.05f);
    const Vec3 right = image[static_cast<usize>(2 * width + 18)];
    CHECK(right.x > 18.0f / 20.0f);
    CHECK(right.z > 1.0f - 18.0f / 20.0f);
    CHECK_NEAR(right.y, 0.5, 1e-7);

    // On the left side the split mirrors: red samples further left (darker).
    const Vec3 left = image[static_cast<usize>(2 * width + 2)];
    CHECK(left.x < 2.0f / 20.0f + 1e-7f);
    CHECK(left.z < 1.0f - 2.0f / 20.0f);

    // The centre column never moves.
    check_near_vec(image[static_cast<usize>(2 * width + 10)], Vec3{0.5f, 0.5f, 0.5f}, 1e-7f);
}

TEST_CASE(fringe_grows_with_distance_from_centre) {
    const int width = 41;
    const int height = 3;
    std::vector<Vec3> image(static_cast<usize>(width * height));
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const f32 fx = static_cast<f32>(x) / static_cast<f32>(width - 1);
            image[static_cast<usize>(y * width + x)] = Vec3{fx, fx, fx};
        }
    }
    const f32 amount = 0.05f;
    // At x=30 (10 px right of centre 20) red samples at 30 + 10*0.05 = 30.5.
    const Vec3 at30 = chromatic_sample(image, width, height, 30.0f, 1.0f, amount);
    CHECK_NEAR(at30.x, 30.5f / 40.0f, 1e-6);
    CHECK_NEAR(at30.y, 30.0f / 40.0f, 1e-7);
    CHECK_NEAR(at30.z, 29.5f / 40.0f, 1e-6);
    // At x=40 (20 px out) the shift doubles.
    const Vec3 at40 = chromatic_sample(image, width, height, 40.0f, 1.0f, amount);
    CHECK_NEAR(at40.x, 1.0, 1e-6); // clamped at the edge texel
    CHECK_NEAR(at40.z, 39.0f / 40.0f, 1e-6);
}

TEST_CASE(fringe_guards_and_constant_image) {
    std::vector<Vec3> flat(4 * 3, Vec3{0.3f, 0.6f, 0.9f});
    apply_chromatic_aberration(flat, 4, 3, 0.2f);
    for (const Vec3& pixel : flat) {
        check_near_vec(pixel, Vec3{0.3f, 0.6f, 0.9f}, 1e-7f);
    }
    std::vector<Vec3> guarded{Vec3{0.5f, 0.5f, 0.5f}};
    apply_chromatic_aberration(guarded, 8, 8, 0.1f);
    check_near_vec(guarded[0], Vec3{0.5f, 0.5f, 0.5f}, 1e-7f);
    check_near_vec(chromatic_sample({}, 0, 0, 0.0f, 0.0f, 0.1f), Vec3{0, 0, 0}, 1e-7f);
}

} // namespace test_fringe

// ==== glitch (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_glitch {


namespace {

using namespace whale;
using namespace whale::glitch;

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

const Vec3& pixel_at(const std::vector<Vec3>& image, int width, int x, int y) {
    return image[static_cast<usize>(y * width + x)];
}

} // namespace

TEST_CASE(glitch_zero_intensity_is_identity) {
    std::vector<Vec3> image(6 * 4);
    for (usize i = 0; i < image.size(); ++i) {
        image[i] = Vec3{static_cast<f32>(i % 5) / 4.0f, 0.3f, 0.8f};
    }
    const std::vector<Vec3> before = image;
    apply_glitch(image, 6, 4, 0.0f, 2, 99u, 0.0f);
    for (usize i = 0; i < image.size(); ++i) {
        check_near_vec(image[i], before[i], 1e-7f);
    }
    CHECK_NEAR(band_offset(3, 0.0f, 7u), 0.0, 0.0);
    CHECK_NEAR(band_offset(3, -5.0f, 7u), 0.0, 0.0);
}

TEST_CASE(glitch_offsets_are_bounded_and_seed_dependent) {
    for (int band = 0; band < 64; ++band) {
        const f32 offset = band_offset(band, 6.0f, 42u);
        CHECK(offset >= -6.0f && offset <= 6.0f);
        CHECK_NEAR(offset, band_offset(band, 6.0f, 42u), 0.0);
    }
    bool differs = false;
    for (int band = 0; band < 16; ++band) {
        if (band_offset(band, 6.0f, 1u) != band_offset(band, 6.0f, 2u)) {
            differs = true;
        }
    }
    CHECK(differs);
    // Some bands shift meaningfully at intensity 6.
    bool any_large = false;
    for (int band = 0; band < 16; ++band) {
        if (std::abs(band_offset(band, 6.0f, 42u)) > 2.0f) {
            any_large = true;
        }
    }
    CHECK(any_large);
}

TEST_CASE(glitch_impulse_moves_with_its_band) {
    // 16x6, band height 3: impulse in band 1 (rows 3..5) at (10, 4).
    const int width = 16;
    const int height = 6;
    std::vector<Vec3> image(static_cast<usize>(width * height), Vec3{0, 0, 0});
    image[static_cast<usize>(4 * width + 10)] = Vec3{1, 1, 1};
    const f32 offset = band_offset(1, 6.0f, 7u);
    REQUIRE(std::abs(offset) > 0.25f); // this seed/band actually shifts

    apply_glitch(image, width, height, 6.0f, 3, 7u, 0.0f);
    // The impulse now sits near x = 10 - offset (sampling x + offset).
    const int expected_x = static_cast<int>(std::lround(10.0f - offset));
    CHECK(pixel_at(image, width, expected_x, 4).x > 0.3f);
    // Other bands (no impulse) stay black everywhere.
    for (int x = 0; x < width; ++x) {
        CHECK_NEAR(pixel_at(image, width, x, 0).x, 0.0, 1e-7);
    }
    // Rows in the same band share the shift: row 3 samples the impulse's
    // column neighbourhood only via the impulse row itself (bilinear in y
    // reaches row 4 from row 3's samples? No: sampling keeps y, so row 3
    // reads source row 3, which is black).
    CHECK_NEAR(pixel_at(image, width, expected_x, 3).x, 0.0, 1e-7);
}

TEST_CASE(glitch_dropout_blacks_out_bands) {
    CHECK(!band_dropped(0, 1u, 0.0f));
    CHECK(band_dropped(0, 1u, 1.0f));
    CHECK(!band_dropped(999, 5u, 0.0f));

    std::vector<Vec3> image(8 * 4, Vec3{0.8f, 0.8f, 0.8f});
    apply_glitch(image, 8, 4, 0.0f, 2, 3u, 1.0f);
    for (const Vec3& pixel : image) {
        check_near_vec(pixel, Vec3{0, 0, 0}, 1e-7f);
    }
    // Partial dropout: dropped bands are black, kept bands keep the tone
    // (zero intensity means kept bands pass through unchanged).
    std::vector<Vec3> partial(8 * 8, Vec3{0.6f, 0.6f, 0.6f});
    apply_glitch(partial, 8, 8, 0.0f, 2, 11u, 0.3f);
    bool saw_black_band = false;
    bool saw_kept_band = false;
    for (int band = 0; band < 4; ++band) {
        const Vec3& row_start = pixel_at(partial, 8, 0, band * 2);
        if (band_dropped(band, 11u, 0.3f)) {
            saw_black_band = true;
            check_near_vec(row_start, Vec3{0, 0, 0}, 1e-7f);
        } else {
            saw_kept_band = true;
            check_near_vec(row_start, Vec3{0.6f, 0.6f, 0.6f}, 1e-7f);
        }
    }
    (void)saw_black_band;
    (void)saw_kept_band;
}

TEST_CASE(glitch_constant_image_and_guards) {
    std::vector<Vec3> flat(7 * 5, Vec3{0.3f, 0.5f, 0.9f});
    apply_glitch(flat, 7, 5, 4.0f, 2, 17u, 0.0f);
    for (const Vec3& pixel : flat) {
        check_near_vec(pixel, Vec3{0.3f, 0.5f, 0.9f}, 1e-7f);
    }
    std::vector<Vec3> guarded{Vec3{0.5f, 0.5f, 0.5f}};
    apply_glitch(guarded, 4, 4, 3.0f, 2, 1u, 0.5f);
    check_near_vec(guarded[0], Vec3{0.5f, 0.5f, 0.5f}, 1e-7f);
}

} // namespace test_glitch

// ==== halftone (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_halftone {


namespace {

using namespace whale;
using namespace whale::halftone;

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

} // namespace

TEST_CASE(halftone_luminance_weights) {
    CHECK_NEAR(luminance(Vec3{0, 0, 0}), 0.0, 1e-7);
    CHECK_NEAR(luminance(Vec3{1, 1, 1}), 1.0, 1e-6);
    CHECK_NEAR(luminance(Vec3{1, 0, 0}), 0.2126, 1e-7);
    CHECK_NEAR(luminance(Vec3{0, 1, 0}), 0.7152, 1e-7);
    CHECK_NEAR(luminance(Vec3{0, 0, 1}), 0.0722, 1e-7);
    // HDR clamps rather than leaking past 1.
    CHECK_NEAR(luminance(Vec3{4, 4, 4}), 1.0, 1e-7);
}

TEST_CASE(halftone_white_is_blank_and_black_is_inked_at_centres) {
    for (const f32 cells : {1.0f, 4.0f, 9.0f}) {
        const Vec2 probes[] = {Vec2{0.0f, 0.0f}, Vec2{0.13f, 0.71f}, Vec2{0.5f, 0.5f}, Vec2{0.97f, 0.03f}};
        for (const Vec2& uv : probes) {
            CHECK_NEAR(dot_coverage(uv, 1.0f, cells, 0.4f), 0.0, 1e-7);
        }
    }
    // Cell centres at 4 cells across: (i + 0.5) / 4.
    CHECK_NEAR(dot_coverage(Vec2{0.125f, 0.125f}, 0.0f, 4.0f, 0.0f), 1.0, 1e-7);
    CHECK_NEAR(dot_coverage(Vec2{0.625f, 0.875f}, 0.0f, 4.0f, 0.0f), 1.0, 1e-7);
    // Darkness grows coverage monotonically at a fixed point.
    const Vec2 probe{0.2f, 0.3f};
    f32 previous = dot_coverage(probe, 1.0f, 6.0f, 0.2f);
    for (int step = 1; step <= 10; ++step) {
        const f32 value = dot_coverage(probe, 1.0f - static_cast<f32>(step) / 10.0f, 6.0f, 0.2f);
        CHECK(value >= previous - 1e-7f);
        CHECK(value >= 0.0f && value <= 1.0f);
        previous = value;
    }
}

TEST_CASE(halftone_midtones_and_rotation) {
    // Mid grey at a cell centre is fully inked; halfway to the border it is
    // part-way through the dot edge.
    CHECK_NEAR(dot_coverage(Vec2{0.125f, 0.125f}, 0.5f, 4.0f, 0.0f), 1.0, 1e-7);
    const f32 edge = dot_coverage(Vec2{0.125f + 0.125f, 0.125f}, 0.5f, 4.0f, 0.0f);
    CHECK(edge > 0.0f && edge < 1.0f);
    // Rotating the grid moves the pattern: somewhere in the image the
    // coverage at the same point changes materially.
    f32 best_difference = 0.0f;
    for (int gy = 0; gy < 20; ++gy) {
        for (int gx = 0; gx < 20; ++gx) {
            const Vec2 probe{static_cast<f32>(gx) / 20.0f + 0.013f, static_cast<f32>(gy) / 20.0f + 0.007f};
            const f32 difference = std::abs(dot_coverage(probe, 0.5f, 5.0f, 0.0f) -
                                            dot_coverage(probe, 0.5f, 5.0f, 0.78539816339f));
            best_difference = std::max(best_difference, difference);
        }
    }
    CHECK(best_difference > 0.05f);
    // Denser grids shrink the dots: the same probe sits relatively closer
    // to a neighbouring centre, so coverage at a fixed fractional offset
    // from a centre drops.
}

TEST_CASE(halftone_apply_prints_paper_and_ink) {
    const Vec3 ink{0.1f, 0.1f, 0.12f};
    const Vec3 paper{0.96f, 0.94f, 0.88f};

    // White image prints pure paper everywhere.
    std::vector<Vec3> white(8 * 8, Vec3{1, 1, 1});
    apply_halftone(white, 8, 8, ink, paper, 4.0f, 0.0f);
    for (const Vec3& pixel : white) {
        check_near_vec(pixel, paper, 1e-7f);
    }

    // Black image prints ink at dot-centre pixels.
    std::vector<Vec3> black(8 * 8, Vec3{0, 0, 0});
    const std::vector<Vec3> before = black;
    apply_halftone(black, 8, 8, ink, paper, 4.0f, 0.0f);
    check_near_vec(black[static_cast<usize>(1 * 8 + 1)], ink, 1e-6f);
    (void)before;
    // Every output stays between paper and ink per channel.
    for (const Vec3& pixel : black) {
        CHECK(pixel.x >= ink.x - 1e-7f && pixel.x <= paper.x + 1e-7f);
        CHECK(pixel.z >= ink.z - 1e-7f && pixel.z <= paper.z + 1e-7f);
    }

    // Guards: size mismatch and degenerate cells leave the buffer alone
    // (cell size clamps to 1 rather than refusing).
    std::vector<Vec3> guarded{Vec3{0.5f, 0.5f, 0.5f}};
    apply_halftone(guarded, 4, 4, ink, paper, 4.0f, 0.0f);
    check_near_vec(guarded[0], Vec3{0.5f, 0.5f, 0.5f}, 1e-7f);
    apply_halftone(guarded, 1, 1, ink, paper, 0.0f, 0.0f);
    CHECK(std::isfinite(guarded[0].x));
}

} // namespace test_halftone

// ==== hatch (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_hatch {


namespace {

using namespace whale;
using namespace whale::hatch;

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

} // namespace

TEST_CASE(hatch_white_is_blank_black_is_flooded) {
    const Vec2 probes[] = {Vec2{0.25f, 0.0f}, Vec2{0.5f, 0.5f}, Vec2{0.9f, 0.3f}};
    for (const Vec2& probe : probes) {
        CHECK_NEAR(hatch_coverage(probe, 1.0f), 0.0, 1e-7);
    }
    // On the seam (phase 0) black is fully inked.
    CHECK_NEAR(hatch_coverage(Vec2{0.0f, 0.0f}, 0.0f), 1.0, 1e-7);
    CHECK_NEAR(hatch_coverage(Vec2{0.05f, 0.05f}, 0.0f), 1.0, 1e-7);
    // Far corner of the cell (phase .5) at full black: width .9 covers it
    // via both seams (distance to nearest seam is .5 < .9).
    CHECK_NEAR(hatch_coverage(Vec2{0.25f, 0.25f}, 0.0f), 1.0, 1e-6);
}

TEST_CASE(hatch_midtones_and_soft_edges) {
    // lum 0.5 -> darkness .5 -> line width .45 around phase 0, soft edge
    // reaching 0.6: at the cell midpoint (dist .5) coverage is the
    // smoothstep value at t = (0.6-0.5)/0.3 = 1/3, i.e. 7/27.
    CHECK_NEAR(hatch_coverage(Vec2{0.1f, 0.0f}, 0.5f), 1.0, 1e-7);
    CHECK_NEAR(hatch_coverage(Vec2{0.5f, 0.0f}, 0.5f), 7.0f / 27.0f, 1e-6);
    CHECK_NEAR(hatch_coverage(Vec2{0.5f, 0.0f}, 0.5f, 0.0f), 0.0, 1e-7);
    // Softness widens the transition: at the nominal edge, coverage is
    // partial with soft > 0 and a hard step with softness 0.
    const f32 hard = hatch_coverage(Vec2{0.44f, 0.0f}, 0.5f, 0.0f);
    const f32 soft = hatch_coverage(Vec2{0.44f, 0.0f}, 0.5f, 0.3f);
    CHECK(hard == 1.0f);
    CHECK(soft > 0.0f && soft < 1.0f);
    // Coverage grows monotonically as luminance falls.
    f32 previous = hatch_coverage(Vec2{0.3f, 0.1f}, 1.0f);
    for (int step = 1; step <= 10; ++step) {
        const f32 value = hatch_coverage(Vec2{0.3f, 0.1f}, 1.0f - static_cast<f32>(step) / 10.0f);
        CHECK(value >= previous - 1e-7f);
        previous = value;
    }
}

TEST_CASE(hatch_crosshatch_second_set_only_in_dark_tones) {
    // Light grey: second set has no darkness budget, cross == single.
    const Vec2 probe{0.3f, 0.05f};
    CHECK_NEAR(crosshatch_coverage(probe, 0.9f), hatch_coverage(probe, 0.9f), 1e-7);
    // Somewhere in a dark tone the second direction adds coverage the
    // first set lacks.
    bool found = false;
    for (f32 u = 0.0f; u < 1.0f; u += 0.05f) {
        for (f32 v = 0.0f; v < 1.0f; v += 0.05f) {
            if (crosshatch_coverage(Vec2{u, v}, 0.5f) > hatch_coverage(Vec2{u, v}, 0.5f) + 0.05f) {
                found = true;
            }
        }
    }
    CHECK(found);
    // Cross coverage never below single coverage, never above 1.
    for (f32 lum = 0.0f; lum <= 1.0f; lum += 0.1f) {
        const f32 cross = crosshatch_coverage(probe, lum);
        CHECK(cross >= hatch_coverage(probe, lum) - 1e-7f);
        CHECK(cross >= 0.0f && cross <= 1.0f);
    }
}

TEST_CASE(hatch_apply_darkens_stripes_only) {
    const int width = 16;
    const int height = 16;
    // Flat mid-grey: unhatched pixels keep their tone, hatched pixels are
    // pulled toward ink at the same luminance (darker).
    std::vector<Vec3> image(static_cast<usize>(width * height), Vec3{0.5f, 0.5f, 0.5f});
    const Vec3 ink{0.1f, 0.1f, 0.12f};
    // Hard edges (softness 0) leave true gaps between lines.
    apply_hatch(image, width, height, ink, 4.0f, 0.0f, false, 0.0f);
    bool saw_unchanged = false;
    bool saw_darkened = false;
    for (const Vec3& pixel : image) {
        if (pixel.x > 0.49f) {
            saw_unchanged = true;
        }
        if (pixel.x < 0.3f) {
            saw_darkened = true;
        }
    }
    CHECK(saw_unchanged);
    CHECK(saw_darkened);

    // White image is untouched by hatching at any pitch.
    std::vector<Vec3> white(static_cast<usize>(width * height), Vec3{1, 1, 1});
    apply_hatch(white, width, height, ink, 3.0f, 0.7f, true);
    for (const Vec3& pixel : white) {
        check_near_vec(pixel, Vec3{1, 1, 1}, 1e-7f);
    }

    // Guards: mismatch untouched.
    std::vector<Vec3> guarded{Vec3{0.5f, 0.5f, 0.5f}};
    apply_hatch(guarded, 4, 4, ink, 4.0f, 0.0f, true);
    check_near_vec(guarded[0], Vec3{0.5f, 0.5f, 0.5f}, 1e-7f);
}

} // namespace test_hatch

// ==== kaleido (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_kaleido {


namespace {

using namespace whale;
using namespace whale::kaleido;

constexpr f32 kPi = 3.14159265358979323846f;

void check_near_vec2(const Vec2& actual, f32 expected_x, f32 expected_y, f32 epsilon) {
    CHECK_NEAR(actual.x, expected_x, epsilon);
    CHECK_NEAR(actual.y, expected_y, epsilon);
}

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

const Vec3& pixel_at(const std::vector<Vec3>& image, int width, int x, int y) {
    return image[static_cast<usize>(y * width + x)];
}

f32 normalized_angle(Vec2 offset) {
    f32 angle = std::atan2(offset.y, offset.x);
    if (angle < 0.0f) {
        angle += 2.0f * kPi;
    }
    return angle;
}

} // namespace

TEST_CASE(kaleido_single_sector_is_identity) {
    const Vec2 center{10.0f, 10.0f};
    const Vec2 points[] = {Vec2{15.0f, 12.0f}, Vec2{3.0f, 18.0f}, Vec2{10.0f, 4.0f}, Vec2{19.0f, 10.0f}};
    for (const Vec2& point : points) {
        check_near_vec2(fold_position(point, center, 1, 0.0f), point.x, point.y, 1e-5f);
        check_near_vec2(fold_position(point, center, 0, 0.7f), point.x, point.y, 1e-5f);
        check_near_vec2(fold_position(point, center, -3, 0.0f), point.x, point.y, 1e-5f);
    }
    // Centre is fixed under any sector count.
    check_near_vec2(fold_position(center, center, 8, 0.3f), 10.0f, 10.0f, 1e-7f);
}

TEST_CASE(kaleido_fold_lands_in_first_sector_at_same_radius) {
    const Vec2 center{10.0f, 10.0f};
    const int sectors = 6;
    const f32 rotation = 0.4f;
    const f32 sector_angle = 2.0f * kPi / static_cast<f32>(sectors);
    for (int gy = 0; gy < 21; gy += 3) {
        for (int gx = 0; gx < 21; gx += 3) {
            const Vec2 point{static_cast<f32>(gx), static_cast<f32>(gy)};
            const Vec2 folded = fold_position(point, center, sectors, rotation);
            const Vec2 offset{folded.x - center.x, folded.y - center.y};
            const Vec2 original{point.x - center.x, point.y - center.y};
            CHECK_NEAR(length(offset), length(original), 1e-4);
            if (length(offset) > 1e-6f) {
                f32 relative = normalized_angle(offset) - rotation;
                while (relative < 0.0f) {
                    relative += 2.0f * kPi;
                }
                while (relative >= 2.0f * kPi) {
                    relative -= 2.0f * kPi;
                }
                CHECK(relative >= -1e-4f && relative <= sector_angle + 1e-4f);
            }
        }
    }
}

TEST_CASE(kaleido_known_mirror_case) {
    // 4 sectors, no rotation: a point at 100 degrees folds across the
    // 90-degree seam to 80 degrees at the same radius.
    const Vec2 center{0.0f, 0.0f};
    const f32 angle = 100.0f * kPi / 180.0f;
    const Vec2 point{10.0f * std::cos(angle), 10.0f * std::sin(angle)};
    const Vec2 folded = fold_position(point, center, 4, 0.0f);
    const f32 expected_angle = 80.0f * kPi / 180.0f;
    check_near_vec2(folded, 10.0f * std::cos(expected_angle), 10.0f * std::sin(expected_angle), 1e-5f);
    // Points on seams stay put.
    check_near_vec2(fold_position(Vec2{5.0f, 0.0f}, center, 4, 0.0f), 5.0f, 0.0f, 1e-6f);
    check_near_vec2(fold_position(Vec2{0.0f, 5.0f}, center, 4, 0.0f), 0.0f, 5.0f, 1e-6f);
    // Image-centre overload agrees.
    const Vec2 via_image = fold_position(21, 21, 16.0f, 10.0f, 4, 0.0f);
    const Vec2 direct = fold_position(Vec2{16.0f, 10.0f}, Vec2{10.0f, 10.0f}, 4, 0.0f);
    check_near_vec2(via_image, direct.x, direct.y, 1e-7f);
}

TEST_CASE(kaleido_image_output_is_mirror_symmetric) {
    // 21x21 with sectors=4: pixel (15,7) and (15,13) are mirror partners
    // across the horizontal axis; folding reads the same source texel for
    // both, so outputs must match.
    std::vector<Vec3> image(21 * 21);
    for (usize i = 0; i < image.size(); ++i) {
        image[i] = Vec3{static_cast<f32>((i * 37) % 13) / 12.0f, static_cast<f32>((i * 11) % 7) / 6.0f,
                        0.4f};
    }
    apply_kaleidoscope(image, 21, 21, 4, 0.0f);
    check_near_vec(pixel_at(image, 21, 15, 7), pixel_at(image, 21, 15, 13), 1e-6f);
    // Centre pixel is its own source.
    // (Source centre value is deterministic from the pattern; just check
    // finiteness and radius-0 behaviour through the sample API.)
    const std::vector<Vec3> centered{Vec3{0.3f, 0.6f, 0.9f}};
    check_near_vec(kaleidoscope_sample(centered, 1, 1, 0.0f, 0.0f, 8, 0.5f), centered[0], 1e-7f);
}

TEST_CASE(kaleido_guards) {
    std::vector<Vec3> guarded{Vec3{0.5f, 0.5f, 0.5f}};
    apply_kaleidoscope(guarded, 4, 4, 6, 0.0f);
    check_near_vec(guarded[0], Vec3{0.5f, 0.5f, 0.5f}, 1e-7f);
    check_near_vec(kaleidoscope_sample({}, 0, 0, 0.0f, 0.0f, 4, 0.0f), Vec3{0, 0, 0}, 1e-7f);
    // Single sector on an image is the identity.
    std::vector<Vec3> image{Vec3{0.1f, 0.2f, 0.3f}, Vec3{0.9f, 0.8f, 0.7f}};
    const std::vector<Vec3> before = image;
    apply_kaleidoscope(image, 2, 1, 1, 0.0f);
    check_near_vec(image[0], before[0], 1e-7f);
    check_near_vec(image[1], before[1], 1e-7f);
}

} // namespace test_kaleido

// ==== lustre (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_lustre {


namespace {

using namespace whale;
using namespace whale::lustre;

constexpr f32 kPi = 3.14159265358979323846f;

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

} // namespace

TEST_CASE(lustre_lambert_is_albedo_over_pi) {
    check_near_vec(lambert(Vec3{0.5f, 0.25f, 1.0f}), Vec3{0.5f / kPi, 0.25f / kPi, 1.0f / kPi}, 1e-7f);
}

TEST_CASE(lustre_burley_matches_lambert_at_normal_incidence) {
    const Vec3 albedo{0.8f, 0.4f, 0.2f};
    for (const f32 roughness : {0.0f, 0.3f, 0.7f, 1.0f}) {
        check_near_vec(burley(albedo, roughness, 1.0f, 1.0f, 1.0f), lambert(albedo), 1e-7f);
    }
}

TEST_CASE(lustre_burley_grazing_lift_matches_the_formula) {
    const Vec3 albedo{1.0f, 1.0f, 1.0f};
    // roughness 1, HdotV 1: fd90 = 0.5 + 2 = 2.5; NdotL = NdotV = 0.1.
    const f32 fd90 = 2.5f;
    const f32 pow5 = 0.59049f; // (1 - 0.1)^5
    const f32 factor = 1.0f + (fd90 - 1.0f) * pow5;
    const Vec3 expected{factor * factor / kPi, factor * factor / kPi, factor * factor / kPi};
    const Vec3 actual = burley(albedo, 1.0f, 0.1f, 0.1f, 1.0f);
    check_near_vec(actual, expected, 1e-6f);
    // And it is well above the Lambert value at the same angles.
    CHECK(actual.x > 3.0f * lambert(albedo).x);

    // Roughness 0 at mid angles: fd90 = 0.5 pulls slightly below Lambert.
    const f32 smooth_factor = 1.0f - 0.5f * 0.03125f; // (1 - 0.5)^5 = 1/32
    check_near_vec(burley(albedo, 0.0f, 0.5f, 0.5f, 0.5f),
                   Vec3{smooth_factor * smooth_factor / kPi, smooth_factor * smooth_factor / kPi,
                        smooth_factor * smooth_factor / kPi},
                   1e-6f);
}

TEST_CASE(lustre_burley_sanitizes_inputs) {
    const Vec3 albedo{0.5f, 0.5f, 0.5f};
    // NaN/negative/huge inputs still produce finite output.
    const Vec3 wild = burley(albedo, std::numeric_limits<f32>::quiet_NaN(),
                             std::numeric_limits<f32>::infinity(), -3.0f, 99.0f);
    CHECK(std::isfinite(wild.x) && std::isfinite(wild.y) && std::isfinite(wild.z));
    // Roughness clamps: 5 behaves as 1, -1 as 0.
    check_near_vec(burley(albedo, 5.0f, 0.3f, 0.3f, 0.8f), burley(albedo, 1.0f, 0.3f, 0.3f, 0.8f),
                   1e-7f);
    check_near_vec(burley(albedo, -1.0f, 0.3f, 0.3f, 0.8f), burley(albedo, 0.0f, 0.3f, 0.3f, 0.8f),
                   1e-7f);
}

TEST_CASE(lustre_oren_nayar_sigma_zero_is_lambert) {
    const Vec3 albedo{0.7f, 0.5f, 0.3f};
    const Vec3 normal{0, 1, 0};
    const Vec3 view = normalize(Vec3{0.4f, 1.0f, 0.2f});
    const Vec3 light = normalize(Vec3{-0.3f, 1.0f, 0.5f});
    check_near_vec(oren_nayar(albedo, 0.0f, normal, view, light), lambert(albedo), 1e-6f);
    // Unnormalized directions give the same answer.
    check_near_vec(oren_nayar(albedo, 0.0f, Vec3{0, 3, 0}, Vec3{0.8f, 2.0f, 0.4f}, Vec3{-3.0f, 10.0f, 5.0f}),
                   lambert(albedo), 1e-6f);
}

TEST_CASE(lustre_oren_nayar_roughens_and_is_symmetric) {
    const Vec3 albedo{1.0f, 1.0f, 1.0f};
    const Vec3 normal{0, 1, 0};
    // View and light tilted 60 degrees from the normal, same side.
    const Vec3 view{std::sqrt(3.0f) / 2.0f, 0.5f, 0.0f};
    const Vec3 light = view;
    const Vec3 rough = oren_nayar(albedo, 1.2f, normal, view, light);
    const Vec3 smooth = oren_nayar(albedo, 0.1f, normal, view, light);
    CHECK(rough.x > lambert(albedo).x);
    CHECK(rough.x > smooth.x);

    // Swapping view and light changes nothing.
    const Vec3 other_view{0.2f, 1.0f, -0.4f};
    const Vec3 other_light{-0.5f, 0.8f, 0.6f};
    check_near_vec(oren_nayar(albedo, 0.9f, normal, other_view, other_light),
                   oren_nayar(albedo, 0.9f, normal, other_light, other_view), 1e-6f);

    // Light below the surface contributes nothing.
    check_near_vec(oren_nayar(albedo, 0.5f, normal, view, Vec3{0.0f, -1.0f, 0.0f}),
                   Vec3{0, 0, 0}, 1e-7f);
    // Degenerate direction is a clean zero, not NaN.
    const Vec3 degenerate = oren_nayar(albedo, 0.5f, normal, Vec3{0, 0, 0}, light);
    CHECK(std::isfinite(degenerate.x));
    CHECK_NEAR(degenerate.x, 0.0, 1e-7);
}

TEST_CASE(lustre_dispatch_matches_the_direct_models) {
    const Vec3 albedo{0.6f, 0.45f, 0.3f};
    const Vec3 normal{0, 1, 0};
    const Vec3 view = normalize(Vec3{0.3f, 1.0f, 0.1f});
    const Vec3 light = normalize(Vec3{-0.4f, 1.0f, 0.2f});

    check_near_vec(evaluate_diffuse(DiffuseModel::Lambert, albedo, 0.8f, normal, view, light),
                   lambert(albedo), 1e-7f);

    const Vec3 half = normalize(view + light);
    check_near_vec(evaluate_diffuse(DiffuseModel::Burley, albedo, 0.6f, normal, view, light),
                   burley(albedo, 0.6f, dot(normal, view), dot(normal, light), dot(half, view)), 1e-6f);

    check_near_vec(evaluate_diffuse(DiffuseModel::OrenNayar, albedo, 0.5f, normal, view, light),
                   oren_nayar(albedo, 0.5f * kPi * 0.5f, normal, view, light), 1e-6f);
}

TEST_CASE(lustre_outputs_stay_finite_and_nonnegative_on_a_grid) {
    const Vec3 albedo{0.9f, 0.8f, 0.7f};
    const Vec3 normal{0, 1, 0};
    for (int v_step = 0; v_step <= 10; ++v_step) {
        for (int l_step = 0; l_step <= 10; ++l_step) {
            const f32 ndv = static_cast<f32>(v_step) / 10.0f;
            const f32 ndl = static_cast<f32>(l_step) / 10.0f;
            for (const f32 roughness : {0.0f, 0.25f, 0.5f, 0.75f, 1.0f}) {
                const Vec3 b = burley(albedo, roughness, ndv, ndl, 0.8f);
                CHECK(std::isfinite(b.x) && std::isfinite(b.y) && std::isfinite(b.z));
                CHECK(b.x >= 0.0f && b.y >= 0.0f && b.z >= 0.0f);
            }
            // Directions with the requested cosines against +Y.
            const Vec3 view{std::sqrt(std::max(0.0f, 1.0f - ndv * ndv)), ndv, 0.0f};
            const Vec3 light{0.0f, ndl, std::sqrt(std::max(0.0f, 1.0f - ndl * ndl))};
            const Vec3 o = oren_nayar(albedo, 1.0f, normal, view, light);
            CHECK(std::isfinite(o.x) && std::isfinite(o.y) && std::isfinite(o.z));
            CHECK(o.x >= 0.0f && o.y >= 0.0f && o.z >= 0.0f);
        }
    }
}

} // namespace test_lustre

// ==== matcap (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_matcap {


namespace {

using namespace whale;
using namespace whale::matcap;

void check_uv_near(const Vec2& actual, f32 expected_x, f32 expected_y, f32 epsilon) {
    CHECK_NEAR(actual.x, expected_x, epsilon);
    CHECK_NEAR(actual.y, expected_y, epsilon);
}

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

} // namespace

TEST_CASE(matcap_sphere_uv_maps_the_view_normal) {
    check_uv_near(sphere_uv(Vec3{0, 0, 1}), 0.5f, 0.5f, 1e-7f);
    check_uv_near(sphere_uv(Vec3{1, 0, 0}), 1.0f, 0.5f, 1e-7f);
    check_uv_near(sphere_uv(Vec3{-1, 0, 0}), 0.0f, 0.5f, 1e-7f);
    check_uv_near(sphere_uv(Vec3{0, 1, 0}), 0.5f, 1.0f, 1e-7f);
    check_uv_near(sphere_uv(Vec3{0, -1, 0}), 0.5f, 0.0f, 1e-7f);
    // Unnormalized input and the degenerate zero vector.
    check_uv_near(sphere_uv(Vec3{4, 0, 0}), 1.0f, 0.5f, 1e-7f);
    check_uv_near(sphere_uv(Vec3{0, 0, 0}), 0.5f, 0.5f, 1e-7f);
    // The diagonal direction lands inside the disc on the diagonal.
    const Vec2 diagonal = sphere_uv(Vec3{1, 1, 1});
    const f32 offset = 0.5f / std::sqrt(3.0f);
    check_uv_near(diagonal, 0.5f + offset, 0.5f + offset, 1e-6f);
}

TEST_CASE(matcap_half_vector_uv_uses_the_tangent_frame) {
    const Vec3 tangent{1, 0, 0};
    const Vec3 bitangent{0, 1, 0};
    const Vec3 normal{0, 0, 1};
    // Head-on: half-vector along the normal -> disc centre.
    check_uv_near(half_vector_uv(normal, Vec3{0, 0, 1}, tangent, bitangent), 0.5f, 0.5f, 1e-7f);
    // View along +x: half-vector at 45 degrees between x and z -> x = 1/sqrt(2).
    const Vec2 uv = half_vector_uv(normal, Vec3{1, 0, 0}, tangent, bitangent);
    check_uv_near(uv, 0.5f + 0.5f / std::sqrt(2.0f), 0.5f, 1e-6f);
    // Degenerate tangents/view fall back to the centre.
    check_uv_near(half_vector_uv(normal, Vec3{0, 0, 1}, Vec3{0, 0, 0}, bitangent), 0.5f, 0.5f, 1e-7f);
    check_uv_near(half_vector_uv(normal, Vec3{0, 0, 0}, tangent, bitangent), 0.5f, 0.5f, 1e-7f);
    // Opposite view cancels the half-vector.
    check_uv_near(half_vector_uv(Vec3{0, 0, 1}, Vec3{0, 0, -1}, tangent, bitangent), 0.5f, 0.5f, 1e-7f);
}

TEST_CASE(matcap_reflection_uv_flips_about_the_normal) {
    check_uv_near(reflection_uv(Vec3{0, 0, 1}, Vec3{0, 0, 1}), 0.5f, 0.5f, 1e-7f);
    check_uv_near(reflection_uv(Vec3{0, 0, 1}, Vec3{1, 0, 0}), 0.0f, 0.5f, 1e-7f);
    check_uv_near(reflection_uv(Vec3{0, 0, 1}, Vec3{-1, 0, 0}), 1.0f, 0.5f, 1e-7f);
    check_uv_near(reflection_uv(Vec3{0, 0, 0}, Vec3{1, 0, 0}), 0.5f, 0.5f, 1e-7f);
}

TEST_CASE(matcap_bilinear_sampling_texel_centres_and_edges) {
    // 2x2: red green / blue white (row 0 is v=0).
    const Vec3 pixels[] = {Vec3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}, Vec3{1, 1, 1}};
    const Image image{pixels, 2, 2};
    // Texel centres sit at 0.25 / 0.75.
    check_near_vec(sample_bilinear(image, Vec2{0.25f, 0.25f}), pixels[0], 1e-7f);
    check_near_vec(sample_bilinear(image, Vec2{0.75f, 0.25f}), pixels[1], 1e-7f);
    check_near_vec(sample_bilinear(image, Vec2{0.25f, 0.75f}), pixels[2], 1e-7f);
    check_near_vec(sample_bilinear(image, Vec2{0.75f, 0.75f}), pixels[3], 1e-7f);
    // Centre is the average of all four.
    check_near_vec(sample_bilinear(image, Vec2{0.5f, 0.5f}), Vec3{0.5f, 0.5f, 0.5f}, 1e-7f);
    // Midpoint of the top row blends only red and green.
    check_near_vec(sample_bilinear(image, Vec2{0.5f, 0.25f}), Vec3{0.5f, 0.5f, 0.0f}, 1e-7f);
    // Outside [0,1] clamps to the edge texels.
    check_near_vec(sample_bilinear(image, Vec2{-3.0f, 99.0f}), pixels[2], 1e-7f);
    check_near_vec(sample_bilinear(image, Vec2{99.0f, -3.0f}), pixels[1], 1e-7f);
    // Empty image is black.
    check_near_vec(sample_bilinear(Image{}, Vec2{0.5f, 0.5f}), Vec3{0, 0, 0}, 1e-7f);
}

TEST_CASE(matcap_shade_matcap_tints_the_capture) {
    const Vec3 red[] = {Vec3{1.0f, 0.0f, 0.0f}};
    const Image capture{red, 1, 1};
    check_near_vec(shade_matcap(capture, Vec3{0, 0, 1}, Vec3{0.5f, 0.5f, 0.5f}),
                   Vec3{0.5f, 0.0f, 0.0f}, 1e-7f);
    // Every normal samples the single texel.
    check_near_vec(shade_matcap(capture, Vec3{1, 2, 3}, Vec3{1, 1, 1}), Vec3{1, 0, 0}, 1e-7f);
    // A larger capture: the centre normal reads the disc centre.
    const Vec3 ball[] = {Vec3{0, 0, 0}, Vec3{0, 0, 0}, Vec3{0, 0, 0}, Vec3{0, 0, 0}, Vec3{1, 1, 1},
                         Vec3{0, 0, 0}, Vec3{0, 0, 0}, Vec3{0, 0, 0}, Vec3{0, 0, 0}};
    const Image big{ball, 3, 3};
    check_near_vec(shade_matcap(big, Vec3{0, 0, 1}, Vec3{1, 1, 1}), Vec3{1, 1, 1}, 1e-7f);
}

} // namespace test_matcap

// ==== meander (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_meander {


namespace {

using namespace whale;
using namespace whale::meander;

void check_point_near(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

} // namespace

TEST_CASE(meander_straight_line_measures_exactly) {
    Meander path({Vec3{0, 0, 0}, Vec3{1, 0, 0}, Vec3{2, 0, 0}, Vec3{3, 0, 0}});
    REQUIRE(path.is_valid());
    CHECK(path.segment_count() == 3);
    CHECK_NEAR(path.length(), 3.0, 1e-4);
    check_point_near(path.point_at_parameter(0.0f), Vec3{0, 0, 0}, 1e-5f);
    check_point_near(path.point_at_parameter(0.5f), Vec3{1.5f, 0, 0}, 1e-5f);
    check_point_near(path.point_at_parameter(1.0f), Vec3{3, 0, 0}, 1e-5f);
    check_point_near(path.point_at_distance(1.5f), Vec3{1.5f, 0, 0}, 1e-4f);
    check_point_near(path.tangent_at_parameter(0.25f), Vec3{1, 0, 0}, 1e-4f);
    check_point_near(path.tangent_at_distance(2.75f), Vec3{1, 0, 0}, 1e-3f);
}

TEST_CASE(meander_two_points_is_a_single_span) {
    Meander path({Vec3{0, 0, 0}, Vec3{0, 3, 4}});
    REQUIRE(path.is_valid());
    CHECK(path.segment_count() == 1);
    CHECK_NEAR(path.length(), 5.0, 1e-4);
    check_point_near(path.point_at_distance(2.5f), Vec3{0, 1.5f, 2}, 1e-3f);
    check_point_near(path.tangent_at_distance(0.0f), Vec3{0, 0.6f, 0.8f}, 1e-3f);
}

TEST_CASE(meander_parameter_and_distance_disagree_on_uneven_spans) {
    // Spans of 1 then 2 along x: segment-count parameter halts at the
    // middle control point halfway through, arc distance does not.
    Meander path({Vec3{0, 0, 0}, Vec3{1, 0, 0}, Vec3{3, 0, 0}});
    REQUIRE(path.is_valid());
    CHECK_NEAR(path.length(), 3.0, 1e-4);
    check_point_near(path.point_at_parameter(0.5f), Vec3{1, 0, 0}, 1e-5f);
    check_point_near(path.point_at_distance(1.5f), Vec3{1.5f, 0, 0}, 1e-3f);
}

TEST_CASE(meander_curve_passes_through_every_control_point) {
    Meander path({Vec3{0, 0, 0}, Vec3{1, 2, 0}, Vec3{3, 2, 1}, Vec3{4, 0, 1}});
    REQUIRE(path.is_valid());
    check_point_near(path.point_at_parameter(0.0f), Vec3{0, 0, 0}, 1e-5f);
    check_point_near(path.point_at_parameter(1.0f / 3.0f), Vec3{1, 2, 0}, 1e-4f);
    check_point_near(path.point_at_parameter(2.0f / 3.0f), Vec3{3, 2, 1}, 1e-4f);
    check_point_near(path.point_at_parameter(1.0f), Vec3{4, 0, 1}, 1e-5f);
    // The smooth spans bow away from the chords, so the path is longer
    // than the control polygon's first-to-last distance.
    CHECK(path.length() > length(Vec3{4, 0, 1} - Vec3{0, 0, 0}));
}

TEST_CASE(meander_closed_loop_wraps_around) {
    Meander path({Vec3{0, 0, 0}, Vec3{1, 0, 0}, Vec3{1, 1, 0}, Vec3{0, 1, 0}}, true);
    REQUIRE(path.is_valid());
    CHECK(path.segment_count() == 4);
    check_point_near(path.point_at_parameter(0.0f), Vec3{0, 0, 0}, 1e-5f);
    check_point_near(path.point_at_parameter(1.0f), Vec3{0, 0, 0}, 1e-5f);
    check_point_near(path.point_at_distance(path.length()), Vec3{0, 0, 0}, 1e-4f);
    // Each side bows slightly outward (the averaged tangents pull the span
    // away from the chord), so the loop runs a little past the square's
    // 4-unit perimeter.
    CHECK(path.length() > 4.0f);
    CHECK(path.length() < 4.6f);
    // Leaving the first corner heads along +x.
    const Vec3 tangent = path.tangent_at_parameter(0.0f);
    CHECK(dot(tangent, Vec3{1, 0, 0}) > 0.7f);
}

TEST_CASE(meander_queries_clamp_to_the_ends) {
    Meander path({Vec3{0, 0, 0}, Vec3{2, 0, 0}});
    check_point_near(path.point_at_parameter(-3.0f), Vec3{0, 0, 0}, 1e-5f);
    check_point_near(path.point_at_parameter(7.5f), Vec3{2, 0, 0}, 1e-5f);
    check_point_near(path.point_at_distance(-1.0f), Vec3{0, 0, 0}, 1e-5f);
    check_point_near(path.point_at_distance(1e9f), Vec3{2, 0, 0}, 1e-4f);
}

TEST_CASE(meander_rejects_invalid_point_sets) {
    Meander empty({});
    CHECK(!empty.is_valid());
    CHECK(empty.length() == 0.0f);

    Meander single({Vec3{1, 2, 3}});
    CHECK(!single.is_valid());

    Meander closed_pair({Vec3{0, 0, 0}, Vec3{1, 0, 0}}, true);
    CHECK(!closed_pair.is_valid());

    const f32 nan_value = std::numeric_limits<f32>::quiet_NaN();
    Meander with_nan({Vec3{0, 0, 0}, Vec3{nan_value, 0, 0}});
    CHECK(!with_nan.is_valid());
    check_point_near(with_nan.point_at_parameter(0.5f), Vec3{0, 0, 0}, 1e-6f);
    check_point_near(with_nan.tangent_at_distance(0.0f), Vec3{0, 0, 0}, 1e-6f);

    Meander with_inf({Vec3{0, 0, 0}, Vec3{std::numeric_limits<f32>::infinity(), 0, 0}});
    CHECK(!with_inf.is_valid());
}

TEST_CASE(meander_coincident_points_have_no_tangent_but_keep_length) {
    Meander path({Vec3{1, 1, 1}, Vec3{1, 1, 1}, Vec3{2, 1, 1}});
    REQUIRE(path.is_valid());
    // The duplicated point makes the spline overshoot slightly before
    // settling onto the second span, so the travelled length exceeds the
    // 1-unit endpoint gap without wandering off.
    CHECK(path.length() >= 1.0f);
    CHECK(path.length() < 1.3f);
    // At the doubled point the derivative vanishes; the query reports the
    // zero tangent instead of normalizing noise.
    const Vec3 tangent = path.tangent_at_parameter(0.0f);
    CHECK(length(tangent) <= 1.0f);
    check_point_near(path.point_at_distance(path.length()), Vec3{2, 1, 1}, 1e-4f);
}

} // namespace test_meander

// ==== mottle (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_mottle {


namespace {

using namespace whale;
using namespace whale::mottle;

} // namespace

TEST_CASE(mottle_lattice_deterministic_and_in_range) {
    for (int y = -4; y < 8; ++y) {
        for (int x = -4; x < 8; ++x) {
            const f32 value = lattice_random(x, y, 42u);
            CHECK(value >= 0.0f && value < 1.0f);
            CHECK_NEAR(value, lattice_random(x, y, 42u), 0.0);
        }
    }
    bool seed_differs = false;
    for (int x = 0; x < 8; ++x) {
        if (lattice_random(x, 0, 1u) != lattice_random(x, 0, 2u)) {
            seed_differs = true;
        }
    }
    CHECK(seed_differs);
}

TEST_CASE(mottle_value_noise_exact_at_lattice_and_smooth_between) {
    // At integer coordinates the interpolation collapses to the lattice.
    CHECK_NEAR(value_noise(3.0f, -2.0f, 7u), lattice_random(3, -2, 7u), 1e-7);
    CHECK_NEAR(value_noise(0.0f, 0.0f, 7u), lattice_random(0, 0, 7u), 1e-7);
    // Range and local smoothness on a grid.
    f32 previous = value_noise(0.0f, 0.5f, 3u);
    for (int step = 1; step <= 100; ++step) {
        const f32 x = static_cast<f32>(step) * 0.05f;
        const f32 value = value_noise(x, 0.5f, 3u);
        CHECK(value >= 0.0f && value <= 1.0f);
        CHECK(std::abs(value - previous) < 0.12f); // smoothstep interp is Lipschitz-tame
        previous = value;
    }
}

TEST_CASE(mottle_fbm_octaves_and_normalization) {
    // One octave is exactly value noise (amplitude normalization cancels).
    CHECK_NEAR(fbm(1.7f, -0.4f, 1, 2.0f, 0.5f, 9u), value_noise(1.7f, -0.4f, 9u), 1e-7);
    // Range stays [0, 1] across octaves and settings.
    for (int octaves = 1; octaves <= 8; ++octaves) {
        for (int step = 0; step < 20; ++step) {
            const f32 value = fbm(static_cast<f32>(step) * 0.37f, static_cast<f32>(step) * -0.11f,
                                  octaves, 2.0f, 0.5f, 5u);
            CHECK(value >= 0.0f && value <= 1.0f);
        }
    }
    // Degenerate parameters clamp instead of diverging.
    CHECK(std::isfinite(fbm(1.0f, 1.0f, 0, 0.0f, -1.0f, 1u)));
    CHECK_NEAR(fbm(1.0f, 1.0f, 100, 2.0f, 0.5f, 1u), fbm(1.0f, 1.0f, 16, 2.0f, 0.5f, 1u), 0.0);
    // Different seeds give different fields somewhere.
    bool differs = false;
    for (int step = 0; step < 20; ++step) {
        if (fbm(static_cast<f32>(step) * 0.3f, 0.5f, 4, 2.0f, 0.5f, 1u) !=
            fbm(static_cast<f32>(step) * 0.3f, 0.5f, 4, 2.0f, 0.5f, 2u)) {
            differs = true;
        }
    }
    CHECK(differs);
}

TEST_CASE(mottle_voronoi_feature_points_and_distance) {
    // Feature points sit inside their own cell.
    for (int cy = -2; cy < 3; ++cy) {
        for (int cx = -2; cx < 3; ++cx) {
            const Vec2 feature = feature_point(cx, cy, 11u);
            CHECK(feature.x >= static_cast<f32>(cx) && feature.x < static_cast<f32>(cx) + 1.0f);
            CHECK(feature.y >= static_cast<f32>(cy) && feature.y < static_cast<f32>(cy) + 1.0f);
        }
    }
    // Distance is zero exactly at a feature point, positive elsewhere.
    const Vec2 feature = feature_point(2, -1, 77u);
    CHECK_NEAR(voronoi_distance(feature.x, feature.y, 77u), 0.0, 1e-6);
    CHECK(voronoi_distance(feature.x + 0.25f, feature.y, 77u) > 0.0f);
    // Range sanity over a patch: distances stay below the cell diagonal
    // covering the 3x3 search (features are jittered inside cells, so the
    // nearest feature is always within ~2 cells).
    for (int step = 0; step < 50; ++step) {
        const f32 d = voronoi_distance(static_cast<f32>(step) * 0.23f - 3.0f,
                                       static_cast<f32>(step) * -0.17f, 4u);
        CHECK(d >= 0.0f && d < 3.0f);
        CHECK(std::isfinite(d));
    }
}

TEST_CASE(mottle_curl_is_perpendicular_gradient) {
    // Curl magnitude is finite everywhere sampled, deterministic, and the
    // field is (by finite differences of a scalar) divergence-free-ish:
    // rotating drift along x changes mostly the y component signs etc.
    // Direct check: curl equals (dN/dy, -dN/dx) recomputed independently.
    const f32 x = 1.3f;
    const f32 y = -0.7f;
    const u32 seed = 21u;
    const f32 eps = 0.01f;
    const f32 ddy = (value_noise(x, y + eps, seed) - value_noise(x, y - eps, seed)) / (2.0f * eps);
    const f32 ddx = (value_noise(x + eps, y, seed) - value_noise(x - eps, y, seed)) / (2.0f * eps);
    const Vec2 curl = curl_noise(x, y, seed);
    CHECK_NEAR(curl.x, ddy, 1e-5);
    CHECK_NEAR(curl.y, -ddx, 1e-5);
    CHECK(std::isfinite(curl.x) && std::isfinite(curl.y));
    // Deterministic repeat.
    const Vec2 again = curl_noise(x, y, seed);
    CHECK_NEAR(curl.x, again.x, 0.0);
    CHECK_NEAR(curl.y, again.y, 0.0);
}

TEST_CASE(mottle_voronoi_second_distance) {
    // F2 >= F1 everywhere, and at a feature point F1 = 0 while F2 > 0.
    const Vec2 feature = feature_point(1, 2, 55u);
    CHECK_NEAR(voronoi_distance(feature.x, feature.y, 55u), 0.0, 1e-6);
    CHECK(voronoi_second_distance(feature.x, feature.y, 55u) > 0.05f);
    for (int step = 0; step < 40; ++step) {
        const f32 x = static_cast<f32>(step) * 0.29f - 3.0f;
        const f32 y = static_cast<f32>(step) * -0.19f + 1.0f;
        const f32 first = voronoi_distance(x, y, 55u);
        const f32 second = voronoi_second_distance(x, y, 55u);
        CHECK(second >= first - 1e-7f);
        CHECK(std::isfinite(second));
    }
    // At the midpoint of two horizontally adjacent features F1 == F2.
    const Vec2 a = feature_point(0, 0, 55u);
    const Vec2 b = feature_point(1, 0, 55u);
    const f32 mid_x = (a.x + b.x) * 0.5f;
    const f32 mid_y = (a.y + b.y) * 0.5f;
    CHECK_NEAR(voronoi_distance(mid_x, mid_y, 55u), voronoi_second_distance(mid_x, mid_y, 55u), 1e-5);
}

} // namespace test_mottle

// ==== parchment (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_parchment {


namespace {

using namespace whale;
using namespace whale::parchment;

Value must_parse(std::string_view text) {
    Error error;
    std::optional<Value> value = parse(text, &error);
    CHECK(value.has_value());
    if (!value.has_value()) {
        CHECK(error.ok());
        return Value::null();
    }
    return *value;
}

} // namespace

TEST_CASE(parchment_scalars_and_literals) {
    CHECK(must_parse("null").is_null());
    CHECK(must_parse("true").as_bool());
    CHECK(!must_parse("false").as_bool());
    CHECK_NEAR(must_parse("42").as_number(), 42.0, 0.0);
    CHECK_NEAR(must_parse("-0.5").as_number(), -0.5, 0.0);
    CHECK_NEAR(must_parse("1.5e3").as_number(), 1500.0, 0.0);
    CHECK_NEAR(must_parse("2E-2").as_number(), 0.02, 1e-12);
    CHECK(must_parse("\"hello\"").as_string() == "hello");
    CHECK(must_parse("  [1]  ").is_array());
}

TEST_CASE(parchment_nested_document_round_trip) {
    const std::string text =
        "{\"name\":\"whale\",\"hp\":42,\"alive\":true,\"scores\":[1,2.5,null],"
        "\"nested\":{\"deep\":[{\"k\":\"v\"}]}}";
    const Value doc = must_parse(text);
    REQUIRE(doc.is_object());
    CHECK(doc.find("name")->as_string() == "whale");
    CHECK_NEAR(doc.find("hp")->as_number(), 42.0, 0.0);
    CHECK(doc.find("alive")->as_bool());
    const Value* scores = doc.find("scores");
    REQUIRE(scores != nullptr && scores->is_array());
    CHECK(scores->as_array().size() == 3);
    CHECK(scores->as_array()[2].is_null());
    const Value* deep = doc.find("nested")->find("deep");
    REQUIRE(deep != nullptr);
    CHECK(deep->as_array()[0].find("k")->as_string() == "v");
    CHECK(doc.find("missing") == nullptr);

    // Compact serialization reproduces the document byte-for-byte.
    CHECK(serialize(doc) == text);
    // And re-parsing the serialization yields an equal value.
    CHECK(must_parse(serialize(doc)) == doc);
}

TEST_CASE(parchment_string_escapes_and_unicode) {
    CHECK(must_parse("\"a\\nb\\t\\\"c\\\\\"").as_string() == std::string("a\nb\t\"c\\"));
    // \u00e9 = é, surrogate pair = emoji U+1F600.
    const Value accented = must_parse("\"caf\\u00e9\"");
    CHECK(accented.as_string() == std::string("caf\xC3\xA9"));
    const Value emoji = must_parse("\"\\ud83d\\ude00\"");
    CHECK(emoji.as_string() == std::string("\xF0\x9F\x98\x80"));
    // Serializing control characters escapes them readably.
    const Value controls = Value::string(std::string("a\nb\x01" "c"));
    CHECK(serialize(controls) == "\"a\\nb\\u0001c\"");
}

TEST_CASE(parchment_rejects_malformed_documents) {
    const struct {
        const char* text;
        ErrorCode code;
    } cases[] = {
        {"", ErrorCode::UnexpectedEnd},
        {"nul", ErrorCode::UnexpectedChar},
        {"tru", ErrorCode::UnexpectedChar},
        {"01", ErrorCode::InvalidNumber},
        {"1.", ErrorCode::InvalidNumber},
        {"1e", ErrorCode::InvalidNumber},
        {"-", ErrorCode::InvalidNumber},
        {"\"unterminated", ErrorCode::UnexpectedEnd},
        {"\"bad \\x escape\"", ErrorCode::InvalidEscape},
        {"\"lone \\ud800 surrogate\"", ErrorCode::LoneSurrogate},
        {"\"lone \\udc00 low\"", ErrorCode::LoneSurrogate},
        {"[1,]", ErrorCode::UnexpectedChar},
        {"[1 2]", ErrorCode::UnexpectedChar},
        {"{\"a\" 1}", ErrorCode::UnexpectedChar},
        {"{\"a\":1,}", ErrorCode::UnexpectedChar},
        {"{a:1}", ErrorCode::UnexpectedChar},
        {"42 garbage", ErrorCode::TrailingData},
        {"[1]]", ErrorCode::TrailingData},
    };
    for (const auto& test_case : cases) {
        Error error;
        const std::optional<Value> parsed = parse(test_case.text, &error);
        CHECK(!parsed.has_value());
        CHECK(error.code == test_case.code);
    }
    // Raw control character inside a string.
    {
        Error error;
        const std::string bad = "\"a" + std::string(1, '\x01') + "b\"";
        CHECK(!parse(bad, &error).has_value());
        CHECK(error.code == ErrorCode::ControlChar);
    }
    // Offset points at the offending byte for trailing data.
    {
        Error error;
        (void)parse("42 x", &error);
        CHECK(error.offset == 3);
    }
}

TEST_CASE(parchment_depth_limit_and_duplicate_keys) {
    std::string deep(300, '[');
    deep += "1";
    deep.append(300, ']');
    Error error;
    CHECK(!parse(deep, &error).has_value());
    CHECK(error.code == ErrorCode::TooDeep);

    // Duplicate keys: last value wins, first position kept.
    const Value doc = must_parse("{\"a\":1,\"b\":2,\"a\":3}");
    REQUIRE(doc.is_object());
    CHECK(doc.as_object().size() == 2);
    CHECK_NEAR(doc.find("a")->as_number(), 3.0, 0.0);
    CHECK(doc.as_object()[0].first == "a");
    CHECK(serialize(doc) == "{\"a\":3,\"b\":2}");
}

TEST_CASE(parchment_serialization_formats) {
    // Integers print without a decimal point; fractions round-trip.
    CHECK(serialize(Value::number(42.0)) == "42");
    CHECK(serialize(Value::number(-7.0)) == "-7");
    CHECK(serialize(Value::number(0.5)) == "0.5");
    CHECK_NEAR(must_parse(serialize(Value::number(0.1))).as_number(), 0.1, 0.0);
    CHECK_NEAR(must_parse(serialize(Value::number(1.0 / 3.0))).as_number(), 1.0 / 3.0, 0.0);
    CHECK(serialize(Value::number(1e20)) == "1e+20" || serialize(Value::number(1e20)) == "1e+20");
    // Non-finite numbers serialize as null (no JSON literal exists).
    CHECK(serialize(Value::number(std::numeric_limits<f64>::infinity())) == "null");
    CHECK(serialize(Value::null()) == "null");
    CHECK(serialize(Value::boolean(true)) == "true");

    // Pretty mode indents and still parses back equal.
    Value doc = Value::object(Value::Object{});
    CHECK(doc.set("a", Value::number(1)));
    CHECK(doc.set("b", Value::array(Value::Array{Value::number(2)})));
    const std::string pretty = serialize(doc, 2);
    CHECK(pretty.find('\n') != std::string::npos);
    CHECK(must_parse(pretty) == doc);
    CHECK(serialize(doc, 0) == "{\"a\":1,\"b\":[2]}");
}

TEST_CASE(parchment_value_mutation_guards) {
    Value doc = Value::object(Value::Object{});
    CHECK(doc.set("x", Value::number(1)));
    CHECK(doc.set("x", Value::number(2))); // replace in place
    CHECK(doc.as_object().size() == 1);
    CHECK_NEAR(doc.find("x")->as_number(), 2.0, 0.0);
    CHECK(doc.push(Value::null()) == false);

    Value list = Value::array(Value::Array{});
    CHECK(list.push(Value::number(1)));
    CHECK(list.set("k", Value::null()) == false);
    CHECK(list.find("k") == nullptr);
    CHECK(list.as_array().size() == 1);
}

} // namespace test_parchment

// ==== prism (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_prism {


namespace {

using namespace whale;
using namespace whale::prism;

constexpr f32 kPi = 3.14159265358979323846f;

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

// Independent evaluation of the documented interference term for one
// wavelength at normal incidence (cos_inside = 1 there).
f32 expected_channel(f32 thickness_nm, f32 ior, f32 wavelength_nm) {
    const f32 phase = 4.0f * kPi * ior * thickness_nm / wavelength_nm;
    return 0.5f + 0.5f * std::cos(phase);
}

} // namespace

TEST_CASE(prism_no_film_is_neutral) {
    check_near_vec(thin_film_tint(0.0f, 1.5f, 1.0f), Vec3{1, 1, 1}, 1e-7f);
    check_near_vec(thin_film_tint(-50.0f, 1.5f, 1.0f), Vec3{1, 1, 1}, 1e-7f);
    check_near_vec(thin_film_tint(400.0f, 1.0f, 0.7f), Vec3{1, 1, 1}, 1e-7f);
    check_near_vec(thin_film_tint(std::numeric_limits<f32>::quiet_NaN(), 1.5f, 1.0f), Vec3{1, 1, 1},
                   1e-7f);
    check_near_vec(thin_film_tint(400.0f, std::numeric_limits<f32>::quiet_NaN(), 1.0f), Vec3{1, 1, 1},
                   1e-7f);
}

TEST_CASE(prism_tint_matches_the_interference_formula) {
    const f32 thickness = 380.0f;
    const f32 ior = 1.5f;
    const Vec3 tint = thin_film_tint(thickness, ior, 1.0f);
    check_near_vec(tint,
                   Vec3{expected_channel(thickness, ior, 650.0f), expected_channel(thickness, ior, 510.0f),
                        expected_channel(thickness, ior, 460.0f)},
                   1e-6f);
}

TEST_CASE(prism_tint_stays_in_unit_range_across_thickness_and_angle) {
    for (f32 thickness = 0.0f; thickness <= 1200.0f; thickness += 37.0f) {
        for (const f32 cos_theta : {0.0f, 0.2f, 0.5f, 0.8f, 1.0f}) {
            for (const f32 ior : {1.1f, 1.46f, 2.0f, 2.8f}) {
                const Vec3 tint = thin_film_tint(thickness, ior, cos_theta);
                CHECK(tint.x >= 0.0f && tint.x <= 1.0f);
                CHECK(tint.y >= 0.0f && tint.y <= 1.0f);
                CHECK(tint.z >= 0.0f && tint.z <= 1.0f);
                CHECK(std::isfinite(tint.x) && std::isfinite(tint.y) && std::isfinite(tint.z));
            }
        }
    }
}

TEST_CASE(prism_film_produces_real_colour_separation) {
    // Sweeping thickness must at some point split the channels strongly —
    // a tint that never separates is just grey attenuation.
    f32 best_spread = 0.0f;
    for (f32 thickness = 50.0f; thickness <= 1000.0f; thickness += 5.0f) {
        const Vec3 tint = thin_film_tint(thickness, 1.5f, 0.9f);
        const f32 spread = std::max({tint.x, tint.y, tint.z}) - std::min({tint.x, tint.y, tint.z});
        best_spread = std::max(best_spread, spread);
    }
    CHECK(best_spread > 0.5f);

    // Tilting changes the tint (shorter inside path at grazing incidence).
    const Vec3 head_on = thin_film_tint(500.0f, 1.5f, 1.0f);
    const Vec3 grazing = thin_film_tint(500.0f, 1.5f, 0.0f);
    CHECK(std::abs(head_on.x - grazing.x) > 0.05f);
}

TEST_CASE(prism_iridescent_f0_blends_by_strength) {
    const Vec3 f0{0.04f, 0.04f, 0.04f};
    check_near_vec(iridescent_f0(f0, 380.0f, 1.5f, 1.0f, 0.0f), f0, 1e-7f);
    check_near_vec(iridescent_f0(f0, 380.0f, 1.5f, 1.0f, -2.0f), f0, 1e-7f);

    const Vec3 tint = thin_film_tint(380.0f, 1.5f, 1.0f);
    check_near_vec(iridescent_f0(f0, 380.0f, 1.5f, 1.0f, 1.0f), f0 * tint, 1e-7f);
    check_near_vec(iridescent_f0(f0, 380.0f, 1.5f, 1.0f, 0.5f),
                   f0 * Vec3{0.5f + 0.5f * tint.x, 0.5f + 0.5f * tint.y, 0.5f + 0.5f * tint.z}, 1e-7f);
    // Strength clamps at 1.
    check_near_vec(iridescent_f0(f0, 380.0f, 1.5f, 1.0f, 7.0f), f0 * tint, 1e-7f);
    // No film, full strength: still the plain F0.
    check_near_vec(iridescent_f0(f0, 0.0f, 1.5f, 1.0f, 1.0f), f0, 1e-7f);
}

} // namespace test_prism

// ==== quartz (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_quartz {


namespace {

using namespace whale;
using namespace whale::quartz;

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

} // namespace

TEST_CASE(quartz_reflect_mirrors_about_the_normal) {
    check_near_vec(reflect_vec(Vec3{0.6f, -0.8f, 0}, Vec3{0, 1, 0}), Vec3{0.6f, 0.8f, 0}, 1e-7f);
    check_near_vec(reflect_vec(Vec3{0, -1, 0}, Vec3{0, 1, 0}), Vec3{0, 1, 0}, 1e-7f);
    check_near_vec(reflect_vec(Vec3{1, 0, 0}, Vec3{0, 1, 0}), Vec3{1, 0, 0}, 1e-7f);
    // Unnormalized input is handled; degenerate input is zero.
    check_near_vec(reflect_vec(Vec3{6, -8, 0}, Vec3{0, 5, 0}), Vec3{0.6f, 0.8f, 0}, 1e-7f);
    check_near_vec(reflect_vec(Vec3{0, 0, 0}, Vec3{0, 1, 0}), Vec3{0, 0, 0}, 1e-7f);
}

TEST_CASE(quartz_refract_obeys_snells_law) {
    const Vec3 normal{0, 1, 0};
    // Normal incidence passes straight through at any ratio.
    check_near_vec(refract_vec(Vec3{0, -1, 0}, normal, 1.5f), Vec3{0, -1, 0}, 1e-7f);
    check_near_vec(refract_vec(Vec3{0, -1, 0}, normal, 0.67f), Vec3{0, -1, 0}, 1e-7f);
    // 45 degrees into a denser medium: sin(theta_t) = sin(45) / 1.5.
    const f32 s45 = std::sqrt(0.5f);
    const Vec3 bent = refract_vec(Vec3{s45, -s45, 0}, normal, 1.0f / 1.5f);
    CHECK_NEAR(length(bent), 1.0, 1e-6);
    CHECK_NEAR(bent.x, s45 / 1.5f, 1e-6);
    CHECK(bent.y < 0.0f);
    // Entering a rarer medium bends away from the normal.
    const Vec3 bent_out = refract_vec(Vec3{0.3f, -std::sqrt(1.0f - 0.09f), 0}, normal, 1.5f);
    CHECK(bent_out.x > 0.3f);
    CHECK_NEAR(length(bent_out), 1.0, 1e-6);
}

TEST_CASE(quartz_refract_total_internal_reflection_is_zero) {
    const Vec3 normal{0, 1, 0};
    // Inside glass (eta = 1.5) at 53 degrees: past the ~41.8 degree
    // critical angle for n = 1.5.
    const Vec3 steep{0.8f, -0.6f, 0};
    check_near_vec(refract_vec(steep, normal, 1.5f), Vec3{0, 0, 0}, 1e-7f);
    // Below the critical angle the ray escapes.
    const Vec3 shallow{0.5f, -std::sqrt(0.75f), 0};
    CHECK(length(refract_vec(shallow, normal, 1.5f)) > 0.9f);
    // From the air side there is no TIR; at 53 degrees incidence the exact
    // reflectance is still small (the critical angle only applies from
    // inside the medium).
    const f32 from_air = fresnel_dielectric(1.5f, 0.6f);
    CHECK(from_air > 0.04f && from_air < 0.2f);
}

TEST_CASE(quartz_fresnel_dielectric_known_values) {
    // Normal incidence, n = 1.5: ((1.5-1)/(1.5+1))^2 = 0.04.
    CHECK_NEAR(fresnel_dielectric(1.5f, 1.0f), 0.04, 1e-7);
    CHECK_NEAR(fresnel_dielectric(1.0f, 1.0f), 0.0, 1e-7);
    CHECK_NEAR(fresnel_dielectric(1.33f, 1.0f), std::pow(0.33f / 2.33f, 2.0f), 1e-7);
    // Grazing incidence reflects everything for any real IOR.
    CHECK_NEAR(fresnel_dielectric(1.5f, 0.0f), 1.0, 1e-7);
    CHECK_NEAR(fresnel_dielectric(2.4f, 0.0f), 1.0, 1e-7);
    // Monotone between the anchors for a dielectric.
    f32 previous = fresnel_dielectric(1.5f, 1.0f);
    for (f32 cos_theta = 0.95f; cos_theta >= 0.0f; cos_theta -= 0.05f) {
        const f32 value = fresnel_dielectric(1.5f, cos_theta);
        CHECK(value >= previous - 1e-7f);
        CHECK(value >= 0.0f && value <= 1.0f);
        previous = value;
    }
    // Brewster-ish dip is a property of the p-component alone; the
    // unpolarized average stays smooth and above the normal value.
    CHECK(fresnel_dielectric(1.5f, 0.55f) > 0.04f);
}

TEST_CASE(quartz_cauchy_dispersion_orders_wavelengths) {
    // Achromatic: B = C = 0 returns A at every wavelength.
    CHECK_NEAR(cauchy_ior(1.5f, 650.0f), 1.5, 1e-7);
    CHECK_NEAR(cauchy_ior(1.5f, 460.0f), 1.5, 1e-7);
    // Normal dispersion: blue bends (higher index) than red.
    const f32 red = cauchy_ior(1.45f, 650.0f, 4200.0f);
    const f32 green = cauchy_ior(1.45f, 510.0f, 4200.0f);
    const f32 blue = cauchy_ior(1.45f, 460.0f, 4200.0f);
    CHECK(blue > green && green > red);
    CHECK_NEAR(red, 1.45f + 4200.0f / (650.0f * 650.0f), 1e-7);
    // Degenerate wavelengths fall back to A; the result never drops below 1.
    CHECK_NEAR(cauchy_ior(1.5f, 0.0f, 4200.0f), 1.5, 1e-7);
    CHECK_NEAR(cauchy_ior(0.5f, 550.0f), 1.0, 1e-7);
    CHECK(std::isfinite(cauchy_ior(1.5f, std::numeric_limits<f32>::quiet_NaN(), 4200.0f)));
}

TEST_CASE(quartz_refract_wavelengths_fans_out_blue_most) {
    const Vec3 normal{0, 1, 0};
    const f32 s45 = std::sqrt(0.5f);
    const Vec3 incident{s45, -s45, 0};
    const std::array<Vec3, 3> rays = refract_wavelengths(incident, normal, 1.45f, 4200.0f, 0.0f);
    for (const Vec3& ray : rays) {
        CHECK_NEAR(length(ray), 1.0, 1e-6);
        CHECK(ray.y < 0.0f);
    }
    // Blue (highest index) bends closest to the normal: smallest x.
    CHECK(rays[2].x < rays[1].x);
    CHECK(rays[1].x < rays[0].x);
    // Achromatic material: all three rays identical.
    const std::array<Vec3, 3> plain = refract_wavelengths(incident, normal, 1.5f, 0.0f, 0.0f);
    CHECK_NEAR(plain[0].x, plain[2].x, 1e-7);
    CHECK_NEAR(plain[0].y, plain[2].y, 1e-7);
    // Head-on, dispersion cannot fan (all rays straight).
    const std::array<Vec3, 3> head_on = refract_wavelengths(Vec3{0, -1, 0}, normal, 1.5f, 8000.0f, 0.0f);
    check_near_vec(head_on[0], Vec3{0, -1, 0}, 1e-7f);
    check_near_vec(head_on[2], Vec3{0, -1, 0}, 1e-7f);
}

} // namespace test_quartz

// ==== resonance (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_resonance {


namespace {

using namespace whale;
using namespace whale::resonance;

constexpr f64 kTwoPi = 6.283185307179586476925286766559;

std::vector<Complex> to_complex(const std::vector<f64>& samples) {
    std::vector<Complex> out;
    out.reserve(samples.size());
    for (const f64 sample : samples) {
        out.emplace_back(sample, 0.0);
    }
    return out;
}

// A sine that completes exactly `cycles` periods over the buffer, so its
// energy lands on a single DFT bin.
std::vector<f64> sine_buffer(usize count, f64 cycles, f64 amplitude) {
    std::vector<f64> out(count);
    for (usize i = 0; i < count; ++i) {
        out[i] = amplitude * std::sin(kTwoPi * cycles * static_cast<f64>(i) / static_cast<f64>(count));
    }
    return out;
}

} // namespace

TEST_CASE(resonance_power_of_two_helpers) {
    CHECK(!is_power_of_two(0));
    CHECK(is_power_of_two(1));
    CHECK(is_power_of_two(2));
    CHECK(!is_power_of_two(3));
    CHECK(is_power_of_two(1024));
    CHECK(next_power_of_two(0) == 1);
    CHECK(next_power_of_two(1) == 1);
    CHECK(next_power_of_two(2) == 2);
    CHECK(next_power_of_two(3) == 4);
    CHECK(next_power_of_two(5) == 8);
    CHECK(next_power_of_two(1024) == 1024);
    CHECK(next_power_of_two(1025) == 2048);
}

TEST_CASE(resonance_fft_known_small_transforms) {
    std::vector<Complex> single{Complex(3.0, -1.0)};
    REQUIRE(fft(single));
    CHECK(std::abs(single[0] - Complex(3.0, -1.0)) < 1e-12);

    std::vector<Complex> pair{Complex(1, 0), Complex(2, 0)};
    REQUIRE(fft(pair));
    CHECK(std::abs(pair[0] - Complex(3, 0)) < 1e-12);
    CHECK(std::abs(pair[1] - Complex(-1, 0)) < 1e-12);

    // Impulse -> flat ones; shifted impulse -> the four roots of unity.
    std::vector<Complex> impulse = to_complex({1, 0, 0, 0});
    REQUIRE(fft(impulse));
    for (const Complex& bin : impulse) {
        CHECK(std::abs(bin - Complex(1, 0)) < 1e-12);
    }
    std::vector<Complex> shifted = to_complex({0, 1, 0, 0});
    REQUIRE(fft(shifted));
    CHECK(std::abs(shifted[0] - Complex(1, 0)) < 1e-12);
    CHECK(std::abs(shifted[1] - Complex(0, -1)) < 1e-12);
    CHECK(std::abs(shifted[2] - Complex(-1, 0)) < 1e-12);
    CHECK(std::abs(shifted[3] - Complex(0, 1)) < 1e-12);
}

TEST_CASE(resonance_fft_rejects_non_powers_of_two_without_touching_input) {
    std::vector<Complex> data = to_complex({1, 2, 3});
    const std::vector<Complex> before = data;
    CHECK(!fft(data));
    CHECK(data == before);
    std::vector<Complex> empty;
    CHECK(!fft(empty));
}

TEST_CASE(resonance_fft_round_trip_and_parseval) {
    std::vector<f64> samples(64);
    for (usize i = 0; i < samples.size(); ++i) {
        samples[i] = std::sin(0.37 * static_cast<f64>(i)) + 0.25 * std::cos(1.71 * static_cast<f64>(i));
    }
    std::vector<Complex> data = to_complex(samples);
    REQUIRE(fft(data));

    // Parseval: time energy equals frequency energy divided by N.
    f64 time_energy = 0.0;
    for (const f64 sample : samples) {
        time_energy += sample * sample;
    }
    f64 freq_energy = 0.0;
    for (const Complex& bin : data) {
        freq_energy += std::norm(bin);
    }
    CHECK_NEAR(freq_energy / 64.0, time_energy, 1e-9);

    REQUIRE(fft(data, true));
    for (usize i = 0; i < samples.size(); ++i) {
        CHECK_NEAR(data[i].real(), samples[i], 1e-9);
        CHECK_NEAR(data[i].imag(), 0.0, 1e-9);
    }
}

TEST_CASE(resonance_hann_window_shape) {
    CHECK(hann_window(0).empty());
    const std::vector<f64> one = hann_window(1);
    REQUIRE(one.size() == 1);
    CHECK_NEAR(one[0], 1.0, 1e-12);

    const std::vector<f64> four = hann_window(4);
    REQUIRE(four.size() == 4);
    CHECK_NEAR(four[0], 0.0, 1e-12);
    CHECK_NEAR(four[1], 0.5, 1e-12);
    CHECK_NEAR(four[2], 1.0, 1e-12);
    CHECK_NEAR(four[3], 0.5, 1e-12);
}

TEST_CASE(resonance_magnitude_spectrum_of_a_coherent_sine) {
    // 64 samples, 4 cycles, amplitude 2 -> all energy on bin 4 at A/2 = 1.
    const std::vector<f64> samples = sine_buffer(64, 4.0, 2.0);
    const std::vector<f64> spectrum = magnitude_spectrum(samples);
    REQUIRE(spectrum.size() == 33);
    CHECK_NEAR(spectrum[4], 1.0, 1e-9);
    for (usize bin = 0; bin < spectrum.size(); ++bin) {
        if (bin != 4) {
            CHECK(spectrum[bin] < 1e-9);
        }
    }
}

TEST_CASE(resonance_magnitude_spectrum_of_an_impulse_is_flat) {
    std::vector<f64> samples(16, 0.0);
    samples[0] = 1.0;
    const std::vector<f64> spectrum = magnitude_spectrum(samples);
    REQUIRE(spectrum.size() == 9);
    for (const f64 magnitude : spectrum) {
        CHECK_NEAR(magnitude, 1.0 / 16.0, 1e-12);
    }
    CHECK(magnitude_spectrum({}).empty());
}

TEST_CASE(resonance_magnitude_spectrum_pads_to_a_power_of_two) {
    const std::vector<f64> samples = sine_buffer(100, 10.0, 1.0);
    const std::vector<f64> spectrum = magnitude_spectrum(samples);
    // Padded length 128 -> bins 0..64.
    CHECK(spectrum.size() == 65);
    // Peak bin sits at 10 * 128 / 100 = 12.8, so bin 13.
    usize peak = 0;
    for (usize bin = 1; bin < spectrum.size(); ++bin) {
        if (spectrum[bin] > spectrum[peak]) {
            peak = bin;
        }
    }
    CHECK(peak == 13);
}

TEST_CASE(resonance_peak_frequency_finds_the_tone) {
    // 64 samples at 6400 Hz with 4 cycles -> 4 * 6400 / 64 = 400 Hz, DC added.
    std::vector<f64> samples = sine_buffer(64, 4.0, 1.0);
    for (f64& sample : samples) {
        sample += 0.75; // DC must not win the peak search.
    }
    const std::optional<f64> peak = peak_frequency(samples, 6400.0);
    REQUIRE(peak.has_value());
    CHECK_NEAR(*peak, 400.0, 1e-9);

    // Windowing keeps the estimate on the same bin for a coherent tone.
    const std::optional<f64> windowed = peak_frequency(samples, 6400.0, true);
    REQUIRE(windowed.has_value());
    CHECK_NEAR(*windowed, 400.0, 1e-9);
}

TEST_CASE(resonance_peak_frequency_rejects_unmeasurable_input) {
    CHECK(!peak_frequency({}, 48000.0).has_value());
    CHECK(!peak_frequency({1.0}, 48000.0).has_value());
    CHECK(!peak_frequency({1.0, 2.0}, 0.0).has_value());
    CHECK(!peak_frequency({1.0, 2.0}, -48000.0).has_value());
    CHECK(!peak_frequency({1.0, 2.0}, std::numeric_limits<f64>::quiet_NaN()).has_value());
}

} // namespace test_resonance

// ==== ripple (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_ripple {


namespace {

using namespace whale;
using namespace whale::ripple;

constexpr f32 kPi = 3.14159265358979323846f;

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

const Vec3& pixel_at(const std::vector<Vec3>& image, int width, int x, int y) {
    return image[static_cast<usize>(y * width + x)];
}

} // namespace

TEST_CASE(ripple_displacement_sine_profile) {
    // Direction +x: displacement is +y * A * sin(2 pi x / wavelength).
    const Vec2 at_quarter = ripple_displacement(Vec2{2.0f, 0.0f}, Vec2{1, 0}, 3.0f, 8.0f, 0.0f);
    CHECK_NEAR(at_quarter.x, 0.0, 1e-7);
    CHECK_NEAR(at_quarter.y, 3.0, 1e-6); // sin(pi/2) = 1
    const Vec2 at_zero = ripple_displacement(Vec2{0.0f, 5.0f}, Vec2{1, 0}, 3.0f, 8.0f, 0.0f);
    CHECK_NEAR(at_zero.y, 0.0, 1e-7);
    const Vec2 at_half = ripple_displacement(Vec2{6.0f, 0.0f}, Vec2{1, 0}, 3.0f, 8.0f, 0.0f);
    CHECK_NEAR(at_half.y, -3.0, 1e-6); // sin(3pi/2) = -1
    // Direction magnitude is normalized away.
    const Vec2 scaled_dir = ripple_displacement(Vec2{2.0f, 0.0f}, Vec2{5, 0}, 3.0f, 8.0f, 0.0f);
    CHECK_NEAR(scaled_dir.y, at_quarter.y, 1e-6);
    // Phase shifts the wave: at x=0 with phase pi/2 the sine peaks.
    const Vec2 phased = ripple_displacement(Vec2{0.0f, 0.0f}, Vec2{1, 0}, 2.0f, 8.0f, kPi * 0.5f);
    CHECK_NEAR(phased.y, 2.0, 1e-6);
    // Vertical propagation displaces horizontally.
    const Vec2 vertical = ripple_displacement(Vec2{0.0f, 2.0f}, Vec2{0, 1}, 3.0f, 8.0f, 0.0f);
    CHECK_NEAR(vertical.x, -3.0, 1e-6);
    CHECK_NEAR(vertical.y, 0.0, 1e-7);
}

TEST_CASE(ripple_displacement_degenerate_is_zero) {
    check_near_vec(Vec3{ripple_displacement(Vec2{3, 4}, Vec2{0, 0}, 2.0f, 8.0f, 0.0f).x,
                        ripple_displacement(Vec2{3, 4}, Vec2{0, 0}, 2.0f, 8.0f, 0.0f).y, 0.0f},
                   Vec3{0, 0, 0}, 1e-7f);
    const Vec2 zero_amp = ripple_displacement(Vec2{3, 4}, Vec2{1, 0}, 0.0f, 8.0f, 0.0f);
    CHECK_NEAR(zero_amp.x, 0.0, 0.0);
    CHECK_NEAR(zero_amp.y, 0.0, 0.0);
    const Vec2 zero_wave = ripple_displacement(Vec2{3, 4}, Vec2{1, 0}, 2.0f, 0.0f, 0.0f);
    CHECK_NEAR(zero_wave.y, 0.0, 0.0);
}

TEST_CASE(ripple_image_waves_a_horizontal_edge) {
    // Top half black, bottom half white (edge between rows 3 and 4).
    // Waves travelling +x displace vertically: at x=4 the sine peaks, so
    // the black pixel at (4,3) samples two rows down into the white.
    const int width = 9;
    const int height = 9;
    std::vector<Vec3> image(static_cast<usize>(width * height));
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const f32 shade = y < 4 ? 0.0f : 1.0f;
            image[static_cast<usize>(y * width + x)] = Vec3{shade, shade, shade};
        }
    }
    apply_ripple(image, width, height, Vec2{1, 0}, 2.0f, 16.0f, 0.0f);
    CHECK(pixel_at(image, width, 4, 3).x > 0.9f);
    // At x=0 the sine is zero: the edge is unmoved there.
    CHECK_NEAR(pixel_at(image, width, 0, 3).x, 0.0, 1e-7);
    CHECK_NEAR(pixel_at(image, width, 0, 4).x, 1.0, 1e-7);
    // Deep inside either half, sampling stays on the same side.
    CHECK_NEAR(pixel_at(image, width, 4, 0).x, 0.0, 1e-7);
    CHECK_NEAR(pixel_at(image, width, 4, 8).x, 1.0, 1e-7);
}

TEST_CASE(ripple_zero_amplitude_and_guards) {
    std::vector<Vec3> image{Vec3{0.2f, 0.4f, 0.6f}, Vec3{0.9f, 0.1f, 0.3f}};
    const std::vector<Vec3> before = image;
    apply_ripple(image, 2, 1, Vec2{1, 0}, 0.0f, 8.0f, 0.0f);
    check_near_vec(image[0], before[0], 1e-7f);
    check_near_vec(image[1], before[1], 1e-7f);
    apply_ripple(image, 4, 4, Vec2{1, 0}, 2.0f, 8.0f, 0.0f);
    check_near_vec(image[0], before[0], 1e-7f);
    check_near_vec(ripple_sample({}, 0, 0, 0.0f, 0.0f, Vec2{1, 0}, 1.0f, 8.0f, 0.0f), Vec3{0, 0, 0},
                   1e-7f);
}

} // namespace test_ripple

// ==== rush (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_rush {


namespace {

using namespace whale;
using namespace whale::rush;

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

const Vec3& pixel_at(const std::vector<Vec3>& image, int width, int x, int y) {
    return image[static_cast<usize>(y * width + x)];
}

} // namespace

TEST_CASE(rush_zero_length_and_constant_images_are_identity) {
    std::vector<Vec3> image(9 * 5);
    for (usize i = 0; i < image.size(); ++i) {
        image[i] = Vec3{static_cast<f32>(i % 7) / 6.0f, 0.4f, 0.8f};
    }
    const std::vector<Vec3> before = image;
    apply_radial_blur(image, 9, 5, 0.0f, 8);
    for (usize i = 0; i < image.size(); ++i) {
        check_near_vec(image[i], before[i], 1e-7f);
    }

    std::vector<Vec3> flat(6 * 6, Vec3{0.2f, 0.5f, 0.9f});
    apply_radial_blur(flat, 6, 6, 3.0f, 8);
    for (const Vec3& pixel : flat) {
        check_near_vec(pixel, Vec3{0.2f, 0.5f, 0.9f}, 1e-7f);
    }
}

TEST_CASE(rush_impulse_streaks_outward_along_its_ray) {
    // 9x9, centre (4,4), one white pixel east of centre at (6,4).
    const int width = 9;
    const int height = 9;
    std::vector<Vec3> image(static_cast<usize>(width * height), Vec3{0, 0, 0});
    image[static_cast<usize>(4 * width + 6)] = Vec3{1, 1, 1};
    apply_radial_blur(image, width, height, 3.0f, 8);

    // Pixels further out on the same ray sample inward through the impulse.
    CHECK(pixel_at(image, width, 7, 4).x > 0.0f);
    CHECK(pixel_at(image, width, 8, 4).x > 0.0f);
    // The impulse pixel itself keeps the strongest response.
    CHECK(pixel_at(image, width, 6, 4).x >= pixel_at(image, width, 7, 4).x);
    // Off-ray pixels stay black.
    CHECK_NEAR(pixel_at(image, width, 4, 0).x, 0.0, 1e-7);
    CHECK_NEAR(pixel_at(image, width, 6, 6).x, 0.0, 1e-7);
    // The centre has no direction: unchanged (black here).
    CHECK_NEAR(pixel_at(image, width, 4, 4).x, 0.0, 1e-7);
}

TEST_CASE(rush_centre_and_length_behaviour) {
    // A white centre pixel does not move under radial blur.
    std::vector<Vec3> centered(5 * 5, Vec3{0, 0, 0});
    centered[static_cast<usize>(2 * 5 + 2)] = Vec3{1, 1, 1};
    const Vec3 at_center = radial_sample(centered, 5, 5, 2.0f, 2.0f, 3.0f, 8);
    check_near_vec(at_center, Vec3{1, 1, 1}, 1e-7f);

    // Longer reach smears an impulse further out: a pixel 2 px beyond the
    // impulse only picks it up when the length reaches it.
    std::vector<Vec3> image(11 * 5, Vec3{0, 0, 0});
    image[static_cast<usize>(2 * 11 + 7)] = Vec3{1, 1, 1};
    const Vec3 short_reach = radial_sample(image, 11, 5, 9.0f, 2.0f, 1.0f, 8);
    const Vec3 long_reach = radial_sample(image, 11, 5, 9.0f, 2.0f, 4.0f, 8);
    CHECK_NEAR(short_reach.x, 0.0, 1e-7);
    CHECK(long_reach.x > 0.0f);
    // Non-finite length reads as zero (identity sample).
    const Vec3 nan_length =
        radial_sample(image, 11, 5, 9.0f, 2.0f, std::numeric_limits<f32>::quiet_NaN(), 8);
    CHECK_NEAR(nan_length.x, 0.0, 1e-7);
}

TEST_CASE(rush_guards) {
    std::vector<Vec3> guarded{Vec3{0.5f, 0.5f, 0.5f}};
    apply_radial_blur(guarded, 8, 8, 3.0f, 8);
    check_near_vec(guarded[0], Vec3{0.5f, 0.5f, 0.5f}, 1e-7f);
    check_near_vec(radial_sample({}, 0, 0, 0.0f, 0.0f, 3.0f, 8), Vec3{0, 0, 0}, 1e-7f);
    // Steps clamp instead of misbehaving.
    std::vector<Vec3> image(3 * 3, Vec3{0.25f, 0.25f, 0.25f});
    apply_radial_blur(image, 3, 3, 2.0f, 0);
    apply_radial_blur(image, 3, 3, 2.0f, 1000);
    for (const Vec3& pixel : image) {
        CHECK(std::isfinite(pixel.x));
    }
}

} // namespace test_rush

// ==== scanline (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_scanline {


namespace {

using namespace whale;
using namespace whale::scanline;

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

const Vec3& pixel_at(const std::vector<Vec3>& image, int width, int x, int y) {
    return image[static_cast<usize>(y * width + x)];
}

} // namespace

TEST_CASE(scanline_factor_profile) {
    // Depth 0 is flat.
    for (int y = 0; y < 8; ++y) {
        CHECK_NEAR(scanline_factor(y, 4.0f, 0.0f), 1.0, 1e-7);
    }
    // Period 4, depth 1: row centres at y=0 -> cos(pi/4) -> 1-(0.5-0.3536).
    const f32 bright = 1.0f - (0.5f - 0.5f * std::cos(3.14159265358979323846f / 4.0f));
    CHECK_NEAR(scanline_factor(0, 4.0f, 1.0f), bright, 1e-6);
    // Half period away (y=2): cos(5pi/4) -> the dark gap.
    const f32 dark = 1.0f - (0.5f - 0.5f * std::cos(5.0f * 3.14159265358979323846f / 4.0f));
    CHECK_NEAR(scanline_factor(2, 4.0f, 1.0f), dark, 1e-6);
    CHECK(dark < bright);
    // Periodicity and bounds.
    CHECK_NEAR(scanline_factor(6, 4.0f, 0.8f), scanline_factor(2, 4.0f, 0.8f), 1e-7);
    for (int y = 0; y < 16; ++y) {
        const f32 value = scanline_factor(y, 3.0f, 0.7f);
        CHECK(value >= 0.3f - 1e-7f && value <= 1.0f);
    }
    // Depth clamps: above 1 behaves as 1, below 0 as 0.
    CHECK_NEAR(scanline_factor(2, 4.0f, 9.0f), scanline_factor(2, 4.0f, 1.0f), 1e-7);
    CHECK_NEAR(scanline_factor(2, 4.0f, -1.0f), 1.0, 1e-7);
}

TEST_CASE(scanline_aperture_grille_rotates_channels) {
    const Vec3 white{0.8f, 0.8f, 0.8f};
    // Strength 0.5: the passing channel keeps full value, others halve.
    check_near_vec(aperture_grille(white, 0, 0.5f), Vec3{0.8f, 0.4f, 0.4f}, 1e-7f);
    check_near_vec(aperture_grille(white, 1, 0.5f), Vec3{0.4f, 0.8f, 0.4f}, 1e-7f);
    check_near_vec(aperture_grille(white, 2, 0.5f), Vec3{0.4f, 0.4f, 0.8f}, 1e-7f);
    check_near_vec(aperture_grille(white, 3, 0.5f), Vec3{0.8f, 0.4f, 0.4f}, 1e-7f);
    // Negative columns wrap into the same cycle.
    check_near_vec(aperture_grille(white, -1, 0.5f), Vec3{0.4f, 0.4f, 0.8f}, 1e-7f);
    // Strength 0 is identity; 1 kills the non-passing channels.
    check_near_vec(aperture_grille(white, 1, 0.0f), white, 1e-7f);
    check_near_vec(aperture_grille(white, 1, 1.0f), Vec3{0.0f, 0.8f, 0.0f}, 1e-7f);
}

TEST_CASE(scanline_apply_combines_both_effects) {
    std::vector<Vec3> image(4 * 4, Vec3{1, 1, 1});
    apply_scanlines(image, 4, 4, 4.0f, 1.0f, 0.0f);
    // Row 0 brighter than the gap row 2, no grille tinting anywhere.
    CHECK(pixel_at(image, 4, 0, 0).x > pixel_at(image, 4, 0, 2).x);
    CHECK_NEAR(pixel_at(image, 4, 0, 0).x, pixel_at(image, 4, 0, 0).y, 1e-7);

    // With grille only (depth 0), white cycles channels by column.
    std::vector<Vec3> grille(4 * 2, Vec3{1, 1, 1});
    apply_scanlines(grille, 4, 2, 4.0f, 0.0f, 1.0f);
    check_near_vec(pixel_at(grille, 4, 0, 0), Vec3{1, 0, 0}, 1e-7f);
    check_near_vec(pixel_at(grille, 4, 1, 0), Vec3{0, 1, 0}, 1e-7f);
    check_near_vec(pixel_at(grille, 4, 2, 0), Vec3{0, 0, 1}, 1e-7f);
    check_near_vec(pixel_at(grille, 4, 3, 0), Vec3{1, 0, 0}, 1e-7f);
    (void)pixel_at;
}

TEST_CASE(scanline_guards) {
    std::vector<Vec3> guarded{Vec3{0.5f, 0.5f, 0.5f}};
    apply_scanlines(guarded, 4, 4, 4.0f, 1.0f, 0.5f);
    check_near_vec(guarded[0], Vec3{0.5f, 0.5f, 0.5f}, 1e-7f);
    CHECK(std::isfinite(scanline_factor(3, 0.0f, 1.0f)));
    CHECK_NEAR(scanline_factor(3, 0.0f, 1.0f), scanline_factor(3, 1.0f, 1.0f), 1e-7);
}

} // namespace test_scanline

// ==== sepia (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_sepia {


namespace {

using namespace whale;
using namespace whale::sepia;

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

} // namespace

TEST_CASE(sepia_matrix_on_primaries_and_extremes) {
    check_near_vec(sepia_color(Vec3{0, 0, 0}), Vec3{0, 0, 0}, 1e-7f);
    // White: row sums (1.351, 1.203, 0.937) clamp to (1, 1, 0.937).
    check_near_vec(sepia_color(Vec3{1, 1, 1}), Vec3{1.0f, 1.0f, 0.937f}, 1e-6f);
    // Pure channels read the matrix columns directly.
    check_near_vec(sepia_color(Vec3{1, 0, 0}), Vec3{0.393f, 0.349f, 0.272f}, 1e-7f);
    check_near_vec(sepia_color(Vec3{0, 1, 0}), Vec3{0.769f, 0.686f, 0.534f}, 1e-7f);
    check_near_vec(sepia_color(Vec3{0, 0, 1}), Vec3{0.189f, 0.168f, 0.131f}, 1e-7f);
    // Mid grey stays warm: red > green > blue.
    const Vec3 grey = sepia_color(Vec3{0.5f, 0.5f, 0.5f});
    CHECK(grey.x > grey.y && grey.y > grey.z);
    CHECK_NEAR(grey.z, 0.5f * 0.937f, 1e-6);
}

TEST_CASE(sepia_intensity_blends_toward_the_tone) {
    const Vec3 color{0.8f, 0.4f, 0.2f};
    check_near_vec(toned_color(color, 0.0f), color, 1e-7f);
    check_near_vec(toned_color(color, 1.0f), sepia_color(color), 1e-7f);
    const Vec3 half = toned_color(color, 0.5f);
    const Vec3 full = sepia_color(color);
    check_near_vec(half, (color + full) * 0.5f, 1e-7f);
    // Intensity saturates at both ends.
    check_near_vec(toned_color(color, 5.0f), full, 1e-7f);
    check_near_vec(toned_color(color, -2.0f), color, 1e-7f);
}

TEST_CASE(sepia_image_pass_and_guards) {
    std::vector<Vec3> image{Vec3{1, 1, 1}, Vec3{0.5f, 0.5f, 0.5f}, Vec3{0, 0, 0}};
    apply_sepia(image, 3, 1, 1.0f);
    check_near_vec(image[0], Vec3{1.0f, 1.0f, 0.937f}, 1e-6f);
    check_near_vec(image[1], sepia_color(Vec3{0.5f, 0.5f, 0.5f}), 1e-7f);
    check_near_vec(image[2], Vec3{0, 0, 0}, 1e-7f);

    // Default intensity is full sepia.
    std::vector<Vec3> defaulted{Vec3{0.2f, 0.4f, 0.6f}};
    apply_sepia(defaulted, 1, 1);
    check_near_vec(defaulted[0], sepia_color(Vec3{0.2f, 0.4f, 0.6f}), 1e-7f);

    // Size mismatch untouched; non-finite channels read as zero.
    std::vector<Vec3> guarded{Vec3{0.5f, 0.5f, 0.5f}};
    apply_sepia(guarded, 4, 4, 1.0f);
    check_near_vec(guarded[0], Vec3{0.5f, 0.5f, 0.5f}, 1e-7f);
    check_near_vec(sepia_color(Vec3{std::numeric_limits<f32>::infinity(), 0, 0}), Vec3{0, 0, 0},
                   1e-7f);
    check_near_vec(toned_color(Vec3{2.0f, 0.5f, 0.5f}, 0.0f), Vec3{1.0f, 0.5f, 0.5f}, 1e-7f);
}

} // namespace test_sepia

// ==== shmath (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_shmath {


namespace {

using namespace whale;
using namespace whale::shmath;

bool near(f32 a, f32 b, f32 tol = 1e-5f) { return std::abs(a - b) <= tol; }

bool vec_near(const Vec3& a, const Vec3& b, f32 tol = 1e-5f) {
    return near(a.x, b.x, tol) && near(a.y, b.y, tol) && near(a.z, b.z, tol);
}

template <int Order>
bool coeffs_near(const ShVector<Order>& a, const ShVector<Order>& b, f32 tol = 1e-5f) {
    for (int i = 0; i < Order * Order; ++i) {
        if (!near(a.coeffs[static_cast<usize>(i)], b.coeffs[static_cast<usize>(i)], tol)) {
            return false;
        }
    }
    return true;
}

constexpr f32 kK0 = 0.28209479f;
constexpr f32 kK1 = 0.48860251f;

} // namespace

TEST_CASE(shmath_basis_index_and_normalization) {
    CHECK(basis_index(0, 0) == 0);
    CHECK(basis_index(1, -1) == 1);
    CHECK(basis_index(1, 0) == 2);
    CHECK(basis_index(1, 1) == 3);
    CHECK(basis_index(2, -2) == 4);
    CHECK(basis_index(2, 2) == 8);
    CHECK(near(static_cast<f32>(normalization_factor(0, 0)), kK0, 1e-6f));
    CHECK(near(static_cast<f32>(normalization_factor(1, 1)), kK1, 1e-6f));
    CHECK(near(static_cast<f32>(normalization_factor(1, -1)), kK1, 1e-6f));
    CHECK(near(static_cast<f64>(associated_legendre(1, 1, 0.0)), -1.0, 1e-12));
    CHECK(near(static_cast<f64>(associated_legendre(2, 0, 1.0)), 1.0, 1e-12));
}

TEST_CASE(shmath_order2_fast_basis_at_axes) {
    const ShVector<2> north = sh_basis_function_order2(Vec3{0.0f, 0.0f, 1.0f});
    CHECK(near(north.coeffs[0], kK0));
    CHECK(near(north.coeffs[1], 0.0f));
    CHECK(near(north.coeffs[2], kK1));
    CHECK(near(north.coeffs[3], 0.0f));

    const ShVector<2> east = sh_basis_function_order2(Vec3::unit_x());
    CHECK(near(east.coeffs[3], -kK1));
    const ShVector<2> north_y = sh_basis_function_order2(Vec3::unit_y());
    CHECK(near(north_y.coeffs[1], -kK1));
}

TEST_CASE(shmath_order3_fast_basis_values) {
    const ShVector<3> east = sh_basis_function_order3(Vec3::unit_x());
    CHECK(near(east.coeffs[4], 0.0f));
    CHECK(near(east.coeffs[6], -0.31539157f));
    CHECK(near(east.coeffs[8], 0.54627422f));
    const ShVector<3> pole = sh_basis_function_order3(Vec3{0.0f, 0.0f, 1.0f});
    CHECK(near(pole.coeffs[6], 2.0f * 0.31539157f));
    CHECK(near(pole.coeffs[8], 0.0f));
    const ShVector<3> diag = sh_basis_function_order3(Vec3{0.6f, 0.8f, 0.0f});
    CHECK(near(diag.coeffs[4], 1.09254843f * 0.48f));
    CHECK(near(diag.coeffs[8], 0.54627422f * (0.36f - 0.64f)));
}

TEST_CASE(shmath_generic_basis_matches_fast_paths) {
    const Vec3 dirs[] = {Vec3{0.0f, 0.0f, 1.0f}, Vec3{1.0f, 0.0f, 0.0f},
                         Vec3{0.6f, 0.48f, 0.64f}, Vec3{-0.8f, 0.36f, -0.48f},
                         Vec3{0.0f, 0.0f, -1.0f}};
    for (const Vec3& dir : dirs) {
        const Vec3 unit = dir * (1.0f / std::sqrt(dir.x * dir.x + dir.y * dir.y + dir.z * dir.z));
        CHECK(coeffs_near(ShVector<2>::sh_basis_function(unit),
                          sh_basis_function_order2(unit), 2e-5f));
        CHECK(coeffs_near(ShVector<3>::sh_basis_function(unit),
                          sh_basis_function_order3(unit), 2e-5f));
    }
    // Order 1 is the constant basis everywhere.
    const ShVector<1> constant = ShVector<1>::sh_basis_function(Vec3::unit_y());
    CHECK(near(constant.coeffs[0], kK0, 1e-6f));
    // Order 4 stays finite and vanishes for m != 0 at the pole.
    const ShVector<4> pole4 = ShVector<4>::sh_basis_function(Vec3{0.0f, 0.0f, 1.0f});
    CHECK(pole4.are_floats_valid());
    CHECK(near(pole4.coeffs[static_cast<usize>(basis_index(3, 2))], 0.0f, 1e-6f));
    CHECK(!near(pole4.coeffs[static_cast<usize>(basis_index(3, 0))], 0.0f));
}

TEST_CASE(shmath_scalar_arithmetic_and_dot) {
    ShVector<3> a;
    a.coeffs[0] = 1.0f;
    a.coeffs[4] = 2.0f;
    const ShVector<3> b = a * 3.0f + ShVector<3>{};
    CHECK(near(b.coeffs[0], 3.0f));
    CHECK(near(b.coeffs[4], 6.0f));
    CHECK(near((2.0f * a).coeffs[4], 4.0f));
    CHECK(near((a / 2.0f).coeffs[4], 1.0f));
    ShVector<3> c = a;
    c += a;
    c -= a;
    CHECK(c == a);
    CHECK(near(dot(a, a), 5.0f));
    CHECK(near(a.dot(b), 15.0f));
}

TEST_CASE(shmath_order_conversion_truncates_and_pads) {
    ShVector<3> source;
    source.coeffs[8] = 7.0f;
    source.coeffs[1] = 2.0f;
    const ShVector<2> down{source};
    CHECK(down.coeffs[1] == 2.0f);
    const ShVector<4> up{source};
    CHECK(up.coeffs[8] == 7.0f);
    CHECK(up.coeffs[9] == 0.0f);
    CHECK(up.coeffs[15] == 0.0f);
    CHECK(ShVector<3>::basis_count == 9);
    CHECK(ShVector<4>::basis_count == 16);
}

TEST_CASE(shmath_integral_and_normalize) {
    const ShVector<3> ambient = ShVector<3>::ambient_function();
    CHECK(near(ambient.calc_integral(), 1.0f, 1e-5f));
    ShVector<3> scaled = ambient * 4.0f;
    scaled.normalize();
    CHECK(near(scaled.calc_integral(), 1.0f, 1e-5f));
    CHECK(near(scaled.coeffs[0], ambient.coeffs[0], 1e-6f));

    // Zero integral is left alone by normalize().
    ShVector<3> zero;
    zero.normalize();
    CHECK(zero.calc_integral() == 0.0f);
}

TEST_CASE(shmath_diffuse_transfer_bands) {
    const Vec3 pole{0.0f, 0.0f, 1.0f};
    const ShVector<3> diffuse = ShVector<3>::calc_diffuse_transfer(pole);
    const f32 pi = 3.14159265f;
    CHECK(near(diffuse.coeffs[0], pi * kK0, 1e-5f));
    CHECK(near(diffuse.coeffs[2], (2.0f * pi / 3.0f) * kK1, 1e-5f));
    // Band 2 uses the engine's pi/4 scale for every m.
    CHECK(near(diffuse.coeffs[6], (pi / 4.0f) * 2.0f * 0.31539157f, 1e-5f));
}

TEST_CASE(shmath_windowing_scales_bands) {
    ShVector<3> sh;
    sh.coeffs[0] = 1.0f;
    sh.coeffs[2] = 1.0f; // l=1,m=0 -> factor 1/(1+lambda*4)
    sh.coeffs[6] = 1.0f; // l=2,m=0 -> factor 1/(1+lambda*36)
    sh.apply_windowing(0.25f);
    CHECK(near(sh.coeffs[0], 1.0f));
    CHECK(near(sh.coeffs[2], 0.5f));
    CHECK(near(sh.coeffs[6], 0.1f));
}

TEST_CASE(shmath_find_windowing_lambda_reduces_laplacian) {
    ShVector<3> sh;
    sh.coeffs[static_cast<usize>(basis_index(2, -2))] = 1.5f;
    sh.coeffs[static_cast<usize>(basis_index(2, 2))] = -0.5f;
    // Current squared laplacian: (2*3)^2 * (1.5^2 + 0.5^2) = 36*2.5 = 90.
    const f32 current = std::sqrt(90.0f);
    const f32 lambda = sh.find_windowing_lambda(current * 0.5f);
    CHECK(lambda > 0.0f);
    sh.apply_windowing(lambda);
    f32 energy_after = 0.0f;
    for (int m = -2; m <= 2; ++m) {
        const f32 c = sh.coeffs[static_cast<usize>(basis_index(2, m))];
        energy_after += c * c;
    }
    const f32 laplacian_after = std::sqrt(36.0f * energy_after);
    CHECK(laplacian_after <= current * 0.5f * 1.001f);
    // Already under target -> lambda zero.
    CHECK(ShVector<3>{}.find_windowing_lambda(1.0f) == 0.0f);
}

TEST_CASE(shmath_maximum_direction_and_validity) {
    ShVector<3> sh;
    sh.coeffs[1] = -1.0f; // -V[1] -> +Y
    CHECK(vec_near(sh.get_maximum_direction(), Vec3::unit_y(), 1e-6f));
    const ShVector<3> empty;
    CHECK(vec_near(empty.get_maximum_direction(), Vec3{0.0f, 0.0f, 0.0f}));
    const ShVector<1> order1;
    CHECK(vec_near(order1.get_maximum_direction(), Vec3{0.0f, 0.0f, 0.0f}));

    CHECK(sh.are_floats_valid());
    ShVector<3> broken = sh;
    broken.coeffs[0] = std::numeric_limits<f32>::quiet_NaN();
    CHECK(!broken.are_floats_valid());
    broken.coeffs[0] = std::numeric_limits<f32>::infinity();
    CHECK(!broken.are_floats_valid());
}

TEST_CASE(shmath_rgb_ambient_and_irradiance) {
    ShVectorRgb<3> env;
    env.add_ambient(lincol::LinColor{1.0f, 0.5f, 0.25f, 1.0f});
    const f32 ambient0 = env.r.coeffs[0];
    CHECK(near(ambient0, kK0, 1e-6f));
    CHECK(near(env.g.coeffs[0], 0.5f * kK0, 1e-6f));
    CHECK(near(env.b.coeffs[0], 0.25f * kK0, 1e-6f));

    const lincol::LinColor integral = env.calc_integral();
    CHECK(near(integral.r, 1.0f, 1e-5f));
    CHECK(near(integral.g, 0.5f, 1e-5f));
    CHECK(near(integral.b, 0.25f, 1e-5f));
    CHECK(integral.a == 1.0f);

    const auto irradiance = env.dot_with(ShVector<3>::ambient_function());
    CHECK(near(irradiance.r, kK0 * kK0, 1e-6f));
    CHECK(near(irradiance.g, 0.5f * kK0 * kK0, 1e-6f));
}

TEST_CASE(shmath_rgb_incoming_radiance_and_color_ops) {
    ShVectorRgb<3> env;
    const Vec3 pole{0.0f, 0.0f, 1.0f};
    env.add_incoming_radiance(lincol::LinColor{2.0f, 1.0f, 0.5f, 1.0f}, 0.5f, pole);
    CHECK(near(env.r.coeffs[0], kK0, 1e-6f)); // 2 * 0.5 * basis0
    CHECK(near(env.g.coeffs[0], 0.5f * kK0, 1e-6f));
    CHECK(near(env.r.coeffs[2], kK1, 1e-6f)); // 2 * 0.5 * basis2(pole)

    const ShVectorRgb<3> halved = env / 2.0f;
    CHECK(near(halved.r.coeffs[0], 0.5f * kK0, 1e-6f));
    const ShVectorRgb<3> tinted = env * lincol::LinColor{0.5f, 1.0f, 2.0f, 1.0f};
    CHECK(near(tinted.r.coeffs[0], 0.5f * kK0, 1e-6f));
    CHECK(near(tinted.b.coeffs[0], 0.5f * kK0, 1e-6f)); // 0.25 (in) * 2 (tint)
}

TEST_CASE(shmath_rgb_luminance_and_desaturate) {
    ShVectorRgb<3> env;
    env.r.coeffs[0] = 1.0f;
    env.g.coeffs[0] = 2.0f;
    env.b.coeffs[0] = 4.0f;
    const ShVector<3> luminance = env.get_luminance();
    const f32 expected = 0.2126f * 1.0f + 0.7152f * 2.0f + 0.0722f * 4.0f;
    CHECK(near(luminance.coeffs[0], expected, 1e-6f));

    env.desaturate(1.0f);
    CHECK(near(env.r.coeffs[0], expected, 1e-6f));
    CHECK(near(env.g.coeffs[0], expected, 1e-6f));
    CHECK(near(env.r.coeffs[0], env.b.coeffs[0], 1e-6f));

    ShVectorRgb<3> kept;
    kept.r.coeffs[0] = 1.0f;
    kept.desaturate(0.0f);
    CHECK(kept.r.coeffs[0] == 1.0f);
}

} // namespace test_shmath

// ==== sketch (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_sketch {


namespace {

using namespace whale;
using namespace whale::sketch;

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

const Vec3& pixel_at(const std::vector<Vec3>& image, int width, int x, int y) {
    return image[static_cast<usize>(y * width + x)];
}

std::vector<Vec3> step_image(int width, int height) {
    std::vector<Vec3> image(static_cast<usize>(width * height));
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const f32 shade = x < width / 2 ? 0.0f : 1.0f;
            image[static_cast<usize>(y * width + x)] = Vec3{shade, shade, shade};
        }
    }
    return image;
}

} // namespace

TEST_CASE(sketch_flat_tone_dodges_to_paper) {
    const std::vector<Vec3> image(5 * 4, Vec3{0.4f, 0.4f, 0.4f});
    for (int y = 0; y < 4; ++y) {
        for (int x = 0; x < 5; ++x) {
            CHECK_NEAR(sketch_luminance(image, 5, 4, x, y, 2, 1.0f), 1.0, 1e-6);
        }
    }
    std::vector<Vec3> copy = image;
    apply_sketch(copy, 5, 4, 2, 1.0f, Vec3{0.1f, 0.1f, 0.1f}, Vec3{0.98f, 0.97f, 0.95f});
    for (const Vec3& pixel : copy) {
        check_near_vec(pixel, Vec3{0.98f, 0.97f, 0.95f}, 1e-6f);
    }
}

TEST_CASE(sketch_step_edge_draws_the_dark_side_line) {
    const std::vector<Vec3> image = step_image(9, 5);
    // White side next to the edge: luminance exceeds its blur -> paper.
    CHECK_NEAR(sketch_luminance(image, 9, 5, 5, 2, 2, 1.0f), 1.0, 1e-6);
    // Black side next to the edge: luminance 0 over a positive blur -> 0
    // (the drawn contour).
    CHECK_NEAR(sketch_luminance(image, 9, 5, 3, 2, 2, 1.0f), 0.0, 1e-7);
    // Far white stays paper; far black has no denominator -> paper guard.
    CHECK_NEAR(sketch_luminance(image, 9, 5, 8, 2, 2, 1.0f), 1.0, 1e-6);

    std::vector<Vec3> copy = image;
    const Vec3 line{0.05f, 0.05f, 0.08f};
    const Vec3 paper{1.0f, 1.0f, 1.0f};
    apply_sketch(copy, 9, 5, 2, 1.0f, line, paper);
    check_near_vec(pixel_at(copy, 9, 5, 2), paper, 1e-6f);
    check_near_vec(pixel_at(copy, 9, 3, 2), line, 1e-6f);
}

TEST_CASE(sketch_all_black_is_paper_by_the_guard) {
    const std::vector<Vec3> image(3 * 3, Vec3{0, 0, 0});
    CHECK_NEAR(sketch_luminance(image, 3, 3, 1, 1, 2, 1.0f), 1.0, 1e-7);
    std::vector<Vec3> copy = image;
    apply_sketch(copy, 3, 3, 2, 1.0f, Vec3{0, 0, 0}, Vec3{1, 1, 1});
    for (const Vec3& pixel : copy) {
        check_near_vec(pixel, Vec3{1, 1, 1}, 1e-7f);
    }
}

TEST_CASE(sketch_guards_and_clamping) {
    CHECK_NEAR(sketch_luminance({}, 0, 0, 0, 0, 2, 1.0f), 1.0, 1e-7);
    std::vector<Vec3> guarded{Vec3{0.5f, 0.5f, 0.5f}};
    apply_sketch(guarded, 4, 4, 2, 1.0f, Vec3{0, 0, 0}, Vec3{1, 1, 1});
    check_near_vec(guarded[0], Vec3{0.5f, 0.5f, 0.5f}, 1e-7f);
    // Out-of-range coordinates clamp to the edge pixel.
    const std::vector<Vec3> image = step_image(9, 5);
    CHECK_NEAR(sketch_luminance(image, 9, 5, 500, 2, 2, 1.0f),
               sketch_luminance(image, 9, 5, 8, 2, 2, 1.0f), 1e-7);
}

} // namespace test_sketch

// ==== smudge (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_smudge {


namespace {

using namespace whale;
using namespace whale::smudge;

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

const Vec3& pixel_at(const std::vector<Vec3>& image, int width, int x, int y) {
    return image[static_cast<usize>(y * width + x)];
}

f32 kernel_sum(const std::vector<f32>& kernel) {
    f32 total = 0.0f;
    for (const f32 value : kernel) {
        total += value;
    }
    return total;
}

} // namespace

TEST_CASE(smudge_kernels_are_normalized_and_symmetric) {
    for (const int radius : {1, 2, 5}) {
        const std::vector<f32> gaussian = gaussian_kernel(radius, 1.5f);
        REQUIRE(gaussian.size() == static_cast<usize>(2 * radius + 1));
        CHECK_NEAR(kernel_sum(gaussian), 1.0, 1e-6);
        for (int i = 0; i <= radius; ++i) {
            CHECK_NEAR(gaussian[static_cast<usize>(radius - i)], gaussian[static_cast<usize>(radius + i)],
                       1e-7);
        }
        // Centre tap dominates.
        CHECK(gaussian[static_cast<usize>(radius)] >= gaussian[0]);
    }
    CHECK(gaussian_kernel(0, 1.0f) == std::vector<f32>({1.0f}));
    CHECK(gaussian_kernel(3, 0.0f) == std::vector<f32>({1.0f}));
    CHECK(gaussian_kernel(-2, 1.0f) == std::vector<f32>({1.0f}));

    const std::vector<f32> box = box_kernel(2);
    REQUIRE(box.size() == 5);
    CHECK_NEAR(kernel_sum(box), 1.0, 1e-7);
    CHECK_NEAR(box[0], 0.2, 1e-7);
    CHECK(box_kernel(0) == std::vector<f32>({1.0f}));
}

TEST_CASE(smudge_flat_image_is_a_fixed_point) {
    std::vector<Vec3> image(6 * 5, Vec3{0.3f, 0.6f, 0.9f});
    apply_box_blur(image, 6, 5, 2);
    for (const Vec3& pixel : image) {
        check_near_vec(pixel, Vec3{0.3f, 0.6f, 0.9f}, 1e-6f);
    }
    apply_gaussian_blur(image, 6, 5, 3, 1.2f);
    for (const Vec3& pixel : image) {
        check_near_vec(pixel, Vec3{0.3f, 0.6f, 0.9f}, 1e-6f);
    }
}

TEST_CASE(smudge_impulse_spreads_symmetrically) {
    const int width = 11;
    const int height = 11;
    std::vector<Vec3> image(static_cast<usize>(width * height), Vec3{0, 0, 0});
    image[static_cast<usize>(5 * width + 5)] = Vec3{1, 1, 1};
    apply_gaussian_blur(image, width, height, 2, 1.0f);
    const f32 center = pixel_at(image, width, 5, 5).x;
    CHECK(center > 0.0f && center < 1.0f);
    // Four neighbours equal; diagonal falloff below the axial neighbour.
    CHECK_NEAR(pixel_at(image, width, 4, 5).x, pixel_at(image, width, 6, 5).x, 1e-7);
    CHECK_NEAR(pixel_at(image, width, 5, 4).x, pixel_at(image, width, 5, 6).x, 1e-7);
    CHECK_NEAR(pixel_at(image, width, 4, 5).x, pixel_at(image, width, 5, 4).x, 1e-7);
    CHECK(pixel_at(image, width, 4, 4).x < pixel_at(image, width, 4, 5).x);
    // Energy is preserved (kernel normalized, edges clamped): the total
    // sum over the whole frame stays ~1 because the impulse is interior.
    f32 total = 0.0f;
    for (const Vec3& pixel : image) {
        total += pixel.x;
    }
    CHECK_NEAR(total, 1.0, 1e-4);
}

TEST_CASE(smudge_box_blur_softens_a_step_monotonically) {
    const int width = 9;
    const int height = 3;
    std::vector<Vec3> image(static_cast<usize>(width * height));
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const f32 shade = x < 4 ? 0.0f : 1.0f;
            image[static_cast<usize>(y * width + x)] = Vec3{shade, shade, shade};
        }
    }
    apply_box_blur(image, width, height, 1);
    // Interior pixels away from the step are untouched.
    CHECK_NEAR(pixel_at(image, width, 0, 1).x, 0.0, 1e-7);
    CHECK_NEAR(pixel_at(image, width, 8, 1).x, 1.0, 1e-7);
    // The ramp across the boundary is monotone.
    f32 previous = pixel_at(image, width, 2, 1).x;
    for (int x = 3; x <= 6; ++x) {
        const f32 value = pixel_at(image, width, x, 1).x;
        CHECK(value >= previous - 1e-7f);
        previous = value;
    }
    CHECK(pixel_at(image, width, 3, 1).x > 0.0f && pixel_at(image, width, 3, 1).x < 0.5f);
    CHECK(pixel_at(image, width, 4, 1).x > 0.5f && pixel_at(image, width, 4, 1).x < 1.0f);
}

TEST_CASE(smudge_guards_and_identity_radius) {
    std::vector<Vec3> image{Vec3{0.5f, 0.5f, 0.5f}};
    apply_box_blur(image, 1, 1, 3);
    check_near_vec(image[0], Vec3{0.5f, 0.5f, 0.5f}, 1e-7f);
    apply_gaussian_blur(image, 1, 1, 3, 0.0f);
    check_near_vec(image[0], Vec3{0.5f, 0.5f, 0.5f}, 1e-7f);
    // Size mismatch untouched; even-length kernel is identity.
    std::vector<Vec3> guarded{Vec3{0.25f, 0.25f, 0.25f}};
    apply_box_blur(guarded, 4, 4, 2);
    check_near_vec(guarded[0], Vec3{0.25f, 0.25f, 0.25f}, 1e-7f);
    const f32 even_kernel[] = {0.5f, 0.5f};
    blur_separable(guarded, 1, 1, even_kernel);
    check_near_vec(guarded[0], Vec3{0.25f, 0.25f, 0.25f}, 1e-7f);
}

} // namespace test_smudge

// ==== spectrum (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_spectrum {


namespace {

using namespace whale;
using namespace whale::spectrum;

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

} // namespace

TEST_CASE(spectrum_two_stop_ramp_is_identity_for_grey) {
    const std::array<Stop, 2> stops{Stop{0.0f, Vec3{0, 0, 0}}, Stop{1.0f, Vec3{1, 1, 1}}};
    check_near_vec(eval_gradient(stops, 0.0f), Vec3{0, 0, 0}, 1e-7f);
    check_near_vec(eval_gradient(stops, 0.5f), Vec3{0.5f, 0.5f, 0.5f}, 1e-7f);
    check_near_vec(eval_gradient(stops, 1.0f), Vec3{1, 1, 1}, 1e-7f);
    // Outside [0,1] clamps to the end stops.
    check_near_vec(eval_gradient(stops, -2.0f), Vec3{0, 0, 0}, 1e-7f);
    check_near_vec(eval_gradient(stops, 9.0f), Vec3{1, 1, 1}, 1e-7f);
}

TEST_CASE(spectrum_three_stop_interpolation) {
    const std::array<Stop, 3> stops{Stop{0.0f, Vec3{0, 0, 0}}, Stop{0.5f, Vec3{1, 1, 1}},
                                    Stop{1.0f, Vec3{1, 0, 0}}};
    check_near_vec(eval_gradient(stops, 0.25f), Vec3{0.5f, 0.5f, 0.5f}, 1e-7f);
    check_near_vec(eval_gradient(stops, 0.5f), Vec3{1, 1, 1}, 1e-7f);
    check_near_vec(eval_gradient(stops, 0.75f), Vec3{1.0f, 0.5f, 0.5f}, 1e-7f);
    // A stop range that does not cover the ends holds the end colours.
    const std::array<Stop, 2> inset{Stop{0.25f, Vec3{1, 0, 0}}, Stop{0.75f, Vec3{0, 0, 1}}};
    check_near_vec(eval_gradient(inset, 0.0f), Vec3{1, 0, 0}, 1e-7f);
    check_near_vec(eval_gradient(inset, 1.0f), Vec3{0, 0, 1}, 1e-7f);
    check_near_vec(eval_gradient(inset, 0.5f), Vec3{0.5f, 0.0f, 0.5f}, 1e-7f);
}

TEST_CASE(spectrum_unsorted_single_and_empty_stops) {
    // Order in the span does not matter.
    const std::array<Stop, 3> shuffled{Stop{1.0f, Vec3{1, 0, 0}}, Stop{0.0f, Vec3{0, 0, 0}},
                                       Stop{0.5f, Vec3{1, 1, 1}}};
    check_near_vec(eval_gradient(shuffled, 0.75f), Vec3{1.0f, 0.5f, 0.5f}, 1e-7f);
    // One stop is a flat tint; none is black.
    const std::array<Stop, 1> flat{Stop{0.3f, Vec3{0.2f, 0.4f, 0.6f}}};
    check_near_vec(eval_gradient(flat, 0.9f), Vec3{0.2f, 0.4f, 0.6f}, 1e-7f);
    check_near_vec(eval_gradient(std::span<const Stop>{}, 0.5f), Vec3{0, 0, 0}, 1e-7f);
    // Duplicate positions do not divide by zero (later stop wins at/after).
    const std::array<Stop, 3> dup{Stop{0.0f, Vec3{0, 0, 0}}, Stop{0.5f, Vec3{1, 0, 0}},
                                  Stop{0.5f, Vec3{0, 0, 1}}};
    const Vec3 at_dup = eval_gradient(dup, 0.5f);
    CHECK(std::isfinite(at_dup.x) && std::isfinite(at_dup.y) && std::isfinite(at_dup.z));
}

TEST_CASE(spectrum_apply_maps_luminance_and_blends) {
    // Blue -> white -> red ramp; pure blue pixel (lum 0.0722) lands deep
    // in the blue-black segment, white stays at the red end's start.
    const std::array<Stop, 3> stops{Stop{0.0f, Vec3{0, 0, 0.4f}}, Stop{0.5f, Vec3{1, 1, 1}},
                                    Stop{1.0f, Vec3{0.8f, 0.1f, 0.1f}}};
    std::vector<Vec3> image{Vec3{1, 1, 1}, Vec3{0, 0, 0}};
    apply_gradient_map(image, 2, 1, stops, 1.0f);
    check_near_vec(image[0], Vec3{0.8f, 0.1f, 0.1f}, 1e-7f);
    check_near_vec(image[1], Vec3{0, 0, 0.4f}, 1e-7f);

    // Half intensity blends back toward the original.
    std::vector<Vec3> half{Vec3{1, 1, 1}};
    apply_gradient_map(half, 1, 1, stops, 0.5f);
    check_near_vec(half[0], Vec3{0.9f, 0.55f, 0.55f}, 1e-7f);

    // Intensity 0 untouched; size mismatch untouched.
    std::vector<Vec3> guarded{Vec3{0.4f, 0.4f, 0.4f}};
    apply_gradient_map(guarded, 1, 1, stops, 0.0f);
    check_near_vec(guarded[0], Vec3{0.4f, 0.4f, 0.4f}, 1e-7f);
    apply_gradient_map(guarded, 4, 4, stops, 1.0f);
    check_near_vec(guarded[0], Vec3{0.4f, 0.4f, 0.4f}, 1e-7f);
}

} // namespace test_spectrum

// ==== stipple (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_stipple {


namespace {

using namespace whale;
using namespace whale::stipple;

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

} // namespace

TEST_CASE(stipple_thresholds_are_in_range_and_deterministic) {
    for (int y = -3; y < 20; ++y) {
        for (int x = -3; x < 20; ++x) {
            const f32 value = stipple_threshold(x, y, 42u);
            CHECK(value >= 0.0f && value < 1.0f);
            CHECK_NEAR(value, stipple_threshold(x, y, 42u), 0.0);
        }
    }
    // Different seeds give different fields somewhere in a patch.
    bool differs = false;
    for (int y = 0; y < 8 && !differs; ++y) {
        for (int x = 0; x < 8; ++x) {
            if (stipple_threshold(x, y, 1u) != stipple_threshold(x, y, 2u)) {
                differs = true;
            }
        }
    }
    CHECK(differs);
    // Neighbours decorrelate: adjacent thresholds are rarely near-equal.
    int near_equal = 0;
    for (int x = 0; x < 31; ++x) {
        if (std::abs(stipple_threshold(x, 0, 7u) - stipple_threshold(x + 1, 0, 7u)) < 0.01f) {
            ++near_equal;
        }
    }
    CHECK(near_equal < 4);
}

TEST_CASE(stipple_coverage_extremes_and_density) {
    for (int y = 0; y < 8; ++y) {
        for (int x = 0; x < 8; ++x) {
            CHECK_NEAR(stipple_coverage(x, y, 1.0f, 3u), 0.0, 0.0);
            CHECK_NEAR(stipple_coverage(x, y, 0.0f, 3u), 1.0, 0.0);
        }
    }
    // Mid-grey (darkness 0.5): roughly half the patch inks.
    int inked = 0;
    const int extent = 32;
    for (int y = 0; y < extent; ++y) {
        for (int x = 0; x < extent; ++x) {
            if (stipple_coverage(x, y, 0.5f, 99u) > 0.5f) {
                ++inked;
            }
        }
    }
    const f32 fraction = static_cast<f32>(inked) / static_cast<f32>(extent * extent);
    CHECK(fraction > 0.35f && fraction < 0.65f);
    // Darker tone -> strictly more ink than a lighter one on the same seed
    // (threshold comparison is nested by darkness).
    int lighter_inked = 0;
    for (int y = 0; y < extent; ++y) {
        for (int x = 0; x < extent; ++x) {
            if (stipple_coverage(x, y, 0.25f, 99u) > 0.5f) {
                ++lighter_inked;
            }
            CHECK(stipple_coverage(x, y, 0.25f, 99u) >= stipple_coverage(x, y, 0.75f, 99u));
        }
    }
    CHECK(lighter_inked > inked);
}

TEST_CASE(stipple_apply_prints_duotone) {
    const Vec3 ink{0.08f, 0.08f, 0.1f};
    const Vec3 paper{0.97f, 0.96f, 0.92f};
    std::vector<Vec3> image(16 * 16, Vec3{0.5f, 0.5f, 0.5f});
    apply_stipple(image, 16, 16, ink, paper, 5u);
    int ink_count = 0;
    for (const Vec3& pixel : image) {
        const bool is_ink = pixel.x == ink.x && pixel.y == ink.y;
        const bool is_paper = pixel.x == paper.x && pixel.y == paper.y;
        CHECK(is_ink || is_paper);
        if (is_ink) {
            ++ink_count;
        }
    }
    CHECK(ink_count > 16 * 16 * 3 / 10);
    CHECK(ink_count < 16 * 16 * 7 / 10);

    // White stays paper, black becomes ink (seed-independent extremes).
    std::vector<Vec3> white(4 * 4, Vec3{1, 1, 1});
    apply_stipple(white, 4, 4, ink, paper, 123u);
    for (const Vec3& pixel : white) {
        check_near_vec(pixel, paper, 1e-7f);
    }
    std::vector<Vec3> black(4 * 4, Vec3{0, 0, 0});
    apply_stipple(black, 4, 4, ink, paper, 123u);
    for (const Vec3& pixel : black) {
        check_near_vec(pixel, ink, 1e-7f);
    }

    // Guard: size mismatch untouched.
    std::vector<Vec3> guarded{Vec3{0.5f, 0.5f, 0.5f}};
    apply_stipple(guarded, 4, 4, ink, paper, 1u);
    check_near_vec(guarded[0], Vec3{0.5f, 0.5f, 0.5f}, 1e-7f);
}

} // namespace test_stipple

// ==== streak (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_streak {


namespace {

using namespace whale;
using namespace whale::streak;

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

const Vec3& pixel_at(const std::vector<Vec3>& image, int width, int x, int y) {
    return image[static_cast<usize>(y * width + x)];
}

} // namespace

TEST_CASE(streak_bright_pass_soft_knee) {
    // Below threshold: black. At white with threshold 0.5: full pass.
    check_near_vec(bright_pass(Vec3{0.25f, 0.25f, 0.25f}, 0.5f), Vec3{0, 0, 0}, 1e-7f);
    check_near_vec(bright_pass(Vec3{1, 1, 1}, 0.5f), Vec3{1, 1, 1}, 1e-7f);
    // Mid grey at threshold 0.5: lum 0.75 -> factor (0.75-0.5)/0.5 = 0.5.
    check_near_vec(bright_pass(Vec3{0.75f, 0.75f, 0.75f}, 0.5f), Vec3{0.375f, 0.375f, 0.375f},
                   1e-7f);
    // Hue preserved: channels scale by the same luminance factor.
    // lum(1, .5, .25) = .2126 + .3576 + .01805 = .58825 at threshold 0.
    const Vec3 tinted = bright_pass(Vec3{1.0f, 0.5f, 0.25f}, 0.0f);
    check_near_vec(tinted, Vec3{0.58825f, 0.294125f, 0.1470625f}, 1e-6f);
    // Threshold 1 passes nothing.
    check_near_vec(bright_pass(Vec3{1, 1, 1}, 1.0f), Vec3{0, 0, 0}, 1e-7f);
}

TEST_CASE(streak_impulse_smears_horizontally_only) {
    const int width = 11;
    const int height = 5;
    std::vector<Vec3> image(static_cast<usize>(width * height), Vec3{0, 0, 0});
    image[static_cast<usize>(2 * width + 5)] = Vec3{1, 1, 1};
    apply_anamorphic_streak(image, width, height, 0.0f, 3, 1.0f);

    // Same row spreads; rows above/below stay black.
    CHECK(pixel_at(image, width, 5, 2).x > 0.9f);
    CHECK(pixel_at(image, width, 6, 2).x > 0.0f);
    CHECK(pixel_at(image, width, 8, 2).x > 0.0f);
    CHECK_NEAR(pixel_at(image, width, 5, 1).x, 0.0, 1e-7);
    CHECK_NEAR(pixel_at(image, width, 5, 3).x, 0.0, 1e-7);
    CHECK_NEAR(pixel_at(image, width, 0, 2).x, 0.0, 1e-7);
    // Triangular kernel: nearer taps outweigh farther ones.
    CHECK(pixel_at(image, width, 6, 2).x > pixel_at(image, width, 8, 2).x);
}

TEST_CASE(streak_threshold_and_strength_gates) {
    const int width = 7;
    const int height = 3;
    std::vector<Vec3> dim(static_cast<usize>(width * height), Vec3{0.3f, 0.3f, 0.3f});
    dim[static_cast<usize>(1 * width + 3)] = Vec3{0.6f, 0.6f, 0.6f};
    const std::vector<Vec3> before = dim;

    // Threshold above every luminance: nothing added anywhere.
    apply_anamorphic_streak(dim, width, height, 0.9f, 3, 1.0f);
    for (usize i = 0; i < dim.size(); ++i) {
        check_near_vec(dim[i], before[i], 1e-7f);
    }
    // Strength zero is identity even with a hot pixel.
    std::vector<Vec3> hot = before;
    hot[static_cast<usize>(1 * width + 3)] = Vec3{1, 1, 1};
    apply_anamorphic_streak(hot, width, height, 0.0f, 3, 0.0f);
    check_near_vec(hot[static_cast<usize>(1 * width + 3)], Vec3{1, 1, 1}, 1e-7f);
    CHECK_NEAR(hot[static_cast<usize>(1 * width + 4)].x, 0.3, 1e-7);
    // Radius zero adds only the pixel's own bright pass: a grey v at
    // threshold 0 gains v * lum(v) = v^2.
    std::vector<Vec3> self_only = before;
    apply_anamorphic_streak(self_only, width, height, 0.0f, 0, 1.0f);
    check_near_vec(self_only[static_cast<usize>(1 * width + 3)], Vec3{0.96f, 0.96f, 0.96f}, 1e-6f);
    check_near_vec(self_only[static_cast<usize>(1 * width + 4)], Vec3{0.39f, 0.39f, 0.39f}, 1e-6f);
}

TEST_CASE(streak_guards) {
    std::vector<Vec3> guarded{Vec3{0.5f, 0.5f, 0.5f}};
    apply_anamorphic_streak(guarded, 4, 4, 0.0f, 3, 1.0f);
    check_near_vec(guarded[0], Vec3{0.5f, 0.5f, 0.5f}, 1e-7f);
    check_near_vec(streak_at({}, 0, 0, 0, 0, 0.0f, 3), Vec3{0, 0, 0}, 1e-7f);
    check_near_vec(bright_pass(Vec3{std::numeric_limits<f32>::infinity(), 0, 0}, 0.5f),
                   bright_pass(Vec3{0, 0, 0}, 0.5f), 1e-7f);
}

} // namespace test_streak

// ==== sumi (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_sumi {


namespace {

using namespace whale;
using namespace whale::sumi;

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

std::vector<Vec3> step_image(int width, int height) {
    std::vector<Vec3> image(static_cast<usize>(width * height));
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const f32 shade = x < width / 2 ? 0.0f : 1.0f;
            image[static_cast<usize>(y * width + x)] = Vec3{shade, shade, shade};
        }
    }
    return image;
}

} // namespace

TEST_CASE(sumi_flat_image_has_no_edges) {
    const std::vector<Vec3> image(5 * 4, Vec3{0.4f, 0.6f, 0.8f});
    const std::vector<f32> strength = edge_strength(image, 5, 4);
    REQUIRE(strength.size() == 20);
    for (const f32 value : strength) {
        CHECK_NEAR(value, 0.0, 1e-7);
    }
    std::vector<Vec3> copy = image;
    apply_ink_edges(copy, 5, 4, Vec3{0.05f, 0.05f, 0.1f}, 2.0f);
    for (const Vec3& pixel : copy) {
        check_near_vec(pixel, Vec3{0.4f, 0.6f, 0.8f}, 1e-7f);
    }
}

TEST_CASE(sumi_step_edge_strength_peaks_at_the_boundary) {
    const std::vector<Vec3> image = step_image(8, 4);
    const std::vector<f32> strength = edge_strength(image, 8, 4);
    REQUIRE(strength.size() == 32);
    // A full black->white step responds 1.0 (4/4) at both boundary columns.
    CHECK_NEAR(strength[static_cast<usize>(1 * 8 + 3)], 1.0, 1e-6);
    CHECK_NEAR(strength[static_cast<usize>(1 * 8 + 4)], 1.0, 1e-6);
    // Interior columns of each flat side see no gradient.
    CHECK_NEAR(strength[static_cast<usize>(1 * 8 + 0)], 0.0, 1e-7);
    CHECK_NEAR(strength[static_cast<usize>(1 * 8 + 7)], 0.0, 1e-7);
    CHECK_NEAR(strength[static_cast<usize>(1 * 8 + 1)], 0.0, 1e-7);
    CHECK_NEAR(strength[static_cast<usize>(1 * 8 + 6)], 0.0, 1e-7);
}

TEST_CASE(sumi_ink_edges_darken_only_at_the_edge) {
    const Vec3 ink{0.08f, 0.08f, 0.12f};
    std::vector<Vec3> image = step_image(8, 4);
    apply_ink_edges(image, 8, 4, ink, 1.0f);
    // White side of the boundary becomes ink at full luminance (= ink).
    check_near_vec(image[static_cast<usize>(1 * 8 + 4)], ink, 1e-6f);
    // Black side stays black (ink at luminance 0 is black).
    check_near_vec(image[static_cast<usize>(1 * 8 + 3)], Vec3{0, 0, 0}, 0.0f);
    // Away from the edge nothing changes.
    check_near_vec(image[static_cast<usize>(1 * 8 + 7)], Vec3{1, 1, 1}, 1e-7f);
    check_near_vec(image[static_cast<usize>(1 * 8 + 0)], Vec3{0, 0, 0}, 1e-7f);

    // Half scale blends halfway to ink on the white boundary.
    std::vector<Vec3> half = step_image(8, 4);
    apply_ink_edges(half, 8, 4, ink, 0.5f);
    const Vec3 expected = (Vec3{1, 1, 1} + ink) * 0.5f;
    check_near_vec(half[static_cast<usize>(1 * 8 + 4)], expected, 1e-6f);
}

TEST_CASE(sumi_guards) {
    CHECK(edge_strength({}, 0, 0).empty());
    CHECK(edge_strength({Vec3{1, 1, 1}}, 4, 4).empty());
    std::vector<Vec3> image{Vec3{0.5f, 0.5f, 0.5f}};
    apply_ink_edges(image, 4, 4, Vec3{0, 0, 0}, 1.0f);
    check_near_vec(image[0], Vec3{0.5f, 0.5f, 0.5f}, 1e-7f);
    apply_ink_edges(image, 1, 1, Vec3{0, 0, 0}, std::numeric_limits<f32>::quiet_NaN());
    check_near_vec(image[0], Vec3{0.5f, 0.5f, 0.5f}, 1e-7f);
}

} // namespace test_sumi

// ==== sway (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_sway {


namespace {

using namespace whale;
using namespace whale::sway;

bool in_plain_set(Curve curve) {
    // Back/Elastic/Bounce overshoot on purpose; everything else is monotonic.
    switch (curve) {
        case Curve::BackIn:
        case Curve::BackOut:
        case Curve::BackInOut:
        case Curve::BounceIn:
        case Curve::BounceOut:
        case Curve::BounceInOut:
        case Curve::ElasticIn:
        case Curve::ElasticOut:
        case Curve::ElasticInOut:
            return false;
        default:
            return true;
    }
}

f64 quadratic_in(f64 t) { return t * t; }
f64 cubic_in(f64 t) { return t * t * t; }

} // namespace

TEST_CASE(sway_all_curves_pin_their_endpoints) {
    CHECK(all_curves().size() == 32);
    for (const Curve curve : all_curves()) {
        CHECK_NEAR(apply(curve, 0.0), 0.0, 1e-12);
        CHECK_NEAR(apply(curve, 1.0), 1.0, 1e-12);
        CHECK_NEAR(apply(curve, -0.5), 0.0, 1e-12);
        CHECK_NEAR(apply(curve, 1.5), 1.0, 1e-12);
        CHECK_NEAR(apply(curve, std::numeric_limits<f64>::quiet_NaN()), 0.0, 1e-12);
    }
}

TEST_CASE(sway_names_round_trip_and_are_unique) {
    std::set<std::string> seen;
    for (const Curve curve : all_curves()) {
        const std::string_view name = name_of(curve);
        CHECK(!name.empty());
        CHECK(seen.insert(std::string(name)).second);
        const auto back = curve_from_name(name);
        REQUIRE(back.has_value());
        CHECK(*back == curve);
    }
    CHECK(name_of(Curve::Linear) == "linear");
    CHECK(name_of(Curve::CubicInOut) == "cubic_in_out");
    CHECK(!curve_from_name("cubic").has_value());
    CHECK(!curve_from_name("").has_value());
    CHECK(!curve_from_name("CubicInOut").has_value());
}

TEST_CASE(sway_known_midpoint_values) {
    CHECK_NEAR(apply(Curve::Linear, 0.37), 0.37, 1e-12);
    CHECK_NEAR(apply(Curve::QuadraticIn, 0.5), 0.25, 1e-12);
    CHECK_NEAR(apply(Curve::QuadraticOut, 0.5), 0.75, 1e-12);
    CHECK_NEAR(apply(Curve::CubicIn, 0.5), 0.125, 1e-12);
    CHECK_NEAR(apply(Curve::CubicOut, 0.5), 0.875, 1e-12);
    CHECK_NEAR(apply(Curve::SineInOut, 0.5), 0.5, 1e-12);
    CHECK_NEAR(apply(Curve::CircularOut, 0.5), std::sqrt(0.75), 1e-12);
    CHECK_NEAR(apply(Curve::ExponentialIn, 0.5), std::pow(2.0, -5.0), 1e-12);
    CHECK_NEAR(apply(Curve::ExponentialOut, 0.5), 1.0 - std::pow(2.0, -5.0), 1e-12);
    // Smootherstep at 1/4: t^3 (6t^2 - 15t + 10) = 0.103515625 exactly.
    CHECK_NEAR(apply(Curve::Smoothstep, 0.25), 0.103515625, 1e-12);
    CHECK_NEAR(apply(Curve::Smoothstep, 0.5), 0.5, 1e-12);
    // Every InOut curve passes through the centre.
    for (const Curve curve : all_curves()) {
        const std::string_view name = name_of(curve);
        const bool inout = name.size() >= 6 && name.substr(name.size() - 6) == "in_out";
        if (inout) {
            CHECK_NEAR(apply(curve, 0.5), 0.5, 1e-9);
        }
    }
}

TEST_CASE(sway_plain_curves_are_monotonic_and_bounded) {
    for (const Curve curve : all_curves()) {
        if (!in_plain_set(curve)) {
            continue;
        }
        f64 previous = apply(curve, 0.0);
        for (int step = 1; step <= 100; ++step) {
            const f64 value = apply(curve, static_cast<f64>(step) / 100.0);
            CHECK(value >= previous - 1e-12);
            CHECK(value >= -1e-12);
            CHECK(value <= 1.0 + 1e-12);
            previous = value;
        }
    }
}

TEST_CASE(sway_overshoot_curves_actually_overshoot) {
    // BackOut bulges past 1 before settling; ElasticOut rings around it.
    f64 back_max = 0.0;
    f64 elastic_peak = 0.0;
    for (int step = 0; step <= 1000; ++step) {
        const f64 t = static_cast<f64>(step) / 1000.0;
        back_max = std::max(back_max, apply(Curve::BackOut, t));
        elastic_peak = std::max(elastic_peak, apply(Curve::ElasticOut, t));
    }
    CHECK(back_max > 1.05);
    CHECK(back_max < 1.2);
    CHECK(elastic_peak > 1.3);
    // ElasticOut at t = 0.5 is 1 + sin(4.25 * 2pi/3) / 32 = 1.015625.
    CHECK_NEAR(apply(Curve::ElasticOut, 0.5), 1.015625, 1e-9);
    // BounceOut first touches 1 at t = 1/2.75.
    CHECK_NEAR(apply(Curve::BounceOut, 1.0 / 2.75), 1.0, 1e-9);
    // BackIn dips below zero early.
    CHECK(apply(Curve::BackIn, 0.2) < 0.0);
}

TEST_CASE(sway_combinators_rebuild_the_named_families) {
    for (int step = 0; step <= 20; ++step) {
        const f64 t = static_cast<f64>(step) / 20.0;
        CHECK_NEAR(flip_curve(&quadratic_in, t), apply(Curve::QuadraticOut, t), 1e-12);
        CHECK_NEAR(flip_curve(&cubic_in, t), apply(Curve::CubicOut, t), 1e-12);
        CHECK_NEAR(inout_curve(&quadratic_in, t), apply(Curve::QuadraticInOut, t), 1e-12);
        CHECK_NEAR(inout_curve(&cubic_in, t), apply(Curve::CubicInOut, t), 1e-12);
        // A null function behaves as the identity (linear).
        CHECK_NEAR(flip_curve(nullptr, t), t, 1e-12);
        CHECK_NEAR(inout_curve(nullptr, t), t, 1e-12);
        // Combinators clamp like apply().
        CHECK_NEAR(flip_curve(&quadratic_in, -1.0), 0.0, 1e-12);
        CHECK_NEAR(inout_curve(&quadratic_in, 2.0), 1.0, 1e-12);
    }
}

TEST_CASE(sway_in_out_symmetry_holds_for_plain_families) {
    // For the symmetric families, f(1 - t) == 1 - f(t).
    const Curve symmetric[] = {Curve::QuadraticInOut, Curve::CubicInOut, Curve::SineInOut,
                               Curve::CircularInOut, Curve::Smoothstep};
    for (const Curve curve : symmetric) {
        for (int step = 1; step < 20; ++step) {
            const f64 t = static_cast<f64>(step) / 20.0;
            CHECK_NEAR(apply(curve, 1.0 - t), 1.0 - apply(curve, t), 1e-9);
        }
    }
}

} // namespace test_sway

// ==== terrace (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_terrace {


namespace {

using namespace whale;
using namespace whale::terrace;

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

f32 srgb_decode(f32 display) {
    if (display <= 0.04045f) {
        return display / 12.92f;
    }
    return std::pow((display + 0.055f) / 1.055f, 2.4f);
}

} // namespace

TEST_CASE(terrace_quantize_level_steps) {
    CHECK_NEAR(quantize_level(0.0f, 4), 0.0, 1e-7);
    CHECK_NEAR(quantize_level(1.0f, 4), 1.0, 1e-7);
    CHECK_NEAR(quantize_level(0.1f, 4), 0.0, 1e-7);
    CHECK_NEAR(quantize_level(0.2f, 4), 1.0f / 3.0f, 1e-7);
    CHECK_NEAR(quantize_level(0.5f, 4), 2.0f / 3.0f, 1e-7);
    CHECK_NEAR(quantize_level(0.9f, 4), 1.0, 1e-7);
    // Two levels: the midpoint rounds up.
    CHECK_NEAR(quantize_level(0.49f, 2), 0.0, 1e-7);
    CHECK_NEAR(quantize_level(0.5f, 2), 1.0, 1e-7);
    // Identity below 2 levels; input saturates.
    CHECK_NEAR(quantize_level(0.37f, 1), 0.37, 1e-7);
    CHECK_NEAR(quantize_level(1.7f, 4), 1.0, 1e-7);
    CHECK_NEAR(quantize_level(-0.5f, 4), 0.0, 1e-7);
}

TEST_CASE(terrace_posterize_color_bands_in_display_space) {
    // Black and white are fixed points at any level count.
    check_near_vec(posterize_color(Vec3{0, 0, 0}, 4), Vec3{0, 0, 0}, 1e-7f);
    check_near_vec(posterize_color(Vec3{1, 1, 1}, 4), Vec3{1, 1, 1}, 1e-7f);
    check_near_vec(posterize_color(Vec3{1, 1, 1}, 2), Vec3{1, 1, 1}, 1e-7f);

    // Mid-grey linear 0.5 -> display ~0.735 -> 4 levels rounds to 2/3.
    const f32 expected_mid = srgb_decode(2.0f / 3.0f);
    check_near_vec(posterize_color(Vec3{0.5f, 0.5f, 0.5f}, 4),
                   Vec3{expected_mid, expected_mid, expected_mid}, 1e-6f);

    // 0.06 linear is ~0.27 display, landing on the first band above black.
    const Vec3 posterized = posterize_color(Vec3{0.06f, 0.06f, 0.06f}, 4);
    CHECK_NEAR(posterized.x, srgb_decode(1.0f / 3.0f), 1e-6);

    // Channels quantize independently.
    const Vec3 mixed = posterize_color(Vec3{0.0f, 0.5f, 1.0f}, 4);
    CHECK_NEAR(mixed.x, 0.0, 1e-7);
    CHECK_NEAR(mixed.y, expected_mid, 1e-6);
    CHECK_NEAR(mixed.z, 1.0, 1e-7);

    // Levels < 2 saturates but does not band.
    check_near_vec(posterize_color(Vec3{0.3f, 0.6f, 2.0f}, 1), Vec3{0.3f, 0.6f, 1.0f}, 1e-7f);
}

TEST_CASE(terrace_posterize_luminance_preserves_hue) {
    const Vec3 color{0.8f, 0.2f, 0.1f};
    const Vec3 out = posterize_luminance(color, 4);
    // Ratios between channels survive: only the overall scale changes.
    CHECK_NEAR(out.x / out.y, color.x / color.y, 1e-5);
    CHECK_NEAR(out.z / out.y, color.z / color.y, 1e-5);
    // Black stays black; white stays white.
    check_near_vec(posterize_luminance(Vec3{0, 0, 0}, 4), Vec3{0, 0, 0}, 1e-7f);
    check_near_vec(posterize_luminance(Vec3{1, 1, 1}, 4), Vec3{1, 1, 1}, 1e-7f);
    // The output luminance is itself a posterized value.
    const f32 out_lum = 0.2126f * out.x + 0.7152f * out.y + 0.0722f * out.z;
    const f32 in_lum = 0.2126f * color.x + 0.7152f * color.y + 0.0722f * color.z;
    const f32 in_display =
        in_lum <= 0.0031308f ? in_lum * 12.92f : std::pow(in_lum, 1.0f / 2.4f) * 1.055f - 0.055f;
    const f32 expected_lum = srgb_decode(quantize_level(in_display, 4));
    CHECK_NEAR(out_lum, expected_lum, 1e-5);
}

TEST_CASE(terrace_image_forms_and_guards) {
    std::vector<Vec3> image{Vec3{0, 0, 0}, Vec3{0.5f, 0.5f, 0.5f}, Vec3{1, 1, 1}, Vec3{0.02f, 0.4f, 0.9f}};
    posterize_image(image, 2, 2, 4);
    check_near_vec(image[0], Vec3{0, 0, 0}, 1e-7f);
    check_near_vec(image[2], Vec3{1, 1, 1}, 1e-7f);
    CHECK_NEAR(image[1].x, srgb_decode(2.0f / 3.0f), 1e-6);

    std::vector<Vec3> lum{Vec3{0.8f, 0.2f, 0.1f}, Vec3{0, 0, 0}};
    posterize_luminance_image(lum, 2, 1, 4);
    check_near_vec(lum[1], Vec3{0, 0, 0}, 1e-7f);
    CHECK(lum[0].x > 0.0f);

    // Size mismatch leaves the buffer untouched.
    std::vector<Vec3> guarded{Vec3{0.33f, 0.33f, 0.33f}};
    const Vec3 before = guarded[0];
    posterize_image(guarded, 4, 4, 4);
    check_near_vec(guarded[0], before, 0.0f);
    posterize_luminance_image(guarded, 0, 0, 4);
    check_near_vec(guarded[0], before, 0.0f);
}

} // namespace test_terrace

// ==== trail (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_trail {


namespace {

using namespace whale;
using namespace whale::braid;
using whale::trail::Path;
// whale::trail::Error/ErrorCode are spelled out where used below: this file
// also opens whale::braid, which has its own Error/ErrorCode.

Value sample_tree() {
    Value inventory = Value::list(Value::List{
        Value::table(Value::Table{}),
        Value::table(Value::Table{}),
    });
    CHECK(inventory.as_list().size() == 2);
    CHECK(inventory.as_list()[0].set("id", Value::text("sword")));
    CHECK(inventory.as_list()[0].set("qty", Value::integer(1)));
    CHECK(inventory.as_list()[1].set("id", Value::text("shield")));

    Value player = Value::table(Value::Table{});
    CHECK(player.set("name", Value::text("niaow")));
    CHECK(player.set("hp", Value::integer(42)));
    CHECK(player.set("inventory", std::move(inventory)));

    Value root = Value::table(Value::Table{});
    CHECK(root.set("player", std::move(player)));
    CHECK(root.set("version", Value::integer(3)));
    CHECK(root.set("scores", Value::list(Value::List{
                                 Value::integer(10), Value::integer(20), Value::integer(30)})));
    return root;
}

const Value* must_get(const Value& root, const char* text) {
    const Value* value = whale::trail::get(root, text);
    CHECK(value != nullptr);
    return value;
}

} // namespace

TEST_CASE(trail_resolves_names_indexes_and_the_root) {
    const Value root = sample_tree();

    CHECK(must_get(root, "") == &root);
    CHECK(must_get(root, "version")->as_int() == 3);
    CHECK(must_get(root, "player.name")->as_text() == "niaow");
    CHECK(must_get(root, "player.inventory[0].id")->as_text() == "sword");
    CHECK(whale::trail::get(root, "player.inventory[1].qty") == nullptr);
    CHECK(must_get(root, "scores[2]")->as_int() == 30);
    // Negative indexes count back from the end.
    CHECK(must_get(root, "scores[-1]")->as_int() == 30);
    CHECK(must_get(root, "scores[-3]")->as_int() == 10);
    CHECK(must_get(root, "scores[-0]")->as_int() == 10);
}

TEST_CASE(trail_misses_return_nullptr) {
    const Value root = sample_tree();
    CHECK(whale::trail::get(root, "npc") == nullptr);                    // missing key
    CHECK(whale::trail::get(root, "player.inventory[9]") == nullptr);    // past the end
    CHECK(whale::trail::get(root, "scores[-4]") == nullptr);             // before the start
    CHECK(whale::trail::get(root, "player.name[0]") == nullptr);         // index into text
    CHECK(whale::trail::get(root, "scores.hp") == nullptr);              // name into a list
    CHECK(whale::trail::get(root, "player..name") == nullptr);           // parse error
    CHECK(whale::trail::get(root, "player.inventory[*]") == nullptr);    // wildcard, single resolve
}

TEST_CASE(trail_wildcard_collects_every_match_in_order) {
    const Value root = sample_tree();

    const Path ids = Path::parse("player.inventory[*].id").value();
    CHECK(ids.has_wildcard());
    const std::vector<const Value*> found = ids.resolve_all(root);
    REQUIRE(found.size() == 2);
    CHECK(found[0]->as_text() == "sword");
    CHECK(found[1]->as_text() == "shield");

    // Branches whose later steps miss are pruned, not fatal.
    const Path quantities = Path::parse("player.inventory[*].qty").value();
    const std::vector<const Value*> qtys = quantities.resolve_all(root);
    REQUIRE(qtys.size() == 1);
    CHECK(qtys[0]->as_int() == 1);

    // Wildcard over a root list, and over a table's values.
    const Value list = Value::list(Value::List{Value::integer(1), Value::integer(2)});
    const Path any = Path::parse("[*]").value();
    CHECK(any.resolve_all(list).size() == 2);
    CHECK(any.resolve_all(root).size() == 3); // player, scores, version (table order)

    // Wildcard against a scalar fans out to nothing.
    const Value scalar = Value::integer(7);
    CHECK(any.resolve_all(scalar).empty());
}

TEST_CASE(trail_mutable_resolve_writes_through) {
    Value root = sample_tree();
    const Path hp = Path::parse("player.hp").value();
    Value* slot = hp.resolve(root);
    REQUIRE(slot != nullptr);
    *slot = Value::integer(41);
    CHECK(must_get(root, "player.hp")->as_int() == 41);

    const Path scores = Path::parse("scores[*]").value();
    const std::vector<Value*> all = scores.resolve_all(root);
    REQUIRE(all.size() == 3);
    *all[0] = Value::integer(11);
    CHECK(must_get(root, "scores[0]")->as_int() == 11);
}

TEST_CASE(trail_parse_reports_the_first_bad_byte) {
    const struct {
        const char* text;
        whale::trail::ErrorCode code;
        usize offset;
    } cases[] = {
        {".a", whale::trail::ErrorCode::EmptySegment, 0},
        {"a.", whale::trail::ErrorCode::EmptySegment, 2},
        {"a..b", whale::trail::ErrorCode::EmptySegment, 2},
        {"9lives", whale::trail::ErrorCode::BadNameStart, 0},
        {"a b", whale::trail::ErrorCode::BadNameStart, 1},
        {"a[", whale::trail::ErrorCode::UnterminatedBracket, 1},
        {"a[1", whale::trail::ErrorCode::UnterminatedBracket, 1},
        {"a[]", whale::trail::ErrorCode::BadIndex, 2},
        {"a[x]", whale::trail::ErrorCode::BadIndex, 2},
        {"a[-]", whale::trail::ErrorCode::BadIndex, 3},
        {"a[1 ]", whale::trail::ErrorCode::BadIndex, 3},
        {"a[99999999999999999999]", whale::trail::ErrorCode::BadIndex, 20},
        {"a[1]b", whale::trail::ErrorCode::ExpectedSeparator, 4},
    };
    for (const auto& test_case : cases) {
        whale::trail::Error error;
        const auto parsed = Path::parse(test_case.text, &error);
        CHECK(!parsed.has_value());
        CHECK(error.code == test_case.code);
        CHECK(error.offset == test_case.offset);
    }
}

TEST_CASE(trail_parse_accepts_the_full_grammar) {
    const struct {
        const char* text;
        usize segments;
        bool wildcard;
    } cases[] = {
        {"", 0, false},
        {"a", 1, false},
        {"a_b-c9", 1, false},
        {"_x", 1, false},
        {"a.b.c", 3, false},
        {"[0]", 1, false},
        {"a[0][1]", 3, false},
        {"a[-12]", 2, false},
        {"a.[0]", 2, false}, // a bracket segment may also follow a dot
        {"[*]", 1, true},
        {"a[*].b[2]", 4, true},
    };
    for (const auto& test_case : cases) {
        const auto parsed = Path::parse(test_case.text);
        REQUIRE(parsed.has_value());
        CHECK(parsed->segment_count() == test_case.segments);
        CHECK(parsed->has_wildcard() == test_case.wildcard);
        CHECK(parsed->source() == test_case.text);
    }
}

} // namespace test_trail

// ==== triplanar (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_triplanar {


namespace {

using namespace whale;
using namespace whale::triplanar;

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

} // namespace

TEST_CASE(triplanar_weights_axis_aligned_faces) {
    check_near_vec(triplanar_weights(Vec3{0, 1, 0}, 4.0f), Vec3{0, 1, 0}, 1e-7f);
    check_near_vec(triplanar_weights(Vec3{1, 0, 0}, 4.0f), Vec3{1, 0, 0}, 1e-7f);
    check_near_vec(triplanar_weights(Vec3{0, 0, -1}, 8.0f), Vec3{0, 0, 1}, 1e-7f);
    // Unnormalized normals work the same.
    check_near_vec(triplanar_weights(Vec3{0, 7, 0}, 2.0f), Vec3{0, 1, 0}, 1e-7f);
}

TEST_CASE(triplanar_weights_diagonal_and_sharpness) {
    // Equal components: equal weights at any sharpness.
    for (const f32 sharpness : {0.0f, 1.0f, 4.0f, 12.0f}) {
        check_near_vec(triplanar_weights(Vec3{1, 1, 1}, sharpness),
                       Vec3{1.0f / 3.0f, 1.0f / 3.0f, 1.0f / 3.0f}, 1e-6f);
    }
    // Sharpness 1: weights proportional to |n|.
    check_near_vec(triplanar_weights(Vec3{0.8f, 0.6f, 0}, 1.0f),
                   Vec3{0.8f / 1.4f, 0.6f / 1.4f, 0}, 1e-6f);
    // Sharpness 8 concentrates on the dominant axis.
    const f32 dominant = std::pow(0.8f, 8.0f) / (std::pow(0.8f, 8.0f) + std::pow(0.6f, 8.0f));
    CHECK_NEAR(triplanar_weights(Vec3{0.8f, 0.6f, 0}, 8.0f).x, dominant, 1e-6);
    CHECK(triplanar_weights(Vec3{0.8f, 0.6f, 0}, 8.0f).x >
          triplanar_weights(Vec3{0.8f, 0.6f, 0}, 1.0f).x);
    // Weights always sum to 1 (or fall back to thirds when degenerate).
    const Vec3 weights = triplanar_weights(Vec3{0.3f, -0.5f, 0.2f}, 3.0f);
    CHECK_NEAR(weights.x + weights.y + weights.z, 1.0, 1e-6);
    check_near_vec(triplanar_weights(Vec3{0, 0, 0}, 4.0f), Vec3{1.0f / 3.0f, 1.0f / 3.0f, 1.0f / 3.0f},
                   1e-7f);
}

TEST_CASE(triplanar_sample_blends_axis_colours) {
    // Sampler paints each axis a primary colour.
    const Sampler axis_colours = [](int axis, f32, f32) {
        if (axis == 0) {
            return Vec3{1, 0, 0};
        }
        if (axis == 1) {
            return Vec3{0, 1, 0};
        }
        return Vec3{0, 0, 1};
    };
    check_near_vec(sample_triplanar(Vec3{0, 1, 0}, Vec3{1, 2, 3}, 1.0f, 4.0f, axis_colours),
                   Vec3{0, 1, 0}, 1e-7f);
    check_near_vec(sample_triplanar(Vec3{1, 1, 1}, Vec3{1, 2, 3}, 1.0f, 4.0f, axis_colours),
                   Vec3{1.0f / 3.0f, 1.0f / 3.0f, 1.0f / 3.0f}, 1e-6f);
    // Empty sampler is black, never a crash.
    check_near_vec(sample_triplanar(Vec3{0, 1, 0}, Vec3{0, 0, 0}, 1.0f, 4.0f, Sampler{}),
                   Vec3{0, 0, 0}, 1e-7f);
}

TEST_CASE(triplanar_sample_passes_scaled_axis_coordinates) {
    struct Call {
        int axis;
        f32 u;
        f32 v;
    };
    std::vector<Call> calls;
    const Sampler recorder = [&](int axis, f32 u, f32 v) {
        calls.push_back(Call{axis, u, v});
        return Vec3{0, 0, 0};
    };
    // Diagonal normal: all three axes sampled. Position (2, 5, 11), scale 0.5.
    (void)sample_triplanar(Vec3{1, 1, 1}, Vec3{2, 5, 11}, 0.5f, 2.0f, recorder);
    REQUIRE(calls.size() == 3);
    CHECK(calls[0].axis == 0);
    CHECK_NEAR(calls[0].u, 5.5, 1e-7); // z * scale
    CHECK_NEAR(calls[0].v, 2.5, 1e-7); // y * scale
    CHECK(calls[1].axis == 1);
    CHECK_NEAR(calls[1].u, 1.0, 1e-7); // x * scale
    CHECK_NEAR(calls[1].v, 5.5, 1e-7); // z * scale
    CHECK(calls[2].axis == 2);
    CHECK_NEAR(calls[2].u, 1.0, 1e-7); // x * scale
    CHECK_NEAR(calls[2].v, 2.5, 1e-7); // y * scale

    // Axis-aligned normal samples only the dominant plane.
    calls.clear();
    (void)sample_triplanar(Vec3{0, 1, 0}, Vec3{2, 5, 11}, 0.5f, 4.0f, recorder);
    REQUIRE(calls.size() == 1);
    CHECK(calls[0].axis == 1);
}

} // namespace test_triplanar

// ==== tween (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_tween {


namespace {

using namespace whale;
using namespace whale::tween;

} // namespace

TEST_CASE(tween_single_value_progression) {
    Tween tween;
    tween.from = 0.0;
    tween.to = 10.0;
    tween.duration = 2.0;
    CHECK_NEAR(tween.value(), 0.0, 1e-12);
    CHECK(!tween.tick(0.5));
    CHECK_NEAR(tween.value(), 2.5, 1e-12);
    CHECK(!tween.tick(0.5));
    CHECK_NEAR(tween.value(), 5.0, 1e-12);
    CHECK(tween.tick(1.0)); // finishing tick reports true exactly once
    CHECK_NEAR(tween.value(), 10.0, 1e-12);
    CHECK(!tween.tick(1.0));
    CHECK_NEAR(tween.value(), 10.0, 1e-12);
}

TEST_CASE(tween_delay_and_easing) {
    Tween tween;
    tween.from = 0.0;
    tween.to = 1.0;
    tween.duration = 1.0;
    tween.delay = 0.5;
    tween.curve = sway::Curve::QuadraticIn;
    CHECK_NEAR(tween.value(), 0.0, 1e-12);
    CHECK(!tween.tick(0.25));
    CHECK_NEAR(tween.value(), 0.0, 1e-12); // still in delay
    CHECK(!tween.tick(0.75));              // local = 0.5 -> quadratic 0.25
    CHECK_NEAR(tween.value(), 0.25, 1e-12);
    CHECK(tween.tick(0.5));
    CHECK_NEAR(tween.value(), 1.0, 1e-12);
}

TEST_CASE(tween_zero_duration_finishes_after_delay) {
    Tween tween;
    tween.duration = 0.0;
    tween.delay = 0.25;
    CHECK(!tween.tick(0.1));
    CHECK_NEAR(tween.value(), 0.0, 1e-12);
    CHECK(tween.tick(0.2));
    CHECK(tween.value() == tween.to);
}

TEST_CASE(tweens_manager_updates_and_completes_once) {
    Tweener tweener;
    std::vector<f64> seen;
    int completions = 0;
    Tween quick;
    quick.duration = 0.5;
    const Tweener::Handle handle = tweener.add(
        quick, [&seen](f64 v) { seen.push_back(v); }, [&completions] { ++completions; });
    CHECK(handle != Tweener::kInvalidHandle);
    CHECK(tweener.active_count() == 1);
    CHECK(tweener.tick(0.25) == 1);
    CHECK(completions == 0);
    CHECK(tweener.tick(0.25) == 1);
    CHECK(completions == 1);
    CHECK(tweener.active_count() == 0);
    CHECK(seen.size() == 2);
    CHECK_NEAR(seen[0], 0.5, 1e-12);
    CHECK_NEAR(seen[1], 1.0, 1e-12);
    // Further ticks do nothing.
    CHECK(tweener.tick(1.0) == 0);
    CHECK(completions == 1);
}

TEST_CASE(tweens_cancel_and_clear) {
    Tweener tweener;
    int updates = 0;
    Tween tween;
    const Tweener::Handle handle = tweener.add(tween, [&updates](f64) { ++updates; });
    CHECK(tweener.cancel(handle));
    CHECK(!tweener.cancel(handle));
    CHECK(tweener.tick(0.1) == 0);
    CHECK(updates == 0);

    (void)tweener.add(tween, [&updates](f64) { ++updates; });
    (void)tweener.add(tween, [&updates](f64) { ++updates; });
    CHECK(tweener.active_count() == 2);
    tweener.clear();
    CHECK(tweener.active_count() == 0);
    CHECK(tweener.tick(0.1) == 0);
    CHECK(updates == 0);
}

TEST_CASE(tweens_callbacks_can_cancel_and_add) {
    Tweener tweener;
    std::vector<int> order;
    Tweener::Handle victim = Tweener::kInvalidHandle;
    Tween probe;
    probe.duration = 10.0;
    bool sabotaged = false;
    auto first = tweener.add(probe, [&](f64) {
        order.push_back(1);
        if (!sabotaged) {
            sabotaged = true;
            CHECK(tweener.cancel(victim)); // victim never runs
            (void)tweener.add(probe, [&](f64) { order.push_back(3); }); // waits a tick
        }
    });
    victim = tweener.add(probe, [&](f64) { order.push_back(2); });
    (void)first;

    CHECK(tweener.tick(0.1) == 1);
    REQUIRE(order.size() == 1);
    CHECK(order[0] == 1);
    order.clear();
    CHECK(tweener.tick(0.1) == 2); // first + the newly added one
    REQUIRE(order.size() == 2);
    CHECK(order[0] == 1 && order[1] == 3);
}

} // namespace test_tween

// ==== ukiyo (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_ukiyo {


namespace {

using namespace whale;
using namespace whale::ukiyo;

constexpr f32 kPi = 3.14159265358979323846f;

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

} // namespace

TEST_CASE(ukiyo_wrap_dot_lifts_the_terminator) {
    CHECK_NEAR(wrap_dot(1.0f, 0.0f), 1.0, 1e-7);
    CHECK_NEAR(wrap_dot(0.0f, 0.0f), 0.0, 1e-7);
    CHECK_NEAR(wrap_dot(-1.0f, 0.0f), 0.0, 1e-7);
    // Half-lambert: (0 + 0.5) / 1.5 = 1/3; the back-facing edge reaches 0.
    CHECK_NEAR(wrap_dot(0.0f, 0.5f), 1.0f / 3.0f, 1e-7);
    CHECK_NEAR(wrap_dot(-0.5f, 0.5f), 0.0, 1e-7);
    CHECK_NEAR(wrap_dot(-0.25f, 0.5f), 0.25f / 1.5f, 1e-7);
    // Wrap clamps to [0, 1].
    CHECK_NEAR(wrap_dot(0.0f, 9.0f), wrap_dot(0.0f, 1.0f), 1e-7);
    CHECK_NEAR(wrap_dot(std::numeric_limits<f32>::quiet_NaN(), 0.5f), 0.5f / 1.5f, 1e-7);
}

TEST_CASE(ukiyo_banded_steps_with_hard_and_soft_edges) {
    // Three hard levels: 0, 0.5, 1 with steps at 0.25 and 0.75.
    CHECK_NEAR(banded(0.0f, 3, 0.0f), 0.0, 1e-7);
    CHECK_NEAR(banded(0.24f, 3, 0.0f), 0.0, 1e-7);
    CHECK_NEAR(banded(0.26f, 3, 0.0f), 0.5, 1e-7);
    CHECK_NEAR(banded(0.74f, 3, 0.0f), 0.5, 1e-7);
    CHECK_NEAR(banded(0.76f, 3, 0.0f), 1.0, 1e-7);
    CHECK_NEAR(banded(1.0f, 3, 0.0f), 1.0, 1e-7);
    // Two levels step at the centre.
    CHECK_NEAR(banded(0.49f, 2, 0.0f), 0.0, 1e-7);
    CHECK_NEAR(banded(0.51f, 2, 0.0f), 1.0, 1e-7);
    // One band is a single soft step at the centre.
    CHECK_NEAR(banded(0.0f, 1, 0.0f), 0.0, 1e-7);
    CHECK_NEAR(banded(1.0f, 1, 0.0f), 1.0, 1e-7);
    CHECK_NEAR(banded(0.5f, 1, 0.25f), 0.5, 1e-7);
    // Degenerate band counts behave as one band.
    CHECK_NEAR(banded(0.9f, 0, 0.0f), 1.0, 1e-7);
    CHECK_NEAR(banded(0.1f, -3, 0.0f), 0.0, 1e-7);
}

TEST_CASE(ukiyo_banded_soft_edges_are_smooth_and_bounded) {
    for (const int bands : {2, 3, 5, 8}) {
        f32 previous = banded(0.0f, bands, 0.3f);
        CHECK(previous >= 0.0f && previous <= 1.0f);
        for (int step = 1; step <= 200; ++step) {
            const f32 value = banded(static_cast<f32>(step) / 200.0f, bands, 0.3f);
            CHECK(value >= previous - 1e-7f); // monotonic
            CHECK(value >= 0.0f && value <= 1.0f);
            previous = value;
        }
        CHECK_NEAR(previous, 1.0, 1e-7);
    }
    // Fully soft (0.5) passes through the level midpoints.
    CHECK_NEAR(banded(0.5f, 3, 0.5f), 0.5, 1e-7);
    // Fully soft two-band at the centre is the midpoint value.
    CHECK_NEAR(banded(0.5f, 2, 0.5f), 0.5, 1e-7);
}

TEST_CASE(ukiyo_gooch_blends_cool_to_warm) {
    const Vec3 albedo{0.8f, 0.8f, 0.8f};
    const Vec3 cool{0.3f, 0.4f, 0.9f};
    const Vec3 warm{1.0f, 0.9f, 0.7f};
    check_near_vec(gooch_shading(albedo, -1.0f, cool, warm), albedo * cool, 1e-7f);
    check_near_vec(gooch_shading(albedo, 1.0f, cool, warm), albedo * warm, 1e-7f);
    check_near_vec(gooch_shading(albedo, 0.0f, cool, warm),
                   albedo * Vec3{0.65f, 0.65f, 0.8f}, 1e-7f);
    // Beyond-range cosines clamp to the ends.
    check_near_vec(gooch_shading(albedo, 5.0f, cool, warm), albedo * warm, 1e-7f);
}

TEST_CASE(ukiyo_rim_and_cel_specular_factors) {
    CHECK_NEAR(rim_factor(1.0f, 3.0f), 0.0, 1e-7);
    CHECK_NEAR(rim_factor(0.0f, 3.0f), 1.0, 1e-7);
    CHECK_NEAR(rim_factor(0.5f, 2.0f), 0.25, 1e-7);
    CHECK_NEAR(rim_factor(0.0f, 0.0f), 1.0, 1e-7);

    CHECK_NEAR(cel_specular_factor(1.0f, 32.0f, 0.08f), 1.0, 1e-7);
    CHECK_NEAR(cel_specular_factor(0.0f, 32.0f, 0.08f), 0.0, 1e-7);
    // pow(0.5, 1) = 0.5 sits at the threshold centre.
    CHECK_NEAR(cel_specular_factor(0.5f, 1.0f, 0.2f), 0.5, 1e-6);
    // Hard edge: below the powered threshold is 0, above is 1.
    CHECK_NEAR(cel_specular_factor(0.9f, 8.0f, 0.0f), 0.0, 1e-7); // 0.9^8 = 0.43 < 0.5
    CHECK_NEAR(cel_specular_factor(0.99f, 8.0f, 0.0f), 1.0, 1e-7);
}

TEST_CASE(ukiyo_shade_toon_lit_shadow_specular_and_rim) {
    const Vec3 albedo{0.5f, 0.25f, 0.125f};
    ToonLight light;
    light.color = Vec3{1.0f, 1.0f, 1.0f};
    light.shadow_tint = Vec3{0.35f, 0.38f, 0.55f};
    light.wrap = 0.0f;
    light.bands = 2;
    light.band_softness = 0.0f;

    // Fully lit: plain albedo.
    check_near_vec(shade_toon(albedo, light, 1.0f, 1.0f, 0.0f), albedo, 1e-7f);
    // Fully shadowed: albedo times the coloured shadow tint.
    check_near_vec(shade_toon(albedo, light, -1.0f, 1.0f, 0.0f), albedo * light.shadow_tint, 1e-7f);

    // Specular appears in the lit band...
    light.specular_color = Vec3{1.0f, 1.0f, 1.0f};
    const Vec3 lit = shade_toon(albedo, light, 1.0f, 1.0f, 1.0f);
    check_near_vec(lit, albedo + Vec3{1, 1, 1}, 1e-7f);
    // ...but never floats in the shadow band, even at NdotH = 1.
    check_near_vec(shade_toon(albedo, light, -1.0f, 1.0f, 1.0f), albedo * light.shadow_tint, 1e-7f);
    light.specular_color = Vec3{0, 0, 0};

    // Rim adds at the silhouette regardless of the diffuse band.
    light.rim_color = Vec3{1.0f, 0.0f, 0.0f};
    light.rim_strength = 1.0f;
    light.rim_power = 2.0f;
    check_near_vec(shade_toon(albedo, light, -1.0f, 0.0f, 0.0f),
                   albedo * light.shadow_tint + Vec3{1.0f, 0.0f, 0.0f}, 1e-7f);
    // Facing the viewer there is no rim.
    check_near_vec(shade_toon(albedo, light, 1.0f, 1.0f, 0.0f), albedo, 1e-7f);
}

TEST_CASE(ukiyo_outline_offset_keeps_constant_screen_width) {
    // 90 degree vertical fov, 1000px tall, 2px outline at 10 m: tan(45)=1.
    CHECK_NEAR(outline_offset(10.0f, kPi * 0.5f, 1000.0f, 2.0f), 0.04, 1e-7);
    // Doubling distance doubles the world offset (same pixels on screen).
    CHECK_NEAR(outline_offset(20.0f, kPi * 0.5f, 1000.0f, 2.0f), 0.08, 1e-7);
    // Doubling resolution halves it.
    CHECK_NEAR(outline_offset(10.0f, kPi * 0.5f, 2000.0f, 2.0f), 0.02, 1e-7);
    // Degenerate inputs are a clean zero.
    CHECK_NEAR(outline_offset(0.0f, kPi * 0.5f, 1000.0f, 2.0f), 0.0, 1e-9);
    CHECK_NEAR(outline_offset(10.0f, 0.0f, 1000.0f, 2.0f), 0.0, 1e-9);
    CHECK_NEAR(outline_offset(10.0f, kPi * 0.5f, 0.0f, 2.0f), 0.0, 1e-9);
    CHECK_NEAR(outline_offset(-5.0f, kPi * 0.5f, 1000.0f, 2.0f), 0.0, 1e-9);
    CHECK_NEAR(outline_offset(std::numeric_limits<f32>::quiet_NaN(), kPi * 0.5f, 1000.0f, 2.0f), 0.0,
               1e-9);
}

} // namespace test_ukiyo

// ==== umbra (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_umbra {


namespace {

using namespace whale;
using namespace whale::umbra;

} // namespace

TEST_CASE(umbra_penumbra_width_formula) {
    // R * (receiver - blocker) / blocker
    CHECK_NEAR(penumbra_width(0.5f, 2.0f, 4.0f), 0.5f, 1e-7);
    CHECK_NEAR(penumbra_width(0.5f, 2.0f, 6.0f), 1.0f, 1e-7);
    CHECK_NEAR(penumbra_width(1.0f, 1.0f, 2.0f), 1.0f, 1e-7);
    CHECK_NEAR(penumbra_width(0.25f, 4.0f, 5.0f), 0.0625f, 1e-7);
}

TEST_CASE(umbra_contact_is_hard_and_far_is_soft) {
    CHECK_NEAR(penumbra_width(1.0f, 3.0f, 3.0f), 0.0, 1e-7); // at contact
    CHECK_NEAR(penumbra_width(1.0f, 3.0f, 2.0f), 0.0, 1e-7); // blocker behind receiver
    CHECK_NEAR(penumbra_width(0.0f, 1.0f, 10.0f), 0.0, 1e-7); // point light
    // Monotone widening as the receiver recedes from a fixed blocker.
    f32 previous = penumbra_width(0.5f, 2.0f, 2.0f);
    for (f32 receiver = 2.5f; receiver <= 12.0f; receiver += 0.5f) {
        const f32 width = penumbra_width(0.5f, 2.0f, receiver);
        CHECK(width >= previous);
        previous = width;
    }
    // A blocker twice as far (same gap) halves the width.
    CHECK_NEAR(penumbra_width(0.5f, 4.0f, 6.0f) * 2.0f, penumbra_width(0.5f, 2.0f, 4.0f), 1e-6);
}

TEST_CASE(umbra_softness_and_texel_scaling) {
    // width 0.5 with ceiling 1.0 -> 0.5 softness.
    CHECK_NEAR(shadow_softness(0.5f, 2.0f, 4.0f, 1.0f), 0.5, 1e-7);
    CHECK_NEAR(shadow_softness(0.5f, 2.0f, 4.0f, 0.25f), 1.0, 1e-7); // saturates
    CHECK_NEAR(shadow_softness(0.5f, 2.0f, 2.0f, 1.0f), 0.0, 1e-7);  // contact
    CHECK_NEAR(shadow_softness(0.5f, 2.0f, 4.0f, 0.0f), 0.0, 1e-7);  // degenerate ceiling
    CHECK_NEAR(shadow_softness(0.5f, 2.0f, 4.0f, -3.0f), 0.0, 1e-7);

    CHECK_NEAR(shadow_radius_texels(0.5f, 0.1f), 5.0, 1e-6);
    CHECK_NEAR(shadow_radius_texels(0.5f, 0.0f), 0.5, 1e-7);
    CHECK_NEAR(shadow_radius_texels(-1.0f, 0.25f), 0.0, 1e-7);

    const Vec2 scaled = scaled_tap_offset(Vec2{0.5f, -0.25f}, 4.0f);
    CHECK_NEAR(scaled.x, 2.0, 1e-7);
    CHECK_NEAR(scaled.y, -1.0, 1e-7);
    CHECK_NEAR(scaled_tap_offset(Vec2{1, 1}, -2.0f).x, 0.0, 1e-7);
}

TEST_CASE(umbra_guards_stay_finite) {
    const f32 nan_value = std::numeric_limits<f32>::quiet_NaN();
    const f32 huge = std::numeric_limits<f32>::infinity();
    for (const f32 value : {nan_value, huge, -huge}) {
        CHECK(std::isfinite(penumbra_width(value, 2.0f, 4.0f)));
        CHECK(std::isfinite(penumbra_width(0.5f, value, 4.0f)));
        CHECK(std::isfinite(penumbra_width(0.5f, 2.0f, value)));
        CHECK(std::isfinite(shadow_softness(0.5f, 2.0f, 4.0f, value)));
        CHECK(std::isfinite(shadow_radius_texels(value, 0.1f)));
    }
    CHECK_NEAR(penumbra_width(-1.0f, 2.0f, 4.0f), 0.0, 1e-7);
    CHECK_NEAR(penumbra_width(0.5f, 0.0f, 4.0f), 0.0, 1e-7);
    CHECK_NEAR(penumbra_width(0.5f, -2.0f, 4.0f), 0.0, 1e-7);
}

} // namespace test_umbra

// ==== velvet (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_velvet {


namespace {

using namespace whale;
using namespace whale::velvet;

} // namespace

TEST_CASE(velvet_variance_from_mean_normal) {
    CHECK_NEAR(variance_from_mean_normal(Vec3{0, 0, 1}), 0.0, 1e-7);
    CHECK_NEAR(variance_from_mean_normal(Vec3{0, 0, 0}), 1.0, 1e-7);
    CHECK_NEAR(variance_from_mean_normal(Vec3{0.5f, 0, 0}), 0.75, 1e-7);
    // Over-length means clamp at zero variance, never negative.
    CHECK_NEAR(variance_from_mean_normal(Vec3{2, 0, 0}), 0.0, 1e-7);
    // Non-finite channels read as zero.
    CHECK_NEAR(variance_from_mean_normal(Vec3{std::numeric_limits<f32>::quiet_NaN(), 0, 1}), 0.0,
               1e-7);
}

TEST_CASE(velvet_zero_variance_is_identity) {
    for (const f32 roughness : {0.0f, 0.1f, 0.25f, 0.5f, 0.9f, 1.0f}) {
        CHECK_NEAR(filtered_roughness(roughness, 0.0f), roughness, 1e-6);
        CHECK_NEAR(specular_attenuation(roughness, 0.0f), 1.0, 1e-6);
    }
}

TEST_CASE(velvet_full_variance_goes_fully_rough) {
    for (const f32 roughness : {0.0f, 0.2f, 0.5f, 0.8f}) {
        CHECK_NEAR(filtered_roughness(roughness, 1.0f), 1.0, 1e-6);
    }
    // A mirror (roughness 0) loses its whole peak under full scatter.
    CHECK_NEAR(specular_attenuation(0.0f, 1.0f), 0.0, 1e-7);
    CHECK_NEAR(specular_attenuation(1.0f, 1.0f), 1.0, 1e-7);
}

TEST_CASE(velvet_midpoint_matches_the_formula) {
    // roughness 0.5 -> alpha^2 = 0.0625; variance 0.5 -> alpha'^2 =
    // 0.0625 + 0.5 * 0.9375 = 0.53125; roughness' = sqrt(sqrt(0.53125)).
    const f32 expected_roughness = std::sqrt(std::sqrt(0.53125f));
    CHECK_NEAR(filtered_roughness(0.5f, 0.5f), expected_roughness, 1e-6);
    CHECK_NEAR(specular_attenuation(0.5f, 0.5f), 0.0625f / 0.53125f, 1e-6);
}

TEST_CASE(velvet_monotonic_widening_and_dimming) {
    f32 previous_roughness = filtered_roughness(0.3f, 0.0f);
    f32 previous_attenuation = specular_attenuation(0.3f, 0.0f);
    for (int step = 1; step <= 20; ++step) {
        const f32 variance = static_cast<f32>(step) / 20.0f;
        const f32 roughness = filtered_roughness(0.3f, variance);
        const f32 attenuation = specular_attenuation(0.3f, variance);
        CHECK(roughness >= previous_roughness - 1e-7f);
        CHECK(roughness <= 1.0f);
        CHECK(attenuation <= previous_attenuation + 1e-7f);
        CHECK(attenuation >= 0.0f && attenuation <= 1.0f);
        previous_roughness = roughness;
        previous_attenuation = attenuation;
    }
    // Already-rough surfaces barely move.
    CHECK_NEAR(filtered_roughness(0.95f, 0.5f), 0.95f, 0.03);
    CHECK(specular_attenuation(0.95f, 0.5f) > 0.8f);
}

TEST_CASE(velvet_sanitizes_inputs) {
    const f32 nan_value = std::numeric_limits<f32>::quiet_NaN();
    CHECK(std::isfinite(filtered_roughness(nan_value, nan_value)));
    CHECK(std::isfinite(specular_attenuation(nan_value, 0.5f)));
    CHECK_NEAR(filtered_roughness(5.0f, -1.0f), 1.0, 1e-6);
    CHECK_NEAR(filtered_roughness(-2.0f, 0.0f), 0.0, 1e-6);
    CHECK_NEAR(specular_attenuation(0.5f, 99.0f), specular_attenuation(0.5f, 1.0f), 1e-7);
}

} // namespace test_velvet

// ==== vibrance (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_vibrance {


namespace {

using namespace whale;
using namespace whale::vibrance;

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

} // namespace

TEST_CASE(vibrance_hsl_round_trip) {
    const Vec3 colors[] = {Vec3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}, Vec3{0.2f, 0.5f, 0.8f},
                           Vec3{0.9f, 0.7f, 0.1f}, Vec3{0.5f, 0.5f, 0.5f}, Vec3{0, 0, 0}, Vec3{1, 1, 1},
                           Vec3{0.13f, 0.77f, 0.42f}};
    for (const Vec3& color : colors) {
        check_near_vec(hsl_to_rgb(rgb_to_hsl(color)), color, 1e-6f);
    }
    // Known anchors.
    CHECK_NEAR(rgb_to_hsl(Vec3{1, 0, 0}).hue, 0.0, 1e-6);
    CHECK_NEAR(rgb_to_hsl(Vec3{0, 1, 0}).hue, 120.0, 1e-6);
    CHECK_NEAR(rgb_to_hsl(Vec3{0, 0, 1}).hue, 240.0, 1e-6);
    CHECK_NEAR(rgb_to_hsl(Vec3{1, 1, 1}).saturation, 0.0, 1e-7);
    CHECK_NEAR(rgb_to_hsl(Vec3{1, 1, 1}).lightness, 1.0, 1e-7);
    CHECK_NEAR(rgb_to_hsl(Vec3{1, 0, 0}).lightness, 0.5, 1e-7);
    // Negative hue wraps into range.
    CHECK_NEAR(hsl_to_rgb(Hsl{-60.0f, 1.0f, 0.5f}).z, 1.0, 1e-7);
}

TEST_CASE(vibrance_grey_and_zero_amount_are_identity) {
    check_near_vec(apply_vibrance(Vec3{0.5f, 0.5f, 0.5f}, 2.0f), Vec3{0.5f, 0.5f, 0.5f}, 1e-6f);
    check_near_vec(apply_vibrance(Vec3{0, 0, 0}, 1.0f), Vec3{0, 0, 0}, 1e-7f);
    check_near_vec(apply_vibrance(Vec3{1, 1, 1}, 1.0f), Vec3{1, 1, 1}, 1e-7f);
    const Vec3 color{0.2f, 0.5f, 0.8f};
    check_near_vec(apply_vibrance(color, 0.0f), color, 1e-6f);
}

TEST_CASE(vibrance_boosts_muted_more_than_vivid) {
    const Vec3 muted{0.6f, 0.3f, 0.3f};  // S = 0.333
    const Vec3 vivid{0.9f, 0.1f, 0.1f};  // S = 0.8
    const f32 muted_before = rgb_to_hsl(muted).saturation;
    const f32 vivid_before = rgb_to_hsl(vivid).saturation;
    const f32 muted_after = rgb_to_hsl(apply_vibrance(muted, 0.5f)).saturation;
    const f32 vivid_after = rgb_to_hsl(apply_vibrance(vivid, 0.5f)).saturation;
    CHECK(muted_after > muted_before);
    CHECK(vivid_after > vivid_before);
    // The muted colour gains more saturation from the same dose.
    CHECK(muted_after - muted_before > vivid_after - vivid_before);
    // A fully saturated primary cannot gain (already clamped at the top
    // by the (1 - S) factor being ~0... pure red S=1 stays exactly).
    check_near_vec(apply_vibrance(Vec3{1, 0, 0}, 1.0f), Vec3{1, 0, 0}, 1e-6f);
}

TEST_CASE(vibrance_negative_desaturates) {
    const Vec3 vivid{0.9f, 0.1f, 0.1f};
    const Vec3 half = apply_vibrance(vivid, -0.5f);
    CHECK_NEAR(rgb_to_hsl(half).saturation, rgb_to_hsl(vivid).saturation * 0.5f, 1e-6);
    // Hue and lightness survive desaturation.
    CHECK_NEAR(rgb_to_hsl(half).hue, rgb_to_hsl(vivid).hue, 1e-5);
    CHECK_NEAR(rgb_to_hsl(half).lightness, rgb_to_hsl(vivid).lightness, 1e-6);
    // Full negative amount -> grey at the same lightness.
    const Vec3 grey = apply_vibrance(vivid, -1.0f);
    CHECK_NEAR(grey.x, grey.y, 1e-7);
    CHECK_NEAR(grey.x, 0.5f, 1e-6);
    // Beyond -1 clamps at grey, never negative saturation.
    check_near_vec(apply_vibrance(vivid, -5.0f), grey, 1e-7f);
}

TEST_CASE(vibrance_image_and_guards) {
    std::vector<Vec3> image{Vec3{0.6f, 0.3f, 0.3f}, Vec3{0.5f, 0.5f, 0.5f}};
    apply_vibrance_image(image, 2, 1, 0.5f);
    CHECK(rgb_to_hsl(image[0]).saturation > rgb_to_hsl(Vec3{0.6f, 0.3f, 0.3f}).saturation);
    check_near_vec(image[1], Vec3{0.5f, 0.5f, 0.5f}, 1e-6f);

    std::vector<Vec3> guarded{Vec3{0.5f, 0.5f, 0.5f}};
    apply_vibrance_image(guarded, 4, 4, 1.0f);
    check_near_vec(guarded[0], Vec3{0.5f, 0.5f, 0.5f}, 1e-7f);
}

} // namespace test_vibrance

// ==== warp (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_warp {


namespace {

using namespace whale;
using namespace whale::warp;

} // namespace

TEST_CASE(warp_zero_strength_is_plain_fbm) {
    for (int step = 0; step < 10; ++step) {
        const f32 x = static_cast<f32>(step) * 0.43f - 1.0f;
        const f32 y = static_cast<f32>(step) * -0.19f;
        CHECK_NEAR(domain_warp(x, y, 7u, 0.0f), mottle::fbm(x, y, 4, 2.0f, 0.5f, 7u), 1e-7);
    }
}

TEST_CASE(warp_range_determinism_and_seed) {
    for (int step = 0; step < 40; ++step) {
        const f32 x = static_cast<f32>(step) * 0.29f - 4.0f;
        const f32 y = static_cast<f32>(step) * -0.13f + 1.0f;
        const f32 value = domain_warp(x, y, 3u, 1.5f);
        CHECK(value >= 0.0f && value <= 1.0f);
        CHECK(std::isfinite(value));
        CHECK_NEAR(value, domain_warp(x, y, 3u, 1.5f), 0.0);
    }
    bool differs = false;
    for (int step = 0; step < 20; ++step) {
        const f32 x = static_cast<f32>(step) * 0.4f;
        if (domain_warp(x, 0.5f, 1u, 1.0f) != domain_warp(x, 0.5f, 2u, 1.0f)) {
            differs = true;
        }
    }
    CHECK(differs);
}

TEST_CASE(warp_warping_actually_displaces_the_field) {
    // At strength > 0 the warped field differs from plain fBm somewhere,
    // and stronger warp moves it more (mean absolute difference grows).
    f64 mean_diff_small = 0.0;
    f64 mean_diff_large = 0.0;
    const int samples = 40;
    for (int step = 0; step < samples; ++step) {
        const f32 x = static_cast<f32>(step) * 0.31f;
        const f32 y = static_cast<f32>(step) * 0.17f;
        mean_diff_small += std::abs(domain_warp(x, y, 5u, 0.5f) - mottle::fbm(x, y, 4, 2.0f, 0.5f, 5u));
        mean_diff_large += std::abs(domain_warp(x, y, 5u, 4.0f) - mottle::fbm(x, y, 4, 2.0f, 0.5f, 5u));
    }
    mean_diff_small /= samples;
    mean_diff_large /= samples;
    CHECK(mean_diff_small > 0.001);
    CHECK(mean_diff_large > mean_diff_small);
}

TEST_CASE(warp_twice_range_and_difference) {
    for (int step = 0; step < 30; ++step) {
        const f32 x = static_cast<f32>(step) * 0.27f - 2.0f;
        const f32 y = static_cast<f32>(step) * 0.19f;
        const f32 value = domain_warp_twice(x, y, 9u, 1.2f);
        CHECK(value >= 0.0f && value <= 1.0f);
        CHECK(std::isfinite(value));
    }
    bool differs = false;
    for (int step = 0; step < 20; ++step) {
        const f32 x = static_cast<f32>(step) * 0.33f;
        if (domain_warp_twice(x, 0.25f, 9u, 1.2f) != domain_warp(x, 0.25f, 9u, 1.2f)) {
            differs = true;
        }
    }
    CHECK(differs);
    // Guards: degenerate octaves/gain stay finite.
    CHECK(std::isfinite(domain_warp(1.0f, 1.0f, 1u, 1.0f, 0, 0.0f, -1.0f)));
    CHECK(std::isfinite(domain_warp_twice(0.0f, 0.0f, 0u, 0.0f)));
}

} // namespace test_warp

// ==== wash (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_wash {


namespace {

using namespace whale;
using namespace whale::wash;

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

std::vector<Vec3> flat_image(int width, int height, const Vec3& color) {
    return std::vector<Vec3>(static_cast<usize>(width) * static_cast<usize>(height), color);
}

bool images_equal(const std::vector<Vec3>& a, const std::vector<Vec3>& b) {
    if (a.size() != b.size()) {
        return false;
    }
    for (usize i = 0; i < a.size(); ++i) {
        if (a[i].x != b[i].x || a[i].y != b[i].y || a[i].z != b[i].z) {
            return false;
        }
    }
    return true;
}

} // namespace

TEST_CASE(wash_constant_image_is_unchanged) {
    std::vector<Vec3> image = flat_image(6, 4, Vec3{0.25f, 0.5f, 0.75f});
    kuwahara_filter(image, 6, 4, 2);
    for (const Vec3& pixel : image) {
        check_near_vec(pixel, Vec3{0.25f, 0.5f, 0.75f}, 1e-7f);
    }
}

TEST_CASE(wash_step_edge_stays_sharp) {
    // Left half black, right half white, 8x4. A box blur would grey the
    // boundary columns; the quadrant vote keeps each side pure.
    const int width = 8;
    const int height = 4;
    std::vector<Vec3> image(static_cast<usize>(width * height));
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const f32 shade = x < width / 2 ? 0.0f : 1.0f;
            image[static_cast<usize>(y * width + x)] = Vec3{shade, shade, shade};
        }
    }
    kuwahara_filter(image, width, height, 2);
    for (int y = 0; y < height; ++y) {
        check_near_vec(image[static_cast<usize>(y * width + 3)], Vec3{0, 0, 0}, 1e-7f);
        check_near_vec(image[static_cast<usize>(y * width + 4)], Vec3{1, 1, 1}, 1e-7f);
        check_near_vec(image[static_cast<usize>(y * width + 0)], Vec3{0, 0, 0}, 1e-7f);
        check_near_vec(image[static_cast<usize>(y * width + 7)], Vec3{1, 1, 1}, 1e-7f);
    }
}

TEST_CASE(wash_isolated_impulse_does_not_spread) {
    const int width = 5;
    const int height = 5;
    std::vector<Vec3> image = flat_image(width, height, Vec3{0, 0, 0});
    image[static_cast<usize>(2 * width + 2)] = Vec3{1, 1, 1};
    kuwahara_filter(image, width, height, 1);
    // Neighbours vote for their uniform all-black quadrants.
    check_near_vec(image[static_cast<usize>(2 * width + 1)], Vec3{0, 0, 0}, 1e-7f);
    check_near_vec(image[static_cast<usize>(2 * width + 3)], Vec3{0, 0, 0}, 1e-7f);
    check_near_vec(image[static_cast<usize>(1 * width + 2)], Vec3{0, 0, 0}, 1e-7f);
    check_near_vec(image[static_cast<usize>(3 * width + 2)], Vec3{0, 0, 0}, 1e-7f);
    // The centre's every quadrant holds the impulse plus three blacks: the
    // winning mean is a quarter-strength white.
    check_near_vec(image[static_cast<usize>(2 * width + 2)], Vec3{0.25f, 0.25f, 0.25f}, 1e-6f);
}

TEST_CASE(wash_smooth_ramp_stays_close_to_the_source) {
    const int width = 16;
    const int height = 3;
    std::vector<Vec3> image(static_cast<usize>(width * height));
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const f32 shade = static_cast<f32>(x) / static_cast<f32>(width - 1);
            image[static_cast<usize>(y * width + x)] = Vec3{shade, shade, shade};
        }
    }
    const std::vector<Vec3> filtered = [&] {
        std::vector<Vec3> copy = image;
        kuwahara_filter(copy, width, height, 2);
        return copy;
    }();
    for (int x = 2; x < width - 2; ++x) {
        const f32 source_shade = static_cast<f32>(x) / static_cast<f32>(width - 1);
        CHECK_NEAR(filtered[static_cast<usize>(width + x)].x, source_shade, 0.15);
    }
}

TEST_CASE(wash_guards_leave_input_untouched) {
    std::vector<Vec3> image = flat_image(3, 3, Vec3{0.5f, 0.25f, 0.75f});
    const std::vector<Vec3> before = image;
    kuwahara_filter(image, 3, 3, 0);
    CHECK(images_equal(image, before));
    kuwahara_filter(image, 3, 3, -2);
    CHECK(images_equal(image, before));
    kuwahara_filter(image, 4, 4, 2); // size mismatch
    CHECK(images_equal(image, before));

    // Single pixel and the pixel-level API.
    std::vector<Vec3> single{Vec3{0.3f, 0.6f, 0.9f}};
    kuwahara_filter(single, 1, 1, 3);
    check_near_vec(single[0], Vec3{0.3f, 0.6f, 0.9f}, 1e-6f);
    check_near_vec(kuwahara_pixel(single, 1, 1, 0, 0, 2), single[0], 1e-6f);
    check_near_vec(kuwahara_pixel({}, 0, 0, 0, 0, 2), Vec3{0, 0, 0}, 1e-7f);
    check_near_vec(kuwahara_pixel(single, 1, 1, 50, -50, 0), single[0], 1e-6f);
}

TEST_CASE(wash_is_deterministic) {
    std::vector<Vec3> image(7 * 5);
    for (usize i = 0; i < image.size(); ++i) {
        const f32 v = static_cast<f32>((i * 37) % 11) / 10.0f;
        image[i] = Vec3{v, 1.0f - v, v * 0.5f};
    }
    std::vector<Vec3> first = image;
    std::vector<Vec3> second = image;
    kuwahara_filter(first, 7, 5, 2);
    kuwahara_filter(second, 7, 5, 2);
    CHECK(images_equal(first, second));
}

} // namespace test_wash

// ==== weave (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_weave {


namespace {

using namespace whale;
using namespace whale::weave;

} // namespace

TEST_CASE(weave_checkerboard_parity) {
    CHECK_NEAR(checkerboard(0.5f, 0.5f, 1.0f), 0.0, 0.0);
    CHECK_NEAR(checkerboard(1.5f, 0.5f, 1.0f), 1.0, 0.0);
    CHECK_NEAR(checkerboard(0.5f, 1.5f, 1.0f), 1.0, 0.0);
    CHECK_NEAR(checkerboard(1.5f, 1.5f, 1.0f), 0.0, 0.0);
    // Scale 2: squares are 2 units wide.
    CHECK_NEAR(checkerboard(1.9f, 0.0f, 2.0f), 0.0, 0.0);
    CHECK_NEAR(checkerboard(2.1f, 0.0f, 2.0f), 1.0, 0.0);
    // Negative coordinates floor correctly.
    CHECK_NEAR(checkerboard(-0.5f, 0.5f, 1.0f), 1.0, 0.0); // cell (-1, 0): odd
    CHECK_NEAR(checkerboard(-0.5f, -0.5f, 1.0f), 0.0, 0.0);
    // Degenerate scale clamps to a tiny cell instead of dividing by zero.
    CHECK(std::isfinite(checkerboard(1.0f, 1.0f, 0.0f)));
}

TEST_CASE(weave_stripes_bands_and_softness) {
    // Direction +x, period 4, duty 0.5, hard edges.
    CHECK_NEAR(stripes(1.0f, 0.0f, Vec2{1, 0}, 4.0f, 0.5f, 0.0f), 1.0, 0.0); // phase .25
    CHECK_NEAR(stripes(3.0f, 0.0f, Vec2{1, 0}, 4.0f, 0.5f, 0.0f), 0.0, 0.0); // phase .75
    CHECK_NEAR(stripes(5.0f, 0.0f, Vec2{1, 0}, 4.0f, 0.5f, 0.0f), 1.0, 0.0); // phase .25 again
    // y is irrelevant for +x bands.
    CHECK_NEAR(stripes(1.0f, 99.0f, Vec2{1, 0}, 4.0f, 0.5f, 0.0f), 1.0, 0.0);
    // Diagonal direction: (1,1) normalized — phase advances along x+y.
    CHECK_NEAR(stripes(1.0f, 1.0f, Vec2{1, 1}, 4.0f, 0.5f, 0.0f), 1.0, 0.0); // along = sqrt2
    // Duty 0 and 1 extremes.
    CHECK_NEAR(stripes(0.5f, 0.0f, Vec2{1, 0}, 4.0f, 0.0f, 0.0f), 0.0, 0.0);
    CHECK_NEAR(stripes(3.9f, 0.0f, Vec2{1, 0}, 4.0f, 1.0f, 0.0f), 1.0, 0.0);
    // Soft edge: at the duty boundary coverage is partial.
    const f32 edge = stripes(2.0f, 0.0f, Vec2{1, 0}, 4.0f, 0.5f, 0.2f); // phase .5 = duty
    CHECK(edge > 0.3f && edge < 0.7f);
    const f32 inside = stripes(1.2f, 0.0f, Vec2{1, 0}, 4.0f, 0.5f, 0.2f); // phase .3 < duty-soft
    CHECK_NEAR(inside, 1.0, 1e-6);
    // Zero direction falls back to +x bands.
    CHECK_NEAR(stripes(1.0f, 0.0f, Vec2{0, 0}, 4.0f, 0.5f, 0.0f), 1.0, 0.0);
}

TEST_CASE(weave_marble_range_and_turbulence) {
    for (int step = 0; step < 40; ++step) {
        const f32 value = marble(static_cast<f32>(step) * 0.31f, static_cast<f32>(step) * -0.17f,
                                 1.5f, 2.0f, 8u);
        CHECK(value >= 0.0f && value <= 1.0f);
        CHECK(std::isfinite(value));
    }
    // Zero turbulence is a pure sine along x: period 2pi/frequency.
    const f32 freq = 1.0f;
    CHECK_NEAR(marble(0.0f, 3.0f, freq, 0.0f, 1u), 0.5, 1e-7);
    CHECK_NEAR(marble(1.5707963f, 3.0f, freq, 0.0f, 1u), 1.0, 1e-6);
    // Turbulence actually changes the field (somewhere).
    bool differs = false;
    for (int step = 0; step < 20; ++step) {
        const f32 x = static_cast<f32>(step) * 0.4f;
        if (marble(x, 0.7f, 1.5f, 3.0f, 8u) != marble(x, 0.7f, 1.5f, 0.0f, 8u)) {
            differs = true;
        }
    }
    CHECK(differs);
    // Deterministic.
    CHECK_NEAR(marble(1.3f, 2.9f, 1.5f, 2.0f, 8u), marble(1.3f, 2.9f, 1.5f, 2.0f, 8u), 0.0);
}

TEST_CASE(weave_wood_rings) {
    const Vec2 center{0.0f, 0.0f};
    // No turbulence: value depends on distance only (rotational symmetry).
    CHECK_NEAR(wood_rings(1.0f, 0.0f, center, 1.0f, 0.0f, 1.0f, 3u),
               wood_rings(0.0f, 1.0f, center, 1.0f, 0.0f, 1.0f, 3u), 1e-6);
    CHECK_NEAR(wood_rings(0.6f, 0.8f, center, 1.0f, 0.0f, 1.0f, 3u),
               wood_rings(1.0f, 0.0f, center, 1.0f, 0.0f, 1.0f, 3u), 1e-6);
    // Ring period: frequency 0.5 -> full sine period every 2 units of
    // radius, so dist 0 and dist 2 agree with zero turbulence.
    CHECK_NEAR(wood_rings(2.0f, 0.0f, center, 0.5f, 0.0f, 1.0f, 3u),
               wood_rings(0.0f, 0.0f, center, 0.5f, 0.0f, 1.0f, 3u), 1e-6);
    // Range with turbulence, and sharpness concentrates dark rings
    // (values drop faster than the raw sine mid-way).
    for (int step = 0; step < 30; ++step) {
        const f32 value = wood_rings(static_cast<f32>(step) * 0.3f, 0.7f, center, 0.8f, 1.5f, 2.0f, 6u);
        CHECK(value >= 0.0f && value <= 1.0f);
    }
    const f32 unsharpened = wood_rings(0.5f, 0.0f, center, 1.0f, 0.0f, 1.0f, 3u);
    const f32 sharpened = wood_rings(0.5f, 0.0f, center, 1.0f, 0.0f, 3.0f, 3u);
    CHECK(sharpened < unsharpened);
}

TEST_CASE(weave_brick_pattern_mortar_and_offset_rows) {
    // Bricks 4x2, mortar 0.5 wide.
    CHECK_NEAR(brick_pattern(2.0f, 1.0f, 4.0f, 2.0f, 0.5f), 1.0, 0.0); // brick face, row 0
    CHECK_NEAR(brick_pattern(0.0f, 1.0f, 4.0f, 2.0f, 0.5f), 0.0, 0.0); // vertical mortar joint
    CHECK_NEAR(brick_pattern(2.0f, 0.0f, 4.0f, 2.0f, 0.5f), 0.0, 0.0); // horizontal mortar joint
    // Odd rows shift by half a brick: the same x that was a brick centre
    // in row 0 sits on a joint in row 1.
    CHECK_NEAR(brick_pattern(2.0f, 3.0f, 4.0f, 2.0f, 0.5f), 0.0, 0.0);
    CHECK_NEAR(brick_pattern(4.0f, 3.0f, 4.0f, 2.0f, 0.5f), 1.0, 0.0);
    // Negative rows offset the same way (floor-based row parity):
    // row -1 is odd, so x=2 sits on a joint and x=4 on a brick face.
    CHECK_NEAR(brick_pattern(2.0f, -1.0f, 4.0f, 2.0f, 0.5f), 0.0, 0.0);
    CHECK_NEAR(brick_pattern(4.0f, -1.0f, 4.0f, 2.0f, 0.5f), 1.0, 0.0);
    // Zero mortar: everything is face except exact borders measure 0 width.
    CHECK_NEAR(brick_pattern(0.1f, 0.1f, 4.0f, 2.0f, 0.0f), 1.0, 0.0);
    // Degenerate sizes are flat mortar.
    CHECK_NEAR(brick_pattern(1.0f, 1.0f, 0.0f, 2.0f, 0.5f), 0.0, 0.0);
}

TEST_CASE(weave_plaid_and_polka) {
    // Plaid period 4 (warp stripes along x bands + weft along y).
    CHECK(plaid(1.0f, 3.0f, 4.0f, 0.0f) > 0.9f);  // warp band only
    CHECK(plaid(3.0f, 1.0f, 4.0f, 0.0f) > 0.9f);  // weft band only
    CHECK(plaid(3.0f, 3.0f, 4.0f, 0.0f) < 0.1f);  // neither
    CHECK(plaid(1.0f, 1.0f, 4.0f, 0.0f) > 0.9f);  // both
    // Polka: spacing 2, radius 0.5. Dot centres at (1,1), (3,1) on even
    // rows and (0,3), (2,3) on odd rows.
    CHECK_NEAR(polka_dots(1.0f, 1.0f, 0.5f, 2.0f), 1.0, 1e-6);
    CHECK_NEAR(polka_dots(0.0f, 0.0f, 0.5f, 2.0f), 0.0, 1e-6);
    CHECK_NEAR(polka_dots(0.0f, 3.0f, 0.5f, 2.0f), 1.0, 1e-6);
    CHECK_NEAR(polka_dots(1.0f, 3.0f, 0.5f, 2.0f), 0.0, 1e-6);
    CHECK_NEAR(polka_dots(1.0f, 1.0f, 0.0f, 2.0f), 0.0, 0.0);
    CHECK(std::isfinite(polka_dots(0.3f, 0.7f, 0.5f, 2.0f)));
}

TEST_CASE(weave_hex_tiles_cells_and_grout) {
    // Size 2 (inradius ~1.732), grout width 0.4.
    CHECK_NEAR(hex_tiles(0.0f, 0.0f, 2.0f, 0.4f), 1.0, 1e-6);   // cell centre
    CHECK_NEAR(hex_tiles(0.5f, 0.0f, 2.0f, 0.4f), 1.0, 1e-6);   // still inside
    // East border sits at the inradius 0.866*2 = 1.732.
    CHECK_NEAR(hex_tiles(1.7320508f, 0.0f, 2.0f, 0.2f), 0.0, 1e-5);
    CHECK(hex_tiles(1.9f, 0.0f, 2.0f, 0.4f) < 0.2f); // in the grout past the border
    // Neighbouring cell centre east: centres repeat every sqrt(3)*size
    // along the family normal... the next centre along +x at distance
    // 2*inradius = 3.464 is inside its cell.
    CHECK(hex_tiles(3.4641016f, 0.0f, 2.0f, 0.4f) > 0.9f);
    // Grout width 0 floods nothing.
    CHECK_NEAR(hex_tiles(1.7320508f, 0.0f, 2.0f, 0.0f), 1.0, 1e-7);
    // Range over a patch.
    for (int step = 0; step < 30; ++step) {
        const f32 value = hex_tiles(static_cast<f32>(step) * 0.37f - 3.0f,
                                    static_cast<f32>(step) * -0.21f, 1.5f, 0.3f);
        CHECK(value >= 0.0f && value <= 1.0f);
        CHECK(std::isfinite(value));
    }
    // Degenerate size clamps instead of dividing by zero.
    CHECK(std::isfinite(hex_tiles(1.0f, 1.0f, 0.0f, 0.4f)));
}

TEST_CASE(weave_caustics_ridges_at_cell_borders) {
    // Midpoint between two adjacent feature points sits on their shared
    // border: F2 - F1 = 0 there, so the caustic peaks at 1.
    const Vec2 a = mottle::feature_point(0, 0, 31u);
    const Vec2 b = mottle::feature_point(1, 0, 31u);
    const f32 mid_x = (a.x + b.x) * 0.5f;
    const f32 mid_y = (a.y + b.y) * 0.5f;
    CHECK(caustics(mid_x, mid_y, 31u, 0.5f, 4.0f) > 0.9f);
    // At a feature point the edge gap is widest nearby: dimmer.
    CHECK(caustics(a.x, a.y, 31u, 0.5f, 4.0f) < caustics(mid_x, mid_y, 31u, 0.5f, 4.0f));
    // Range and determinism over a patch.
    for (int step = 0; step < 30; ++step) {
        const f32 value = caustics(static_cast<f32>(step) * 0.21f, static_cast<f32>(step) * -0.13f,
                                   31u, 0.6f, 4.0f);
        CHECK(value >= 0.0f && value <= 1.0f);
        CHECK(std::isfinite(value));
    }
    CHECK_NEAR(caustics(0.7f, 1.9f, 31u, 0.6f, 4.0f), caustics(0.7f, 1.9f, 31u, 0.6f, 4.0f), 0.0);
    // Degenerate scale is a clean zero.
    CHECK_NEAR(caustics(0.0f, 0.0f, 31u, 0.0f, 4.0f), 0.0, 0.0);
}

TEST_CASE(weave_chevron_bands_and_symmetry) {
    // Period 4x2. Centre column x=2: phase = local_y.
    CHECK_NEAR(chevron(2.0f, 0.5f, 4.0f, 2.0f), 1.0, 0.0); // local_y .25 < .5
    CHECK_NEAR(chevron(2.0f, 1.5f, 4.0f, 2.0f), 0.0, 0.0); // local_y .75
    // Mirror symmetry about the period centre x=2.
    CHECK_NEAR(chevron(1.0f, 0.5f, 4.0f, 2.0f), chevron(3.0f, 0.5f, 4.0f, 2.0f), 0.0);
    CHECK_NEAR(chevron(0.5f, 1.0f, 4.0f, 2.0f), chevron(3.5f, 1.0f, 4.0f, 2.0f), 0.0);
    // Periodicity in both axes.
    CHECK_NEAR(chevron(6.0f, 0.5f, 4.0f, 2.0f), chevron(2.0f, 0.5f, 4.0f, 2.0f), 0.0);
    CHECK_NEAR(chevron(2.0f, 2.5f, 4.0f, 2.0f), chevron(2.0f, 0.5f, 4.0f, 2.0f), 0.0);
    CHECK_NEAR(chevron(1.0f, 1.0f, 0.0f, 2.0f), 0.0, 0.0);
}

TEST_CASE(weave_basketweave_alternates_strand_direction) {
    // Cell 4, two strands (pitch 2). Even cell (0,0): horizontal strands
    // (bands vary along y).
    CHECK_NEAR(basketweave(1.0f, 0.5f, 4.0f, 2), 1.0, 0.0); // y phase .25
    CHECK_NEAR(basketweave(1.0f, 1.5f, 4.0f, 2), 0.0, 0.0); // y phase .75
    // The x coordinate is irrelevant inside an even cell.
    CHECK_NEAR(basketweave(3.5f, 0.5f, 4.0f, 2), basketweave(0.5f, 0.5f, 4.0f, 2), 0.0);
    // Odd cell (1,0): vertical strands (bands vary along x).
    CHECK_NEAR(basketweave(4.5f, 1.0f, 4.0f, 2), 1.0, 0.0); // x phase .25
    CHECK_NEAR(basketweave(5.5f, 1.0f, 4.0f, 2), 0.0, 0.0); // x phase .75
    // Row parity flips it back: cell (0,1) is vertical-strand, so x=1
    // sits at phase .5 (off) while x=0.5 is inside a strand.
    CHECK_NEAR(basketweave(1.0f, 4.5f, 4.0f, 2), 0.0, 0.0);
    CHECK_NEAR(basketweave(0.5f, 4.5f, 4.0f, 2), 1.0, 0.0);
    // Guards.
    CHECK_NEAR(basketweave(1.0f, 1.0f, 0.0f, 2), 0.0, 0.0);
    CHECK_NEAR(basketweave(1.0f, 1.0f, 4.0f, 0), 0.0, 0.0);
}

TEST_CASE(weave_grid_lines_and_sunburst) {
    // Spacing 2, line width 0.4: lines at even coordinates.
    CHECK_NEAR(grid_lines(0.0f, 1.0f, 2.0f, 0.4f), 1.0, 1e-6);  // on vertical line
    CHECK_NEAR(grid_lines(1.0f, 0.0f, 2.0f, 0.4f), 1.0, 1e-6);  // on horizontal line
    CHECK_NEAR(grid_lines(1.0f, 1.0f, 2.0f, 0.4f), 0.0, 1e-6);  // cell centre: distance 1
    CHECK(grid_lines(0.1f, 1.0f, 2.0f, 0.4f) > 0.9f);           // near line
    CHECK(grid_lines(0.5f, 1.0f, 2.0f, 0.4f) < 0.1f);           // past the line edge
    // Periodicity and negative coordinates.
    CHECK_NEAR(grid_lines(-2.0f, 1.0f, 2.0f, 0.4f), 1.0, 1e-6);
    CHECK_NEAR(grid_lines(1.0f, 1.0f, 2.0f, 0.0f), 0.0, 0.0); // zero width: only exact lines hit
    CHECK_NEAR(grid_lines(0.0f, 1.0f, 2.0f, 0.0f), 1.0, 0.0);

    // Sunburst: 4 wedges, duty 0.5 around the origin.
    CHECK_NEAR(sunburst(1.0f, 0.0f, 0.0f, 0.0f, 4.0f, 0.5f), 1.0, 0.0);  // angle 0: phase 0
    CHECK_NEAR(sunburst(0.0f, 1.0f, 0.0f, 0.0f, 4.0f, 0.5f), 1.0, 0.0);  // 90deg: wedge boundary, phase wraps to 0
    CHECK_NEAR(sunburst(1.0f, 1.0f, 0.0f, 0.0f, 4.0f, 0.5f), 0.0, 0.0);  // 45deg: phase .5... wedge-local .5
    CHECK_NEAR(sunburst(1.0f, 0.25f, 0.0f, 0.0f, 4.0f, 0.5f), 1.0, 0.0); // ~14deg: phase ~.16
    CHECK_NEAR(sunburst(0.0f, 0.0f, 0.0f, 0.0f, 4.0f, 0.5f), 1.0, 0.0);  // centre is inked
    // Duty 0 inks nothing (except the exact centre convention above is
    // bypassed? centre returns 1 by the dx==dy==0 rule -- check duty>0 path only off-centre)
    CHECK_NEAR(sunburst(1.0f, 0.0f, 0.0f, 0.0f, 4.0f, 0.0f), 0.0, 0.0);
}

} // namespace test_weave

// ==== whirl (merged into tests/unit/renderer/test_npr_effects.cpp) ====
namespace test_whirl {


namespace {

using namespace whale;
using namespace whale::whirl;

constexpr f32 kPi = 3.14159265358979323846f;

void check_near_vec2(const Vec2& actual, f32 expected_x, f32 expected_y, f32 epsilon) {
    CHECK_NEAR(actual.x, expected_x, epsilon);
    CHECK_NEAR(actual.y, expected_y, epsilon);
}

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

const Vec3& pixel_at(const std::vector<Vec3>& image, int width, int x, int y) {
    return image[static_cast<usize>(y * width + x)];
}

} // namespace

TEST_CASE(whirl_fixed_points_anchors) {
    const Vec2 center{10.0f, 10.0f};
    // Centre is fixed at any strength/radius.
    check_near_vec2(whirl_position(center, center, 2.0f, 8.0f), 10.0f, 10.0f, 1e-7f);
    // Beyond the radius: identity.
    check_near_vec2(whirl_position(Vec2{30.0f, 10.0f}, center, 2.0f, 8.0f), 30.0f, 10.0f, 1e-7f);
    check_near_vec2(whirl_position(Vec2{18.0f, 10.0f}, center, 2.0f, 8.0f), 18.0f, 10.0f, 1e-7f);
    // Zero strength and non-positive radius are identity.
    check_near_vec2(whirl_position(Vec2{14.0f, 12.0f}, center, 0.0f, 8.0f), 14.0f, 12.0f, 1e-7f);
    check_near_vec2(whirl_position(Vec2{14.0f, 12.0f}, center, 1.0f, 0.0f), 14.0f, 12.0f, 1e-7f);
    check_near_vec2(whirl_position(Vec2{14.0f, 12.0f}, center, 1.0f, -3.0f), 14.0f, 12.0f, 1e-7f);
}

TEST_CASE(whirl_rotation_matches_falloff_formula) {
    // Point at half radius: t = 0.5, angle = strength * 0.25.
    const f32 strength = kPi * 0.5f;
    const f32 angle = strength * 0.25f;
    const Vec2 rotated = whirl_position(Vec2{15.0f, 10.0f}, Vec2{10.0f, 10.0f}, strength, 10.0f);
    check_near_vec2(rotated, 10.0f + 5.0f * std::cos(angle), 10.0f + 5.0f * std::sin(angle), 1e-6f);
    // Radius is preserved by the rotation.
    const Vec2 offset{rotated.x - 10.0f, rotated.y - 10.0f};
    CHECK_NEAR(length(offset), 5.0, 1e-6);
    // Negative strength rotates the other way.
    const Vec2 reversed = whirl_position(Vec2{15.0f, 10.0f}, Vec2{10.0f, 10.0f}, -strength, 10.0f);
    CHECK_NEAR(reversed.y, 10.0f - 5.0f * std::sin(angle), 1e-6);
    // Image-centre overload agrees with the explicit-centre form.
    const Vec2 via_image = whirl_position(21, 21, 15.0f, 10.0f, strength, 10.0f);
    check_near_vec2(via_image, rotated.x, rotated.y, 1e-7f);
}

TEST_CASE(whirl_image_twists_a_gradient) {
    // Horizontal ramp R = x/(w-1). East of centre (positive strength)
    // samples rotate toward +y: sample x shrinks toward centre, so R at
    // the east point drops. West of centre the sample x grows toward the
    // centre, so R rises.
    const int width = 21;
    const int height = 21;
    std::vector<Vec3> image(static_cast<usize>(width * height));
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            image[static_cast<usize>(y * width + x)] =
                Vec3{static_cast<f32>(x) / 20.0f, 0.5f, 0.5f};
        }
    }
    apply_whirl(image, width, height, 1.2f, 9.0f);
    CHECK(pixel_at(image, width, 15, 10).x < 15.0f / 20.0f);
    CHECK(pixel_at(image, width, 5, 10).x > 5.0f / 20.0f);
    // Corners outside the radius are untouched.
    check_near_vec(pixel_at(image, width, 0, 0), Vec3{0.0f, 0.5f, 0.5f}, 1e-7f);
    check_near_vec(pixel_at(image, width, 20, 20), Vec3{1.0f, 0.5f, 0.5f}, 1e-7f);
    // Centre pixel is fixed.
    CHECK_NEAR(pixel_at(image, width, 10, 10).x, 0.5, 1e-7);
}

TEST_CASE(whirl_zero_strength_and_guards) {
    std::vector<Vec3> image{Vec3{0.2f, 0.4f, 0.6f}, Vec3{0.8f, 0.1f, 0.3f}};
    std::vector<Vec3> copy = image;
    apply_whirl(copy, 2, 1, 0.0f, 5.0f);
    check_near_vec(copy[0], image[0], 1e-7f);
    check_near_vec(copy[1], image[1], 1e-7f);
    apply_whirl(copy, 4, 4, 1.0f, 5.0f); // mismatch untouched
    check_near_vec(copy[0], image[0], 1e-7f);
    check_near_vec(whirl_sample({}, 0, 0, 0.0f, 0.0f, 1.0f, 5.0f), Vec3{0, 0, 0}, 1e-7f);
}

} // namespace test_whirl
