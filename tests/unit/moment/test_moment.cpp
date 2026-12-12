#include "whale/moment/Moment.h"
#include "whale/renderer/PbrMath.h"
#include "test_framework.h"

#include <cmath>
#include <limits>

namespace {

using namespace whale;
using namespace whale::moment;

void check_vec(const Vec3& actual, const Vec3& expected, f64 tolerance) {
    CHECK_NEAR(actual.x, expected.x, tolerance);
    CHECK_NEAR(actual.y, expected.y, tolerance);
    CHECK_NEAR(actual.z, expected.z, tolerance);
}

void check_lobe(const LobeStatistic& actual, const LobeStatistic& expected, f64 tolerance) {
    check_vec(actual.mean, expected.mean, tolerance);
    check_vec(actual.energy, expected.energy, tolerance);
    CHECK_NEAR(actual.sigma, expected.sigma, tolerance);
}

// The sample moments of a Dirac lobe reflected off a GGX interface, by the
// renderer's own half-vector importance sampler: at interface roughness
// `roughness` (alpha^2 = roughness^4, the sampler's convention) and incident
// polar angle `theta_degrees`, draw microfacet normals, reflect the incident
// direction about each, and keep the samples that leave on the incident side
// of the surface. Returns the angle between the sampled mean direction and
// the model mean, the angular variance of the kept samples about the model
// mean, and the kept fraction, via the out parameters.
void ggx_reflection_moments(f64 roughness, f64 theta_degrees, f64& mean_angle,
                            f64& angular_variance, f64& kept_fraction) {
    constexpr u32 kSamples = 32768;
    constexpr f64 kPi = 3.14159265358979323846;
    const f64 theta = theta_degrees * kPi / 180.0;
    const Vec3 wi{static_cast<f32>(std::sin(theta)), 0.0f, static_cast<f32>(std::cos(theta))};
    const f32 alpha2 = static_cast<f32>(roughness * roughness * roughness * roughness);

    // The model prediction under test: the same Dirac reflected by the module.
    const LobeStatistic model =
        reflected_lobe(dirac_lobe(wi), Vec3{1.0f, 1.0f, 1.0f}, static_cast<f32>(roughness));
    const f64 mu[3] = {model.mean.x, model.mean.y, model.mean.z};

    f64 mean[3] = {0.0, 0.0, 0.0};
    f64 angle_sum = 0.0;
    u32 kept = 0;
    // Angles are kept so the variance is taken about their own mean in a
    // second pass, not about an assumed centre.
    static thread_local f64 angles[kSamples];
    static thread_local f64 kept_dirs[3 * kSamples];

    for (u32 i = 0; i < kSamples; ++i) {
        const f32 u1 = static_cast<f32>(i) / static_cast<f32>(kSamples);
        const f32 u2 = renderer::pbr::radical_inverse_vdc(i);
        const Vec3 h = renderer::pbr::importance_sample_ggx(u1, u2, alpha2);
        const f64 hv[3] = {h.x, h.y, h.z};
        const f64 wv[3] = {wi.x, wi.y, wi.z};
        const f64 d = wv[0] * hv[0] + wv[1] * hv[1] + wv[2] * hv[2];
        f64 dir[3] = {2.0 * d * hv[0] - wv[0], 2.0 * d * hv[1] - wv[1], 2.0 * d * hv[2] - wv[2]};
        const f64 len = std::sqrt(dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2]);
        dir[0] /= len;
        dir[1] /= len;
        dir[2] /= len;
        if (!(dir[2] > 0.0)) {
            continue;
        }
        kept_dirs[3 * kept] = dir[0];
        kept_dirs[3 * kept + 1] = dir[1];
        kept_dirs[3 * kept + 2] = dir[2];
        mean[0] += dir[0];
        mean[1] += dir[1];
        mean[2] += dir[2];
        const f64 cosine = std::clamp(dir[0] * mu[0] + dir[1] * mu[1] + dir[2] * mu[2], -1.0, 1.0);
        angles[kept] = std::acos(cosine);
        angle_sum += angles[kept];
        ++kept;
    }

    kept_fraction = static_cast<f64>(kept) / static_cast<f64>(kSamples);
    mean[0] /= static_cast<f64>(kept);
    mean[1] /= static_cast<f64>(kept);
    mean[2] /= static_cast<f64>(kept);
    const f64 mean_len = std::sqrt(mean[0] * mean[0] + mean[1] * mean[1] + mean[2] * mean[2]);
    const f64 mean_cosine =
        std::clamp((mean[0] * mu[0] + mean[1] * mu[1] + mean[2] * mu[2]) / mean_len, -1.0, 1.0);
    mean_angle = std::acos(mean_cosine);

    const f64 angle_mean = angle_sum / static_cast<f64>(kept);
    f64 variance = 0.0;
    for (u32 i = 0; i < kept; ++i) {
        const f64 delta = angles[i] - angle_mean;
        variance += delta * delta;
    }
    angular_variance = variance / static_cast<f64>(kept);
}

} // namespace

TEST_CASE(moment_roughness_variance_anchors_and_clamps) {
    CHECK_NEAR(roughness_to_variance(0.0f), 0.0, 1e-7);
    // sigma(0.5) = 0.5^1.1 / (1 - 0.5^1.1) = 0.8744722...
    CHECK_NEAR(roughness_to_variance(0.5f), 0.8744722, 1e-6);
    CHECK_NEAR(roughness_to_variance(0.999f), 908.13638, 0.01);
    // Past the clamp the variance is the clamped value, exactly.
    CHECK(roughness_to_variance(1.5f) == roughness_to_variance(0.999f));
    CHECK(roughness_to_variance(-0.25f) == 0.0f);
    // Non-finite reads as zero, like every other input in the module.
    CHECK(roughness_to_variance(std::numeric_limits<f32>::quiet_NaN()) == 0.0f);

    CHECK_NEAR(variance_to_roughness(0.0f), 0.0, 1e-7);
    CHECK_NEAR(variance_to_roughness(roughness_to_variance(0.5f)), 0.5, 1e-6);
    CHECK(variance_to_roughness(-3.0f) == 0.0f);
    CHECK(variance_to_roughness(std::numeric_limits<f32>::infinity()) == 0.0f);

    // Both directions are monotone on their anchors.
    CHECK(roughness_to_variance(0.25f) < roughness_to_variance(0.5f));
    CHECK(roughness_to_variance(0.5f) < roughness_to_variance(0.75f));
    CHECK_NEAR(roughness_to_variance(0.25f), 0.278180, 1e-5);
    CHECK_NEAR(roughness_to_variance(0.75f), 2.686381, 1e-5);
}

TEST_CASE(moment_roughness_variance_roundtrip) {
    // A dense grid over the whole clamped range: the inverse curve returns
    // the roughness to float rounding (measured worst error 1.4e-7).
    constexpr int kSteps = 2000;
    for (int i = 0; i <= kSteps; ++i) {
        const f32 r = static_cast<f32>(0.999 * static_cast<f64>(i) / static_cast<f64>(kSteps));
        const f32 roundtrip = variance_to_roughness(roughness_to_variance(r));
        CHECK(std::fabs(static_cast<f64>(roundtrip) - static_cast<f64>(r)) <= 5e-6);
        const f32 v = roughness_to_variance(r);
        const f32 v_roundtrip = roughness_to_variance(variance_to_roughness(v));
        const f64 rel = v > 0.0f ? std::fabs(static_cast<f64>(v_roundtrip) - v) / v : 0.0;
        CHECK(rel <= 1e-4);
    }
}

TEST_CASE(moment_null_and_dirac_lobes) {
    const LobeStatistic null_lobe_result = null_lobe();
    CHECK(null_lobe_result.mean.x == 0.0f && null_lobe_result.mean.y == 0.0f &&
          null_lobe_result.mean.z == 0.0f);
    CHECK(null_lobe_result.energy.x == 0.0f && null_lobe_result.energy.y == 0.0f &&
          null_lobe_result.energy.z == 0.0f);
    CHECK(null_lobe_result.sigma == 0.0f);

    const LobeStatistic dirac = dirac_lobe(Vec3{0.6f, 0.0f, 0.8f});
    check_vec(dirac.mean, Vec3{0.6f, 0.0f, 0.8f}, 0.0);
    check_vec(dirac.energy, Vec3{1.0f, 1.0f, 1.0f}, 0.0);
    CHECK(dirac.sigma == 0.0f);

    // A non-finite component of the direction reads as zero.
    const LobeStatistic nan_dirac =
        dirac_lobe(Vec3{std::numeric_limits<f32>::quiet_NaN(), 0.0f, 1.0f});
    CHECK(nan_dirac.mean.x == 0.0f);
}

TEST_CASE(moment_opposite_is_involution) {
    const LobeStatistic lobe{Vec3{0.36f, 0.48f, 0.8f}, Vec3{0.9f, 0.5f, 0.2f}, 0.37f};
    const LobeStatistic flipped = opposite_lobe(lobe);
    check_vec(flipped.mean, Vec3{-0.36f, -0.48f, -0.8f}, 0.0);
    check_vec(flipped.energy, lobe.energy, 0.0);
    CHECK(flipped.sigma == lobe.sigma);
    check_lobe(opposite_lobe(flipped), lobe, 0.0);
}

TEST_CASE(moment_reflected_lobe_dirac) {
    // Incident direction at 30 degrees from the normal, in the x-z plane.
    const Vec3 wi{0.5f, 0.0f, 0.8660254f};
    const Vec3 fdg{0.8f, 0.6f, 0.4f};

    const LobeStatistic reflected = reflected_lobe(dirac_lobe(wi), fdg, 0.5f);
    check_vec(reflected.energy, fdg, 1e-7);
    // The mean mirrors over the normal: projection negated, z kept.
    check_vec(reflected.mean, Vec3{-0.5f, 0.0f, 0.8660254f}, 1e-7);
    CHECK_NEAR(reflected.sigma, 0.8744722, 1e-6);
    CHECK_NEAR(length(reflected.mean), 1.0, 1e-6);

    // A sharp interface adds no variance; an existing variance carries through.
    const LobeStatistic laden{wi, Vec3{1.0f, 1.0f, 1.0f}, 0.25f};
    const LobeStatistic sharp = reflected_lobe(laden, fdg, 0.0f);
    CHECK_NEAR(sharp.sigma, 0.25, 1e-7);
    const LobeStatistic rougher = reflected_lobe(laden, fdg, 0.5f);
    CHECK_NEAR(rougher.sigma, 0.25 + 0.8744722, 1e-6);
}

TEST_CASE(moment_refracted_lobe_convention) {
    // Incoming mean with projection length 0.6, bent by eta = 1.5: the
    // projection scales to length 0.9 and z rebuilds on the far side.
    const LobeStatistic in{Vec3{0.36f, 0.48f, 0.8f}, Vec3{1.0f, 0.5f, 0.25f}, 0.6f};
    const Vec3 fdg{0.2f, 0.3f, 0.4f};
    const LobeStatistic out = refracted_lobe(in, fdg, 0.25f, 1.5f);
    check_vec(out.energy, Vec3{0.8f, 0.35f, 0.15f}, 1e-6);
    check_vec(out.mean, Vec3{-0.54f, -0.72f, -0.4358899f}, 1e-6);
    CHECK_NEAR(length(out.mean), 1.0, 1e-6);
    // This pins the module's stated convention, not a physical claim: the
    // incoming variance rescaled by 1/eta, plus the interface variance at
    // full strength (no directional scaling). 0.6/1.5 + sigma(0.25).
    CHECK_NEAR(out.sigma, 0.4 + 0.278180, 1e-5);

    // eta = 1 with a sharp interface is exactly the opposite lobe.
    check_lobe(refracted_lobe(in, Vec3{0.0f, 0.0f, 0.0f}, 0.0f, 1.0f), opposite_lobe(in), 1e-6);

    // Past the critical angle the scaled projection exceeds unit length: the
    // rebuilt z clamps at the horizon (zero, not non-finite) and the
    // projection is left untouched.
    const LobeStatistic grazing{Vec3{0.9848078f, 0.0f, 0.1736482f}, Vec3{1.0f, 1.0f, 1.0f}, 0.0f};
    const LobeStatistic tir = refracted_lobe(grazing, Vec3{0.0f, 0.0f, 0.0f}, 0.0f, 1.5f);
    CHECK(std::isfinite(tir.mean.x) && std::isfinite(tir.mean.y) && std::isfinite(tir.mean.z));
    CHECK_NEAR(tir.mean.x, -1.4772116, 1e-5);
    CHECK_NEAR(tir.mean.z, 0.0, 1e-7);

    // A non-positive eta reads as one (no bend, no variance rescale).
    check_lobe(refracted_lobe(in, fdg, 0.25f, 0.0f), refracted_lobe(in, fdg, 0.25f, 1.0f), 0.0);

    // A mean exactly on the horizon rebuilds to the positive side, keeping
    // the refracted mean a unit vector.
    const LobeStatistic horizon{Vec3{1.0f, 0.0f, 0.0f}, Vec3{1.0f, 1.0f, 1.0f}, 0.0f};
    const LobeStatistic bent = refracted_lobe(horizon, Vec3{0.0f, 0.0f, 0.0f}, 0.0f, 0.5f);
    check_vec(bent.mean, Vec3{-0.5f, 0.0f, 0.8660254f}, 1e-6);
}

TEST_CASE(moment_transmitted_lobe_beer) {
    const LobeStatistic in{Vec3{0.36f, 0.48f, -0.8f}, Vec3{2.0f, 1.0f, 0.5f}, 0.42f};
    const LobeStatistic out = transmitted_lobe(in, Vec3{0.7f, 1.2f, 2.0f});
    // Per-channel Beer factors exp(-tau), exact against the exponential.
    check_vec(out.energy, Vec3{2.0f * 0.4965853f, 0.3011942f, 0.5f * 0.1353353f}, 1e-6);
    check_vec(out.mean, Vec3{-0.36f, -0.48f, 0.8f}, 0.0);
    CHECK(out.sigma == in.sigma);

    // Zero optical depth flips the mean at full energy.
    const LobeStatistic clear = transmitted_lobe(in, Vec3{0.0f, 0.0f, 0.0f});
    check_lobe(clear, opposite_lobe(in), 0.0);
}

TEST_CASE(moment_weighted_lobe) {
    const LobeStatistic lobe{Vec3{0.36f, 0.48f, 0.8f}, Vec3{0.9f, 0.6f, 0.3f}, 0.5f};

    const LobeStatistic half = weighted_lobe(lobe, 0.5f);
    check_vec(half.energy, Vec3{0.45f, 0.3f, 0.15f}, 1e-7);
    CHECK_NEAR(half.sigma, 0.25, 1e-7);
    // The projection halves and z rebuilds on the same side: still unit.
    check_vec(half.mean, Vec3{0.18f, 0.24f, 0.9539392f}, 1e-6);
    CHECK_NEAR(length(half.mean), 1.0, 1e-6);

    check_lobe(weighted_lobe(lobe, 1.0f), lobe, 1e-6);

    const LobeStatistic gone = weighted_lobe(lobe, 0.0f);
    check_vec(gone.energy, Vec3{0.0f, 0.0f, 0.0f}, 0.0);
    CHECK(gone.sigma == 0.0f);
    check_vec(gone.mean, Vec3{0.0f, 0.0f, 1.0f}, 1e-7);

    // The below-surface side is preserved by the rebuild.
    const LobeStatistic below{Vec3{0.36f, 0.48f, -0.8f}, Vec3{1.0f, 1.0f, 1.0f}, 0.5f};
    CHECK_NEAR(weighted_lobe(below, 0.5f).mean.z, -0.9539392, 1e-6);

    // A horizontal mean stays unit under weighting (the horizon rebuilds to
    // the positive side), and the null lobe stays null.
    const LobeStatistic horizon{Vec3{1.0f, 0.0f, 0.0f}, Vec3{1.0f, 1.0f, 1.0f}, 0.4f};
    const LobeStatistic weighted_horizon = weighted_lobe(horizon, 0.5f);
    check_vec(weighted_horizon.mean, Vec3{0.5f, 0.0f, 0.8660254f}, 1e-6);
    CHECK_NEAR(length(weighted_horizon.mean), 1.0, 1e-6);
    check_lobe(weighted_lobe(null_lobe(), 0.5f), null_lobe(), 0.0);

    // Weights are not clamped: above one the energy extrapolates and the
    // over-long projection lands the rebuilt z on the horizon.
    const LobeStatistic doubled = weighted_lobe(lobe, 2.0f);
    check_vec(doubled.energy, Vec3{1.8f, 1.2f, 0.6f}, 1e-6);
    CHECK_NEAR(doubled.sigma, 1.0, 1e-7);
    check_vec(doubled.mean, Vec3{0.72f, 0.96f, 0.0f}, 1e-6);
}

TEST_CASE(moment_horizontal_mix_lobes) {
    const LobeStatistic a{Vec3{0.36f, 0.48f, 0.8f}, Vec3{1.0f, 0.0f, 0.5f}, 0.2f};
    const LobeStatistic b{Vec3{-0.28f, 0.96f, 0.0f}, Vec3{0.0f, 1.0f, 0.5f}, 0.6f};

    const LobeStatistic quarter = horizontal_mix_lobes(a, b, 0.25f);
    check_vec(quarter.energy, Vec3{0.75f, 0.25f, 0.5f}, 1e-7);
    CHECK_NEAR(quarter.sigma, 0.3, 1e-7);
    // Projection lerps to (0.20, 0.60); z rebuilds from its length, on the
    // side of the lerped z (positive here).
    check_vec(quarter.mean, Vec3{0.20f, 0.60f, 0.7745967f}, 1e-6);
    CHECK_NEAR(length(quarter.mean), 1.0, 1e-6);

    check_lobe(horizontal_mix_lobes(a, b, 0.0f), a, 1e-6);
    check_lobe(horizontal_mix_lobes(a, b, 1.0f), b, 1e-6);

    // Mixing across the horizon: the lerped z is zero, the projection is
    // untouched, and the rebuilt mean lands on the positive side.
    const LobeStatistic below{Vec3{0.36f, 0.48f, -0.8f}, a.energy, a.sigma};
    const LobeStatistic mid = horizontal_mix_lobes(a, below, 0.5f);
    check_vec(mid.mean, Vec3{0.36f, 0.48f, 0.8f}, 1e-6);
}

TEST_CASE(moment_variance_adds_across_interfaces) {
    // Two reflections in series: the mean mirrors twice back to the incident
    // direction, the energies multiply, and the variances add.
    const Vec3 wi{0.5f, 0.0f, 0.8660254f};
    const LobeStatistic once = reflected_lobe(dirac_lobe(wi), Vec3{0.8f, 0.6f, 0.4f}, 0.3f);
    const LobeStatistic twice = reflected_lobe(once, Vec3{0.5f, 1.0f, 0.25f}, 0.4f);
    check_vec(twice.mean, wi, 1e-6);
    check_vec(twice.energy, Vec3{0.4f, 0.6f, 0.1f}, 1e-6);
    CHECK_NEAR(twice.sigma,
               static_cast<f64>(roughness_to_variance(0.3f) + roughness_to_variance(0.4f)), 1e-6);
}

TEST_CASE(moment_reflected_matches_ggx_sampling) {
    // The roughness-to-variance curve is a fit, not an identity, so this case
    // asserts the measured band around it rather than an equality. Measured
    // against the sampler above (32768 Hammersley draws, hemisphere-kept
    // samples): the sampled mean direction sits within 0.41 degrees of the
    // model mean, and the model variance is 7.3 to 10.1 times the sampled
    // angular variance about that mean, across the configurations below. The
    // bands asserted here widen those measured ranges by roughly a factor of
    // two on each side.
    const struct {
        f64 roughness;
        f64 theta;
    } configs[] = {{0.25, 0.0}, {0.25, 30.0}, {0.5, 0.0}, {0.5, 30.0}};

    f64 variance_at_025 = 0.0;
    f64 variance_at_05 = 0.0;
    for (const auto& config : configs) {
        f64 mean_angle = 0.0;
        f64 angular_variance = 0.0;
        f64 kept_fraction = 0.0;
        ggx_reflection_moments(config.roughness, config.theta, mean_angle, angular_variance,
                               kept_fraction);
        // The kept samples are the overwhelming majority in this regime, so
        // the hemisphere truncation is a small correction, not the story.
        CHECK(kept_fraction > 0.90);
        // Mean direction: measured at most 0.41 degrees off; 2 degrees allows
        // five times that.
        CHECK(mean_angle < 0.035);
        // Variance scale: the model sigma over the sampled angular variance,
        // measured in [7.3, 10.1]; asserted in [5, 15].
        const f64 model_sigma =
            static_cast<f64>(roughness_to_variance(static_cast<f32>(config.roughness)));
        const f64 ratio = model_sigma / angular_variance;
        CHECK(ratio > 5.0 && ratio < 15.0);
        if (config.theta == 30.0 && config.roughness == 0.25) {
            variance_at_025 = angular_variance;
        }
        if (config.theta == 30.0 && config.roughness == 0.5) {
            variance_at_05 = angular_variance;
        }
    }
    // The spread grows with roughness, as both the fit and the samples say.
    CHECK(variance_at_05 > variance_at_025);
}
