#include "whale/matte/Matte.h"
#include "test_framework.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

namespace {

using namespace whale;
using namespace whale::matte;

// Convention pinned throughout: `roughness` is perceptual material roughness
// in [0, 1] (clamped), not alpha or alpha2. Zero is a meaningful endpoint:
// the energy-shaped model reduces to Lambert there and the fitted model's
// normal-incidence anchor sits there. Cosines `no_v`/`no_l`/`vo_h` saturate
// to [0, 1]; `vo_l` is signed and clamps to [-1, 1].
//
// Tolerances below were set from an independent double-precision quadrature
// probe: white directional albedo peaks at 1.020 (energy-shaped, roughness 1,
// grazing view) and 1.060 (fitted, roughness 1, grazing view); the fitted
// lobe's unclamped negative dip is about -0.009; the energy-shaped model's
// view/light swap asymmetry peaks at 0.0648 on white. Bounds here carry a
// few 1e-3 of quadrature and float headroom over those measured peaks --
// deliberately not tightened to the claimed unit energy bound, because the
// measured energy-shaped albedo does exceed one at grazing views.

constexpr double kPiD = 3.14159265358979323846;

double pow5_d(double value) {
    const double squared = value * value;
    return squared * squared * value;
}

double oracle_gotanda(double rho, double r, double nov, double nol, double voh) {
    const double a = r * r;
    const double a2 = a * a;
    const double vo_l = 2.0 * voh * voh - 1.0;
    const double cos_ri = vo_l - nov * nol;
    const double a2_13 = a2 + 1.36053;
    const double fr = (1.0 - (0.542026 * a2 + 0.303573 * a) / a2_13) *
                      (1.0 - std::pow(1.0 - nov, 5.0 - 4.0 * a2) / a2_13) *
                      ((-0.733996 * a2 * a + 1.50912 * a2 - 1.16402 * a) *
                           std::pow(1.0 - nov, 1.0 + 1.0 / (39.0 * a2 * a2 + 1.0)) +
                       1.0);
    const double lm = (std::max(1.0 - 2.0 * a, 0.0) * (1.0 - pow5_d(1.0 - nol)) +
                       std::min(2.0 * a, 1.0)) *
                      (1.0 - 0.5 * a * (nol - 1.0)) * nol;
    const double vd = (a2 / ((a2 + 0.09) * (1.31072 + 0.995584 * nov))) *
                      (1.0 - std::pow(1.0 - nol, (1.0 - 0.3726732 * nov * nov) /
                                                      (0.188566 + 0.38841 * nov)));
    const double bp = cos_ri < 0.0 ? 1.4 * nov * nol * cos_ri : cos_ri;
    const double lobe = (21.0 / 20.0) * (1.0 - 0.04) * (fr * lm + vd + bp);
    return rho / kPiD * std::max(lobe, 0.0);
}

double oracle_eon(double rho, double r, double nov, double nol, double vo_l) {
    const double rho_eff = rho * (1.0 + (0.189468 - 0.189468 * rho) * r);
    const double s = vo_l - nov * nol;
    const double s_over_t = std::max(s / std::max(1.0e-6, std::max(nov, nol)), s);
    const double c1 = 0.5 - 2.0 / (3.0 * kPiD);
    const double af = 1.0 - r * (1.0 - 1.0 / (1.0 + c1));
    const double f_ss = af * (1.0 + r * s_over_t);
    const double f_ms = 1.0 - af * (1.0 + r * (0.262048 - 0.262048 * nov));
    return rho_eff * std::max(f_ss + rho_eff * f_ms, 0.0) / kPiD;
}

// Gauss-Legendre nodes and weights on [0, 1], by Newton iteration on the
// Legendre polynomial -- written here so the quadrature oracle in this file
// carries no dependency beyond the module under test.
std::pair<std::vector<double>, std::vector<double>> gauss_legendre_01(int n) {
    std::vector<double> x(static_cast<usize>(n));
    std::vector<double> w(static_cast<usize>(n));
    const int m = (n + 1) / 2;
    for (int i = 0; i < m; ++i) {
        double z = std::cos(kPiD * (static_cast<double>(i) + 0.75) / (static_cast<double>(n) + 0.5));
        double pp = 0.0;
        for (int iteration = 0; iteration < 100; ++iteration) {
            double p1 = 1.0;
            double p2 = 0.0;
            for (int j = 0; j < n; ++j) {
                const double p3 = p2;
                p2 = p1;
                p1 = ((2.0 * static_cast<double>(j) + 1.0) * z * p2 -
                      static_cast<double>(j) * p3) /
                     (static_cast<double>(j) + 1.0);
            }
            pp = static_cast<double>(n) * (z * p1 - p2) / (z * z - 1.0);
            const double dz = p1 / pp;
            z -= dz;
            if (std::fabs(dz) < 1.0e-15) {
                break;
            }
        }
        const double weight = 2.0 / ((1.0 - z * z) * pp * pp);
        x[static_cast<usize>(i)] = 0.5 * (1.0 - z);
        x[static_cast<usize>(n - 1 - i)] = 0.5 * (1.0 + z);
        w[static_cast<usize>(i)] = 0.5 * weight;
        w[static_cast<usize>(n - 1 - i)] = 0.5 * weight;
    }
    return {x, w};
}

// Directional albedo: the hemisphere integral of f * NoL over light
// directions, Gauss-Legendre in NoL by a uniform azimuth grid. The view sits
// at azimuth 0 with polar cosine `no_v`. Returns the (gray) albedo-channel
// integral in double, accumulated from the float module under test.
template <typename Model>
double directional_albedo(Model&& model, f32 roughness, f32 no_v, f32 rho) {
    static const auto nodes = gauss_legendre_01(96);
    constexpr int kAzimuth = 180;
    const double sin_v = std::sqrt(std::max(0.0, 1.0 - static_cast<double>(no_v) * no_v));
    const Vec3 albedo{rho, rho, rho};
    double total = 0.0;
    for (usize iz = 0; iz < nodes.first.size(); ++iz) {
        const double no_l = nodes.first[iz];
        const double sin_l = std::sqrt(std::max(0.0, 1.0 - no_l * no_l));
        for (int ia = 0; ia < kAzimuth; ++ia) {
            const double phi = 2.0 * kPiD * (static_cast<double>(ia) + 0.5) / kAzimuth;
            const double vo_l = std::clamp(
                static_cast<double>(no_v) * no_l + sin_v * sin_l * std::cos(phi), -1.0, 1.0);
            const Vec3 value = model(albedo, roughness, no_v, static_cast<f32>(no_l),
                                     static_cast<f32>(vo_l));
            total += static_cast<double>(value.x) * nodes.second[iz] *
                     (2.0 * kPiD / kAzimuth) * no_l;
        }
    }
    return total;
}

bool finite_vec(const Vec3& value) {
    return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
}

bool nonnegative_vec(const Vec3& value) { return value.x >= 0.0f && value.y >= 0.0f && value.z >= 0.0f; }

} // namespace

TEST_CASE(matte_eon_zero_roughness_is_lambert) {
    const Vec3 albedo{0.7f, 0.4f, 0.9f};
    for (const f32 no_v : {0.0f, 0.3f, 0.7f, 1.0f}) {
        for (const f32 no_l : {0.0f, 0.2f, 0.9f, 1.0f}) {
            for (const f32 vo_l : {-1.0f, -0.2f, 0.0f, 0.5f, 1.0f}) {
                const Vec3 value = eon(albedo, 0.0f, no_v, no_l, vo_l);
                CHECK_NEAR(value.x, 0.7 / kPiD, 1.0e-6);
                CHECK_NEAR(value.y, 0.4 / kPiD, 1.0e-6);
                CHECK_NEAR(value.z, 0.9 / kPiD, 1.0e-6);
            }
        }
    }
}

TEST_CASE(matte_gotanda_normal_incidence_anchor) {
    // Hand-computed at NoV = NoL = VoH = 1, roughness 0: the view factor is 1
    // (every pow term is pow(0, positive) = 0), the light factor is 1, the
    // back-scatter term is 0 (Cosri = VoL - NoV*NoL = 0), so the bracket is 1
    // and the scale is (21/20) * (1 - 0.04) = 1.008.
    const Vec3 albedo{1.0f, 0.5f, 0.25f};
    const Vec3 value = gotanda(albedo, 0.0f, 1.0f, 1.0f, 1.0f);
    CHECK_NEAR(value.x, 1.0 * 1.008 / kPiD, 1.0e-6);
    CHECK_NEAR(value.y, 0.5 * 1.008 / kPiD, 1.0e-6);
    CHECK_NEAR(value.z, 0.25 * 1.008 / kPiD, 1.0e-6);
}

TEST_CASE(matte_gotanda_matches_oracle_grid) {
    for (const f32 r : {0.0f, 0.25f, 0.5f, 0.75f, 1.0f}) {
        for (const f32 no_v : {0.05f, 0.3f, 0.55f, 0.8f, 1.0f}) {
            for (const f32 no_l : {0.05f, 0.3f, 0.55f, 0.8f, 1.0f}) {
                for (const f32 vo_h : {0.0f, 0.35f, 0.65f, 0.9f, 1.0f}) {
                    const Vec3 value = gotanda(Vec3{1.0f, 1.0f, 1.0f}, r, no_v, no_l, vo_h);
                    const double expected =
                        oracle_gotanda(1.0, r, no_v, no_l, vo_h);
                    const double tol = 2.0e-5 + 2.0e-5 * std::fabs(expected);
                    CHECK_NEAR(value.x, expected, tol);
                    CHECK(nonnegative_vec(value));
                    CHECK(finite_vec(value));
                }
            }
        }
    }
}

TEST_CASE(matte_eon_matches_oracle_grid) {
    for (const f32 r : {0.0f, 0.25f, 0.5f, 0.75f, 1.0f}) {
        for (const f32 no_v : {0.1f, 0.35f, 0.6f, 0.85f, 1.0f}) {
            for (const f32 no_l : {0.1f, 0.35f, 0.6f, 0.85f, 1.0f}) {
                for (const f32 vo_l : {-1.0f, -0.4f, 0.0f, 0.4f, 0.9f}) {
                    const Vec3 value = eon(Vec3{0.8f, 0.8f, 0.8f}, r, no_v, no_l, vo_l);
                    const double expected =
                        oracle_eon(0.8, r, no_v, no_l, vo_l);
                    const double tol = 2.0e-5 + 2.0e-5 * std::fabs(expected);
                    CHECK_NEAR(value.x, expected, tol);
                    CHECK(finite_vec(value));
                }
            }
        }
    }
}

TEST_CASE(matte_gotanda_lobe_saturates_at_zero) {
    // Feasible grazing back-scatter point (view at cosine 0.7, light at
    // cosine 0.1, azimuth opposed): the unclamped fitted bracket is
    // negative there (about -0.009 in BRDF units on white), and the module
    // saturates the lobe at zero. Build VoH from the direction geometry so
    // the point is a real direction pair, not a cosine-cube corner.
    const double no_v = 0.7;
    const double no_l = 0.1;
    const double vo_l = no_v * no_l -
                        std::sqrt(1.0 - no_v * no_v) * std::sqrt(1.0 - no_l * no_l);
    const f32 vo_h = static_cast<f32>(std::sqrt(std::max(0.0, (1.0 + vo_l) * 0.5)));
    const Vec3 value = gotanda(Vec3{1.0f, 1.0f, 1.0f}, 0.0f, 0.7f, 0.1f, vo_h);
    CHECK_NEAR(value.x, 0.0, 1.0e-7);
    CHECK_NEAR(value.y, 0.0, 1.0e-7);
    CHECK_NEAR(value.z, 0.0, 1.0e-7);
    // The same saturation covers cosine triples no direction pair produces.
    const Vec3 corner = gotanda(Vec3{1.0f, 1.0f, 1.0f}, 0.0f, 1.0f, 1.0f, 0.0f);
    CHECK_NEAR(corner.x, 0.0, 1.0e-7);
    const Vec3 eon_corner = eon(Vec3{1.0f, 1.0f, 1.0f}, 1.0f, 1.0f, 1.0f, -1.0f);
    CHECK_NEAR(eon_corner.x, 0.0, 1.0e-7);
}

TEST_CASE(matte_directional_albedo_bounds) {
    // The quadrature itself is checked first: the GL weights sum to one, so
    // a Lambert lobe would integrate to exactly the albedo (the model's own
    // r=0 case below asserts the same through the module).
    double eon_max = 0.0;
    double gotanda_max = 0.0;
    for (const f32 r : {0.0f, 0.25f, 0.5f, 0.75f, 1.0f}) {
        for (const f32 no_v : {0.0f, 0.1f, 0.3f, 0.5f, 0.8f, 1.0f}) {
            const double eon_albedo = directional_albedo(
                [](const Vec3& albedo, f32 roughness, f32 nv, f32 nl, f32 vl) {
                    return eon(albedo, roughness, nv, nl, vl);
                },
                r, no_v, 1.0f);
            const double gotanda_albedo = directional_albedo(
                [](const Vec3& albedo, f32 roughness, f32 nv, f32 nl, f32 vl) {
                    const f32 vh = static_cast<f32>(
                        std::sqrt(std::max(0.0f, (1.0f + vl) * 0.5f)));
                    return gotanda(albedo, roughness, nv, nl, vh);
                },
                r, no_v, 1.0f);
            CHECK(eon_albedo >= 0.0);
            CHECK(gotanda_albedo >= 0.0);
            // Measured peaks (independent probe): 1.020 and 1.060. The
            // bounds carry quadrature headroom; neither model is asserted
            // under a hard unit bound it does not meet.
            CHECK(eon_albedo <= 1.025);
            CHECK(gotanda_albedo <= 1.07);
            eon_max = std::max(eon_max, eon_albedo);
            gotanda_max = std::max(gotanda_max, gotanda_albedo);
        }
    }
    // Both peaks are real (grazing view, roughness 1), not quadrature noise:
    // the maxima must land in the measured neighbourhoods.
    CHECK(eon_max > 1.01);
    CHECK(eon_max <= 1.025);
    CHECK(gotanda_max > 1.04);
    CHECK(gotanda_max <= 1.07);
    // At normal view the energy-shaped white albedo is exactly one at every
    // roughness in the probe; pin that anchor point through the module.
    for (const f32 r : {0.0f, 0.5f, 1.0f}) {
        const double albedo = directional_albedo(
            [](const Vec3& a, f32 roughness, f32 nv, f32 nl, f32 vl) {
                return eon(a, roughness, nv, nl, vl);
            },
            r, 1.0f, 1.0f);
        CHECK_NEAR(albedo, 1.0, 2.0e-3);
    }
    // Mid-gray energy-shaped albedo stays within the measured band (peak
    // 0.553 on rho = 0.5 in the probe).
    double gray_max = 0.0;
    for (const f32 no_v : {0.0f, 0.5f, 1.0f}) {
        const double albedo = directional_albedo(
            [](const Vec3& a, f32 roughness, f32 nv, f32 nl, f32 vl) {
                return eon(a, roughness, nv, nl, vl);
            },
            1.0f, no_v, 0.5f);
        gray_max = std::max(gray_max, albedo);
    }
    CHECK(gray_max <= 0.565);
    CHECK(gray_max >= 0.0);
}

TEST_CASE(matte_continuity_across_cosri_zero) {
    // The fitted model's forward/back branch switches at Cosri = 0, where
    // both branches read zero, so the value is continuous with a kink: the
    // jump across a symmetric pair shrinks linearly with the pair width
    // (measured: about 4.5e-4 across +-1e-3 in VoL, scaling by 100 per
    // decade). No discontinuity is asserted away -- only that the jump
    // vanishes with the width.
    const Vec3 white{1.0f, 1.0f, 1.0f};
    for (const f32 r : {0.0f, 0.5f, 1.0f}) {
        for (const std::pair<f32, f32>& pair :
             {std::pair{0.2f, 0.8f}, std::pair{0.5f, 0.5f}, std::pair{0.05f, 0.95f},
              std::pair{0.9f, 0.3f}}) {
            const double vo_l_star = static_cast<double>(pair.first) * pair.second;
            const auto at = [&](double delta) {
                const f32 vo_h = static_cast<f32>(
                    std::sqrt(std::clamp((1.0 + vo_l_star + delta) * 0.5, 0.0, 1.0)));
                return static_cast<double>(
                    gotanda(white, r, pair.first, pair.second, vo_h).x);
            };
            const double jump_wide = std::fabs(at(1.0e-3) - at(-1.0e-3));
            const double jump_narrow = std::fabs(at(1.0e-5) - at(-1.0e-5));
            CHECK(jump_wide < 1.0e-3);
            CHECK(jump_narrow < 5.0e-5);
            CHECK(jump_narrow < jump_wide * 0.05);
        }
    }
    // The energy-shaped model's max() shaping switches at S = 0 the same way.
    for (const std::pair<f32, f32>& pair :
         {std::pair{0.2f, 0.8f}, std::pair{0.5f, 0.5f}, std::pair{0.05f, 0.95f}}) {
        const f32 vo_l_star = pair.first * pair.second;
        const double jump_wide = std::fabs(
            static_cast<double>(eon(white, 0.8f, pair.first, pair.second, vo_l_star + 1.0e-3f).x) -
            static_cast<double>(eon(white, 0.8f, pair.first, pair.second, vo_l_star - 1.0e-3f).x));
        const double jump_narrow = std::fabs(
            static_cast<double>(eon(white, 0.8f, pair.first, pair.second, vo_l_star + 1.0e-5f).x) -
            static_cast<double>(eon(white, 0.8f, pair.first, pair.second, vo_l_star - 1.0e-5f).x));
        CHECK(jump_wide < 1.0e-3);
        CHECK(jump_narrow < jump_wide * 0.05);
    }
}

TEST_CASE(matte_extremes_finite_and_sanitized) {
    const Vec3 white{1.0f, 1.0f, 1.0f};
    const f32 nan = std::numeric_limits<f32>::quiet_NaN();
    const f32 inf = std::numeric_limits<f32>::infinity();
    // Feasible direction pairs pushed into both grazing limits stay finite
    // and (on a white albedo) non-negative.
    for (const f32 no_v : {0.0f, 1.0e-6f, 1.0e-4f, 1.0e-3f, 0.01f, 0.1f, 1.0f}) {
        for (const f32 no_l : {0.0f, 1.0e-6f, 1.0e-4f, 1.0e-3f, 0.01f, 0.1f, 1.0f}) {
            const double sin_v = std::sqrt(std::max(0.0, 1.0 - static_cast<double>(no_v) * no_v));
            const double sin_l = std::sqrt(std::max(0.0, 1.0 - static_cast<double>(no_l) * no_l));
            for (const double cos_phi : {-1.0, 0.0, 1.0}) {
                const double vo_l_d = std::clamp(static_cast<double>(no_v) * no_l +
                                                     sin_v * sin_l * cos_phi,
                                                 -1.0, 1.0);
                const f32 vo_l = static_cast<f32>(vo_l_d);
                const f32 vo_h = static_cast<f32>(std::sqrt(std::max(0.0, (1.0 + vo_l_d) * 0.5)));
                for (const f32 r : {0.0f, 0.5f, 1.0f}) {
                    const Vec3 e = eon(white, r, no_v, no_l, vo_l);
                    const Vec3 g = gotanda(white, r, no_v, no_l, vo_h);
                    CHECK(finite_vec(e));
                    CHECK(finite_vec(g));
                    CHECK(nonnegative_vec(e));
                    CHECK(nonnegative_vec(g));
                }
            }
        }
    }
    // The double-grazing corner of the shaping term is large but finite:
    // the 1e-6 denominator guard caps it near 2.5e5 at roughness 1.
    const Vec3 corner = eon(white, 1.0f, 0.0f, 0.0f, 1.0f);
    CHECK(finite_vec(corner));
    CHECK(corner.x > 1.0e5f);
    // Out-of-range inputs clamp exactly onto their in-range counterparts.
    CHECK_NEAR(eon(white, 5.0f, 0.4f, 0.6f, 0.2f).x, eon(white, 1.0f, 0.4f, 0.6f, 0.2f).x, 1.0e-7);
    CHECK_NEAR(eon(white, 0.5f, 2.0f, 0.6f, 0.2f).x, eon(white, 0.5f, 1.0f, 0.6f, 0.2f).x, 1.0e-7);
    CHECK_NEAR(eon(white, 0.5f, 0.4f, 0.6f, 3.0f).x, eon(white, 0.5f, 0.4f, 0.6f, 1.0f).x, 1.0e-7);
    CHECK_NEAR(gotanda(white, 0.5f, 0.4f, 0.6f, -2.0f).x, gotanda(white, 0.5f, 0.4f, 0.6f, 0.0f).x,
               1.0e-7);
    // Non-finite inputs read as zero: roughness 0 therefore means Lambert on
    // the cleaned albedo.
    const Vec3 cleaned = eon(Vec3{nan, 0.5f, inf}, nan, nan, nan, nan);
    CHECK(finite_vec(cleaned));
    CHECK_NEAR(cleaned.x, 0.0, 1.0e-7);
    CHECK_NEAR(cleaned.y, 0.5 / kPiD, 1.0e-6);
    CHECK_NEAR(cleaned.z, 0.0, 1.0e-7);
    const Vec3 cleaned_gotanda = gotanda(Vec3{nan, nan, nan}, inf, inf, inf, inf);
    CHECK(finite_vec(cleaned_gotanda));
}

TEST_CASE(matte_ggx_rough_wrapper_identity) {
    const Vec3 albedo{0.9f, 0.6f, 0.3f};
    for (const f32 r : {0.0f, 0.25f, 0.5f, 0.75f, 1.0f}) {
        for (const f32 w : {0.0f, 0.25f, 0.5f, 0.75f, 1.0f}) {
            for (const f32 no_v : {0.0f, 0.3f, 0.7f, 1.0f}) {
                for (const f32 no_l : {0.0f, 0.4f, 0.8f, 1.0f}) {
                    for (const f32 vo_h : {0.0f, 0.45f, 0.8f, 1.0f}) {
                        const Vec3 wrapped = ggx_rough(albedo, r, no_v, no_l, vo_h, 0.33f, w);
                        const f32 vo_l = 2.0f * vo_h * vo_h - 1.0f;
                        const Vec3 direct = eon(albedo, r * 0.4f * w, no_v, no_l, vo_l);
                        CHECK_NEAR(wrapped.x, direct.x, 1.0e-6);
                        CHECK_NEAR(wrapped.y, direct.y, 1.0e-6);
                        CHECK_NEAR(wrapped.z, direct.z, 1.0e-6);
                    }
                }
            }
        }
    }
    // NoH does not enter this form, and weight zero is plain Lambert.
    const Vec3 a = ggx_rough(albedo, 0.7f, 0.4f, 0.6f, 0.8f, 0.0f, 0.9f);
    const Vec3 b = ggx_rough(albedo, 0.7f, 0.4f, 0.6f, 0.8f, 1.0f, 0.9f);
    CHECK_NEAR(a.x, b.x, 1.0e-7);
    const Vec3 lambert = ggx_rough(albedo, 1.0f, 0.3f, 0.7f, 0.5f, 0.5f, 0.0f);
    CHECK_NEAR(lambert.x, 0.9 / kPiD, 1.0e-6);
    CHECK_NEAR(lambert.y, 0.6 / kPiD, 1.0e-6);
    // The weight clamps to [0, 1] exactly like the roughness does.
    CHECK_NEAR(ggx_rough(albedo, 0.7f, 0.4f, 0.6f, 0.8f, 0.5f, 5.0f).x,
               ggx_rough(albedo, 0.7f, 0.4f, 0.6f, 0.8f, 0.5f, 1.0f).x, 1.0e-7);
}

TEST_CASE(matte_eon_asymmetry_bounded_not_reciprocal) {
    const Vec3 white{1.0f, 1.0f, 1.0f};
    // Analytic asymmetry point: white, roughness 1, NoV = 0, NoL = 1,
    // VoL = 0 (a tangent view and a normal light). S = 0, so the shaping
    // term is AF either way; only the view-shaped remainder moves.
    // Swapped, the bracket is AF + (1 - AF) = 1 exactly, so the value is
    // 1/pi. The unswapped bracket is AF + (1 - AF * (1 + g1)) with
    // AF = 1 - (1 - 1/(1 + c1)) and c1 = 1/2 - 2/(3 pi) at roughness 1.
    const double c1 = 0.5 - 2.0 / (3.0 * kPiD);
    const double af = 1.0 - (1.0 - 1.0 / (1.0 + c1));
    const double expected_diff = af * 0.262048 / kPiD;
    const Vec3 forward = eon(white, 1.0f, 0.0f, 1.0f, 0.0f);
    const Vec3 swapped = eon(white, 1.0f, 1.0f, 0.0f, 0.0f);
    CHECK_NEAR(swapped.x, 1.0 / kPiD, 1.0e-6);
    CHECK_NEAR(std::fabs(static_cast<double>(forward.x) - swapped.x), expected_diff, 1.0e-5);
    CHECK(expected_diff > 0.06);
    // Grid bound: the swap asymmetry on white peaks at the analytic maximum
    // above (measured 0.0648 in the probe); reciprocity is never asserted.
    double max_diff = 0.0;
    for (const f32 r : {0.2f, 0.5f, 0.8f, 1.0f}) {
        for (int iv = 0; iv <= 10; ++iv) {
            for (int il = 0; il <= 10; ++il) {
                const f32 no_v = static_cast<f32>(iv) * 0.1f;
                const f32 no_l = static_cast<f32>(il) * 0.1f;
                if (no_v == 0.0f && no_l == 0.0f) {
                    continue; // the shaping singularity corner, covered elsewhere
                }
                const double sin_v = std::sqrt(std::max(0.0, 1.0 - static_cast<double>(no_v) * no_v));
                const double sin_l = std::sqrt(std::max(0.0, 1.0 - static_cast<double>(no_l) * no_l));
                for (const double cos_phi : {-1.0, -0.5, 0.0, 0.5, 1.0}) {
                    const f32 vo_l = static_cast<f32>(
                        std::clamp(static_cast<double>(no_v) * no_l + sin_v * sin_l * cos_phi,
                                   -1.0, 1.0));
                    const double diff = std::fabs(static_cast<double>(
                        eon(white, r, no_v, no_l, vo_l).x - eon(white, r, no_l, no_v, vo_l).x));
                    max_diff = std::max(max_diff, diff);
                }
            }
        }
    }
    CHECK(max_diff <= 0.066);
    CHECK(max_diff > 0.05);
    // Where the model is reciprocal by construction it stays reciprocal:
    // at roughness 0 both directions read plain Lambert. (At NoV == NoL the
    // swapped call is the same call, so no check is needed there.)
    for (const f32 no_v : {0.1f, 0.4f, 0.9f}) {
        for (const f32 no_l : {0.2f, 0.6f, 1.0f}) {
            CHECK_NEAR(eon(white, 0.0f, no_v, no_l, 0.1f).x, eon(white, 0.0f, no_l, no_v, 0.1f).x,
                       1.0e-6);
        }
    }
}
