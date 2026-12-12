#include "whale/bulge/Bulge.h"
#include "test_framework.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "whale/renderer/PbrMath.h"

namespace {

using namespace whale;
using namespace whale::bulge;

// Convention pinned throughout: `alpha2` here is the *squared* width, the
// square of the ellipsoid's in-plane axis ratio. Where a visible density
// is written in terms of the unsquared width, the conversion is
// `width = sqrt(alpha2)`, and the disk under a square root in such a form
// is exactly `projected_area` below.

constexpr double kPiD = 3.14159265358979323846;

double saturate_d(double value) { return std::clamp(value, 0.0, 1.0); }

Vec3 view_from_no_v(f32 no_v) {
    return {std::sqrt(std::fmax(1.0f - no_v * no_v, 0.0f)), 0.0f, no_v};
}

f64 distribution_d(const Vec3& micro, f32 alpha2) {
    return static_cast<f64>(whale::renderer::pbr::distribution_ggx(micro.z, alpha2));
}

// Midpoint quadrature over the sphere in (z, phi) cells: `hemisphere`
// restricts z to [0, 1], otherwise z spans the whole sphere [-1, 1]. The
// distinction matters here -- the projected area and the visible density
// are whole-sphere quantities, and the tests below pin both domains.
template <typename F>
double sphere_integral(int nz, int np, bool hemisphere, F&& integrand) {
    std::vector<double> cos_phi(static_cast<usize>(np));
    std::vector<double> sin_phi(static_cast<usize>(np));
    for (int ip = 0; ip < np; ++ip) {
        const double phi = 2.0 * kPiD * (static_cast<double>(ip) + 0.5) / static_cast<double>(np);
        cos_phi[static_cast<usize>(ip)] = std::cos(phi);
        sin_phi[static_cast<usize>(ip)] = std::sin(phi);
    }
    const double z_min = hemisphere ? 0.0 : -1.0;
    const double dz = (hemisphere ? 1.0 : 2.0) / static_cast<double>(nz);
    double total = 0.0;
    for (int iz = 0; iz < nz; ++iz) {
        const double z = z_min + (static_cast<double>(iz) + 0.5) * dz;
        const double ring = std::sqrt(std::fmax(1.0 - z * z, 0.0));
        for (int ip = 0; ip < np; ++ip) {
            const Vec3 micro{static_cast<f32>(ring * cos_phi[static_cast<usize>(ip)]),
                             static_cast<f32>(ring * sin_phi[static_cast<usize>(ip)]),
                             static_cast<f32>(z)};
            total += integrand(micro);
        }
    }
    return total * dz * (2.0 * kPiD / static_cast<double>(np));
}

// The stratified point set the sampler tests draw from: x evenly spaced,
// y the bit-reversed radical inverse. Written out here so the test carries
// no link dependency beyond the module under test.
Vec2 stratified_point(u32 index, u32 count) {
    u32 bits = index;
    bits = ((bits & 0x55555555u) << 1u) | ((bits & 0xAAAAAAAAu) >> 1u);
    bits = ((bits & 0x33333333u) << 2u) | ((bits & 0xCCCCCCCCu) >> 2u);
    bits = ((bits & 0x0F0F0F0Fu) << 4u) | ((bits & 0xF0F0F0F0u) >> 4u);
    bits = ((bits & 0x00FF00FFu) << 8u) | ((bits & 0xFF00FF00u) >> 8u);
    bits = (bits << 16u) | (bits >> 16u);
    const f32 x = static_cast<f32>(index) / static_cast<f32>(count);
    const f32 y = static_cast<f32>(bits) * 2.3283064365386963e-10f;
    return {x, y};
}

bool finite_vec(const Vec3& value) {
    return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
}

} // namespace

TEST_CASE(bulge_projected_area_matches_full_sphere_integral) {
    // The projected area is the whole-sphere integral of the view-weighted
    // density -- not the hemisphere's share, which is (NoV + PA) / 2. Both
    // domains are pinned here so the distinction cannot silently flip.
    // A needle width is excluded: its density is a spike the midpoint grid
    // misses entirely, and the needle is covered by its anchor instead.
    for (const f32 alpha2 : {0.0625f, 0.25f, 0.5f, 1.0f}) {
        for (const f32 no_v : {0.0f, 0.2f, 0.5f, 1.0f}) {
            const Vec3 view = view_from_no_v(no_v);
            const auto weighted = [&](const Vec3& micro) {
                return saturate_d(static_cast<double>(dot(view, micro))) *
                       static_cast<double>(
                           whale::renderer::pbr::distribution_ggx(std::fabs(micro.z), alpha2));
            };
            const double whole = sphere_integral(800, 360, false, weighted);
            const double above = sphere_integral(800, 360, true, weighted);
            const double area = static_cast<double>(projected_area(alpha2, no_v));
            CHECK_NEAR(whole, area, 5.0e-3);
            CHECK_NEAR(above, (static_cast<double>(no_v) + area) * 0.5, 5.0e-3);
        }
    }
}

TEST_CASE(bulge_projected_area_anchors_and_symmetry) {
    for (const f32 alpha2 : {0.0f, 0.01f, 0.25f, 1.0f}) {
        CHECK_NEAR(projected_area(alpha2, 1.0f), 1.0f, 1.0e-6);
        CHECK_NEAR(projected_area(alpha2, 0.0f), std::sqrt(alpha2), 1.0e-6);
    }
    for (int i = 0; i <= 10; ++i) {
        const f32 no_v = static_cast<f32>(i) * 0.1f;
        CHECK_NEAR(projected_area(1.0f, no_v), 1.0f, 1.0e-6);
        CHECK_NEAR(projected_area(0.0f, no_v), no_v, 1.0e-6);
        CHECK_NEAR(projected_area(0.25f, -no_v), projected_area(0.25f, no_v), 1.0e-7);
    }
    // Monotone widening in the width, at a fixed view.
    bool monotone = true;
    f32 previous = projected_area(0.0f, 0.3f);
    for (int i = 1; i <= 100; ++i) {
        const f32 current = projected_area(static_cast<f32>(i) * 0.01f, 0.3f);
        monotone = monotone && (previous <= current + 1.0e-7f);
        previous = current;
    }
    CHECK(monotone);

    // The axes form agrees with the scalar form on (alpha, alpha, 1), is
    // non-negative, and is homogeneous of degree one in the axes.
    const Vec3 dirs[] = {{0.0f, 0.0f, 1.0f}, {0.6f, 0.0f, 0.8f}, {0.0f, 0.6f, -0.8f}, {1.0f, 0.0f, 0.0f}};
    for (const f32 alpha : {0.0f, 0.25f, 0.5f, 1.0f}) {
        for (const Vec3& dir : dirs) {
            const f32 axes_area = projected_area(Vec3{alpha, alpha, 1.0f}, dir);
            CHECK(axes_area >= 0.0f);
            CHECK_NEAR(axes_area, projected_area(alpha * alpha, dir.z), 1.0e-6);
        }
    }
    const Vec3 axes{0.3f, 0.7f, 1.0f};
    const Vec3 dir = normalize(Vec3{1.0f, 2.0f, 3.0f});
    const f32 scaled = projected_area(axes * 2.5f, dir);
    CHECK_NEAR(scaled, 2.5f * projected_area(axes, dir),
               1.0e-6 * std::fmax(1.0f, scaled));
    // Negative axes clamp away, a non-finite width reads as the needle.
    CHECK_NEAR(projected_area(Vec3{-1.0f, 0.5f, 1.0f}, dir),
               projected_area(Vec3{0.0f, 0.5f, 1.0f}, dir), 1.0e-7);
    CHECK_NEAR(projected_area(std::numeric_limits<f32>::quiet_NaN(), 0.5f), 0.5f, 1.0e-6);
    CHECK_NEAR(projected_area(4.0f, 0.5f), projected_area(1.0f, 0.5f), 1.0e-7);
}

TEST_CASE(bulge_surface_area) {
    // Exact anchors at the needle and the sphere, in both forms.
    CHECK_NEAR(surface_area(0.0f), 2.0f, 1.0e-6);
    CHECK_NEAR(surface_area(1.0f), 4.0f, 1.0e-6);
    CHECK_NEAR(surface_area(Vec3{1.0f, 1.0f, 1.0f}), 4.0f, 1.0e-6);
    CHECK_NEAR(surface_area(Vec3{0.0f, 0.0f, 1.0f}), 2.0f, 1.0e-6);
    CHECK_NEAR(surface_area(Vec3{1.0f, 0.0f, 0.0f}), 2.0f, 1.0e-6);
    for (const f32 alpha2 : {0.0f, 0.01f, 0.0625f, 0.25f, 0.5f, 1.0f}) {
        const f32 alpha = std::sqrt(alpha2);
        CHECK_NEAR(surface_area(alpha2), surface_area(Vec3{alpha, alpha, 1.0f}), 1.0e-6);
    }

    // The fit against its defining integral, (1/pi) * integral of |a . u|
    // over the whole sphere. This is an approximation with a measured
    // error of up to about 2.1 percent, so the tolerance is relative and
    // loose -- anything tighter would be asserting the fit is exact.
    const auto area_oracle = [](const Vec3& axes) {
        const double integral = sphere_integral(400, 200, false, [&](const Vec3& u) {
            return static_cast<double>(length(axes * u));
        });
        return integral / kPiD;
    };
    for (const f32 alpha : {0.1f, 0.25f, 0.5f, 0.70710678f, 1.0f}) {
        const Vec3 axes{alpha, alpha, 1.0f};
        const double oracle = area_oracle(axes);
        const double area = static_cast<double>(surface_area(axes));
        CHECK_NEAR(area, oracle, 0.03 * oracle);
        CHECK_NEAR(static_cast<double>(surface_area(alpha * alpha)), oracle, 0.03 * oracle);
    }
    for (const Vec3& axes : {Vec3{0.25f, 0.5f, 1.0f}, Vec3{0.1f, 0.9f, 0.3f}}) {
        const double oracle = area_oracle(axes);
        CHECK_NEAR(static_cast<double>(surface_area(axes)), oracle, 0.03 * oracle);
    }

    // Monotone in the width and non-negative after cleaning.
    bool monotone = true;
    f32 previous = surface_area(0.0f);
    for (int i = 1; i <= 100; ++i) {
        const f32 current = surface_area(static_cast<f32>(i) * 0.01f);
        monotone = monotone && (previous <= current + 1.0e-7f);
        previous = current;
    }
    CHECK(monotone);
    CHECK_NEAR(surface_area(Vec3{-1.0f, -2.0f, -3.0f}), 0.0f, 1.0e-6);
}

TEST_CASE(bulge_visible_density_normalisation_and_gloss_relation) {
    // Whole-sphere normalization, including a view below the horizon
    // (NoV < 0): the density is even under the simultaneous flip, so the
    // whole-sphere mass stays one there too.
    for (const f32 alpha2 : {0.0625f, 0.25f, 1.0f}) {
        for (const f32 no_v : {-0.5f, 0.2f, 0.5f, 1.0f}) {
            const Vec3 view = view_from_no_v(no_v);
            const double whole = sphere_integral(800, 360, false, [&](const Vec3& micro) {
                return static_cast<double>(
                    visible_density(alpha2, no_v, dot(view, micro), micro.z));
            });
            CHECK_NEAR(whole, 1.0, 5.0e-3);
        }
        // The share above the horizon is (NoV + PA) / (2 * PA), one on axis.
        for (const f32 no_v : {0.2f, 0.5f, 1.0f}) {
            const Vec3 view = view_from_no_v(no_v);
            const double above = sphere_integral(800, 360, true, [&](const Vec3& micro) {
                return static_cast<double>(
                    visible_density(alpha2, no_v, dot(view, micro), micro.z));
            });
            const double area = static_cast<double>(projected_area(alpha2, no_v));
            CHECK_NEAR(above, (static_cast<double>(no_v) + area) / (2.0 * area), 5.0e-3);
        }
    }

    // Assembly at fixed directions: view-weighted density over area.
    const Vec3 view = view_from_no_v(0.4f);
    const Vec3 micros[] = {normalize(Vec3{0.3f, 0.4f, 0.8f}), normalize(Vec3{-0.5f, 0.2f, 0.6f}),
                           Vec3{0.0f, 0.0f, 1.0f}};
    for (const f32 alpha2 : {0.0625f, 0.25f, 1.0f}) {
        for (const Vec3& micro : micros) {
            const double expected = distribution_d(micro, alpha2) *
                                    saturate_d(static_cast<double>(dot(view, micro))) /
                                    static_cast<double>(projected_area(alpha2, view.z));
            const double actual =
                static_cast<double>(visible_density(alpha2, view.z, dot(view, micro), micro.z));
            CHECK_NEAR(actual, expected, 1.0e-6 * std::fmax(1.0, expected));
        }
    }

    // Unseen normals carry no density; at a sphere width the density is
    // the plain cosine over pi, independent of the normal's own cosine.
    CHECK_NEAR(visible_density(0.25f, 0.5f, -0.2f, 0.8f), 0.0f, 0.0f);
    CHECK_NEAR(visible_density(1.0f, 0.5f, 0.7f, 0.3f), 0.7f / 3.141592653589793f, 1.0e-6);
    CHECK_NEAR(visible_density(0.0f, 0.0f, 0.5f, 0.5f), 0.0f, 0.0f);
    CHECK_NEAR(visible_density(0.0f, 1.0f, 1.0f, 1.0f), 0.0f, 0.0f);

    // The hemisphere-normalised form of the same density, written out:
    // D * G1 * VoM / NoV with G1 = 2*NoV / (NoV + PA). It differs from the
    // whole-sphere density above by exactly 2*PA / (NoV + PA) -- one on
    // axis, two at the horizon limit -- so the two must never be merged.
    for (const f32 alpha2 : {0.0625f, 0.25f, 1.0f}) {
        for (const f32 no_v : {0.2f, 0.5f, 1.0f}) {
            const f32 area = projected_area(alpha2, no_v);
            const f32 g1 = 2.0f * no_v / (no_v + area);
            for (const Vec3& micro : micros) {
                const f32 vo_m = dot(view_from_no_v(no_v), micro);
                if (vo_m <= 0.0f || micro.z <= 0.0f) {
                    continue;
                }
                const f32 hemisphere_density =
                    distribution_d(micro, alpha2) * static_cast<double>(g1) *
                    static_cast<double>(vo_m) / static_cast<double>(no_v);
                const double whole_density = static_cast<double>(visible_density(alpha2, no_v, vo_m, micro.z)) *
                                             (2.0 * static_cast<double>(area) /
                                              (static_cast<double>(no_v) + static_cast<double>(area)));
                CHECK_NEAR(whole_density, hemisphere_density,
                           1.0e-5 * std::fmax(1.0, hemisphere_density));
            }
        }
    }
}

TEST_CASE(bulge_pdf_and_sampler_agree_on_axis) {
    // On axis the sampler's support is the whole upper cap, area 2*pi, so
    // the mean reciprocal density over its own draws lands there. The
    // stratified set makes the number reproducible on any machine.
    constexpr u32 count = 65536u;
    for (const f32 alpha2 : {0.0625f, 0.25f, 1.0f}) {
        const Vec3 view{0.0f, 0.0f, 1.0f};
        double reciprocal_sum = 0.0;
        u32 seen = 0;
        u32 below = 0;
        double max_unit_deviation = 0.0;
        for (u32 i = 0; i < count; ++i) {
            const VisibleSample sample = sample_visible(stratified_point(i, count), alpha2, view);
            if (sample.pdf > 0.0f && std::isfinite(sample.pdf)) {
                reciprocal_sum += 1.0 / static_cast<double>(sample.pdf);
                ++seen;
            }
            if (sample.micro_normal.z < 0.0f) {
                ++below;
            }
            max_unit_deviation = std::fmax(
                max_unit_deviation, std::fabs(static_cast<double>(length(sample.micro_normal)) - 1.0));
        }
        CHECK(seen == count);
        CHECK(below == 0u);
        CHECK(max_unit_deviation <= 1.0e-5);
        CHECK_NEAR(reciprocal_sum / static_cast<double>(seen), 2.0 * kPiD, 0.04 * 2.0 * kPiD);
    }
}

TEST_CASE(bulge_sampler_off_axis_moments_and_support) {
    // Off axis the reciprocal-density mean carries a heavy tail near the
    // edge of the support, so it is not asserted. What must hold instead:
    // the sampler's own density of each draw matches the reported pdf, a
    // bounded moment of the draws matches the density's moment by
    // quadrature, and draws are allowed below the horizon.
    constexpr u32 count = 65536u;
    struct Config {
        f32 alpha2;
        f32 no_v;
    };
    const Vec3 light = normalize(Vec3{1.0f, 0.3f, 1.0f});
    for (const Config& config : {Config{0.0625f, 0.5f}, Config{0.25f, 0.5f}, Config{0.25f, 0.2f},
                                 Config{1.0f, 0.5f}}) {
        const Vec3 view = view_from_no_v(config.no_v);
        const double oracle = sphere_integral(400, 180, false, [&](const Vec3& micro) {
            return saturate_d(static_cast<double>(dot(micro, light))) *
                   static_cast<double>(visible_density(config.alpha2, config.no_v,
                                                       dot(view, micro), micro.z));
        });

        double moment_sum = 0.0;
        u32 below = 0;
        u32 bad = 0;
        double max_pdf_mismatch = 0.0;
        for (u32 i = 0; i < count; ++i) {
            const VisibleSample sample =
                sample_visible(stratified_point(i, count), config.alpha2, view);
            const Vec3& micro = sample.micro_normal;
            if (!finite_vec(micro) || !std::isfinite(sample.pdf) || sample.pdf < 0.0f ||
                std::fabs(static_cast<double>(length(micro)) - 1.0) > 1.0e-5) {
                ++bad;
                continue;
            }
            if (micro.z < 0.0f) {
                ++below;
            }
            moment_sum += saturate_d(static_cast<double>(dot(micro, light)));
            const double reported = static_cast<double>(sample.pdf);
            const double recomputed = static_cast<double>(
                visible_density(config.alpha2, view.z, dot(view, micro), micro.z));
            max_pdf_mismatch = std::fmax(
                max_pdf_mismatch, std::fabs(reported - recomputed) / std::fmax(1.0, recomputed));
        }
        CHECK(bad == 0u);
        CHECK(max_pdf_mismatch <= 1.0e-5);
        CHECK_NEAR(moment_sum / static_cast<double>(count), oracle, 0.01);
        if (config.alpha2 == 0.25f && config.no_v == 0.2f) {
            // The support genuinely crosses the horizon here -- thousands
            // of draws in the reference measurement. A sampler clamped to
            // the hemisphere would fail this.
            CHECK(below > 0u);
        }
    }

    // Degenerate widths and views stay finite and usable: a needle seen
    // edge-on stretches to nothing, and a zero view has no direction.
    for (const Vec2& e : {Vec2{0.0f, 0.0f}, Vec2{0.3f, 0.7f}, Vec2{0.9f, 0.1f}}) {
        const VisibleSample needle = sample_visible(e, 0.0f, Vec3{1.0f, 0.0f, 0.0f});
        CHECK(finite_vec(needle.micro_normal));
        CHECK(std::isfinite(needle.pdf));
        const bool unit_or_zero_pdf =
            needle.pdf == 0.0f ||
            std::fabs(static_cast<double>(length(needle.micro_normal)) - 1.0) <= 1.0e-5;
        CHECK(unit_or_zero_pdf);
    }
    const VisibleSample zero_view = sample_visible(Vec2{0.3f, 0.4f}, 0.25f, Vec3{0.0f, 0.0f, 0.0f});
    CHECK_NEAR(zero_view.micro_normal.z, 1.0f, 0.0f);
    CHECK_NEAR(zero_view.pdf, 0.0f, 0.0f);
    // A view of enormous (but finite) length is normalized on entry like
    // any other: the draw matches the unit view's, not the fallback axis's.
    const VisibleSample huge_view = sample_visible(Vec2{0.3f, 0.4f}, 0.25f, Vec3{1.0e30f, 0.0f, 0.0f});
    const VisibleSample unit_x_view = sample_visible(Vec2{0.3f, 0.4f}, 0.25f, Vec3{1.0f, 0.0f, 0.0f});
    CHECK_NEAR(huge_view.micro_normal.x, unit_x_view.micro_normal.x, 1.0e-6);
    CHECK_NEAR(huge_view.micro_normal.y, unit_x_view.micro_normal.y, 1.0e-6);
    CHECK_NEAR(huge_view.micro_normal.z, unit_x_view.micro_normal.z, 1.0e-6);
    CHECK_NEAR(huge_view.pdf, unit_x_view.pdf, 1.0e-6);
}

TEST_CASE(bulge_combined_alpha2) {
    // Anchors: identity at zero, saturated at one, and the two interior
    // values the formula is made of.
    for (const f32 value : {0.0f, 0.01f, 0.25f, 0.5f, 1.0f}) {
        CHECK_NEAR(combined_alpha2(0.0f, value), value, 1.0e-6);
        CHECK_NEAR(combined_alpha2(value, 0.0f), value, 1.0e-6);
        CHECK_NEAR(combined_alpha2(1.0f, value), 1.0f, 1.0e-6);
        CHECK_NEAR(combined_alpha2(value, 1.0f), 1.0f, 1.0e-6);
    }
    CHECK_NEAR(combined_alpha2(0.0f, 0.0f), 0.0f, 1.0e-7);
    CHECK_NEAR(combined_alpha2(0.25f, 0.25f), 4.0f / 7.0f, 1.0e-6);
    CHECK_NEAR(combined_alpha2(0.01f, 0.01f), 0.03f / 1.0101f, 1.0e-6);

    // Symmetry, widening-only bounds, and monotonicity on a coarse grid.
    bool symmetric = true;
    bool bounded = true;
    bool monotone = true;
    for (int ix = 0; ix <= 20; ++ix) {
        for (int iy = 0; iy <= 20; ++iy) {
            const f32 x = static_cast<f32>(ix) * 0.05f;
            const f32 y = static_cast<f32>(iy) * 0.05f;
            const f32 value = combined_alpha2(x, y);
            symmetric = symmetric && std::fabs(value - combined_alpha2(y, x)) <= 1.0e-7f;
            bounded = bounded && (value >= std::fmax(x, y) - 1.0e-7f) && (value <= 1.0f + 1.0e-7f);
            if (ix < 20) {
                monotone = monotone && (combined_alpha2(x + 0.05f, y) >= value - 1.0e-7f);
            }
            if (iy < 20) {
                monotone = monotone && (combined_alpha2(x, y + 0.05f) >= value - 1.0e-7f);
            }
        }
    }
    CHECK(symmetric);
    CHECK(bounded);
    CHECK(monotone);

    // Not the single-width variance widening x + y - x*y: the two agree at
    // every anchor above and disagree in the interior by up to ~0.14, so
    // this failure is the point -- replacing the formula must go red here.
    const f32 widened = combined_alpha2(0.31f, 0.31f);
    const f32 variance_form = 0.31f + 0.31f - 0.31f * 0.31f;
    CHECK(std::fabs(widened - variance_form) > 0.10f);

    // Out-of-domain widths clamp: a wide side saturates, a negative or
    // non-finite side reads as the identity width zero.
    CHECK_NEAR(combined_alpha2(4.0f, 0.25f), 1.0f, 1.0e-7);
    CHECK_NEAR(combined_alpha2(-1.0f, 0.25f), 0.25f, 1.0e-7);
    CHECK_NEAR(combined_alpha2(std::numeric_limits<f32>::quiet_NaN(), 0.25f), 0.25f, 1.0e-7);
}

TEST_CASE(bulge_diffuse_sphere_factor_vs_reference_grid) {
    // Exact anchors of the fit itself.
    CHECK_NEAR(diffuse_sphere_factor(-1.0f), 0.0f, 1.0e-6);
    CHECK_NEAR(diffuse_sphere_factor(0.0f), 0.215f, 1.0e-6);
    CHECK_NEAR(diffuse_sphere_factor(1.0f), 0.66f, 1.0e-6);

    // The reference it fits, on a fixed hemisphere grid: the cosine
    // average of the clamped cosine about L at cosine t. The fit tracks
    // it to about 0.007 absolutely (worst near t = -0.7, where the values
    // are small -- hence an absolute tolerance, never a relative one).
    double reference_at_top = 0.0;
    double reference_at_bottom = 0.0;
    for (int i = 0; i <= 40; ++i) {
        const double t = -1.0 + 0.05 * static_cast<double>(i);
        const Vec3 light{static_cast<f32>(std::sqrt(std::fmax(0.0, 1.0 - t * t))), 0.0f,
                         static_cast<f32>(t)};
        const double reference = sphere_integral(800, 360, true, [&](const Vec3& micro) {
            return saturate_d(static_cast<double>(dot(micro, light))) *
                   static_cast<double>(micro.z) / kPiD;
        });
        if (i == 0) {
            reference_at_bottom = reference;
        }
        if (i == 40) {
            reference_at_top = reference;
        }
        CHECK_NEAR(static_cast<double>(diffuse_sphere_factor(static_cast<f32>(t))), reference, 0.01);
    }
    // Anchors of the reference itself, so a broken grid cannot hide: at
    // t = 1 it is the cosine self-average 2/3, at t = -1 it vanishes.
    CHECK_NEAR(reference_at_top, 2.0 / 3.0, 2.0e-3);
    CHECK_NEAR(reference_at_bottom, 0.0, 1.0e-9);

    // Monotone, non-negative, and clamped outside the domain.
    bool monotone = true;
    bool non_negative = true;
    f32 previous = diffuse_sphere_factor(-1.0f);
    for (int i = 1; i <= 200; ++i) {
        const f32 current = diffuse_sphere_factor(-1.0f + static_cast<f32>(i) * 0.01f);
        monotone = monotone && (previous <= current);
        non_negative = non_negative && (current >= 0.0f);
        previous = current;
    }
    CHECK(monotone);
    CHECK(non_negative);
    CHECK_NEAR(diffuse_sphere_factor(2.0f), diffuse_sphere_factor(1.0f), 1.0e-7);
    CHECK_NEAR(diffuse_sphere_factor(-3.0f), diffuse_sphere_factor(-1.0f), 1.0e-7);
}

TEST_CASE(bulge_cross_checks) {
    // On axis at full view cosine the projected area is one, so the
    // visible density there is the plain normal density.
    for (const f32 alpha2 : {0.0625f, 0.25f, 1.0f}) {
        for (const f32 no_m : {0.0f, 0.3f, 1.0f}) {
            const double expected = static_cast<double>(
                whale::renderer::pbr::distribution_ggx(no_m, alpha2));
            CHECK_NEAR(static_cast<double>(visible_density(alpha2, 1.0f, 1.0f, no_m)), expected,
                       1.0e-6 * std::fmax(1.0, expected));
        }
    }
    // Convention pin (not a physics oracle): the projected area is the
    // square root of the disk a hemisphere density carries under its own
    // width parameter -- passing the unsquared width where the squared
    // one belongs breaks this identity and the relation test above.
    for (const f32 alpha2 : {0.0f, 0.0625f, 0.25f, 1.0f}) {
        for (const f32 no_v : {0.0f, 0.2f, 0.5f, 1.0f}) {
            const double disk = static_cast<double>(no_v) * static_cast<double>(no_v) +
                                (1.0 - static_cast<double>(no_v) * static_cast<double>(no_v)) *
                                    static_cast<double>(alpha2);
            CHECK_NEAR(static_cast<double>(projected_area(alpha2, no_v)), std::sqrt(disk), 1.0e-6);
        }
    }
}
