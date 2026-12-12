#include "whale/vista/Vista.h"
#include "test_framework.h"

#include <cmath>
#include <limits>

namespace {

using namespace whale;
using namespace whale::vista;

struct Lcg {
    u32 state;
    explicit Lcg(u32 seed) : state(seed) {}
    // Uniform in [lo, hi).
    f32 range(f32 lo, f32 hi) {
        state = state * 1664525u + 1013904223u;
        const f32 t = static_cast<f32>(state >> 8) / static_cast<f32>(1u << 24);
        return lo + (hi - lo) * t;
    }
};

bool near_rel(f32 actual, f32 expected, f32 rel_tol, f32 abs_tol = 1.0e-6f) {
    if (!std::isfinite(actual) || !std::isfinite(expected)) {
        return false;
    }
    const f32 scale = std::max(std::fabs(expected), abs_tol);
    return std::fabs(actual - expected) <= rel_tol * scale + abs_tol;
}

// Independent oracle for the inverse: recover the sideways angle from a
// projected x-coordinate by bisection on the defining equation
// x(phi) = (d + 1) sin(phi) / (d + cos(phi)), which is strictly increasing
// in phi. The implementation reaches the same angle through a quadratic;
// the two routes agreeing is the check.
f32 bisect_angle_for_x(f32 screen_x, f32 d) {
    auto x_of = [d](f32 phi) { return (d + 1.0f) * std::sin(phi) / (d + std::cos(phi)); };
    f32 lo = -1.5707963f;
    f32 hi = 1.5707963f;
    for (u32 i = 0; i < 200; ++i) {
        const f32 mid = 0.5f * (lo + hi);
        if (x_of(mid) < screen_x) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    return 0.5f * (lo + hi);
}

} // namespace

TEST_CASE(vista_centre_ray_and_plain_perspective_limits) {
    // The centre ray is fixed under every parameter choice.
    for (f32 d : {0.0f, 0.2f, 1.0f, 5.0f}) {
        for (f32 s : {-0.5f, 0.0f, 0.5f, 1.0f, 2.0f}) {
            const Vec2 p = panini_project(Vec2{0.0f, 0.0f}, d, s);
            CHECK_NEAR(p.x, 0.0, 1.0e-7);
            CHECK_NEAR(p.y, 0.0, 1.0e-7);
        }
    }
    // At d = 0, s = 0 the projection is the identity on slopes: this is the
    // plain rectilinear camera the module generalises.
    const Vec2 slopes[] = {{0.0f, 0.0f}, {1.0f, 0.0f}, {-2.5f, 3.0f}, {0.3f, -0.7f}, {10.0f, -4.0f}};
    for (const Vec2 slope : slopes) {
        const Vec2 p = panini_project(slope, 0.0f, 0.0f);
        CHECK_NEAR(p.x, slope.x, 1.0e-6);
        CHECK_NEAR(p.y, slope.y, 1.0e-6);
    }
    // At d = 0 the sideways coordinate is still the identity for any vertical
    // blend; only the height moves.
    for (f32 s : {0.25f, 1.0f, 1.5f}) {
        const Vec2 p = panini_project(Vec2{1.5f, -2.0f}, 0.0f, s);
        CHECK_NEAR(p.x, 1.5, 1.0e-6);
    }
    // The inverse at the plain-perspective limit is the identity too.
    const Vec2 back = panini_unproject(Vec2{0.8f, -1.2f}, 0.0f, 0.0f);
    CHECK_NEAR(back.x, 0.8, 1.0e-6);
    CHECK_NEAR(back.y, -1.2, 1.0e-6);
}

TEST_CASE(vista_hand_computed_anchors) {
    // Slope (1, 2): phi = 45 degrees, cos(phi) = 1/sqrt(2), and at d = 1 the
    // scale S = 2 / (1 + 1/sqrt(2)) — computed here from the definitions, not
    // from the implementation.
    const f32 inv_sqrt2 = 1.0f / std::sqrt(2.0f);
    const f32 scale = 2.0f / (1.0f + inv_sqrt2);
    const Vec2 p = panini_project(Vec2{1.0f, 2.0f}, 1.0f, 0.0f);
    CHECK_NEAR(p.x, scale * inv_sqrt2, 1.0e-6);
    // Uncompressed height: S * y * cos(phi).
    CHECK_NEAR(p.y, scale * 2.0f * inv_sqrt2, 1.0e-6);
    // Fully compressed height: S * y.
    const Vec2 full = panini_project(Vec2{1.0f, 2.0f}, 1.0f, 1.0f);
    CHECK_NEAR(full.y, scale * 2.0f, 1.0e-6);
    // Half-blended at this symmetric point lands exactly on the slope: both
    // the scale's (1 + cos) and the blend's average conspire, so Y = 2.
    const Vec2 half = panini_project(Vec2{1.0f, 2.0f}, 1.0f, 0.5f);
    CHECK_NEAR(half.y, 2.0, 1.0e-6);
    // The inverse returns the same anchor slopes.
    const Vec2 back = panini_unproject(Vec2{scale * inv_sqrt2, scale * 2.0f}, 1.0f, 1.0f);
    CHECK_NEAR(back.x, 1.0, 1.0e-5);
    CHECK_NEAR(back.y, 2.0, 1.0e-5);
}

TEST_CASE(vista_verticals_stay_vertical) {
    // The defining property: rays sharing a sideways slope (a vertical line
    // in the world) share the projected x exactly, whatever their height and
    // whatever the parameters. Only y may move, and it moves monotonically.
    const f32 distances[] = {0.0f, 0.2f, 1.0f, 3.0f, 10.0f};
    // (A negative vertical blend can flip the height ordering at wide
    // angles, so monotonicity is only claimed for s >= 0 here; the centre
    // test covers negative blends separately.)
    const f32 verticals[] = {0.0f, 0.5f, 1.0f, 1.5f};
    const f32 side_slopes[] = {-2.0f, -0.3f, 0.7f, 3.0f};
    const f32 heights[] = {-5.0f, -1.0f, 0.0f, 2.0f, 5.0f};
    for (f32 d : distances) {
        for (f32 s : verticals) {
            for (f32 side : side_slopes) {
                f32 previous_y = -std::numeric_limits<f32>::max();
                for (f32 h : heights) {
                    const Vec2 p = panini_project(Vec2{side, h}, d, s);
                    const Vec2 reference = panini_project(Vec2{side, 0.0f}, d, s);
                    CHECK_NEAR(p.x, reference.x, 1.0e-6);
                    CHECK(p.y >= previous_y - 1.0e-9f);
                    previous_y = p.y;
                }
            }
        }
    }
}

TEST_CASE(vista_horizontal_compression_and_asymptote) {
    // Rectilinear (d = 0) has no bound: X tracks the slope itself.
    CHECK_NEAR(panini_project(Vec2{1000.0f, 0.0f}, 0.0f, 0.0f).x, 1000.0, 1.0e-3);
    // With d > 0 the projected x is bounded by (d + 1)/d however far sideways
    // the ray points, and it approaches that bound from below.
    const f32 cases[][2] = {{1.0f, 2.0f}, {0.5f, 3.0f}, {2.0f, 1.5f}, {9.0f, 10.0f / 9.0f}};
    for (const auto& c : cases) {
        const f32 d = c[0];
        const f32 asymptote = c[1];
        const Vec2 far_side = panini_project(Vec2{1.0e6f, 0.0f}, d, 0.0f);
        CHECK(far_side.x < asymptote);
        CHECK(far_side.x > asymptote - 1.0e-3f);
        const Vec2 far_left = panini_project(Vec2{-1.0e6f, 0.0f}, d, 0.0f);
        CHECK(far_left.x > -asymptote);
        CHECK(far_left.x < -asymptote + 1.0e-3f);
    }
    // Monotone in the sideways slope, and odd: flipping the slope flips the
    // sign of the projection.
    Lcg rng(1234u);
    f32 previous = -std::numeric_limits<f32>::max();
    for (u32 i = 0; i < 200; ++i) {
        const f32 x = -8.0f + 16.0f * (static_cast<f32>(i) / 199.0f);
        const Vec2 p = panini_project(Vec2{x, rng.range(-2.0f, 2.0f)}, 1.3f, 0.7f);
        CHECK(p.x >= previous);
        previous = p.x;
        const Vec2 mirrored = panini_project(Vec2{-x, 0.0f}, 1.3f, 0.7f);
        CHECK_NEAR(mirrored.x, -panini_project(Vec2{x, 0.0f}, 1.3f, 0.7f).x, 1.0e-6);
    }
    // Compression relative to rectilinear grows towards the edges: the ratio
    // of projected to raw slope is smaller far out than near the centre.
    const f32 near_ratio = panini_project(Vec2{0.1f, 0.0f}, 1.0f, 0.0f).x / 0.1f;
    const f32 far_ratio = panini_project(Vec2{5.0f, 0.0f}, 1.0f, 0.0f).x / 5.0f;
    CHECK(far_ratio < near_ratio);
    CHECK(near_ratio <= 1.0f + 1.0e-6f);
}

TEST_CASE(vista_unproject_inverts_project) {
    Lcg rng(98765u);
    const f32 distances[] = {0.0f, 0.1f, 0.5f, 1.0f, 2.0f, 5.0f};
    const f32 verticals[] = {0.0f, 0.3f, 1.0f, 1.5f};
    for (f32 d : distances) {
        for (f32 s : verticals) {
            for (u32 i = 0; i < 300; ++i) {
                const Vec2 slope{rng.range(-6.0f, 6.0f), rng.range(-4.0f, 4.0f)};
                const Vec2 projected = panini_project(slope, d, s);
                const Vec2 back = panini_unproject(projected, d, s);
                CHECK(near_rel(back.x, slope.x, 1.0e-3f, 1.0e-4f));
                CHECK(near_rel(back.y, slope.y, 1.0e-3f, 1.0e-4f));
                // And forward again: the round trip is stable in both orders.
                const Vec2 again = panini_project(back, d, s);
                CHECK(near_rel(again.x, projected.x, 1.0e-4f, 1.0e-5f));
                CHECK(near_rel(again.y, projected.y, 1.0e-4f, 1.0e-5f));
            }
        }
    }
}

TEST_CASE(vista_unproject_matches_bisection_oracle) {
    // The closed-form inverse and a bisection solve of the defining equation
    // must agree on the recovered angle.
    const f32 distances[] = {0.0f, 0.3f, 1.0f, 4.0f};
    Lcg rng(555u);
    for (f32 d : distances) {
        for (u32 i = 0; i < 60; ++i) {
            const f32 x_slope = rng.range(-4.0f, 4.0f);
            const Vec2 projected = panini_project(Vec2{x_slope, 1.0f}, d, 0.4f);
            const Vec2 back = panini_unproject(projected, d, 0.4f);
            const f32 phi = bisect_angle_for_x(projected.x, d);
            const f32 oracle_slope = std::tan(phi);
            CHECK(near_rel(back.x, oracle_slope, 1.0e-3f, 1.0e-4f));
        }
    }
}

TEST_CASE(vista_degenerate_inputs_stay_finite) {
    const f32 nan = std::numeric_limits<f32>::quiet_NaN();
    const f32 inf = std::numeric_limits<f32>::infinity();
    const Vec2 nan_projected = panini_project(Vec2{nan, 1.0f}, 1.0f, 0.5f);
    CHECK(std::isfinite(nan_projected.x));
    CHECK(std::isfinite(nan_projected.y));
    const Vec2 inf_projected = panini_project(Vec2{inf, -inf}, nan, inf);
    CHECK(std::isfinite(inf_projected.x));
    CHECK(std::isfinite(inf_projected.y));
    // A negative distance reads as zero (plain perspective).
    const Vec2 negative_d = panini_project(Vec2{0.7f, -1.1f}, -3.0f, 0.25f);
    const Vec2 zero_d = panini_project(Vec2{0.7f, -1.1f}, 0.0f, 0.25f);
    CHECK_NEAR(negative_d.x, zero_d.x, 1.0e-7);
    CHECK_NEAR(negative_d.y, zero_d.y, 1.0e-7);
    // Enormous slopes saturate at the asymptote instead of overflowing.
    const Vec2 huge = panini_project(Vec2{3.0e38f, 3.0e38f}, 1.0f, 1.0f);
    CHECK(std::isfinite(huge.x));
    CHECK(huge.x < 2.0f);
    CHECK(huge.x > 1.999f);
    // Unprojecting past the asymptote clamps to a finite, very sideways ray.
    const Vec2 clamped = panini_unproject(Vec2{100.0f, 0.0f}, 1.0f, 0.0f);
    CHECK(std::isfinite(clamped.x));
    CHECK(clamped.x > 100.0f);
    const Vec2 clamped_nan = panini_unproject(Vec2{nan, nan}, nan, nan);
    CHECK(std::isfinite(clamped_nan.x));
    CHECK(std::isfinite(clamped_nan.y));
}
