#include "whale/feather/Feather.h"
#include "test_framework.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace {

using namespace whale;
using namespace whale::feather;

struct Pt {
    double x;
    double y;
};

// Independent oracle: exact area of {gx*x + gy*y > s} over the square
// [-h, h]^2 by Sutherland-Hodgman polygon clipping, normalised by the cell
// area. The implementation under test never clips polygons, so agreement
// here is a geometric check, not a restatement of the formula.
double exact_coverage(double gx, double gy, double s, double h) {
    std::vector<Pt> poly{{-h, -h}, {h, -h}, {h, h}, {-h, h}};
    std::vector<Pt> out;
    for (size_t i = 0; i < poly.size(); ++i) {
        const Pt cur = poly[i];
        const Pt nxt = poly[(i + 1) % poly.size()];
        const double dc = gx * cur.x + gy * cur.y - s;
        const double dn = gx * nxt.x + gy * nxt.y - s;
        if (dc > 0.0) {
            out.push_back(cur);
        }
        if ((dc > 0.0) != (dn > 0.0)) {
            const double u = dc / (dc - dn);
            out.push_back({cur.x + u * (nxt.x - cur.x), cur.y + u * (nxt.y - cur.y)});
        }
    }
    double area = 0.0;
    for (size_t i = 0; i < out.size(); ++i) {
        const Pt a = out[i];
        const Pt b = out[(i + 1) % out.size()];
        area += a.x * b.y - b.x * a.y;
    }
    const double cell = (2.0 * h) * (2.0 * h);
    return std::clamp(std::fabs(area) * 0.5 / cell, 0.0, 1.0);
}

double quad_coverage(double gx, double gy, double s, double h, int n) {
    long inside = 0;
    for (int j = 0; j < n; ++j) {
        const double y = -h + 2.0 * h * (j + 0.5) / n;
        for (int i = 0; i < n; ++i) {
            const double x = -h + 2.0 * h * (i + 0.5) / n;
            if (gx * x + gy * y > s) {
                ++inside;
            }
        }
    }
    return static_cast<double>(inside) / (static_cast<double>(n) * n);
}

// The UE core restated in double (Common.ush:1515-1520) for grid comparison
// on finite, positive-width inputs. The geometry tests below are what
// validate this restatement; this one pins the wiring.
double reference_formula(double value, double ddx, double ddy, double t, double width) {
    const double g = std::max(std::fabs(ddx), std::fabs(ddy));
    return std::clamp(t + (value - t) / (width * g), 0.0, 1.0);
}

constexpr double kPi = 3.14159265358979323846;

} // namespace

TEST_CASE(feather_oracle_matches_fine_quadrature) {
    // The polygon oracle itself is cross-checked against 512x512 midpoint
    // quadrature; the probe measured worst agreement 7.8e-4 over its cases.
    const double exact = exact_coverage(1.0, 0.0, 0.2, 0.5);
    CHECK_NEAR(exact, 0.3, 1.0e-9);
    CHECK_NEAR(quad_coverage(1.0, 0.0, 0.2, 0.5, 512), exact, 2.0e-3);
    CHECK_NEAR(exact_coverage(0.7, 0.7, -0.3, 0.5),
               quad_coverage(0.7, 0.7, -0.3, 0.5, 512), 2.0e-3);
}

TEST_CASE(feather_anchor_at_threshold_is_threshold_not_half) {
    // Pinned UE behaviour (Common.ush:1516-1517): value == threshold gives
    // threshold, for every gradient including zero -- never a forced 0.5.
    const f32 thresholds[] = {0.0f, 0.1f, 0.25f, 0.5f, 0.75f, 0.9f, 1.0f};
    const f32 grads[][2] = {{0.0f, 0.0f}, {0.3f, 0.0f}, {0.0f, -0.2f}, {0.25f, 0.25f}, {-0.4f, 0.1f}};
    for (f32 t : thresholds) {
        for (const auto& g : grads) {
            CHECK_NEAR(antialiased_mask(t, g[0], g[1], t), t, 1.0e-7);
            CHECK_NEAR(antialiased_mask(t, g[0], g[1], t, 2.5f), t, 1.0e-7);
        }
    }
    // The explicit trap: at t = 0.25 the anchor is 0.25, not 0.5.
    CHECK_NEAR(antialiased_mask(0.25f, 0.3f, 0.0f, 0.25f), 0.25, 1.0e-7);
}

TEST_CASE(feather_matches_ue_core_formula_on_grid) {
    const f32 values[] = {-0.2f, 0.0f, 0.13f, 0.37f, 0.5f, 0.68f, 0.91f, 1.2f};
    const f32 grads[][2] = {{0.2f, 0.0f}, {0.0f, -0.35f}, {0.18f, 0.24f}, {-0.5f, 0.5f}};
    const f32 thresholds[] = {0.05f, 0.25f, 0.5f, 0.8f};
    const f32 widths[] = {0.5f, 1.0f, 1.5f, 3.0f};
    for (f32 v : values) {
        for (const auto& g : grads) {
            for (f32 t : thresholds) {
                for (f32 w : widths) {
                    const double expected = reference_formula(v, g[0], g[1], t, w);
                    CHECK_NEAR(antialiased_mask(v, g[0], g[1], t, w), expected, 1.0e-6);
                }
            }
        }
    }
    // Default width is the UE WidthConst of 1 pixel.
    CHECK(antialiased_mask(0.68f, 0.2f, 0.1f, 0.5f) ==
          antialiased_mask(0.68f, 0.2f, 0.1f, 0.5f, 1.0f));
}

TEST_CASE(feather_axis_ramp_matches_exact_coverage) {
    // Axis-aligned gradient at t = 0.5: the formula is the exact 1D
    // coverage clamp(0.5 + delta/|g|) (probe disagreement ~1e-16 in double).
    const f32 t = 0.5f;
    for (f32 delta = -0.8f; delta <= 0.8f; delta += 0.01f) {
        const f32 vc = t + delta;
        const double exact_x = exact_coverage(0.35, 0.0, -delta, 0.5);
        CHECK_NEAR(antialiased_mask(vc, 0.35f, 0.0f, t), exact_x, 2.0e-6);
        const double exact_y = exact_coverage(0.0, -0.35, -delta, 0.5);
        CHECK_NEAR(antialiased_mask(vc, 0.0f, -0.35f, t), exact_y, 2.0e-6);
    }
    // Saturation follows each derivative component through the max():
    // with only ddy = 0.4 present, |delta| = 0.2 reaches the clamp bounds.
    CHECK_NEAR(antialiased_mask(0.7f, 0.0f, 0.4f, t), 1.0, 1.0e-6);
    CHECK_NEAR(antialiased_mask(0.3f, 0.0f, 0.4f, t), 0.0, 1.0e-6);
    CHECK_NEAR(antialiased_mask(0.9f, 0.2f, 0.0f, t), 1.0, 1.0e-7);
    CHECK_NEAR(antialiased_mask(0.1f, 0.2f, 0.0f, t), 0.0, 1.0e-7);
}

TEST_CASE(feather_diagonal_chebyshev_error_is_bounded_and_real) {
    // Chebyshev (max) vs true coverage, measured by the probe at t = 0.5:
    // worst 0.1247 at a 45-degree gradient, 0 at axis-aligned angles. The
    // lower pin matters: an accidental Euclidean-length implementation
    // would show at most ~0.043 here, so the band proves the max() choice.
    double worst = 0.0;
    for (double th_deg = 0.0; th_deg <= 90.0; th_deg += 5.0) {
        const double th = th_deg * kPi / 180.0;
        const double gx = std::cos(th);
        const double gy = std::sin(th);
        for (double delta = -1.5; delta <= 1.5; delta += 0.002) {
            const double vc = 0.5 + delta;
            const double exact = exact_coverage(gx, gy, -delta, 0.5);
            const double got = antialiased_mask(static_cast<f32>(vc), static_cast<f32>(gx),
                                                static_cast<f32>(gy), 0.5f);
            worst = std::max(worst, std::fabs(got - exact));
        }
    }
    CHECK(worst <= 0.13);
    CHECK(worst >= 0.10);
    // At the measured worst angle the deviation is ~0.125, not ~0.
    double worst45 = 0.0;
    for (double delta = -1.0; delta <= 1.0; delta += 0.001) {
        const double exact = exact_coverage(0.25, 0.25, -delta, 0.5);
        const double got = antialiased_mask(static_cast<f32>(0.5 + delta), 0.25f, 0.25f, 0.5f);
        worst45 = std::max(worst45, std::fabs(got - exact));
    }
    CHECK(worst45 <= 0.13);
    CHECK(worst45 >= 0.10);
}

TEST_CASE(feather_threshold_bias_is_the_documented_ue_anchor) {
    // True coverage at the centre is 0.5 for any threshold; the UE formula
    // returns the threshold. Probe total-error maxima vs exact coverage:
    // 0.281 at t = 0.25/0.75, 0.125 at t = 0.5, 0.5 at t = 0/1.
    CHECK_NEAR(exact_coverage(0.3, 0.0, 0.0, 0.5), 0.5, 1.0e-9);
    CHECK_NEAR(antialiased_mask(0.25f, 0.3f, 0.0f, 0.25f), 0.25, 1.0e-7);

    double worst = 0.0;
    for (double delta = -1.5; delta <= 1.5; delta += 0.002) {
        const double exact = exact_coverage(1.0, 0.0, -delta, 0.5);
        const double got = antialiased_mask(static_cast<f32>(0.25 + delta), 1.0f, 0.0f, 0.25f);
        worst = std::max(worst, std::fabs(got - exact));
    }
    CHECK(worst <= 0.29);
    CHECK(worst >= 0.25);
}

TEST_CASE(feather_width_scales_the_transition_in_pixels) {
    // Over an expanded cell of W pixels the axis case is exact at every
    // width, and the 45-degree Chebyshev deviation stays ~0.125 (probe).
    const f32 widths[] = {0.5f, 1.5f, 2.0f, 3.0f};
    for (f32 w : widths) {
        for (f32 delta = -0.8f; delta <= 0.8f; delta += 0.01f) {
            const f32 vc = 0.5f + delta * w;
            const double exact = exact_coverage(0.35, 0.0, -delta * w, 0.5 * w);
            CHECK_NEAR(antialiased_mask(vc, 0.35f, 0.0f, 0.5f, w), exact, 2.0e-6);
        }
    }
    double worst_diag = 0.0;
    for (double delta = -2.0; delta <= 2.0; delta += 0.002) {
        const double exact = exact_coverage(0.25, 0.25, -delta, 1.0); // W = 2 cell
        const double got = antialiased_mask(static_cast<f32>(0.5 + delta), 0.25f, 0.25f, 0.5f, 2.0f);
        worst_diag = std::max(worst_diag, std::fabs(got - exact));
    }
    CHECK(worst_diag <= 0.13);
    CHECK(worst_diag >= 0.10);

    // Transition band: at t = 0.5, g = 0.2, W = 2 the value band with
    // 0 < result < 1 is exactly W*g = 0.4 wide, i.e. W pixels (probe:
    // measured 1.9995 px with a finite sweep step). Boundary pins:
    const f32 g = 0.2f;
    const f32 half_band = 2.0f * g * 0.5f; // delta reaching saturation
    CHECK_NEAR(antialiased_mask(0.5f + half_band, g, 0.0f, 0.5f, 2.0f), 1.0, 1.0e-6);
    CHECK_NEAR(antialiased_mask(0.5f - half_band, g, 0.0f, 0.5f, 2.0f), 0.0, 1.0e-6);
    const f32 inside = antialiased_mask(0.5f + half_band * 0.99f, g, 0.0f, 0.5f, 2.0f);
    CHECK(inside > 0.0f && inside < 1.0f);
    // Wider width, shallower slope: same value sits closer to the anchor.
    CHECK(antialiased_mask(0.65f, g, 0.0f, 0.5f, 3.0f) < antialiased_mask(0.65f, g, 0.0f, 0.5f, 1.0f));
}

TEST_CASE(feather_zero_gradient_is_the_hard_step_limit) {
    // Guard decision: gradient -> 0+ saturates to a step at the threshold;
    // the anchor value == threshold keeps the threshold (Common.ush
    // divides 0/0 there; the port defines it by the positive-gradient path).
    for (f32 t : {0.25f, 0.5f, 0.75f}) {
        CHECK_NEAR(antialiased_mask(t + 0.01f, 0.0f, 0.0f, t), 1.0, 1.0e-7);
        CHECK_NEAR(antialiased_mask(t - 0.01f, 0.0f, 0.0f, t), 0.0, 1.0e-7);
        CHECK_NEAR(antialiased_mask(t, 0.0f, 0.0f, t), t, 1.0e-7);
    }
    // Limit consistency: a tiny gradient with a fixed offset already
    // saturates like the step, instead of blowing up or returning NaN.
    CHECK_NEAR(antialiased_mask(0.51f, 0.001f, 0.0f, 0.5f), 1.0, 1.0e-6);
    CHECK_NEAR(antialiased_mask(0.49f, 0.0f, -0.001f, 0.5f), 0.0, 1.0e-6);
    CHECK_NEAR(antialiased_mask(0.51f, 1.0e-6f, 0.0f, 0.5f), 1.0, 1.0e-6);
    // Flat field far from the threshold in either direction.
    CHECK_NEAR(antialiased_mask(1.0f, 0.0f, 0.0f, 0.5f), 1.0, 1.0e-7);
    CHECK_NEAR(antialiased_mask(0.0f, 0.0f, 0.0f, 0.5f), 0.0, 1.0e-7);
}

TEST_CASE(feather_single_zero_derivative_component) {
    // One flat direction: the other component alone drives the max().
    for (f32 v = -0.1f; v <= 1.1f; v += 0.05f) {
        CHECK(antialiased_mask(v, 0.0f, 0.3f, 0.5f) == antialiased_mask(v, 0.3f, 0.3f, 0.5f));
        CHECK(antialiased_mask(v, -0.3f, 0.0f, 0.5f) == antialiased_mask(v, 0.3f, 0.3f, 0.5f));
    }
}

TEST_CASE(feather_monotonic_in_value_and_gradient_sign_blind) {
    f32 prev = -1.0f;
    for (f32 v = -0.25f; v <= 1.25f; v += 0.01f) {
        const f32 got = antialiased_mask(v, 0.22f, -0.31f, 0.4f);
        CHECK(got >= prev);
        CHECK(got >= 0.0f && got <= 1.0f);
        prev = got;
    }
    // Signs and axis order of the derivatives do not matter (abs + max).
    for (f32 v = 0.0f; v <= 1.0f; v += 0.07f) {
        CHECK(antialiased_mask(v, -0.3f, 0.2f, 0.5f) == antialiased_mask(v, 0.3f, -0.2f, 0.5f));
        CHECK(antialiased_mask(v, 0.2f, -0.3f, 0.5f) == antialiased_mask(v, -0.3f, 0.2f, 0.5f));
    }
}

TEST_CASE(feather_threshold_edges_and_out_of_range) {
    // t = 0: anchor 0, positive values ramp up from it.
    CHECK_NEAR(antialiased_mask(0.0f, 0.2f, 0.0f, 0.0f), 0.0, 1.0e-7);
    CHECK_NEAR(antialiased_mask(0.05f, 0.2f, 0.0f, 0.0f), 0.25, 1.0e-6);
    // t = 1: anchor 1, values below ramp down from it.
    CHECK_NEAR(antialiased_mask(1.0f, 0.2f, 0.0f, 1.0f), 1.0, 1.0e-7);
    CHECK_NEAR(antialiased_mask(0.95f, 0.2f, 0.0f, 1.0f), 0.75, 1.0e-6);
    // Threshold is saturated, not clamped, on input (as in UE): an anchor
    // above 1 saturates to 1.
    CHECK_NEAR(antialiased_mask(1.5f, 0.2f, 0.0f, 1.5f), 1.0, 1.0e-7);
    CHECK_NEAR(antialiased_mask(-0.5f, 0.2f, 0.0f, -0.5f), 0.0, 1.0e-7);
    // Flat field against an out-of-range threshold still steps correctly.
    CHECK_NEAR(antialiased_mask(0.5f, 0.0f, 0.0f, 1.5f), 0.0, 1.0e-7);
    CHECK_NEAR(antialiased_mask(2.0f, 0.0f, 0.0f, 1.5f), 1.0, 1.0e-7);
}

TEST_CASE(feather_nonfinite_inputs_follow_house_convention) {
    const f32 nan = std::numeric_limits<f32>::quiet_NaN();
    const f32 inf = std::numeric_limits<f32>::infinity();
    // Non-finite value reads as zero: at t = 0.5, g = 2 that is 0.25 --
    // distinct from both the +inf limit (1) and the anchor (0.5).
    CHECK_NEAR(antialiased_mask(nan, 2.0f, 0.0f, 0.5f), 0.25, 1.0e-6);
    CHECK_NEAR(antialiased_mask(inf, 2.0f, 0.0f, 0.5f), 0.25, 1.0e-6);
    CHECK_NEAR(antialiased_mask(-inf, 2.0f, 0.0f, 0.5f), 0.25, 1.0e-6);
    // A non-finite derivative component reads as zero; the finite other
    // component (or the zero-gradient step) still drives the result.
    CHECK_NEAR(antialiased_mask(0.7f, nan, 0.2f, 0.5f), 1.0, 1.0e-6);
    CHECK_NEAR(antialiased_mask(0.7f, inf, 0.0f, 0.5f), 1.0, 1.0e-7); // step guard
    CHECK_NEAR(antialiased_mask(0.3f, nan, nan, 0.5f), 0.0, 1.0e-7);  // step guard
    // Non-finite threshold reads as zero.
    CHECK_NEAR(antialiased_mask(0.0f, 0.2f, 0.0f, nan), 0.0, 1.0e-6);
    CHECK_NEAR(antialiased_mask(0.1f, 0.2f, 0.0f, inf), 0.5, 1.0e-6);
    // Invalid width reads as the UE default of 1 pixel.
    const f32 expected = antialiased_mask(0.68f, 0.2f, 0.1f, 0.5f, 1.0f);
    CHECK(antialiased_mask(0.68f, 0.2f, 0.1f, 0.5f, 0.0f) == expected);
    CHECK(antialiased_mask(0.68f, 0.2f, 0.1f, 0.5f, -2.0f) == expected);
    CHECK(antialiased_mask(0.68f, 0.2f, 0.1f, 0.5f, nan) == expected);
    CHECK(antialiased_mask(0.68f, 0.2f, 0.1f, 0.5f, inf) == expected);
}
