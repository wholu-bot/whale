#include "whale/stock/Stock.h"
#include "test_framework.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <string_view>

namespace {

using namespace whale;
using namespace whale::stock;

// Tolerances were set from an independent double-precision probe of the
// same definitions (oracle below), run alongside a float simulation of the
// module's arithmetic. Measured there: the double grey point is exact to
// 5.6e-17, the float grey point to 3.7e-8 (Uncharted/Legacy), float against
// the double oracle worst 1.12e-7 absolute on a log grid over [1e-4, 1e4],
// the float one-sided log-derivative jump across a match at step 1e-3 at
// most 4.9e-4, and the float bisection-inverse round trip worst 4.0e-3
// relative on a 2000-point log grid over [1e-4, 1e4] (the double bisection
// itself is good to 7.2e-12; the float loss is the forward curve's rounding
// amplified by the near-flat shoulder tail). Bounds here carry headroom
// over those numbers. One probe finding shapes the continuity case: for
// Legacy and ACES the shoulder match sits *below* the toe match, so the
// blended curve there takes the other branch's value and derivative at the
// join -- the branch curves keep their own match values and slope, the
// blend is still C0 and C1 across the join, and that is what is pinned.

struct PresetCase {
    std::string_view name;
    Params params;
};

constexpr std::array<PresetCase, 4> kPresets{{
    {"Uncharted", kUncharted},
    {"Hable", kHable},
    {"Legacy", kLegacy},
    {"ACES", kAces},
}};

// --- Double oracle ----------------------------------------------------------

struct Matches {
    double toe_scale = 0.0;
    double shoulder_scale = 0.0;
    double toe_match = 0.0;
    double shoulder_match = 0.0;
    double straight_match = 0.0;
};

Matches matches_d(const Params& raw) {
    const double slope = raw.slope;
    const double toe = raw.toe;
    const double shoulder = raw.shoulder;
    const double black = raw.black_clip;
    const double white = raw.white_clip;
    Matches m;
    m.toe_scale = 1.0 + black - toe;
    m.shoulder_scale = 1.0 + white - shoulder;
    const double grey = 0.18;
    if (toe > 0.8) {
        m.toe_match = (1.0 - toe - grey) / slope + std::log10(grey);
    } else {
        const double bt = (grey + black) / m.toe_scale - 1.0;
        m.toe_match = std::log10(grey) - 0.5 * std::log((1.0 + bt) / (1.0 - bt)) * (m.toe_scale / slope);
    }
    m.straight_match = (1.0 - toe) / slope - m.toe_match;
    m.shoulder_match = shoulder / slope - m.straight_match;
    return m;
}

double toe_branch_d(double log_value, const Params& p, const Matches& m) {
    return -static_cast<double>(p.black_clip) +
           (2.0 * m.toe_scale) /
               (1.0 + std::exp((-2.0 * p.slope / m.toe_scale) * (log_value - m.toe_match)));
}

double shoulder_branch_d(double log_value, const Params& p, const Matches& m) {
    return (1.0 + p.white_clip) -
           (2.0 * m.shoulder_scale) /
               (1.0 + std::exp((2.0 * p.slope / m.shoulder_scale) * (log_value - m.shoulder_match)));
}

double eval_log_d(double log_value, const Params& p, const Matches& m) {
    const double straight = p.slope * (log_value + m.straight_match);
    const double toe_sel = log_value < m.toe_match ? toe_branch_d(log_value, p, m) : straight;
    const double sh_sel = log_value > m.shoulder_match ? shoulder_branch_d(log_value, p, m) : straight;
    double t = std::clamp((log_value - m.toe_match) / (m.shoulder_match - m.toe_match), 0.0, 1.0);
    if (m.shoulder_match < m.toe_match) {
        t = 1.0 - t;
    }
    t = (3.0 - 2.0 * t) * t * t;
    return std::max(0.0, (1.0 - t) * toe_sel + t * sh_sel);
}

double eval_d(double x, const Params& p, const Matches& m) {
    if (!(x > 0.0)) {
        return std::max(0.0, -static_cast<double>(p.black_clip));
    }
    return eval_log_d(std::log10(x), p, m);
}

// Worst value of diff/tolerance over a sweep; the check is worst <= 1.
void accumulate(double& worst, double diff, double tolerance) {
    worst = std::max(worst, diff / tolerance);
}

double log_point(double lo, double hi, int index, int count) {
    return std::exp(std::log(lo) + (std::log(hi) - std::log(lo)) * static_cast<double>(index) /
                                         static_cast<double>(count - 1));
}

bool vec_finite(Vec3 value) {
    return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
}

double module_log_derivative_left(f32 x_match, double h, const Params& params) {
    const f32 below = static_cast<f32>(static_cast<double>(x_match) * std::pow(10.0, -h));
    return (static_cast<double>(filmic_curve(x_match, params)) -
            static_cast<double>(filmic_curve(below, params))) /
           h;
}

double module_log_derivative_right(f32 x_match, double h, const Params& params) {
    const f32 above = static_cast<f32>(static_cast<double>(x_match) * std::pow(10.0, h));
    return (static_cast<double>(filmic_curve(above, params)) -
            static_cast<double>(filmic_curve(x_match, params))) /
           h;
}

} // namespace

TEST_CASE(stock_presets_and_grey_anchor) {
    CHECK(kGreyPoint == 0.18f);
    CHECK(kUncharted.slope == 0.63f && kUncharted.toe == 0.55f && kUncharted.shoulder == 0.47f &&
          kUncharted.black_clip == 0.0f && kUncharted.white_clip == 0.01f);
    CHECK(kHable.slope == 0.65f && kHable.toe == 0.63f && kHable.shoulder == 0.45f &&
          kHable.black_clip == 0.0f && kHable.white_clip == 0.0f);
    CHECK(kLegacy.slope == 0.98f && kLegacy.toe == 0.30f && kLegacy.shoulder == 0.22f &&
          kLegacy.black_clip == 0.0f && kLegacy.white_clip == 0.025f);
    CHECK(kAces.slope == 0.91f && kAces.toe == 0.53f && kAces.shoulder == 0.23f &&
          kAces.black_clip == 0.0f && kAces.white_clip == 0.035f);
    // The default parameter set is the ACES preset.
    const Params fallback{};
    CHECK(fallback.slope == kAces.slope && fallback.toe == kAces.toe &&
          fallback.shoulder == kAces.shoulder && fallback.black_clip == kAces.black_clip &&
          fallback.white_clip == kAces.white_clip);

    // Grey fixed point for every preset (probe: float error <= 3.7e-8).
    for (const PresetCase& preset : kPresets) {
        CHECK_NEAR(filmic_curve(kGreyPoint, preset.params), 0.18, 1.0e-6);
        CHECK_NEAR(filmic_curve(0.18f, preset.params), 0.18, 1.0e-6);
    }

    // Grey in, grey out: the per-channel curve keeps the channels equal,
    // bit for bit, and equal to the scalar curve at that level.
    for (const f32 grey : {0.01f, 0.18f, 1.0f, 7.5f}) {
        const Vec3 out = filmic_curve(Vec3{grey, grey, grey}, kAces);
        CHECK(out.x == out.y && out.y == out.z);
        CHECK(out.x == filmic_curve(grey, kAces));
    }
}

TEST_CASE(stock_matches_double_oracle) {
    double worst = 0.0;
    for (const PresetCase& preset : kPresets) {
        const Matches m = matches_d(preset.params);
        // Branch curves at their own matches: value 1 - toe / shoulder and
        // log-derivative slope, in the double oracle (probe errors < 1e-10).
        const double toe_value = toe_branch_d(m.toe_match, preset.params, m);
        accumulate(worst, std::fabs(toe_value - (1.0 - static_cast<double>(preset.params.toe))), 1.0e-12);
        const double sh_value = shoulder_branch_d(m.shoulder_match, preset.params, m);
        accumulate(worst, std::fabs(sh_value - static_cast<double>(preset.params.shoulder)), 1.0e-12);
        constexpr double h = 1.0e-6;
        const double toe_deriv = (toe_branch_d(m.toe_match + h, preset.params, m) -
                                  toe_branch_d(m.toe_match - h, preset.params, m)) /
                                 (2.0 * h);
        accumulate(worst, std::fabs(toe_deriv - static_cast<double>(preset.params.slope)), 1.0e-7);
        const double sh_deriv = (shoulder_branch_d(m.shoulder_match + h, preset.params, m) -
                                 shoulder_branch_d(m.shoulder_match - h, preset.params, m)) /
                                (2.0 * h);
        accumulate(worst, std::fabs(sh_deriv - static_cast<double>(preset.params.slope)), 1.0e-7);

        // Blended module values at the match inputs and across the grid.
        for (const double log_x : {m.toe_match, m.shoulder_match}) {
            const double x = std::pow(10.0, log_x);
            accumulate(worst,
                       std::fabs(static_cast<double>(filmic_curve(static_cast<f32>(x), preset.params)) -
                                 eval_d(x, preset.params, m)),
                       1.0e-6 + 1.0e-6 * eval_d(x, preset.params, m));
        }
        constexpr int kPoints = 2001;
        for (int i = 0; i < kPoints; ++i) {
            const double x = log_point(1.0e-4, 1.0e4, i, kPoints);
            const double reference = eval_d(x, preset.params, m);
            accumulate(worst,
                       std::fabs(static_cast<double>(filmic_curve(static_cast<f32>(x), preset.params)) -
                                 reference),
                       1.0e-6 + 1.0e-6 * reference);
        }
    }
    // Probe-measured float worst 1.12e-7 absolute; bounds above.
    CHECK(worst <= 1.0);
}

TEST_CASE(stock_match_continuity_c0_c1) {
    // Blended-curve one-sided log derivatives at both matches, against the
    // oracle's central derivative there. Normal-order presets give the
    // slope; inverted-order presets (Legacy, ACES) give the other branch's
    // derivative at the join -- but left and right still agree (C1), and
    // the value gap across the join shrinks with the step (C0). Probe:
    // float derivative jump at step 1e-3 at most 4.9e-4.
    double worst_deriv = 0.0;
    double worst_jump = 0.0;
    for (const PresetCase& preset : kPresets) {
        const Matches m = matches_d(preset.params);
        for (const double log_match : {m.toe_match, m.shoulder_match}) {
            const f32 x_match = static_cast<f32>(std::pow(10.0, log_match));
            constexpr double h_coarse = 1.0e-6;
            const double oracle_deriv = (eval_log_d(log_match + h_coarse, preset.params, m) -
                                         eval_log_d(log_match - h_coarse, preset.params, m)) /
                                        (2.0 * h_coarse);
            constexpr double h = 1.0e-3;
            const double left = module_log_derivative_left(x_match, h, preset.params);
            const double right = module_log_derivative_right(x_match, h, preset.params);
            accumulate(worst_deriv, std::fabs(left - oracle_deriv), 0.01);
            accumulate(worst_deriv, std::fabs(right - oracle_deriv), 0.01);
            accumulate(worst_jump, std::fabs(right - left), 0.005);

            // C0: the value gap across the join shrinks with the log step.
            const auto gap = [&](double step) {
                const f32 below = static_cast<f32>(std::pow(10.0, log_match - step));
                const f32 above = static_cast<f32>(std::pow(10.0, log_match + step));
                return std::fabs(static_cast<double>(filmic_curve(above, preset.params)) -
                                 static_cast<double>(filmic_curve(below, preset.params)));
            };
            const double gap_small = gap(1.0e-3);
            const double gap_large = gap(1.0e-2);
            CHECK(gap_large > 0.0);
            CHECK(gap_small <= 0.2 * gap_large);
        }
        // Normal-order presets: the blended derivative at the joins is the
        // slope itself. Inverted-order presets are checked against the
        // oracle derivative above instead.
        if (m.shoulder_match > m.toe_match) {
            for (const double log_match : {m.toe_match, m.shoulder_match}) {
                const f32 x_match = static_cast<f32>(std::pow(10.0, log_match));
                const double left = module_log_derivative_left(x_match, 1.0e-3, preset.params);
                const double right = module_log_derivative_right(x_match, 1.0e-3, preset.params);
                CHECK(std::fabs(left - static_cast<double>(preset.params.slope)) <= 0.01);
                CHECK(std::fabs(right - static_cast<double>(preset.params.slope)) <= 0.01);
            }
        }
    }
    CHECK(worst_deriv <= 1.0);
    CHECK(worst_jump <= 1.0);
}

TEST_CASE(stock_asymptotes_and_clamp) {
    for (const PresetCase& preset : kPresets) {
        const Params& p = preset.params;
        // Black clip is zero in every preset: black is exactly black, and
        // the toe dies into it (probe f(1e-12) <= 4.7e-15 in double).
        CHECK(filmic_curve(0.0f, p) == 0.0f);
        const f32 tiny = filmic_curve(1.0e-12f, p);
        CHECK(tiny >= 0.0f && tiny < 1.0e-9f);
        CHECK(filmic_curve(1.0e-18f, p) < 1.0e-9f);
        const f32 small = filmic_curve(1.0e-4f, p);
        CHECK(small > 0.0f && small < 1.0e-3f);

        // The shoulder approaches 1 + white_clip from below and is not
        // saturated to 1: at 1e4 it is still visibly short of the
        // asymptote (probe gap 2.5e-5..5.7e-5), at 1e12 it has arrived.
        const double asymptote = 1.0 + static_cast<double>(p.white_clip);
        const f32 bright = filmic_curve(1.0e4f, p);
        CHECK(static_cast<double>(bright) < asymptote);
        CHECK(asymptote - static_cast<double>(bright) < 1.0e-3);
        CHECK_NEAR(filmic_curve(1.0e12f, p), asymptote, 1.0e-6);
    }
    // Presets with headroom sit above 1 in the shoulder; Hable (white clip
    // zero) approaches 1 from below.
    CHECK(filmic_curve(1.0e4f, kUncharted) > 1.0f);
    CHECK(filmic_curve(1.0e4f, kLegacy) > 1.0f);
    CHECK(filmic_curve(1.0e4f, kAces) > 1.0f);
    CHECK(filmic_curve(1.0e4f, kHable) < 1.0f);

    // A positive black clip floors the toe asymptote below zero, so deep
    // shadows clamp to exactly black.
    const Params positive_black{0.91f, 0.53f, 0.23f, 0.1f, 0.035f};
    CHECK(filmic_curve(0.0f, positive_black) == 0.0f);
    CHECK(filmic_curve(1.0e-12f, positive_black) == 0.0f);

    // A negative black clip lifts the toe asymptote above zero, and the
    // curve at black is that asymptote (before the floor, which is moot).
    const Params negative_black{0.91f, 0.53f, 0.23f, -0.05f, 0.035f};
    CHECK(filmic_curve(0.0f, negative_black) == 0.05f);
    CHECK_NEAR(filmic_curve(1.0e-18f, negative_black), 0.05, 1.0e-6);

    // A negative white clip puts the shoulder asymptote below 1.
    const Params negative_white{0.91f, 0.53f, 0.23f, 0.0f, -0.1f};
    CHECK_NEAR(filmic_curve(1.0e12f, negative_white), 0.9, 1.0e-6);
}

TEST_CASE(stock_monotone_log_grid) {
    for (const PresetCase& preset : kPresets) {
        // Non-decreasing on a dense log grid (probe: no drops in f32; the
        // far tails sit on the float asymptote and tie legitimately).
        constexpr int kPoints = 20001;
        f32 previous = filmic_curve(0.0f, preset.params);
        bool monotone = true;
        for (int i = 0; i < kPoints; ++i) {
            const f32 x = static_cast<f32>(log_point(1.0e-4, 1.0e4, i, kPoints));
            const f32 value = filmic_curve(x, preset.params);
            monotone = monotone && (value >= previous);
            previous = value;
        }
        CHECK(monotone);
        CHECK(std::isfinite(previous));
    }
}

TEST_CASE(stock_per_channel_no_mixing) {
    // Each channel is the scalar curve of that channel alone: changing one
    // channel cannot move another. (This is the saturation behaviour the
    // header calls out -- no cross-channel desaturation anywhere.)
    const Vec3 colour{4.0f, 0.18f, 0.0f};
    const Vec3 out = filmic_curve(colour, kLegacy);
    CHECK(out.x == filmic_curve(4.0f, kLegacy));
    CHECK(out.y == filmic_curve(0.18f, kLegacy));
    CHECK(out.z == 0.0f);
    CHECK(out.x > out.y && out.y > out.z);

    const Vec3 swapped = filmic_curve(Vec3{0.18f, 4.0f, 0.0f}, kLegacy);
    CHECK(swapped.x == out.y && swapped.y == out.x && swapped.z == out.z);
}

TEST_CASE(stock_inverse_round_trip) {
    double worst_relative = 0.0;
    double worst_output = 0.0;
    for (const PresetCase& preset : kPresets) {
        constexpr int kPoints = 2000;
        for (int i = 0; i < kPoints; ++i) {
            const double x = log_point(1.0e-4, 1.0e4, i, kPoints);
            const f32 y = filmic_curve(static_cast<f32>(x), preset.params);
            const f32 back = filmic_curve_inverse(y, preset.params);
            accumulate(worst_relative, std::fabs(static_cast<double>(back) - x), 0.02 * x);
            const double y_back = static_cast<double>(filmic_curve(back, preset.params));
            accumulate(worst_output, std::fabs(y_back - static_cast<double>(y)),
                       1.0e-5 + 1.0e-5 * static_cast<double>(y));
        }
        // The grey point inverts tightly (steep toe there); the loose end
        // of the grid bound above is the flat shoulder tail.
        const f32 grey_back = filmic_curve_inverse(filmic_curve(0.18f, preset.params), preset.params);
        CHECK(std::fabs(static_cast<double>(grey_back) - 0.18) <= 0.18 * 1.0e-4);
    }
    // Probe-measured float worst relative error 4.0e-3; bound above.
    CHECK(worst_relative <= 1.0);
    CHECK(worst_output <= 1.0);

    // Anchors and bracket ends.
    CHECK(filmic_curve_inverse(0.0f, kAces) == 0.0f);
    CHECK(filmic_curve_inverse(-2.5f, kAces) == 0.0f);
    const f32 beyond = filmic_curve_inverse(2.0f, kAces);
    CHECK(std::isfinite(beyond));
    CHECK(beyond >= 1.0e37f);
}

TEST_CASE(stock_vec3_wrappers_match_scalar) {
    const Vec3 linear{0.01f, 0.18f, 4.0f};
    const Vec3 mapped = filmic_curve(linear, kAces);
    CHECK(mapped.x == filmic_curve(linear.x, kAces));
    CHECK(mapped.y == filmic_curve(linear.y, kAces));
    CHECK(mapped.z == filmic_curve(linear.z, kAces));

    const Vec3 display{0.05f, 0.5f, 0.95f};
    const Vec3 unmapped = filmic_curve_inverse(display, kAces);
    CHECK(unmapped.x == filmic_curve_inverse(display.x, kAces));
    CHECK(unmapped.y == filmic_curve_inverse(display.y, kAces));
    CHECK(unmapped.z == filmic_curve_inverse(display.z, kAces));
    CHECK(vec_finite(unmapped));
}

TEST_CASE(stock_degenerate_params) {
    const f32 nan = std::numeric_limits<f32>::quiet_NaN();
    const f32 inf = std::numeric_limits<f32>::infinity();

    // Slope at or below zero, or non-finite (read as zero): the identity on
    // the floored input, in both directions, never NaN.
    for (const f32 bad_slope : {0.0f, -1.0f, nan, inf, -inf}) {
        const Params p{bad_slope, 0.53f, 0.23f, 0.0f, 0.035f};
        CHECK(filmic_curve(2.5f, p) == 2.5f);
        CHECK(filmic_curve(-3.0f, p) == 0.0f);
        CHECK(filmic_curve(0.0f, p) == 0.0f);
        CHECK(filmic_curve_inverse(2.5f, p) == 2.5f);
        CHECK(filmic_curve_inverse(-3.0f, p) == 0.0f);
    }

    // Non-finite inputs read as zero through the valid presets.
    for (const PresetCase& preset : kPresets) {
        CHECK(filmic_curve(nan, preset.params) == filmic_curve(0.0f, preset.params));
        CHECK(filmic_curve(inf, preset.params) == filmic_curve(0.0f, preset.params));
        CHECK(filmic_curve(-inf, preset.params) == filmic_curve(0.0f, preset.params));
        CHECK(filmic_curve_inverse(nan, preset.params) == 0.0f);
        CHECK(filmic_curve_inverse(inf, preset.params) == 0.0f);
        CHECK(vec_finite(filmic_curve(Vec3{nan, inf, -inf}, preset.params)));
    }

    // Non-finite non-slope parameters read as zero field by field: a NaN
    // toe is toe 0, a NaN black clip is black clip 0 -- still the grey
    // anchor of the toe solve with those values.
    const Params nan_toe{0.91f, nan, 0.23f, 0.0f, 0.035f};
    const Params zero_toe{0.91f, 0.0f, 0.23f, 0.0f, 0.035f};
    CHECK(filmic_curve(0.37f, nan_toe) == filmic_curve(0.37f, zero_toe));
    CHECK_NEAR(filmic_curve(0.18f, nan_toe), 0.18, 1.0e-6);

    // Toe scale exactly zero (toe == 1 + black clip): the toe branch is
    // flat, the straight-segment solve anchors grey, output stays finite.
    const Params zero_toe_scale{0.91f, 1.0f, 0.23f, 0.0f, 0.035f};
    CHECK_NEAR(filmic_curve(0.18f, zero_toe_scale), 0.18, 1.0e-6);
    CHECK(filmic_curve(0.0f, zero_toe_scale) == 0.0f);
    for (const f32 x : {1.0e-4f, 0.37f, 1.0f, 1.0e4f}) {
        CHECK(std::isfinite(filmic_curve(x, zero_toe_scale)));
    }

    // Negative toe scale (toe past 1 + black clip): asymptotes swap, the
    // straight solve still anchors grey, output stays finite.
    const Params negative_toe_scale{0.91f, 1.2f, 0.23f, 0.0f, 0.035f};
    CHECK_NEAR(filmic_curve(0.18f, negative_toe_scale), 0.18, 1.0e-6);
    for (const f32 x : {1.0e-4f, 0.37f, 1.0f, 1.0e4f}) {
        CHECK(std::isfinite(filmic_curve(x, negative_toe_scale)));
    }

    // Toe above 0.8 takes the straight-segment solve branch outright.
    const Params big_toe{0.9f, 0.95f, 0.3f, 0.0f, 0.02f};
    CHECK_NEAR(filmic_curve(0.18f, big_toe), 0.18, 1.0e-6);

    // Toe solve outside its domain (|bt| >= 1: black clip -0.5 makes the
    // toe scale negative and bt huge): straight fallback, finite output,
    // and black is the swapped toe asymptote -black_clip + 2*toe_scale.
    const Params bad_bt{0.91f, 0.53f, 0.23f, -0.5f, 0.035f};
    CHECK_NEAR(filmic_curve(0.0f, bad_bt), 0.44, 1.0e-6);
    for (const f32 x : {1.0e-4f, 0.18f, 1.0f, 1.0e4f}) {
        CHECK(std::isfinite(filmic_curve(x, bad_bt)));
    }

    // Shoulder scale exactly zero: the shoulder is flat at 1 + white clip
    // (which is also the shoulder parameter there).
    const Params zero_shoulder_scale{0.91f, 0.53f, 1.035f, 0.0f, 0.035f};
    CHECK_NEAR(filmic_curve(0.18f, zero_shoulder_scale), 0.18, 1.0e-6);
    CHECK_NEAR(filmic_curve(1.0e4f, zero_shoulder_scale), 1.035, 1.0e-6);
    CHECK_NEAR(filmic_curve(1.0e12f, zero_shoulder_scale), 1.035, 1.0e-6);

    // Negative shoulder scale: finite, and the high end is the swapped
    // asymptote 1 + white_clip - 2*shoulder_scale.
    const Params negative_shoulder_scale{0.91f, 0.53f, 1.2f, 0.0f, 0.035f};
    CHECK(std::isfinite(filmic_curve(1.0e4f, negative_shoulder_scale)));
    CHECK(filmic_curve(1.0e12f, negative_shoulder_scale) > 1.035f);

    // Matches coinciding (shoulder == 1 - toe makes shoulder_match ==
    // toe_match in float): no division by zero, grey still anchored on the
    // toe segment, and the value at the join is 1 - toe from both sides.
    Params coincident{};
    coincident.shoulder = 1.0f - coincident.toe;
    CHECK_NEAR(filmic_curve(0.18f, coincident), 0.18, 1.0e-6);
    for (const f32 x : {1.0e-4f, 0.37f, 1.0f, 1.0e4f}) {
        CHECK(std::isfinite(filmic_curve(x, coincident)));
    }
    const Matches m = matches_d(coincident);
    const f32 x_match = static_cast<f32>(std::pow(10.0, m.toe_match));
    CHECK_NEAR(filmic_curve(x_match, coincident), 1.0 - static_cast<double>(coincident.toe), 1.0e-5);

    // Overflow-distance magnitudes stay finite in both directions.
    const Params huge{1.0e30f, 0.53f, 0.23f, 0.0f, 0.035f};
    for (const f32 x : {0.0f, 0.18f, 1.0f, 1.0e4f}) {
        CHECK(std::isfinite(filmic_curve(x, huge)));
    }
    CHECK(std::isfinite(filmic_curve_inverse(0.5f, huge)));
    CHECK(std::isfinite(filmic_curve_inverse(0.5f, zero_toe_scale)));
    CHECK(std::isfinite(filmic_curve_inverse(0.5f, zero_shoulder_scale)));
    CHECK(vec_finite(filmic_curve_inverse(Vec3{nan, inf, 0.5f}, kAces)));
}
