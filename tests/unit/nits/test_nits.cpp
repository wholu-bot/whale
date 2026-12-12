#include "whale/nits/Nits.h"
#include "test_framework.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace {

using namespace whale;
using namespace whale::nits;

// Tolerances were set from an independent double-precision probe of the
// same formulas (oracle below: ST 2084 constants recomputed from their
// defining fractions, HLG b/c recomputed from a), run alongside a float
// simulation of the module's arithmetic. Measured there, f32 against the
// double oracle on the grids below: PQ decode worst absolute difference
// 5.8e-5, PQ encode 1.2e-5, HLG encode 9.3e-8, HLG decode 3.6e-7.
// Round trips on a 2000-point log grid over [1e-6, 1]: PQ code->linear->
// code worst relative 1.3e-5, PQ linear->code->linear 8.9e-5, HLG both
// directions 3.6e-7 (negative side identical, by the odd sign branch).
// Bounds here carry roughly 3-5x headroom over those numbers. Two probe
// findings are pinned as properties rather than smoothed over: the PQ
// encode is not monotone at fine uniform f32 steps (powf noise drops it
// by up to 1.7e-5 near linear 0.34 on a 1e5-step sweep, while a log grid
// and the decode stay monotone), and the HLG breakpoint derivative jump
// seen by finite differences shrinks proportionally to the step -- the
// branches themselves agree in value to under 1e-16 and in derivative to
// under 1e-15 in the oracle.

// --- Double oracle, constants from the defining fractions -----------------

constexpr double kPqM1 = 2610.0 / 4096.0 * 0.25;
constexpr double kPqM2 = 2523.0 / 4096.0 * 128.0;
constexpr double kPqC1 = 2392.0 / 4096.0 * 32.0 - 2413.0 / 4096.0 * 32.0 + 1.0;
constexpr double kPqC2 = 2413.0 / 4096.0 * 32.0;
constexpr double kPqC3 = 2392.0 / 4096.0 * 32.0;

constexpr double kHlgA = 0.17883277;
constexpr double kHlgB = 1.0 - 4.0 * kHlgA;
const double kHlgC = 0.5 - kHlgA * std::log(4.0 * kHlgA);

double pq_decode_d(double code) {
    const double np = std::pow(code, 1.0 / kPqM2);
    double linear = std::max(0.0, np - kPqC1);
    linear = linear / (kPqC2 - kPqC3 * np);
    return std::pow(linear, 1.0 / kPqM1);
}

double pq_encode_d(double linear) {
    const double lm = std::pow(linear, kPqM1);
    const double n = (kPqC1 + kPqC2 * lm) / (1.0 + kPqC3 * lm);
    return std::pow(n, kPqM2);
}

double sign_d(double value) { return value > 0.0 ? 1.0 : (value < 0.0 ? -1.0 : 0.0); }

double hlg_encode_d(double value) {
    const double magnitude = std::fabs(value);
    const double out = magnitude <= 1.0 / 12.0 ? std::sqrt(3.0 * magnitude)
                                               : kHlgA * std::log(12.0 * magnitude - kHlgB) + kHlgC;
    return out * sign_d(value);
}

double hlg_decode_d(double value) {
    const double magnitude = std::fabs(value);
    const double out = magnitude <= 0.5 ? magnitude * magnitude / 3.0
                                        : (std::exp((magnitude - kHlgC) / kHlgA) + kHlgB) / 12.0;
    return out * sign_d(value);
}

std::array<double, 3> hlg_ootf_d(double r, double g, double b, double peak, double gamma) {
    const std::array<double, 3> linear{hlg_decode_d(r), hlg_decode_d(g), hlg_decode_d(b)};
    const double ys = 0.2627 * linear[0] + 0.6780 * linear[1] + 0.0593 * linear[2];
    if (!(ys > 0.0)) {
        return {0.0, 0.0, 0.0};
    }
    const double gain = peak * std::pow(ys, gamma - 1.0);
    return {gain * linear[0], gain * linear[1], gain * linear[2]};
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

} // namespace

TEST_CASE(nits_pq_anchors_and_dead_zone) {
    CHECK(kPqWhiteNits == 10000.0f);
    // Code 0 is black and code 1 is the 10000-nit signal maximum, exactly:
    // at code 1 the numerator and denominator of the inverse are the same
    // exact binary fraction.
    CHECK(pq_decode_normalized(0.0f) == 0.0f);
    CHECK(pq_decode_normalized(1.0f) == 1.0f);
    CHECK(pq_decode_nits(0.0f) == 0.0f);
    CHECK(pq_decode_nits(1.0f) == kPqWhiteNits);
    CHECK_NEAR(pq_encode_normalized(1.0f), 1.0, 1.0e-6);
    CHECK_NEAR(pq_encode_nits(kPqWhiteNits), 1.0, 1.0e-6);

    // The dead zone: encoding zero returns c1^m2 (about 7.3e-7), which
    // decodes back to exactly zero; codes below it decode to zero.
    const f32 dead_zone_code = pq_encode_normalized(0.0f);
    CHECK(dead_zone_code > 5.0e-7f && dead_zone_code < 1.0e-6f);
    CHECK_NEAR(dead_zone_code, std::pow(static_cast<double>(kPqC1), kPqM2), 1.0e-9);
    CHECK(pq_decode_normalized(dead_zone_code) == 0.0f);
    CHECK(pq_decode_normalized(3.65e-7f) == 0.0f);
    CHECK(pq_decode_normalized(1.0e-6f) > 0.0f);
    CHECK(pq_encode_nits(0.0f) == dead_zone_code);

    // The nits form is the normalised form scaled by the white point.
    for (const f32 code : {0.25f, 0.5f, 0.5806f, 0.9f}) {
        CHECK(pq_decode_nits(code) == pq_decode_normalized(code) * kPqWhiteNits);
    }
    // Reference-white anchor: 203 nits encodes to the code whose decode is
    // 203/10000 in the oracle (checked tightly in the oracle case); here
    // the round trip through nits at that level.
    CHECK_NEAR(pq_decode_nits(pq_encode_nits(203.0f)), 203.0, 203.0 * 3.0e-4);
}

TEST_CASE(nits_pq_round_trip_log_grid) {
    constexpr int kPoints = 2000;
    double worst_code_round_trip = 0.0;
    double worst_linear_round_trip = 0.0;
    double worst_nits_round_trip = 0.0;
    for (int i = 0; i < kPoints; ++i) {
        const f32 code = static_cast<f32>(log_point(1.0e-6, 1.0, i, kPoints));
        const f32 linear = pq_decode_normalized(code);
        const f32 code_back = pq_encode_normalized(linear);
        accumulate(worst_code_round_trip, std::fabs(static_cast<double>(code_back) - code),
                   5.0e-5 * code);
        const f32 linear_back = pq_decode_normalized(pq_encode_normalized(code));
        accumulate(worst_linear_round_trip,
                   std::fabs(static_cast<double>(linear_back) - code), 3.0e-4 * code);
        const f32 nits = pq_decode_nits(code);
        const f32 nits_back = pq_decode_nits(pq_encode_nits(nits));
        accumulate(worst_nits_round_trip, std::fabs(static_cast<double>(nits_back) - nits),
                   3.0e-4 * std::max(static_cast<double>(nits), 1.0e-12));
    }
    // Probe-measured maxima 1.3e-5 / 8.9e-5 relative; bounds above.
    CHECK(worst_code_round_trip <= 1.0);
    CHECK(worst_linear_round_trip <= 1.0);
    CHECK(worst_nits_round_trip <= 1.0);
}

TEST_CASE(nits_pq_monotone) {
    // Decode: monotone on a fine uniform sweep, no exceptions in the probe.
    f32 previous = pq_decode_normalized(0.0f);
    bool decode_monotone = true;
    for (int i = 1; i <= 10000; ++i) {
        const f32 value = pq_decode_normalized(static_cast<f32>(i) / 10000.0f);
        decode_monotone = decode_monotone && (value >= previous);
        previous = value;
    }
    CHECK(decode_monotone);
    CHECK_NEAR(previous, 1.0, 1.0e-7);

    // Encode on a log grid: monotone (the probe's 200k-point log sweep had
    // no drops; relative steps there dwarf the powf noise below).
    constexpr int kLogPoints = 20001;
    f32 previous_code = pq_encode_normalized(1.0e-12f);
    bool encode_log_monotone = true;
    for (int i = 1; i < kLogPoints; ++i) {
        const f32 linear = static_cast<f32>(log_point(1.0e-12, 1.0, i, kLogPoints));
        const f32 code = pq_encode_normalized(linear);
        encode_log_monotone = encode_log_monotone && (code >= previous_code);
        previous_code = code;
    }
    CHECK(encode_log_monotone);

    // Encode on a fine uniform sweep: f32 pow noise around linear 0.32-0.44
    // drops the code by up to a measured 1.7e-5 in one step (the formula is
    // monotone in double; the rounding is not). Pinned as a measured bound.
    double worst_drop = 0.0;
    f32 prev = pq_encode_normalized(0.0f);
    for (int i = 1; i <= 100000; ++i) {
        const f32 code = pq_encode_normalized(static_cast<f32>(i) / 100000.0f);
        worst_drop = std::max(worst_drop, static_cast<double>(prev - code));
        prev = code;
    }
    CHECK(worst_drop <= 3.0e-5);
}

TEST_CASE(nits_pq_matches_double_oracle) {
    double worst_decode = 0.0;
    double worst_encode = 0.0;
    double worst_decode_nits = 0.0;
    for (int i = 0; i <= 2000; ++i) {
        const double code = static_cast<double>(i) / 2000.0;
        const double reference = pq_decode_d(code);
        accumulate(worst_decode,
                   std::fabs(static_cast<double>(pq_decode_normalized(static_cast<f32>(code))) -
                             reference),
                   1.0e-4 + 1.0e-4 * reference);
        accumulate(worst_decode_nits,
                   std::fabs(static_cast<double>(pq_decode_nits(static_cast<f32>(code))) -
                             reference * 10000.0),
                   1.0 + 1.0e-4 * reference * 10000.0);
        const double code_reference = pq_encode_d(code);
        accumulate(worst_encode,
                   std::fabs(static_cast<double>(pq_encode_normalized(static_cast<f32>(code))) -
                             code_reference),
                   5.0e-5 + 5.0e-5 * code_reference);
    }
    for (int i = 0; i < 1000; ++i) {
        const double code = log_point(1.0e-6, 1.0, i, 1000);
        const double reference = pq_decode_d(code);
        accumulate(worst_decode,
                   std::fabs(static_cast<double>(pq_decode_normalized(static_cast<f32>(code))) -
                             reference),
                   1.0e-4 + 1.0e-4 * reference);
    }
    // Probe-measured maxima 5.8e-5 / 1.2e-5 absolute; bounds above.
    CHECK(worst_decode <= 1.0);
    CHECK(worst_encode <= 1.0);
    CHECK(worst_decode_nits <= 1.0);
}

TEST_CASE(nits_hlg_anchors_and_odd_symmetry) {
    CHECK(hlg_encode(0.0f) == 0.0f);
    CHECK(hlg_decode(0.0f) == 0.0f);
    CHECK(hlg_encode(-0.0f) == 0.0f);
    // Full-range scene signal encodes to a full-range code (the oracle
    // value is 1 - 5e-9) and code 1 decodes back to 1.
    CHECK_NEAR(hlg_encode(1.0f), 1.0, 2.0e-6);
    CHECK_NEAR(hlg_decode(1.0f), 1.0, 2.0e-6);

    // Exact odd symmetry: the sign/abs branch structure makes the negative
    // side the mirror image, bit for bit, on both transforms.
    bool odd = true;
    for (int i = 0; i <= 1000; ++i) {
        const f32 x = static_cast<f32>(log_point(1.0e-6, 1.0, i, 1001));
        odd = odd && (hlg_encode(-x) == -hlg_encode(x));
        odd = odd && (hlg_decode(-x) == -hlg_decode(x));
    }
    for (const f32 x : {0.0833f, 0.25f, 0.5f, 0.75f, 1.0f, 2.0f}) {
        odd = odd && (hlg_encode(-x) == -hlg_encode(x));
        odd = odd && (hlg_decode(-x) == -hlg_decode(x));
    }
    CHECK(odd);
}

TEST_CASE(nits_hlg_round_trip_log_grid_and_negative) {
    constexpr int kPoints = 2000;
    double worst = 0.0;
    double worst_negative = 0.0;
    for (int i = 0; i < kPoints; ++i) {
        const f32 x = static_cast<f32>(log_point(1.0e-6, 1.0, i, kPoints));
        const f32 via_code = hlg_decode(hlg_encode(x));
        accumulate(worst, std::fabs(static_cast<double>(via_code) - x), 2.0e-6 * x);
        const f32 via_linear = hlg_encode(hlg_decode(x));
        accumulate(worst, std::fabs(static_cast<double>(via_linear) - x), 2.0e-6 * x);
        const f32 neg_back = hlg_decode(hlg_encode(-x));
        accumulate(worst_negative, std::fabs(static_cast<double>(neg_back) + x), 2.0e-6 * x);
    }
    // Probe-measured maximum 3.6e-7 relative in both directions.
    CHECK(worst <= 1.0);
    CHECK(worst_negative <= 1.0);

    // Past the nominal range the branches still invert each other.
    for (const f32 code : {1.25f, 1.5f, 2.0f}) {
        const f32 back = hlg_encode(hlg_decode(code));
        CHECK(std::fabs(static_cast<double>(back) - code) <= 1.0e-5 * code);
    }
}

TEST_CASE(nits_hlg_breakpoints_continuous_derivative) {
    // Oracle branch agreement at the joins: value and derivative both
    // continuous by construction (b = 1 - 4a, c = 0.5 - a*log(4a)).
    const double e_break = 1.0 / 12.0;
    const double sqrt_branch = std::sqrt(3.0 * e_break);
    const double log_branch = kHlgA * std::log(12.0 * e_break - kHlgB) + kHlgC;
    CHECK(std::fabs(sqrt_branch - log_branch) <= 1.0e-12);
    CHECK(std::fabs(sqrt_branch - 0.5) <= 1.0e-12);
    const double d_sqrt = std::sqrt(3.0) / (2.0 * std::sqrt(e_break));
    const double d_log = kHlgA * 12.0 / (12.0 * e_break - kHlgB);
    CHECK(std::fabs(d_sqrt - d_log) <= 1.0e-12);
    CHECK_NEAR(d_sqrt, 3.0, 1.0e-12);

    const double quad_branch = 0.5 * 0.5 / 3.0;
    const double exp_branch = (std::exp((0.5 - kHlgC) / kHlgA) + kHlgB) / 12.0;
    CHECK(std::fabs(quad_branch - exp_branch) <= 1.0e-12);
    CHECK(std::fabs(quad_branch - e_break) <= 1.0e-12);
    const double d_quad = 2.0 * 0.5 / 3.0;
    const double d_exp = std::exp((0.5 - kHlgC) / kHlgA) / (12.0 * kHlgA);
    CHECK(std::fabs(d_quad - d_exp) <= 1.0e-12);
    CHECK_NEAR(d_quad, 1.0 / 3.0, 1.0e-12);

    // The finite-difference jump across a breakpoint is truncation, not a
    // kink: it shrinks proportionally to the step (probe: encode jump
    // 3.4e-3 at h=1e-4, 3.4e-5 at h=1e-6).
    const auto jump_encode = [&](double h) {
        const double left = (hlg_encode_d(e_break) - hlg_encode_d(e_break - h)) / h;
        const double right = (hlg_encode_d(e_break + h) - hlg_encode_d(e_break)) / h;
        return right - left;
    };
    CHECK(std::fabs(jump_encode(1.0e-6)) < 0.02 * std::fabs(jump_encode(1.0e-4)));

    // Module values and one-sided slopes at the joins.
    CHECK_NEAR(hlg_encode(static_cast<f32>(e_break)), 0.5, 1.0e-6);
    CHECK_NEAR(hlg_decode(0.5f), e_break, 1.0e-6);
    const f32 h = 1.0e-4f;
    const f32 x0 = static_cast<f32>(e_break);
    const double enc_left = (hlg_encode(x0) - hlg_encode(x0 - h)) / h;
    const double enc_right = (hlg_encode(x0 + h) - hlg_encode(x0)) / h;
    CHECK_NEAR(enc_left, 3.0, 0.01);
    CHECK_NEAR(enc_right, 3.0, 0.01);
    CHECK(std::fabs(enc_right - enc_left) <= 0.01);
    const double dec_left = (hlg_decode(0.5f) - hlg_decode(0.5f - h)) / h;
    const double dec_right = (hlg_decode(0.5f + h) - hlg_decode(0.5f)) / h;
    CHECK_NEAR(dec_left, 1.0 / 3.0, 0.005);
    CHECK_NEAR(dec_right, 1.0 / 3.0, 0.005);
    CHECK(std::fabs(dec_right - dec_left) <= 0.005);
}

TEST_CASE(nits_hlg_matches_double_oracle_and_monotone) {
    double worst_encode = 0.0;
    double worst_decode = 0.0;
    for (int i = 0; i <= 2000; ++i) {
        const double x = -1.0 + 2.0 * static_cast<double>(i) / 2000.0;
        accumulate(worst_encode,
                   std::fabs(static_cast<double>(hlg_encode(static_cast<f32>(x))) -
                             hlg_encode_d(x)),
                   1.0e-6);
        accumulate(worst_decode,
                   std::fabs(static_cast<double>(hlg_decode(static_cast<f32>(x))) -
                             hlg_decode_d(x)),
                   2.0e-6);
    }
    for (int i = 0; i < 1000; ++i) {
        const double x = log_point(1.0e-6, 1.0, i, 1000);
        accumulate(worst_encode,
                   std::fabs(static_cast<double>(hlg_encode(static_cast<f32>(-x))) -
                             hlg_encode_d(-x)),
                   1.0e-6);
        accumulate(worst_decode,
                   std::fabs(static_cast<double>(hlg_decode(static_cast<f32>(-x))) -
                             hlg_decode_d(-x)),
                   2.0e-6);
    }
    // Probe-measured maxima 9.3e-8 / 3.6e-7 absolute; bounds above.
    CHECK(worst_encode <= 1.0);
    CHECK(worst_decode <= 1.0);

    // Monotone across the whole nominal range, negative side included.
    bool encode_monotone = true;
    bool decode_monotone = true;
    f32 prev_encode = hlg_encode(-1.0f);
    f32 prev_decode = hlg_decode(-1.0f);
    for (int i = 1; i <= 20000; ++i) {
        const f32 x = -1.0f + 2.0f * static_cast<f32>(i) / 20000.0f;
        const f32 encoded = hlg_encode(x);
        const f32 decoded = hlg_decode(x);
        encode_monotone = encode_monotone && (encoded >= prev_encode);
        decode_monotone = decode_monotone && (decoded >= prev_decode);
        prev_encode = encoded;
        prev_decode = decoded;
    }
    CHECK(encode_monotone);
    CHECK(decode_monotone);
}

TEST_CASE(nits_ootf_grey_parallel_black_and_scale) {
    // Black is exactly black, default and explicit parameters alike.
    const Vec3 black = hlg_decode_with_ootf(Vec3::zero());
    CHECK(black.x == 0.0f && black.y == 0.0f && black.z == 0.0f);
    const Vec3 black_explicit = hlg_decode_with_ootf(Vec3::zero(), 2500.0f, 1.4f);
    CHECK(black_explicit.x == 0.0f && black_explicit.y == 0.0f && black_explicit.z == 0.0f);

    // Grey in, grey out: the scalar gain keeps the channels equal, and the
    // level matches the double oracle (probe: exact to 1e-15 in double).
    double worst_grey = 0.0;
    for (const double grey : {0.01, 0.25, 0.5, 0.75, 1.0}) {
        const Vec3 out = hlg_decode_with_ootf(
            Vec3{static_cast<f32>(grey), static_cast<f32>(grey), static_cast<f32>(grey)});
        CHECK(out.x == out.y && out.y == out.z);
        const auto expected = hlg_ootf_d(grey, grey, grey, 1000.0, 1.2);
        accumulate(worst_grey, std::fabs(static_cast<double>(out.x) - expected[0]),
                   1.0e-5 * expected[0] + 1.0e-9);
    }
    CHECK(worst_grey <= 1.0);
    CHECK_NEAR(hlg_decode_with_ootf(Vec3::one()).x, 1000.0, 0.05);

    // Colour: one scalar gain for all channels (direction preserved), level
    // matches the oracle.
    const Vec3 colour{0.75f, 0.5f, 0.25f};
    const Vec3 out = hlg_decode_with_ootf(colour);
    const Vec3 decoded = hlg_decode(colour);
    const double ratio_r = static_cast<double>(out.x) / decoded.x;
    const double ratio_g = static_cast<double>(out.y) / decoded.y;
    const double ratio_b = static_cast<double>(out.z) / decoded.z;
    CHECK(std::fabs(ratio_r - ratio_g) <= 1.0e-5 * ratio_r);
    CHECK(std::fabs(ratio_g - ratio_b) <= 1.0e-5 * ratio_g);
    const auto expected_colour = hlg_ootf_d(0.75, 0.5, 0.25, 1000.0, 1.2);
    CHECK_NEAR(out.x, expected_colour[0], 1.0e-5 * expected_colour[0]);
    CHECK_NEAR(out.y, expected_colour[1], 1.0e-5 * expected_colour[1]);
    CHECK_NEAR(out.z, expected_colour[2], 1.0e-5 * expected_colour[2]);

    // Gamma 1 removes the shaping: the gain is the peak, flat.
    const Vec3 flat = hlg_decode_with_ootf(colour, 1000.0f, 1.0f);
    CHECK_NEAR(flat.x, 1000.0f * decoded.x, 1.0e-4 * 1000.0f * decoded.x);
    CHECK_NEAR(flat.y, 1000.0f * decoded.y, 1.0e-4 * 1000.0f * decoded.y);
    // Peak 0 is black; doubling the peak doubles the output.
    const Vec3 no_peak = hlg_decode_with_ootf(colour, 0.0f, 1.2f);
    CHECK(no_peak.x == 0.0f && no_peak.y == 0.0f && no_peak.z == 0.0f);
    const Vec3 double_peak = hlg_decode_with_ootf(colour, 2000.0f, 1.2f);
    CHECK_NEAR(double_peak.x, 2.0f * out.x, 1.0e-6 * 2.0f * out.x);

    // Defaults are the reference display (1000 nits, gamma 1.2).
    const Vec3 explicit_default = hlg_decode_with_ootf(colour, kHlgDefaultPeakNits,
                                                       kHlgDefaultSystemGamma);
    CHECK(explicit_default.x == out.x && explicit_default.y == out.y &&
          explicit_default.z == out.z);

    // The Ys > 0 guard: luminance at or below zero returns black, even
    // when individual channels are nonzero.
    const Vec3 negative_grey = hlg_decode_with_ootf(Vec3{-0.5f, -0.5f, -0.5f});
    CHECK(negative_grey.x == 0.0f && negative_grey.y == 0.0f && negative_grey.z == 0.0f);
    const Vec3 negative_luma = hlg_decode_with_ootf(Vec3{-1.0f, 0.0f, 0.0f});
    CHECK(negative_luma.x == 0.0f && negative_luma.y == 0.0f && negative_luma.z == 0.0f);
}

TEST_CASE(nits_vec3_wrappers_match_scalar) {
    const Vec3 codes{0.1f, 0.5f, 0.9f};
    const Vec3 decoded = pq_decode_normalized(codes);
    CHECK(decoded.x == pq_decode_normalized(codes.x));
    CHECK(decoded.y == pq_decode_normalized(codes.y));
    CHECK(decoded.z == pq_decode_normalized(codes.z));
    const Vec3 decoded_nits = pq_decode_nits(codes);
    CHECK(decoded_nits.x == pq_decode_nits(codes.x));
    CHECK(decoded_nits.y == pq_decode_nits(codes.y));
    CHECK(decoded_nits.z == pq_decode_nits(codes.z));
    const Vec3 encoded = pq_encode_normalized(decoded);
    CHECK(encoded.x == pq_encode_normalized(decoded.x));
    CHECK(encoded.y == pq_encode_normalized(decoded.y));
    CHECK(encoded.z == pq_encode_normalized(decoded.z));
    const Vec3 encoded_nits = pq_encode_nits(decoded_nits);
    CHECK(encoded_nits.x == pq_encode_nits(decoded_nits.x));
    CHECK(encoded_nits.y == pq_encode_nits(decoded_nits.y));
    CHECK(encoded_nits.z == pq_encode_nits(decoded_nits.z));

    const Vec3 hlg_linear{0.05f, 0.4f, 1.0f};
    const Vec3 hlg_codes = hlg_encode(hlg_linear);
    CHECK(hlg_codes.x == hlg_encode(hlg_linear.x));
    CHECK(hlg_codes.y == hlg_encode(hlg_linear.y));
    CHECK(hlg_codes.z == hlg_encode(hlg_linear.z));
    const Vec3 hlg_back = hlg_decode(hlg_codes);
    CHECK(hlg_back.x == hlg_decode(hlg_codes.x));
    CHECK(hlg_back.y == hlg_decode(hlg_codes.y));
    CHECK(hlg_back.z == hlg_decode(hlg_codes.z));
    const Vec3 signed_mix = hlg_decode(Vec3{-0.75f, 0.0f, 0.25f});
    CHECK(signed_mix.x == hlg_decode(-0.75f));
    CHECK(signed_mix.y == 0.0f);
    CHECK(signed_mix.z == hlg_decode(0.25f));
}

TEST_CASE(nits_degenerate_inputs_finite) {
    const f32 nan = std::numeric_limits<f32>::quiet_NaN();
    const f32 inf = std::numeric_limits<f32>::infinity();

    // Non-finite reads as zero through every scalar entry point.
    CHECK(pq_decode_normalized(nan) == 0.0f);
    CHECK(pq_decode_normalized(inf) == 0.0f);
    CHECK(pq_decode_nits(-inf) == 0.0f);
    CHECK(pq_encode_normalized(nan) == pq_encode_normalized(0.0f));
    CHECK(pq_encode_normalized(inf) == pq_encode_normalized(0.0f));
    CHECK(pq_encode_nits(nan) == pq_encode_nits(0.0f));
    CHECK(hlg_encode(nan) == 0.0f);
    CHECK(hlg_encode(inf) == 0.0f);
    CHECK(hlg_decode(nan) == 0.0f);
    CHECK(hlg_decode(-inf) == 0.0f);

    // PQ range guards: codes clamp to [0, 1], linear floors at zero.
    CHECK(pq_decode_normalized(-0.5f) == 0.0f);
    CHECK(pq_decode_normalized(2.0f) == pq_decode_normalized(1.0f));
    CHECK(pq_decode_nits(2.0f) == kPqWhiteNits);
    CHECK(pq_encode_normalized(-5.0f) == pq_encode_normalized(0.0f));
    CHECK(pq_encode_nits(-100.0f) == pq_encode_nits(0.0f));

    // Extreme magnitudes stay finite (the HLG overflow-distance saturations
    // and the PQ encode asymptote), and past the signal maximum the PQ
    // encode extrapolates above code 1 like srgb_encode.
    CHECK(std::isfinite(pq_encode_normalized(1.0e38f)));
    CHECK(pq_encode_normalized(4.0f) > 1.0f);
    CHECK(std::isfinite(hlg_encode(1.0e38f)));
    CHECK(std::isfinite(hlg_encode(-1.0e38f)));
    CHECK(std::isfinite(hlg_decode(1.0e38f)));
    CHECK(std::isfinite(hlg_decode(-1.0e38f)));
    CHECK(hlg_decode(-1.0e38f) == -hlg_decode(1.0e38f));
    CHECK(hlg_encode(-1.0e38f) == -hlg_encode(1.0e38f));

    // OOTF parameter guards: non-finite/negative peak is black, non-finite
    // gamma is the flat (gamma 1) shaping, and outputs stay finite.
    const Vec3 colour{0.75f, 0.5f, 0.25f};
    CHECK(vec_finite(hlg_decode_with_ootf(Vec3{nan, inf, -inf})));
    const Vec3 nan_peak = hlg_decode_with_ootf(colour, nan, 1.2f);
    CHECK(nan_peak.x == 0.0f && nan_peak.y == 0.0f && nan_peak.z == 0.0f);
    const Vec3 negative_peak = hlg_decode_with_ootf(colour, -500.0f, 1.2f);
    CHECK(negative_peak.x == 0.0f && negative_peak.y == 0.0f && negative_peak.z == 0.0f);
    const Vec3 nan_gamma = hlg_decode_with_ootf(colour, 1000.0f, nan);
    const Vec3 flat_gamma = hlg_decode_with_ootf(colour, 1000.0f, 1.0f);
    CHECK(nan_gamma.x == flat_gamma.x && nan_gamma.y == flat_gamma.y &&
          nan_gamma.z == flat_gamma.z);
    CHECK(vec_finite(hlg_decode_with_ootf(colour, inf, inf)));
    CHECK(vec_finite(pq_decode_nits(Vec3{nan, inf, -1.0f})));
    CHECK(vec_finite(hlg_decode(Vec3{nan, inf, -1.0e38f})));
}
