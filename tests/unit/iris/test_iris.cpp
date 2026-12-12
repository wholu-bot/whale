#include "whale/iris/Iris.h"
#include "test_framework.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

namespace {

using namespace whale;
using namespace whale::iris;

// Tolerances come from a fixed-seed probe of the same constructions (float
// module formulas against double oracles written from the formulas: the
// histogram map pair, two-slice lerp, the blend-plus-log2 shift, the
// compressed-base curve, and a brute-force splatted grid):
//   * histogram round trip on [-12, 20]: max log error 1.41e-6 with the
//     default mapping, 2.86e-6 with scale 0.05 / bias 0.6; position vs the
//     double map: 4.4e-8;
//   * slice sampling vs the double lerp: weighted sum 2.97e-6, count
//     6.7e-7, integer positions 2.15e-6, basis-weight partition 3.0e-8;
//   * base blend vs double: 7.1e-8; the empty-slice fallback switches
//     exactly at the float 0.001f (one ulp below falls back, 0.001f itself
//     reads the grid);
//   * contrast curve vs double: 7.2e-7 overall, 1.2e-7 in the identity
//     core, 9.5e-7 on the asymptotes; adjacent-sample jump at step h is
//     ~1.001*h at h = 1e-4 (max slope ~1 for these settings);
//   * detail: at strength 1 the multiplier spread over the sweep is
//     8.2e-8; relative error vs double <= 4.1e-7 at every strength;
//     log2(exp2(...)) round trip <= 5.9e-7.
// Bounds below carry several times that headroom for libm variation.

// The settings the probes measured with: moderate contrast scales and wide
// transition intervals, which keep the compressed curve monotone.
Settings probe_settings() {
    Settings settings;
    settings.highlight_contrast_scale = 0.45f;
    settings.shadow_contrast_scale = 0.55f;
    settings.highlight_threshold = 0.7f;
    settings.shadow_threshold = 0.9f;
    settings.highlight_threshold_high = 2.8f;
    settings.shadow_threshold_high = 3.2f;
    settings.detail_strength = 0.5f;
    settings.blurred_luminance_blend = 0.25f;
    return settings;
}

// Double oracle for the compressed base, from the curve's definition: the
// blend factor written with an explicit clamp (one below the low threshold,
// zero above the high), the fading offset, and the lerp at the contrast
// scale. `guarded` applies the width floor for the guard tests; with valid
// thresholds it changes nothing.
double oracle_compressed(double base, const Settings& settings, bool guarded) {
    const double mg = static_cast<double>(settings.log_middle_grey);
    const double centered = base - mg;
    const bool highlight = centered > 0.0;
    double cs = highlight ? settings.highlight_contrast_scale : settings.shadow_contrast_scale;
    if (!std::isfinite(cs)) {
        cs = 1.0;
    }
    cs = std::max(cs, 0.0);
    double low = highlight ? settings.highlight_threshold : settings.shadow_threshold;
    double high = highlight ? settings.highlight_threshold_high : settings.shadow_threshold_high;
    if (!std::isfinite(low)) {
        low = 0.0;
    }
    if (!std::isfinite(high)) {
        high = 0.0;
    }
    low = std::max(low, 0.0);
    if (guarded) {
        high = low + std::max(high - low, 1.0e-4);
    }
    const double magnitude = std::fabs(centered);
    const double t = std::clamp((high - magnitude) / (high - low), 0.0, 1.0);
    const double blend = t * t * (3.0 - 2.0 * t);
    const double offset = (highlight ? 1.0 : -1.0) * std::min(magnitude, low) * blend;
    return mg + (offset + (centered - offset) * cs);
}

double oracle_log_from_position(double position, const HistogramMapping& mapping) {
    return (position - static_cast<double>(mapping.bias)) / static_cast<double>(mapping.scale);
}

// Splat one sample into a grid by hand, in stored form: the sample's weight
// is split between the two neighbouring slices by the slice position, and
// each share accumulates (log_luminance - k_grid_pre_exposure).
void accumulate(BilateralGrid& grid, f32 log_luminance, const HistogramMapping& mapping) {
    const SlicePosition position = bilateral_slice_position(log_luminance, mapping);
    const f32 stored = log_luminance - k_grid_pre_exposure;
    grid.slice(position.lower).count += 1.0f - position.alpha;
    grid.slice(position.lower).sum += (1.0f - position.alpha) * stored;
    grid.slice(position.lower + 1).count += position.alpha;
    grid.slice(position.lower + 1).sum += position.alpha * stored;
}

BilateralGrid uniform_count_grid(f32 count, f32 mean_log) {
    BilateralGrid grid;
    for (GridSlice& slice : grid.slices) {
        slice.count = count;
        slice.sum = (mean_log - k_grid_pre_exposure) * count;
    }
    return grid;
}

} // namespace

TEST_CASE(iris_histogram_round_trip_is_monotone_and_exact) {
    const HistogramMapping mapping;
    double max_log_err = 0.0;
    double max_pos_err = 0.0;
    double previous = -std::numeric_limits<double>::infinity();
    for (int i = 0; i <= 32000; ++i) {
        const double log_lum = -12.0 + 32.0 * static_cast<double>(i) / 32000.0;
        const f32 position = histogram_position_from_log_luminance(static_cast<f32>(log_lum), mapping);
        const f32 back = log_luminance_from_histogram_position(position, mapping);
        max_log_err = std::max(max_log_err, std::fabs(static_cast<double>(back) - log_lum));
        const double oracle_pos = log_lum * static_cast<double>(mapping.scale) +
                                  static_cast<double>(mapping.bias);
        max_pos_err = std::max(max_pos_err, std::fabs(static_cast<double>(position) - oracle_pos));
        CHECK(static_cast<double>(position) >= previous);
        previous = position;
    }
    CHECK(max_log_err <= 1.0e-5);
    CHECK(max_pos_err <= 1.0e-6);

    // A different mapping round-trips the same way: nothing is tuned to the
    // default window.
    const HistogramMapping other{0.05f, 0.6f};
    double max_other_err = 0.0;
    for (int i = 0; i <= 32000; ++i) {
        const double log_lum = -12.0 + 32.0 * static_cast<double>(i) / 32000.0;
        const f32 back = log_luminance_from_histogram_position(
            histogram_position_from_log_luminance(static_cast<f32>(log_lum), other), other);
        max_other_err = std::max(max_other_err, std::fabs(static_cast<double>(back) - log_lum));
    }
    CHECK(max_other_err <= 1.0e-5);

    // The luminance pair is the same round trip through log2/exp2.
    for (double log_lum = -10.0; log_lum <= 18.0; log_lum += 0.37) {
        const f32 luminance = static_cast<f32>(std::exp2(log_lum));
        const f32 back = luminance_from_histogram_position(
            histogram_position_from_luminance(luminance, mapping), mapping);
        CHECK_NEAR(std::log2(static_cast<double>(back)), log_lum, 1.0e-5);
    }
    // Zero luminance floors instead of reporting -infinity.
    CHECK(std::isfinite(histogram_position_from_luminance(0.0f, mapping)));
    const double floored_pos = std::log2(1.0e-30) * static_cast<double>(mapping.scale) +
                               static_cast<double>(mapping.bias);
    CHECK_NEAR(histogram_position_from_luminance(0.0f, mapping), floored_pos, 1.0e-6);

    // A degenerate mapping collapses the forward map to its bias and the
    // inverse to zero; non-finite inputs read as zero.
    const HistogramMapping degenerate{0.0f, 0.25f};
    CHECK_NEAR(histogram_position_from_log_luminance(3.0f, degenerate), 0.25, 1.0e-9);
    CHECK_NEAR(log_luminance_from_histogram_position(0.9f, degenerate), 0.0, 1.0e-9);
    CHECK_NEAR(luminance_from_histogram_position(0.9f, degenerate), 1.0, 1.0e-9);
    const f32 nan = std::numeric_limits<f32>::quiet_NaN();
    CHECK_NEAR(histogram_position_from_log_luminance(nan, mapping), mapping.bias, 1.0e-9);
}

TEST_CASE(iris_slice_sampling_matches_double_lerp_and_partitions) {
    BilateralGrid grid;
    for (usize i = 0; i < k_grid_depth; ++i) {
        const f32 fi = static_cast<f32>(i);
        grid.slice(i).sum = -6.0f + 0.37f * fi - 0.011f * fi * fi;
        grid.slice(i).count = 0.8f + 0.23f * fi;
    }
    const HistogramMapping mapping;
    double max_weighted_err = 0.0;
    double max_count_err = 0.0;
    double max_integer_err = 0.0;
    for (int i = 0; i <= 3100; ++i) {
        const double position = static_cast<double>(i) * 0.01; // slice units, 0..31
        const double log_lum = oracle_log_from_position(position / 31.0, mapping);
        const GridSample sample =
            sample_bilateral_grid(grid, static_cast<f32>(log_lum), mapping);
        const SlicePosition slice_pos = bilateral_slice_position(static_cast<f32>(log_lum), mapping);
        CHECK(slice_pos.lower <= k_grid_depth - 2);
        CHECK(slice_pos.alpha >= 0.0f && slice_pos.alpha <= 1.0f);
        CHECK_NEAR((1.0 - static_cast<double>(slice_pos.alpha)) +
                       static_cast<double>(slice_pos.alpha),
                   1.0, 1.0e-9);
        const double alpha = static_cast<double>(slice_pos.alpha);
        const double sum_ref = static_cast<double>(grid.slice(slice_pos.lower).sum) +
                               (static_cast<double>(grid.slice(slice_pos.lower + 1).sum) -
                                static_cast<double>(grid.slice(slice_pos.lower).sum)) *
                                   alpha;
        const double count_ref = static_cast<double>(grid.slice(slice_pos.lower).count) +
                                 (static_cast<double>(grid.slice(slice_pos.lower + 1).count) -
                                  static_cast<double>(grid.slice(slice_pos.lower).count)) *
                                     alpha;
        max_weighted_err =
            std::max(max_weighted_err,
                     std::fabs(static_cast<double>(sample.weighted_sum) -
                               (sum_ref + static_cast<double>(k_grid_pre_exposure) * count_ref)));
        max_count_err =
            std::max(max_count_err, std::fabs(static_cast<double>(sample.count) - count_ref));
        if (std::fabs(position - std::round(position)) < 1.0e-9) {
            const int k = static_cast<int>(std::round(position));
            const double ref = static_cast<double>(grid.slice(static_cast<usize>(k)).sum) +
                               static_cast<double>(k_grid_pre_exposure) *
                                   static_cast<double>(grid.slice(static_cast<usize>(k)).count);
            max_integer_err =
                std::max(max_integer_err, std::fabs(static_cast<double>(sample.weighted_sum) - ref));
        }
    }
    CHECK(max_weighted_err <= 2.0e-5);
    CHECK(max_count_err <= 5.0e-6);
    CHECK(max_integer_err <= 1.0e-5);

    // Partition of unity through the sampler itself: a unit sum sitting on
    // one slice at a time, summed over all slices, is one at any position.
    double max_partition_err = 0.0;
    for (double position = 0.13; position < 30.9; position += 0.03) {
        const double log_lum = oracle_log_from_position(position / 31.0, mapping);
        double weight_sum = 0.0;
        for (usize k = 0; k < k_grid_depth; ++k) {
            BilateralGrid basis{};
            basis.slice(k).sum = 1.0f;
            basis.slice(k).count = 0.0f;
            weight_sum += static_cast<double>(
                sample_bilateral_grid(basis, static_cast<f32>(log_lum), mapping).weighted_sum);
        }
        max_partition_err = std::max(max_partition_err, std::fabs(weight_sum - 1.0));
    }
    CHECK(max_partition_err <= 1.0e-6);
}

TEST_CASE(iris_slice_position_clamps_to_the_grid_at_both_ends) {
    const HistogramMapping mapping;
    BilateralGrid grid;
    for (usize i = 0; i < k_grid_depth; ++i) {
        const f32 fi = static_cast<f32>(i);
        grid.slice(i).sum = -5.0f + 0.41f * fi;
        grid.slice(i).count = 1.0f + 0.19f * fi;
    }
    const auto top_ref = static_cast<double>(grid.slice(k_grid_depth - 1).sum) +
                         static_cast<double>(k_grid_pre_exposure) *
                             static_cast<double>(grid.slice(k_grid_depth - 1).count);
    const auto bottom_ref = static_cast<double>(grid.slice(0).sum) +
                            static_cast<double>(k_grid_pre_exposure) *
                                static_cast<double>(grid.slice(0).count);

    // Past the top of the window (slice position 40): the top slice at full
    // weight, lower slice 30 with alpha one -- the deliberate upper clamp.
    const f32 above = log_luminance_from_histogram_position(40.0f / 31.0f, mapping);
    const SlicePosition top = bilateral_slice_position(above, mapping);
    CHECK(top.lower == k_grid_depth - 2);
    CHECK_NEAR(top.alpha, 1.0, 1.0e-9);
    CHECK_NEAR(sample_bilateral_grid(grid, above, mapping).weighted_sum, top_ref, 1.0e-5);
    CHECK_NEAR(sample_bilateral_grid(grid, above, mapping).count,
               grid.slice(k_grid_depth - 1).count, 1.0e-6);

    // Exactly at the top and below the bottom behave the same way.
    const f32 at_top = log_luminance_from_histogram_position(1.0f, mapping);
    CHECK(bilateral_slice_position(at_top, mapping).lower == k_grid_depth - 2);
    CHECK_NEAR(sample_bilateral_grid(grid, at_top, mapping).weighted_sum, top_ref, 1.0e-5);
    const f32 below = log_luminance_from_histogram_position(-0.2f, mapping);
    const SlicePosition bottom = bilateral_slice_position(below, mapping);
    CHECK(bottom.lower == 0u);
    CHECK_NEAR(bottom.alpha, 0.0, 1.0e-9);
    CHECK_NEAR(sample_bilateral_grid(grid, below, mapping).weighted_sum, bottom_ref, 1.0e-5);
}

TEST_CASE(iris_base_luminance_blends_and_shifts_by_exposure_scale) {
    Settings settings = probe_settings();
    double max_err = 0.0;
    for (const f32 blend : {0.0f, 0.25f, 0.5f, 1.0f}) {
        settings.blurred_luminance_blend = blend;
        for (const f32 scale : {0.25f, 1.0f, 2.5f, 16.0f}) {
            const f32 got = base_log_luminance(1.5f, -3.0f, scale, settings);
            const double ref = (1.5 + (-3.0 - 1.5) * static_cast<double>(blend)) +
                               std::log2(static_cast<double>(scale));
            max_err = std::max(max_err, std::fabs(static_cast<double>(got) - ref));
        }
    }
    CHECK(max_err <= 1.0e-6);

    // Endpoints: blend zero reads the bilateral mean, one the blurred value;
    // the exposure scale enters as an exact log2 shift.
    const HistogramMapping mapping;
    const BilateralGrid grid = uniform_count_grid(2.0f, 2.0f); // mean log luminance 2
    settings.blurred_luminance_blend = 0.0f;
    CHECK_NEAR(base_log_luminance_from_grid(grid, 1.0f, -1.0f, mapping, 1.0f, settings), 2.0, 1.0e-6);
    settings.blurred_luminance_blend = 1.0f;
    CHECK_NEAR(base_log_luminance_from_grid(grid, 1.0f, -1.0f, mapping, 1.0f, settings), -1.0, 1.0e-6);
    settings.blurred_luminance_blend = 0.0f;
    CHECK_NEAR(base_log_luminance_from_grid(grid, 1.0f, -1.0f, mapping, 4.0f, settings), 4.0, 1.0e-6);
    CHECK_NEAR(base_log_luminance_from_grid(grid, 1.0f, -1.0f, mapping, 0.5f, settings), 1.0, 1.0e-6);
}

TEST_CASE(iris_base_grid_falls_back_below_the_minimum_count) {
    const HistogramMapping mapping;
    Settings settings = probe_settings();
    settings.blurred_luminance_blend = 0.0f;
    settings.detail_strength = 0.0f;
    const f32 below = std::nextafter(k_min_grid_count, 0.0f);
    const f32 above = std::nextafter(k_min_grid_count, 1.0f);

    // One ulp below the minimum count: the blurred luminance, exactly.
    CHECK_NEAR(base_log_luminance_from_grid(uniform_count_grid(below, 2.0f), 1.0f, -1.0f, mapping,
                                            1.0f, settings),
               -1.0, 1.0e-9);
    // At the minimum count itself the grid answers (strict comparison).
    CHECK_NEAR(base_log_luminance_from_grid(uniform_count_grid(k_min_grid_count, 2.0f), 1.0f, -1.0f,
                                            mapping, 1.0f, settings),
               2.0, 1.0e-6);
    CHECK_NEAR(base_log_luminance_from_grid(uniform_count_grid(above, 2.0f), 1.0f, -1.0f, mapping,
                                            1.0f, settings),
               2.0, 1.0e-6);
    // An empty grid falls back too, and at blend one both paths agree.
    CHECK_NEAR(base_log_luminance_from_grid(uniform_count_grid(0.0f, 2.0f), 1.0f, -1.0f, mapping,
                                            1.0f, settings),
               -1.0, 1.0e-9);
    settings.blurred_luminance_blend = 1.0f;
    CHECK_NEAR(base_log_luminance_from_grid(uniform_count_grid(k_min_grid_count, 2.0f), 1.0f, -1.0f,
                                            mapping, 2.0f, settings),
               0.0, 1.0e-6);
}

TEST_CASE(iris_contrast_curve_core_asymptote_continuity_and_monotonicity) {
    const Settings settings = probe_settings();
    const double mg = static_cast<double>(settings.log_middle_grey);
    double max_err = 0.0;
    double max_core_err = 0.0;
    double max_asym_err = 0.0;
    double previous = -std::numeric_limits<double>::infinity();
    for (int i = 0; i <= 24000; ++i) {
        const double centered = -12.0 + 24.0 * static_cast<double>(i) / 24000.0;
        const f32 base = static_cast<f32>(mg + centered);
        const f32 got = compressed_base_log_luminance(base, settings);
        const double ref = oracle_compressed(static_cast<double>(base), settings, false);
        max_err = std::max(max_err, std::fabs(static_cast<double>(got) - ref));
        if (centered >= 0.0 && centered <= settings.highlight_threshold) {
            max_core_err =
                std::max(max_core_err, std::fabs(static_cast<double>(got) - static_cast<double>(base)));
        }
        if (centered <= 0.0 && centered >= -settings.shadow_threshold) {
            max_core_err =
                std::max(max_core_err, std::fabs(static_cast<double>(got) - static_cast<double>(base)));
        }
        if (centered >= settings.highlight_threshold_high) {
            max_asym_err = std::max(
                max_asym_err,
                std::fabs(static_cast<double>(got) - (mg + settings.highlight_contrast_scale * centered)));
        }
        if (centered <= -settings.shadow_threshold_high) {
            max_asym_err = std::max(
                max_asym_err,
                std::fabs(static_cast<double>(got) - (mg + settings.shadow_contrast_scale * centered)));
        }
        CHECK(static_cast<double>(got) + 1.0e-9 >= previous);
        previous = got;
    }
    CHECK(max_err <= 5.0e-6);
    CHECK(max_core_err <= 2.0e-6);
    CHECK(max_asym_err <= 5.0e-6);

    // Anchors: the middle grey and both core edges pass through unchanged.
    CHECK_NEAR(compressed_base_log_luminance(settings.log_middle_grey, settings), mg, 1.0e-9);
    CHECK_NEAR(compressed_base_log_luminance(static_cast<f32>(mg + settings.highlight_threshold),
                                             settings),
               mg + settings.highlight_threshold, 1.0e-6);
    CHECK_NEAR(compressed_base_log_luminance(static_cast<f32>(mg - settings.shadow_threshold),
                                             settings),
               mg - settings.shadow_threshold, 1.0e-6);

    // C0 continuity: the worst adjacent jump tracks the sweep step (the
    // steepest slope of this curve is ~1, so the jump is ~one step).
    const auto max_jump = [&settings, mg](double step) {
        double prev = compressed_base_log_luminance(static_cast<f32>(mg - 12.0), settings);
        double worst = 0.0;
        for (double c = -12.0 + step; c <= 12.0; c += step) {
            const double value =
                compressed_base_log_luminance(static_cast<f32>(mg + c), settings);
            worst = std::max(worst, std::fabs(value - prev));
            prev = value;
        }
        return worst;
    };
    const double jump_coarse = max_jump(0.01);
    const double jump_fine = max_jump(0.001);
    const double jump_finest = max_jump(0.0001);
    CHECK(jump_coarse <= 2.0e-2);
    CHECK(jump_fine <= 2.0e-3);
    CHECK(jump_finest <= 2.0e-4);
    CHECK(jump_fine < jump_coarse * 0.5);
    CHECK(jump_finest < jump_fine * 0.5);

    // Highlight and shadow settings are independent: changing one side's
    // parameters leaves the other side bit-identical.
    Settings other_shadow = settings;
    other_shadow.shadow_contrast_scale = 0.11f;
    other_shadow.shadow_threshold = 0.2f;
    other_shadow.shadow_threshold_high = 5.0f;
    for (double c = 0.0; c <= 12.0; c += 0.01) {
        const f32 base = static_cast<f32>(mg + c);
        CHECK(compressed_base_log_luminance(base, settings) ==
              compressed_base_log_luminance(base, other_shadow));
    }
    Settings other_highlight = settings;
    other_highlight.highlight_contrast_scale = 0.99f;
    other_highlight.highlight_threshold = 0.1f;
    other_highlight.highlight_threshold_high = 1.0f;
    for (double c = -12.0; c <= 0.0; c += 0.01) {
        const f32 base = static_cast<f32>(mg + c);
        CHECK(compressed_base_log_luminance(base, settings) ==
              compressed_base_log_luminance(base, other_highlight));
    }
}

TEST_CASE(iris_contrast_threshold_guard_and_folded_extreme_curve) {
    // High at or below low: the interval is floored to one width unit above
    // the low threshold instead of dividing by a non-positive width, and
    // the identity core still reaches the low threshold.
    Settings guarded = probe_settings();
    guarded.highlight_threshold = 2.0f;
    guarded.highlight_threshold_high = 1.0f;
    guarded.shadow_threshold = 2.0f;
    guarded.shadow_threshold_high = 0.5f;
    const double mg = static_cast<double>(guarded.log_middle_grey);
    double max_err = 0.0;
    for (double centered = -6.0; centered <= 6.0; centered += 0.001) {
        const f32 base = static_cast<f32>(mg + centered);
        const f32 got = compressed_base_log_luminance(base, guarded);
        const double ref = oracle_compressed(static_cast<double>(base), guarded, true);
        max_err = std::max(max_err, std::fabs(static_cast<double>(got) - ref));
    }
    CHECK(max_err <= 5.0e-6);
    // The core edge itself: with the width floored at 1e-4 the float error in
    // `centered` is amplified by the narrow transition (the probe measured
    // 3.5e-6 here), hence the looser bound than the sweep's.
    CHECK_NEAR(compressed_base_log_luminance(static_cast<f32>(mg + 2.0), guarded), mg + 2.0, 1.0e-5);
    CHECK_NEAR(compressed_base_log_luminance(static_cast<f32>(mg + 3.0), guarded),
               mg + 0.45 * 3.0, 1.0e-6);
    CHECK_NEAR(compressed_base_log_luminance(static_cast<f32>(mg - 3.0), guarded),
               mg - 0.55 * 3.0, 1.0e-6);

    // A negative low threshold clamps to zero: no identity core on that side.
    Settings negative = probe_settings();
    negative.highlight_threshold = -1.0f;
    negative.highlight_threshold_high = 0.5f;
    double neg_err = 0.0;
    for (double centered = 0.0; centered <= 6.0; centered += 0.001) {
        const f32 base = static_cast<f32>(mg + centered);
        const f32 got = compressed_base_log_luminance(base, negative);
        const double ref = oracle_compressed(static_cast<double>(base), negative, true);
        neg_err = std::max(neg_err, std::fabs(static_cast<double>(got) - ref));
    }
    CHECK(neg_err <= 5.0e-6);

    // A non-finite contrast scale reads as one: the base passes through.
    Settings nan_scale = probe_settings();
    nan_scale.highlight_contrast_scale = std::numeric_limits<f32>::quiet_NaN();
    nan_scale.shadow_contrast_scale = std::numeric_limits<f32>::quiet_NaN();
    CHECK_NEAR(compressed_base_log_luminance(3.0f, nan_scale), 3.0, 1.0e-6);
    CHECK_NEAR(compressed_base_log_luminance(-6.0f, nan_scale), -6.0, 1.0e-6);

    // The extreme the module note warns about, pinned as written: contrast
    // zero over a narrow interval folds the curve back (continuous, but the
    // offset fades faster than the base rises). At the low threshold the
    // base is intact, at the midpoint half of it survives, past the high
    // threshold nothing does.
    Settings folded = probe_settings();
    folded.highlight_contrast_scale = 0.0f;
    folded.shadow_contrast_scale = 0.0f;
    folded.highlight_threshold = 1.0f;
    folded.highlight_threshold_high = 1.2f;
    folded.shadow_threshold = 1.0f;
    folded.shadow_threshold_high = 1.2f;
    CHECK_NEAR(compressed_base_log_luminance(static_cast<f32>(mg + 1.0), folded), mg + 1.0, 1.0e-6);
    CHECK_NEAR(compressed_base_log_luminance(static_cast<f32>(mg + 1.1), folded), mg + 0.5, 1.0e-6);
    CHECK_NEAR(compressed_base_log_luminance(static_cast<f32>(mg + 1.2), folded), mg, 1.0e-6);
    CHECK_NEAR(compressed_base_log_luminance(static_cast<f32>(mg + 2.0), folded), mg, 1.0e-6);
    CHECK(compressed_base_log_luminance(static_cast<f32>(mg + 1.1), folded) <
          compressed_base_log_luminance(static_cast<f32>(mg + 1.0), folded));
}

TEST_CASE(iris_detail_strength_endpoints_and_log_round_trip) {
    const Settings settings = probe_settings();
    const f32 base = 3.0f;
    const double compressed_ref = oracle_compressed(static_cast<double>(base), settings, false);
    for (const f32 detail : {0.0f, 0.5f, 1.0f}) {
        Settings sized = settings;
        sized.detail_strength = detail;
        double lo = std::numeric_limits<double>::infinity();
        double hi = -std::numeric_limits<double>::infinity();
        double max_rel_err = 0.0;
        double max_log_err = 0.0;
        for (int i = 0; i <= 1000; ++i) {
            const double log_lum = -8.0 + 16.0 * static_cast<double>(i) / 1000.0;
            const f32 multiplier = local_exposure(static_cast<f32>(log_lum), base, sized);
            lo = std::min(lo, static_cast<double>(multiplier));
            hi = std::max(hi, static_cast<double>(multiplier));
            const double ref_log =
                compressed_ref -
                (log_lum + (static_cast<double>(base) - log_lum) * static_cast<double>(detail));
            const double ref = std::exp2(ref_log);
            max_rel_err = std::max(max_rel_err,
                                   std::fabs(static_cast<double>(multiplier) - ref) / ref);
            max_log_err = std::max(
                max_log_err, std::fabs(std::log2(static_cast<double>(multiplier)) - ref_log));
        }
        CHECK(max_rel_err <= 5.0e-6);
        CHECK(max_log_err <= 5.0e-6);
        if (detail == 1.0f) {
            // The pixel's own luminance cancels: one multiplier for the base.
            CHECK(hi - lo <= 2.0e-6);
        } else {
            // Every other strength keeps a per-pixel spread.
            CHECK(hi - lo > 1.0e-3);
        }
    }
    // Two far-apart pixels at full detail strength share one multiplier.
    Settings full = settings;
    full.detail_strength = 1.0f;
    CHECK_NEAR(local_exposure(-8.0f, base, full), local_exposure(8.0f, base, full), 2.0e-6);
    // Detail strength clamps: above one reads as one, below zero as zero,
    // non-finite as zero.
    Settings over = settings;
    over.detail_strength = 2.0f;
    CHECK(local_exposure(1.0f, base, over) == local_exposure(1.0f, base, full));
    Settings under = settings;
    under.detail_strength = -1.0f;
    Settings zero = settings;
    zero.detail_strength = 0.0f;
    CHECK(local_exposure(1.0f, base, under) == local_exposure(1.0f, base, zero));
    Settings nan_detail = settings;
    nan_detail.detail_strength = std::numeric_limits<f32>::quiet_NaN();
    CHECK(log_local_exposure(1.0f, base, nan_detail) == log_local_exposure(1.0f, base, zero));
}

TEST_CASE(iris_end_to_end_two_regions_and_a_uniform_scene) {
    const HistogramMapping mapping;
    Settings settings = probe_settings();
    settings.blurred_luminance_blend = 0.0f;

    // Two regions splatted brute-force into one grid: 400 dark samples at
    // log luminance -4 and 400 bright at +2. Each pixel's sampled base is
    // its own region's mean, so the bright region is compressed down and
    // the dark region lifted, and the bright multiplier lands below the
    // dark one.
    BilateralGrid grid{};
    std::vector<f32> pixels;
    for (int i = 0; i < 400; ++i) {
        pixels.push_back(-4.0f);
        accumulate(grid, -4.0f, mapping);
    }
    for (int i = 0; i < 400; ++i) {
        pixels.push_back(2.0f);
        accumulate(grid, 2.0f, mapping);
    }
    double max_base_err = 0.0;
    f32 dark_multiplier = 0.0f;
    f32 bright_multiplier = 0.0f;
    for (const f32 log_lum : pixels) {
        const f32 base = base_log_luminance_from_grid(grid, log_lum, log_lum, mapping, 1.0f, settings);
        max_base_err = std::max(max_base_err, std::fabs(static_cast<double>(base) -
                                                       static_cast<double>(log_lum)));
        const f32 multiplier = local_exposure_from_grid(grid, log_lum, log_lum, mapping, 1.0f, settings);
        // The composed pipeline is its two stages, exactly.
        CHECK(multiplier == local_exposure(log_lum, base, settings));
        if (log_lum < 0.0f) {
            dark_multiplier = multiplier;
        } else {
            bright_multiplier = multiplier;
        }
    }
    CHECK(max_base_err <= 2.0e-5);
    CHECK(bright_multiplier < dark_multiplier);
    CHECK_NEAR(dark_multiplier, 1.27935743, 1.0e-4);
    CHECK_NEAR(bright_multiplier, 0.181663141, 1.0e-4);

    // A uniform scene: every pixel has the same luminance, so every pixel
    // reads the same base and the same multiplier.
    BilateralGrid uniform{};
    for (int i = 0; i < 800; ++i) {
        accumulate(uniform, 0.7f, mapping);
    }
    double lo = std::numeric_limits<double>::infinity();
    double hi = -std::numeric_limits<double>::infinity();
    for (int i = 0; i < 800; ++i) {
        const f32 multiplier =
            local_exposure_from_grid(uniform, 0.7f, 0.7f, mapping, 1.0f, settings);
        lo = std::min(lo, static_cast<double>(multiplier));
        hi = std::max(hi, static_cast<double>(multiplier));
    }
    CHECK(hi - lo <= 1.0e-6);
    CHECK_NEAR(lo, 0.298196942, 1.0e-4);
    CHECK_NEAR(base_log_luminance_from_grid(uniform, 0.7f, 0.7f, mapping, 1.0f, settings), 0.7, 2.0e-5);
}

TEST_CASE(iris_degenerate_inputs_are_sanitized) {
    const Settings settings = probe_settings();
    const f32 nan = std::numeric_limits<f32>::quiet_NaN();
    const f32 inf = std::numeric_limits<f32>::infinity();

    // Exposure scales that cannot be logged read as one (no shift).
    const f32 unit = base_log_luminance(1.5f, -3.0f, 1.0f, settings);
    CHECK(base_log_luminance(1.5f, -3.0f, 0.0f, settings) == unit);
    CHECK(base_log_luminance(1.5f, -3.0f, -2.0f, settings) == unit);
    CHECK(base_log_luminance(1.5f, -3.0f, nan, settings) == unit);
    CHECK(base_log_luminance(1.5f, -3.0f, inf, settings) == unit);

    // Non-finite slice contents read as zero, so a poisoned grid samples as
    // an empty one and the base falls back to the blurred luminance.
    BilateralGrid poisoned;
    for (GridSlice& slice : poisoned.slices) {
        slice.sum = nan;
        slice.count = inf;
    }
    const HistogramMapping mapping;
    const GridSample sample = sample_bilateral_grid(poisoned, 1.0f, mapping);
    CHECK_NEAR(sample.weighted_sum, 0.0, 1.0e-9);
    CHECK_NEAR(sample.count, 0.0, 1.0e-9);
    Settings no_blend = settings;
    no_blend.blurred_luminance_blend = 0.0f;
    CHECK_NEAR(base_log_luminance_from_grid(poisoned, 1.0f, -1.0f, mapping, 1.0f, no_blend), -1.0,
               1.0e-9);

    // Exponentials stay finite whatever the logs say.
    CHECK(std::isfinite(local_exposure(-50.0f, 50.0f, settings)));
    CHECK(std::isfinite(luminance_from_histogram_position(1.0e30f, mapping)));
    CHECK(std::isfinite(compressed_base_log_luminance(nan, settings)));
    CHECK(std::isfinite(log_local_exposure(nan, nan, settings)));
}
