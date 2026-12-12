#include "whale/iris/Iris.h"

#include <algorithm>
#include <cmath>

namespace whale::iris {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

// The usable histogram scale: a mapping whose scale is not positive and
// finite cannot be inverted, so both directions of the map read it as zero
// (the forward map collapses to the bias, the inverse answers zero).
f32 mapping_scale(const HistogramMapping& mapping) {
    return (std::isfinite(mapping.scale) && mapping.scale > 0.0f) ? mapping.scale : 0.0f;
}

f32 clamp01(f32 value) { return std::clamp(finite_or_zero(value), 0.0f, 1.0f); }

f32 lerp01(f32 from, f32 to, f32 blend) {
    const f32 a = finite_or_zero(from);
    return a + (finite_or_zero(to) - a) * clamp01(blend);
}

f32 sanitized_exposure_scale(f32 exposure_scale) {
    return (std::isfinite(exposure_scale) && exposure_scale > 0.0f) ? exposure_scale : 1.0f;
}

f32 sanitized_contrast_scale(f32 contrast_scale) {
    // A non-finite scale means no compression rather than full compression:
    // the value that leaves the base alone is one.
    return std::isfinite(contrast_scale) ? std::fmax(contrast_scale, 0.0f) : 1.0f;
}

struct Thresholds {
    f32 low = 0.0f;
    f32 high = 0.0f;
    f32 width = k_threshold_width_floor;
};

// The low/high pair for one side of the curve, with the width floored: the
// low threshold clamps to be non-negative and the interval above it is at
// least k_threshold_width_floor wide, whatever was asked for.
Thresholds sanitized_thresholds(f32 low_in, f32 high_in) {
    Thresholds result;
    result.low = std::fmax(finite_or_zero(low_in), 0.0f);
    result.width =
        std::fmax(finite_or_zero(high_in) - result.low, k_threshold_width_floor);
    result.high = result.low + result.width;
    return result;
}

} // namespace

f32 histogram_position_from_log_luminance(f32 log_luminance, const HistogramMapping& mapping) {
    return finite_or_zero(log_luminance) * mapping_scale(mapping) + finite_or_zero(mapping.bias);
}

f32 log_luminance_from_histogram_position(f32 histogram_position,
                                          const HistogramMapping& mapping) {
    const f32 scale = mapping_scale(mapping);
    if (!(scale > 0.0f)) {
        return 0.0f;
    }
    return (finite_or_zero(histogram_position) - finite_or_zero(mapping.bias)) / scale;
}

f32 histogram_position_from_luminance(f32 luminance, const HistogramMapping& mapping) {
    const f32 floored = std::fmax(finite_or_zero(luminance), 1.0e-30f);
    return histogram_position_from_log_luminance(std::log2(floored), mapping);
}

f32 luminance_from_histogram_position(f32 histogram_position, const HistogramMapping& mapping) {
    const f32 log_luminance = std::clamp(
        log_luminance_from_histogram_position(histogram_position, mapping), -64.0f, 64.0f);
    return std::exp2(log_luminance);
}

SlicePosition bilateral_slice_position(f32 log_luminance, const HistogramMapping& mapping) {
    SlicePosition result;
    // The position is clamped to the grid at both ends before it is split:
    // past the top it reads the top slice at full weight (lower slice 30,
    // alpha one) instead of walking off the end of the grid.
    const f32 clamped = std::clamp(
        finite_or_zero(histogram_position_from_log_luminance(log_luminance, mapping)) *
            static_cast<f32>(k_grid_depth - 1),
        0.0f, static_cast<f32>(k_grid_depth - 1));
    usize lower = static_cast<usize>(std::floor(clamped));
    const usize last_lower = k_grid_depth - 2;
    if (lower > last_lower) {
        lower = last_lower;
    }
    result.lower = lower;
    result.alpha = clamped - static_cast<f32>(lower);
    return result;
}

GridSample sample_bilateral_grid(const BilateralGrid& grid, f32 log_luminance,
                                 const HistogramMapping& mapping) {
    const SlicePosition position = bilateral_slice_position(log_luminance, mapping);
    const GridSlice& lower = grid.slice(position.lower);
    const GridSlice& upper = grid.slice(position.lower + 1);
    const f32 alpha = position.alpha;
    // The neighbouring slice pairs, lerped in their stored form; the
    // pre-exposure is multiplied through the interpolated count and added
    // back to the interpolated sum.
    const f32 sum = finite_or_zero(lower.sum) +
                      (finite_or_zero(upper.sum) - finite_or_zero(lower.sum)) * alpha;
    const f32 count = finite_or_zero(lower.count) +
                        (finite_or_zero(upper.count) - finite_or_zero(lower.count)) * alpha;
    GridSample result;
    result.weighted_sum = sum + k_grid_pre_exposure * count;
    result.count = count;
    return result;
}

f32 base_log_luminance(f32 bilateral_lum, f32 blurred_lum, f32 exposure_scale,
                       const Settings& settings) {
    return lerp01(bilateral_lum, blurred_lum, settings.blurred_luminance_blend) +
           std::log2(sanitized_exposure_scale(exposure_scale));
}

f32 base_log_luminance_from_grid(const BilateralGrid& grid, f32 log_luminance, f32 blurred_lum,
                                 const HistogramMapping& mapping, f32 exposure_scale,
                                 const Settings& settings) {
    const GridSample sample = sample_bilateral_grid(grid, log_luminance, mapping);
    // An (almost) empty slice has no mean worth dividing for: fall back to
    // the blurred luminance, which the blend below then keeps as-is.
    const f32 bilateral_lum = sample.count < k_min_grid_count
                                  ? finite_or_zero(blurred_lum)
                                  : sample.weighted_sum / sample.count;
    return base_log_luminance(bilateral_lum, blurred_lum, exposure_scale, settings);
}

f32 compressed_base_log_luminance(f32 base_log_lum, const Settings& settings) {
    const f32 log_middle_grey = finite_or_zero(settings.log_middle_grey);
    const f32 centered = finite_or_zero(base_log_lum) - log_middle_grey;
    const bool highlight = centered > 0.0f;
    const f32 contrast_scale = sanitized_contrast_scale(
        highlight ? settings.highlight_contrast_scale : settings.shadow_contrast_scale);
    const Thresholds thresholds =
        highlight ? sanitized_thresholds(settings.highlight_threshold,
                                         settings.highlight_threshold_high)
                  : sanitized_thresholds(settings.shadow_threshold,
                                         settings.shadow_threshold_high);
    const f32 magnitude = std::fabs(centered);
    // The blend factor, written out: one at and below the low threshold,
    // zero at and above the high one, the cubic between them. The clamp
    // spells out the reversed direction instead of relying on a smoothstep
    // called with its edges swapped.
    const f32 t = std::clamp((thresholds.high - magnitude) / thresholds.width, 0.0f, 1.0f);
    const f32 blend = t * t * (3.0f - 2.0f * t);
    const f32 sign = highlight ? 1.0f : -1.0f;
    const f32 threshold_offset = sign * std::min(magnitude, thresholds.low) * blend;
    return log_middle_grey + (threshold_offset + (centered - threshold_offset) * contrast_scale);
}

f32 log_local_exposure(f32 log_lum, f32 base_log_lum, const Settings& settings) {
    return compressed_base_log_luminance(base_log_lum, settings) -
           lerp01(log_lum, base_log_lum, settings.detail_strength);
}

f32 local_exposure(f32 log_lum, f32 base_log_lum, const Settings& settings) {
    return std::exp2(std::clamp(log_local_exposure(log_lum, base_log_lum, settings), -64.0f,
                               64.0f));
}

f32 local_exposure_from_grid(const BilateralGrid& grid, f32 log_luminance, f32 blurred_lum,
                             const HistogramMapping& mapping, f32 exposure_scale,
                             const Settings& settings) {
    const f32 base = base_log_luminance_from_grid(grid, log_luminance, blurred_lum, mapping,
                                                  exposure_scale, settings);
    return local_exposure(log_luminance, base, settings);
}

} // namespace whale::iris
