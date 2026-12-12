#include "whale/renderer/PostReference.h"

#include "whale/math/Math.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <vector>
#include <charconv>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <numbers>
#include <utility>

namespace whale::renderer {
namespace {

constexpr f32 kRec709LumaR = 0.2126f;
constexpr f32 kRec709LumaG = 0.7152f;
constexpr f32 kRec709LumaB = 0.0722f;
constexpr f32 kGradingPivot = 0.18f;
constexpr f32 kGoldenAngle = 2.39996323f;

[[nodiscard]] f32 luminance(Vec3 color) {
    return color.x * kRec709LumaR + color.y * kRec709LumaG + color.z * kRec709LumaB;
}

[[nodiscard]] f32 smoothstep(f32 edge0, f32 edge1, f32 x) {
    if (edge0 == edge1) {
        return x < edge0 ? 0.0f : 1.0f;
    }
    const f32 t = clamp((x - edge0) / (edge1 - edge0), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

[[nodiscard]] Vec3 max_zero(Vec3 color) {
    return {max_value(color.x, 0.0f), max_value(color.y, 0.0f), max_value(color.z, 0.0f)};
}

[[nodiscard]] f32 saturate(f32 value) {
    return clamp(value, 0.0f, 1.0f);
}

[[nodiscard]] Vec3 saturate(Vec3 value) {
    return {saturate(value.x), saturate(value.y), saturate(value.z)};
}

// Byte fetch from the strip. Out-of-range reads clamp to the edge so the CPU sampler and a
// clamped hardware sampler agree.
[[nodiscard]] Vec3 fetch_lut_texel(std::span<const u8> rgba, u32 size, u32 slice, u32 x, u32 y) {
    const u32 clamped_slice = std::min(slice, size - 1u);
    const u32 clamped_x = std::min(x, size - 1u);
    const u32 clamped_y = std::min(y, size - 1u);
    const u32 width = size * size;
    const std::size_t offset =
        (static_cast<std::size_t>(clamped_y) * width + clamped_slice * size + clamped_x) * 4u;
    return {static_cast<f32>(rgba[offset + 0]) / 255.0f, static_cast<f32>(rgba[offset + 1]) / 255.0f,
            static_cast<f32>(rgba[offset + 2]) / 255.0f};
}

[[nodiscard]] Vec3 lerp3(Vec3 a, Vec3 b, f32 t) {
    return {lerp(a.x, b.x, t), lerp(a.y, b.y, t), lerp(a.z, b.z, t)};
}

[[nodiscard]] Vec3 bilinear_slice(std::span<const u8> rgba, u32 size, u32 slice, f32 x, f32 y) {
    const u32 x0 = static_cast<u32>(std::floor(x));
    const u32 y0 = static_cast<u32>(std::floor(y));
    const u32 x1 = std::min(x0 + 1u, size - 1u);
    const u32 y1 = std::min(y0 + 1u, size - 1u);
    const f32 fx = x - static_cast<f32>(x0);
    const f32 fy = y - static_cast<f32>(y0);
    const Vec3 c00 = fetch_lut_texel(rgba, size, slice, x0, y0);
    const Vec3 c10 = fetch_lut_texel(rgba, size, slice, x1, y0);
    const Vec3 c01 = fetch_lut_texel(rgba, size, slice, x0, y1);
    const Vec3 c11 = fetch_lut_texel(rgba, size, slice, x1, y1);
    return lerp3(lerp3(c00, c10, fx), lerp3(c01, c11, fx), fy);
}

} // namespace

// ---------------------------------------------------------------------------------------------
// Depth
// ---------------------------------------------------------------------------------------------
// linearize_depth() is shared with the R3 screen-space passes; see ScreenSpace.cpp. Keeping a
// single definition avoids a duplicate symbol when both lanes are linked together.


// ---------------------------------------------------------------------------------------------
// Depth of field
// ---------------------------------------------------------------------------------------------

f32 dof_coc_normalized(const DepthOfFieldParams& params, f32 scene_depth) {
    const f32 focal = max_value(params.focal_distance, 1.0e-3f);
    f32 depth = max_value(scene_depth, 1.0e-3f);

 // the reference DepthOfFieldCommon.ush keeps everything past focal+region in focus up to the focal
 // distance, so the far blur only starts after the focal region ends.
    if (depth > focal) {
        depth = focal + max_value(0.0f, depth - focal - max_value(params.focal_region, 0.0f));
    }

    const f32 transition = depth < focal ? max_value(params.near_transition, 1.0e-3f)
                                         : max_value(params.far_transition, 1.0e-3f);
    const f32 ramp = saturate(std::fabs(depth - focal) / transition);
 // Normalised thin-lens form. the reference's shader mixes millimetres and engine units in the same
 // expression (it notes "F has almost no effect"); using the unit-free form keeps the CoC
 // contract identical on every scale and makes the 1-pixel gate testable.
    const f32 coc = max_value(params.aperture, 0.0f) * 2.0f *
                    std::fabs(1.0f - focal / depth) * ramp;
    return saturate(coc);
}

f32 dof_coc_pixels(const DepthOfFieldParams& params, f32 scene_depth) {
    const f32 radius = dof_coc_normalized(params, scene_depth) * max_value(params.max_coc_pixels, 0.0f);
    return scene_depth < params.focal_distance ? -radius : radius;
}

bool dof_skipped_for_camera_speed(f32 camera_speed_m_per_frame, f32 limit_m_per_frame) {
    return std::fabs(camera_speed_m_per_frame) > max_value(limit_m_per_frame, 0.0f);
}

std::span<const Vec2> dof_gather_disk() {
    static const std::array<Vec2, kDofTapCount> kDisk = [] {
        std::array<Vec2, kDofTapCount> disk{};
        for (u32 index = 0; index < kDofTapCount; ++index) {
 // Vogel / golden-angle disk: uniform area coverage with nine taps.
            const f32 radius = std::sqrt((static_cast<f32>(index) + 0.5f) /
                                         static_cast<f32>(kDofTapCount));
            const f32 angle = static_cast<f32>(index) * kGoldenAngle;
            disk[index] = {std::cos(angle) * radius, std::sin(angle) * radius};
        }
        return disk;
    }();
    return kDisk;
}

// ---------------------------------------------------------------------------------------------
// Colour grading
// ---------------------------------------------------------------------------------------------

f32 lin_to_log(f32 linear) {
    const f32 value = max_value(linear, 1.0e-6f);
    const f32 encoded = std::log2(value) / kLogShaperLinearRange -
                        std::log2(kLogShaperLinearGrey) / kLogShaperLinearRange +
                        kLogShaperExposureGrey / 1023.0f;
    return saturate(encoded);
}

f32 log_to_lin(f32 encoded) {
    return std::exp2((encoded - kLogShaperExposureGrey / 1023.0f) * kLogShaperLinearRange) *
           kLogShaperLinearGrey;
}

Vec3 grade_linear(const ColorGradingParams& params, Vec3 linear) {
    Vec3 color = max_zero(linear);
    const f32 exposure = max_value(params.exposure, 0.0f);
    color = color * (exposure * max_value(params.gain, 0.0f));
    color = {color.x * params.white_balance.x, color.y * params.white_balance.y,
             color.z * params.white_balance.z};

    const f32 gamma = max_value(params.gamma, 1.0e-3f);
    if (gamma != 1.0f) {
        color = {std::pow(color.x, 1.0f / gamma), std::pow(color.y, 1.0f / gamma),
                 std::pow(color.z, 1.0f / gamma)};
    }

    const f32 contrast = max_value(params.contrast, 0.0f);
    if (contrast != 1.0f) {
        color = {kGradingPivot * std::pow(color.x / kGradingPivot, contrast),
                 kGradingPivot * std::pow(color.y / kGradingPivot, contrast),
                 kGradingPivot * std::pow(color.z / kGradingPivot, contrast)};
    }

    const f32 luma = luminance(color);
    return {lerp(luma, color.x, params.saturation), lerp(luma, color.y, params.saturation),
            lerp(luma, color.z, params.saturation)};
}

bool grading_is_identity(const ColorGradingParams& params) {
    constexpr f32 kTolerance = 1.0e-6f;
    return std::fabs(params.exposure - 1.0f) <= kTolerance &&
           std::fabs(params.contrast - 1.0f) <= kTolerance &&
           std::fabs(params.saturation - 1.0f) <= kTolerance &&
           std::fabs(params.gamma - 1.0f) <= kTolerance &&
           std::fabs(params.gain - 1.0f) <= kTolerance &&
           std::fabs(params.white_balance.x - 1.0f) <= kTolerance &&
           std::fabs(params.white_balance.y - 1.0f) <= kTolerance &&
           std::fabs(params.white_balance.z - 1.0f) <= kTolerance;
}

u32 grading_lut_width(u32 size) {
    return size * size;
}

u32 grading_lut_height(u32 size) {
    return size;
}

void bake_grading_lut(const ColorGradingParams& params, u32 size, std::span<u8> out) {
    if (size == 0) {
        return;
    }
    const std::size_t required = static_cast<std::size_t>(size) * size * size * 4u;
    if (out.size() < required) {
        return;
    }
    const f32 inv = size > 1 ? 1.0f / static_cast<f32>(size - 1) : 0.0f;
    const f32 black_offset = log_to_lin(0.0f);
    const u32 width = grading_lut_width(size);

    for (u32 blue = 0; blue < size; ++blue) {
        for (u32 green = 0; green < size; ++green) {
            for (u32 red = 0; red < size; ++red) {
                const Vec3 encoded = {static_cast<f32>(red) * inv, static_cast<f32>(green) * inv,
                                      static_cast<f32>(blue) * inv};
 // Decode exactly like the reference CombineLUTs: LogToLin(encoded) - LogToLin(0).
                const Vec3 linear = {log_to_lin(encoded.x) - black_offset,
                                     log_to_lin(encoded.y) - black_offset,
                                     log_to_lin(encoded.z) - black_offset};
                const Vec3 graded = grade_linear(params, linear);
                const Vec3 out_encoded = {
                    lin_to_log(graded.x + black_offset), lin_to_log(graded.y + black_offset),
                    lin_to_log(graded.z + black_offset)};
                const Vec3 quantised = saturate(out_encoded);
                const std::size_t offset =
                    (static_cast<std::size_t>(green) * width + blue * size + red) * 4u;
                out[offset + 0] = static_cast<u8>(std::lround(quantised.x * 255.0f));
                out[offset + 1] = static_cast<u8>(std::lround(quantised.y * 255.0f));
                out[offset + 2] = static_cast<u8>(std::lround(quantised.z * 255.0f));
                out[offset + 3] = 255;
            }
        }
    }
}

Vec3 sample_grading_lut_encoded(std::span<const u8> rgba, u32 size, Vec3 encoded) {
    if (size == 0 || rgba.size() < static_cast<std::size_t>(size) * size * size * 4u) {
        return encoded;
    }
    const f32 scale = static_cast<f32>(size - 1);
    const f32 x = saturate(encoded.x) * scale;
    const f32 y = saturate(encoded.y) * scale;
    const f32 z = saturate(encoded.z) * scale;
    const u32 slice0 = static_cast<u32>(std::floor(z));
    const u32 slice1 = std::min(slice0 + 1u, size - 1u);
    const f32 fz = z - static_cast<f32>(slice0);
    const Vec3 a = bilinear_slice(rgba, size, slice0, x, y);
    const Vec3 b = bilinear_slice(rgba, size, slice1, x, y);
    return lerp3(a, b, fz);
}

Vec3 sample_grading_lut(std::span<const u8> rgba, u32 size, Vec3 linear) {
    const f32 black_offset = log_to_lin(0.0f);
    const Vec3 clamped = max_zero(linear);
    const Vec3 encoded = {lin_to_log(clamped.x + black_offset), lin_to_log(clamped.y + black_offset),
                          lin_to_log(clamped.z + black_offset)};
    const Vec3 sampled = sample_grading_lut_encoded(rgba, size, encoded);
    return {max_value(log_to_lin(sampled.x) - black_offset, 0.0f),
            max_value(log_to_lin(sampled.y) - black_offset, 0.0f),
            max_value(log_to_lin(sampled.z) - black_offset, 0.0f)};
}

Vec3 evaluate_grading_reference(const ColorGradingParams& params, Vec3 linear) {
    return grade_linear(params, linear);
}

// ---------------------------------------------------------------------------------------------
// Vignette
// ---------------------------------------------------------------------------------------------

f32 vignette_weight(const VignetteParams& params, f32 u, f32 v) {
    const f32 intensity = max_value(params.intensity, 0.0f);
    if (intensity <= 0.0f) {
        return 1.0f;
    }
    const f32 aspect = max_value(params.aspect_ratio, 1.0e-3f);
 // the reference VignetteSpace: corners sit on the same circle for every aspect ratio.
    const f32 scale = std::sqrt(2.0f) / std::sqrt(1.0f + aspect * aspect);
    const f32 x = (u * 2.0f - 1.0f) * scale;
    const f32 y = (v * 2.0f - 1.0f) * aspect * scale;
    const f32 tan2 = x * x * intensity * intensity + y * y * intensity * intensity;
    const f32 cos4 = 1.0f / ((tan2 + 1.0f) * (tan2 + 1.0f));
    return std::pow(saturate(cos4), max_value(params.softness, 1.0e-3f));
}

Vec3 vignette_mask(const VignetteParams& params, f32 u, f32 v) {
    const f32 weight = vignette_weight(params, u, v);
    return {lerp(params.color.x, 1.0f, weight), lerp(params.color.y, 1.0f, weight),
            lerp(params.color.z, 1.0f, weight)};
}

// ---------------------------------------------------------------------------------------------
// Film grain
// ---------------------------------------------------------------------------------------------

f32 film_grain_intensity(const FilmGrainParams& params, Vec3 linear) {
    const f32 luma = luminance(linear);
    const f32 shadows_max = max_value(params.shadows_max, 1.0e-4f);
    const f32 highlights_min = max_value(params.highlights_min, shadows_max);
    const f32 highlights_max = max_value(params.highlights_max, highlights_min + 1.0e-4f);

    const f32 shadow_weight = 1.0f - smoothstep(0.0f, shadows_max, luma);
    const f32 highlight_weight = smoothstep(highlights_min, highlights_max, luma);
    const f32 midtone_weight = 1.0f - shadow_weight - highlight_weight;
    return params.shadows * shadow_weight + params.midtones * midtone_weight +
           params.highlights * highlight_weight;
}

f32 film_grain_noise(u32 x, u32 y, u32 frame, u32 seed) {
    u32 value = x * 1973u + y * 9277u + frame * 26699u + seed * 1013u;
    value = (value ^ 61u) ^ (value >> 16u);
    value *= 9u;
    value ^= value >> 4u;
    value *= 0x27d4eb2du;
    value ^= value >> 15u;
    return static_cast<f32>(value & 0x00ffffffu) / 16777216.0f;
}

f32 film_grain_deviate_uniform(f32 noise) { return noise * 2.0f - 1.0f; }

f32 film_grain_deviate_triangular(f32 uniform) {
 // An explicit sign comparison, not a multiply by infinity: 0 * INF is NaN, and the
 // NaN would survive the sqrt and the blend. the reference's own fix for this bug replaced the
 // clamp form with exactly this comparison.
    const f32 sign = uniform >= 0.0f ? 1.0f : -1.0f;
    const f32 magnitude = std::sqrt(saturate(1.0f - std::fabs(uniform)));
    return sign - sign * magnitude;
}

f32 film_grain_deviate(f32 noise) {
    return film_grain_deviate_triangular(film_grain_deviate_uniform(noise));
}

Vec3 apply_film_grain(const FilmGrainParams& params, Vec3 linear, u32 x, u32 y) {
    const f32 intensity = clamp(film_grain_intensity(params, linear), 0.0f, 1.0f);
    if (intensity <= 0.0f) {
        return linear;
    }
    const f32 noise = film_grain_noise(x, y, params.frame, params.seed);
 // The two shapes share the multiplier excursion (0.75..1.25) and the zero mean, so a
 // caller switching shapes changes the histogram of the grain, not its energy.
    const f32 offset = params.triangular ? film_grain_deviate_triangular(film_grain_deviate_uniform(noise)) *
                                              kFilmGrainTriangularAmplitude
                                        : (noise - 0.5f) * kFilmGrainAmplitude;
    const f32 multiplier = 1.0f + offset;
    const f32 factor = lerp(1.0f, multiplier, intensity);
    return linear * factor;
}

// ---------------------------------------------------------------------------------------------
// Sharpen
// ---------------------------------------------------------------------------------------------

f32 sharpen_lerp_factor(f32 edge_mask, f32 strength01) {
    return -saturate(edge_mask) * max_value(strength01, 0.0f) / 6.0f;
}

Vec3 sharpen_cross(Vec3 center, Vec3 left, Vec3 right, Vec3 up, Vec3 down, f32 strength01,
                   f32 exposure_scale) {
    if (strength01 <= 0.0f) {
        return center;
    }
    const f32 center_luma = luminance(center) * max_value(exposure_scale, 0.0f);
    const f32 neighbours[4] = {luminance(left) * max_value(exposure_scale, 0.0f),
                               luminance(right) * max_value(exposure_scale, 0.0f),
                               luminance(up) * max_value(exposure_scale, 0.0f),
                               luminance(down) * max_value(exposure_scale, 0.0f)};
    f32 max_delta = 0.0f;
    for (const f32 neighbour : neighbours) {
        max_delta = max_value(max_delta, std::fabs(center_luma - neighbour));
    }
    const f32 edge_mask = saturate(1.0f - max_delta);
    const f32 lerp_factor = sharpen_lerp_factor(edge_mask, strength01);
    const Vec3 delta = (left + right + up + down) - center * 4.0f;
    return center + delta * lerp_factor;
}

// ---------------------------------------------------------------------------------------------
// Motion blur
// ---------------------------------------------------------------------------------------------

Vec2 clamp_motion_vector(const MotionBlurParams& params, Vec2 uv_velocity, u32 width, u32 height) {
    Vec2 pixels{uv_velocity.x * static_cast<f32>(width) * max_value(params.shutter, 0.0f),
                uv_velocity.y * static_cast<f32>(height) * max_value(params.shutter, 0.0f)};
    const f32 length = std::sqrt(length_squared(pixels));
    const f32 limit = max_value(params.max_pixels, 0.0f);
    if (length > limit && length > 1.0e-6f) {
        pixels = pixels * (limit / length);
    }
    return pixels;
}

Vec2 max_motion_vector_by_length(Vec2 current, Vec2 candidate) {
    return length_squared(candidate) > length_squared(current) ? candidate : current;
}

std::span<const f32> motion_blur_tap_offsets(u32 taps) {
    static thread_local std::array<f32, 32> offsets{};
    const u32 count = clamp(taps, 1u, 32u);
    for (u32 index = 0; index < count; ++index) {
 // Symmetric around the pixel centre: index 0 is the farthest backward tap.
        offsets[index] = (static_cast<f32>(index) + 0.5f) / static_cast<f32>(count) - 0.5f;
    }
    return std::span<const f32>(offsets.data(), count);
}

// ---------------------------------------------------------------------------------------------
// Display transform
// ---------------------------------------------------------------------------------------------

Vec3 aces_fitted(Vec3 linear) {
 // Stephen Hill's fitted RRT+ODT. Same matrices (already transposed in the shader) as
 // shaders/glsl/tonemap.frag.
    static const f32 kInput[3][3] = {
        {0.59719f, 0.35458f, 0.04823f},
        {0.07600f, 0.90834f, 0.01566f},
        {0.02840f, 0.13383f, 0.83777f},
    };
    static const f32 kOutput[3][3] = {
        {1.60475f, -0.53108f, -0.07367f},
        {-0.10208f, 1.10813f, -0.00605f},
        {-0.00327f, -0.07276f, 1.07602f},
    };
    const auto mul = [](const f32 matrix[3][3], Vec3 v) {
        return Vec3{matrix[0][0] * v.x + matrix[0][1] * v.y + matrix[0][2] * v.z,
                    matrix[1][0] * v.x + matrix[1][1] * v.y + matrix[1][2] * v.z,
                    matrix[2][0] * v.x + matrix[2][1] * v.y + matrix[2][2] * v.z};
    };

    Vec3 color = mul(kInput, linear);
    color = {clamp(color.x, 0.0f, 100.0f), clamp(color.y, 0.0f, 100.0f),
             clamp(color.z, 0.0f, 100.0f)};
    const auto fit = [](f32 v) {
        const f32 a = v * (v + 0.0245786f) - 0.000090537f;
        const f32 b = v * (0.983729f * v + 0.4329510f) + 0.238081f;
        return b == 0.0f ? 0.0f : a / b;
    };
    color = {fit(color.x), fit(color.y), fit(color.z)};
    color = mul(kOutput, color);
    return {clamp(color.x, 0.0f, 1.0f), clamp(color.y, 0.0f, 1.0f), clamp(color.z, 0.0f, 1.0f)};
}

Vec3 linear_to_srgb(Vec3 linear) {
    const auto convert = [](f32 value) {
        const f32 c = max_value(value, 0.0f);
        return c <= 0.0031308f ? c * 12.92f : 1.055f * std::pow(c, 1.0f / 2.4f) - 0.055f;
    };
    return {convert(linear.x), convert(linear.y), convert(linear.z)};
}

} // namespace whale::renderer
// ==== Amber.cpp (merged into PostReference) ====



namespace whale::amber {
namespace {

constexpr f32 kPi = std::numbers::pi_v<f32>;
constexpr u32 kMaxTaps = 32;
constexpr f32 kMaxOpticalDepth = 5.0f;
constexpr f32 kRadiusOffset = 0.06f;
constexpr u32 kMaxDualSpecRoughness = 2;

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 positive_or_floor(f32 value, f32 floor_value) {
    const f32 clean = finite_or_zero(value);
    return clean > floor_value ? clean : floor_value;
}

Vec3 clean_color(const Vec3& value) {
    return Vec3{std::clamp(finite_or_zero(value.x), 0.0f, 1.0f),
                std::clamp(finite_or_zero(value.y), 0.0f, 1.0f),
                std::clamp(finite_or_zero(value.z), 0.0f, 1.0f)};
}

f32 component_for_step(f32 albedo, ScalingModel model) {
    switch (model) {
    case ScalingModel::Perpendicular:
        return 1.85f - albedo + 7.0f * std::pow(std::fabs(albedo - 0.8f), 3.0f);
    case ScalingModel::DiffuseSurface:
        return 1.9f - albedo + 3.5f * std::pow(albedo - 0.8f, 2.0f);
    case ScalingModel::SearchLight:
    default:
        return 3.5f + 100.0f * std::pow(albedo - 0.33f, 4.0f);
    }
}

const SkinSample& texel(const std::vector<SkinSample>& image, int width, int height, int x, int y) {
    const int cx = std::clamp(x, 0, width - 1);
    const int cy = std::clamp(y, 0, height - 1);
    return image[static_cast<usize>(cy) * static_cast<usize>(width) + static_cast<usize>(cx)];
}

} // namespace

f32 diffuse_profile(f32 diffusion, f32 radius) {
    const f32 d = positive_or_floor(diffusion, 1e-4f);
    const f32 r = positive_or_floor(radius, 1e-4f);
    const f32 decay = -r / d;
    const f32 numerator = std::exp(decay) + std::exp(decay / 3.0f);
    return numerator / (8.0f * kPi * d * r);
}

Vec3 dipole_reflectance(const Vec3& albedo, const Vec3& diffusion, f32 radius) {
    return Vec3{albedo.x * diffuse_profile(diffusion.x, radius),
                albedo.y * diffuse_profile(diffusion.y, radius),
                albedo.z * diffuse_profile(diffusion.z, radius)};
}

f32 dipole_wrap(f32 ndl, f32 mean_diffusion, f32 light_radius) {
    const f32 travel = positive_or_floor(light_radius, 0.0f);
    const f32 mean_d = finite_or_zero(mean_diffusion);
    f32 wrap = 0.0f;
    if (mean_d > 0.0f) {
        wrap = travel / mean_d;
    }
    wrap = std::clamp(wrap, 0.0f, 1.0f);
    const f32 cosine = std::clamp(finite_or_zero(ndl), -1.0f, 1.0f);
    return std::clamp((cosine + wrap) / (1.0f + wrap), 0.0f, 1.0f);
}

f32 scaling_factor(f32 surface_albedo, ScalingModel model) {
    return std::fmax(component_for_step(std::clamp(finite_or_zero(surface_albedo), 0.0f, 1.0f), model),
                     1.0e-4f);
}

Vec3 scaling_factor(const Vec3& surface_albedo, ScalingModel model) {
    const Vec3 clean = clean_color(surface_albedo);
    return Vec3{scaling_factor(clean.x, model), scaling_factor(clean.y, model),
                scaling_factor(clean.z, model)};
}

Vec3 diffusion_profile_rr(const Vec3& surface_albedo, const Vec3& mean_free_path_mm, f32 radius_mm) {
    const Vec3 albedo = clean_color(surface_albedo);
    const Vec3 l{positive_or_floor(mean_free_path_mm.x, 1e-4f),
                 positive_or_floor(mean_free_path_mm.y, 1e-4f),
                 positive_or_floor(mean_free_path_mm.z, 1e-4f)};
    // The channel's scaling factor sets the effective diffusion length d = l / s, so a higher
    // albedo concentrates the same mean free path into a shorter diffusion distance. Radius 0
    // is the finite limit of the profile, not a special case: that value is the centre tap.
    const Vec3 s = scaling_factor(albedo, ScalingModel::SearchLight);
    const f32 radius = std::fmax(finite_or_zero(radius_mm), 0.0f);
    const f32 inv8pi = 1.0f / (8.0f * kPi);
    const f32 weight[3] = {s.x / l.x, s.y / l.y, s.z / l.z};
    const f32 decay[3] = {-radius * s.x / l.x, -radius * s.y / l.y, -radius * s.z / l.z};
    return Vec3{albedo.x * (std::exp(decay[0]) + std::exp(decay[0] / 3.0f)) * weight[0] * inv8pi,
                albedo.y * (std::exp(decay[1]) + std::exp(decay[1] / 3.0f)) * weight[1] * inv8pi,
                albedo.z * (std::exp(decay[2]) + std::exp(decay[2] / 3.0f)) * weight[2] * inv8pi};
}

Vec3 transmission_profile(const Vec3& surface_albedo, const Vec3& mean_free_path_mm,
                          f32 optical_depth_mm) {
    const Vec3 albedo = clean_color(surface_albedo);
    const Vec3 l{positive_or_floor(mean_free_path_mm.x, 1e-4f),
                 positive_or_floor(mean_free_path_mm.y, 1e-4f),
                 positive_or_floor(mean_free_path_mm.z, 1e-4f)};
    // Transmission uses the perpendicular-entry model: the light ray crosses the slab directly,
    // so the entry-to-exit distance is the optical depth rather than a diffusion length.
    const Vec3 s = scaling_factor(albedo, ScalingModel::Perpendicular);
    const f32 depth = std::fmax(finite_or_zero(optical_depth_mm), 0.0f);
    const Vec3 value{0.25f * albedo.x *
                         (std::exp(-s.x * depth / l.x) + 3.0f * std::exp(-s.x * depth / (3.0f * l.x))),
                     0.25f * albedo.y *
                         (std::exp(-s.y * depth / l.y) + 3.0f * std::exp(-s.y * depth / (3.0f * l.y))),
                     0.25f * albedo.z *
                         (std::exp(-s.z * depth / l.z) + 3.0f * std::exp(-s.z * depth / (3.0f * l.z)))};
    return Vec3{std::fmax(value.x, 0.0f), std::fmax(value.y, 0.0f), std::fmax(value.z, 0.0f)};
}

f32 diffusion_cdf(f32 mean_free_path_mm, f32 radius_mm) {
    const f32 l = positive_or_floor(mean_free_path_mm, 1e-4f);
    const f32 radius = std::fmax(finite_or_zero(radius_mm), 0.0f);
    return std::clamp(
        1.0f - 0.25f * std::exp(-radius / l) - 0.75f * std::exp(-radius / (3.0f * l)), 0.0f, 1.0f);
}

f32 diffusion_radius_from_cdf(f32 mean_free_path_mm, f32 unit_random) {
    const f32 l = positive_or_floor(mean_free_path_mm, 1e-4f);
    const f32 u = std::clamp(finite_or_zero(unit_random), 0.0f, 1.0f);
    if (u <= 1.0e-6f) {
        return 0.0f;
    }
    const f32 target = 1.0f - u;
    const f32 g = 1.0f + 4.0f * target * (2.0f * target + std::sqrt(1.0f + 4.0f * target * target));
    const f32 inv3 = 1.0f / 3.0f;
    const f32 scaled =
        3.0f * std::log((1.0f + std::pow(g, -inv3) + std::pow(g, inv3)) / (4.0f * target));
    return std::fmax(l * scaled, 0.0f);
}

std::vector<KernelTap> build_separable_kernel(const SkinProfile& profile, u32 taps) {
    const u32 non_mirrored = std::clamp<u32>(taps, 2, kMaxTaps);
    const int total = static_cast<int>(non_mirrored) * 2 - 1;
    if (total > 63) {
        return {};
    }
    const Vec3 albedo = clean_color(profile.surface_albedo);
    const Vec3 l{positive_or_floor(profile.mean_free_path_mm.x, 1e-4f),
                 positive_or_floor(profile.mean_free_path_mm.y, 1e-4f),
                 positive_or_floor(profile.mean_free_path_mm.z, 1e-4f)};

    std::vector<f32> offsets(static_cast<usize>(total), 0.0f);
    std::vector<Vec3> weights(static_cast<usize>(total), Vec3{0.0f, 0.0f, 0.0f});

    // Quadratic tap spacing: dense near the centre where the profile has its energy.
    const f32 range = total > 20 ? 3.0f : 2.0f;
    const f32 step = 2.0f * range / static_cast<f32>(total - 1);
    for (int i = 0; i < total; ++i) {
        const f32 o = -range + static_cast<f32>(i) * step;
        const f32 sign = o < 0.0f ? -1.0f : 1.0f;
        offsets[static_cast<usize>(i)] =
            range * sign * std::pow(std::fabs(o), 2.0f) / std::pow(range, 2.0f);
    }
    offsets[static_cast<usize>(total) / 2] = 0.0f;

    const f32 step_scale = 2.0f; // doubles the tap reach so the blur visually matches the profile
    for (f32& offset : offsets) {
        offset *= step_scale;
    }
    offsets[static_cast<usize>(total) / 2] = 0.0f;

    // Tap positions are in millimetres: a fraction of the longest mean free path, in the same
    // quadratic spacing the profile is evaluated with. A tap's weight is its trapezoid area
    // times the diffusion profile at that radius, so the discretized sum is the integral.
    const f32 scatter_radius_mm =
        std::max(std::max(profile.mean_free_path_mm.x, profile.mean_free_path_mm.y),
                 profile.mean_free_path_mm.z);
    for (int i = 0; i < total; ++i) {
        const f32 w0 = i > 0
                           ? std::fabs(offsets[static_cast<usize>(i)] -
                                       offsets[static_cast<usize>(i) - 1])
                           : 0.0f;
        const f32 w1 = i < total - 1
                           ? std::fabs(offsets[static_cast<usize>(i)] -
                                       offsets[static_cast<usize>(i) + 1])
                           : 0.0f;
        const f32 area = (w0 + w1) * 0.5f;
        const f32 radius_mm = std::fabs(offsets[static_cast<usize>(i)]) * scatter_radius_mm;
        const Vec3 curve = diffusion_profile_rr(albedo, l, radius_mm);
        weights[static_cast<usize>(i)] = Vec3{area * curve.x, area * curve.y, area * curve.z};
    }

    // Emit the mirrored half: the centre tap first, then the positive offsets. The blur samples
    // every tap on both sides, so the half-kernel holds half of the total energy.
    std::vector<KernelTap> out;
    out.reserve(non_mirrored);
    out.push_back(KernelTap{0.0f, weights[static_cast<usize>(total) / 2]});
    for (u32 i = 0; i + 1 < non_mirrored; ++i) {
        const usize source = static_cast<usize>(total) / 2 + 1 + i;
        out.push_back(KernelTap{offsets[source] * scatter_radius_mm, weights[source]});
    }

    // Normalize the emitted half so the both-sided application preserves energy.
    Vec3 sum{0.0f, 0.0f, 0.0f};
    for (const KernelTap& tap : out) {
        sum.x += tap.weight.x;
        sum.y += tap.weight.y;
        sum.z += tap.weight.z;
    }
    const f32 inv_sum_x = 1.0f / std::fmax(sum.x, 1.0e-8f);
    const f32 inv_sum_y = 1.0f / std::fmax(sum.y, 1.0e-8f);
    const f32 inv_sum_z = 1.0f / std::fmax(sum.z, 1.0e-8f);
    for (KernelTap& tap : out) {
        tap.weight.x *= inv_sum_x * 0.5f;
        tap.weight.y *= inv_sum_y * 0.5f;
        tap.weight.z *= inv_sum_z * 0.5f;
    }
    return out;
}

std::vector<TransmissionSample> build_transmission_lut(const SkinProfile& profile, u32 size) {
    const u32 count = std::clamp<u32>(size, 1, 1024);
    const f32 unit_scale = std::fmax(profile.world_unit_scale, 1.0e-6f) / 0.1f;
    const f32 inv_unit_scale = 1.0f / unit_scale;
    const Vec3 albedo = clean_color(profile.surface_albedo);
    const Vec3 l{positive_or_floor(profile.mean_free_path_mm.x, 1e-4f),
                 positive_or_floor(profile.mean_free_path_mm.y, 1e-4f),
                 positive_or_floor(profile.mean_free_path_mm.z, 1e-4f)};
    const Vec3 s = scaling_factor(albedo, ScalingModel::SearchLight);
    const Vec3 tint = clean_color(profile.transmission_tint);

    std::vector<TransmissionSample> out;
    out.reserve(count);
    for (u32 i = 0; i < count; ++i) {
        const f32 distance_mm = static_cast<f32>(i) / static_cast<f32>(count) *
                                    (kMaxOpticalDepth * 10.0f) * inv_unit_scale +
                                (kRadiusOffset * 10.0f) * inv_unit_scale;
        // Transmittance through a slab of `distance_mm` for each channel. The albedo/s ratio is
        // the scale the profile carries so the tint only modulates hue.
        const Vec3 value{
            std::fmax(0.25f * albedo.x / s.x *
                          (std::exp(-distance_mm * s.x / l.x) +
                           3.0f * std::exp(-distance_mm * s.x / (3.0f * l.x))),
                      0.0f) *
                tint.x,
            std::fmax(0.25f * albedo.y / s.y *
                          (std::exp(-distance_mm * s.y / l.y) +
                           3.0f * std::exp(-distance_mm * s.y / (3.0f * l.y))),
                      0.0f) *
                tint.y,
            std::fmax(0.25f * albedo.z / s.z *
                          (std::exp(-distance_mm * s.z / l.z) +
                           3.0f * std::exp(-distance_mm * s.z / (3.0f * l.z))),
                      0.0f) *
                tint.z};
        out.push_back(TransmissionSample{value,
                                         std::exp(std::fmax(-distance_mm *
                                                                 std::fmax(profile.extinction_scale, 0.0f),
                                                             -30.0f))});
    }
    out.back() = TransmissionSample{Vec3{0.0f, 0.0f, 0.0f}, 0.0f};
    return out;
}

DualSpecular dual_specular(f32 roughness, f32 opacity, f32 lobe0, f32 lobe1, f32 lobe_mix) {
    const f32 r = std::clamp(finite_or_zero(roughness), 0.0f, 1.0f);
    const f32 fade = std::clamp((finite_or_zero(opacity) - 0.10f) * 10.0f, 0.0f, 1.0f);
    const f32 r0 = std::clamp(finite_or_zero(lobe0), 0.0f, 1.0f) * kMaxDualSpecRoughness;
    const f32 r1 = std::clamp(finite_or_zero(lobe1), 0.0f, 1.0f) * kMaxDualSpecRoughness;
    return DualSpecular{std::fmax(r * std::lerp(1.0f, r0, fade), 0.02f),
                        r * std::lerp(1.0f, r1, fade),
                        std::clamp(finite_or_zero(lobe_mix), 0.0f, 1.0f)};
}

std::vector<SkinSample> separable_blur(const std::vector<SkinSample>& input, int width, int height,
                                      const std::vector<KernelTap>& kernel, Vec2 direction,
                                      f32 scale_px_per_mm, f32 strength,
                                      const Vec3& boundary_color_bleed, f32 depth_falloff) {
    std::vector<SkinSample> out;
    if (width <= 0 || height <= 0 || kernel.empty() ||
        input.size() != static_cast<usize>(width) * static_cast<usize>(height)) {
        return out;
    }
    const f32 length2 = dot(direction, direction);
    if (!(length2 > 1.0e-8f)) {
        return input;
    }
    const Vec2 dir{direction.x / std::sqrt(length2), direction.y / std::sqrt(length2)};
    const Vec3 bleed = clean_color(boundary_color_bleed);
    const f32 reach = std::fmax(scale_px_per_mm, 0.0f) * std::fmax(strength, 0.0f);

    out.resize(input.size());
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const SkinSample centre = texel(input, width, height, x, y);
            SkinSample result = centre;
            if (centre.profile_id == 0) {
                continue;
            }
            Vec3 colour{0.0f, 0.0f, 0.0f};
            Vec3 divisor{1.0e-8f, 1.0e-8f, 1.0e-8f};
            colour += centre.colour * kernel.front().weight;
            divisor += kernel.front().weight;
            for (usize i = 1; i < kernel.size(); ++i) {
                const f32 offset = kernel[i].offset_mm * reach;
                // Both sides share one tap weight, so the pair contributes
                // weight * (left colour + right colour) and weight * (left mask + right mask).
                Vec3 mask_sum{0.0f, 0.0f, 0.0f};
                Vec3 weighted_sum{0.0f, 0.0f, 0.0f};
                for (int side = -1; side <= 1; side += 2) {
                    const int sx = x + static_cast<int>(
                                          std::lround(dir.x * offset * static_cast<f32>(side)));
                    const int sy = y + static_cast<int>(
                                          std::lround(dir.y * offset * static_cast<f32>(side)));
                    if (sx < 0 || sy < 0 || sx >= width || sy >= height) {
                        continue;
                    }
                    const SkinSample sample = texel(input, width, height, sx, sy);
                    if (sample.profile_id == 0) {
                        continue;
                    }
                    // A sample from another profile only contributes its bleed tint, so a
                    // silhouette cannot shift the skin's hue.
                    const Vec3 tint = sample.profile_id == centre.profile_id ? Vec3{1.0f, 1.0f, 1.0f}
                                                                            : bleed;
                    f32 keep = 1.0f;
                    if (depth_falloff > 0.0f) {
                        const f32 jump = std::fabs(centre.depth - sample.depth);
                        keep = std::clamp(depth_falloff / std::fmax(jump, 1.0e-6f), 0.0f, 1.0f);
                    }
                    mask_sum.x += keep * tint.x;
                    mask_sum.y += keep * tint.y;
                    mask_sum.z += keep * tint.z;
                    weighted_sum.x += sample.colour.x * keep * tint.x;
                    weighted_sum.y += sample.colour.y * keep * tint.y;
                    weighted_sum.z += sample.colour.z * keep * tint.z;
                }
                colour.x += kernel[i].weight.x * weighted_sum.x;
                colour.y += kernel[i].weight.y * weighted_sum.y;
                colour.z += kernel[i].weight.z * weighted_sum.z;
                divisor.x += kernel[i].weight.x * mask_sum.x;
                divisor.y += kernel[i].weight.y * mask_sum.y;
                divisor.z += kernel[i].weight.z * mask_sum.z;
            }
            result.colour =
                Vec3{colour.x / divisor.x, colour.y / divisor.y, colour.z / divisor.z};
            out[static_cast<usize>(y) * static_cast<usize>(width) + static_cast<usize>(x)] = result;
        }
    }
    return out;
}

f32 encode_world_unit_scale(f32 world_unit_scale) {
    return std::clamp(finite_or_zero(world_unit_scale), 0.0f, 1.0f) * 0.02f;
}

f32 decode_world_unit_scale(f32 encoded) {
    return std::clamp(finite_or_zero(encoded), 0.0f, 1.0f) * 50.0f;
}

Vec3 encode_mean_free_path(const Vec3& mean_free_path_mm) {
    return clean_color(mean_free_path_mm) * 0.002f;
}

Vec3 decode_mean_free_path(const Vec3& encoded) {
    return clean_color(encoded) * 500.0f;
}

f32 encode_scattering_distribution(f32 anisotropy) {
    return std::clamp(finite_or_zero(anisotropy), -1.0f, 1.0f) * 0.5f + 0.5f;
}

f32 decode_scattering_distribution(f32 encoded) {
    return std::clamp(finite_or_zero(encoded), 0.0f, 1.0f) * 2.0f - 1.0f;
}

f32 encode_extinction_scale(f32 extinction_scale) {
    return std::fmax(finite_or_zero(extinction_scale), 0.0f) * 0.01f;
}

f32 decode_extinction_scale(f32 encoded) {
    return std::fmax(finite_or_zero(encoded), 0.0f) * 100.0f;
}

} // namespace whale::amber

// ==== Sepia.cpp (merged into PostReference) ====


namespace whale::sepia {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 saturate(f32 value) { return std::clamp(finite_or_zero(value), 0.0f, 1.0f); }

} // namespace

Vec3 sepia_color(const Vec3& color) {
    const f32 r = finite_or_zero(color.x);
    const f32 g = finite_or_zero(color.y);
    const f32 b = finite_or_zero(color.z);
    return Vec3{saturate(0.393f * r + 0.769f * g + 0.189f * b),
                saturate(0.349f * r + 0.686f * g + 0.168f * b),
                saturate(0.272f * r + 0.534f * g + 0.131f * b)};
}

Vec3 toned_color(const Vec3& color, f32 intensity) {
    const f32 amount = saturate(intensity);
    if (amount <= 0.0f) {
        return Vec3{saturate(color.x), saturate(color.y), saturate(color.z)};
    }
    const Vec3 sepia = sepia_color(color);
    const Vec3 clean{saturate(color.x), saturate(color.y), saturate(color.z)};
    return clean + (sepia - clean) * amount;
}

void apply_sepia(std::vector<Vec3>& image, int width, int height, f32 intensity) {
    if (width <= 0 || height <= 0 ||
        image.size() != static_cast<usize>(width) * static_cast<usize>(height)) {
        return;
    }
    for (Vec3& pixel : image) {
        pixel = toned_color(pixel, intensity);
    }
}

} // namespace whale::sepia

// ==== Equalize.cpp (merged into PostReference) ====


namespace whale::equalize {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 saturate(f32 value) { return std::clamp(finite_or_zero(value), 0.0f, 1.0f); }

f32 luminance_of(const Vec3& color) {
    return saturate(0.2126f * finite_or_zero(color.x) + 0.7152f * finite_or_zero(color.y) +
                    0.0722f * finite_or_zero(color.z));
}

int bin_of(f32 lum) {
    const int bin = static_cast<int>(saturate(lum) * static_cast<f32>(kHistogramBins));
    return std::min(bin, kHistogramBins - 1);
}

} // namespace

std::array<f32, kHistogramBins> luminance_cdf(const std::vector<Vec3>& image) {
    std::array<f32, kHistogramBins> cdf{};
    cdf.fill(0.0f);
    if (image.empty()) {
        return cdf;
    }
    std::array<u32, kHistogramBins> counts{};
    counts.fill(0);
    for (const Vec3& pixel : image) {
        counts[static_cast<usize>(bin_of(luminance_of(pixel)))] += 1;
    }
    f32 running = 0.0f;
    const f32 total = static_cast<f32>(image.size());
    for (int bin = 0; bin < kHistogramBins; ++bin) {
        running += static_cast<f32>(counts[static_cast<usize>(bin)]) / total;
        cdf[static_cast<usize>(bin)] = running;
    }
    return cdf;
}

f32 equalized_luminance(f32 lum, const std::array<f32, kHistogramBins>& cdf) {
    return cdf[static_cast<usize>(bin_of(lum))];
}

void apply_equalize(std::vector<Vec3>& image, int width, int height) {
    if (width <= 0 || height <= 0 ||
        image.size() != static_cast<usize>(width) * static_cast<usize>(height)) {
        return;
    }
    const std::array<f32, kHistogramBins> cdf = luminance_cdf(image);
    for (Vec3& pixel : image) {
        const Vec3 clean{saturate(pixel.x), saturate(pixel.y), saturate(pixel.z)};
        const f32 lum = luminance_of(clean);
        const f32 mapped = equalized_luminance(lum, cdf);
        if (!(lum > 1e-6f)) {
            pixel = Vec3{mapped, mapped, mapped};
        } else {
            pixel = clean * (mapped / lum);
        }
    }
}

} // namespace whale::equalize

// ==== Vibrance.cpp (merged into PostReference) ====


namespace whale::vibrance {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 saturate(f32 value) { return std::clamp(finite_or_zero(value), 0.0f, 1.0f); }

} // namespace

Hsl rgb_to_hsl(const Vec3& color) {
    const f32 r = saturate(color.x);
    const f32 g = saturate(color.y);
    const f32 b = saturate(color.z);
    const f32 maximum = std::max({r, g, b});
    const f32 minimum = std::min({r, g, b});
    const f32 lightness = (maximum + minimum) * 0.5f;
    const f32 delta = maximum - minimum;
    if (!(delta > 0.0f)) {
        return Hsl{0.0f, 0.0f, lightness};
    }
    const f32 denominator = 1.0f - std::abs(2.0f * lightness - 1.0f);
    const f32 saturation = denominator > 0.0f ? delta / denominator : 0.0f;

    f32 hue = 0.0f;
    if (maximum == r) {
        hue = 60.0f * std::fmod((g - b) / delta, 6.0f);
    } else if (maximum == g) {
        hue = 60.0f * ((b - r) / delta + 2.0f);
    } else {
        hue = 60.0f * ((r - g) / delta + 4.0f);
    }
    if (hue < 0.0f) {
        hue += 360.0f;
    }
    return Hsl{hue, saturate(saturation), lightness};
}

Vec3 hsl_to_rgb(const Hsl& hsl) {
    const f32 saturation = saturate(hsl.saturation);
    const f32 lightness = saturate(hsl.lightness);
    const f32 chroma = (1.0f - std::abs(2.0f * lightness - 1.0f)) * saturation;
    f32 hue = std::fmod(finite_or_zero(hsl.hue), 360.0f);
    if (hue < 0.0f) {
        hue += 360.0f;
    }
    const f32 sector = hue / 60.0f;
    const f32 x = chroma * (1.0f - std::abs(std::fmod(sector, 2.0f) - 1.0f));

    f32 r1 = 0.0f;
    f32 g1 = 0.0f;
    f32 b1 = 0.0f;
    if (sector >= 0.0f && sector < 1.0f) {
        r1 = chroma; g1 = x;
    } else if (sector < 2.0f) {
        r1 = x; g1 = chroma;
    } else if (sector < 3.0f) {
        g1 = chroma; b1 = x;
    } else if (sector < 4.0f) {
        g1 = x; b1 = chroma;
    } else if (sector < 5.0f) {
        r1 = x; b1 = chroma;
    } else {
        r1 = chroma; b1 = x;
    }
    const f32 m = lightness - chroma * 0.5f;
    return Vec3{saturate(r1 + m), saturate(g1 + m), saturate(b1 + m)};
}

Vec3 apply_vibrance(const Vec3& color, f32 amount) {
    const Hsl hsl = rgb_to_hsl(color);
    const f32 dose = finite_or_zero(amount);
    f32 scale = 1.0f;
    if (dose >= 0.0f) {
        scale = 1.0f + dose * (1.0f - hsl.saturation);
    } else {
        scale = std::max(1.0f + dose, 0.0f);
    }
    Hsl adjusted = hsl;
    adjusted.saturation = saturate(hsl.saturation * scale);
    return hsl_to_rgb(adjusted);
}

void apply_vibrance_image(std::vector<Vec3>& image, int width, int height, f32 amount) {
    if (width <= 0 || height <= 0 ||
        image.size() != static_cast<usize>(width) * static_cast<usize>(height)) {
        return;
    }
    for (Vec3& pixel : image) {
        pixel = apply_vibrance(pixel, amount);
    }
}

} // namespace whale::vibrance

// ==== Wash.cpp (merged into PostReference) ====


namespace whale::wash {
namespace {

int clamp_index(int value, int extent) { return std::clamp(value, 0, extent - 1); }

const Vec3& texel(const std::vector<Vec3>& image, int width, int height, int x, int y) {
    const int cx = clamp_index(x, width);
    const int cy = clamp_index(y, height);
    return image[static_cast<usize>(cy) * static_cast<usize>(width) + static_cast<usize>(cx)];
}

} // namespace

Vec3 kuwahara_pixel(const std::vector<Vec3>& image, int width, int height, int x, int y, int radius) {
    if (width <= 0 || height <= 0 ||
        image.size() != static_cast<usize>(width) * static_cast<usize>(height)) {
        return Vec3{0.0f, 0.0f, 0.0f};
    }
    const int cx = clamp_index(x, width);
    const int cy = clamp_index(y, height);
    if (radius < 1) {
        return texel(image, width, height, cx, cy);
    }

    Vec3 best_mean{0.0f, 0.0f, 0.0f};
    f64 best_variance = std::numeric_limits<f64>::infinity();
    // Quadrant order: top-left, top-right, bottom-left, bottom-right.
    for (int quadrant = 0; quadrant < 4; ++quadrant) {
        const int x_begin = (quadrant % 2 == 0) ? -radius : 0;
        const int x_end = (quadrant % 2 == 0) ? 0 : radius;
        const int y_begin = (quadrant < 2) ? -radius : 0;
        const int y_end = (quadrant < 2) ? 0 : radius;

        Vec3 sum{0.0f, 0.0f, 0.0f};
        Vec3 squared_sum{0.0f, 0.0f, 0.0f};
        f64 count = 0.0;
        for (int dy = y_begin; dy <= y_end; ++dy) {
            for (int dx = x_begin; dx <= x_end; ++dx) {
                const Vec3& pixel = texel(image, width, height, cx + dx, cy + dy);
                sum += pixel;
                squared_sum += Vec3{pixel.x * pixel.x, pixel.y * pixel.y, pixel.z * pixel.z};
                count += 1.0;
            }
        }
        const Vec3 mean = sum / static_cast<f32>(count);
        const f64 variance =
            std::max(0.0, static_cast<f64>(squared_sum.x) / count - static_cast<f64>(mean.x) * mean.x) +
            std::max(0.0, static_cast<f64>(squared_sum.y) / count - static_cast<f64>(mean.y) * mean.y) +
            std::max(0.0, static_cast<f64>(squared_sum.z) / count - static_cast<f64>(mean.z) * mean.z);
        if (variance < best_variance) {
            best_variance = variance;
            best_mean = mean;
        }
    }
    return best_mean;
}

void kuwahara_filter(std::vector<Vec3>& image, int width, int height, int radius) {
    if (radius < 1 || width <= 0 || height <= 0 ||
        image.size() != static_cast<usize>(width) * static_cast<usize>(height)) {
        return;
    }
    const std::vector<Vec3> source = image;
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            image[static_cast<usize>(y) * static_cast<usize>(width) + static_cast<usize>(x)] =
                kuwahara_pixel(source, width, height, x, y, radius);
        }
    }
}

} // namespace whale::wash

// ==== Parchment.cpp (merged into PostReference) ====


namespace whale::parchment {
namespace {

bool fail(Error* error, ErrorCode code, usize offset) {
    if (error != nullptr) {
        error->code = code;
        error->offset = offset;
    }
    return false;
}

void append_utf8(std::string& out, u32 code_point) {
    if (code_point < 0x80u) {
        out.push_back(static_cast<char>(code_point));
    } else if (code_point < 0x800u) {
        out.push_back(static_cast<char>(0xC0u | (code_point >> 6)));
        out.push_back(static_cast<char>(0x80u | (code_point & 0x3Fu)));
    } else if (code_point < 0x10000u) {
        out.push_back(static_cast<char>(0xE0u | (code_point >> 12)));
        out.push_back(static_cast<char>(0x80u | ((code_point >> 6) & 0x3Fu)));
        out.push_back(static_cast<char>(0x80u | (code_point & 0x3Fu)));
    } else {
        out.push_back(static_cast<char>(0xF0u | (code_point >> 18)));
        out.push_back(static_cast<char>(0x80u | ((code_point >> 12) & 0x3Fu)));
        out.push_back(static_cast<char>(0x80u | ((code_point >> 6) & 0x3Fu)));
        out.push_back(static_cast<char>(0x80u | (code_point & 0x3Fu)));
    }
}

struct Parser {
    std::string_view text;
    Error* error = nullptr;
    usize pos = 0;
    u32 depth = 0;

    [[nodiscard]] bool at_end() const { return pos >= text.size(); }

    void skip_ws() {
        while (!at_end() && (text[pos] == ' ' || text[pos] == '\t' || text[pos] == '\n' ||
                             text[pos] == '\r')) {
            ++pos;
        }
    }

    bool consume(char expected) {
        if (!at_end() && text[pos] == expected) {
            ++pos;
            return true;
        }
        return false;
    }

    bool parse_literal(std::string_view word) {
        const usize start = pos;
        if (text.substr(pos, word.size()) == word) {
            pos += word.size();
            return true;
        }
        return fail(error, ErrorCode::UnexpectedChar, start);
    }

    bool parse_hex4(u32& out) {
        if (pos + 4 > text.size()) {
            return fail(error, ErrorCode::UnexpectedEnd, pos);
        }
        u32 value = 0;
        for (int i = 0; i < 4; ++i) {
            const char c = text[pos++];
            value <<= 4;
            if (c >= '0' && c <= '9') {
                value |= static_cast<u32>(c - '0');
            } else if (c >= 'a' && c <= 'f') {
                value |= static_cast<u32>(c - 'a' + 10);
            } else if (c >= 'A' && c <= 'F') {
                value |= static_cast<u32>(c - 'A' + 10);
            } else {
                return fail(error, ErrorCode::InvalidEscape, pos - 1);
            }
        }
        out = value;
        return true;
    }

    bool parse_string(std::string& out) {
        // Precondition: text[pos] == '"'.
        ++pos;
        while (true) {
            if (at_end()) {
                return fail(error, ErrorCode::UnexpectedEnd, pos);
            }
            const unsigned char c = static_cast<unsigned char>(text[pos]);
            if (c == '"') {
                ++pos;
                return true;
            }
            if (c == '\\') {
                const usize escape_offset = pos;
                ++pos;
                if (at_end()) {
                    return fail(error, ErrorCode::UnexpectedEnd, pos);
                }
                const char esc = text[pos++];
                switch (esc) {
                    case '"': out.push_back('"'); break;
                    case '\\': out.push_back('\\'); break;
                    case '/': out.push_back('/'); break;
                    case 'b': out.push_back('\b'); break;
                    case 'f': out.push_back('\f'); break;
                    case 'n': out.push_back('\n'); break;
                    case 'r': out.push_back('\r'); break;
                    case 't': out.push_back('\t'); break;
                    case 'u': {
                        u32 code_point = 0;
                        if (!parse_hex4(code_point)) {
                            return false;
                        }
                        if (code_point >= 0xD800u && code_point <= 0xDBFFu) {
                            // High surrogate: a low one must follow.
                            if (pos + 1 >= text.size() || text[pos] != '\\' || text[pos + 1] != 'u') {
                                return fail(error, ErrorCode::LoneSurrogate, escape_offset);
                            }
                            pos += 2;
                            u32 low = 0;
                            if (!parse_hex4(low)) {
                                return false;
                            }
                            if (low < 0xDC00u || low > 0xDFFFu) {
                                return fail(error, ErrorCode::LoneSurrogate, escape_offset);
                            }
                            code_point = 0x10000u + ((code_point - 0xD800u) << 10) + (low - 0xDC00u);
                        } else if (code_point >= 0xDC00u && code_point <= 0xDFFFu) {
                            return fail(error, ErrorCode::LoneSurrogate, escape_offset);
                        }
                        append_utf8(out, code_point);
                        break;
                    }
                    default:
                        return fail(error, ErrorCode::InvalidEscape, pos - 1);
                }
                continue;
            }
            if (c < 0x20u) {
                return fail(error, ErrorCode::ControlChar, pos);
            }
            out.push_back(static_cast<char>(c));
            ++pos;
        }
    }

    bool parse_number(f64& out) {
        const usize start = pos;
        consume('-');
        if (at_end() || text[pos] < '0' || text[pos] > '9') {
            return fail(error, ErrorCode::InvalidNumber, pos);
        }
        if (text[pos] == '0') {
            ++pos;
            if (!at_end() && text[pos] >= '0' && text[pos] <= '9') {
                return fail(error, ErrorCode::InvalidNumber, pos);
            }
        } else {
            while (!at_end() && text[pos] >= '0' && text[pos] <= '9') {
                ++pos;
            }
        }
        if (!at_end() && text[pos] == '.') {
            ++pos;
            if (at_end() || text[pos] < '0' || text[pos] > '9') {
                return fail(error, ErrorCode::InvalidNumber, pos);
            }
            while (!at_end() && text[pos] >= '0' && text[pos] <= '9') {
                ++pos;
            }
        }
        if (!at_end() && (text[pos] == 'e' || text[pos] == 'E')) {
            ++pos;
            if (!at_end() && (text[pos] == '+' || text[pos] == '-')) {
                ++pos;
            }
            if (at_end() || text[pos] < '0' || text[pos] > '9') {
                return fail(error, ErrorCode::InvalidNumber, pos);
            }
            while (!at_end() && text[pos] >= '0' && text[pos] <= '9') {
                ++pos;
            }
        }
        const std::string token(text.substr(start, pos - start));
        char* end_ptr = nullptr;
        const double value = std::strtod(token.c_str(), &end_ptr);
        if (end_ptr != token.c_str() + token.size() || !std::isfinite(value)) {
            return fail(error, ErrorCode::InvalidNumber, start);
        }
        out = value;
        return true;
    }

    bool parse_value(Value& out) {
        skip_ws();
        if (at_end()) {
            return fail(error, ErrorCode::UnexpectedEnd, pos);
        }
        const char c = text[pos];
        if (c == 'n') {
            if (!parse_literal("null")) {
                return false;
            }
            out = Value::null();
            return true;
        }
        if (c == 't') {
            if (!parse_literal("true")) {
                return false;
            }
            out = Value::boolean(true);
            return true;
        }
        if (c == 'f') {
            if (!parse_literal("false")) {
                return false;
            }
            out = Value::boolean(false);
            return true;
        }
        if (c == '"') {
            std::string parsed;
            if (!parse_string(parsed)) {
                return false;
            }
            out = Value::string(std::move(parsed));
            return true;
        }
        if (c == '[' || c == '{') {
            if (depth >= kMaxParseDepth) {
                return fail(error, ErrorCode::TooDeep, pos);
            }
            ++depth;
            const bool is_array = c == '[';
            ++pos;
            skip_ws();
            if (consume(is_array ? ']' : '}')) {
                --depth;
                out = is_array ? Value::array(Value::Array{}) : Value::object(Value::Object{});
                return true;
            }
            Value::Array array;
            Value::Object object;
            while (true) {
                if (is_array) {
                    Value element;
                    if (!parse_value(element)) {
                        return false;
                    }
                    array.push_back(std::move(element));
                } else {
                    skip_ws();
                    if (at_end() || text[pos] != '"') {
                        return fail(error, ErrorCode::UnexpectedChar, pos);
                    }
                    std::string key;
                    if (!parse_string(key)) {
                        return false;
                    }
                    skip_ws();
                    if (at_end() || text[pos] != ':') {
                        return fail(error, ErrorCode::UnexpectedChar, pos);
                    }
                    ++pos;
                    Value element;
                    if (!parse_value(element)) {
                        return false;
                    }
                    bool replaced = false;
                    for (auto& entry : object) {
                        if (entry.first == key) {
                            entry.second = std::move(element);
                            replaced = true;
                            break;
                        }
                    }
                    if (!replaced) {
                        object.emplace_back(std::move(key), std::move(element));
                    }
                }
                skip_ws();
                if (consume(is_array ? ']' : '}')) {
                    break;
                }
                if (at_end() || text[pos] != ',') {
                    return fail(error, ErrorCode::UnexpectedChar, pos);
                }
                ++pos;
            }
            --depth;
            out = is_array ? Value::array(std::move(array)) : Value::object(std::move(object));
            return true;
        }
        if (c == '-' || (c >= '0' && c <= '9')) {
            f64 number = 0.0;
            if (!parse_number(number)) {
                return false;
            }
            out = Value::number(number);
            return true;
        }
        return fail(error, ErrorCode::UnexpectedChar, pos);
    }
};

std::string format_number(f64 value) {
    if (!std::isfinite(value)) {
        return "null";
    }
    if (value == std::trunc(value) && std::abs(value) < 9007199254740992.0) {
        return std::to_string(static_cast<long long>(value));
    }
    char buffer[64];
    const auto result = std::to_chars(buffer, buffer + sizeof(buffer), value);
    if (result.ec == std::errc()) {
        return std::string(buffer, result.ptr);
    }
    std::snprintf(buffer, sizeof(buffer), "%.17g", value);
    return buffer;
}

void write_escaped(std::string& out, std::string_view text) {
    out.push_back('"');
    for (const unsigned char c : text) {
        switch (c) {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\b': out += "\\b"; break;
            case '\f': out += "\\f"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default:
                if (c < 0x20u) {
                    char buffer[8];
                    std::snprintf(buffer, sizeof(buffer), "\\u%04x", c);
                    out += buffer;
                } else {
                    out.push_back(static_cast<char>(c));
                }
        }
    }
    out.push_back('"');
}

void write_value(std::string& out, const Value& value, int indent_step, int level) {
    switch (value.kind()) {
        case Kind::Null:
            out += "null";
            return;
        case Kind::Bool:
            out += value.as_bool() ? "true" : "false";
            return;
        case Kind::Number:
            out += format_number(value.as_number());
            return;
        case Kind::String:
            write_escaped(out, value.as_string());
            return;
        case Kind::Array: {
            const Value::Array& array = value.as_array();
            if (array.empty()) {
                out += "[]";
                return;
            }
            out.push_back('[');
            for (usize i = 0; i < array.size(); ++i) {
                if (i > 0) {
                    out.push_back(',');
                }
                if (indent_step > 0) {
                    out.push_back('\n');
                    out.append(static_cast<usize>((level + 1) * indent_step), ' ');
                }
                write_value(out, array[i], indent_step, level + 1);
            }
            if (indent_step > 0) {
                out.push_back('\n');
                out.append(static_cast<usize>(level * indent_step), ' ');
            }
            out.push_back(']');
            return;
        }
        case Kind::Object: {
            const Value::Object& object = value.as_object();
            if (object.empty()) {
                out += "{}";
                return;
            }
            out.push_back('{');
            for (usize i = 0; i < object.size(); ++i) {
                if (i > 0) {
                    out.push_back(',');
                }
                if (indent_step > 0) {
                    out.push_back('\n');
                    out.append(static_cast<usize>((level + 1) * indent_step), ' ');
                }
                write_escaped(out, object[i].first);
                out.push_back(':');
                if (indent_step > 0) {
                    out.push_back(' ');
                }
                write_value(out, object[i].second, indent_step, level + 1);
            }
            if (indent_step > 0) {
                out.push_back('\n');
                out.append(static_cast<usize>(level * indent_step), ' ');
            }
            out.push_back('}');
            return;
        }
    }
}

} // namespace

bool Value::push(Value value) {
    if (!is_array()) {
        return false;
    }
    std::get<Array>(storage_).push_back(std::move(value));
    return true;
}

bool Value::set(std::string key, Value value) {
    if (!is_object()) {
        return false;
    }
    Object& object = std::get<Object>(storage_);
    for (auto& entry : object) {
        if (entry.first == key) {
            entry.second = std::move(value);
            return true;
        }
    }
    object.emplace_back(std::move(key), std::move(value));
    return true;
}

const Value* Value::find(std::string_view key) const {
    if (!is_object()) {
        return nullptr;
    }
    for (const auto& entry : as_object()) {
        if (entry.first == key) {
            return &entry.second;
        }
    }
    return nullptr;
}

Value* Value::find(std::string_view key) {
    if (!is_object()) {
        return nullptr;
    }
    for (auto& entry : std::get<Object>(storage_)) {
        if (entry.first == key) {
            return &entry.second;
        }
    }
    return nullptr;
}

bool Value::operator==(const Value& other) const { return storage_ == other.storage_; }

std::optional<Value> parse(std::string_view text, Error* error) {
    if (error != nullptr) {
        *error = Error{};
    }
    Parser parser{text, error};
    Value value;
    if (!parser.parse_value(value)) {
        return std::nullopt;
    }
    parser.skip_ws();
    if (!parser.at_end()) {
        fail(error, ErrorCode::TrailingData, parser.pos);
        return std::nullopt;
    }
    return value;
}

std::string serialize(const Value& value, int indent_step) {
    std::string out;
    write_value(out, value, std::max(indent_step, 0), 0);
    return out;
}

} // namespace whale::parchment

// ==== Bayer.cpp (merged into PostReference) ====


namespace whale::bayer {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 saturate(f32 value) { return std::clamp(finite_or_zero(value), 0.0f, 1.0f); }

int clamped_size(int matrix_size) {
    if (matrix_size != 2 && matrix_size != 4 && matrix_size != 8 && matrix_size != 16) {
        return 4;
    }
    return matrix_size;
}

// Builds the Bayer rank matrix for `size` (power of two) by the standard
// quadrant recursion: M2 = [[0,2],[3,1]], and doubling wraps 4*M with
// quadrant offsets [[0,2],[3,1]] * ... scaled by the old dimension.
std::vector<int> build_matrix(int size) {
    std::vector<int> matrix{0, 2, 3, 1}; // 2x2
    int current = 2;
    while (current < size) {
        const int next = current * 2;
        std::vector<int> grown(static_cast<usize>(next * next));
        for (int y = 0; y < next; ++y) {
            for (int x = 0; x < next; ++x) {
                const int source_x = x % current;
                const int source_y = y % current;
                const int base = matrix[static_cast<usize>(source_y * current + source_x)];
                const bool right = x >= current;
                const bool bottom = y >= current;
                // Quadrant offsets are the absolute constants [[0,2],[3,1]]:
                // ranks stay a permutation of 0..next^2-1 at every doubling.
                int offset = 0;
                if (right && bottom) {
                    offset = 1;
                } else if (right) {
                    offset = 2;
                } else if (bottom) {
                    offset = 3;
                }
                grown[static_cast<usize>(y * next + x)] = 4 * base + offset;
            }
        }
        matrix = std::move(grown);
        current = next;
    }
    return matrix;
}

int wrapped(int value, int size) {
    int result = value % size;
    if (result < 0) {
        result += size;
    }
    return result;
}

} // namespace

f32 threshold_at(int x, int y, int matrix_size) {
    const int size = clamped_size(matrix_size);
    const std::vector<int> matrix = build_matrix(size);
    const int rank = matrix[static_cast<usize>(wrapped(y, size) * size + wrapped(x, size))];
    const f32 cells = static_cast<f32>(size * size);
    return (static_cast<f32>(rank) + 0.5f) / cells;
}

f32 dithered_quantize(f32 value, int levels, f32 threshold) {
    const f32 clean_value = saturate(value);
    if (levels < 2) {
        return clean_value;
    }
    const int steps = std::min(levels, 4096);
    const f32 top = static_cast<f32>(steps - 1);
    const f32 offset = (saturate(threshold) - 0.5f) / top;
    const f32 dithered = saturate(clean_value + offset);
    return std::floor(dithered * top + 0.5f) / top;
}

void apply_dithered_posterize(std::vector<Vec3>& image, int width, int height, int levels,
                              int matrix_size) {
    if (width <= 0 || height <= 0 ||
        image.size() != static_cast<usize>(width) * static_cast<usize>(height)) {
        return;
    }
    const int size = clamped_size(matrix_size);
    const std::vector<int> matrix = build_matrix(size);
    const f32 cells = static_cast<f32>(size * size);
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const int rank = matrix[static_cast<usize>((y % size) * size + (x % size))];
            const f32 threshold = (static_cast<f32>(rank) + 0.5f) / cells;
            Vec3& pixel = image[static_cast<usize>(y) * static_cast<usize>(width) + static_cast<usize>(x)];
            pixel = Vec3{dithered_quantize(pixel.x, levels, threshold),
                         dithered_quantize(pixel.y, levels, threshold),
                         dithered_quantize(pixel.z, levels, threshold)};
        }
    }
}

} // namespace whale::bayer

// ==== Emboss.cpp (merged into PostReference) ====


namespace whale::emboss {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 saturate(f32 value) { return std::clamp(finite_or_zero(value), 0.0f, 1.0f); }

const Vec3& texel(const std::vector<Vec3>& image, int width, int height, int x, int y) {
    const int cx = std::clamp(x, 0, width - 1);
    const int cy = std::clamp(y, 0, height - 1);
    return image[static_cast<usize>(cy) * static_cast<usize>(width) + static_cast<usize>(cx)];
}

bool usable(const std::vector<Vec3>& image, int width, int height) {
    return width > 0 && height > 0 &&
           image.size() == static_cast<usize>(width) * static_cast<usize>(height);
}

} // namespace

Kernel3 emboss_kernel(f32 angle_radians, f32 strength) {
    const f32 angle = finite_or_zero(angle_radians);
    const f32 gain = finite_or_zero(strength);
    const f32 dir_x = std::cos(angle);
    const f32 dir_y = std::sin(angle);
    Kernel3 kernel{};
    kernel.fill(0.0f);
    for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
            if (dx == 0 && dy == 0) {
                continue;
            }
            const f32 length = std::sqrt(static_cast<f32>(dx * dx + dy * dy));
            const f32 alignment =
                (static_cast<f32>(dx) * dir_x + static_cast<f32>(dy) * dir_y) / length;
            kernel[static_cast<usize>((dy + 1) * 3 + (dx + 1))] = -gain * alignment / length;
        }
    }
    return kernel;
}

Vec3 convolve_pixel(const std::vector<Vec3>& image, int width, int height, int x, int y,
                    const Kernel3& kernel, f32 scale, f32 bias) {
    if (!usable(image, width, height)) {
        return Vec3{0.0f, 0.0f, 0.0f};
    }
    Vec3 sum{0.0f, 0.0f, 0.0f};
    for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
            const f32 weight = finite_or_zero(kernel[static_cast<usize>((dy + 1) * 3 + (dx + 1))]);
            sum += texel(image, width, height, x + dx, y + dy) * weight;
        }
    }
    const f32 gain = finite_or_zero(scale);
    const f32 lift = finite_or_zero(bias);
    return Vec3{saturate(sum.x * gain + lift), saturate(sum.y * gain + lift),
                saturate(sum.z * gain + lift)};
}

void apply_convolution(std::vector<Vec3>& image, int width, int height, const Kernel3& kernel,
                       f32 scale, f32 bias) {
    if (!usable(image, width, height)) {
        return;
    }
    const std::vector<Vec3> source = image;
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            image[static_cast<usize>(y) * static_cast<usize>(width) + static_cast<usize>(x)] =
                convolve_pixel(source, width, height, x, y, kernel, scale, bias);
        }
    }
}

void apply_emboss(std::vector<Vec3>& image, int width, int height, f32 angle_radians, f32 strength,
                  f32 bias) {
    apply_convolution(image, width, height, emboss_kernel(angle_radians, strength), 1.0f, bias);
}

} // namespace whale::emboss

// ==== Eclipse.cpp (merged into PostReference) ====


namespace whale::eclipse {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 saturate(f32 value) { return std::clamp(finite_or_zero(value), 0.0f, 1.0f); }

} // namespace

f32 solarize_value(f32 value, f32 threshold, f32 amount) {
    const f32 v = saturate(value);
    const f32 knee = saturate(threshold);
    const f32 dose = saturate(amount);
    if (dose <= 0.0f) {
        return v;
    }
    const f32 solarized = v < knee ? v : 1.0f - v;
    return v + (solarized - v) * dose;
}

Vec3 solarize_color(const Vec3& color, f32 threshold, f32 amount) {
    return Vec3{solarize_value(color.x, threshold, amount), solarize_value(color.y, threshold, amount),
                solarize_value(color.z, threshold, amount)};
}

void apply_solarize(std::vector<Vec3>& image, int width, int height, f32 threshold, f32 amount) {
    if (width <= 0 || height <= 0 ||
        image.size() != static_cast<usize>(width) * static_cast<usize>(height)) {
        return;
    }
    for (Vec3& pixel : image) {
        pixel = solarize_color(pixel, threshold, amount);
    }
}

} // namespace whale::eclipse

// ==== Umbra.cpp (merged into PostReference) ====


namespace whale::umbra {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 saturate(f32 value) { return std::clamp(finite_or_zero(value), 0.0f, 1.0f); }

} // namespace

f32 penumbra_width(f32 light_radius, f32 blocker_distance, f32 receiver_distance) {
    const f32 radius = std::max(finite_or_zero(light_radius), 0.0f);
    const f32 blocker = finite_or_zero(blocker_distance);
    const f32 receiver = finite_or_zero(receiver_distance);
    if (radius <= 0.0f || blocker <= 0.0f || receiver <= blocker) {
        return 0.0f;
    }
    const f32 width = radius * (receiver - blocker) / blocker;
    return std::isfinite(width) ? std::max(width, 0.0f) : 0.0f;
}

f32 shadow_softness(f32 light_radius, f32 blocker_distance, f32 receiver_distance, f32 max_width) {
    const f32 ceiling = finite_or_zero(max_width);
    if (!(ceiling > 0.0f)) {
        return 0.0f;
    }
    return saturate(penumbra_width(light_radius, blocker_distance, receiver_distance) / ceiling);
}

f32 shadow_radius_texels(f32 penumbra_world, f32 texel_world_size) {
    const f32 width = std::max(finite_or_zero(penumbra_world), 0.0f);
    const f32 texel = finite_or_zero(texel_world_size);
    if (!(texel > 0.0f)) {
        return width;
    }
    return width / texel;
}

Vec2 scaled_tap_offset(Vec2 tap_offset, f32 radius_texels) {
    const Vec2 clean{finite_or_zero(tap_offset.x), finite_or_zero(tap_offset.y)};
    return clean * std::max(finite_or_zero(radius_texels), 0.0f);
}

} // namespace whale::umbra

// ==== Sumi.cpp (merged into PostReference) ====


namespace whale::sumi {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 luminance_of(const Vec3& color) {
    return 0.2126f * finite_or_zero(color.x) + 0.7152f * finite_or_zero(color.y) +
           0.0722f * finite_or_zero(color.z);
}

int clamp_index(int value, int extent) { return std::clamp(value, 0, extent - 1); }

f32 luminance_at(const std::vector<f32>& lum, int width, int height, int x, int y) {
    const int cx = clamp_index(x, width);
    const int cy = clamp_index(y, height);
    return lum[static_cast<usize>(cy) * static_cast<usize>(width) + static_cast<usize>(cx)];
}

} // namespace

std::vector<f32> edge_strength(const std::vector<Vec3>& image, int width, int height) {
    if (width <= 0 || height <= 0 ||
        image.size() != static_cast<usize>(width) * static_cast<usize>(height)) {
        return {};
    }
    std::vector<f32> lum(image.size());
    for (usize i = 0; i < image.size(); ++i) {
        lum[i] = luminance_of(image[i]);
    }
    std::vector<f32> strength(image.size());
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            // Sobel kernels over the clamped 3x3 neighbourhood.
            const f32 gx = -luminance_at(lum, width, height, x - 1, y - 1) +
                           luminance_at(lum, width, height, x + 1, y - 1) -
                           2.0f * luminance_at(lum, width, height, x - 1, y) +
                           2.0f * luminance_at(lum, width, height, x + 1, y) -
                           luminance_at(lum, width, height, x - 1, y + 1) +
                           luminance_at(lum, width, height, x + 1, y + 1);
            const f32 gy = -luminance_at(lum, width, height, x - 1, y - 1) -
                           2.0f * luminance_at(lum, width, height, x, y - 1) -
                           luminance_at(lum, width, height, x + 1, y - 1) +
                           luminance_at(lum, width, height, x - 1, y + 1) +
                           2.0f * luminance_at(lum, width, height, x, y + 1) +
                           luminance_at(lum, width, height, x + 1, y + 1);
            strength[static_cast<usize>(y) * static_cast<usize>(width) + static_cast<usize>(x)] =
                std::sqrt(gx * gx + gy * gy) * 0.25f;
        }
    }
    return strength;
}

void apply_ink_edges(std::vector<Vec3>& image, int width, int height, const Vec3& ink, f32 scale) {
    const std::vector<f32> strength = edge_strength(image, width, height);
    if (strength.empty()) {
        return;
    }
    const f32 safe_scale = std::max(finite_or_zero(scale), 0.0f);
    const std::vector<Vec3> source = image;
    for (usize i = 0; i < image.size(); ++i) {
        const f32 factor = std::clamp(strength[i] * safe_scale, 0.0f, 1.0f);
        if (factor <= 0.0f) {
            continue;
        }
        const Vec3 inked = ink * luminance_of(source[i]);
        image[i] = source[i] + (inked - source[i]) * factor;
    }
}

} // namespace whale::sumi

// ==== Ukiyo.cpp (merged into PostReference) ====


namespace whale::ukiyo {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 saturate(f32 value) { return std::clamp(finite_or_zero(value), 0.0f, 1.0f); }

f32 smoothstep(f32 edge0, f32 edge1, f32 x) {
    if (edge1 <= edge0) {
        return x >= edge1 ? 1.0f : 0.0f;
    }
    const f32 t = std::clamp((x - edge0) / (edge1 - edge0), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

Vec3 mix_vec(const Vec3& a, const Vec3& b, f32 t) {
    return a + (b - a) * t;
}

} // namespace

f32 wrap_dot(f32 ndl, f32 wrap) {
    const f32 safe_wrap = std::clamp(finite_or_zero(wrap), 0.0f, 1.0f);
    return saturate((finite_or_zero(ndl) + safe_wrap) / (1.0f + safe_wrap));
}

f32 banded(f32 x, int bands, f32 softness) {
    const f32 v = saturate(x);
    const f32 soft = std::clamp(finite_or_zero(softness), 0.0f, 0.5f);
    if (bands <= 1) {
        if (soft <= 0.0f) {
            return v >= 0.5f ? 1.0f : 0.0f;
        }
        return smoothstep(0.5f - soft, 0.5f + soft, v);
    }
    const f32 levels = static_cast<f32>(bands);
    const f32 pos = v * (levels - 1.0f);
    const f32 lower = std::floor(pos);
    if (lower >= levels - 1.0f) {
        return 1.0f;
    }
    const f32 frac = pos - lower;
    f32 edge = 0.0f;
    if (soft > 0.0f) {
        edge = smoothstep(0.5f - soft, 0.5f + soft, frac);
    } else {
        edge = frac >= 0.5f ? 1.0f : 0.0f;
    }
    return (lower + edge) / (levels - 1.0f);
}

Vec3 gooch_shading(const Vec3& albedo, f32 ndl, const Vec3& cool_tint, const Vec3& warm_tint) {
    const f32 clamped = std::clamp(finite_or_zero(ndl), -1.0f, 1.0f);
    const f32 t = (clamped + 1.0f) * 0.5f;
    return albedo * mix_vec(cool_tint, warm_tint, t);
}

f32 rim_factor(f32 ndv, f32 power) {
    const f32 safe_power = std::clamp(finite_or_zero(power), 0.0f, 64.0f);
    return std::pow(1.0f - saturate(ndv), safe_power);
}

f32 cel_specular_factor(f32 ndh, f32 exponent, f32 softness) {
    const f32 safe_exponent = std::clamp(finite_or_zero(exponent), 0.0f, 512.0f);
    const f32 shaped = std::pow(saturate(ndh), safe_exponent);
    const f32 soft = std::clamp(finite_or_zero(softness), 0.0f, 1.0f);
    return smoothstep(0.5f - 0.5f * soft, 0.5f + 0.5f * soft, shaped);
}

f32 outline_offset(f32 distance, f32 vertical_fov_radians, f32 viewport_height_px,
                   f32 outline_width_px) {
    const f32 safe_distance = std::max(finite_or_zero(distance), 0.0f);
    const f32 safe_height = finite_or_zero(viewport_height_px);
    const f32 safe_width = finite_or_zero(outline_width_px);
    f32 fov = finite_or_zero(vertical_fov_radians);
    if (!(fov > 0.0f) || !(fov < 3.14159265358979323846f) || safe_height <= 0.0f || safe_width <= 0.0f ||
        safe_distance <= 0.0f) {
        return 0.0f;
    }
    fov = std::min(fov, 3.14159265358979323846f - 1e-4f);
    const f32 world_per_pixel = 2.0f * safe_distance * std::tan(fov * 0.5f) / safe_height;
    return safe_width * world_per_pixel;
}

Vec3 shade_toon(const Vec3& albedo, const ToonLight& light, f32 ndl, f32 ndv, f32 ndh) {
    const f32 wrapped = wrap_dot(ndl, light.wrap);
    const f32 band = banded(wrapped, light.bands, light.band_softness);
    const Vec3 tint = mix_vec(light.shadow_tint, Vec3{1.0f, 1.0f, 1.0f}, band);
    Vec3 result = albedo * light.color * tint;

    const f32 spec = cel_specular_factor(ndh, light.specular_exponent, light.specular_softness) * band;
    result += light.specular_color * (light.color * spec);

    const f32 rim = rim_factor(ndv, light.rim_power) * finite_or_zero(light.rim_strength);
    result += light.rim_color * rim;
    return result;
}

} // namespace whale::ukiyo

// ==== Spectrum.cpp (merged into PostReference) ====


namespace whale::spectrum {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 saturate(f32 value) { return std::clamp(finite_or_zero(value), 0.0f, 1.0f); }

Vec3 clean_color(const Vec3& color) {
    return Vec3{saturate(color.x), saturate(color.y), saturate(color.z)};
}

} // namespace

Vec3 eval_gradient(std::span<const Stop> stops, f32 t) {
    if (stops.empty()) {
        return Vec3{0.0f, 0.0f, 0.0f};
    }
    if (stops.size() == 1) {
        return clean_color(stops[0].color);
    }
    std::vector<Stop> sorted(stops.begin(), stops.end());
    for (Stop& stop : sorted) {
        stop.position = saturate(stop.position);
        stop.color = clean_color(stop.color);
    }
    std::sort(sorted.begin(), sorted.end(),
              [](const Stop& lhs, const Stop& rhs) { return lhs.position < rhs.position; });

    const f32 clamped = saturate(t);
    if (clamped <= sorted.front().position) {
        return sorted.front().color;
    }
    if (clamped >= sorted.back().position) {
        return sorted.back().color;
    }
    for (usize i = 1; i < sorted.size(); ++i) {
        if (clamped <= sorted[i].position) {
            const Stop& lo = sorted[i - 1];
            const Stop& hi = sorted[i];
            const f32 span = hi.position - lo.position;
            const f32 fraction = span > 0.0f ? (clamped - lo.position) / span : 0.0f;
            return lo.color + (hi.color - lo.color) * fraction;
        }
    }
    return sorted.back().color;
}

void apply_gradient_map(std::vector<Vec3>& image, int width, int height,
                        std::span<const Stop> stops, f32 intensity) {
    if (width <= 0 || height <= 0 ||
        image.size() != static_cast<usize>(width) * static_cast<usize>(height)) {
        return;
    }
    const f32 amount = saturate(intensity);
    if (!(amount > 0.0f)) {
        return;
    }
    for (Vec3& pixel : image) {
        const Vec3 clean{saturate(pixel.x), saturate(pixel.y), saturate(pixel.z)};
        const f32 lum = 0.2126f * clean.x + 0.7152f * clean.y + 0.0722f * clean.z;
        const Vec3 mapped = eval_gradient(stops, lum);
        pixel = clean + (mapped - clean) * amount;
    }
}

} // namespace whale::spectrum

