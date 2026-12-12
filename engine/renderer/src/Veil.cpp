#include "whale/veil/Veil.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace whale::veil {
namespace {

// The smallest extinction coefficient, mean free path or transmittance the
// reciprocal paths divide by. Floored once here rather than guarded at every
// call, so the degenerate answers live in one place.
constexpr f32 kMinExtinction = 1.0e-12f;
constexpr f32 kMinMeanFreePath = 1.0e-12f;
constexpr f32 kMinTransmittance = 1.0e-12f;

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 unit(f32 value) { return std::clamp(finite_or_zero(value), 0.0f, 1.0f); }

f32 safemax(f32 value, f32 floor_value) {
    return std::fmax(finite_or_zero(value), floor_value);
}

// Per-channel views of a colour, so a fit can be written once rather than three
// times.
std::array<f32, 3> to_array(const Vec3& value) {
    return {value.x, value.y, value.z};
}

Vec3 from_array(const std::array<f32, 3>& values) {
    return Vec3{values[0], values[1], values[2]};
}

template <typename Function>
Vec3 map(const Vec3& value, Function function) {
    const std::array<f32, 3> input = to_array(value);
    return from_array({function(input[0]), function(input[1]), function(input[2])});
}

Vec3 clean_colour(const Vec3& value) {
    return Vec3{unit(value.x), unit(value.y), unit(value.z)};
}

} // namespace

Vec3 base_colour_from_albedo(const Vec3& albedo, f32 anisotropy) {
    const Vec3 clean = clean_colour(albedo);
    const f32 g = std::clamp(finite_or_zero(anisotropy), 0.0f, 1.0f);
    const std::array<f32, 3> input = to_array(clean);
    std::array<f32, 3> result{};
    for (u32 i = 0; i < 3u; ++i) {
        // s is the fit's intermediate: zero for a medium that scatters nothing,
        // one for a medium that scatters everything.
        const f32 denominator = std::fmax(1.0f - input[i] * g, 1.0e-6f);
        const f32 s = std::sqrt(std::fmax((1.0f - input[i]) / denominator, 0.0f));
        result[i] = ((1.0f - s) * (1.0f - 0.139f * s)) / (1.0f + 1.17f * s);
    }
    return clean_colour(from_array(result));
}

Vec3 albedo_from_base_colour(const Vec3& base_colour, f32 anisotropy) {
    const Vec3 clean = clean_colour(base_colour);
    const f32 g = std::clamp(finite_or_zero(anisotropy), 0.0f, 1.0f);
    const std::array<f32, 3> input = to_array(clean);
    std::array<f32, 3> result{};
    for (u32 i = 0; i < 3u; ++i) {
        const f32 s = 4.09712f + 4.20863f * input[i] -
                      std::sqrt(9.59217f + 41.6808f * input[i] +
                                17.7126f * input[i] * input[i]);
        result[i] = (1.0f - s * s) / std::fmax(1.0f - g * s * s, 1.0e-6f);
    }
    return clean_colour(from_array(result));
}

MediumParams medium_from_albedo(const Vec3& albedo, const Vec3& mean_free_path) {
    MediumParams medium;
    medium.albedo = clean_colour(albedo);
    medium.base_colour = base_colour_from_albedo(medium.albedo);
    // The mean free path is floored rather than divided by, so a zero path is
    // an opaque medium rather than a division by zero.
    medium.mean_free_path = map(mean_free_path, [](f32 value) {
        return safemax(value, kMinMeanFreePath);
    });
    medium.extinction = map(medium.mean_free_path, [](f32 value) {
        return 1.0f / safemax(value, kMinMeanFreePath);
    });
    medium.scattering = Vec3{medium.albedo.x * medium.extinction.x,
                             medium.albedo.y * medium.extinction.y,
                             medium.albedo.z * medium.extinction.z};
    medium.absorption = Vec3{std::fmax(medium.extinction.x - medium.scattering.x, 0.0f),
                             std::fmax(medium.extinction.y - medium.scattering.y, 0.0f),
                             std::fmax(medium.extinction.z - medium.scattering.z, 0.0f)};
    return medium;
}

MediumParams medium_from_base_colour(const Vec3& base_colour, const Vec3& mean_free_path) {
    return medium_from_albedo(albedo_from_base_colour(base_colour), mean_free_path);
}

Vec3 transmittance_from_extinction(const Vec3& extinction, f32 thickness) {
    const f32 distance = std::fmax(finite_or_zero(thickness), 0.0f);
    return map(extinction, [distance](f32 value) {
        const f32 rate = safemax(value, kMinExtinction);
        return std::exp(std::fmax(-rate * distance, -60.0f));
    });
}

Vec3 transmittance_from_mean_free_path(const Vec3& mean_free_path, f32 thickness) {
    const f32 distance = std::fmax(finite_or_zero(thickness), 0.0f);
    return map(mean_free_path, [distance](f32 value) {
        const f32 path = safemax(value, kMinMeanFreePath);
        return std::exp(std::fmax(-distance / path, -60.0f));
    });
}

Vec3 extinction_from_transmittance(const Vec3& transmittance, f32 thickness) {
    const f32 distance = safemax(thickness, kMinMeanFreePath);
    return map(transmittance, [distance](f32 value) {
        const f32 clamped = std::clamp(finite_or_zero(value), kMinTransmittance, 1.0f);
        return -std::log(clamped) / distance;
    });
}

Vec3 mean_free_path_from_transmittance(const Vec3& transmittance, f32 thickness) {
    const Vec3 extinction = extinction_from_transmittance(transmittance, thickness);
    return map(extinction, [](f32 value) {
        return 1.0f / safemax(value, kMinExtinction);
    });
}

Vec3 slab_directional_albedo_fade(const Vec3& base_colour, const Vec3& mean_free_path) {
    // Two fades multiplied: one for a medium too dark to scatter anything,
    // starting at ten percent, and one for a medium whose mean free path runs
    // past the last sample the fit was measured over.
    constexpr f32 kFadesOutBelow = 10.0f;
    constexpr f32 kLastMeasuredSample = 20.0f;
    constexpr f32 kZeroForMeanFreePath = 1000.0f;
    const Vec3 clean = clean_colour(base_colour);
    const f32 span = kZeroForMeanFreePath - kLastMeasuredSample;
    Vec3 result;
    const f32 base[3] = {clean.x, clean.y, clean.z};
    const f32 path[3] = {finite_or_zero(mean_free_path.x),
                         finite_or_zero(mean_free_path.y),
                         finite_or_zero(mean_free_path.z)};
    f32 out[3] = {0.0f, 0.0f, 0.0f};
    for (u32 i = 0; i < 3u; ++i) {
        const f32 dark = std::clamp(base[i] * kFadesOutBelow, 0.0f, 1.0f);
        const f32 far = std::clamp(1.0f - (path[i] - kLastMeasuredSample) / span, 0.0f, 1.0f);
        out[i] = dark * far;
    }
    result.x = out[0];
    result.y = out[1];
    result.z = out[2];
    return result;
}

Vec3 slab_punctual_directional_albedo(const MediumParams& medium) {
    // The measurement is only valid for a short mean free path, so the input is
    // clamped to it; the slab it describes is one metre regardless.
    const f32 path[3] = {std::fmax(finite_or_zero(medium.mean_free_path.x), 0.01f),
                         std::fmax(finite_or_zero(medium.mean_free_path.y), 0.01f),
                         std::fmax(finite_or_zero(medium.mean_free_path.z), 0.01f)};
    const Vec3 clean = clean_colour(medium.base_colour);
    const f32 base[3] = {clean.x, clean.y, clean.z};

    f32 white[3] = {0.0f, 0.0f, 0.0f};
    f32 dark[3] = {0.0f, 0.0f, 0.0f};
    for (u32 i = 0; i < 3u; ++i) {
        const f32 p = path[i];
        white[i] = 0.0855674f /
                   (0.237742f + (p + ((0.0310849f - p) / (1.95492f * p + 2.07238f))));
        const f32 exponent = -4.33046f / p;
        dark[i] = 0.0167964f /
                  (0.541037f * (std::pow(1.17902f, exponent) * (-0.294969f + p) + 0.797592f));
    }

    Vec3 fitted;
    const f32 blend[3] = {std::clamp((base[0] - 0.1f) / 0.9f, 0.0f, 1.0f),
                          std::clamp((base[1] - 0.1f) / 0.9f, 0.0f, 1.0f),
                          std::clamp((base[2] - 0.1f) / 0.9f, 0.0f, 1.0f)};
    fitted.x = dark[0] + (white[0] - dark[0]) * blend[0];
    fitted.y = dark[1] + (white[1] - dark[1]) * blend[1];
    fitted.z = dark[2] + (white[2] - dark[2]) * blend[2];
    return fitted * slab_directional_albedo_fade(clean, medium.mean_free_path);
}

Vec3 slab_env_directional_albedo(const MediumParams& medium) {
    // The environment fit is measured for a hemisphere of uniform radiance, so
    // its two extreme curves have nothing in common with the punctual ones
    // above. The measurement is only valid for a short mean free path, so the
    // input is clamped to it; the slab it describes is one metre regardless.
    // Because the mean free path is floored at 0.01, the fade's far term is
    // saturated either way, so passing the clamped path changes nothing there.
    const f32 path[3] = {std::fmax(finite_or_zero(medium.mean_free_path.x), 0.01f),
                         std::fmax(finite_or_zero(medium.mean_free_path.y), 0.01f),
                         std::fmax(finite_or_zero(medium.mean_free_path.z), 0.01f)};
    const Vec3 clean = clean_colour(medium.base_colour);
    const f32 base[3] = {clean.x, clean.y, clean.z};

    f32 white[3] = {0.0f, 0.0f, 0.0f};
    f32 dark[3] = {0.0f, 0.0f, 0.0f};
    for (u32 i = 0; i < 3u; ++i) {
        const f32 p = path[i];
        white[i] = 0.00231881f + (0.51379f / (std::pow(p, 1.03577f) + 0.510465f));
        dark[i] = 0.189167f / (1.55597f + (p + std::pow(0.182843f, 0.0666775f + p)));
    }

    Vec3 fitted;
    const f32 blend[3] = {std::clamp((base[0] - 0.1f) / 0.9f, 0.0f, 1.0f),
                          std::clamp((base[1] - 0.1f) / 0.9f, 0.0f, 1.0f),
                          std::clamp((base[2] - 0.1f) / 0.9f, 0.0f, 1.0f)};
    fitted.x = dark[0] + (white[0] - dark[0]) * blend[0];
    fitted.y = dark[1] + (white[1] - dark[1]) * blend[1];
    fitted.z = dark[2] + (white[2] - dark[2]) * blend[2];
    return fitted * slab_directional_albedo_fade(clean, Vec3{path[0], path[1], path[2]});
}

} // namespace whale::veil