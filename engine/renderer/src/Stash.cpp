#include "whale/stash/Stash.h"

#include <cmath>

namespace whale::stash {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

} // namespace

f32 luminance(const Vec3& linear_rgb, const Vec3& factors) {
    return finite_or_zero(linear_rgb.x) * finite_or_zero(factors.x) +
           finite_or_zero(linear_rgb.y) * finite_or_zero(factors.y) +
           finite_or_zero(linear_rgb.z) * finite_or_zero(factors.z);
}

Packed pack(const Vec3& scene_rgb, f32 diffuse_luminance, Encoding encoding,
            const Vec3& factors) {
    Packed packed;
    packed.scene_rgb = scene_rgb;
    if (encoding == Encoding::DiffuseLuminance) {
        packed.channel = diffuse_luminance;
        return packed;
    }
    // The remainder: what the scene has that the diffuse is not. Storing this
    // instead of the diffuse moves the error off the small value.
    packed.channel = luminance(scene_rgb, factors) - diffuse_luminance;
    return packed;
}

f32 recovered_diffuse(const Packed& packed, Encoding encoding, const Vec3& factors) {
    if (encoding == Encoding::DiffuseLuminance) {
        return finite_or_zero(packed.channel);
    }
    // The diffuse is what is left after the remainder is taken away.
    return luminance(packed.scene_rgb, factors) - finite_or_zero(packed.channel);
}

f32 recovered_specular(const Packed& packed, Encoding encoding, const Vec3& factors) {
    if (encoding == Encoding::DiffuseLuminance) {
        // Read the remainder off the difference of two nearly equal luminances,
        // which is where the amplification comes from.
        return luminance(packed.scene_rgb, factors) - finite_or_zero(packed.channel);
    }
    return finite_or_zero(packed.channel);
}

f32 quantize_float11(f32 value) {
    const f32 input = finite_or_zero(value);
    if (input == 0.0f) {
        return 0.0f;
    }
    int exponent = 0;
    // mantissa in [0.5, 1), so five mantissa bits are sixteen steps across a
    // power of two.
    const f32 mantissa = std::frexp(std::fabs(input), &exponent);
    constexpr f32 kSteps = 16.0f;
    const f32 rounded = std::floor(mantissa * kSteps + 0.5f) / kSteps;
    const f32 result = std::ldexp(rounded, exponent);
    return std::copysign(result, input);
}

Vec3 quantize_float11_rgb(const Vec3& linear_rgb) {
    return Vec3{quantize_float11(linear_rgb.x), quantize_float11(linear_rgb.y),
                quantize_float11(linear_rgb.z)};
}

Packed quantize_packed(const Packed& packed) {
    Packed stored;
    stored.scene_rgb = quantize_float11_rgb(packed.scene_rgb);
    stored.channel = quantize_float11(packed.channel);
    return stored;
}

} // namespace whale::stash