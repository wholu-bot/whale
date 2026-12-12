#include "whale/halation/Halation.h"

#include <algorithm>
#include <cmath>

namespace whale::halation {
namespace {

constexpr f32 kPi = 3.14159265358979323846f;

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 unit(f32 value) { return std::clamp(finite_or_zero(value), 0.0f, 1.0f); }

// Smoothstep, the edge profile the disc's rim uses.
f32 smoothstep(f32 lo, f32 hi, f32 value) {
    const f32 span = hi - lo;
    if (!(span > 0.0f)) {
        return value < lo ? 0.0f : 1.0f;
    }
    const f32 t = std::clamp((finite_or_zero(value) - lo) / span, 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

} // namespace

f32 bokeh_normalization(const BokehDisc& disc) {
    const f32 radius = std::fmax(finite_or_zero(disc.radius_texels), 0.0f);
    if (!(radius > 0.0f)) {
        return 0.0f;
    }
    const f32 softness = std::clamp(finite_or_zero(disc.softness), 0.0f, 1.0f);
    // The raw disc is flat inside radius*(1-s) and fades over a smoothstep to
    // nothing at the radius. Integrating that shape in polar coordinates:
    //   inner^2 * pi + inner*span*pi + 0.3*span^2*pi
    // A zero softness reduces it to the circle's area, and a softness of one
    // reduces it to 0.3 of it, because a smoothstep that starts and ends
    // flat covers only 30% of what a hard edge would.
    const f32 inner = radius * (1.0f - softness);
    const f32 span = radius * softness;
    return kPi * (inner * inner + inner * span + 0.3f * span * span);
}

f32 bokeh_weight(const BokehDisc& disc, Vec2 offset_texels) {
    const f32 radius = std::fmax(finite_or_zero(disc.radius_texels), 0.0f);
    if (!(radius > 0.0f)) {
        // An aperture that catches nothing: no bloom, and no division by zero.
        return 0.0f;
    }
    const f32 softness = std::clamp(finite_or_zero(disc.softness), 0.0f, 1.0f);
    const f32 inner = radius * (1.0f - softness);

    const f32 distance =
        std::sqrt(finite_or_zero(offset_texels.x) * finite_or_zero(offset_texels.x) +
                  finite_or_zero(offset_texels.y) * finite_or_zero(offset_texels.y));
    if (distance >= radius) {
        return 0.0f;
    }
    // The raw disc: flat inside, then fading to nothing at the rim.
    f32 raw = 1.0f;
    if (softness > 0.0f && distance > inner) {
        raw = 1.0f - smoothstep(inner, radius, distance);
    }
    f32 weight = raw;
    // A positive core concentrates weight in the middle, so the far side of
    // the ramp loses what the middle gains and the total stays normalized.
    if (disc.core > 0.0f) {
        const f32 t = std::clamp(distance / std::fmax(radius, 1.0e-6f), 0.0f, 1.0f);
        weight += disc.core * std::fmax(1.0f - t * t, 0.0f);
    }
    const f32 normalization = bokeh_normalization(disc);
    if (!(normalization > 0.0f)) {
        return 0.0f;
    }
    return weight / normalization;
}

f32 bloom_gate(const BloomGate& gate, f32 luminance) {
    const f32 threshold = std::fmax(finite_or_zero(gate.threshold), 0.0f);
    const f32 knee = std::fmax(finite_or_zero(gate.knee), 0.0f);
    const f32 gain = std::fmax(finite_or_zero(gate.gain), 0.0f);
    const f32 value = std::fmax(finite_or_zero(luminance), 0.0f);
    if (value <= threshold) {
        return 0.0f;
    }
    // A soft knee ramps over twice the knee width above the threshold, so the
    // gate stays continuous at the threshold for every knee, including zero.
    if (knee <= 0.0f) {
        return gain;
    }
    const f32 ramp = std::clamp((value - threshold) / knee, 0.0f, 1.0f);
    return gain * ramp;
}

Vec2 bloom_tile_sample(const BloomLayout& layout, u32 tile_index, Vec2 source_texels,
                       Vec2 uv_min, Vec2 uv_max) {
    const u32 columns = std::max(layout.columns, 1u);
    const u32 rows = std::max(layout.rows, 1u);
    const u32 tile = std::clamp(tile_index, 0u, columns * rows - 1u);
    const u32 column = tile % columns;
    const u32 row = tile / columns;

    const f32 width = std::fmax(finite_or_zero(source_texels.x), 1.0f);
    const f32 height = std::fmax(finite_or_zero(source_texels.y), 1.0f);
    // The tile's centre in texels, turned into a UV. Half a texel keeps the
    // sample off the pixel grid's boundary.
    const f32 tile_texels = std::fmax(static_cast<f32>(layout.tile_texels), 1.0f);
    const f32 texel_x = (static_cast<f32>(column) + 0.5f) * tile_texels;
    const f32 texel_y = (static_cast<f32>(row) + 0.5f) * tile_texels;

    const f32 low_x = std::fmin(finite_or_zero(uv_min.x), finite_or_zero(uv_max.x));
    const f32 low_y = std::fmin(finite_or_zero(uv_min.y), finite_or_zero(uv_max.y));
    const f32 high_x = std::fmax(finite_or_zero(uv_min.x), finite_or_zero(uv_max.x));
    const f32 high_y = std::fmax(finite_or_zero(uv_min.y), finite_or_zero(uv_max.y));

    return Vec2{std::clamp(texel_x / width, low_x, high_x),
                std::clamp(texel_y / height, low_y, high_y)};
}

Vec2 bloom_quad_offset(const BloomLayout& layout, const BloomGate& gate, f32 luminance,
                       Vec2 inverse_viewport) {
    const f32 active = bloom_gate(gate, luminance);
    if (active <= 0.0f) {
        return Vec2{0.0f, 0.0f};
    }
    // The footprint is one tile wide, so the quad widens by the tile's texel
    // span on each side to cover it.
    const f32 tile_texels = std::fmax(static_cast<f32>(layout.tile_texels), 1.0f);
    const f32 widen = tile_texels * active * 0.5f;
    return Vec2{widen * std::fmax(finite_or_zero(inverse_viewport.x), 0.0f),
                widen * std::fmax(finite_or_zero(inverse_viewport.y), 0.0f)};
}

f32 bloom_spread(u32 pass_index, f32 base_kernel_texels) {
    // Each pass covers twice the frame the previous one did.
    const f32 steps = static_cast<f32>(std::clamp(pass_index, 0u, 32u));
    return std::fmax(finite_or_zero(base_kernel_texels), 0.0f) * std::pow(2.0f, steps);
}

f32 bloom_pass_extent(u32 pass_index, f32 base_kernel_texels, const BloomLayout& layout) {
    // The footprint is the kernel's spread over the pass's tile grid, so the
    // extent grows with both.
    const f32 columns = static_cast<f32>(std::max(layout.columns, 1u));
    const f32 rows = static_cast<f32>(std::max(layout.rows, 1u));
    const f32 widest = std::fmax(columns, rows);
    return bloom_spread(pass_index, base_kernel_texels) * widest;
}

Vec3 veiling_glare(const Vec3& colour, const BloomGate& gate, f32 average_luminance) {
    const f32 active = bloom_gate(gate, average_luminance);
    if (active <= 0.0f) {
        return Vec3{0.0f, 0.0f, 0.0f};
    }
    // The haze is the colour's own bright part spread over the frame, so a
    // blue light hazes blue rather than white.
    const Vec3 clean{unit(colour.x), unit(colour.y), unit(colour.z)};
    return Vec3{clean.x * active, clean.y * active, clean.z * active};
}

} // namespace whale::halation