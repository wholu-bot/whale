// The screen-space render implementations. Everything moved, verbatim and unchanged,
// into the concern units beside this file: the passes in ScreenSpace{Ssao,Ssr,Composite}.cpp,
// their record_* members appended to those same units, the free trace/resolve/cone functions
// in ScreenSpace{Noise,Resolve,Trace,Cones}.cpp, and the helper namespaces in
// ScreenSpaceSupport.h. This file keeps the include block so the target still has one entry
// point.

// The screen-space render implementations. The three passes, the SSR temporal helpers
// and the shared helper namespaces moved, verbatim and unchanged, into the units beside
// it:
//   ScreenSpaceSsao.cpp (The SSAO pass)
//   ScreenSpaceSsr.cpp (The SSR pass plus its temporal helpers)
//   ScreenSpaceComposite.cpp (The composite pass)
//   ScreenSpaceSupport.h (the helper namespaces)
//
// The remaining free functions (depth linearization, tile classification, the
// linear and Hi-Z cone tracers) stay here; they are the next extraction.

#include "ScreenSpaceSupport.h"
#include "whale/renderer/ScreenSpace.h"
#include <cstdint>
#include <numbers>

#include "whale/core/Log.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <fstream>
#include <limits>
#include <span>
#include <vector>

// ==== Fisheye.cpp (merged into ScreenSpace) ====


namespace whale::fisheye {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

const Vec3& texel(const std::vector<Vec3>& image, int width, int height, int x, int y) {
    const int cx = std::clamp(x, 0, width - 1);
    const int cy = std::clamp(y, 0, height - 1);
    return image[static_cast<usize>(cy) * static_cast<usize>(width) + static_cast<usize>(cx)];
}

Vec3 bilinear(const std::vector<Vec3>& image, int width, int height, f32 x, f32 y) {
    const f32 fx = std::clamp(finite_or_zero(x), 0.0f, static_cast<f32>(width - 1));
    const f32 fy = std::clamp(finite_or_zero(y), 0.0f, static_cast<f32>(height - 1));
    const int x0 = static_cast<int>(std::floor(fx));
    const int y0 = static_cast<int>(std::floor(fy));
    const int x1 = std::min(x0 + 1, width - 1);
    const int y1 = std::min(y0 + 1, height - 1);
    const f32 tx = fx - static_cast<f32>(x0);
    const f32 ty = fy - static_cast<f32>(y0);
    const Vec3 top = texel(image, width, height, x0, y0) +
                     (texel(image, width, height, x1, y0) - texel(image, width, height, x0, y0)) * tx;
    const Vec3 bottom = texel(image, width, height, x0, y1) +
                        (texel(image, width, height, x1, y1) - texel(image, width, height, x0, y1)) * tx;
    return top + (bottom - top) * ty;
}

} // namespace

Vec2 distort_position(int width, int height, f32 x, f32 y, f32 k1, f32 k2) {
    if (width <= 0 || height <= 0) {
        return Vec2{0.0f, 0.0f};
    }
    const f32 center_x = static_cast<f32>(width - 1) * 0.5f;
    const f32 center_y = static_cast<f32>(height - 1) * 0.5f;
    const f32 half_w = std::max(center_x, 1.0f);
    const f32 half_h = std::max(center_y, 1.0f);
    const f32 nx = (finite_or_zero(x) - center_x) / half_w;
    const f32 ny = (finite_or_zero(y) - center_y) / half_h;
    const f32 r2 = nx * nx + ny * ny;
    const f32 scale = 1.0f + finite_or_zero(k1) * r2 + finite_or_zero(k2) * r2 * r2;
    return Vec2{center_x + nx * half_w * scale, center_y + ny * half_h * scale};
}

void apply_distortion(std::vector<Vec3>& image, int width, int height, f32 k1, f32 k2) {
    if (width <= 0 || height <= 0 ||
        image.size() != static_cast<usize>(width) * static_cast<usize>(height)) {
        return;
    }
    const std::vector<Vec3> source = image;
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const Vec2 sample = distort_position(width, height, static_cast<f32>(x),
                                                 static_cast<f32>(y), k1, k2);
            image[static_cast<usize>(y) * static_cast<usize>(width) + static_cast<usize>(x)] =
                bilinear(source, width, height, sample.x, sample.y);
        }
    }
}

} // namespace whale::fisheye

// ==== Kaleido.cpp (merged into ScreenSpace) ====


namespace whale::kaleido {
namespace {

constexpr f32 kTwoPi = 2.0f * std::numbers::pi_v<f32>;

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

const Vec3& texel(const std::vector<Vec3>& image, int width, int height, int x, int y) {
    const int cx = std::clamp(x, 0, width - 1);
    const int cy = std::clamp(y, 0, height - 1);
    return image[static_cast<usize>(cy) * static_cast<usize>(width) + static_cast<usize>(cx)];
}

Vec3 sample_bilinear(const std::vector<Vec3>& image, int width, int height, f32 x, f32 y) {
    const f32 fx = std::clamp(finite_or_zero(x), 0.0f, static_cast<f32>(width - 1));
    const f32 fy = std::clamp(finite_or_zero(y), 0.0f, static_cast<f32>(height - 1));
    const int x0 = static_cast<int>(std::floor(fx));
    const int y0 = static_cast<int>(std::floor(fy));
    const int x1 = std::min(x0 + 1, width - 1);
    const int y1 = std::min(y0 + 1, height - 1);
    const f32 tx = fx - static_cast<f32>(x0);
    const f32 ty = fy - static_cast<f32>(y0);
    const Vec3 top = texel(image, width, height, x0, y0) +
                     (texel(image, width, height, x1, y0) - texel(image, width, height, x0, y0)) * tx;
    const Vec3 bottom = texel(image, width, height, x0, y1) +
                        (texel(image, width, height, x1, y1) - texel(image, width, height, x0, y1)) * tx;
    return top + (bottom - top) * ty;
}

} // namespace

Vec2 fold_position(Vec2 point_px, Vec2 center_px, int sectors, f32 rotation_radians) {
    const Vec2 point{finite_or_zero(point_px.x), finite_or_zero(point_px.y)};
    const Vec2 center{finite_or_zero(center_px.x), finite_or_zero(center_px.y)};
    const Vec2 offset{point.x - center.x, point.y - center.y};
    const f32 radius = length(offset);
    if (!(radius > 0.0f)) {
        return center;
    }
    const int sector_count = std::max(sectors, 1);
    const f32 rotation = finite_or_zero(rotation_radians);
    const f32 sector_angle = kTwoPi / static_cast<f32>(sector_count);

    f32 relative = std::fmod(std::atan2(offset.y, offset.x) - rotation, kTwoPi);
    if (relative < 0.0f) {
        relative += kTwoPi;
    }
    const f32 sector_index = std::floor(relative / sector_angle);
    f32 local = relative - sector_index * sector_angle;
    const long long index = static_cast<long long>(sector_index);
    if (index % 2 != 0) {
        local = sector_angle - local;
    }
    const f32 folded_angle = rotation + local;
    return Vec2{center.x + radius * std::cos(folded_angle), center.y + radius * std::sin(folded_angle)};
}

Vec2 fold_position(int width, int height, f32 x, f32 y, int sectors, f32 rotation_radians) {
    if (width <= 0 || height <= 0) {
        return Vec2{finite_or_zero(x), finite_or_zero(y)};
    }
    const Vec2 center{static_cast<f32>(width - 1) * 0.5f, static_cast<f32>(height - 1) * 0.5f};
    return fold_position(Vec2{x, y}, center, sectors, rotation_radians);
}

Vec3 kaleidoscope_sample(const std::vector<Vec3>& image, int width, int height, f32 x, f32 y,
                         int sectors, f32 rotation_radians) {
    if (width <= 0 || height <= 0 ||
        image.size() != static_cast<usize>(width) * static_cast<usize>(height)) {
        return Vec3{0.0f, 0.0f, 0.0f};
    }
    const Vec2 source = fold_position(width, height, x, y, sectors, rotation_radians);
    return sample_bilinear(image, width, height, source.x, source.y);
}

void apply_kaleidoscope(std::vector<Vec3>& image, int width, int height, int sectors,
                        f32 rotation_radians) {
    if (width <= 0 || height <= 0 ||
        image.size() != static_cast<usize>(width) * static_cast<usize>(height)) {
        return;
    }
    const std::vector<Vec3> source = image;
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            image[static_cast<usize>(y) * static_cast<usize>(width) + static_cast<usize>(x)] =
                kaleidoscope_sample(source, width, height, static_cast<f32>(x), static_cast<f32>(y),
                                    sectors, rotation_radians);
        }
    }
}

} // namespace whale::kaleido

// ==== Ripple.cpp (merged into ScreenSpace) ====


namespace whale::ripple {
namespace {

constexpr f32 kTwoPi = 2.0f * std::numbers::pi_v<f32>;

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

const Vec3& texel(const std::vector<Vec3>& image, int width, int height, int x, int y) {
    const int cx = std::clamp(x, 0, width - 1);
    const int cy = std::clamp(y, 0, height - 1);
    return image[static_cast<usize>(cy) * static_cast<usize>(width) + static_cast<usize>(cx)];
}

Vec3 sample_bilinear(const std::vector<Vec3>& image, int width, int height, f32 x, f32 y) {
    const f32 fx = std::clamp(finite_or_zero(x), 0.0f, static_cast<f32>(width - 1));
    const f32 fy = std::clamp(finite_or_zero(y), 0.0f, static_cast<f32>(height - 1));
    const int x0 = static_cast<int>(std::floor(fx));
    const int y0 = static_cast<int>(std::floor(fy));
    const int x1 = std::min(x0 + 1, width - 1);
    const int y1 = std::min(y0 + 1, height - 1);
    const f32 tx = fx - static_cast<f32>(x0);
    const f32 ty = fy - static_cast<f32>(y0);
    const Vec3 top = texel(image, width, height, x0, y0) +
                     (texel(image, width, height, x1, y0) - texel(image, width, height, x0, y0)) * tx;
    const Vec3 bottom = texel(image, width, height, x0, y1) +
                        (texel(image, width, height, x1, y1) - texel(image, width, height, x0, y1)) * tx;
    return top + (bottom - top) * ty;
}

} // namespace

Vec2 ripple_displacement(Vec2 point_px, Vec2 direction, f32 amplitude_px, f32 wavelength_px,
                         f32 phase_radians) {
    const f32 amplitude = finite_or_zero(amplitude_px);
    const f32 wavelength = finite_or_zero(wavelength_px);
    if (!(amplitude != 0.0f) || !(wavelength > 0.0f)) {
        return Vec2{0.0f, 0.0f};
    }
    const f32 dir_length = length(direction);
    if (!(dir_length > 1e-12f) || !std::isfinite(dir_length)) {
        return Vec2{0.0f, 0.0f};
    }
    const Vec2 dir{direction.x / dir_length, direction.y / dir_length};
    const Vec2 perp{-dir.y, dir.x};
    const Vec2 point{finite_or_zero(point_px.x), finite_or_zero(point_px.y)};
    const f32 along = dot(point, dir);
    const f32 wave = std::sin(kTwoPi * along / wavelength + finite_or_zero(phase_radians));
    return perp * (amplitude * wave);
}

Vec3 ripple_sample(const std::vector<Vec3>& image, int width, int height, f32 x, f32 y,
                   Vec2 direction, f32 amplitude_px, f32 wavelength_px, f32 phase_radians) {
    if (width <= 0 || height <= 0 ||
        image.size() != static_cast<usize>(width) * static_cast<usize>(height)) {
        return Vec3{0.0f, 0.0f, 0.0f};
    }
    const Vec2 offset =
        ripple_displacement(Vec2{x, y}, direction, amplitude_px, wavelength_px, phase_radians);
    return sample_bilinear(image, width, height, finite_or_zero(x) + offset.x,
                           finite_or_zero(y) + offset.y);
}

void apply_ripple(std::vector<Vec3>& image, int width, int height, Vec2 direction,
                  f32 amplitude_px, f32 wavelength_px, f32 phase_radians) {
    if (width <= 0 || height <= 0 ||
        image.size() != static_cast<usize>(width) * static_cast<usize>(height)) {
        return;
    }
    const std::vector<Vec3> source = image;
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            image[static_cast<usize>(y) * static_cast<usize>(width) + static_cast<usize>(x)] =
                ripple_sample(source, width, height, static_cast<f32>(x), static_cast<f32>(y),
                              direction, amplitude_px, wavelength_px, phase_radians);
        }
    }
}

} // namespace whale::ripple

// ==== Whirl.cpp (merged into ScreenSpace) ====


namespace whale::whirl {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

const Vec3& texel(const std::vector<Vec3>& image, int width, int height, int x, int y) {
    const int cx = std::clamp(x, 0, width - 1);
    const int cy = std::clamp(y, 0, height - 1);
    return image[static_cast<usize>(cy) * static_cast<usize>(width) + static_cast<usize>(cx)];
}

Vec3 sample_bilinear(const std::vector<Vec3>& image, int width, int height, f32 x, f32 y) {
    const f32 fx = std::clamp(finite_or_zero(x), 0.0f, static_cast<f32>(width - 1));
    const f32 fy = std::clamp(finite_or_zero(y), 0.0f, static_cast<f32>(height - 1));
    const int x0 = static_cast<int>(std::floor(fx));
    const int y0 = static_cast<int>(std::floor(fy));
    const int x1 = std::min(x0 + 1, width - 1);
    const int y1 = std::min(y0 + 1, height - 1);
    const f32 tx = fx - static_cast<f32>(x0);
    const f32 ty = fy - static_cast<f32>(y0);
    const Vec3 top = texel(image, width, height, x0, y0) +
                     (texel(image, width, height, x1, y0) - texel(image, width, height, x0, y0)) * tx;
    const Vec3 bottom = texel(image, width, height, x0, y1) +
                        (texel(image, width, height, x1, y1) - texel(image, width, height, x0, y1)) * tx;
    return top + (bottom - top) * ty;
}

} // namespace

Vec2 whirl_position(Vec2 point_px, Vec2 center_px, f32 strength_radians, f32 radius_px) {
    const f32 radius = finite_or_zero(radius_px);
    const f32 strength = finite_or_zero(strength_radians);
    const Vec2 point{finite_or_zero(point_px.x), finite_or_zero(point_px.y)};
    const Vec2 center{finite_or_zero(center_px.x), finite_or_zero(center_px.y)};
    if (!(radius > 0.0f) || strength == 0.0f) {
        return point;
    }
    const Vec2 offset{point.x - center.x, point.y - center.y};
    const f32 r = length(offset);
    if (!(r > 0.0f)) {
        return center;
    }
    const f32 t = std::clamp(1.0f - r / radius, 0.0f, 1.0f);
    if (t <= 0.0f) {
        return point;
    }
    const f32 angle = strength * t * t;
    const f32 cos_angle = std::cos(angle);
    const f32 sin_angle = std::sin(angle);
    return Vec2{center.x + offset.x * cos_angle - offset.y * sin_angle,
                center.y + offset.x * sin_angle + offset.y * cos_angle};
}

Vec2 whirl_position(int width, int height, f32 x, f32 y, f32 strength_radians, f32 radius_px) {
    if (width <= 0 || height <= 0) {
        return Vec2{finite_or_zero(x), finite_or_zero(y)};
    }
    const Vec2 center{static_cast<f32>(width - 1) * 0.5f, static_cast<f32>(height - 1) * 0.5f};
    return whirl_position(Vec2{x, y}, center, strength_radians, radius_px);
}

Vec3 whirl_sample(const std::vector<Vec3>& image, int width, int height, f32 x, f32 y,
                  f32 strength_radians, f32 radius_px) {
    if (width <= 0 || height <= 0 ||
        image.size() != static_cast<usize>(width) * static_cast<usize>(height)) {
        return Vec3{0.0f, 0.0f, 0.0f};
    }
    const Vec2 source = whirl_position(width, height, x, y, strength_radians, radius_px);
    return sample_bilinear(image, width, height, source.x, source.y);
}

void apply_whirl(std::vector<Vec3>& image, int width, int height, f32 strength_radians,
                 f32 radius_px) {
    if (width <= 0 || height <= 0 ||
        image.size() != static_cast<usize>(width) * static_cast<usize>(height)) {
        return;
    }
    const std::vector<Vec3> source = image;
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            image[static_cast<usize>(y) * static_cast<usize>(width) + static_cast<usize>(x)] =
                whirl_sample(source, width, height, static_cast<f32>(x), static_cast<f32>(y),
                             strength_radians, radius_px);
        }
    }
}

} // namespace whale::whirl

// ==== Warp.cpp (merged into ScreenSpace) ====


namespace whale::warp {

using mottle::fbm;

namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 warp_impl(f32 x, f32 y, u32 seed, f32 strength, int octaves, f32 lacunarity, f32 gain,
              Vec2 base_offset) {
    const f32 fx = finite_or_zero(x);
    const f32 fy = finite_or_zero(y);
    const f32 amount = finite_or_zero(strength);
    const Vec2 q{fbm(fx + base_offset.x, fy + base_offset.y, octaves, lacunarity, gain, seed),
                 fbm(fx + base_offset.x + 5.2f, fy + base_offset.y + 1.3f, octaves, lacunarity,
                     gain, seed + 0x9E3779B9u)};
    return fbm(fx + amount * q.x + base_offset.x, fy + amount * q.y + base_offset.y, octaves,
               lacunarity, gain, seed);
}

} // namespace

f32 domain_warp(f32 x, f32 y, u32 seed, f32 strength, int octaves, f32 lacunarity, f32 gain) {
    return warp_impl(x, y, seed, strength, octaves, lacunarity, gain, Vec2{0.0f, 0.0f});
}

f32 domain_warp_twice(f32 x, f32 y, u32 seed, f32 strength, int octaves, f32 lacunarity,
                      f32 gain) {
    const f32 fx = finite_or_zero(x);
    const f32 fy = finite_or_zero(y);
    const f32 amount = finite_or_zero(strength);
    const Vec2 q{fbm(fx, fy, octaves, lacunarity, gain, seed),
                 fbm(fx + 5.2f, fy + 1.3f, octaves, lacunarity, gain, seed + 0x9E3779B9u)};
    const Vec2 r{fbm(fx + amount * q.x + 1.7f, fy + amount * q.y + 9.2f, octaves, lacunarity, gain,
                     seed + 0xC2B2AE35u),
                 fbm(fx + amount * q.x - 3.1f, fy + amount * q.y + 0.4f, octaves, lacunarity, gain,
                     seed + 0x27D4EB2Fu)};
    return fbm(fx + amount * r.x, fy + amount * r.y, octaves, lacunarity, gain, seed + 0x85EBCA6Bu);
}

} // namespace whale::warp

// ==== Glitch.cpp (merged into ScreenSpace) ====


namespace whale::glitch {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 saturate(f32 value) { return std::clamp(finite_or_zero(value), 0.0f, 1.0f); }

f32 hash01(u32 value) {
    // splitmix-style finalizer over the band+seed mix.
    u32 z = value + 0x9E3779B9u;
    z = (z ^ (z >> 16)) * 0x85EBCA6Bu;
    z = (z ^ (z >> 13)) * 0xC2B2AE35u;
    z ^= z >> 16;
    return static_cast<f32>(z) / 4294967296.0f;
}

const Vec3& texel(const std::vector<Vec3>& image, int width, int height, int x, int y) {
    const int cx = std::clamp(x, 0, width - 1);
    const int cy = std::clamp(y, 0, height - 1);
    return image[static_cast<usize>(cy) * static_cast<usize>(width) + static_cast<usize>(cx)];
}

Vec3 bilinear(const std::vector<Vec3>& image, int width, int height, f32 x, f32 y) {
    const f32 fx = std::clamp(finite_or_zero(x), 0.0f, static_cast<f32>(width - 1));
    const f32 fy = std::clamp(finite_or_zero(y), 0.0f, static_cast<f32>(height - 1));
    const int x0 = static_cast<int>(std::floor(fx));
    const int y0 = static_cast<int>(std::floor(fy));
    const int x1 = std::min(x0 + 1, width - 1);
    const int y1 = std::min(y0 + 1, height - 1);
    const f32 tx = fx - static_cast<f32>(x0);
    const f32 ty = fy - static_cast<f32>(y0);
    const Vec3 top = texel(image, width, height, x0, y0) +
                     (texel(image, width, height, x1, y0) - texel(image, width, height, x0, y0)) * tx;
    const Vec3 bottom = texel(image, width, height, x0, y1) +
                        (texel(image, width, height, x1, y1) - texel(image, width, height, x0, y1)) * tx;
    return top + (bottom - top) * ty;
}

} // namespace

f32 band_offset(int band, f32 intensity_px, u32 seed) {
    const f32 intensity = std::max(finite_or_zero(intensity_px), 0.0f);
    if (!(intensity > 0.0f)) {
        return 0.0f;
    }
    const u32 mixed = seed ^ (static_cast<u32>(band) * 0x9E3779B1u) ^ 0x51AB3F19u;
    return (hash01(mixed) * 2.0f - 1.0f) * intensity;
}

bool band_dropped(int band, u32 seed, f32 dropout_fraction) {
    const f32 fraction = saturate(dropout_fraction);
    if (!(fraction > 0.0f)) {
        return false;
    }
    const u32 mixed = (seed ^ 0xC001D00Du) ^ (static_cast<u32>(band) * 0x85EBCA77u);
    return hash01(mixed) < fraction;
}

void apply_glitch(std::vector<Vec3>& image, int width, int height, f32 intensity_px,
                  int band_height, u32 seed, f32 dropout_fraction) {
    if (width <= 0 || height <= 0 ||
        image.size() != static_cast<usize>(width) * static_cast<usize>(height)) {
        return;
    }
    const int band_rows = std::max(band_height, 1);
    const std::vector<Vec3> source = image;
    for (int y = 0; y < height; ++y) {
        const int band = y / band_rows;
        if (band_dropped(band, seed, dropout_fraction)) {
            for (int x = 0; x < width; ++x) {
                image[static_cast<usize>(y) * static_cast<usize>(width) + static_cast<usize>(x)] =
                    Vec3{0.0f, 0.0f, 0.0f};
            }
            continue;
        }
        const f32 offset = band_offset(band, intensity_px, seed);
        for (int x = 0; x < width; ++x) {
            image[static_cast<usize>(y) * static_cast<usize>(width) + static_cast<usize>(x)] =
                bilinear(source, width, height, static_cast<f32>(x) + offset, static_cast<f32>(y));
        }
    }
}

} // namespace whale::glitch

// ==== Scanline.cpp (merged into ScreenSpace) ====


namespace whale::scanline {
namespace {

constexpr f32 kTwoPi = 2.0f * std::numbers::pi_v<f32>;

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 saturate(f32 value) { return std::clamp(finite_or_zero(value), 0.0f, 1.0f); }

} // namespace

f32 scanline_factor(int y, f32 period_px, f32 depth) {
    const f32 period = std::max(finite_or_zero(period_px), 1.0f);
    const f32 amount = saturate(depth);
    const f32 phase = kTwoPi * (static_cast<f32>(y) + 0.5f) / period;
    return 1.0f - amount * (0.5f - 0.5f * std::cos(phase));
}

Vec3 aperture_grille(const Vec3& color, int x, f32 grille_strength) {
    const f32 strength = saturate(grille_strength);
    if (!(strength > 0.0f)) {
        return color;
    }
    const f32 dim = 1.0f - strength;
    int column = x % 3;
    if (column < 0) {
        column += 3;
    }
    const Vec3 clean{finite_or_zero(color.x), finite_or_zero(color.y), finite_or_zero(color.z)};
    Vec3 masked = clean * dim;
    if (column == 0) {
        masked.x = clean.x;
    } else if (column == 1) {
        masked.y = clean.y;
    } else {
        masked.z = clean.z;
    }
    return masked;
}

void apply_scanlines(std::vector<Vec3>& image, int width, int height, f32 period_px, f32 depth,
                     f32 grille_strength) {
    if (width <= 0 || height <= 0 ||
        image.size() != static_cast<usize>(width) * static_cast<usize>(height)) {
        return;
    }
    for (int y = 0; y < height; ++y) {
        const f32 row_factor = scanline_factor(y, period_px, depth);
        for (int x = 0; x < width; ++x) {
            const usize index = static_cast<usize>(y) * static_cast<usize>(width) + static_cast<usize>(x);
            image[index] = aperture_grille(image[index], x, grille_strength) * row_factor;
        }
    }
}

} // namespace whale::scanline

// ==== Chunky.cpp (merged into ScreenSpace) ====


namespace whale::chunky {
namespace {

int clamped_block(int block_px) { return std::max(block_px, 1); }

} // namespace

Vec3 block_average(const std::vector<Vec3>& image, int width, int height, int x, int y,
                   int block_px) {
    if (width <= 0 || height <= 0 ||
        image.size() != static_cast<usize>(width) * static_cast<usize>(height)) {
        return Vec3{0.0f, 0.0f, 0.0f};
    }
    const int block = clamped_block(block_px);
    const int cx = std::clamp(x, 0, width - 1);
    const int cy = std::clamp(y, 0, height - 1);
    const int origin_x = (cx / block) * block;
    const int origin_y = (cy / block) * block;
    const int end_x = std::min(origin_x + block, width);
    const int end_y = std::min(origin_y + block, height);

    Vec3 sum{0.0f, 0.0f, 0.0f};
    f32 count = 0.0f;
    for (int by = origin_y; by < end_y; ++by) {
        for (int bx = origin_x; bx < end_x; ++bx) {
            sum += image[static_cast<usize>(by) * static_cast<usize>(width) + static_cast<usize>(bx)];
            count += 1.0f;
        }
    }
    if (!(count > 0.0f)) {
        return Vec3{0.0f, 0.0f, 0.0f};
    }
    return sum / count;
}

void apply_pixelate(std::vector<Vec3>& image, int width, int height, int block_px) {
    if (width <= 0 || height <= 0 ||
        image.size() != static_cast<usize>(width) * static_cast<usize>(height)) {
        return;
    }
    const std::vector<Vec3> source = image;
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            image[static_cast<usize>(y) * static_cast<usize>(width) + static_cast<usize>(x)] =
                block_average(source, width, height, x, y, block_px);
        }
    }
}

} // namespace whale::chunky

// ==== Halftone.cpp (merged into ScreenSpace) ====


namespace whale::halftone {
namespace {

constexpr f32 kPi = std::numbers::pi_v<f32>;

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 saturate(f32 value) { return std::clamp(finite_or_zero(value), 0.0f, 1.0f); }

f32 smoothstep(f32 edge0, f32 edge1, f32 x) {
    if (edge1 <= edge0) {
        return x >= edge1 ? 1.0f : 0.0f;
    }
    const f32 t = std::clamp((x - edge0) / (edge1 - edge0), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

f32 fract(f32 value) { return value - std::floor(value); }

// Ink coverage from distance to the nearest cell centre, in cell units.
f32 coverage_from_distance(f32 distance, f32 darkness, f32 softness) {
    if (darkness <= 0.0f) {
        return 0.0f;
    }
    // Area term sqrt(darkness/pi), stretched so full darkness covers the
    // cell corners (distance sqrt(2)/2) instead of leaving white specks.
    const f32 radius = std::min(std::sqrt(darkness / kPi) * 1.3f, 0.72f);
    const f32 soft = std::clamp(finite_or_zero(softness), 0.0f, 0.5f);
    const f32 lo = radius * (1.0f - soft);
    const f32 hi = radius * (1.0f + soft);
    return 1.0f - smoothstep(lo, hi, distance);
}

// Rotates (x, y) by -angle (grid rotation), in preparation for cell lookup.
Vec2 rotate_grid(f32 x, f32 y, f32 cos_angle, f32 sin_angle) {
    return Vec2{x * cos_angle + y * sin_angle, -x * sin_angle + y * cos_angle};
}

} // namespace

f32 luminance(const Vec3& color) {
    const f32 value = 0.2126f * finite_or_zero(color.x) + 0.7152f * finite_or_zero(color.y) +
                      0.0722f * finite_or_zero(color.z);
    return saturate(value);
}

f32 dot_coverage(Vec2 uv, f32 lum, f32 cells_across, f32 angle_radians, f32 softness) {
    const f32 cells = std::max(finite_or_zero(cells_across), 1.0f);
    const f32 angle = finite_or_zero(angle_radians);
    const Vec2 rotated = rotate_grid(finite_or_zero(uv.x), finite_or_zero(uv.y), std::cos(angle),
                                     std::sin(angle));
    const f32 grid_x = rotated.x * cells;
    const f32 grid_y = rotated.y * cells;
    const Vec2 local{fract(grid_x) - 0.5f, fract(grid_y) - 0.5f};
    const f32 darkness = 1.0f - saturate(lum);
    return coverage_from_distance(length(local), darkness, softness);
}

void apply_halftone(std::vector<Vec3>& image, int width, int height, const Vec3& ink,
                    const Vec3& paper, f32 cell_size_px, f32 angle_radians, f32 softness) {
    if (width <= 0 || height <= 0 ||
        image.size() != static_cast<usize>(width) * static_cast<usize>(height)) {
        return;
    }
    const f32 cell = std::max(finite_or_zero(cell_size_px), 1.0f);
    const f32 angle = finite_or_zero(angle_radians);
    const f32 cos_angle = std::cos(angle);
    const f32 sin_angle = std::sin(angle);
    const f32 center_x = static_cast<f32>(width) * 0.5f;
    const f32 center_y = static_cast<f32>(height) * 0.5f;

    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const usize index = static_cast<usize>(y) * static_cast<usize>(width) + static_cast<usize>(x);
            const Vec3 pixel = image[index];
            const Vec2 rotated = rotate_grid(static_cast<f32>(x) + 0.5f - center_x,
                                             static_cast<f32>(y) + 0.5f - center_y, cos_angle, sin_angle);
            const Vec2 local{fract(rotated.x / cell) - 0.5f, fract(rotated.y / cell) - 0.5f};
            const f32 coverage =
                coverage_from_distance(length(local), 1.0f - luminance(pixel), softness);
            image[index] = paper + (ink - paper) * coverage;
        }
    }
}

} // namespace whale::halftone

// ==== Stipple.cpp (merged into ScreenSpace) ====


namespace whale::stipple {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 saturate(f32 value) { return std::clamp(finite_or_zero(value), 0.0f, 1.0f); }

f32 luminance_of(const Vec3& color) {
    return 0.2126f * finite_or_zero(color.x) + 0.7152f * finite_or_zero(color.y) +
           0.0722f * finite_or_zero(color.z);
}

u32 hash_pixel(int x, int y, u32 seed) {
    // Wang-style integer hash over the mixed coordinates.
    u32 z = seed + 0x9E3779B9u;
    z ^= static_cast<u32>(x) * 374761393u;
    z ^= static_cast<u32>(y) * 668265263u;
    z = (z ^ (z >> 13)) * 1274126177u;
    return z ^ (z >> 16);
}

} // namespace

f32 stipple_threshold(int x, int y, u32 seed) {
    return static_cast<f32>(hash_pixel(x, y, seed)) / 4294967296.0f;
}

f32 stipple_coverage(int x, int y, f32 lum, u32 seed) {
    const f32 darkness = 1.0f - saturate(lum);
    return stipple_threshold(x, y, seed) < darkness ? 1.0f : 0.0f;
}

void apply_stipple(std::vector<Vec3>& image, int width, int height, const Vec3& ink,
                   const Vec3& paper, u32 seed) {
    if (width <= 0 || height <= 0 ||
        image.size() != static_cast<usize>(width) * static_cast<usize>(height)) {
        return;
    }
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const usize index = static_cast<usize>(y) * static_cast<usize>(width) + static_cast<usize>(x);
            const f32 coverage = stipple_coverage(x, y, luminance_of(image[index]), seed);
            image[index] = coverage > 0.5f ? ink : paper;
        }
    }
}

} // namespace whale::stipple

// ==== Hatch.cpp (merged into ScreenSpace) ====


namespace whale::hatch {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 saturate(f32 value) { return std::clamp(finite_or_zero(value), 0.0f, 1.0f); }

f32 smoothstep(f32 edge0, f32 edge1, f32 x) {
    if (edge0 == edge1) {
        return x >= edge1 ? 1.0f : 0.0f;
    }
    // Works for reversed edges too (edge0 > edge1 gives a falling ramp).
    const f32 t = std::clamp((x - edge0) / (edge1 - edge0), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

f32 fract(f32 value) { return value - std::floor(value); }

f32 luminance_of(const Vec3& color) {
    return 0.2126f * finite_or_zero(color.x) + 0.7152f * finite_or_zero(color.y) +
           0.0722f * finite_or_zero(color.z);
}

// Coverage for one stripe direction at the given darkness level.
f32 stripe_coverage(Vec2 cell_coords, f32 darkness, f32 softness, bool other_diagonal) {
    if (!(darkness > 0.0f)) {
        return 0.0f;
    }
    const f32 u = finite_or_zero(cell_coords.x);
    const f32 v = finite_or_zero(cell_coords.y);
    const f32 phase = fract(other_diagonal ? u - v : u + v);
    const f32 width = darkness * 0.9f;
    const f32 soft = std::clamp(finite_or_zero(softness), 0.0f, 0.5f);
    // 1 inside the line core, 0 outside; the far edge of the cell (phase
    // near 1) wraps back into the line, so fade by distance to the seam.
    const f32 dist_to_line = std::min(phase, 1.0f - phase);
    if (soft <= 0.0f) {
        return dist_to_line < width ? 1.0f : 0.0f;
    }
    return smoothstep(width + soft, width - soft, dist_to_line);
}

} // namespace

f32 hatch_coverage(Vec2 cell_coords, f32 lum, f32 softness) {
    return stripe_coverage(cell_coords, 1.0f - saturate(lum), softness, false);
}

f32 crosshatch_coverage(Vec2 cell_coords, f32 lum, f32 softness) {
    const f32 darkness = 1.0f - saturate(lum);
    const f32 first = stripe_coverage(cell_coords, darkness, softness, false);
    const f32 second_darkness = saturate(darkness * 2.0f - 0.35f);
    const f32 second = stripe_coverage(cell_coords, second_darkness, softness, true);
    return std::max(first, second);
}

void apply_hatch(std::vector<Vec3>& image, int width, int height, const Vec3& ink, f32 pitch_px,
                 f32 angle_radians, bool crosshatch, f32 softness) {
    if (width <= 0 || height <= 0 ||
        image.size() != static_cast<usize>(width) * static_cast<usize>(height)) {
        return;
    }
    const f32 pitch = std::max(finite_or_zero(pitch_px), 1.0f);
    const f32 angle = finite_or_zero(angle_radians);
    const f32 cos_angle = std::cos(angle);
    const f32 sin_angle = std::sin(angle);
    const f32 center_x = static_cast<f32>(width) * 0.5f;
    const f32 center_y = static_cast<f32>(height) * 0.5f;

    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const usize index = static_cast<usize>(y) * static_cast<usize>(width) + static_cast<usize>(x);
            const Vec3 pixel = image[index];
            const f32 rx = static_cast<f32>(x) + 0.5f - center_x;
            const f32 ry = static_cast<f32>(y) + 0.5f - center_y;
            const Vec2 cell{(rx * cos_angle + ry * sin_angle) / pitch,
                            (-rx * sin_angle + ry * cos_angle) / pitch};
            const f32 lum = luminance_of(pixel);
            const f32 coverage = crosshatch ? crosshatch_coverage(cell, lum, softness)
                                            : hatch_coverage(cell, lum, softness);
            if (coverage > 0.0f) {
                image[index] = pixel + (ink * lum - pixel) * coverage;
            }
        }
    }
}

} // namespace whale::hatch

// ==== Sketch.cpp (merged into ScreenSpace) ====


namespace whale::sketch {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 saturate(f32 value) { return std::clamp(finite_or_zero(value), 0.0f, 1.0f); }

f32 luminance_of(const Vec3& color) {
    return 0.2126f * finite_or_zero(color.x) + 0.7152f * finite_or_zero(color.y) +
           0.0722f * finite_or_zero(color.z);
}

int clamp_index(int value, int extent) { return std::clamp(value, 0, extent - 1); }

// Separable Gaussian blur over a luminance field (same clamped-edge
// convention as the smudge RGB passes).
std::vector<f32> blur_luminance(const std::vector<f32>& lum, int width, int height,
                                std::span<const f32> kernel) {
    const int radius = static_cast<int>(kernel.size() / 2);
    std::vector<f32> current = lum;
    for (int pass = 0; pass < 2; ++pass) {
        const bool horizontal = pass == 0;
        std::vector<f32> next(current.size());
        for (int y = 0; y < height; ++y) {
            for (int x = 0; x < width; ++x) {
                f32 sum = 0.0f;
                f32 weight_total = 0.0f;
                for (int tap = -radius; tap <= radius; ++tap) {
                    const f32 weight = finite_or_zero(kernel[static_cast<usize>(tap + radius)]);
                    const int sx = horizontal ? x + tap : x;
                    const int sy = horizontal ? y : y + tap;
                    const int cx = clamp_index(sx, width);
                    const int cy = clamp_index(sy, height);
                    sum += current[static_cast<usize>(cy) * static_cast<usize>(width) +
                                   static_cast<usize>(cx)] *
                           weight;
                    weight_total += weight;
                }
                const usize index = static_cast<usize>(y) * static_cast<usize>(width) +
                                    static_cast<usize>(x);
                next[index] = weight_total > 0.0f ? sum / weight_total : current[index];
            }
        }
        current = std::move(next);
    }
    return current;
}

bool usable(const std::vector<Vec3>& image, int width, int height) {
    return width > 0 && height > 0 &&
           image.size() == static_cast<usize>(width) * static_cast<usize>(height);
}

} // namespace

f32 sketch_luminance(const std::vector<Vec3>& image, int width, int height, int x, int y,
                     int radius, f32 sigma) {
    if (!usable(image, width, height)) {
        return 1.0f;
    }
    std::vector<f32> lum(image.size());
    for (usize i = 0; i < image.size(); ++i) {
        lum[i] = luminance_of(image[i]);
    }
    const std::vector<f32> kernel = smudge::gaussian_kernel(radius, sigma);
    const std::vector<f32> blurred = blur_luminance(lum, width, height, kernel);
    const int cx = clamp_index(x, width);
    const int cy = clamp_index(y, height);
    const usize index = static_cast<usize>(cy) * static_cast<usize>(width) + static_cast<usize>(cx);
    const f32 denominator = blurred[index];
    if (!(denominator > 1e-6f)) {
        return 1.0f;
    }
    return saturate(lum[index] / denominator);
}

void apply_sketch(std::vector<Vec3>& image, int width, int height, int radius, f32 sigma,
                  const Vec3& line, const Vec3& paper) {
    if (!usable(image, width, height)) {
        return;
    }
    std::vector<f32> lum(image.size());
    for (usize i = 0; i < image.size(); ++i) {
        lum[i] = luminance_of(image[i]);
    }
    const std::vector<f32> kernel = smudge::gaussian_kernel(radius, sigma);
    const std::vector<f32> blurred = blur_luminance(lum, width, height, kernel);
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const usize index = static_cast<usize>(y) * static_cast<usize>(width) + static_cast<usize>(x);
            const f32 denominator = blurred[index];
            const f32 sketched = denominator > 1e-6f ? saturate(lum[index] / denominator) : 1.0f;
            image[index] = line + (paper - line) * sketched;
        }
    }
}

} // namespace whale::sketch

// ==== Smudge.cpp (merged into ScreenSpace) ====


namespace whale::smudge {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

const Vec3& texel(const std::vector<Vec3>& image, int width, int height, int x, int y) {
    const int cx = std::clamp(x, 0, width - 1);
    const int cy = std::clamp(y, 0, height - 1);
    return image[static_cast<usize>(cy) * static_cast<usize>(width) + static_cast<usize>(cx)];
}

void blur_pass(std::vector<Vec3>& image, int width, int height, std::span<const f32> kernel,
               bool horizontal) {
    const int radius = static_cast<int>(kernel.size() / 2);
    const std::vector<Vec3> source = image;
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            Vec3 sum{0.0f, 0.0f, 0.0f};
            f32 weight_total = 0.0f;
            for (int tap = -radius; tap <= radius; ++tap) {
                const f32 weight = finite_or_zero(kernel[static_cast<usize>(tap + radius)]);
                const int sx = horizontal ? x + tap : x;
                const int sy = horizontal ? y : y + tap;
                sum += texel(source, width, height, sx, sy) * weight;
                weight_total += weight;
            }
            if (weight_total > 0.0f) {
                image[static_cast<usize>(y) * static_cast<usize>(width) + static_cast<usize>(x)] =
                    sum / weight_total;
            }
        }
    }
}

bool usable(const std::vector<Vec3>& image, int width, int height) {
    return width > 0 && height > 0 &&
           image.size() == static_cast<usize>(width) * static_cast<usize>(height);
}

} // namespace

std::vector<f32> gaussian_kernel(int radius, f32 sigma) {
    if (radius < 1 || !(finite_or_zero(sigma) > 0.0f)) {
        return {1.0f};
    }
    const f32 safe_sigma = finite_or_zero(sigma);
    std::vector<f32> kernel(static_cast<usize>(2 * radius + 1));
    f32 total = 0.0f;
    for (int i = -radius; i <= radius; ++i) {
        const f32 x = static_cast<f32>(i);
        const f32 value = std::exp(-(x * x) / (2.0f * safe_sigma * safe_sigma));
        kernel[static_cast<usize>(i + radius)] = value;
        total += value;
    }
    for (f32& value : kernel) {
        value /= total;
    }
    return kernel;
}

std::vector<f32> box_kernel(int radius) {
    if (radius < 1) {
        return {1.0f};
    }
    const f32 weight = 1.0f / static_cast<f32>(2 * radius + 1);
    return std::vector<f32>(static_cast<usize>(2 * radius + 1), weight);
}

void blur_separable(std::vector<Vec3>& image, int width, int height,
                    std::span<const f32> kernel) {
    if (!usable(image, width, height) || kernel.empty() || kernel.size() % 2 == 0 ||
        kernel.size() == 1) {
        return;
    }
    blur_pass(image, width, height, kernel, true);
    blur_pass(image, width, height, kernel, false);
}

void apply_box_blur(std::vector<Vec3>& image, int width, int height, int radius) {
    blur_separable(image, width, height, box_kernel(radius));
}

void apply_gaussian_blur(std::vector<Vec3>& image, int width, int height, int radius, f32 sigma) {
    blur_separable(image, width, height, gaussian_kernel(radius, sigma));
}

} // namespace whale::smudge

// ==== Terrace.cpp (merged into ScreenSpace) ====


namespace whale::terrace {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 saturate(f32 value) { return std::clamp(finite_or_zero(value), 0.0f, 1.0f); }

int clamped_levels(int levels) {
    if (levels < 2) {
        return 1;
    }
    return std::min(levels, 4096);
}

// Standard sRGB electro-optical transfer pieces, per channel.
f32 linear_to_display(f32 linear) {
    const f32 value = saturate(linear);
    if (value <= 0.0031308f) {
        return 12.92f * value;
    }
    return 1.055f * std::pow(value, 1.0f / 2.4f) - 0.055f;
}

f32 display_to_linear(f32 display) {
    const f32 value = saturate(display);
    if (value <= 0.04045f) {
        return value / 12.92f;
    }
    return std::pow((value + 0.055f) / 1.055f, 2.4f);
}

f32 luminance_of(const Vec3& color) {
    return saturate(0.2126f * finite_or_zero(color.x) + 0.7152f * finite_or_zero(color.y) +
                    0.0722f * finite_or_zero(color.z));
}

} // namespace

f32 quantize_level(f32 display_value, int levels) {
    const int steps = clamped_levels(levels);
    const f32 value = saturate(display_value);
    if (steps < 2) {
        return value;
    }
    const f32 top = static_cast<f32>(steps - 1);
    return std::floor(value * top + 0.5f) / top;
}

Vec3 posterize_color(const Vec3& linear_color, int levels) {
    if (clamped_levels(levels) < 2) {
        return Vec3{saturate(linear_color.x), saturate(linear_color.y), saturate(linear_color.z)};
    }
    return Vec3{display_to_linear(quantize_level(linear_to_display(linear_color.x), levels)),
                display_to_linear(quantize_level(linear_to_display(linear_color.y), levels)),
                display_to_linear(quantize_level(linear_to_display(linear_color.z), levels))};
}

Vec3 posterize_luminance(const Vec3& linear_color, int levels) {
    const Vec3 clean{saturate(linear_color.x), saturate(linear_color.y), saturate(linear_color.z)};
    if (clamped_levels(levels) < 2) {
        return clean;
    }
    const f32 lum = luminance_of(clean);
    if (!(lum > 1e-6f)) {
        return clean;
    }
    const f32 banded_lum =
        display_to_linear(quantize_level(linear_to_display(lum), levels));
    const f32 scale = banded_lum / lum;
    return Vec3{clean.x * scale, clean.y * scale, clean.z * scale};
}

void posterize_image(std::vector<Vec3>& image, int width, int height, int levels) {
    if (width <= 0 || height <= 0 ||
        image.size() != static_cast<usize>(width) * static_cast<usize>(height)) {
        return;
    }
    for (Vec3& pixel : image) {
        pixel = posterize_color(pixel, levels);
    }
}

void posterize_luminance_image(std::vector<Vec3>& image, int width, int height, int levels) {
    if (width <= 0 || height <= 0 ||
        image.size() != static_cast<usize>(width) * static_cast<usize>(height)) {
        return;
    }
    for (Vec3& pixel : image) {
        pixel = posterize_luminance(pixel, levels);
    }
}

} // namespace whale::terrace


// ==== Mottle.cpp (merged into ScreenSpace) ====


namespace whale::mottle {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 fade(f32 t) { return t * t * (3.0f - 2.0f * t); }

f32 lerp(f32 a, f32 b, f32 t) { return a + (b - a) * t; }

u32 hash_cell(i32 x, i32 y, u32 seed) {
    u32 z = seed + 0x9E3779B9u;
    z ^= static_cast<u32>(x) * 374761393u;
    z ^= static_cast<u32>(y) * 668265263u;
    z = (z ^ (z >> 13)) * 1274126177u;
    return z ^ (z >> 16);
}

} // namespace

f32 lattice_random(i32 x, i32 y, u32 seed) {
    return static_cast<f32>(hash_cell(x, y, seed) >> 8) / 16777216.0f;
}

f32 value_noise(f32 x, f32 y, u32 seed) {
    const f32 fx = finite_or_zero(x);
    const f32 fy = finite_or_zero(y);
    const i32 xi = static_cast<i32>(std::floor(fx));
    const i32 yi = static_cast<i32>(std::floor(fy));
    const f32 tx = fade(fx - static_cast<f32>(xi));
    const f32 ty = fade(fy - static_cast<f32>(yi));
    const f32 c00 = lattice_random(xi, yi, seed);
    const f32 c10 = lattice_random(xi + 1, yi, seed);
    const f32 c01 = lattice_random(xi, yi + 1, seed);
    const f32 c11 = lattice_random(xi + 1, yi + 1, seed);
    return lerp(lerp(c00, c10, tx), lerp(c01, c11, tx), ty);
}

f32 fbm(f32 x, f32 y, int octaves, f32 lacunarity, f32 gain, u32 seed) {
    const int octave_count = std::clamp(octaves, 1, 16);
    f32 frequency = 1.0f;
    f32 step_lacunarity = finite_or_zero(lacunarity);
    if (!(step_lacunarity > 1.0f)) {
        step_lacunarity = 2.0f;
    }
    f32 amplitude = 1.0f;
    const f32 step_gain = std::clamp(finite_or_zero(gain), 0.0f, 1.0f);
    f32 sum = 0.0f;
    f32 normalization = 0.0f;
    for (int octave = 0; octave < octave_count; ++octave) {
        const u32 octave_seed = seed + static_cast<u32>(octave) * 0x9E3779B9u;
        sum += amplitude * value_noise(x * frequency, y * frequency, octave_seed);
        normalization += amplitude;
        amplitude *= step_gain;
        frequency *= step_lacunarity;
    }
    if (!(normalization > 0.0f)) {
        return 0.0f;
    }
    return sum / normalization;
}

Vec2 feature_point(i32 cell_x, i32 cell_y, u32 seed) {
    const f32 jx = lattice_random(cell_x, cell_y, seed ^ 0xA511E9B3u);
    const f32 jy = lattice_random(cell_x, cell_y, seed ^ 0x9F2C4D1Bu);
    return Vec2{static_cast<f32>(cell_x) + jx, static_cast<f32>(cell_y) + jy};
}

namespace {

void voronoi_two_nearest(f32 fx, f32 fy, u32 seed, f32& nearest, f32& second) {
    const i32 cx = static_cast<i32>(std::floor(fx));
    const i32 cy = static_cast<i32>(std::floor(fy));
    f32 best = 1.0e30f;
    f32 runner_up = 1.0e30f;
    for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
            const Vec2 feature = feature_point(cx + dx, cy + dy, seed);
            const f32 ex = feature.x - fx;
            const f32 ey = feature.y - fy;
            const f32 d2 = ex * ex + ey * ey;
            if (d2 < best) {
                runner_up = best;
                best = d2;
            } else if (d2 < runner_up) {
                runner_up = d2;
            }
        }
    }
    nearest = std::sqrt(best);
    second = std::sqrt(runner_up);
}

} // namespace

f32 voronoi_distance(f32 x, f32 y, u32 seed) {
    f32 nearest = 0.0f;
    f32 second = 0.0f;
    voronoi_two_nearest(finite_or_zero(x), finite_or_zero(y), seed, nearest, second);
    return nearest;
}

f32 voronoi_second_distance(f32 x, f32 y, u32 seed) {
    f32 nearest = 0.0f;
    f32 second = 0.0f;
    voronoi_two_nearest(finite_or_zero(x), finite_or_zero(y), seed, nearest, second);
    return second;
}

Vec2 curl_noise(f32 x, f32 y, u32 seed) {
    constexpr f32 kEpsilon = 0.01f;
    const f32 fx = finite_or_zero(x);
    const f32 fy = finite_or_zero(y);
    const f32 ddy = (value_noise(fx, fy + kEpsilon, seed) - value_noise(fx, fy - kEpsilon, seed)) /
                    (2.0f * kEpsilon);
    const f32 ddx = (value_noise(fx + kEpsilon, fy, seed) - value_noise(fx - kEpsilon, fy, seed)) /
                    (2.0f * kEpsilon);
    return Vec2{ddy, -ddx};
}

} // namespace whale::mottle

