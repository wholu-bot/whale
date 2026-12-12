#include "whale/probe/Probe.h"

#include <algorithm>
#include <cmath>

namespace whale::probe {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 unit(f32 value) { return std::clamp(finite_or_zero(value), 0.0f, 1.0f); }

f32 safemax(f32 value, f32 floor_value) {
    return std::fmax(finite_or_zero(value), floor_value);
}

} // namespace

f32 sample_device_depth(const DepthField& field, Vec2 uv) {
    if (field.width <= 0 || field.height <= 0 ||
        field.device_depth.size() !=
            static_cast<usize>(field.width) * static_cast<usize>(field.height)) {
        return 0.0f;
    }
    // Nearest-neighbour, clamped to the border texel.
    const f32 u = unit(uv.x);
    const f32 v = unit(uv.y);
    const auto x = static_cast<u32>(std::floor(u * static_cast<f32>(field.width)));
    const auto y = static_cast<u32>(std::floor(v * static_cast<f32>(field.height)));
    const u32 clamped_x = std::fmin(x, static_cast<u32>(field.width - 1));
    const u32 clamped_y = std::fmin(y, static_cast<u32>(field.height - 1));
    return field.device_depth[static_cast<usize>(clamped_y) * static_cast<usize>(field.width) +
                              static_cast<usize>(clamped_x)];
}

f32 thickness_band(const ScreenRay& ray, u32 steps, f32 thickness_scale) {
    const u32 count = std::max(steps, 1u);
    const f32 step = 1.0f / static_cast<f32>(count);
    // The band scales with how far the ray travels along the thickness axis,
    // and with the step size, so a long thin ray does not punch through thin
    // geometry that a steep one would clear.
    const f32 travel =
        std::fabs(finite_or_zero(ray.end_thickness) - finite_or_zero(ray.start_thickness));
    return std::fmax(travel * step * safemax(thickness_scale, 0.0f), 0.0f);
}

RayHit cast_screen_ray(const ScreenRay& ray, const DepthField& field, u32 steps, f32 dither,
                      f32 thickness_scale, bool hair_mode, f32 ray_length) {
    RayHit hit;
    if (field.width <= 0 || field.height <= 0 ||
        field.device_depth.size() !=
            static_cast<usize>(field.width) * static_cast<usize>(field.height)) {
        hit.reached_end = true;
        return hit;
    }
    const u32 count = std::max(steps, 1u);
    const f32 length = std::fmax(finite_or_zero(ray_length), 0.0f);
    const f32 step = 1.0f / static_cast<f32>(count);

    // The first sample is offset by the dither, so neighbouring pixels stride the
    // ray differently and their hit quantisation decorrelates.
    const f32 step_offset = unit(dither) - 0.5f;
    const f32 band = thickness_band(ray, count, thickness_scale);

    // The ray's own pixel is excluded, or every ray reports a hit at itself.
    const f32 start_depth = sample_device_depth(field, ray.start_uv);

    f32 t = step_offset * step + step;
    for (u32 i = 0; i < count; ++i) {
        // The sample position is a linear interpolation of the endpoints, in both
        // the screen plane and the thickness axis.
        const f32 mix = std::clamp(t, 0.0f, 1.0f);
        const Vec2 uv{ray.start_uv.x + (ray.end_uv.x - ray.start_uv.x) * mix,
                      ray.start_uv.y + (ray.end_uv.y - ray.start_uv.y) * mix};
        const f32 thickness = ray.start_thickness +
                              (ray.end_thickness - ray.start_thickness) * mix;
        const f32 depth = sample_device_depth(field, uv);

        const bool self_intersection = depth == start_depth && !hair_mode;
        if (!self_intersection && band > 0.0f) {
            // A hit is a sample the ray has passed behind, by less than the
            // acceptance band's width. Anything further behind is something the
            // ray has already crossed over, not something blocking it.
            const f32 difference = thickness - depth;
            const f32 hit_amount = std::fabs(difference + band);
            if (hit_amount < band) {
                hit.distance = length * t;
                hit.uv = uv;
                hit.on_screen = true;
                hit.reached_end = false;
                return hit;
            }
        }
        t += step;
    }
    hit.distance = -1.0f;
    hit.on_screen = false;
    hit.reached_end = true;
    return hit;
}

} // namespace whale::probe