#include "whale/span/Span.h"

#include <algorithm>
#include <cmath>

namespace whale::span {
namespace {

// The half-kernel and the centimetre-to-millimetre conversion both cancel in the
// chain: the profile term arrives already divided by the kernel size, and the
// projection multiplies it straight back out. What survives is the profile
// radius and the half that separates a diameter from a radius, so the
// implementation keeps the cancellation explicit rather than carrying two
// constants that multiply to a point where they were never used.

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 safemax(f32 value, f32 floor_value) {
    return std::fmax(finite_or_zero(value), floor_value);
}

} // namespace

Vec2 offset_per_millimetre(const Projection& projection) {
    const f32 world = safemax(projection.world_unit_scale, 0.0f);
    const f32 radius = std::fmax(finite_or_zero(projection.radius_scale), 0.0f);
    const f32 depth = safemax(projection.depth, 1.0e-4f);
    const f32 viewport = std::fmax(finite_or_zero(projection.viewport_width), 1.0e-4f);
    const f32 width = std::fmax(finite_or_zero(projection.extent_width), 1.0e-4f);
    const f32 height = std::fmax(finite_or_zero(projection.extent_height), 1.0e-4f);

    // Dividing by depth is the part that makes the same physical length reach a
    // shorter texture offset the further away the surface is. Dividing by the
    // texture's own width is the part that keeps the offset normalised: the
    // offset is measured in texture units, not texels, so a texture allocated at
    // a lower resolution covers a *larger* fraction of itself with the same
    // physical distance.
    const f32 shared =
        world * (0.5f * radius) * (viewport / width) / depth;
    // The vertical axis covers the same physical frustum with a different
    // texel count, so its normalised offset differs by exactly that ratio.
    return Vec2{shared, shared * (width / height)};
}

Vec2 millimetres_per_offset(const Projection& projection) {
    const Vec2 forward = offset_per_millimetre(projection);
    return Vec2{1.0f / safemax(forward.x, 1.0e-9f), 1.0f / safemax(forward.y, 1.0e-9f)};
}

f32 millimetres_per_texel(const Projection& projection) {
    const Vec2 scale = offset_per_millimetre(projection);
    const f32 width = std::fmax(finite_or_zero(projection.extent_width), 1.0e-4f);
    const f32 height = std::fmax(finite_or_zero(projection.extent_height), 1.0e-4f);
    // Averaging the two axes is more stable than picking one, because the two
    // axes disagree whenever the texture is not square -- which is always. With
    // a square frustum the two terms agree exactly, so the average is the same
    // number on either axis and the choice of average is only about noise.
    const f32 x = 1.0f / safemax(scale.x * width, 1.0e-9f);
    const f32 y = 1.0f / safemax(scale.y * height, 1.0e-9f);
    return 0.5f * (x + y);
}

f32 render_scale(const Projection& projection) {
    const f32 viewport = std::fmax(finite_or_zero(projection.viewport_width), 1.0e-4f);
    const f32 width = std::fmax(finite_or_zero(projection.extent_width), 0.0f);
    return std::clamp(width / viewport, 0.0f, 1.0e6f);
}

f32 diffusion_cdf(f32 mean_free_path_mm, f32 radius_mm) {
    const f32 path = safemax(mean_free_path_mm, 1.0e-6f);
    const f32 radius = std::fmax(finite_or_zero(radius_mm), 0.0f);
    const f32 near = std::exp(-radius / path);
    return std::clamp(1.0f - 0.25f * near - 0.75f * std::exp(-radius / (3.0f * path)), 0.0f, 1.0f);
}

} // namespace whale::span