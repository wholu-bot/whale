#include "whale/vista/Vista.h"

#include <algorithm>
#include <cmath>

namespace whale::vista {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

// The projection distance: a negative or non-finite distance reads as plain
// perspective, never as a centre in front of the eye.
f32 clean_distance(f32 distance) { return std::max(0.0f, finite_or_zero(distance)); }

} // namespace

Vec2 panini_project(Vec2 slope, f32 distance, f32 vertical) {
    const f32 x = finite_or_zero(slope.x);
    const f32 y = finite_or_zero(slope.y);
    const f32 d = clean_distance(distance);
    const f32 s = finite_or_zero(vertical);

    // The ray's angle from the forward axis, sideways. `hypot` keeps the
    // reciprocal honest for enormous slopes, where x*x alone would overflow
    // and the angle is indistinguishable from square-on.
    const f32 cos_phi = 1.0f / std::hypot(1.0f, x);
    const f32 sin_phi = x * cos_phi;

    // Rays are pulled towards the centre as the projection centre retreats:
    // at the forward direction the scale is one, and square-on it is
    // (d + 1)/d, the horizontal asymptote.
    const f32 scale = (d + 1.0f) / (d + cos_phi);

    // The vertical coordinate has two natural readings. Uncompressed, the
    // ray's height is its slope scaled by cos(phi); fully compressed, the
    // sideways scale applies to the slope itself, so height and width are
    // treated alike. `vertical` blends between them.
    const f32 uncompressed = y * cos_phi;
    const f32 compressed = y;
    const f32 height = uncompressed * (1.0f - s) + compressed * s;

    return Vec2{scale * sin_phi, scale * height};
}

Vec2 panini_unproject(Vec2 projected, f32 distance, f32 vertical) {
    const f32 screen_x = finite_or_zero(projected.x);
    const f32 screen_y = finite_or_zero(projected.y);
    const f32 d = clean_distance(distance);
    const f32 s = finite_or_zero(vertical);

    // The sideways coordinate, normalised by the same (d + 1) the projection
    // divides by. Past the asymptote there is no ray to recover, so the
    // coordinate is clamped just inside it.
    f32 k = screen_x / (d + 1.0f);
    if (d > 0.0f) {
        const f32 limit = (1.0f - 1.0e-6f) / d;
        k = std::clamp(k, -limit, limit);
    }

    // x = (d + 1) sin(phi) / (d + cos(phi)) is a quadratic in cos(phi) once
    // normalised, and its root in range of a cosine is the one below: at
    // k = 0 it returns exactly 1.
    const f32 discriminant = std::max(0.0f, 1.0f - k * k * (d * d - 1.0f));
    const f32 cos_phi =
        std::max(1.0e-12f, (-d * k * k + std::sqrt(discriminant)) / (1.0f + k * k));
    const f32 scale = (d + 1.0f) / (d + cos_phi);
    const f32 sin_phi = k * (d + cos_phi);

    // The slope is the tangent of the recovered angle. The vertical slope
    // then follows from the projected height divided by the same blend the
    // projection applied.
    const f32 height_blend = cos_phi * (1.0f - s) + s;
    const f32 slope_x = finite_or_zero(sin_phi / cos_phi);
    const f32 slope_y = finite_or_zero(screen_y / (scale * height_blend));
    return Vec2{slope_x, slope_y};
}

} // namespace whale::vista
