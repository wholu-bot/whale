#include "whale/bulge/Bulge.h"

#include <algorithm>
#include <cmath>

#include "whale/renderer/PbrMath.h"

namespace whale::bulge {
namespace {

constexpr f32 kPi = 3.14159265358979323846f;
constexpr f32 kInvSqrt3 = 0.5773502691896258f; // 1 / sqrt(3)
constexpr f32 kMinProjectedArea = 1.0e-8f;

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

// The width scale of this module is a squared axis ratio in [0, 1]. Zero is
// kept: the needle is a legitimate endpoint of the area forms, even though
// it carries no density.
f32 clean_alpha2(f32 alpha2) {
    return std::clamp(finite_or_zero(alpha2), 0.0f, 1.0f);
}

f32 clamp01(f32 value) { return std::clamp(finite_or_zero(value), 0.0f, 1.0f); }

Vec3 clean_axes(const Vec3& axes) {
    return {std::fmax(finite_or_zero(axes.x), 0.0f), std::fmax(finite_or_zero(axes.y), 0.0f),
            std::fmax(finite_or_zero(axes.z), 0.0f)};
}

Vec3 clean_components(const Vec3& value) {
    return {finite_or_zero(value.x), finite_or_zero(value.y), finite_or_zero(value.z)};
}

// A unit vector along `value`, or `fallback` when there is no direction to
// speak of. The stretched view of a needle seen edge-on is exactly this
// case, and an unguarded normalize would hand the sampler a zero axis. The
// vector is scaled by its largest component first, so a view of enormous
// (but finite) length normalizes instead of overflowing into the fallback.
Vec3 safe_normalize_or(const Vec3& value, const Vec3& fallback) {
    const f32 scale =
        std::fmax(std::fabs(value.x), std::fmax(std::fabs(value.y), std::fabs(value.z)));
    if (!(scale > 0.0f) || !std::isfinite(scale)) {
        return fallback;
    }
    const Vec3 scaled = value / scale;
    const f32 squared = length_squared(scaled);
    if (!(squared > 0.0f) || !std::isfinite(squared)) {
        return fallback;
    }
    return scaled / std::sqrt(squared);
}

// A uniform direction on the sphere from two samples in [0, 1]: azimuth
// around the pole, cosine of the polar angle spread evenly over [-1, 1].
Vec3 uniform_sphere_dir(Vec2 e) {
    const f32 phi = 2.0f * kPi * e.x;
    const f32 cos_theta = 1.0f - 2.0f * e.y;
    const f32 sin_theta = std::sqrt(std::fmax(1.0f - cos_theta * cos_theta, 0.0f));
    return {sin_theta * std::cos(phi), sin_theta * std::sin(phi), cos_theta};
}

// A cosine-weighted direction about `axis`, drawn the reflected way: a
// uniform sphere direction swung through the axis and halved by the
// normalize. Its density about the axis is the cosine, which is the
// property the sampler below relies on; the density it reports while
// drawing is discarded there in favour of the visible density.
Vec3 cosine_bounce_dir(Vec2 e, const Vec3& axis) {
    const Vec3 sum = axis + uniform_sphere_dir(e);
    return safe_normalize_or(sum, axis);
}

} // namespace

f32 projected_area(f32 alpha2, f32 no_v) {
    const f32 a2 = clean_alpha2(alpha2);
    const f32 nv = finite_or_zero(no_v);
    // NoV^2 + a2 * (1 - NoV^2), written so the radicand reads as a sum of
    // two non-negative parts for any no_v.
    return std::sqrt(std::fmax(a2 + nv * nv * (1.0f - a2), 0.0f));
}

f32 projected_area(const Vec3& axes, const Vec3& dir) {
    return length(clean_axes(axes) * clean_components(dir));
}

f32 surface_area(f32 alpha2) {
    const f32 a2 = clean_alpha2(alpha2);
    const f32 alpha = std::sqrt(a2);
    return (1.0f - kInvSqrt3) * (2.0f * alpha + 1.0f) +
           (1.0f + kInvSqrt3) * std::sqrt(2.0f * a2 + 1.0f);
}

f32 surface_area(const Vec3& axes) {
    const Vec3 a = clean_axes(axes);
    return (1.0f - kInvSqrt3) * (a.x + a.y + a.z) + (1.0f + kInvSqrt3) * length(a);
}

f32 visible_density(f32 alpha2, f32 no_v, f32 vo_m, f32 no_m) {
    const f32 a2 = clean_alpha2(alpha2);
    if (!(a2 > 0.0f)) {
        // A needle's density is a spike on the axis; at any finite point
        // that is zero density, and evaluating the form at the spike
        // itself would divide zero by zero.
        return 0.0f;
    }
    const f32 area = projected_area(a2, no_v);
    if (!(area > kMinProjectedArea)) {
        return 0.0f;
    }
    const f32 seen = clamp01(vo_m);
    if (!(seen > 0.0f)) {
        return 0.0f;
    }
    const f32 density =
        whale::renderer::pbr::distribution_ggx(finite_or_zero(no_m), a2);
    return finite_or_zero(seen * density / area);
}

VisibleSample sample_visible(Vec2 e, f32 alpha2, Vec3 view) {
    const f32 a2 = clean_alpha2(alpha2);
    const Vec2 samples{clamp01(e.x), clamp01(e.y)};

    const Vec3 cleaned = clean_components(view);
    if (!(length_squared(cleaned) > 1.0e-12f)) {
        return VisibleSample{Vec3{0.0f, 0.0f, 1.0f}, 0.0f};
    }
    const Vec3 unit_view = safe_normalize_or(cleaned, Vec3{0.0f, 0.0f, 1.0f});

    // Stretch the view by the ellipsoid's axes into the sphere it came
    // from, draw there, and stretch back. A needle seen edge-on stretches
    // to nothing; the fallback axis keeps the draw defined, at a density
    // the visible-density form below then reads honestly.
    const f32 alpha = std::sqrt(a2);
    const Vec3 axes{alpha, alpha, 1.0f};
    const Vec3 sphere_view = safe_normalize_or(unit_view * axes, Vec3{0.0f, 0.0f, 1.0f});
    const Vec3 sphere_micro = cosine_bounce_dir(samples, sphere_view);
    const Vec3 micro = safe_normalize_or(sphere_micro * axes, Vec3{0.0f, 0.0f, 1.0f});

    const f32 pdf = visible_density(a2, unit_view.z, dot(unit_view, micro), micro.z);
    return VisibleSample{micro, pdf};
}

f32 combined_alpha2(f32 geo_alpha2, f32 mat_alpha2) {
    const f32 geo2 = clean_alpha2(geo_alpha2);
    const f32 mat2 = clean_alpha2(mat_alpha2);
    const f32 geo = std::sqrt(geo2);
    const f32 mat = std::sqrt(mat2);
    const f32 cross = geo * mat;
    // Ordered so swapping the widths is bitwise invisible: the two
    // squared terms add first, and every other term is a symmetric product.
    return (geo2 + mat2 + cross) / (1.0f + cross + geo2 * mat2);
}

f32 diffuse_sphere_factor(f32 sphere_vo_l) {
    const f32 t = std::clamp(finite_or_zero(sphere_vo_l), -1.0f, 1.0f);
    const f32 shifted = t + 1.0f;
    return shifted * shifted * 0.115f + shifted * 0.1f;
}

} // namespace whale::bulge
