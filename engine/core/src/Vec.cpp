#include "whale/math/Vec.h"

#include <algorithm>
#include <cmath>
#include <limits>

// ==== Vec2ops.cpp ====


namespace whale::vec2ops {
namespace {

constexpr f64 kPiD = 3.14159265358979323846;
constexpr f64 kRadToDeg = 180.0 / kPiD;
constexpr f64 kDegToRad = kPiD / 180.0;

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f64 cx(const Vec2& v) { return static_cast<f64>(finite_or_zero(v.x)); }
f64 cy(const Vec2& v) { return static_cast<f64>(finite_or_zero(v.y)); }

Vec2 clean(const Vec2& v) { return Vec2{finite_or_zero(v.x), finite_or_zero(v.y)}; }

f32 min_component(f32 a, f32 b) {
    if (std::isnan(a)) {
        return b;
    }
    if (std::isnan(b)) {
        return a;
    }
    return std::min(a, b);
}

f32 max_component(f32 a, f32 b) {
    if (std::isnan(a)) {
        return b;
    }
    if (std::isnan(b)) {
        return a;
    }
    return std::max(a, b);
}

f32 sanitized_tolerance(f32 tolerance) { return std::abs(finite_or_zero(tolerance)); }

} // namespace

f64 dot2(const Vec2& a, const Vec2& b) { return cx(a) * cx(b) + cy(a) * cy(b); }

f64 cross2(const Vec2& a, const Vec2& b) { return cx(a) * cy(b) - cy(a) * cx(b); }

f64 length_squared2(const Vec2& v) { return dot2(v, v); }

f32 length2(const Vec2& v) { return static_cast<f32>(std::sqrt(length_squared2(v))); }

f64 distance_squared2(const Vec2& a, const Vec2& b) {
    const f64 dx = cx(a) - cx(b);
    const f64 dy = cy(a) - cy(b);
    return dx * dx + dy * dy;
}

f32 distance2(const Vec2& a, const Vec2& b) {
    return static_cast<f32>(std::sqrt(distance_squared2(a, b)));
}

bool is_finite2(const Vec2& v) { return std::isfinite(v.x) && std::isfinite(v.y); }

bool is_nearly_zero2(const Vec2& v, f32 tolerance) {
    const f32 tol = sanitized_tolerance(tolerance);
    return std::abs(finite_or_zero(v.x)) <= tol && std::abs(finite_or_zero(v.y)) <= tol;
}

bool is_unit2(const Vec2& v, f32 tolerance) {
    const f32 tol = sanitized_tolerance(tolerance);
    return std::abs(1.0 - length_squared2(v)) <= static_cast<f64>(tol);
}

Vec2 normalized2(const Vec2& v, f32 tolerance) {
    const Vec2 c = clean(v);
    const f64 len = std::sqrt(length_squared2(c));
    if (!(len > static_cast<f64>(sanitized_tolerance(tolerance)))) {
        return Vec2{0.0f, 0.0f};
    }
    const f32 inv = static_cast<f32>(1.0 / len);
    return Vec2{c.x * inv, c.y * inv};
}

f32 angle_between(const Vec2& a, const Vec2& b) {
    if (length_squared2(a) <= 0.0 || length_squared2(b) <= 0.0) {
        return 0.0f;
    }
    return static_cast<f32>(std::atan2(std::abs(cross2(a, b)), dot2(a, b)));
}

f32 signed_angle_between(const Vec2& a, const Vec2& b) {
    if (length_squared2(a) <= 0.0 || length_squared2(b) <= 0.0) {
        return 0.0f;
    }
    return static_cast<f32>(std::atan2(cross2(a, b), dot2(a, b)));
}

f32 heading_degrees(const Vec2& v) {
    const Vec2 c = clean(v);
    if (c.x == 0.0f && c.y == 0.0f) {
        return 0.0f;
    }
    return static_cast<f32>(std::atan2(static_cast<f64>(c.y), static_cast<f64>(c.x)) * kRadToDeg);
}

Vec2 from_heading_degrees(f32 degrees, f32 length) {
    const f64 rad = static_cast<f64>(finite_or_zero(degrees)) * kDegToRad;
    const f32 len = finite_or_zero(length);
    return Vec2{static_cast<f32>(std::cos(rad)) * len, static_cast<f32>(std::sin(rad)) * len};
}

Vec2 rotated_radians(const Vec2& v, f32 radians) {
    const Vec2 c = clean(v);
    const f64 rad = static_cast<f64>(finite_or_zero(radians));
    const f64 cs = std::cos(rad);
    const f64 sn = std::sin(rad);
    return Vec2{static_cast<f32>(cs * c.x - sn * c.y), static_cast<f32>(sn * c.x + cs * c.y)};
}

Vec2 rotated_degrees(const Vec2& v, f32 degrees) {
    return rotated_radians(v, static_cast<f32>(finite_or_zero(degrees) * kDegToRad));
}

Vec2 perpendicular_ccw(const Vec2& v) { return Vec2{-v.y, v.x}; }
Vec2 perpendicular_cw(const Vec2& v) { return Vec2{v.y, -v.x}; }

Vec2 project_onto(const Vec2& v, const Vec2& onto) {
    const f64 denom = length_squared2(onto);
    if (!(denom > 0.0)) {
        return Vec2{0.0f, 0.0f};
    }
    const f64 scale = dot2(v, onto) / denom;
    const Vec2 o = clean(onto);
    return Vec2{static_cast<f32>(o.x * scale), static_cast<f32>(o.y * scale)};
}

Vec2 rejection_from(const Vec2& v, const Vec2& onto) {
    const Vec2 projected = project_onto(v, onto);
    const Vec2 c = clean(v);
    return Vec2{c.x - projected.x, c.y - projected.y};
}

Vec2 reflect2(const Vec2& v, const Vec2& normal) {
    const Vec2 n = normalized2(normal);
    if (n.x == 0.0f && n.y == 0.0f) {
        return v;
    }
    const Vec2 c = clean(v);
    const f64 d = dot2(c, n);
    return Vec2{static_cast<f32>(c.x - 2.0 * d * n.x), static_cast<f32>(c.y - 2.0 * d * n.y)};
}

bool nearly_equal2(const Vec2& a, const Vec2& b, f32 tolerance) noexcept {
    const f32 tol = std::abs(finite_or_zero(tolerance));
    return std::abs(finite_or_zero(a.x) - finite_or_zero(b.x)) <= tol &&
           std::abs(finite_or_zero(a.y) - finite_or_zero(b.y)) <= tol;
}

f64 manhattan_distance2(const Vec2& a, const Vec2& b) noexcept {
    return static_cast<f64>(std::abs(static_cast<f64>(finite_or_zero(a.x)) - finite_or_zero(b.x))) +
           std::abs(static_cast<f64>(finite_or_zero(a.y)) - finite_or_zero(b.y));
}

f32 chebyshev_distance2(const Vec2& a, const Vec2& b) noexcept {
    return std::max(std::abs(finite_or_zero(a.x) - finite_or_zero(b.x)),
                    std::abs(finite_or_zero(a.y) - finite_or_zero(b.y)));
}

Vec2 component_min2(const Vec2& a, const Vec2& b) {
    return Vec2{min_component(a.x, b.x), min_component(a.y, b.y)};
}

Vec2 component_max2(const Vec2& a, const Vec2& b) {
    return Vec2{max_component(a.x, b.x), max_component(a.y, b.y)};
}

Vec2 component_clamped2(const Vec2& v, const Vec2& lo, const Vec2& hi) {
    const auto clamp_one = [](f32 value, f32 low, f32 high) {
        const f32 l = std::min(low, high);
        const f32 h = std::max(low, high);
        if (std::isnan(value)) {
            return l;
        }
        return std::clamp(value, l, h);
    };
    return Vec2{clamp_one(v.x, lo.x, hi.x), clamp_one(v.y, lo.y, hi.y)};
}

Vec2 component_abs2(const Vec2& v) {
    return Vec2{std::abs(finite_or_zero(v.x)), std::abs(finite_or_zero(v.y))};
}

Vec2 lerp2(const Vec2& a, const Vec2& b, f32 t) {
    const f32 s = std::isfinite(t) ? std::clamp(t, 0.0f, 1.0f) : (t > 0.0f ? 1.0f : 0.0f);
    const auto blend = [s](f32 x, f32 y) { return x + (y - x) * s; };
    return Vec2{blend(a.x, b.x), blend(a.y, b.y)};
}

} // namespace whale::vec2ops

// ==== Vec3ops.cpp ====


namespace whale::vec3ops {
namespace {

f32 finite_or_zero(f32 value) noexcept { return std::isfinite(value) ? value : 0.0f; }

Vec3 clean(const Vec3& value) noexcept {
    return Vec3{finite_or_zero(value.x), finite_or_zero(value.y), finite_or_zero(value.z)};
}

f32 sane_tolerance(f32 tolerance) noexcept { return std::abs(finite_or_zero(tolerance)); }

f32 min_component(f32 a, f32 b) noexcept {
    if (std::isnan(a)) {
        return b;
    }
    if (std::isnan(b)) {
        return a;
    }
    return std::min(a, b);
}

f32 max_component(f32 a, f32 b) noexcept {
    if (std::isnan(a)) {
        return b;
    }
    if (std::isnan(b)) {
        return a;
    }
    return std::max(a, b);
}

f64 length_of(const Vec3& value) noexcept {
    const Vec3 c = clean(value);
    return std::sqrt(static_cast<f64>(c.x) * c.x + static_cast<f64>(c.y) * c.y +
                     static_cast<f64>(c.z) * c.z);
}

Vec3 normalized_or_zero(const Vec3& value) noexcept {
    const Vec3 c = clean(value);
    const f64 len = length_of(c);
    if (!(len > 1e-12)) {
        return Vec3{0.0f, 0.0f, 0.0f};
    }
    const f32 inv = static_cast<f32>(1.0 / len);
    return Vec3{c.x * inv, c.y * inv, c.z * inv};
}

f64 dot_of(const Vec3& a, const Vec3& b) noexcept {
    const Vec3 x = clean(a);
    const Vec3 y = clean(b);
    return static_cast<f64>(x.x) * y.x + static_cast<f64>(x.y) * y.y + static_cast<f64>(x.z) * y.z;
}

} // namespace

bool nearly_equal(const Vec3& a, const Vec3& b, f32 tolerance) noexcept {
    const f32 tol = sane_tolerance(tolerance);
    return std::abs(finite_or_zero(a.x) - finite_or_zero(b.x)) <= tol &&
           std::abs(finite_or_zero(a.y) - finite_or_zero(b.y)) <= tol &&
           std::abs(finite_or_zero(a.z) - finite_or_zero(b.z)) <= tol;
}

bool all_components_equal(const Vec3& v, f32 tolerance) noexcept {
    const f32 tol = sane_tolerance(tolerance);
    const f32 x = finite_or_zero(v.x);
    const f32 y = finite_or_zero(v.y);
    const f32 z = finite_or_zero(v.z);
    return std::abs(x - y) <= tol && std::abs(x - z) <= tol && std::abs(y - z) <= tol;
}

Vec3 component_min(const Vec3& a, const Vec3& b) noexcept {
    return Vec3{min_component(a.x, b.x), min_component(a.y, b.y), min_component(a.z, b.z)};
}

Vec3 component_max(const Vec3& a, const Vec3& b) noexcept {
    return Vec3{max_component(a.x, b.x), max_component(a.y, b.y), max_component(a.z, b.z)};
}

Vec3 component_clamped(const Vec3& v, const Vec3& lo, const Vec3& hi) noexcept {
    const auto clamp_one = [](f32 value, f32 low, f32 high) {
        const f32 l = std::min(low, high);
        const f32 h = std::max(low, high);
        if (std::isnan(value)) {
            return l;
        }
        return std::clamp(value, l, h);
    };
    return Vec3{clamp_one(v.x, lo.x, hi.x), clamp_one(v.y, lo.y, hi.y),
                clamp_one(v.z, lo.z, hi.z)};
}

Vec3 component_abs(const Vec3& v) noexcept {
    return Vec3{std::abs(finite_or_zero(v.x)), std::abs(finite_or_zero(v.y)),
                std::abs(finite_or_zero(v.z))};
}

f64 manhattan_distance(const Vec3& a, const Vec3& b) noexcept {
    const Vec3 x = clean(a);
    const Vec3 y = clean(b);
    return static_cast<f64>(std::abs(x.x - y.x)) + std::abs(static_cast<f64>(x.y) - y.y) +
           std::abs(static_cast<f64>(x.z) - y.z);
}

f32 chebyshev_distance(const Vec3& a, const Vec3& b) noexcept {
    const Vec3 x = clean(a);
    const Vec3 y = clean(b);
    return std::max({std::abs(x.x - y.x), std::abs(x.y - y.y), std::abs(x.z - y.z)});
}

Vec3 reflect(const Vec3& incident, const Vec3& normal) noexcept {
    const Vec3 n = normalized_or_zero(normal);
    if (n.x == 0.0f && n.y == 0.0f && n.z == 0.0f) {
        return incident;
    }
    const Vec3 v = clean(incident);
    const f64 d = dot_of(v, n);
    return Vec3{static_cast<f32>(v.x - 2.0 * d * n.x), static_cast<f32>(v.y - 2.0 * d * n.y),
                static_cast<f32>(v.z - 2.0 * d * n.z)};
}

Vec3 project_onto(const Vec3& v, const Vec3& onto) noexcept {
    const Vec3 o = clean(onto);
    const f64 denom = dot_of(o, o);
    if (!(denom > 0.0)) {
        return Vec3{0.0f, 0.0f, 0.0f};
    }
    const f64 scale = dot_of(v, o) / denom;
    return Vec3{static_cast<f32>(o.x * scale), static_cast<f32>(o.y * scale),
                static_cast<f32>(o.z * scale)};
}

Vec3 rejection_from(const Vec3& v, const Vec3& onto) noexcept {
    const Vec3 projected = project_onto(v, onto);
    const Vec3 c = clean(v);
    return Vec3{c.x - projected.x, c.y - projected.y, c.z - projected.z};
}

f32 angle_between(const Vec3& a, const Vec3& b) noexcept {
    const Vec3 x = clean(a);
    const Vec3 y = clean(b);
    const f64 len_a = length_of(x);
    const f64 len_b = length_of(y);
    if (!(len_a > 1e-12) || !(len_b > 1e-12)) {
        return 0.0f;
    }
    const f64 cosine = std::clamp(dot_of(x, y) / (len_a * len_b), -1.0, 1.0);
    return static_cast<f32>(std::acos(cosine));
}

f32 signed_angle_around_axis(const Vec3& a, const Vec3& b, const Vec3& axis) noexcept {
    const Vec3 x = normalized_or_zero(a);
    const Vec3 y = normalized_or_zero(b);
    const Vec3 n = normalized_or_zero(axis);
    if ((x.x == 0.0f && x.y == 0.0f && x.z == 0.0f) || (y.x == 0.0f && y.y == 0.0f && y.z == 0.0f) ||
        (n.x == 0.0f && n.y == 0.0f && n.z == 0.0f)) {
        return 0.0f;
    }
    const Vec3 crossed = cross(x, y);
    const f64 sine = dot_of(crossed, n);
    const f64 cosine = dot_of(x, y);
    return static_cast<f32>(std::atan2(sine, cosine));
}

Vec3 lerp_vec3(const Vec3& a, const Vec3& b, f32 t) noexcept {
    const f32 s = std::isfinite(t) ? std::clamp(t, 0.0f, 1.0f) : (t > 0.0f ? 1.0f : 0.0f);
    const auto blend = [s](f32 x, f32 y) { return x + (y - x) * s; };
    return Vec3{blend(a.x, b.x), blend(a.y, b.y), blend(a.z, b.z)};
}

} // namespace whale::vec3ops

// ==== Vec4ops.cpp ====


namespace whale::vec4ops {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 component_at(const Vec4& v, int index) {
    const f32 channels[4] = {v.x, v.y, v.z, v.w};
    return channels[static_cast<u32>(index) & 3u];
}

f32 min_component(f32 a, f32 b) {
    if (std::isnan(a)) {
        return b;
    }
    if (std::isnan(b)) {
        return a;
    }
    return std::min(a, b);
}

f32 max_component(f32 a, f32 b) {
    if (std::isnan(a)) {
        return b;
    }
    if (std::isnan(b)) {
        return a;
    }
    return std::max(a, b);
}

f64 finite_or_zero_d(f32 value) { return static_cast<f64>(finite_or_zero(value)); }

} // namespace

f64 dot4(const Vec4& a, const Vec4& b) {
    return finite_or_zero_d(a.x) * finite_or_zero_d(b.x) +
           finite_or_zero_d(a.y) * finite_or_zero_d(b.y) +
           finite_or_zero_d(a.z) * finite_or_zero_d(b.z) +
           finite_or_zero_d(a.w) * finite_or_zero_d(b.w);
}

f64 dot3(const Vec4& a, const Vec4& b) {
    return finite_or_zero_d(a.x) * finite_or_zero_d(b.x) +
           finite_or_zero_d(a.y) * finite_or_zero_d(b.y) +
           finite_or_zero_d(a.z) * finite_or_zero_d(b.z);
}

f64 dot3(const Vec4& a, const Vec3& b) {
    return finite_or_zero_d(a.x) * finite_or_zero_d(b.x) +
           finite_or_zero_d(a.y) * finite_or_zero_d(b.y) +
           finite_or_zero_d(a.z) * finite_or_zero_d(b.z);
}

f64 dot3(const Vec3& a, const Vec4& b) { return dot3(b, a); }

Vec4 cross3(const Vec4& a, const Vec4& b) {
    const Vec3 left{finite_or_zero(a.x), finite_or_zero(a.y), finite_or_zero(a.z)};
    const Vec3 right{finite_or_zero(b.x), finite_or_zero(b.y), finite_or_zero(b.z)};
    const Vec3 crossed = cross(left, right);
    return Vec4{crossed.x, crossed.y, crossed.z, 0.0f};
}

f64 length_squared4(const Vec4& v) { return dot4(v, v); }
f64 length_squared3(const Vec4& v) { return dot3(v, v); }
f32 length4(const Vec4& v) { return static_cast<f32>(std::sqrt(length_squared4(v))); }
f32 length3(const Vec4& v) { return static_cast<f32>(std::sqrt(length_squared3(v))); }

bool is_finite(const Vec4& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z) && std::isfinite(v.w);
}

bool is_nearly_zero(const Vec4& v, f32 tolerance) {
    const f32 tol = std::abs(finite_or_zero(tolerance));
    return std::abs(finite_or_zero(v.x)) <= tol && std::abs(finite_or_zero(v.y)) <= tol &&
           std::abs(finite_or_zero(v.z)) <= tol && std::abs(finite_or_zero(v.w)) <= tol;
}

bool is_nearly_zero3(const Vec4& v, f32 tolerance) {
    const f32 tol = std::abs(finite_or_zero(tolerance));
    return std::abs(finite_or_zero(v.x)) <= tol && std::abs(finite_or_zero(v.y)) <= tol &&
           std::abs(finite_or_zero(v.z)) <= tol;
}

bool is_unit3(const Vec4& v, f32 tolerance) {
    const f32 tol = std::abs(finite_or_zero(tolerance));
    return std::abs(1.0 - length_squared3(v)) <= static_cast<f64>(tol);
}

Vec4 normalized4(const Vec4& v, f32 tolerance) {
    const f32 tol = std::abs(finite_or_zero(tolerance));
    const f64 len = std::sqrt(length_squared4(v));
    if (!(len > static_cast<f64>(tol))) {
        return Vec4::zero();
    }
    const f32 inv = static_cast<f32>(1.0 / len);
    return Vec4{finite_or_zero(v.x) * inv, finite_or_zero(v.y) * inv,
                finite_or_zero(v.z) * inv, finite_or_zero(v.w) * inv};
}

Vec4 normalized3(const Vec4& v, f32 tolerance) {
    const f32 tol = std::abs(finite_or_zero(tolerance));
    const f64 len = std::sqrt(length_squared3(v));
    if (!(len > static_cast<f64>(tol))) {
        return Vec4{0.0f, 0.0f, 0.0f, v.w};
    }
    const f32 inv = static_cast<f32>(1.0 / len);
    return Vec4{finite_or_zero(v.x) * inv, finite_or_zero(v.y) * inv,
                finite_or_zero(v.z) * inv, v.w};
}

bool nearly_equal4(const Vec4& a, const Vec4& b, f32 tolerance) noexcept {
    const f32 tol = std::abs(finite_or_zero(tolerance));
    return std::abs(finite_or_zero(a.x) - finite_or_zero(b.x)) <= tol &&
           std::abs(finite_or_zero(a.y) - finite_or_zero(b.y)) <= tol &&
           std::abs(finite_or_zero(a.z) - finite_or_zero(b.z)) <= tol &&
           std::abs(finite_or_zero(a.w) - finite_or_zero(b.w)) <= tol;
}

f64 manhattan_distance4(const Vec4& a, const Vec4& b) noexcept {
    return static_cast<f64>(std::abs(static_cast<f64>(finite_or_zero(a.x)) - finite_or_zero(b.x))) +
           std::abs(static_cast<f64>(finite_or_zero(a.y)) - finite_or_zero(b.y)) +
           std::abs(static_cast<f64>(finite_or_zero(a.z)) - finite_or_zero(b.z)) +
           std::abs(static_cast<f64>(finite_or_zero(a.w)) - finite_or_zero(b.w));
}

f32 chebyshev_distance4(const Vec4& a, const Vec4& b) noexcept {
    return std::max({std::abs(finite_or_zero(a.x) - finite_or_zero(b.x)),
                     std::abs(finite_or_zero(a.y) - finite_or_zero(b.y)),
                     std::abs(finite_or_zero(a.z) - finite_or_zero(b.z)),
                     std::abs(finite_or_zero(a.w) - finite_or_zero(b.w))});
}

Vec4 component_min(const Vec4& a, const Vec4& b) {
    return Vec4{min_component(a.x, b.x), min_component(a.y, b.y), min_component(a.z, b.z),
                min_component(a.w, b.w)};
}

Vec4 component_max(const Vec4& a, const Vec4& b) {
    return Vec4{max_component(a.x, b.x), max_component(a.y, b.y), max_component(a.z, b.z),
                max_component(a.w, b.w)};
}

Vec4 component_clamped(const Vec4& v, const Vec4& lo, const Vec4& hi) {
    const auto clamp_one = [](f32 value, f32 low, f32 high) {
        const f32 l = std::min(low, high);
        const f32 h = std::max(low, high);
        if (std::isnan(value)) {
            return l;
        }
        return std::clamp(value, l, h);
    };
    return Vec4{clamp_one(v.x, lo.x, hi.x), clamp_one(v.y, lo.y, hi.y),
                clamp_one(v.z, lo.z, hi.z), clamp_one(v.w, lo.w, hi.w)};
}

Vec4 component_abs(const Vec4& v) {
    return Vec4{std::abs(finite_or_zero(v.x)), std::abs(finite_or_zero(v.y)),
                std::abs(finite_or_zero(v.z)), std::abs(finite_or_zero(v.w))};
}

Vec4 reflect3(const Vec4& v, const Vec3& normal) {
    const Vec3 n_raw{finite_or_zero(normal.x), finite_or_zero(normal.y), finite_or_zero(normal.z)};
    const f64 len = std::sqrt(static_cast<f64>(n_raw.x) * n_raw.x +
                              static_cast<f64>(n_raw.y) * n_raw.y +
                              static_cast<f64>(n_raw.z) * n_raw.z);
    if (!(len > 1e-12)) {
        return v;
    }
    const Vec3 n{n_raw.x * static_cast<f32>(1.0 / len), n_raw.y * static_cast<f32>(1.0 / len),
                 n_raw.z * static_cast<f32>(1.0 / len)};
    const Vec3 xyz = v.xyz();
    const Vec3 reflected = xyz - n * (2.0f * dot(xyz, n));
    return Vec4{reflected.x, reflected.y, reflected.z, v.w};
}

Vec4 lerp4(const Vec4& a, const Vec4& b, f32 t) {
    const f32 s =
        std::isfinite(t) ? std::clamp(t, 0.0f, 1.0f) : (t > 0.0f ? 1.0f : 0.0f);
    const auto blend = [s](f32 x, f32 y) { return x + (y - x) * s; };
    return Vec4{blend(a.x, b.x), blend(a.y, b.y), blend(a.z, b.z), blend(a.w, b.w)};
}

f32 distance4(const Vec4& a, const Vec4& b) {
    return length4(a - b);
}

Vec3 perspective_divide(const Vec4& v) {
    if (!std::isfinite(v.w) || std::abs(v.w) <= 1e-12f) {
        return v.xyz();
    }
    return Vec3{v.x / v.w, v.y / v.w, v.z / v.w};
}

f32 component(const Vec4& v, int index) { return component_at(v, index); }

Vec4 with_component(const Vec4& v, int index, f32 value) {
    Vec4 out = v;
    switch (static_cast<u32>(index) & 3u) {
        case 0:
            out.x = value;
            break;
        case 1:
            out.y = value;
            break;
        case 2:
            out.z = value;
            break;
        default:
            out.w = value;
            break;
    }
    return out;
}

Vec4 permute(const Vec4& v, int i, int j, int k, int l) {
    return Vec4{component_at(v, i), component_at(v, j), component_at(v, k), component_at(v, l)};
}

} // namespace whale::vec4ops

// ==== Ivec.cpp ====


namespace whale::ivec {
namespace {

i32 saturating_i64_to_i32(i64 value) {
    if (value > std::numeric_limits<i32>::max()) {
        return std::numeric_limits<i32>::max();
    }
    if (value < std::numeric_limits<i32>::min()) {
        return std::numeric_limits<i32>::min();
    }
    return static_cast<i32>(value);
}

} // namespace

IVec3 IVec3::cross(const IVec3& other) const {
    const i64 cx = static_cast<i64>(y) * other.z - static_cast<i64>(z) * other.y;
    const i64 cy = static_cast<i64>(z) * other.x - static_cast<i64>(x) * other.z;
    const i64 cz = static_cast<i64>(x) * other.y - static_cast<i64>(y) * other.x;
    return IVec3{saturating_i64_to_i32(cx), saturating_i64_to_i32(cy), saturating_i64_to_i32(cz)};
}

} // namespace whale::ivec

// ==== Twovec.cpp ====

namespace whale::twovec {
namespace {

// Instantiate the common shape in this TU so the header is also
// exercised standalone.
[[maybe_unused]] const bool kTwovecInstantiated = [] {
    const TwoVectors pair{Vec3{1.0f, 2.0f, 3.0f}, Vec3{4.0f, 5.0f, 6.0f}};
    return pair[4] == 3.0f && pair[5] == 6.0f && pair.get_max() == 6.0f;
}();

} // namespace
} // namespace whale::twovec

