#include "whale/core/DeterministicRng.h"
#include <algorithm>
#include <cmath>

// ==== Scatter.cpp (merged into DeterministicRng) ====


namespace whale::scatter {
namespace {

constexpr f64 kPi = 3.14159265358979323846;

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

Vec3 clean(const Vec3& value) {
    return Vec3{finite_or_zero(value.x), finite_or_zero(value.y), finite_or_zero(value.z)};
}

f64 length_of(const Vec3& value) {
    const Vec3 c = clean(value);
    return std::sqrt(static_cast<f64>(c.x) * c.x + static_cast<f64>(c.y) * c.y +
                     static_cast<f64>(c.z) * c.z);
}

Vec3 normalized_or(const Vec3& value, const Vec3& fallback) {
    const Vec3 c = clean(value);
    const f64 len = length_of(c);
    if (!(len > 1e-12)) {
        return fallback;
    }
    const f32 inv = static_cast<f32>(1.0 / len);
    return Vec3{c.x * inv, c.y * inv, c.z * inv};
}

// Orthonormal basis (u, v) perpendicular to unit vector n.
void orthonormal_basis(const Vec3& n, Vec3& u, Vec3& v) {
    const Vec3 axis = (std::abs(n.x) <= std::abs(n.y) && std::abs(n.x) <= std::abs(n.z))
                          ? Vec3::unit_x()
                          : (std::abs(n.y) <= std::abs(n.z) ? Vec3::unit_y() : Vec3::unit_z());
    u = normalized_or(cross(n, axis), Vec3::unit_x());
    v = cross(n, u);
}

f32 next_f32_unit(DeterministicRng& rng) { return static_cast<f32>(rng.next_f64()); }

} // namespace

Vec3 point_in_unit_sphere(DeterministicRng& rng) {
    while (true) {
        const Vec3 candidate{next_f32_unit(rng) * 2.0f - 1.0f, next_f32_unit(rng) * 2.0f - 1.0f,
                             next_f32_unit(rng) * 2.0f - 1.0f};
        const f64 len2 = static_cast<f64>(candidate.x) * candidate.x +
                         static_cast<f64>(candidate.y) * candidate.y +
                         static_cast<f64>(candidate.z) * candidate.z;
        if (len2 <= 1.0 && len2 > 1e-12) {
            return candidate;
        }
    }
}

Vec3 unit_vector(DeterministicRng& rng) {
    return normalized_or(point_in_unit_sphere(rng), Vec3::unit_x());
}

Vec2 unit_vector_2d(DeterministicRng& rng) {
    const f64 angle = rng.next_f64() * 2.0 * kPi;
    return Vec2{static_cast<f32>(std::cos(angle)), static_cast<f32>(std::sin(angle))};
}

Vec3 hemisphere_vector(DeterministicRng& rng, const Vec3& normal) {
    const Vec3 n = normalized_or(normal, Vec3::unit_y());
    Vec3 sample = unit_vector(rng);
    const f64 d = static_cast<f64>(sample.x) * n.x + static_cast<f64>(sample.y) * n.y +
                  static_cast<f64>(sample.z) * n.z;
    if (d < 0.0) {
        sample = Vec3{-sample.x, -sample.y, -sample.z};
    }
    return sample;
}

Vec3 cone_vector(DeterministicRng& rng, const Vec3& dir, f32 half_angle_radians) {
    const f64 half = std::clamp(static_cast<f64>(finite_or_zero(half_angle_radians)), 0.0, kPi);
    const Vec3 axis = normalized_or(dir, Vec3::unit_y());
    if (half <= 0.0) {
        return axis;
    }
    if (half >= kPi) {
        return unit_vector(rng);
    }
    // Uniform in solid angle: cos(theta) linear in [cos(half), 1].
    const f64 cos_half = std::cos(half);
    const f64 cos_theta = 1.0 - rng.next_f64() * (1.0 - cos_half);
    const f64 sin_theta = std::sqrt(std::max(0.0, 1.0 - cos_theta * cos_theta));
    const f64 phi = rng.next_f64() * 2.0 * kPi;
    Vec3 u{};
    Vec3 v{};
    orthonormal_basis(axis, u, v);
    const Vec3 result = axis * static_cast<f32>(cos_theta) +
                        u * static_cast<f32>(sin_theta * std::cos(phi)) +
                        v * static_cast<f32>(sin_theta * std::sin(phi));
    return normalized_or(result, axis);
}

Vec3 point_in_box(DeterministicRng& rng, const AABB& box) {
    if (!box.is_valid()) {
        return clean(box.center());
    }
    const Vec3 lo = clean(box.min);
    const Vec3 hi = clean(box.max);
    const auto axis_point = [&rng](f32 a, f32 b) {
        return static_cast<f32>(static_cast<f64>(a) +
                                rng.next_f64() * (static_cast<f64>(b) - a));
    };
    return Vec3{axis_point(lo.x, hi.x), axis_point(lo.y, hi.y), axis_point(lo.z, hi.z)};
}

Vec3 point_in_sphere(DeterministicRng& rng, const Vec3& center, f32 radius) {
    const f32 r = std::max(finite_or_zero(radius), 0.0f);
    const Vec3 direction = unit_vector(rng);
    const f64 scale = static_cast<f64>(r) * std::cbrt(rng.next_f64());
    const Vec3 c = clean(center);
    return Vec3{static_cast<f32>(c.x + direction.x * scale),
                static_cast<f32>(c.y + direction.y * scale),
                static_cast<f32>(c.z + direction.z * scale)};
}

i64 rand_range_i64(DeterministicRng& rng, i64 lo, i64 hi) {
    if (hi < lo) {
        std::swap(lo, hi);
    }
    const u64 span = static_cast<u64>(hi) - static_cast<u64>(lo) + 1u;
    if (span == 0) {
        return lo; // full-range span wraps to 0; saturation case
    }
    // Unbiased reduction: reject draws below (2^64 mod span).
    const u64 threshold = static_cast<u64>(0 - span) % span;
    u64 x = rng.next_u64();
    while (x < threshold) {
        x = rng.next_u64();
    }
    return lo + static_cast<i64>(x % span);
}

f64 rand_range_f64(DeterministicRng& rng, f64 lo, f64 hi) {
    if (!std::isfinite(lo)) {
        lo = 0.0;
    }
    if (!std::isfinite(hi)) {
        hi = lo;
    }
    if (hi <= lo) {
        return lo;
    }
    return lo + rng.next_f64() * (hi - lo);
}

} // namespace whale::scatter

// ==== Lfsr.cpp (merged into DeterministicRng) ====

namespace whale::lfsr {
namespace {

// Instantiate the common shape in this TU so the header is also
// exercised standalone.
[[maybe_unused]] const bool kLfsrInstantiated = [] {
    LinearFeedbackShiftRegister lfsr;
    return lfsr.next_value(4) == 1 && lfsr.next_value(4) == 3;
}();

} // namespace
} // namespace whale::lfsr

// ==== Sobol.cpp (merged into DeterministicRng) ====

namespace whale::sobol {
namespace {

// Exercise the common shapes in this TU so the header is also
// compiled standalone.
[[maybe_unused]] const bool kSobolInstantiated = [] {
    Sequence sequence{1};
    return sequence.current() == 0.0f && sequence.next_value() == 0.5f &&
           sequence.next_value() == 0.25f;
}();

} // namespace
} // namespace whale::sobol

// ==== Halton.cpp (merged into DeterministicRng) ====

namespace whale::halton {
namespace {

// Exercise the common shapes in this TU so the header is also
// compiled standalone.
[[maybe_unused]] const bool kHaltonInstantiated = [] {
    return halton(1, 2) == 0.5f && halton(2, 2) == 0.25f;
}();

} // namespace
} // namespace whale::halton

