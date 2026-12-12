#pragma once

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>

#include "whale/core/Config.h"

namespace whale {

struct Vec2 {
    f32 x = 0.0f;
    f32 y = 0.0f;

    constexpr Vec2() = default;
    constexpr Vec2(f32 x_value, f32 y_value) : x(x_value), y(y_value) {}

    [[nodiscard]] constexpr Vec2 operator+(const Vec2& other) const { return {x + other.x, y + other.y}; }
    [[nodiscard]] constexpr Vec2 operator-(const Vec2& other) const { return {x - other.x, y - other.y}; }
    [[nodiscard]] constexpr Vec2 operator*(f32 scalar) const { return {x * scalar, y * scalar}; }
    [[nodiscard]] constexpr Vec2 operator/(f32 scalar) const { return {x / scalar, y / scalar}; }
    constexpr Vec2& operator+=(const Vec2& other) { x += other.x; y += other.y; return *this; }
    constexpr Vec2& operator-=(const Vec2& other) { x -= other.x; y -= other.y; return *this; }
    constexpr Vec2& operator*=(f32 scalar) { x *= scalar; y *= scalar; return *this; }
};

struct Vec3 {
    f32 x = 0.0f;
    f32 y = 0.0f;
    f32 z = 0.0f;

    constexpr Vec3() = default;
    constexpr Vec3(f32 x_value, f32 y_value, f32 z_value) : x(x_value), y(y_value), z(z_value) {}
    constexpr explicit Vec3(f32 value) : x(value), y(value), z(value) {}

    [[nodiscard]] static constexpr Vec3 zero() { return {0.0f, 0.0f, 0.0f}; }
    [[nodiscard]] static constexpr Vec3 one() { return {1.0f, 1.0f, 1.0f}; }
    [[nodiscard]] static constexpr Vec3 unit_x() { return {1.0f, 0.0f, 0.0f}; }
    [[nodiscard]] static constexpr Vec3 unit_y() { return {0.0f, 1.0f, 0.0f}; }
    [[nodiscard]] static constexpr Vec3 unit_z() { return {0.0f, 0.0f, 1.0f}; }

    [[nodiscard]] constexpr Vec3 operator+(const Vec3& other) const {
        return {x + other.x, y + other.y, z + other.z};
    }
    [[nodiscard]] constexpr Vec3 operator-(const Vec3& other) const {
        return {x - other.x, y - other.y, z - other.z};
    }
    [[nodiscard]] constexpr Vec3 operator-() const { return {-x, -y, -z}; }
    [[nodiscard]] constexpr Vec3 operator*(f32 scalar) const { return {x * scalar, y * scalar, z * scalar}; }
    [[nodiscard]] constexpr Vec3 operator/(f32 scalar) const { return {x / scalar, y / scalar, z / scalar}; }
    [[nodiscard]] constexpr Vec3 operator*(const Vec3& other) const {
        return {x * other.x, y * other.y, z * other.z};
    }

    constexpr Vec3& operator+=(const Vec3& other) { x += other.x; y += other.y; z += other.z; return *this; }
    constexpr Vec3& operator-=(const Vec3& other) { x -= other.x; y -= other.y; z -= other.z; return *this; }
    constexpr Vec3& operator*=(f32 scalar) { x *= scalar; y *= scalar; z *= scalar; return *this; }
    constexpr Vec3& operator/=(f32 scalar) { x /= scalar; y /= scalar; z /= scalar; return *this; }
};

struct Vec4 {
    f32 x = 0.0f;
    f32 y = 0.0f;
    f32 z = 0.0f;
    f32 w = 0.0f;

    constexpr Vec4() = default;
    constexpr Vec4(f32 x_value, f32 y_value, f32 z_value, f32 w_value)
        : x(x_value), y(y_value), z(z_value), w(w_value) {}
    constexpr Vec4(const Vec3& value, f32 w_value) : x(value.x), y(value.y), z(value.z), w(w_value) {}

    [[nodiscard]] static constexpr Vec4 zero() { return {0.0f, 0.0f, 0.0f, 0.0f}; }

    [[nodiscard]] constexpr Vec3 xyz() const { return {x, y, z}; }

    [[nodiscard]] constexpr Vec4 operator+(const Vec4& other) const {
        return {x + other.x, y + other.y, z + other.z, w + other.w};
    }
    [[nodiscard]] constexpr Vec4 operator-(const Vec4& other) const {
        return {x - other.x, y - other.y, z - other.z, w - other.w};
    }
    [[nodiscard]] constexpr Vec4 operator*(f32 scalar) const {
        return {x * scalar, y * scalar, z * scalar, w * scalar};
    }
};

[[nodiscard]] constexpr f32 dot(const Vec2& a, const Vec2& b) { return a.x * b.x + a.y * b.y; }
[[nodiscard]] constexpr f32 dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
[[nodiscard]] constexpr f32 dot(const Vec4& a, const Vec4& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
}

[[nodiscard]] constexpr Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

[[nodiscard]] constexpr f32 length_squared(const Vec2& value) { return dot(value, value); }
[[nodiscard]] constexpr f32 length_squared(const Vec3& value) { return dot(value, value); }
[[nodiscard]] inline f32 length(const Vec2& value) { return std::sqrt(length_squared(value)); }
[[nodiscard]] inline f32 length(const Vec3& value) { return std::sqrt(length_squared(value)); }

[[nodiscard]] inline Vec2 normalize(const Vec2& value) {
    const f32 squared = length_squared(value);
    if (squared <= 0.0f) {
        return Vec2{};
    }
    return value / std::sqrt(squared);
}

[[nodiscard]] inline Vec3 normalize(const Vec3& value) {
    const f32 squared = length_squared(value);
    if (squared <= 0.0f) {
        return Vec3{};
    }
    return value / std::sqrt(squared);
}

[[nodiscard]] inline f32 distance(const Vec3& a, const Vec3& b) { return length(a - b); }


// ==== vec2ops (merged into math/Vec.h) ====

// Vec2ops: 2D vector operations beyond the core type's storage —
// dot/cross (scalar z), lengths and distances, signed angles,
// headings, rotation about +Z, perpendiculars, projection and its
// complement (rejection), reflection, and componentwise ops.
//
// Angles: signed_angle_between is atan2(cross, dot) in [-pi, pi]
// (positive from a toward b, counter-clockwise). Measures accumulate
// in double and read non-finite components as 0; componentwise
// min/max treat NaN as the identity element so it never wins.


namespace vec2ops {

[[nodiscard]] f64 dot2(const Vec2& a, const Vec2& b);
// Scalar z of the 3D cross product: ax*by - ay*bx.
[[nodiscard]] f64 cross2(const Vec2& a, const Vec2& b);

[[nodiscard]] f64 length_squared2(const Vec2& v);
[[nodiscard]] f32 length2(const Vec2& v);
[[nodiscard]] f64 distance_squared2(const Vec2& a, const Vec2& b);
[[nodiscard]] f32 distance2(const Vec2& a, const Vec2& b);

[[nodiscard]] bool is_finite2(const Vec2& v);
[[nodiscard]] bool is_nearly_zero2(const Vec2& v, f32 tolerance = 1e-4f);
[[nodiscard]] bool is_unit2(const Vec2& v, f32 tolerance = 1e-4f);

// Zero vector when the length is <= tolerance.
[[nodiscard]] Vec2 normalized2(const Vec2& v, f32 tolerance = 1e-6f);

// Unsigned angle in [0, pi]; signed in [-pi, pi]. A zero-length
// input reads as angle 0.
[[nodiscard]] f32 angle_between(const Vec2& a, const Vec2& b);
[[nodiscard]] f32 signed_angle_between(const Vec2& a, const Vec2& b);

// atan2(y, x) in degrees, (-180, 180]; zero vector reads as 0.
[[nodiscard]] f32 heading_degrees(const Vec2& v);
// Inverse of heading_degrees: (cos, sin) * length (length may be
// signed; non-finite parts read as their sanitized values).
[[nodiscard]] Vec2 from_heading_degrees(f32 degrees, f32 length = 1.0f);

// Counter-clockwise rotation about +Z.
[[nodiscard]] Vec2 rotated_degrees(const Vec2& v, f32 degrees);
[[nodiscard]] Vec2 rotated_radians(const Vec2& v, f32 radians);

// 90-degree counter-clockwise / clockwise perpendiculars.
[[nodiscard]] Vec2 perpendicular_ccw(const Vec2& v);
[[nodiscard]] Vec2 perpendicular_cw(const Vec2& v);

// Component of v along `onto` (zero when onto is zero-length), and
// the orthogonal complement.
[[nodiscard]] Vec2 project_onto(const Vec2& v, const Vec2& onto);
[[nodiscard]] Vec2 rejection_from(const Vec2& v, const Vec2& onto);

// Reflection across the line/view of a normal (normalized
// internally; a degenerate normal returns v unchanged).
[[nodiscard]] Vec2 reflect2(const Vec2& v, const Vec2& normal);

// Per-component |a - b| <= tolerance on every axis (the engine
// Equals convention), plus exact equality and L1/Linf distances.
[[nodiscard]] bool nearly_equal2(const Vec2& a, const Vec2& b, f32 tolerance) noexcept;
[[nodiscard]] inline bool equal_exact2(const Vec2& a, const Vec2& b) noexcept {
    return a.x == b.x && a.y == b.y;
}
[[nodiscard]] f64 manhattan_distance2(const Vec2& a, const Vec2& b) noexcept;
[[nodiscard]] f32 chebyshev_distance2(const Vec2& a, const Vec2& b) noexcept;

[[nodiscard]] Vec2 component_min2(const Vec2& a, const Vec2& b);
[[nodiscard]] Vec2 component_max2(const Vec2& a, const Vec2& b);
[[nodiscard]] Vec2 component_clamped2(const Vec2& v, const Vec2& lo, const Vec2& hi);
[[nodiscard]] Vec2 component_abs2(const Vec2& v);
[[nodiscard]] Vec2 lerp2(const Vec2& a, const Vec2& b, f32 t);

} // namespace whale::vec2ops

// ==== vec3ops (merged into math/Vec.h) ====

// Vec3ops: the Vec3 operations that core Vec.h does not carry.
// nearly_equal follows the engine convention: every component must
// be within tolerance (not the Euclidean distance). Componentwise
// min/max treat NaN as the identity element so it never wins.
// Non-finite components read as 0 in the measure/projection paths.


namespace vec3ops {

// Per-component |a - b| <= tolerance on every axis.
[[nodiscard]] bool nearly_equal(const Vec3& a, const Vec3& b, f32 tolerance) noexcept;
[[nodiscard]] inline bool equal_exact(const Vec3& a, const Vec3& b) noexcept {
    return a.x == b.x && a.y == b.y && a.z == b.z;
}
// All components within tolerance of each other.
[[nodiscard]] bool all_components_equal(const Vec3& v, f32 tolerance) noexcept;

[[nodiscard]] Vec3 component_min(const Vec3& a, const Vec3& b) noexcept;
[[nodiscard]] Vec3 component_max(const Vec3& a, const Vec3& b) noexcept;
[[nodiscard]] Vec3 component_clamped(const Vec3& v, const Vec3& lo, const Vec3& hi) noexcept;
[[nodiscard]] Vec3 component_abs(const Vec3& v) noexcept;

[[nodiscard]] f64 manhattan_distance(const Vec3& a, const Vec3& b) noexcept;
[[nodiscard]] f32 chebyshev_distance(const Vec3& a, const Vec3& b) noexcept;

// Reflect incident about a plane with the given normal (normalized
// internally; a degenerate normal returns the incident vector).
[[nodiscard]] Vec3 reflect(const Vec3& incident, const Vec3& normal) noexcept;

// Component of v along onto (zero when onto is zero-length), and
// the orthogonal complement.
[[nodiscard]] Vec3 project_onto(const Vec3& v, const Vec3& onto) noexcept;
[[nodiscard]] Vec3 rejection_from(const Vec3& v, const Vec3& onto) noexcept;

// Unsigned angle between vectors in [0, pi] (zero-length reads 0).
[[nodiscard]] f32 angle_between(const Vec3& a, const Vec3& b) noexcept;
// Signed angle from a to b around axis, in [-pi, pi]: positive when
// the rotation from a to b follows the right-hand rule about axis.
[[nodiscard]] f32 signed_angle_around_axis(const Vec3& a, const Vec3& b, const Vec3& axis) noexcept;

// Linear interpolation, t clamped to [0, 1].
[[nodiscard]] Vec3 lerp_vec3(const Vec3& a, const Vec3& b, f32 t) noexcept;

} // namespace whale::vec3ops

// ==== vec4ops (merged into math/Vec.h) ====

// Vec4ops: the 4D operations whale::Vec4 needs beyond storage and
// addition — the two dot flavours (with/without w), 3D cross embedded
// in 4D, lengths, safe normalization in both senses, componentwise
// min/max/clamp, reflection, and homogeneous divide.
//
// Fail-safe rules: measures (dot/length/distance) read non-finite
// components as 0; componentwise min/max treat a NaN operand as the
// identity element (so it never wins); normalized_* return zero when
// the length is below the tolerance. normalized3 preserves w (so a
// tangent's handedness sign survives).


namespace vec4ops {

// 4D dot (all four components) and 3D dot (xyz only).
[[nodiscard]] f64 dot4(const Vec4& a, const Vec4& b);
[[nodiscard]] f64 dot3(const Vec4& a, const Vec4& b);
[[nodiscard]] f64 dot3(const Vec4& a, const Vec3& b);
[[nodiscard]] f64 dot3(const Vec3& a, const Vec4& b);

// Cross product of the xyz parts, w = 0.
[[nodiscard]] Vec4 cross3(const Vec4& a, const Vec4& b);

[[nodiscard]] f64 length_squared4(const Vec4& v);
[[nodiscard]] f64 length_squared3(const Vec4& v);
[[nodiscard]] f32 length4(const Vec4& v);
[[nodiscard]] f32 length3(const Vec4& v);

[[nodiscard]] bool is_finite(const Vec4& v);
[[nodiscard]] bool is_nearly_zero(const Vec4& v, f32 tolerance = 1e-4f);
[[nodiscard]] bool is_nearly_zero3(const Vec4& v, f32 tolerance = 1e-4f);
[[nodiscard]] bool is_unit3(const Vec4& v, f32 tolerance = 1e-4f);

// Unit 4D direction (zero vector when too short).
[[nodiscard]] Vec4 normalized4(const Vec4& v, f32 tolerance = 1e-6f);
// Unit xyz direction with w preserved (w kept when xyz too short).
[[nodiscard]] Vec4 normalized3(const Vec4& v, f32 tolerance = 1e-6f);

// Per-component |a - b| <= tolerance on every axis (the engine
// Equals convention), plus exact equality and L1/Linf distances.
[[nodiscard]] bool nearly_equal4(const Vec4& a, const Vec4& b, f32 tolerance) noexcept;
[[nodiscard]] inline bool equal_exact4(const Vec4& a, const Vec4& b) noexcept {
    return a.x == b.x && a.y == b.y && a.z == b.z && a.w == b.w;
}
[[nodiscard]] f64 manhattan_distance4(const Vec4& a, const Vec4& b) noexcept;
[[nodiscard]] f32 chebyshev_distance4(const Vec4& a, const Vec4& b) noexcept;

// Componentwise operations (NaN never wins, see header note).
[[nodiscard]] Vec4 component_min(const Vec4& a, const Vec4& b);
[[nodiscard]] Vec4 component_max(const Vec4& a, const Vec4& b);
[[nodiscard]] Vec4 component_clamped(const Vec4& v, const Vec4& lo, const Vec4& hi);
[[nodiscard]] Vec4 component_abs(const Vec4& v);

// Reflect the xyz part about a plane with the given normal (the
// normal is normalized internally; a degenerate normal returns v).
[[nodiscard]] Vec4 reflect3(const Vec4& v, const Vec3& normal);

// Linear interpolation, t clamped to [0, 1].
[[nodiscard]] Vec4 lerp4(const Vec4& a, const Vec4& b, f32 t);

// Euclidean 4D distance.
[[nodiscard]] f32 distance4(const Vec4& a, const Vec4& b);

// Homogeneous perspective divide: xyz/w, with w near zero or
// non-finite leaving xyz unchanged.
[[nodiscard]] Vec3 perspective_divide(const Vec4& v);

// Component access by index (wraps modulo 4: x=0,y=1,z=2,w=3).
[[nodiscard]] f32 component(const Vec4& v, int index);
[[nodiscard]] Vec4 with_component(const Vec4& v, int index, f32 value);

// Shader-style permutation: result component i is input component
// indices[i] (each wrapped modulo 4).
[[nodiscard]] Vec4 permute(const Vec4& v, int i, int j, int k, int l);

} // namespace whale::vec4ops

// ==== ivec (merged into math/Vec.h) ====

// Ivec: integer vectors for grid work — tile coords, pixel rects, voxel
// indices. The float Vec2/Vec3 cover continuous space; these cover the
// lattice, where overflow behavior matters: dot products accumulate in
// i64, and cross products saturate back into i32 instead of overflowing.



namespace ivec {

struct IVec2 {
    i32 x = 0;
    i32 y = 0;

    [[nodiscard]] IVec2 operator+(const IVec2& other) const { return {x + other.x, y + other.y}; }
    [[nodiscard]] IVec2 operator-(const IVec2& other) const { return {x - other.x, y - other.y}; }
    [[nodiscard]] IVec2 operator-() const { return {-x, -y}; }
    [[nodiscard]] IVec2 operator*(i32 scale) const { return {x * scale, y * scale}; }
    IVec2& operator+=(const IVec2& other) {
        x += other.x;
        y += other.y;
        return *this;
    }
    IVec2& operator-=(const IVec2& other) {
        x -= other.x;
        y -= other.y;
        return *this;
    }

    [[nodiscard]] i64 dot(const IVec2& other) const {
        return static_cast<i64>(x) * other.x + static_cast<i64>(y) * other.y;
    }
    [[nodiscard]] i64 length_squared() const { return dot(*this); }
    [[nodiscard]] IVec2 component_min(const IVec2& other) const {
        return {std::min(x, other.x), std::min(y, other.y)};
    }
    [[nodiscard]] IVec2 component_max(const IVec2& other) const {
        return {std::max(x, other.x), std::max(y, other.y)};
    }
    [[nodiscard]] IVec2 clamped(const IVec2& lo, const IVec2& hi) const {
        return {std::clamp(x, lo.x, hi.x), std::clamp(y, lo.y, hi.y)};
    }
    [[nodiscard]] Vec2 to_vec2() const { return Vec2{static_cast<f32>(x), static_cast<f32>(y)}; }

    bool operator==(const IVec2& other) const { return x == other.x && y == other.y; }
    bool operator!=(const IVec2& other) const { return !(*this == other); }
};

struct IVec3 {
    i32 x = 0;
    i32 y = 0;
    i32 z = 0;

    [[nodiscard]] IVec3 operator+(const IVec3& other) const {
        return {x + other.x, y + other.y, z + other.z};
    }
    [[nodiscard]] IVec3 operator-(const IVec3& other) const {
        return {x - other.x, y - other.y, z - other.z};
    }
    [[nodiscard]] IVec3 operator-() const { return {-x, -y, -z}; }
    [[nodiscard]] IVec3 operator*(i32 scale) const { return {x * scale, y * scale, z * scale}; }
    IVec3& operator+=(const IVec3& other) {
        x += other.x;
        y += other.y;
        z += other.z;
        return *this;
    }
    IVec3& operator-=(const IVec3& other) {
        x -= other.x;
        y -= other.y;
        z -= other.z;
        return *this;
    }

    [[nodiscard]] i64 dot(const IVec3& other) const {
        return static_cast<i64>(x) * other.x + static_cast<i64>(y) * other.y +
               static_cast<i64>(z) * other.z;
    }
    [[nodiscard]] i64 length_squared() const { return dot(*this); }
    // Saturating cross product (components clamp into i32 range).
    [[nodiscard]] IVec3 cross(const IVec3& other) const;
    [[nodiscard]] IVec3 component_min(const IVec3& other) const {
        return {std::min(x, other.x), std::min(y, other.y), std::min(z, other.z)};
    }
    [[nodiscard]] IVec3 component_max(const IVec3& other) const {
        return {std::max(x, other.x), std::max(y, other.y), std::max(z, other.z)};
    }
    [[nodiscard]] IVec3 clamped(const IVec3& lo, const IVec3& hi) const {
        return {std::clamp(x, lo.x, hi.x), std::clamp(y, lo.y, hi.y), std::clamp(z, lo.z, hi.z)};
    }
    [[nodiscard]] Vec3 to_vec3() const {
        return Vec3{static_cast<f32>(x), static_cast<f32>(y), static_cast<f32>(z)};
    }

    bool operator==(const IVec3& other) const {
        return x == other.x && y == other.y && z == other.z;
    }
    bool operator!=(const IVec3& other) const { return !(*this == other); }
};

} // namespace whale::ivec

// ==== twovec (merged into math/Vec.h) ====

// Twovec: a pair of 3D vectors in the spirit of the engine's
// FTwoVectors -- two Vec3 lanes with componentwise arithmetic.
//
// Semantics carried over from the engine version:
//  - Default construction zeroes both vectors.
//  - +, -, pair * and pair / act per-lane (pair multiply/divide
//    are Hadamard, componentwise); scalar * and / scale both.
//  - == is exact per-component equality; equals(other, tol)
//    allows a per-component tolerance on both lanes.
//  - operator[] interleaves the lanes BY AXIS: 0=v1.x, 1=v2.x,
//    2=v1.y, 3=v2.y, 4=v1.z, 5=v2.z (not v1.xyz then v2.xyz).
//  - get_max/get_min span all six components.
//  - to_string() renders "V1=(X=.. Y=.. Z=..) V2=(...)" with
//    %g-formatted components.
//
// Own deviations, documented:
//  - component_at() is the fail-safe lane (nullptr outside
//    [0, 6)) and has a const overload; operator[] keeps the
//    engine's precondition without its runtime check.
//  - equals() defaults to 1e-4 (the engine's KINDA_SMALL_NUMBER).



namespace twovec {

struct TwoVectors {
    Vec3 v1{};
    Vec3 v2{};

    TwoVectors() = default;
    TwoVectors(Vec3 first, Vec3 second) noexcept : v1(first), v2(second) {}

    [[nodiscard]] TwoVectors operator+(const TwoVectors& other) const noexcept {
        return TwoVectors{v1 + other.v1, v2 + other.v2};
    }
    [[nodiscard]] TwoVectors operator-(const TwoVectors& other) const noexcept {
        return TwoVectors{v1 - other.v1, v2 - other.v2};
    }
    [[nodiscard]] TwoVectors operator*(f32 scale) const noexcept {
        return TwoVectors{v1 * scale, v2 * scale};
    }
    [[nodiscard]] TwoVectors operator/(f32 scale) const noexcept {
        const f32 reciprocal = 1.0f / scale;
        return TwoVectors{v1 * reciprocal, v2 * reciprocal};
    }
    [[nodiscard]] TwoVectors operator*(const TwoVectors& other) const noexcept {
        return TwoVectors{v1 * other.v1, v2 * other.v2};
    }
    [[nodiscard]] TwoVectors operator/(const TwoVectors& other) const noexcept {
        return TwoVectors{div_components(v1, other.v1), div_components(v2, other.v2)};
    }

    [[nodiscard]] bool operator==(const TwoVectors& other) const noexcept {
        return components_equal(v1, other.v1) && components_equal(v2, other.v2);
    }
    [[nodiscard]] bool operator!=(const TwoVectors& other) const noexcept {
        return !(*this == other);
    }

    [[nodiscard]] bool equals(const TwoVectors& other, f32 tolerance = 1e-4f) const noexcept {
        return vectors_equal(v1, other.v1, tolerance) &&
               vectors_equal(v2, other.v2, tolerance);
    }

    [[nodiscard]] TwoVectors operator-() const noexcept {
        return TwoVectors{-v1, -v2};
    }

    TwoVectors& operator+=(const TwoVectors& other) noexcept {
        v1 += other.v1;
        v2 += other.v2;
        return *this;
    }
    TwoVectors& operator-=(const TwoVectors& other) noexcept {
        v1 -= other.v1;
        v2 -= other.v2;
        return *this;
    }
    TwoVectors& operator*=(f32 scale) noexcept {
        v1 *= scale;
        v2 *= scale;
        return *this;
    }
    TwoVectors& operator/=(f32 scale) noexcept {
        const f32 reciprocal = 1.0f / scale;
        v1 *= reciprocal;
        v2 *= reciprocal;
        return *this;
    }
    TwoVectors& operator*=(const TwoVectors& other) noexcept {
        v1 = v1 * other.v1;
        v2 = v2 * other.v2;
        return *this;
    }
    TwoVectors& operator/=(const TwoVectors& other) noexcept {
        v1 = div_components(v1, other.v1);
        v2 = div_components(v2, other.v2);
        return *this;
    }

    // Interleaved component access: 0=v1.x 1=v2.x 2=v1.y 3=v2.y
    // 4=v1.z 5=v2.z. operator[] precondition: index in [0, 6).
    f32& operator[](int index) noexcept { return *component_at(index); }
    const f32& operator[](int index) const noexcept { return *component_at(index); }

    // Fail-safe lane: nullptr outside [0, 6).
    [[nodiscard]] f32* component_at(int index) noexcept {
        switch (index) {
            case 0: return &v1.x;
            case 1: return &v2.x;
            case 2: return &v1.y;
            case 3: return &v2.y;
            case 4: return &v1.z;
            case 5: return &v2.z;
            default: return nullptr;
        }
    }
    [[nodiscard]] const f32* component_at(int index) const noexcept {
        switch (index) {
            case 0: return &v1.x;
            case 1: return &v2.x;
            case 2: return &v1.y;
            case 3: return &v2.y;
            case 4: return &v1.z;
            case 5: return &v2.z;
            default: return nullptr;
        }
    }

    [[nodiscard]] f32 get_max() const noexcept {
        return std::max({v1.x, v1.y, v1.z, v2.x, v2.y, v2.z});
    }
    [[nodiscard]] f32 get_min() const noexcept {
        return std::min({v1.x, v1.y, v1.z, v2.x, v2.y, v2.z});
    }

    [[nodiscard]] std::string to_string() const {
        char buffer[160];
        std::snprintf(buffer, sizeof(buffer),
                      "V1=(X=%g Y=%g Z=%g) V2=(X=%g Y=%g Z=%g)",
                      static_cast<double>(v1.x), static_cast<double>(v1.y),
                      static_cast<double>(v1.z), static_cast<double>(v2.x),
                      static_cast<double>(v2.y), static_cast<double>(v2.z));
        return std::string{buffer};
    }

private:
    // Core Vec3 has no Hadamard division; do it componentwise.
    [[nodiscard]] static Vec3 div_components(const Vec3& a, const Vec3& b) noexcept {
        return Vec3{a.x / b.x, a.y / b.y, a.z / b.z};
    }
    [[nodiscard]] static bool components_equal(const Vec3& a, const Vec3& b) noexcept {
        return a.x == b.x && a.y == b.y && a.z == b.z;
    }
    [[nodiscard]] static bool vectors_equal(const Vec3& a, const Vec3& b, f32 tol) noexcept {
        return std::abs(a.x - b.x) <= tol && std::abs(a.y - b.y) <= tol &&
               std::abs(a.z - b.z) <= tol;
    }
};

[[nodiscard]] inline TwoVectors operator*(f32 scale, const TwoVectors& pair) noexcept {
    return pair * scale;
}

} // namespace whale::twovec

} // namespace whale
