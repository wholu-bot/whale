#pragma once

#include <algorithm>
#include <cmath>

#include "whale/math/Math.h"
#include "whale/math/Vec.h"
#include "whale/core/Config.h"
#include <array>
#include <optional>

namespace whale {

// The smallest pivot the 4x4 Gauss-Jordan elimination accepts. A pivot below this
// is the singular case; see Mat4::inverse for the reported-outcome overload.
inline constexpr f32 kInversePivotFloor = 1.0e-8f;

// 4x4 matrix, column-major storage: m[col * 4 + row].
//
// The engine uses column vectors (v' = M * v), right-handed coordinates, Y up,
// and a [0, 1] clip-space depth range.
struct Mat4 {
    f32 m[16]{};

    [[nodiscard]] static constexpr Mat4 identity() {
        Mat4 result;
        result.m[0] = 1.0f;
        result.m[5] = 1.0f;
        result.m[10] = 1.0f;
        result.m[15] = 1.0f;
        return result;
    }

    [[nodiscard]] static constexpr Mat4 zero() { return Mat4{}; }

    [[nodiscard]] static constexpr Mat4 translation(const Vec3& value) {
        Mat4 result = identity();
        result.m[12] = value.x;
        result.m[13] = value.y;
        result.m[14] = value.z;
        return result;
    }

    [[nodiscard]] static constexpr Mat4 scale(const Vec3& value) {
        Mat4 result = identity();
        result.m[0] = value.x;
        result.m[5] = value.y;
        result.m[10] = value.z;
        return result;
    }

    [[nodiscard]] static Mat4 rotation_x(f32 angle_radians) {
        const f32 c = std::cos(angle_radians);
        const f32 s = std::sin(angle_radians);
        Mat4 result = identity();
        result.m[5] = c;
        result.m[6] = s;
        result.m[9] = -s;
        result.m[10] = c;
        return result;
    }

    [[nodiscard]] static Mat4 rotation_y(f32 angle_radians) {
        const f32 c = std::cos(angle_radians);
        const f32 s = std::sin(angle_radians);
        Mat4 result = identity();
        result.m[0] = c;
        result.m[2] = -s;
        result.m[8] = s;
        result.m[10] = c;
        return result;
    }

    [[nodiscard]] static Mat4 rotation_z(f32 angle_radians) {
        const f32 c = std::cos(angle_radians);
        const f32 s = std::sin(angle_radians);
        Mat4 result = identity();
        result.m[0] = c;
        result.m[1] = s;
        result.m[4] = -s;
        result.m[5] = c;
        return result;
    }

 // Right-handed perspective, depth [0, 1]. The camera looks down -Z in view space.
    [[nodiscard]] static Mat4 perspective_rh_zo(f32 field_of_view_y_radians,
                                                f32 aspect_ratio,
                                                f32 near_plane,
                                                f32 far_plane) {
        WHALE_ASSERT(aspect_ratio > 0.0f, "Aspect ratio must be positive");
        WHALE_ASSERT(near_plane > 0.0f && far_plane > near_plane, "Invalid near/far planes");

        const f32 f = 1.0f / std::tan(field_of_view_y_radians * 0.5f);
        Mat4 result;
        result.m[0] = f / aspect_ratio;
        result.m[5] = f;
        result.m[10] = far_plane / (near_plane - far_plane);
        result.m[11] = -1.0f;
        result.m[14] = (far_plane * near_plane) / (near_plane - far_plane);
        result.m[15] = 0.0f;
        return result;
    }

 // Right-handed orthographic projection, depth [0, 1].
    [[nodiscard]] static Mat4 ortho_rh_zo(f32 left, f32 right, f32 bottom, f32 top, f32 near_plane,
                                          f32 far_plane) {
        WHALE_ASSERT(right != left && top != bottom && far_plane != near_plane, "Degenerate ortho matrix");

        Mat4 result = identity();
        result.m[0] = 2.0f / (right - left);
        result.m[5] = 2.0f / (top - bottom);
        result.m[10] = -1.0f / (far_plane - near_plane);
        result.m[12] = -(right + left) / (right - left);
        result.m[13] = -(top + bottom) / (top - bottom);
        result.m[14] = -near_plane / (far_plane - near_plane);
        result.m[15] = 1.0f;
        return result;
    }

 // Right-handed look-at view matrix.
    [[nodiscard]] static Mat4 look_at_rh(const Vec3& eye, const Vec3& center, const Vec3& up) {
        const Vec3 forward = normalize(center - eye);
        const Vec3 right = normalize(cross(forward, up));
        const Vec3 true_up = cross(right, forward);

        Mat4 result = identity();
        result.m[0] = right.x;
        result.m[4] = right.y;
        result.m[8] = right.z;
        result.m[12] = -dot(right, eye);

        result.m[1] = true_up.x;
        result.m[5] = true_up.y;
        result.m[9] = true_up.z;
        result.m[13] = -dot(true_up, eye);

        result.m[2] = -forward.x;
        result.m[6] = -forward.y;
        result.m[10] = -forward.z;
        result.m[14] = dot(forward, eye);

        return result;
    }

    [[nodiscard]] f32& operator()(usize row, usize column) { return m[column * 4 + row]; }
    [[nodiscard]] const f32& operator()(usize row, usize column) const { return m[column * 4 + row]; }

    [[nodiscard]] Mat4 operator*(const Mat4& other) const {
        Mat4 result;
        for (usize column = 0; column < 4; ++column) {
            for (usize row = 0; row < 4; ++row) {
                f32 value = 0.0f;
                for (usize k = 0; k < 4; ++k) {
                    value += m[k * 4 + row] * other.m[column * 4 + k];
                }
                result.m[column * 4 + row] = value;
            }
        }
        return result;
    }

    [[nodiscard]] Vec4 operator*(const Vec4& value) const {
        return {
            m[0] * value.x + m[4] * value.y + m[8] * value.z + m[12] * value.w,
            m[1] * value.x + m[5] * value.y + m[9] * value.z + m[13] * value.w,
            m[2] * value.x + m[6] * value.y + m[10] * value.z + m[14] * value.w,
            m[3] * value.x + m[7] * value.y + m[11] * value.z + m[15] * value.w,
        };
    }

    [[nodiscard]] Vec3 transform_point(const Vec3& point) const {
        const Vec4 result = (*this) * Vec4(point, 1.0f);
        if (std::fabs(result.w) > kEpsilon && std::fabs(result.w - 1.0f) > kEpsilon) {
            const f32 inverse_w = 1.0f / result.w;
            return {result.x * inverse_w, result.y * inverse_w, result.z * inverse_w};
        }
        return result.xyz();
    }

    [[nodiscard]] Vec3 transform_direction(const Vec3& direction) const {
        const Vec4 result = (*this) * Vec4(direction, 0.0f);
        return result.xyz();
    }

    [[nodiscard]] Mat4 transposed() const {
        Mat4 result;
        for (usize column = 0; column < 4; ++column) {
            for (usize row = 0; row < 4; ++row) {
                result.m[row * 4 + column] = m[column * 4 + row];
            }
        }
        return result;
    }

 // ---- Inversion with a reported outcome (opt-in, default off) ------------
 //

 // ("GeometryCore TMatrix3: add Inverse(bool&, RealType) to surface
 // success/failure and determinant threshold; implement original Inverse() via


 // assert, so a caller of a nearly-singular matrix received a matrix with no
 // way to tell "this is the inverse" from "this is singular"; the new overload
 // reports the outcome and lets the caller pick the determinant threshold that
 // means "too close to singular" for their data.
 //
 // Whale's host is the same 4x4 Gauss-Jordan inverse. The pivot product of
 // the elimination is the determinant for partial pivoting, so it is the
 // quantity the threshold is compared against, and it is computed in the same
 // pass as the elimination rather than by a second one.
 //
 // This port is opt-in at the call site in two ways, both recorded as Whale
 // judgements and not as the reference behaviour:
 // * the no-argument `inverse()` still returns a zero matrix on a singular
 // input, which is what its comment has always promised - the reference's version
 // returns identity instead, and changing Whale's return would be a
 // behaviour change beyond the port;
 // * the threshold defaults to 0, which adds no restriction, so the reported
 // outcome is exactly the old one. the reference's default is its own epsilon.
 // A caller that wants to reject ill-conditioned matrices passes a larger
 // threshold; a caller that wants to accept them cannot loosen the pivot
 // floor below kInversePivotFloor, which is documented as the accept rule.

 // The smallest pivot the elimination accepts lives at namespace scope as
 // kInversePivotFloor; a pivot below it is the singular case, unchanged from
 // before this port.

 // Gauss-Jordan inverse. Returns a zero matrix if the matrix is singular.
    [[nodiscard]] Mat4 inverse() const {
        bool succeeded = false;
        return inverse(succeeded, 0.0f);
    }

 // Gauss-Jordan inverse that reports whether the matrix was invertible, and
 // tightens the test to |det| >= `determinant_threshold` on top of the pivot
 // floor. `succeeded` is written on every return. On failure the result is a
 // zero matrix, exactly as the no-argument overload returns.
    [[nodiscard]] Mat4 inverse(bool& succeeded, f32 determinant_threshold = 0.0f) const {
        f32 a[4][8]{};
        for (usize row = 0; row < 4; ++row) {
            for (usize column = 0; column < 4; ++column) {
                a[row][column] = m[column * 4 + row];
            }
            a[row][4 + row] = 1.0f;
        }

 // The pivot product is the determinant under partial pivoting. Row swaps
 // flip its sign, which the magnitude comparison below discards.
        f32 determinant = 1.0f;
        for (usize column = 0; column < 4; ++column) {
            usize pivot_row = column;
            f32 pivot_value = std::fabs(a[pivot_row][column]);
            for (usize row = column + 1; row < 4; ++row) {
                const f32 candidate = std::fabs(a[row][column]);
                if (candidate > pivot_value) {
                    pivot_value = candidate;
                    pivot_row = row;
                }
            }

 // A non-finite pivot cannot be compared against the floor, and a
 // comparison with NaN is false, so it is tested for explicitly. the reference's
 // determinant comparison has the same effect (its `Abs(det) >= tol`
 // is false for a NaN determinant).
            if (!std::isfinite(pivot_value) || pivot_value < kInversePivotFloor) {
                succeeded = false;
                return Mat4{};
            }

            if (pivot_row != column) {
                determinant = -determinant;
                for (usize k = 0; k < 8; ++k) {
                    std::swap(a[pivot_row][k], a[column][k]);
                }
            }

            determinant *= a[column][column];
            const f32 inverse_pivot = 1.0f / a[column][column];
            for (usize k = 0; k < 8; ++k) {
                a[column][k] *= inverse_pivot;
            }

            for (usize row = 0; row < 4; ++row) {
                if (row == column) {
                    continue;
                }
                const f32 factor = a[row][column];
                if (factor == 0.0f) {
                    continue;
                }
                for (usize k = 0; k < 8; ++k) {
                    a[row][k] -= factor * a[column][k];
                }
            }
        }

        if (!std::isfinite(determinant) ||
            std::fabs(determinant) < determinant_threshold) {
            succeeded = false;
            return Mat4{};
        }

        succeeded = true;
        Mat4 result;
        for (usize row = 0; row < 4; ++row) {
            for (usize column = 0; column < 4; ++column) {
                result.m[column * 4 + row] = a[row][4 + column];
            }
        }
        return result;
    }
};




// ==== doublefloat (merged into Math.h) ====

// Doublefloat: double-float (two-float) values in the spirit of
// the engine's FDFScalar/FDFVector/FDFMatrix family -- a value
// stored as a high float plus a low float correction term, for
// precision beyond fp32 where fp64 is unavailable (notably
// shaders), plus origin-relative matrices for large worlds.
//
// Semantics carried over from the engine version:
//  - Split: high = float(in), low = float(in - high) computed
//    in double; recombine as double(high) + double(low).
//  - Vectors store parallel high/low vectors; component
//    accessors reassemble each lane's DfScalar.
//  - DfMatrix applies its matrix first, then adds
//    post_translation; DfInverseMatrix subtracts
//    pre_translation first, then applies its matrix.
//  - Relative-world factories: to-relative multiplies by
//    translation(-origin) on the right; from-relative by
//    translation(+origin) on the left; the clamped variant
//    replaces the origin column with the origin clamped
//    per-component to +/-2097151 (= 2^23 * 0.25 - 1, the
//    engine's UE_DF_FLOAT_MAX_VALUE precision bound).
//
// Own deviations, documented:
//  - Whale's core Mat4 is fp32, so the factories take Mat4
//    directly (no separate double-matrix return variants),
//    and safe_cast becomes a precision predicate
//    (matrix_origin_within_precision) instead of a debug-only
//    ensure. The split itself still uses fp64 on the CPU.
//  - Vector constructors take component doubles explicitly
//    (from_f64) rather than templated vector types, matching
//    Whale's concrete Vec2/Vec3/Vec4.



namespace doublefloat {

// One double-float scalar: value ~= high + low.
struct DfScalar {
    f32 high = 0.0f;
    f32 low = 0.0f;

    DfScalar() noexcept = default;
    DfScalar(f32 in_high, f32 in_low) noexcept : high(in_high), low(in_low) {}

    [[nodiscard]] static DfScalar from_f64(f64 value) noexcept {
        const f32 high_part = static_cast<f32>(value);
        const f32 low_part = static_cast<f32>(value - static_cast<f64>(high_part));
        return DfScalar{high_part, low_part};
    }

    [[nodiscard]] f64 to_f64() const noexcept {
        return static_cast<f64>(high) + static_cast<f64>(low);
    }
};

struct DfVec2 {
    Vec2 high{};
    Vec2 low{};

    DfVec2() noexcept = default;
    DfVec2(Vec2 in_high, Vec2 in_low) noexcept : high(in_high), low(in_low) {}

    [[nodiscard]] static DfVec2 from_f64(std::array<f64, 2> components) noexcept {
        const DfScalar x = DfScalar::from_f64(components[0]);
        const DfScalar y = DfScalar::from_f64(components[1]);
        return DfVec2{Vec2{x.high, y.high}, Vec2{x.low, y.low}};
    }

    [[nodiscard]] DfScalar x() const noexcept { return DfScalar{high.x, low.x}; }
    [[nodiscard]] DfScalar y() const noexcept { return DfScalar{high.y, low.y}; }
    [[nodiscard]] std::array<f64, 2> to_f64() const noexcept {
        return {x().to_f64(), y().to_f64()};
    }
};

struct DfVec3 {
    Vec3 high{};
    Vec3 low{};

    DfVec3() noexcept = default;
    DfVec3(Vec3 in_high, Vec3 in_low) noexcept : high(in_high), low(in_low) {}

    [[nodiscard]] static DfVec3 from_f64(std::array<f64, 3> components) noexcept {
        const DfScalar x = DfScalar::from_f64(components[0]);
        const DfScalar y = DfScalar::from_f64(components[1]);
        const DfScalar z = DfScalar::from_f64(components[2]);
        return DfVec3{Vec3{x.high, y.high, z.high}, Vec3{x.low, y.low, z.low}};
    }

    [[nodiscard]] DfScalar x() const noexcept { return DfScalar{high.x, low.x}; }
    [[nodiscard]] DfScalar y() const noexcept { return DfScalar{high.y, low.y}; }
    [[nodiscard]] DfScalar z() const noexcept { return DfScalar{high.z, low.z}; }
    [[nodiscard]] std::array<f64, 3> to_f64() const noexcept {
        return {x().to_f64(), y().to_f64(), z().to_f64()};
    }
};

struct DfVec4 {
    Vec4 high{};
    Vec4 low{};

    DfVec4() noexcept = default;
    DfVec4(Vec4 in_high, Vec4 in_low) noexcept : high(in_high), low(in_low) {}

    [[nodiscard]] static DfVec4 from_f64(std::array<f64, 4> components) noexcept {
        const DfScalar x = DfScalar::from_f64(components[0]);
        const DfScalar y = DfScalar::from_f64(components[1]);
        const DfScalar z = DfScalar::from_f64(components[2]);
        const DfScalar w = DfScalar::from_f64(components[3]);
        return DfVec4{Vec4{x.high, y.high, z.high, w.high}, Vec4{x.low, y.low, z.low, w.low}};
    }

    [[nodiscard]] DfScalar x() const noexcept { return DfScalar{high.x, low.x}; }
    [[nodiscard]] DfScalar y() const noexcept { return DfScalar{high.y, low.y}; }
    [[nodiscard]] DfScalar z() const noexcept { return DfScalar{high.z, low.z}; }
    [[nodiscard]] DfScalar w() const noexcept { return DfScalar{high.w, low.w}; }
    [[nodiscard]] std::array<f64, 4> to_f64() const noexcept {
        return {x().to_f64(), y().to_f64(), z().to_f64(), w().to_f64()};
    }
};

// Largest |origin| component keeping fp32 precision >= 0.25
// (engine parity: 2^23 * 1/4 - 1).
inline constexpr f32 kMaxSafeOrigin = 2097151.0f;

// True when every origin (translation column) component of the
// matrix fits the precision bound above.
[[nodiscard]] inline bool matrix_origin_within_precision(const Mat4& matrix) noexcept {
    return std::abs(matrix(0, 3)) <= kMaxSafeOrigin &&
           std::abs(matrix(1, 3)) <= kMaxSafeOrigin &&
           std::abs(matrix(2, 3)) <= kMaxSafeOrigin;
}

// Transform *to* relative world space: apply the matrix, then
// add post_translation (the renderer's relative-world trick).
struct DfMatrix {
    Mat4 m{};
    Vec3 post_translation{};

    DfMatrix() noexcept = default;
    DfMatrix(Mat4 in_matrix, Vec3 in_post_translation) noexcept
        : m(in_matrix), post_translation(in_post_translation) {}

    // m = to_world * translation(-origin); post = origin.
    [[nodiscard]] static DfMatrix make_to_relative_world(const Vec3& origin,
                                                         const Mat4& to_world) noexcept {
        return DfMatrix{to_world * Mat4::translation(origin * -1.0f), origin};
    }

    // Like make_to_relative_world, but the relative origin is
    // clamped per component to +/-kMaxSafeOrigin first (the
    // matrix keeps to_world's rotation/scale, origin replaced).
    [[nodiscard]] static DfMatrix make_clamped_to_relative_world(
        const Vec3& origin, const Mat4& to_world) noexcept {
        Mat4 clamped = to_world;
        const Vec3 relative = to_world_origin(to_world) - origin;
        const Vec3 clamped_origin{std::clamp(relative.x, -kMaxSafeOrigin, kMaxSafeOrigin),
                                  std::clamp(relative.y, -kMaxSafeOrigin, kMaxSafeOrigin),
                                  std::clamp(relative.z, -kMaxSafeOrigin, kMaxSafeOrigin)};
        clamped(0, 3) = clamped_origin.x;
        clamped(1, 3) = clamped_origin.y;
        clamped(2, 3) = clamped_origin.z;
        return DfMatrix{clamped, origin};
    }

    [[nodiscard]] Vec3 transform_point(const Vec3& point) const noexcept {
        const Vec4 transformed = m * Vec4{point.x, point.y, point.z, 1.0f};
        return Vec3{transformed.x, transformed.y, transformed.z} + post_translation;
    }

    [[nodiscard]] static Vec3 to_world_origin(const Mat4& matrix) noexcept {
        return Vec3{matrix(0, 3), matrix(1, 3), matrix(2, 3)};
    }
};

// Transform *from* relative world space: subtract
// pre_translation from the input first, then apply the matrix.
struct DfInverseMatrix {
    Mat4 m{};
    Vec3 pre_translation{};

    DfInverseMatrix() noexcept = default;
    DfInverseMatrix(Mat4 in_matrix, Vec3 in_pre_translation) noexcept
        : m(in_matrix), pre_translation(in_pre_translation) {}

    // m = translation(origin) * from_world; pre = origin.
    [[nodiscard]] static DfInverseMatrix make_from_relative_world(
        const Vec3& origin, const Mat4& from_world) noexcept {
        return DfInverseMatrix{Mat4::translation(origin) * from_world, origin};
    }

    [[nodiscard]] Vec3 transform_point(const Vec3& point) const noexcept {
        const Vec3 shifted = point - pre_translation;
        const Vec4 transformed = m * Vec4{shifted.x, shifted.y, shifted.z, 1.0f};
        return Vec3{transformed.x, transformed.y, transformed.z};
    }
};

} // namespace whale::doublefloat



} // namespace whale
