#pragma once

#include <cmath>

#include "whale/math/Math.h"
#include "whale/math/Mat4.h"
#include "whale/math/Vec.h"
#include "whale/core/Config.h"

namespace whale {

// Unit quaternion (x, y, z, w). Rotates vectors with v' = q * v * q^-1.
struct Quat {
    f32 x = 0.0f;
    f32 y = 0.0f;
    f32 z = 0.0f;
    f32 w = 1.0f;

    constexpr Quat() = default;
    constexpr Quat(f32 x_value, f32 y_value, f32 z_value, f32 w_value)
        : x(x_value), y(y_value), z(z_value), w(w_value) {}

    [[nodiscard]] static constexpr Quat identity() { return {0.0f, 0.0f, 0.0f, 1.0f}; }

    [[nodiscard]] static Quat from_axis_angle(const Vec3& axis, f32 angle_radians) {
        const Vec3 normalized_axis = ::whale::normalize(axis);
        const f32 half_angle = angle_radians * 0.5f;
        const f32 sine = std::sin(half_angle);
        return {normalized_axis.x * sine,
                normalized_axis.y * sine,
                normalized_axis.z * sine,
                std::cos(half_angle)};
    }

    // YXZ order: yaw around Y, then pitch around X, then roll around Z.
    [[nodiscard]] static Quat from_euler(f32 pitch, f32 yaw, f32 roll) {
        const Quat qx = from_axis_angle(Vec3::unit_x(), pitch);
        const Quat qy = from_axis_angle(Vec3::unit_y(), yaw);
        const Quat qz = from_axis_angle(Vec3::unit_z(), roll);
        return qy * qx * qz;
    }

    // Inverse of from_euler (YXZ intrinsic order), as {pitch, yaw, roll}
    // radians. Near pitch = +/-90 degrees yaw/roll degenerate to a single
    // combined rotation, as with any Euler convention.
    [[nodiscard]] Vec3 to_euler_yxz() const {
        const Mat4 m = to_mat4(); // column-major: R[row][col] == m.m[col * 4 + row]
        const f32 pitch = std::asin(clamp(-m.m[9], -1.0f, 1.0f));
        const f32 yaw = std::atan2(m.m[8], m.m[10]);
        const f32 roll = std::atan2(m.m[1], m.m[5]);
        return {pitch, yaw, roll};
    }

    [[nodiscard]] f32 length_squared() const { return x * x + y * y + z * z + w * w; }
    [[nodiscard]] f32 length() const { return std::sqrt(length_squared()); }

    // Four-dimensional dot product. Two unit quaternions are the same rotation
    // when the absolute value is 1, which is how tests compare orientation
    // results without pinning a sign (q and -q are the same rotation).
    [[nodiscard]] constexpr f32 dot(const Quat& other) const {
        return x * other.x + y * other.y + z * other.z + w * other.w;
    }

    [[nodiscard]] Quat normalized() const {
        const f32 squared = length_squared();
        if (squared <= 0.0f) {
            return identity();
        }
        const f32 inverse_length = 1.0f / std::sqrt(squared);
        return {x * inverse_length, y * inverse_length, z * inverse_length, w * inverse_length};
    }

    void normalize() { *this = normalized(); }

    [[nodiscard]] constexpr Quat conjugate() const { return {-x, -y, -z, w}; }

    [[nodiscard]] constexpr Quat operator*(const Quat& other) const {
        return {
            w * other.x + x * other.w + y * other.z - z * other.y,
            w * other.y - x * other.z + y * other.w + z * other.x,
            w * other.z + x * other.y - y * other.x + z * other.w,
            w * other.w - x * other.x - y * other.y - z * other.z,
        };
    }

    [[nodiscard]] Vec3 rotate(const Vec3& value) const {
        const Vec3 q_vector{x, y, z};
        const Vec3 t = cross(q_vector, value) * 2.0f;
        return value + t * w + cross(q_vector, t);
    }

    [[nodiscard]] Mat4 to_mat4() const {
        const f32 xx = x * x;
        const f32 yy = y * y;
        const f32 zz = z * z;
        const f32 xy = x * y;
        const f32 xz = x * z;
        const f32 yz = y * z;
        const f32 wx = w * x;
        const f32 wy = w * y;
        const f32 wz = w * z;

        Mat4 result = Mat4::identity();
        result.m[0] = 1.0f - 2.0f * (yy + zz);
        result.m[1] = 2.0f * (xy + wz);
        result.m[2] = 2.0f * (xz - wy);

        result.m[4] = 2.0f * (xy - wz);
        result.m[5] = 1.0f - 2.0f * (xx + zz);
        result.m[6] = 2.0f * (yz + wx);

        result.m[8] = 2.0f * (xz + wy);
        result.m[9] = 2.0f * (yz - wx);
        result.m[10] = 1.0f - 2.0f * (xx + yy);

        return result;
    }

    [[nodiscard]] static Quat slerp(const Quat& a, const Quat& b, f32 t) {
        Quat target = b;
        f32 cosine = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
        if (cosine < 0.0f) {
            target = {-b.x, -b.y, -b.z, -b.w};
            cosine = -cosine;
        }

        if (cosine > 0.9995f) {
            return Quat{a.x + (target.x - a.x) * t,
                        a.y + (target.y - a.y) * t,
                        a.z + (target.z - a.z) * t,
                        a.w + (target.w - a.w) * t}
                .normalized();
        }

        const f32 theta = std::acos(clamp(cosine, -1.0f, 1.0f));
        const f32 sine = std::sin(theta);
        const f32 weight_a = std::sin((1.0f - t) * theta) / sine;
        const f32 weight_b = std::sin(t * theta) / sine;
        return Quat{a.x * weight_a + target.x * weight_b,
                    a.y * weight_a + target.y * weight_b,
                    a.z * weight_a + target.z * weight_b,
                    a.w * weight_a + target.w * weight_b};
    }
};


// ==== quatops (merged into Quat.h) ====

// Quatops: operations on whale::Quat that the core type does not
// carry. Every function sanitizes its inputs first (non-finite
// components read as 0, an all-zero quaternion reads as identity) and
// normalizes internally, so callers do not need unit inputs.
//
// Angle conventions: axis_angle() reports the shortest form — angle
// in [0, pi] with the axis flipped whenever w < 0 (q and -q are the
// same rotation). angular_distance() likewise returns [0, pi].


namespace quatops {

struct AxisAngle {
    Vec3 axis = Vec3::unit_x();
    f32 angle_radians = 0.0f;
};

// Inverse rotation: the input is normalized first, so the result is
// always a unit quaternion ready for Quat::rotate. A zero quaternion
// yields the identity.
[[nodiscard]] Quat inverse_quat(const Quat& q);

// Rotated basis directions (forward = +X, right = +Y, up = +Z).
[[nodiscard]] Vec3 axis_x(const Quat& q);
[[nodiscard]] Vec3 axis_y(const Quat& q);
[[nodiscard]] Vec3 axis_z(const Quat& q);
[[nodiscard]] inline Vec3 forward_vector(const Quat& q) { return axis_x(q); }
[[nodiscard]] inline Vec3 right_vector(const Quat& q) { return axis_y(q); }
[[nodiscard]] inline Vec3 up_vector(const Quat& q) { return axis_z(q); }

// Unit rotation axis; +X for the identity (no rotation axis exists).
[[nodiscard]] Vec3 rotation_axis(const Quat& q);
// Shortest-arc angle in [0, pi].
[[nodiscard]] f32 rotation_angle(const Quat& q);
[[nodiscard]] AxisAngle axis_angle(const Quat& q);

// Angle between two rotations, in [0, pi].
[[nodiscard]] f32 angular_distance(const Quat& a, const Quat& b);
// Hypersphere error in [0, 0.5]: 0 for the same rotation (sign-free),
// 0.5 for perpendicular orientations.
[[nodiscard]] f32 error_measure(const Quat& a, const Quat& b);

// Smallest rotation taking direction `from` onto direction `to`
// (lengths ignored; a zero or non-finite direction yields identity).
// For near-opposite directions the 180-degree axis is picked
// deterministically (least-aligned coordinate axis).
[[nodiscard]] Quat rotation_between(const Vec3& from, const Vec3& to);
[[nodiscard]] Quat rotation_between_normals(const Vec3& from, const Vec3& to);

// Quaternion logarithm (w = 0 result): axis * angle. Exp is its
// inverse. Together they give rotation vectors: axis * angle in
// vector form, handy for blending small rotations.
[[nodiscard]] Quat log_quat(const Quat& q);
[[nodiscard]] Quat exp_quat(const Quat& q);
[[nodiscard]] Vec3 to_rotation_vector(const Quat& q);
[[nodiscard]] Quat from_rotation_vector(const Vec3& rotation_vector);

} // namespace whale::quatops


// ==== matops (merged into Mat4.h) ====

// Matops: operations on whale::Mat4 (column-major; columns 0-2 are
// the basis images, column 3 is the translation) that the core type
// does not carry. Axis arguments wrap modulo 3. Scaling notions are
// per basis column — the column-major analogue of the row view.
// Non-finite entries read as 0 in measures; with_* helpers sanitize
// the values they write.



namespace matops {

struct ExtractedScaling {
    Mat4 without_scale;
    Vec3 scale{};
};

[[nodiscard]] bool is_finite_matrix(const Mat4& matrix);
[[nodiscard]] Mat4 sanitized(const Mat4& matrix);

// Full 4x4 determinant (double precision), and the determinant of
// the upper-left 3x3 rotation part.
[[nodiscard]] f64 determinant(const Mat4& matrix);
[[nodiscard]] f64 rotation_determinant(const Mat4& matrix);
[[nodiscard]] f64 trace(const Mat4& matrix);

[[nodiscard]] Vec3 origin(const Mat4& matrix);
[[nodiscard]] Mat4 with_origin(const Mat4& matrix, const Vec3& new_origin);
[[nodiscard]] Mat4 without_translation(const Mat4& matrix);
[[nodiscard]] Mat4 concat_translation(const Mat4& matrix, const Vec3& translation);
[[nodiscard]] Mat4 scale_translation(const Mat4& matrix, const Vec3& scale3d);

// Basis columns (axis wraps modulo 3) and their unit versions.
[[nodiscard]] Vec3 scaled_axis(const Mat4& matrix, int axis);
[[nodiscard]] Vec3 unit_axis(const Mat4& matrix, int axis);
[[nodiscard]] std::array<Vec3, 3> scaled_axes(const Mat4& matrix);
[[nodiscard]] std::array<Vec3, 3> unit_axes(const Mat4& matrix);
// Copy with one basis column replaced (its fourth-row entry kept).
[[nodiscard]] Mat4 with_axis(const Mat4& matrix, int axis, const Vec3& value);

// Per-column scale magnitudes and their extremes.
[[nodiscard]] Vec3 scale_vector(const Mat4& matrix);
[[nodiscard]] f32 minimum_axis_scale(const Mat4& matrix);
[[nodiscard]] f32 maximum_axis_scale(const Mat4& matrix);

// Columns normalized to unit length (zero columns unchanged,
// translation preserved).
[[nodiscard]] Mat4 without_scaling(const Mat4& matrix);
// Splits scale off: unit-column matrix plus the magnitudes removed.
[[nodiscard]] ExtractedScaling extract_scaling(const Mat4& matrix);


} // namespace whale::matops

// ==== matbuild (merged into Mat4.h) ====

// Matbuild: ready-made matrix constructions beyond the core
// factories (translation/scale/axis rotations). All inputs are
// sanitized: non-finite components read as 0, a degenerate mirror
// normal yields the identity, and quaternions go through the
// normalizing inverse in quatops.
//
// Plane convention for the mirror builders: n . p + d = 0 with unit
// n (the same signed-distance convention as whale::Plane).


namespace matbuild {

// Rotation by q about the pivot point: T(pivot) * R(q) * T(-pivot).
// The pivot is a fixed point of the result.
[[nodiscard]] Mat4 rotation_about_point(const Quat& rotation, const Vec3& pivot);
// Same, from an axis/angle pair.
[[nodiscard]] Mat4 rotation_about_axis_point(const Vec3& axis, f32 angle_radians,
                                             const Vec3& pivot);

// Rotation matrix of the inverse rotation (the transpose of the
// rotation matrix of q).
[[nodiscard]] Mat4 inverse_rotation(const Quat& rotation);

// Reflection across the plane n . p + d = 0 (n normalized
// internally; a degenerate normal yields the identity).
[[nodiscard]] Mat4 mirror_across_plane(const Vec3& normal, f32 distance);
// Reflection across the plane through `point` with the given normal.
[[nodiscard]] Mat4 mirror_through_point(const Vec3& normal, const Vec3& point);

// Shear: x' = x + sxy*y + sxz*z, y' = y + syx*x + syz*z,
// z' = z + szx*x + szy*y.
[[nodiscard]] Mat4 shear(f32 sxy, f32 sxz, f32 syx, f32 syz, f32 szx, f32 szy);

// Scale about a pivot point: T(pivot) * S(scale) * T(-pivot).
[[nodiscard]] Mat4 scale_about_point(const Vec3& scale, const Vec3& pivot);

} // namespace whale::matbuild


// ==== decompose (merged into Mat4.h) ====

// Decompose: a 4x4 affine matrix back into translation/rotation/scale.
//
// This is the inverse direction of the usual transform->matrix build
// (scale in local axes, then rotate, then translate). decompose()
// recovers translation from the last column, scale from basis column
// lengths, and rotation by orthonormalizing the normalized columns
// (Gram-Schmidt from the X axis, Z rebuilt as XxY) — so any shear in
// the input is discarded, not represented. A negative determinant
// (mirror) puts the sign on scale.x, keeping the rotation proper.
//
// compose() rebuilds the matrix; compose(decompose(m)) reproduces m
// exactly when m came from a shear-free TRS (up to float error).
// Degenerate input (non-finite entries, a zero-length basis column)
// yields nullopt.



namespace decompose {

struct Decomposition {
    Vec3 translation{};
    Vec3 scale{1.0f, 1.0f, 1.0f};
    Quat rotation{};
};

[[nodiscard]] std::optional<Decomposition> decompose_matrix(const Mat4& matrix);
[[nodiscard]] Mat4 compose(const Decomposition& decomposition);

} // namespace whale::decompose

} // namespace whale
