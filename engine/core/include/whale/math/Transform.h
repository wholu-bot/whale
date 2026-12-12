#pragma once

#include "whale/math/Mat4.h"
#include "whale/math/Quat.h"
#include "whale/math/Vec.h"
#include "whale/core/Config.h"
#include "whale/math/Transform.h"
#include <optional>

namespace whale {

// Position, rotation, scale. The local matrix is T * R * S (scale, then rotate, then translate).
struct Transform {
    Vec3 position{0.0f, 0.0f, 0.0f};
    Quat rotation = Quat::identity();
    Vec3 scale{1.0f, 1.0f, 1.0f};

    [[nodiscard]] Mat4 matrix() const {
        return Mat4::translation(position) * rotation.to_mat4() * Mat4::scale(scale);
    }

    [[nodiscard]] Mat4 inverse_matrix() const { return matrix().inverse(); }

    [[nodiscard]] Vec3 transform_point(const Vec3& point) const {
        return matrix().transform_point(point);
    }

    [[nodiscard]] Vec3 transform_direction(const Vec3& direction) const {
        return rotation.rotate(direction * scale);
    }
};


// ==== place (merged into Transform.h) ====

// Place: composing whale::Transform values (position/rotation/scale).
//
// multiply(outer, inner) applies `inner` first, then `outer` — the
// result's matrix is outer.matrix() * inner.matrix(). Composition goes
// through decompose() of the product matrix, so any shear the pair
// creates is discarded (the same trade the matrix-based multiply makes
// in the engine this is modelled on); a singular product (zero scale
// anywhere) yields nullopt instead of a fabricated rotation.
//
// inverse() is the TRS inverse (invR * (invS * -T)); exact when the
// scale is uniform, approximate for anisotropic scale under rotation
// (such a transform's inverse is not itself a TRS). It refuses zero
// scales. to_local(parent, child) is multiply(inverse(parent),
// child): the child's coordinates expressed in the parent's frame.
// blend() interpolates translation/scale linearly and rotation by slerp.



namespace place {

[[nodiscard]] std::optional<Transform> multiply(const Transform& outer, const Transform& inner);
[[nodiscard]] std::optional<Transform> inverse(const Transform& transform);
[[nodiscard]] std::optional<Transform> to_local(const Transform& parent, const Transform& child);

// t clamps to [0, 1]; rotations slerp the short way.
[[nodiscard]] Transform blend(const Transform& from, const Transform& to, f64 t);

} // namespace whale::place


// ==== euler (merged into Transform.h) ====

// Euler: pitch/yaw/roll in degrees — the human-facing orientation type
// (the same idea as UE's TRotator, in Whale's Y-up YXZ convention).
//
//  - pitch rotates about +X, yaw about +Y, roll about +Z, applied
//    YXZ-intrinsic (identical to Quat::from_euler).
//  - normalized() removes winding the short way: pitch folds into
//    [-90, 90] (flipping yaw/roll by 180 when it folds), yaw/roll wrap
//    to (-180, 180].
//  - denormalized() wraps every component into [0, 360).
//  - equals_orientation compares final orientations through quaternions
//    (wound rotators like (0, 0, 360) equal the identity), while
//    operator== is exact component equality.
//  - forward() is the rotated +Z axis in whale space.
//
// Fields are plain degrees and are *not* auto-normalized on construction;
// call normalized() where canonical form matters.


namespace euler {

struct Euler {
    f64 pitch = 0.0; // degrees about X
    f64 yaw = 0.0;   // degrees about Y
    f64 roll = 0.0;  // degrees about Z

    [[nodiscard]] Euler normalized() const;
    [[nodiscard]] Euler denormalized() const;

    [[nodiscard]] Quat to_quat() const;
    [[nodiscard]] static Euler from_quat(const Quat& quat);

    // Roll-free orientation whose forward() (+Z) points along dir:
    // pitch = asin(-dir.y) and yaw = atan2(dir.x, dir.z) on the
    // normalized direction. A zero direction yields the identity.
    // Inverse of forward() for roll == 0.
    [[nodiscard]] static Euler from_direction(const Vec3& dir);

    [[nodiscard]] Vec3 forward() const;
    [[nodiscard]] Vec3 rotate(const Vec3& value) const;
    [[nodiscard]] Vec3 unrotate(const Vec3& value) const;
    [[nodiscard]] Euler inverse() const;

    // Snap each component to the nearest multiple of the grid component
    // (a zero grid component leaves that axis untouched).
    [[nodiscard]] Euler grid_snapped(const Euler& grid) const;

    [[nodiscard]] bool equals_orientation(const Euler& other, f64 tolerance_degrees = 1e-4) const;
    [[nodiscard]] bool is_nearly_zero(f64 tolerance_degrees = 1e-4) const;

    Euler operator+(const Euler& other) const {
        return Euler{pitch + other.pitch, yaw + other.yaw, roll + other.roll};
    }
    Euler operator-(const Euler& other) const {
        return Euler{pitch - other.pitch, yaw - other.yaw, roll - other.roll};
    }
    Euler operator*(f64 scale) const { return Euler{pitch * scale, yaw * scale, roll * scale}; }

    bool operator==(const Euler& other) const {
        return pitch == other.pitch && yaw == other.yaw && roll == other.roll;
    }
    bool operator!=(const Euler& other) const { return !(*this == other); }
};

} // namespace whale::euler


// ==== dualquat (merged into Quat.h) ====

// Dualquat: a dual quaternion in the spirit of the engine's
// TDualQuat -- a rotation quaternion `real` plus a dual part
// `dual` = (translation / 2 as a pure quaternion) * real. A unit
// dual quaternion (real unit, real . dual = 0) is a rigid
// transform; composing transforms is dual quaternion
// multiplication, which interpolates as a screw motion.
//
// Semantics carried over from the engine version:
//  - from_transform() builds (translation/2) * rotation and
//    drops scale entirely (scale is reattached by to_transform).
//  - Product: (a + eps*b)(c + eps*d) = ac + eps(ad + bc);
//    addition and scalar scaling are componentwise. (The
//    engine's product writes the dual part as bc + da instead;
//    that ordering is inconsistent with its own from/to
//    conversions -- composition and inverse do not close -- so
//    Whale uses the standard ad + bc form and documents the
//    correction here.)
//  - normalized() scales both parts by 1 / |real| only.
//  - Translation extraction is 2 * vec(dual * conjugate(real)).
//
// Own additions, documented:
//  - normalized_unit() additionally projects the component of
//    dual parallel to real out of dual, enforcing the unit
//    constraint real . dual = 0 (translation is unaffected).
//  - conjugate() and a general inverse() (a^-1 - eps*a^-1*b*a^-1),
//    transform_point(), and lerp_normalized() (normalized lerp
//    with sign flip; an approximation of true screw ScLERP).
//  - A zero real part normalizes to identity instead of
//    dividing by zero.


namespace dualquat {

struct DualQuat {
    Quat real = Quat::identity();
    Quat dual{0.0f, 0.0f, 0.0f, 0.0f};

    [[nodiscard]] static DualQuat identity() noexcept { return {}; }

    // Rigid transform from rotation + translation (dual part is
    // (translation/2 as a pure quaternion) * rotation).
    [[nodiscard]] static DualQuat from_rotation_translation(const Quat& rotation,
                                                            const Vec3& translation) noexcept {
        const Vec3 half = translation * 0.5f;
        const Quat pure{half.x, half.y, half.z, 0.0f};
        return DualQuat{rotation, pure * rotation};
    }

    // From a Transform, dropping its scale (as the engine's
    // TDualQuat(const FTransform&) does).
    [[nodiscard]] static DualQuat from_transform(const Transform& transform) noexcept {
        return from_rotation_translation(transform.rotation, transform.position);
    }

    [[nodiscard]] Quat rotation() const noexcept { return real.normalized(); }

    [[nodiscard]] Vec3 translation() const noexcept {
        const Quat rotated = dual * real.conjugate();
        return Vec3{rotated.x, rotated.y, rotated.z} * 2.0f;
    }

    // Back to a Transform; scale is attached verbatim.
    [[nodiscard]] Transform to_transform(const Vec3& scale = Vec3{1.0f, 1.0f, 1.0f}) const noexcept {
        return Transform{translation(), rotation(), scale};
    }

    // Applies the rigid transform (assumes a unit dual quat).
    [[nodiscard]] Vec3 transform_point(const Vec3& point) const noexcept {
        return rotation().rotate(point) + translation();
    }

    [[nodiscard]] DualQuat operator+(const DualQuat& other) const noexcept {
        return DualQuat{add_quat(real, other.real), add_quat(dual, other.dual)};
    }

    [[nodiscard]] DualQuat operator-() const noexcept {
        return DualQuat{neg_quat(real), neg_quat(dual)};
    }

    [[nodiscard]] DualQuat operator-(const DualQuat& other) const noexcept {
        return DualQuat{add_quat(real, neg_quat(other.real)),
                        add_quat(dual, neg_quat(other.dual))};
    }

    [[nodiscard]] DualQuat operator*(const DualQuat& other) const noexcept {
        // Standard dual product (see header note on the engine's
        // term ordering): ac + eps(ad + bc).
        return DualQuat{real * other.real,
                        add_quat(real * other.dual, dual * other.real)};
    }

    [[nodiscard]] DualQuat operator*(f32 scalar) const noexcept {
        return DualQuat{scale_quat(real, scalar), scale_quat(dual, scalar)};
    }

    // Engine parity: scale both parts by 1 / |real|.
    [[nodiscard]] DualQuat normalized() const noexcept {
        const f32 length = real.length();
        if (!(length > 0.0f)) {
            return identity();
        }
        const f32 inv = 1.0f / length;
        return (*this) * inv;
    }

    // Full unit normalization: also removes the component of
    // dual parallel to real so real . dual = 0.
    [[nodiscard]] DualQuat normalized_unit() const noexcept {
        DualQuat unit = normalized();
        const f32 parallel = unit.real.dot(unit.dual);
        unit.dual = add_quat(unit.dual, scale_quat(unit.real, -parallel));
        return unit;
    }

    [[nodiscard]] DualQuat conjugate() const noexcept {
        return DualQuat{real.conjugate(), dual.conjugate()};
    }

    // General inverse a^-1 - eps * a^-1 * b * a^-1. For a unit
    // dual quaternion this coincides with conjugate().
    [[nodiscard]] DualQuat inverse() const noexcept {
        const f32 length_squared = real.length_squared();
        if (!(length_squared > 0.0f)) {
            return identity();
        }
        const Quat real_inv = scale_quat(real.conjugate(), 1.0f / length_squared);
        const Quat dual_inv = neg_quat(real_inv * dual * real_inv);
        return DualQuat{real_inv, dual_inv};
    }

    // Eight-component dot (sign agreement for interpolation).
    [[nodiscard]] f32 dot8(const DualQuat& other) const noexcept {
        return real.dot(other.real) + dual.dot(other.dual);
    }

private:
    [[nodiscard]] static Quat add_quat(const Quat& a, const Quat& b) noexcept {
        return Quat{a.x + b.x, a.y + b.y, a.z + b.z, a.w + b.w};
    }
    [[nodiscard]] static Quat neg_quat(const Quat& q) noexcept {
        return Quat{-q.x, -q.y, -q.z, -q.w};
    }
    [[nodiscard]] static Quat scale_quat(const Quat& q, f32 scalar) noexcept {
        return Quat{q.x * scalar, q.y * scalar, q.z * scalar, q.w * scalar};
    }
};

// Normalized lerp with shortest-path sign flip. Approximate
// (not true screw ScLERP): exact at the ends and at the
// midpoint of symmetric pairs, near-constant speed elsewhere.
[[nodiscard]] inline DualQuat lerp_normalized(const DualQuat& a, const DualQuat& b, f32 t) {
    const f32 sign = a.dot8(b) < 0.0f ? -1.0f : 1.0f;
    const DualQuat blended = a + (b * sign - a) * t;
    return blended.normalized_unit();
}

} // namespace whale::dualquat



} // namespace whale
