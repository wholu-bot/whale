#include "whale/math/Transform.h"
#include <algorithm>
#include <cmath>

// ==== Place.cpp (merged into Transform) ====


namespace whale::place {
namespace {

f64 finite_or_zero(f64 value) { return std::isfinite(value) ? value : 0.0; }

f32 finite_or_zero_f(f32 value) { return std::isfinite(value) ? value : 0.0f; }

Vec3 clean(const Vec3& value) {
    return Vec3{finite_or_zero_f(value.x), finite_or_zero_f(value.y), finite_or_zero_f(value.z)};
}

} // namespace

std::optional<Transform> multiply(const Transform& outer, const Transform& inner) {
    const Mat4 product = outer.matrix() * inner.matrix();
    const std::optional<decompose::Decomposition> parts = decompose::decompose_matrix(product);
    if (!parts.has_value()) {
        return std::nullopt;
    }
    Transform out;
    out.position = parts->translation;
    out.rotation = parts->rotation;
    out.scale = parts->scale;
    return out;
}

std::optional<Transform> inverse(const Transform& transform) {
    const Vec3 scale = clean(transform.scale);
    if (std::abs(scale.x) <= 1e-12f || std::abs(scale.y) <= 1e-12f ||
        std::abs(scale.z) <= 1e-12f) {
        return std::nullopt;
    }
    const Vec3 inv_scale{1.0f / scale.x, 1.0f / scale.y, 1.0f / scale.z};
    const Quat inv_rotation = transform.rotation.normalized().conjugate();
    const Vec3 negated{-transform.position.x, -transform.position.y, -transform.position.z};
    const Vec3 scaled_negated{negated.x * inv_scale.x, negated.y * inv_scale.y,
                              negated.z * inv_scale.z};
    Transform out;
    out.rotation = inv_rotation;
    out.scale = inv_scale;
    out.position = inv_rotation.rotate(scaled_negated);
    return out;
}

std::optional<Transform> to_local(const Transform& parent, const Transform& child) {
    const std::optional<Transform> parent_inverse = inverse(parent);
    if (!parent_inverse.has_value()) {
        return std::nullopt;
    }
    return multiply(*parent_inverse, child);
}

Transform blend(const Transform& from, const Transform& to, f64 t) {
    const f64 clamped = std::clamp(finite_or_zero(t), 0.0, 1.0);
    const auto lerp_f32 = [clamped](f32 a, f32 b) {
        return static_cast<f32>(static_cast<f64>(a) +
                                (static_cast<f64>(b) - static_cast<f64>(a)) * clamped);
    };
    Transform out;
    out.position = Vec3{lerp_f32(from.position.x, to.position.x), lerp_f32(from.position.y, to.position.y),
                        lerp_f32(from.position.z, to.position.z)};
    out.scale = Vec3{lerp_f32(from.scale.x, to.scale.x), lerp_f32(from.scale.y, to.scale.y),
                     lerp_f32(from.scale.z, to.scale.z)};
    out.rotation = Quat::slerp(from.rotation.normalized(), to.rotation.normalized(),
                               static_cast<f32>(clamped));
    return out;
}

} // namespace whale::place

// ==== Euler.cpp (merged into Transform) ====


namespace whale::euler {
namespace {

f64 finite_or_zero(f64 value) { return std::isfinite(value) ? value : 0.0; }

f64 snap_component(f64 value, f64 grid) {
    if (!(grid > 0.0)) {
        return value;
    }
    return std::round(value / grid) * grid;
}

} // namespace

Euler Euler::normalized() const {
    f64 p = meridian::to_half_turn_degrees(finite_or_zero(pitch));
    f64 y = finite_or_zero(yaw);
    f64 r = finite_or_zero(roll);
    if (p > 90.0) {
        p = 180.0 - p;
        y += 180.0;
        r += 180.0;
    } else if (p < -90.0) {
        p = -180.0 - p;
        y += 180.0;
        r += 180.0;
    }
    return Euler{p, meridian::to_half_turn_degrees(y), meridian::to_half_turn_degrees(r)};
}

Euler Euler::denormalized() const {
    return Euler{meridian::to_full_turn_degrees(finite_or_zero(pitch)),
                 meridian::to_full_turn_degrees(finite_or_zero(yaw)),
                 meridian::to_full_turn_degrees(finite_or_zero(roll))};
}

Quat Euler::to_quat() const {
    return Quat::from_euler(meridian::degrees_to_radians(finite_or_zero(pitch)),
                            meridian::degrees_to_radians(finite_or_zero(yaw)),
                            meridian::degrees_to_radians(finite_or_zero(roll)));
}

Euler Euler::from_quat(const Quat& quat) {
    // YXZ extraction from the rotation matrix, with an explicit gimbal
    // branch (core's to_euler_yxz collapses yaw/roll to 0 near pitch
    // +/-90; here pitch = +/-90 folds them into one combined angle).
    const Mat4 m = quat.normalized().to_mat4(); // column-major: R[row][col] == m.m[col*4+row]
    const f64 sin_pitch = std::clamp(static_cast<f64>(-m.m[9]), -1.0, 1.0);
    const f64 pitch = std::asin(sin_pitch);
    f64 yaw = 0.0;
    f64 roll = 0.0;
    if (std::abs(std::cos(pitch)) > 1e-6) {
        yaw = std::atan2(static_cast<f64>(m.m[8]), static_cast<f64>(m.m[10]));
        roll = std::atan2(static_cast<f64>(m.m[1]), static_cast<f64>(m.m[5]));
    } else {
        // pitch = +90: yaw-roll is observable; pitch = -90: yaw+roll.
        // Either way atan2(-R20, R00) recovers the combined angle, so
        // store it all in yaw with roll = 0.
        yaw = std::atan2(static_cast<f64>(-m.m[2]), static_cast<f64>(m.m[0]));
        roll = 0.0;
    }
    return Euler{meridian::radians_to_degrees(pitch), meridian::radians_to_degrees(yaw),
                 meridian::radians_to_degrees(roll)}
        .normalized();
}

Euler Euler::from_direction(const Vec3& dir) {
    const f64 x = finite_or_zero(dir.x);
    const f64 y = finite_or_zero(dir.y);
    const f64 z = finite_or_zero(dir.z);
    const f64 len = std::sqrt(x * x + y * y + z * z);
    if (!(len > 0.0)) {
        return Euler{};
    }
    const f64 nx = x / len;
    const f64 ny = y / len;
    const f64 nz = z / len;
    constexpr f64 kRadToDeg = 57.2957795130823208768;
    Euler out;
    out.pitch = std::asin(std::clamp(-ny, -1.0, 1.0)) * kRadToDeg;
    out.yaw = std::atan2(nx, nz) * kRadToDeg;
    out.roll = 0.0;
    return out;
}

Vec3 Euler::forward() const { return rotate(Vec3::unit_z()); }

Vec3 Euler::rotate(const Vec3& value) const { return to_quat().rotate(value); }

Vec3 Euler::unrotate(const Vec3& value) const { return to_quat().conjugate().rotate(value); }

Euler Euler::inverse() const { return from_quat(to_quat().conjugate()); }

Euler Euler::grid_snapped(const Euler& grid) const {
    return Euler{snap_component(finite_or_zero(pitch), finite_or_zero(grid.pitch)),
                 snap_component(finite_or_zero(yaw), finite_or_zero(grid.yaw)),
                 snap_component(finite_or_zero(roll), finite_or_zero(grid.roll))};
}

bool Euler::equals_orientation(const Euler& other, f64 tolerance_degrees) const {
    const f64 tolerance = finite_or_zero(tolerance_degrees);
    const f64 cosine =
        std::clamp(static_cast<f64>(std::abs(to_quat().dot(other.to_quat()))), 0.0, 1.0);
    const f64 angle_degrees = meridian::radians_to_degrees(2.0 * std::acos(cosine));
    return angle_degrees <= tolerance;
}

bool Euler::is_nearly_zero(f64 tolerance_degrees) const {
    return equals_orientation(Euler{}, tolerance_degrees);
}

} // namespace whale::euler


// ==== Dualquat.cpp (merged into Quat) ====

namespace whale::dualquat {
namespace {

// Instantiate the common shape in this TU so the header is also
// exercised standalone.
[[maybe_unused]] const bool kDualquatInstantiated = [] {
    const DualQuat moving = DualQuat::from_rotation_translation(
        Quat::identity(), Vec3{2.0f, 0.0f, 0.0f});
    const Vec3 moved = moving.transform_point(Vec3{1.0f, 1.0f, 1.0f});
    return moved.x == 3.0f && moved.y == 1.0f;
}();

} // namespace
} // namespace whale::dualquat

