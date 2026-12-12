#include "whale/math/Quat.h"
#include <algorithm>
#include <cmath>
#include <numbers>

// ==== Quatops.cpp (merged into Quat) ====


namespace whale::quatops {
namespace {

constexpr f32 kSmall = 1e-6f;

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

Quat clean(const Quat& q) {
    const Quat value{finite_or_zero(q.x), finite_or_zero(q.y), finite_or_zero(q.z),
                     finite_or_zero(q.w)};
    if (value.length_squared() <= 0.0f) {
        return Quat::identity();
    }
    return value.normalized();
}

Vec3 clean_dir(const Vec3& value) {
    return Vec3{finite_or_zero(value.x), finite_or_zero(value.y), finite_or_zero(value.z)};
}

bool try_normalize(const Vec3& value, Vec3& out) {
    const Vec3 v = clean_dir(value);
    const f32 len = length(v);
    if (!(len > kSmall)) {
        return false;
    }
    out = v * (1.0f / len);
    return true;
}

// Shortest-arc form: negate when w < 0 so the angle lands in [0, pi].
Quat shortest(const Quat& q) {
    const Quat value = clean(q);
    return value.w < 0.0f ? Quat{-value.x, -value.y, -value.z, -value.w} : value;
}

} // namespace

Quat inverse_quat(const Quat& q) {
    // clean() normalizes, so the result is always the unit inverse
    // rotation (usable directly with Quat::rotate).
    return clean(q).conjugate();
}

Vec3 axis_x(const Quat& q) { return clean(q).rotate(Vec3::unit_x()); }
Vec3 axis_y(const Quat& q) { return clean(q).rotate(Vec3::unit_y()); }
Vec3 axis_z(const Quat& q) { return clean(q).rotate(Vec3::unit_z()); }

Vec3 rotation_axis(const Quat& q) {
    const Quat value = shortest(q);
    const f32 sq = value.x * value.x + value.y * value.y + value.z * value.z;
    if (sq < kSmall * kSmall) {
        return Vec3::unit_x();
    }
    const f32 inv = 1.0f / std::sqrt(sq);
    return Vec3{value.x * inv, value.y * inv, value.z * inv};
}

f32 rotation_angle(const Quat& q) {
    const Quat value = shortest(q);
    return 2.0f * std::acos(clamp(value.w, -1.0f, 1.0f));
}

AxisAngle axis_angle(const Quat& q) {
    return AxisAngle{rotation_axis(q), rotation_angle(q)};
}

f32 angular_distance(const Quat& a, const Quat& b) {
    const f32 d = std::abs(clean(a).dot(clean(b)));
    const f32 clamped = clamp(d, 0.0f, 1.0f);
    return std::acos(clamp(2.0f * clamped * clamped - 1.0f, -1.0f, 1.0f));
}

f32 error_measure(const Quat& a, const Quat& b) {
    const f32 d = std::abs(clean(a).dot(clean(b)));
    if (d >= 0.9999999f) {
        return 0.0f;
    }
    return std::acos(clamp(d, 0.0f, 1.0f)) / std::numbers::pi_v<f32>;
}

Quat rotation_between(const Vec3& from, const Vec3& to) {
    Vec3 a{};
    Vec3 b{};
    if (!try_normalize(from, a) || !try_normalize(to, b)) {
        return Quat::identity();
    }
    const f32 w = 1.0f + dot(a, b);
    if (w >= kSmall) {
        return Quat{cross(a, b).x, cross(a, b).y, cross(a, b).z, w}.normalized();
    }
    // Opposite directions: rotate 180 degrees about any axis
    // perpendicular to `a`. Pick the coordinate axis least aligned
    // with `a` so the cross product stays well-conditioned.
    const Vec3 basis = (std::abs(a.x) <= std::abs(a.y) && std::abs(a.x) <= std::abs(a.z))
                           ? Vec3::unit_x()
                           : (std::abs(a.y) <= std::abs(a.z) ? Vec3::unit_y() : Vec3::unit_z());
    const Vec3 axis = cross(a, basis);
    const f32 len = length(axis);
    if (!(len > kSmall)) {
        return Quat::identity();
    }
    const Vec3 unit = axis * (1.0f / len);
    return Quat{unit.x, unit.y, unit.z, 0.0f};
}

Quat rotation_between_normals(const Vec3& from, const Vec3& to) {
    return rotation_between(from, to);
}

Quat log_quat(const Quat& q) {
    const Quat value = shortest(q);
    const f32 w = clamp(value.w, -1.0f, 1.0f);
    const f32 angle = std::acos(w);
    const f32 sine = std::sin(angle);
    const f32 scale = sine >= kSmall ? angle / sine : 1.0f;
    return Quat{value.x * scale, value.y * scale, value.z * scale, 0.0f};
}

Quat exp_quat(const Quat& q) {
    const Quat value{finite_or_zero(q.x), finite_or_zero(q.y), finite_or_zero(q.z),
                     finite_or_zero(q.w)};
    const f32 angle = std::sqrt(value.x * value.x + value.y * value.y + value.z * value.z);
    const f32 sine = std::sin(angle);
    const f32 scale = std::abs(sine) >= kSmall ? sine / angle : 1.0f;
    return Quat{value.x * scale, value.y * scale, value.z * scale, std::cos(angle)};
}

Vec3 to_rotation_vector(const Quat& q) {
    const Quat logged = log_quat(q);
    return Vec3{2.0f * logged.x, 2.0f * logged.y, 2.0f * logged.z};
}

Quat from_rotation_vector(const Vec3& rotation_vector) {
    const Vec3 v = clean_dir(rotation_vector);
    return exp_quat(Quat{0.5f * v.x, 0.5f * v.y, 0.5f * v.z, 0.0f});
}

} // namespace whale::quatops


// ==== Matops.cpp (merged into Mat4) ====


namespace whale::matops {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

Vec3 clean(const Vec3& value) {
    return Vec3{finite_or_zero(value.x), finite_or_zero(value.y), finite_or_zero(value.z)};
}

int wrap_axis(int axis) {
    const int wrapped = axis % 3;
    return wrapped < 0 ? wrapped + 3 : wrapped;
}

// Matrix entry by (row, col), sanitized to double.
f64 e(const Mat4& matrix, int row, int col) {
    return static_cast<f64>(finite_or_zero(matrix(static_cast<usize>(row), static_cast<usize>(col))));
}

f64 det3(const Mat4& m, const int (&rows)[3], const int (&cols)[3]) {
    const f64 a = e(m, rows[0], cols[0]);
    const f64 b = e(m, rows[0], cols[1]);
    const f64 c = e(m, rows[0], cols[2]);
    const f64 d = e(m, rows[1], cols[0]);
    const f64 f = e(m, rows[1], cols[1]);
    const f64 g = e(m, rows[1], cols[2]);
    const f64 h = e(m, rows[2], cols[0]);
    const f64 i = e(m, rows[2], cols[1]);
    const f64 j = e(m, rows[2], cols[2]);
    return a * (f * j - g * i) - b * (d * j - g * h) + c * (d * i - f * h);
}

f64 column_length(const Mat4& matrix, int axis) {
    const Vec3 v = scaled_axis(matrix, axis);
    return std::sqrt(static_cast<f64>(v.x) * v.x + static_cast<f64>(v.y) * v.y +
                     static_cast<f64>(v.z) * v.z);
}

} // namespace

bool is_finite_matrix(const Mat4& matrix) {
    for (const f32 entry : matrix.m) {
        if (!std::isfinite(entry)) {
            return false;
        }
    }
    return true;
}

Mat4 sanitized(const Mat4& matrix) {
    Mat4 out = matrix;
    for (f32& entry : out.m) {
        entry = finite_or_zero(entry);
    }
    return out;
}

f64 rotation_determinant(const Mat4& matrix) {
    const int idx[3] = {0, 1, 2};
    return det3(matrix, idx, idx);
}

f64 determinant(const Mat4& matrix) {
    // Laplace expansion along the first row in double precision.
    f64 total = 0.0;
    for (int col = 0; col < 4; ++col) {
        int rows[3];
        int cols[3];
        int ri = 0;
        int ci = 0;
        for (int r = 1; r < 4; ++r) {
            rows[ri++] = r;
        }
        for (int c = 0; c < 4; ++c) {
            if (c != col) {
                cols[ci++] = c;
            }
        }
        const f64 minor = det3(matrix, rows, cols);
        total += (col % 2 == 0 ? 1.0 : -1.0) * e(matrix, 0, col) * minor;
    }
    return total;
}

f64 trace(const Mat4& matrix) {
    return e(matrix, 0, 0) + e(matrix, 1, 1) + e(matrix, 2, 2) + e(matrix, 3, 3);
}

Vec3 origin(const Mat4& matrix) { return clean(Vec3{matrix.m[12], matrix.m[13], matrix.m[14]}); }

Mat4 with_origin(const Mat4& matrix, const Vec3& new_origin) {
    Mat4 out = sanitized(matrix);
    const Vec3 value = clean(new_origin);
    out.m[12] = value.x;
    out.m[13] = value.y;
    out.m[14] = value.z;
    return out;
}

Mat4 without_translation(const Mat4& matrix) {
    Mat4 out = sanitized(matrix);
    out.m[12] = 0.0f;
    out.m[13] = 0.0f;
    out.m[14] = 0.0f;
    return out;
}

Mat4 concat_translation(const Mat4& matrix, const Vec3& translation) {
    Mat4 out = sanitized(matrix);
    const Vec3 t = clean(translation);
    out.m[12] += t.x;
    out.m[13] += t.y;
    out.m[14] += t.z;
    return out;
}

Mat4 scale_translation(const Mat4& matrix, const Vec3& scale3d) {
    Mat4 out = sanitized(matrix);
    const Vec3 s = clean(scale3d);
    out.m[12] *= s.x;
    out.m[13] *= s.y;
    out.m[14] *= s.z;
    return out;
}

Vec3 scaled_axis(const Mat4& matrix, int axis) {
    const int col = wrap_axis(axis) * 4;
    return clean(Vec3{matrix.m[static_cast<usize>(col)], matrix.m[static_cast<usize>(col + 1)],
                      matrix.m[static_cast<usize>(col + 2)]});
}

Vec3 unit_axis(const Mat4& matrix, int axis) {
    const Vec3 v = scaled_axis(matrix, axis);
    const f64 len = std::sqrt(static_cast<f64>(v.x) * v.x + static_cast<f64>(v.y) * v.y +
                              static_cast<f64>(v.z) * v.z);
    if (!(len > 0.0)) {
        return Vec3{0.0f, 0.0f, 0.0f};
    }
    const f32 inv = static_cast<f32>(1.0 / len);
    return Vec3{v.x * inv, v.y * inv, v.z * inv};
}

std::array<Vec3, 3> scaled_axes(const Mat4& matrix) {
    return std::array<Vec3, 3>{scaled_axis(matrix, 0), scaled_axis(matrix, 1),
                               scaled_axis(matrix, 2)};
}

std::array<Vec3, 3> unit_axes(const Mat4& matrix) {
    return std::array<Vec3, 3>{unit_axis(matrix, 0), unit_axis(matrix, 1), unit_axis(matrix, 2)};
}

Mat4 with_axis(const Mat4& matrix, int axis, const Vec3& value) {
    Mat4 out = sanitized(matrix);
    const Vec3 compact = clean(value);
    const int col = wrap_axis(axis) * 4;
    out.m[static_cast<usize>(col)] = compact.x;
    out.m[static_cast<usize>(col + 1)] = compact.y;
    out.m[static_cast<usize>(col + 2)] = compact.z;
    return out;
}

Vec3 scale_vector(const Mat4& matrix) {
    return Vec3{static_cast<f32>(column_length(matrix, 0)),
                static_cast<f32>(column_length(matrix, 1)),
                static_cast<f32>(column_length(matrix, 2))};
}

f32 minimum_axis_scale(const Mat4& matrix) {
    const Vec3 scales = scale_vector(matrix);
    return std::min({scales.x, scales.y, scales.z});
}

f32 maximum_axis_scale(const Mat4& matrix) {
    const Vec3 scales = scale_vector(matrix);
    return std::max({scales.x, scales.y, scales.z});
}

Mat4 without_scaling(const Mat4& matrix) {
    Mat4 out = with_axis(matrix, 0, unit_axis(matrix, 0));
    // A zero column stays zero (unit_axis of it is zero), matching
    // the rows-with-zero-magnitude-are-unchanged rule.
    const auto set_axis_if_nonzero = [&out](const Mat4& source, int axis) {
        const Vec3 unit = unit_axis(source, axis);
        if (unit.x != 0.0f || unit.y != 0.0f || unit.z != 0.0f) {
            out = with_axis(out, axis, unit);
        }
    };
    set_axis_if_nonzero(matrix, 1);
    set_axis_if_nonzero(matrix, 2);
    return out;
}

ExtractedScaling extract_scaling(const Mat4& matrix) {
    ExtractedScaling out;
    out.without_scale = without_scaling(matrix);
    out.scale = scale_vector(matrix);
    return out;
}

} // namespace whale::matops

// ==== Matbuild.cpp (merged into Mat4) ====


namespace whale::matbuild {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

Vec3 clean(const Vec3& value) {
    return Vec3{finite_or_zero(value.x), finite_or_zero(value.y), finite_or_zero(value.z)};
}

Mat4 sanitized(const Mat4& matrix) {
    Mat4 out = matrix;
    for (f32& entry : out.m) {
        entry = finite_or_zero(entry);
    }
    return out;
}

bool try_unit(const Vec3& value, Vec3& out) {
    const Vec3 v = clean(value);
    const f64 len2 = static_cast<f64>(v.x) * v.x + static_cast<f64>(v.y) * v.y +
                     static_cast<f64>(v.z) * v.z;
    if (!(len2 > 1e-24)) {
        return false;
    }
    const f32 inv = static_cast<f32>(1.0 / std::sqrt(len2));
    out = Vec3{v.x * inv, v.y * inv, v.z * inv};
    return true;
}

} // namespace

Mat4 rotation_about_point(const Quat& rotation, const Vec3& pivot) {
    const Vec3 p = clean(pivot);
    const Vec3 negated{-p.x, -p.y, -p.z};
    return sanitized(Mat4::translation(p) * rotation.normalized().to_mat4() *
                     Mat4::translation(negated));
}

Mat4 rotation_about_axis_point(const Vec3& axis, f32 angle_radians, const Vec3& pivot) {
    return rotation_about_point(Quat::from_axis_angle(axis, angle_radians), pivot);
}

Mat4 inverse_rotation(const Quat& rotation) {
    return sanitized(quatops::inverse_quat(rotation).to_mat4());
}

Mat4 mirror_across_plane(const Vec3& normal, f32 distance) {
    Vec3 n{};
    if (!try_unit(normal, n)) {
        return Mat4::identity();
    }
    const f32 d = finite_or_zero(distance);
    Mat4 out = Mat4::identity();
    const f32 comps[3] = {n.x, n.y, n.z};
    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col) {
            f32 value = -2.0f * comps[row] * comps[col];
            if (row == col) {
                value += 1.0f;
            }
            out(static_cast<usize>(row), static_cast<usize>(col)) = value;
        }
    }
    out.m[12] = -2.0f * d * n.x;
    out.m[13] = -2.0f * d * n.y;
    out.m[14] = -2.0f * d * n.z;
    return sanitized(out);
}

Mat4 mirror_through_point(const Vec3& normal, const Vec3& point) {
    Vec3 n{};
    if (!try_unit(normal, n)) {
        return Mat4::identity();
    }
    const Vec3 p = clean(point);
    const f32 d = -(n.x * p.x + n.y * p.y + n.z * p.z);
    return mirror_across_plane(n, d);
}

Mat4 shear(f32 sxy, f32 sxz, f32 syx, f32 syz, f32 szx, f32 szy) {
    Mat4 out = Mat4::identity();
    out.m[4] = finite_or_zero(sxy);  // (row 0, col 1)
    out.m[8] = finite_or_zero(sxz);  // (row 0, col 2)
    out.m[1] = finite_or_zero(syx);  // (row 1, col 0)
    out.m[9] = finite_or_zero(syz);  // (row 1, col 2)
    out.m[2] = finite_or_zero(szx);  // (row 2, col 0)
    out.m[6] = finite_or_zero(szy);  // (row 2, col 1)
    return out;
}

Mat4 scale_about_point(const Vec3& scale, const Vec3& pivot) {
    const Vec3 p = clean(pivot);
    const Vec3 negated{-p.x, -p.y, -p.z};
    return sanitized(Mat4::translation(p) * Mat4::scale(clean(scale)) *
                     Mat4::translation(negated));
}

} // namespace whale::matbuild

// ==== Decompose.cpp (merged into Mat4) ====


namespace whale::decompose {
namespace {

constexpr f32 kEpsilon = 1e-12f;

// Rotation matrix (row-major accessor) -> quaternion, largest-diagonal
// branch selection for stability.
Quat quat_from_basis(const Vec3& col0, const Vec3& col1, const Vec3& col2) {
    // R[row][col]: row0 = (col0.x, col1.x, col2.x), etc.
    const f32 r00 = col0.x;
    const f32 r10 = col0.y;
    const f32 r20 = col0.z;
    const f32 r01 = col1.x;
    const f32 r11 = col1.y;
    const f32 r21 = col1.z;
    const f32 r02 = col2.x;
    const f32 r12 = col2.y;
    const f32 r22 = col2.z;

    const f32 trace = r00 + r11 + r22;
    Quat q;
    if (trace > 0.0f) {
        const f32 s = std::sqrt(trace + 1.0f) * 2.0f;
        q = Quat{(r21 - r12) / s, (r02 - r20) / s, (r10 - r01) / s, 0.25f * s};
    } else if (r00 > r11 && r00 > r22) {
        const f32 s = std::sqrt(std::max(0.0f, 1.0f + r00 - r11 - r22)) * 2.0f;
        q = Quat{0.25f * s, (r01 + r10) / s, (r02 + r20) / s, (r21 - r12) / s};
    } else if (r11 > r22) {
        const f32 s = std::sqrt(std::max(0.0f, 1.0f + r11 - r00 - r22)) * 2.0f;
        q = Quat{(r01 + r10) / s, 0.25f * s, (r12 + r21) / s, (r02 - r20) / s};
    } else {
        const f32 s = std::sqrt(std::max(0.0f, 1.0f + r22 - r00 - r11)) * 2.0f;
        q = Quat{(r02 + r20) / s, (r12 + r21) / s, 0.25f * s, (r10 - r01) / s};
    }
    return q.normalized();
}

} // namespace

std::optional<Decomposition> decompose_matrix(const Mat4& matrix) {
    for (int i = 0; i < 16; ++i) {
        if (!std::isfinite(matrix.m[i])) {
            return std::nullopt;
        }
    }
    const Vec3 col0{matrix.m[0], matrix.m[1], matrix.m[2]};
    const Vec3 col1{matrix.m[4], matrix.m[5], matrix.m[6]};
    const Vec3 col2{matrix.m[8], matrix.m[9], matrix.m[10]};

    Vec3 scale{length(col0), length(col1), length(col2)};
    if (scale.x <= kEpsilon || scale.y <= kEpsilon || scale.z <= kEpsilon) {
        return std::nullopt;
    }
    const f32 determinant = dot(col0, cross(col1, col2));
    if (determinant < 0.0f) {
        scale.x = -scale.x;
    }

    const Vec3 n0 = col0 / scale.x;
    const Vec3 n1 = col1 / scale.y;
    const Vec3 n2 = col2 / scale.z;

    const f32 x_length = length(n0);
    if (!(x_length > kEpsilon)) {
        return std::nullopt;
    }
    const Vec3 basis_x = n0 / x_length;
    const Vec3 y_projected = n1 - basis_x * dot(basis_x, n1);
    const f32 y_length = length(y_projected);
    if (!(y_length > kEpsilon)) {
        return std::nullopt;
    }
    const Vec3 basis_y = y_projected / y_length;
    const Vec3 basis_z = cross(basis_x, basis_y);
    (void)n2; // rebuilt from the orthonormal pair; shear is discarded

    Decomposition out;
    out.translation = Vec3{matrix.m[12], matrix.m[13], matrix.m[14]};
    out.scale = scale;
    out.rotation = quat_from_basis(basis_x, basis_y, basis_z);
    return out;
}

Mat4 compose(const Decomposition& decomposition) {
    const Mat4 rotation = decomposition.rotation.normalized().to_mat4();
    const auto sane = [](f32 value) { return std::isfinite(value) ? value : 0.0f; };
    const Vec3 scale{sane(decomposition.scale.x), sane(decomposition.scale.y),
                     sane(decomposition.scale.z)};
    Mat4 out = Mat4::identity();
    const f32 scales[3] = {scale.x, scale.y, scale.z};
    for (int col = 0; col < 3; ++col) {
        const f32* column = &rotation.m[col * 4];
        out.m[col * 4 + 0] = column[0] * scales[col];
        out.m[col * 4 + 1] = column[1] * scales[col];
        out.m[col * 4 + 2] = column[2] * scales[col];
    }
    out.m[12] = std::isfinite(decomposition.translation.x) ? decomposition.translation.x : 0.0f;
    out.m[13] = std::isfinite(decomposition.translation.y) ? decomposition.translation.y : 0.0f;
    out.m[14] = std::isfinite(decomposition.translation.z) ? decomposition.translation.z : 0.0f;
    return out;
}

} // namespace whale::decompose


