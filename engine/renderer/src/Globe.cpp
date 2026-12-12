#include "whale/globe/Globe.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <limits>

namespace whale::globe {
namespace {

constexpr f32 kPi = 3.14159265358979323846f;

// The largest float below one. Square samples for the disc clamp here so
// the centred coordinate -- and therefore the radius -- stays below one.
constexpr f32 kBelowOne = 0.99999994f;

// A small denominator guard, 2^-64: far below any float coordinate that
// reaches a division, so it only ever stands in where the divisor is zero.
constexpr f32 kEpsilon = 5.42101086243e-20f;

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

// The sign of a centred coordinate as a multiplier: -1, 0 or 1. Zero maps
// to zero, so a sample on an axis lands on the coordinate plane.
f32 sign_of(f32 value) {
    return static_cast<f32>(static_cast<int>(value > 0.0f) - static_cast<int>(value < 0.0f));
}

f32 clean_unit(f32 value) { return std::clamp(finite_or_zero(value), 0.0f, 1.0f); }

// The sample coordinate with the magnitude of `magnitude` and the sign bit
// of `sign_source`: the quadrant of the result is copied bit-wise rather
// than by a conditional, which is what keeps a signed zero's quadrant.
f32 with_sign_of(f32 magnitude, f32 sign_source) {
    constexpr u32 kSignBit = 0x80000000u;
    const u32 bits = std::bit_cast<u32>(magnitude) & ~kSignBit;
    const u32 sign = std::bit_cast<u32>(sign_source) & kSignBit;
    return std::bit_cast<f32>(bits | sign);
}

// `atan(x) * 2/pi` on [0, 1] by a sixth-degree minimax polynomial, evaluated
// by Horner's rule from the top coefficient down. The largest error of the
// polynomial itself is about 4.1e-6 (measured against `atan` in double).
f32 atan_fraction(f32 x) {
    constexpr f32 t1 = 0.406758566246788489601959989e-5f;
    constexpr f32 t2 = 0.636226545274016134946890922156f;
    constexpr f32 t3 = 0.61572017898280213493197203466e-2f;
    constexpr f32 t4 = -0.247333733281268944196501420480f;
    constexpr f32 t5 = 0.881770664775316294736387951347e-1f;
    constexpr f32 t6 = 0.419038818029165735901852432784e-1f;
    constexpr f32 t7 = -0.251390972343483509333252996350e-1f;

    f32 phi = t6 + t7 * x;
    phi = t5 + phi * x;
    phi = t4 + phi * x;
    phi = t3 + phi * x;
    phi = t2 + phi * x;
    phi = t1 + phi * x;
    return phi;
}

f32 clean_disk_sample(f32 value) { return std::clamp(finite_or_zero(value), 0.0f, kBelowOne); }

// The rim cosine and rim sine squared, clamped to their ranges; a
// non-finite width reads as zero before the clamp, like the square
// samples' components.
f32 clean_cos_max(f32 value) { return std::clamp(finite_or_zero(value), -1.0f, 1.0f); }

f32 clean_sin2_max(f32 value) { return std::clamp(finite_or_zero(value), 0.0f, 1.0f); }

// `1 - cos_max` from `sin2_max = sin^2(half-angle)` (already clamped to
// [0, 1]). Below 0.01 the series `x * (0.5 + 0.125 * x)` stands in: the
// dropped `x^3 / 16` term is about 6e-8 there, while `1 - sqrt(1 - x)`
// cancels away digits the narrower cone cannot spare. Above it the
// direct form is accurate and the series would not be.
f32 one_minus_cos_from_sin2(f32 sin2_max) {
    return sin2_max < 0.01f ? sin2_max * (0.5f + 0.125f * sin2_max)
                            : 1.0f - std::sqrt(std::max(0.0f, 1.0f - sin2_max));
}

// The uniform density over a cone of the given `1 - cos_max`: the
// reciprocal solid angle. A zero-width cone has no solid angle to spread
// over, so its density is infinite, not zero.
f32 cone_pdf_from_one_minus(f32 one_minus_cos_max) {
    return one_minus_cos_max > 0.0f
               ? 1.0f / (2.0f * kPi * one_minus_cos_max)
               : std::numeric_limits<f32>::infinity();
}

// The cone axis as a unit vector: components are scaled by the largest
// one first so a huge or tiny axis reads the same as a unit one, and a
// zero or all-non-finite axis reads as +z, the maps' pole.
Vec3 unit_axis_or_z(Vec3 axis) {
    const Vec3 cleaned{finite_or_zero(axis.x), finite_or_zero(axis.y), finite_or_zero(axis.z)};
    const f32 scale = std::max({std::fabs(cleaned.x), std::fabs(cleaned.y), std::fabs(cleaned.z)});
    if (!(scale > 0.0f)) {
        return Vec3::unit_z();
    }
    const Vec3 scaled = cleaned * (1.0f / scale);
    const f32 len = std::sqrt(dot(scaled, scaled));
    if (!(len > 0.0f)) {
        return Vec3::unit_z();
    }
    return scaled * (1.0f / len);
}

// An orthonormal pair (u, v) around a unit axis: the reference is the
// coordinate axis the cone axis leans on least, so their cross product
// is never near zero, and v completes the frame by crossing back.
void cone_frame(const Vec3& axis, Vec3& u, Vec3& v) {
    const f32 ax = std::fabs(axis.x);
    const f32 ay = std::fabs(axis.y);
    const f32 az = std::fabs(axis.z);
    const Vec3 reference = (ax <= ay && ax <= az) ? Vec3::unit_x()
                                                  : (ay <= az ? Vec3::unit_y() : Vec3::unit_z());
    const Vec3 crossed = cross(axis, reference);
    const f32 len = std::sqrt(dot(crossed, crossed));
    if (!(len > 0.0f)) {
        u = Vec3::unit_x();
        v = Vec3::unit_y();
        return;
    }
    u = crossed * (1.0f / len);
    v = cross(axis, u);
}

// A local cone point -- `local_xy` in the frame's tangent plane at height
// `cos_theta` along the axis -- turned into a world unit direction. The
// renormalisation only removes float rounding in the frame and the
// components; it scales the point radially, so the polar angle (and for
// the concentric form, the adjacency of neighbours) is untouched.
Vec3 orient_cone_point(const Vec3& axis, const Vec3& u, const Vec3& v, const Vec2& local_xy,
                       f32 cos_theta) {
    const Vec3 result = axis * cos_theta + u * local_xy.x + v * local_xy.y;
    const f32 len = std::sqrt(dot(result, result));
    if (!(len > 0.0f) || !std::isfinite(len)) {
        return axis;
    }
    return result * (1.0f / len);
}

} // namespace

ConcentricCircle concentric_circle(Vec2 e) {
    // Centre the square on [-kBelowOne, kBelowOne]: the one-step-short shift
    // is the clamp above, so the ring coordinate stays strictly below one.
    const Vec2 p{2.0f * clean_disk_sample(e.x) - kBelowOne,
                 2.0f * clean_disk_sample(e.y) - kBelowOne};
    const Vec2 a{std::fabs(p.x), std::fabs(p.y)};
    const f32 lo = std::min(a.x, a.y);
    const f32 hi = std::max(a.x, a.y);

    // The angle fraction inside the octant: the ratio of the smaller to the
    // larger coordinate sweeps the octant, and the octants above the
    // diagonal fold onto the next quadrant of the circle.
    const f32 angle =
        (kPi / 4.0f) * (lo / (hi + kEpsilon) + 2.0f * static_cast<f32>(a.y >= a.x ? 1 : 0));

    // The circle point at that angle, with the sample's quadrant signs
    // grafted on: the angle's cosines are non-negative on their range, so
    // clearing their sign bits loses nothing.
    const Vec2 around{with_sign_of(std::cos(angle), p.x), with_sign_of(std::sin(angle), p.y)};
    return ConcentricCircle{around, hi};
}

Vec2 concentric_disk(Vec2 e) {
    const ConcentricCircle circle = concentric_circle(e);
    return circle.around * circle.radius;
}

Vec3 square_to_sphere(Vec2 uv) {
    const Vec2 centred{2.0f * clean_unit(uv.x) - 1.0f, 2.0f * clean_unit(uv.y) - 1.0f};
    const Vec2 a{std::fabs(centred.x), std::fabs(centred.y)};

    // The diamond coordinate picks the ring: inside the inscribed diamond the
    // ring climbs to the centre pole, outside it descends to the corners.
    const f32 d = 1.0f - (a.x + a.y);
    const f32 r = 1.0f - std::fabs(d);

    // The angle fraction inside the octant. At r = 0 (the centre and the
    // corners) the fraction is undefined and the ring radius below is zero,
    // so the pole comes out along the axis either way.
    const f32 angle = r == 0.0f ? 0.0f : (kPi / 4.0f) * ((a.y - a.x) / r + 1.0f);

    // The ring's horizontal radius: `r * sqrt(2 - r^2)` with the height
    // `sign(d) * (1 - r^2)` is a unit vector, since the two squares sum to
    // `r^2 (2 - r^2) + (1 - r^2)^2 = 1`.
    const f32 ring = r * std::sqrt(2.0f - r * r);
    return Vec3{ring * sign_of(centred.x) * std::fabs(std::cos(angle)),
                ring * sign_of(centred.y) * std::fabs(std::sin(angle)),
                sign_of(d) * (1.0f - r * r)};
}

Vec2 sphere_to_square(Vec3 direction) {
    const Vec3 cleaned{finite_or_zero(direction.x), finite_or_zero(direction.y),
                       finite_or_zero(direction.z)};

    // Normalise by way of the largest component, so a huge or tiny direction
    // scales down before it can overflow a length square -- and so a signed
    // zero keeps its sign through the division.
    const f32 scale = std::max({std::fabs(cleaned.x), std::fabs(cleaned.y), std::fabs(cleaned.z)});
    if (!(scale > 0.0f)) {
        return Vec2{0.5f, 0.5f};
    }
    const Vec3 scaled = cleaned * (1.0f / scale);
    const f32 inv_length = 1.0f / std::sqrt(dot(scaled, scaled));
    const Vec3 dir = scaled * inv_length;

    const Vec3 a{std::fabs(dir.x), std::fabs(dir.y), std::fabs(dir.z)};

    // The ring coordinate from the height, and the octant angle ratio.
    const f32 r = std::sqrt(std::max(0.0f, 1.0f - a.z));
    const f32 ratio = std::min(a.x, a.y) / (std::max(a.x, a.y) + kEpsilon);

    // The angle fraction, mirrored above the octant diagonal.
    f32 fraction = atan_fraction(ratio);
    fraction = a.x < a.y ? 1.0f - fraction : fraction;

    Vec2 centred{r - fraction * r, fraction * r};
    if (dir.z < 0.0f) {
        centred = Vec2{1.0f - centred.y, 1.0f - centred.x};
    }

    // Restore the quadrants from the direction's sign bits, then re-centre
    // the square on [0, 1].
    centred.x = std::bit_cast<f32>(std::bit_cast<u32>(centred.x) ^
                                   (std::bit_cast<u32>(dir.x) & 0x80000000u));
    centred.y = std::bit_cast<f32>(std::bit_cast<u32>(centred.y) ^
                                   (std::bit_cast<u32>(dir.y) & 0x80000000u));
    return centred * 0.5f + Vec2{0.5f, 0.5f};
}

f32 cone_solid_angle_cos(f32 cos_max) {
    return 2.0f * kPi * (1.0f - clean_cos_max(cos_max));
}

f32 cone_solid_angle_sin2(f32 sin2_max) {
    return 2.0f * kPi * one_minus_cos_from_sin2(clean_sin2_max(sin2_max));
}

ConeSample uniform_cone(Vec2 e, f32 cos_max, Vec3 axis) {
    const f32 cos_max_clean = clean_cos_max(cos_max);
    const f32 one_minus_cos_max = 1.0f - cos_max_clean;
    const Vec3 axis_unit = unit_axis_or_z(axis);
    if (!(one_minus_cos_max > 0.0f)) {
        // Zero-width cone: the axis itself, with the infinite density its
        // zero solid angle implies.
        return ConeSample{axis_unit, std::numeric_limits<f32>::infinity()};
    }

    const f32 ex = clean_unit(e.x);
    const f32 ey = clean_unit(e.y);
    const f32 cos_theta =
        std::clamp(cos_max_clean + one_minus_cos_max * ey, -1.0f, 1.0f);
    // sin^2 = (1 - cos)(1 + cos), with `1 - cos_theta` taken as
    // `(1 - cos_max) * (1 - e.y)` rather than by subtracting the rounded
    // cosine from one, where a narrow cone would cancel to zero.
    const f32 sin_theta =
        std::sqrt(std::max(0.0f, one_minus_cos_max * (1.0f - ey) * (1.0f + cos_theta)));

    const f32 phi = 2.0f * kPi * ex;
    const Vec2 local_xy{sin_theta * std::cos(phi), sin_theta * std::sin(phi)};
    Vec3 u{};
    Vec3 v{};
    cone_frame(axis_unit, u, v);
    return ConeSample{orient_cone_point(axis_unit, u, v, local_xy, cos_theta),
                      cone_pdf_from_one_minus(one_minus_cos_max)};
}

ConeSample uniform_cone_robust(Vec2 e, f32 sin2_max, Vec3 axis) {
    const f32 sin2_clean = clean_sin2_max(sin2_max);
    const f32 one_minus_cos_max = one_minus_cos_from_sin2(sin2_clean);
    const Vec3 axis_unit = unit_axis_or_z(axis);
    if (!(one_minus_cos_max > 0.0f)) {
        return ConeSample{axis_unit, std::numeric_limits<f32>::infinity()};
    }

    const f32 ex = clean_unit(e.x);
    const f32 ey = clean_unit(e.y);
    const f32 cos_theta = std::clamp(1.0f - one_minus_cos_max * ey, -1.0f, 1.0f);
    // The factored sine again: `1 - cos_theta` is `one_minus_cos_max * e.y`
    // exactly as formed, never a difference of rounded cosines.
    const f32 sin_theta =
        std::sqrt(std::max(0.0f, one_minus_cos_max * ey * (1.0f + cos_theta)));

    const f32 phi = 2.0f * kPi * ex;
    const Vec2 local_xy{sin_theta * std::cos(phi), sin_theta * std::sin(phi)};
    Vec3 u{};
    Vec3 v{};
    cone_frame(axis_unit, u, v);
    return ConeSample{orient_cone_point(axis_unit, u, v, local_xy, cos_theta),
                      cone_pdf_from_one_minus(one_minus_cos_max)};
}

ConeSample uniform_cone_concentric_robust(Vec2 e, f32 sin2_max, Vec3 axis) {
    const f32 sin2_clean = clean_sin2_max(sin2_max);
    const f32 one_minus_cos_max = one_minus_cos_from_sin2(sin2_clean);
    const Vec3 axis_unit = unit_axis_or_z(axis);
    if (!(one_minus_cos_max > 0.0f)) {
        return ConeSample{axis_unit, std::numeric_limits<f32>::infinity()};
    }

    // The concentric split does the work: its circle point is the azimuth
    // and its ring coordinate the polar angle -- no angle is formed at
    // all. The polar coordinate is the ring coordinate squared times
    // `1 - cos_max`: the disc is equal-area, so radius squared is uniform
    // on [0, 1], and this makes the cosine uniform on
    // [cos_max, 1] exactly. (Scaling the radius itself by the rim sine
    // would leave the density proportional to the cosine -- uniform only
    // in the narrow-cone limit.) The sine then follows in factored form,
    // which keeps a narrow cone's spread where the cosine rounds to one.
    const ConcentricCircle circle = concentric_circle(e);
    const f32 one_minus_cos_theta = circle.radius * circle.radius * one_minus_cos_max;
    const f32 cos_theta = std::clamp(1.0f - one_minus_cos_theta, -1.0f, 1.0f);
    const f32 sin_theta =
        std::sqrt(std::max(0.0f, one_minus_cos_theta * (1.0f + cos_theta)));
    const Vec2 local_xy = circle.around * sin_theta;
    Vec3 u{};
    Vec3 v{};
    cone_frame(axis_unit, u, v);
    return ConeSample{orient_cone_point(axis_unit, u, v, local_xy, cos_theta),
                      cone_pdf_from_one_minus(one_minus_cos_max)};
}

} // namespace whale::globe
