#include "whale/lamp/Lamp.h"

#include <algorithm>
#include <cmath>

namespace whale::lamp {
namespace {

constexpr f32 kPi = 3.14159265358979323846f;
constexpr f32 kTwoPi = 2.0f * kPi;

// Below this solid angle the solid-angle parameterisation of a rectangle loses
// its grip on the numbers, and a plain area sample is both cheaper and better
// behaved.
constexpr f32 kMinSolidAngleForSphereSampling = 1.0e-3f;

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 clamp_cosine(f32 value) { return std::clamp(finite_or_zero(value), -1.0f, 1.0f); }

f32 clamp01(f32 value) { return std::clamp(finite_or_zero(value), 0.0f, 1.0f); }

f32 safe_rsqrt(f32 value) {
    if (!std::isfinite(value) || !(value > 0.0f)) {
        return 0.0f;
    }
    return 1.0f / std::sqrt(value);
}

// A unit vector, or the zero vector when there is no direction to speak of.
// A zero-length direction is a bug in the caller, and returning zero keeps it
// from turning into a NaN three steps downstream.
Vec3 safe_normalize(const Vec3& value) {
    const f32 squared = whale::length_squared(value);
    if (!std::isfinite(squared) || !(squared > 1.0e-16f)) {
        return Vec3::zero();
    }
    return value * (1.0f / std::sqrt(squared));
}

// A point on a quadrilateral, by bilinear interpolation of its corners.
//
// The unit square is laid out so that (0,0) is the first corner, (1,0) the
// second, (1,1) the third and (0,1) the fourth -- the same winding the rest
// of the module uses.
Vec3 bilinear_point(const Vec3 corners[4], f32 u, f32 v) {
    const f32 one_minus_u = 1.0f - u;
    const f32 one_minus_v = 1.0f - v;
    return corners[0] * (one_minus_u * one_minus_v) + corners[1] * (u * one_minus_v) +
           corners[2] * (u * v) + corners[3] * (one_minus_u * v);
}

// The cosine-weighted irradiance of a quadrilateral, by quadrature over its
// area. The quadrilateral is not required to be a rectangle or to be planar;
// the transformed shapes in the cosine path are neither.
//
// The source is a surface of unit radiance, and the receiver sees it through
// two cosines: the one at the emitting surface, which says how much of the
// source's own hemisphere the receiver is in, and the one at the receiver,
// which says how much of the receiver's hemisphere the source is in. Both
// belong in the integral. Dropping the first one measures the source as if
// every piece of it radiated into the full sphere, and the error grows with
// the source's angle -- which is exactly where an area light is hardest to
// get right.
//
// `corners` must be wound so that the cross product of the two edge
// directions points along the direction the source emits.
f32 corners_irradiance(const Vec3 corners[4], Vec3 normal, u32 samples) {
    const Vec3 n = safe_normalize(normal);
    if (whale::length_squared(n) <= 0.0f) {
        return 0.0f;
    }
    const u32 steps = std::max(1u, samples);
    const f32 cell_u = 1.0f / static_cast<f32>(steps);
    const f32 cell_v = 1.0f / static_cast<f32>(steps);

    f64 total = 0.0;
    for (u32 j = 0; j < steps; ++j) {
        const f32 v_center = (static_cast<f32>(j) + 0.5f) * cell_v;
        for (u32 i = 0; i < steps; ++i) {
            const f32 u_center = (static_cast<f32>(i) + 0.5f) * cell_u;
            const Vec3 point = bilinear_point(corners, u_center, v_center);
            const f32 squared = whale::length_squared(point);
            if (!(squared > 1.0e-12f)) {
                continue;
            }
            const f32 inverse_distance = 1.0f / std::sqrt(squared);

            // The cell's own surface. A warped quadrilateral has a different
            // normal and a different area in every cell, so neither can be
            // taken from the shape as a whole.
            const Vec3 along_u = (corners[1] - corners[0]) * (1.0f - v_center) +
                                 (corners[2] - corners[3]) * v_center;
            const Vec3 along_v = (corners[3] - corners[0]) * (1.0f - u_center) +
                                 (corners[2] - corners[1]) * u_center;
            const Vec3 area_vector = cross(along_u, along_v);
            const f32 span = whale::length(area_vector);
            if (!(span > 1.0e-12f)) {
                continue;
            }
            const Vec3 cell_normal = area_vector * (1.0f / span);
            const f32 cell_area = span * cell_u * cell_v;

            // The emitting side: the cosine between the cell's normal and the
            // direction back to the receiver, which is at the origin.
            const f32 emission = whale::dot(cell_normal, point * -inverse_distance);
            if (emission <= 0.0f) {
                continue;
            }
            const f32 cosine = whale::dot(n, point * inverse_distance);
            if (cosine <= 0.0f) {
                continue;
            }
            total += static_cast<f64>(emission) * static_cast<f64>(cosine) *
                     static_cast<f64>(cell_area) * static_cast<f64>(inverse_distance) *
                     static_cast<f64>(inverse_distance);
        }
    }
    return static_cast<f32>(total);
}

// The solid angle of a spherical triangle, by the formula that stays accurate
// when the triangle is small.
//
// The obvious construction -- the angle at each corner, summed -- is a
// difference of nearly equal numbers when the source is far away, and the
// solid angle of a distant source is exactly the thing a renderer needs most.
// This form takes the triangle's determinant and its three edge lengths
// instead, and neither loses its significant digits when the triangle
// shrinks.
f32 spherical_triangle_solid_angle(const Vec3& a, const Vec3& b, const Vec3& c) {
    const f64 numerator = static_cast<f64>(whale::dot(a, cross(b, c)));
    const f64 denominator = 1.0 + static_cast<f64>(whale::dot(a, b)) +
                            static_cast<f64>(whale::dot(b, c)) + static_cast<f64>(whale::dot(c, a));
    return static_cast<f32>(2.0 * std::atan2(numerator, denominator));
}

// The arcsine used by the spherical-rectangle parameterisation.
//
// The plain arcsine loses too much accuracy near one, and a rectangle far
// enough away to be nearly a point is exactly the case where the solid angle
// is computed from differences of nearly equal numbers. This form reduces the
// argument to the first half and fits the remainder with a polynomial, which
// keeps the last bits where they are needed.
f32 spherical_arc_sine(f32 value) {
    constexpr f32 kHalfPi = kPi * 0.5f;
    const f32 magnitude = std::fabs(finite_or_zero(value));
    const bool inner = magnitude < 0.5f;
    const f32 reduced = inner ? magnitude * magnitude : 0.5f - 0.5f * magnitude;
    f32 argument = inner ? magnitude : std::sqrt(reduced);

    f32 fit = 0.100323f;
    fit = fit * reduced + 0.163288f;
    fit = (fit * reduced + 1.00011f) * argument;
    const f32 result = inner ? fit : kHalfPi - 2.0f * fit;
    return std::copysign(result, finite_or_zero(value));
}

// The GGX normal distribution at a half vector.
f32 distribution_ggx(f32 no_h, f32 alpha) {
    const f32 alpha_squared = alpha * alpha;
    const f32 denominator = no_h * no_h * (alpha_squared - 1.0f) + 1.0f;
    return alpha_squared / (kPi * denominator * denominator);
}

// Smith's shadowing-masking term for one direction.
f32 smith_g1(f32 no_x, f32 alpha) {
    if (!(no_x > 0.0f)) {
        return 0.0f;
    }
    const f32 alpha_squared = alpha * alpha;
    return (2.0f * no_x) /
           (no_x + std::sqrt(no_x * no_x * (1.0f - alpha_squared) + alpha_squared));
}

} // namespace

// ---------------------------------------------------------------------------------------------
// Mat3
// ---------------------------------------------------------------------------------------------

Vec3 Mat3::apply(const Vec3& value) const {
    return row_x * value.x + row_y * value.y + row_z * value.z;
}

Mat3 Mat3::operator*(const Mat3& other) const {
    return Mat3{other.row_x * row_x.x + other.row_y * row_x.y + other.row_z * row_x.z,
                other.row_x * row_y.x + other.row_y * row_y.y + other.row_z * row_y.z,
                other.row_x * row_z.x + other.row_y * row_z.y + other.row_z * row_z.z};
}

Mat3 Mat3::transposed() const {
    return Mat3{Vec3{row_x.x, row_y.x, row_z.x}, Vec3{row_x.y, row_y.y, row_z.y},
                Vec3{row_x.z, row_y.z, row_z.z}};
}

f32 Mat3::determinant() const {
    return row_x.x * (row_y.y * row_z.z - row_y.z * row_z.y) -
           row_x.y * (row_y.x * row_z.z - row_y.z * row_z.x) +
           row_x.z * (row_y.x * row_z.y - row_y.y * row_z.x);
}

// ---------------------------------------------------------------------------------------------
// Source shapes
// ---------------------------------------------------------------------------------------------

Vec3 Panel::corner(u32 index) const {
    // The winding is (-u,-v), (+u,-v), (+u,+v), (-u,+v): consecutive corners
    // turn the same way, so the cross product of consecutive corner
    // directions points along the normal.
    const f32 sign_u = (index == 1u || index == 2u) ? 1.0f : -1.0f;
    const f32 sign_v = (index >= 2u) ? 1.0f : -1.0f;
    return origin + axis_u * (sign_u * half_extent.x) + axis_v * (sign_v * half_extent.y);
}

f32 Panel::area() const { return 4.0f * std::fabs(half_extent.x) * std::fabs(half_extent.y); }

f32 Tube::length() const { return whale::length(end - start); }

f32 Tube::area() const {
    const f32 r = std::fabs(finite_or_zero(radius));
    return 2.0f * kPi * r * length() + 4.0f * kPi * r * r;
}

// ---------------------------------------------------------------------------------------------
// Closed forms
// ---------------------------------------------------------------------------------------------

Vec3 panel_vector_irradiance(const Panel& panel) {
    Vec3 directions[4];
    for (u32 i = 0; i < 4; ++i) {
        directions[i] = safe_normalize(panel.corner(i));
    }

    Vec3 sum{};
    for (u32 i = 0; i < 4; ++i) {
        const Vec3& first = directions[i];
        const Vec3& second = directions[(i + 1u) & 3u];
        const Vec3 edge = cross(first, second);
        const f32 sine = whale::length(edge);
        if (!(sine > 1.0e-8f)) {
            // A degenerate edge: the two corners lie in the same direction, so
            // the edge subtends no angle and contributes nothing.
            continue;
        }
        const f32 angle = std::acos(clamp_cosine(whale::dot(first, second)));
        // The angle, times the edge's own unit normal.
        sum += edge * (angle / sine);
    }
    Vec3 result = sum * 0.5f;
    // The winding decides which way the vector points: towards the source or
    // away from it. A shading path wants the direction *towards* the source,
    // so the sign is fixed here and the source's own facing is left to the
    // one-sided test in the irradiance.
    if (whale::dot(result, panel.origin) < 0.0f) {
        result = result * -1.0f;
    }
    return result;
}

f32 panel_solid_angle(const Panel& panel) {
    Vec3 directions[4];
    for (u32 i = 0; i < 4; ++i) {
        directions[i] = safe_normalize(panel.corner(i));
        if (whale::length_squared(directions[i]) <= 0.0f) {
            return 0.0f;
        }
    }

    // The source's corners project to a spherical quadrilateral, and its solid
    // angle is the area of that quadrilateral. Splitting it into two
    // triangles and summing their areas keeps the arithmetic well behaved for
    // a source far away, where the quadrilateral is tiny.
    const f32 first = spherical_triangle_solid_angle(directions[0], directions[1], directions[2]);
    const f32 second = spherical_triangle_solid_angle(directions[0], directions[2], directions[3]);
    const f32 solid_angle = std::fabs(first + second);
    if (!std::isfinite(solid_angle)) {
        return 0.0f;
    }
    return std::clamp(solid_angle, 0.0f, kTwoPi);
}

f32 horizon_cos_wrap(f32 no_l, f32 sin_alpha_sq) {
    const f32 sine = std::sqrt(std::max(0.0f, finite_or_zero(sin_alpha_sq)));
    if (!(sine > 1.0e-6f)) {
        return finite_or_zero(no_l);
    }
    f32 result = finite_or_zero(no_l);
    if (result < sine) {
        // The source straddles the receiver's horizon: the part of it above
        // the horizon still lights the receiver, so the cosine cannot simply
        // be clipped to zero.
        result = std::max(result, -sine);
        const f32 shifted = sine + result;
        result = (shifted * shifted) / (4.0f * sine);
    }
    return result;
}

// ---------------------------------------------------------------------------------------------
// Exact integrals
// ---------------------------------------------------------------------------------------------

f32 panel_irradiance(const Panel& panel, Vec3 normal, u32 samples) {
    const Vec3 n = safe_normalize(normal);
    if (whale::length_squared(n) <= 0.0f) {
        return 0.0f;
    }
    // The source emits along its own normal; a source turned away from the
    // receiver contributes nothing at all.
    const Vec3 panel_normal = safe_normalize(panel.axis_n());
    if (whale::dot(panel_normal, -panel.origin) <= 0.0f) {
        return 0.0f;
    }
    const Vec3 corners[4] = {panel.corner(0), panel.corner(1), panel.corner(2), panel.corner(3)};
    return corners_irradiance(corners, n, samples);
}

f32 tube_irradiance(const Tube& tube, Vec3 normal, u32 samples) {
    const Vec3 n = safe_normalize(normal);
    if (whale::length_squared(n) <= 0.0f) {
        return 0.0f;
    }
    const Vec3 segment = tube.end - tube.start;
    const f32 segment_length = whale::length(segment);
    const f32 radius = std::fabs(finite_or_zero(tube.radius));
    if (!(radius > 0.0f)) {
        return 0.0f;
    }

    // A tube of zero length is a sphere: the two caps tile it whichever way
    // the axis points, and the cylinder has no length to contribute.
    const Vec3 axis =
        segment_length > 0.0f ? segment * (1.0f / segment_length) : Vec3{1.0f, 0.0f, 0.0f};
    // Two vectors spanning the plane around the segment.
    const Vec3 helper = std::fabs(axis.z) < 0.9f ? Vec3{0.0f, 0.0f, 1.0f} : Vec3{1.0f, 0.0f, 0.0f};
    const Vec3 around_u = safe_normalize(cross(axis, helper));
    const Vec3 around_v = cross(axis, around_u);

    const u32 steps = std::max(2u, samples);
    const f32 step = kTwoPi / static_cast<f32>(steps);

    f32 total = 0.0f;

    // The cylinder: the surface element is radius times arc times length.
    const f32 cylinder_cell = radius * step * (segment_length / static_cast<f32>(steps));
    for (u32 j = 0; j < steps; ++j) {
        const f32 along = static_cast<f32>(j) + 0.5f;
        const Vec3 base = tube.start + axis * (along * segment_length / static_cast<f32>(steps));
        for (u32 i = 0; i < steps; ++i) {
            const f32 angle = (static_cast<f32>(i) + 0.5f) * step;
            const Vec3 radial = around_u * std::cos(angle) + around_v * std::sin(angle);
            const Vec3 point = base + radial * radius;
            const f32 squared = whale::length_squared(point);
            if (!(squared > 1.0e-12f)) {
                continue;
            }
            const f32 inverse_distance = 1.0f / std::sqrt(squared);
            // The cylinder radiates outwards, so only the side that faces the
            // receiver can be seen at all.
            const f32 emission = whale::dot(radial, point * -inverse_distance);
            if (emission <= 0.0f) {
                continue;
            }
            const f32 cosine = whale::dot(n, point * inverse_distance);
            if (cosine <= 0.0f) {
                continue;
            }
            total += emission * cosine * cylinder_cell * inverse_distance * inverse_distance;
        }
    }

    // The two caps: half-spheres at each end of the segment.
    const f32 cap_step = (kPi * 0.5f) / static_cast<f32>(steps);
    for (u32 end = 0; end < 2; ++end) {
        const Vec3 centre = (end == 0) ? tube.start : tube.end;
        const f32 pole_sign = (end == 0) ? -1.0f : 1.0f;
        for (u32 j = 0; j < steps; ++j) {
            const f32 polar = (static_cast<f32>(j) + 0.5f) * cap_step;
            const f32 ring = radius * std::sin(polar);
            const f32 height = pole_sign * radius * std::cos(polar);
            // The sphere's surface element is r² sinθ dθ dφ: the ring carries
            // one factor of the radius, the element needs the second.
            const f32 cap_cell = ring * radius * step * cap_step;
            for (u32 i = 0; i < steps; ++i) {
                const f32 angle = (static_cast<f32>(i) + 0.5f) * step;
                const Vec3 radial = around_u * std::cos(angle) + around_v * std::sin(angle);
                const Vec3 point = centre + axis * height + radial * ring;
                const f32 squared = whale::length_squared(point);
                if (!(squared > 1.0e-12f)) {
                    continue;
                }
                const f32 inverse_distance = 1.0f / std::sqrt(squared);
                // The cap's normal: out along the segment at the pole, and
                // out along the radius at the rim.
                const Vec3 cell_normal = axis * (pole_sign * std::cos(polar)) +
                                         radial * std::sin(polar);
                const f32 emission = whale::dot(cell_normal, point * -inverse_distance);
                if (emission <= 0.0f) {
                    continue;
                }
                const f32 cosine = whale::dot(n, point * inverse_distance);
                if (cosine <= 0.0f) {
                    continue;
                }
                total += emission * cosine * cap_cell * inverse_distance * inverse_distance;
            }
        }
    }

    return total;
}

Vec3 panel_ggx_response(const Panel& panel, Vec3 normal, Vec3 view, f32 roughness, Vec3 f0,
                         u32 samples) {
    const Vec3 n = safe_normalize(normal);
    const Vec3 v = safe_normalize(view);
    if (whale::length_squared(n) <= 0.0f || whale::length_squared(v) <= 0.0f) {
        return Vec3::zero();
    }
    const Vec3 panel_normal = safe_normalize(panel.axis_n());
    if (whale::dot(panel_normal, -panel.origin) <= 0.0f) {
        return Vec3::zero();
    }
    const f32 no_v = whale::dot(n, v);
    if (!(no_v > 1.0e-4f)) {
        // At a grazing view the specular response of a microfacet surface is
        // unbounded; the convention everywhere is to treat it as zero rather
        // than to return a number no filter can hold.
        return Vec3::zero();
    }
    const f32 perceptual = clamp01(roughness);
    const f32 alpha = std::max(1.0e-3f, perceptual * perceptual);
    const f32 g1_view = smith_g1(no_v, alpha);

    const u32 steps = std::max(1u, samples);
    const Vec3 edge_u = (panel.corner(1) - panel.corner(0)) * 0.5f;
    const Vec3 edge_v = (panel.corner(3) - panel.corner(0)) * 0.5f;
    const f32 cell_u = 2.0f / static_cast<f32>(steps);
    const f32 cell_v = 2.0f / static_cast<f32>(steps);
    const f32 cell_area = whale::length(cross(edge_u, edge_v)) * cell_u * cell_v;

    Vec3 total{};
    for (u32 j = 0; j < steps; ++j) {
        const f32 v_coord = -1.0f + (static_cast<f32>(j) + 0.5f) * cell_v;
        for (u32 i = 0; i < steps; ++i) {
            const f32 u_coord = -1.0f + (static_cast<f32>(i) + 0.5f) * cell_u;
            const Vec3 point = panel.corner(0) + edge_u * (u_coord + 1.0f) + edge_v * (v_coord + 1.0f);
            const f32 squared = whale::length_squared(point);
            if (!(squared > 1.0e-12f)) {
                continue;
            }
            const f32 inverse_distance = 1.0f / std::sqrt(squared);
            const Vec3 l = point * inverse_distance;
            const f32 no_l = whale::dot(n, l);
            if (no_l <= 0.0f) {
                continue;
            }
            const Vec3 half = safe_normalize(v + l);
            const f32 no_h = whale::dot(n, half);
            const f32 vo_h = whale::dot(v, half);
            if (no_h <= 0.0f || vo_h <= 0.0f) {
                continue;
            }
            const f32 distribution = distribution_ggx(no_h, alpha);
            const f32 geometry = g1_view * smith_g1(no_l, alpha);
            // The BRDF divided by the cosine leaves a factor that cancels the
            // cosine in the integral, so only the mirror term remains.
            const f32 mirror = distribution * geometry / (4.0f * no_v);
            const f32 m = std::pow(std::clamp(1.0f - vo_h, 0.0f, 1.0f), 5.0f);
            const Vec3 fresnel = f0 * (1.0f - m) + Vec3::one() * m;
            // The source radiates into its own hemisphere, so the cosine at
            // the emitting surface weighs the patch as well.
            const f32 emission = whale::dot(panel_normal, l * -1.0f);
            if (emission <= 0.0f) {
                continue;
            }
            const f32 weight =
                mirror * emission * cell_area * inverse_distance * inverse_distance;
            total += fresnel * weight;
        }
    }
    return total;
}

// ---------------------------------------------------------------------------------------------
// The fast approximation
// ---------------------------------------------------------------------------------------------

f32 panel_sphere_irradiance(const Panel& panel, Vec3 normal) {
    const Vec3 n = safe_normalize(normal);
    if (whale::length_squared(n) <= 0.0f) {
        return 0.0f;
    }
    const Vec3 irradiance = panel_vector_irradiance(panel);
    const f32 magnitude = whale::length(irradiance);
    if (!(magnitude > 1.0e-8f)) {
        return 0.0f;
    }
    const Vec3 direction = irradiance * (1.0f / magnitude);
    // The source is treated as a sphere of the same angular size: its solid
    // angle is the length of the vector irradiance, and the sine of its
    // angular radius follows from that.
    const f32 sin_alpha_sq = magnitude / kPi;
    const f32 no_l = horizon_cos_wrap(whale::dot(n, direction), sin_alpha_sq);
    return magnitude * no_l;
}

// ---------------------------------------------------------------------------------------------
// Sampling
// ---------------------------------------------------------------------------------------------

SphericalPanel spherical_panel(const Panel& panel) {
    SphericalPanel sphere;
    const Vec3 panel_normal = safe_normalize(panel.axis_n());
    const Vec3 axis_u = safe_normalize(panel.axis_u);
    const Vec3 axis_v = safe_normalize(panel.axis_v);
    if (whale::length_squared(panel_normal) <= 0.0f || whale::length_squared(axis_u) <= 0.0f ||
        whale::length_squared(axis_v) <= 0.0f) {
        return sphere;
    }
    // The receiver has to be in front of the source, and the source's frame is
    // turned around so that its z axis points away from the receiver.
    if (whale::dot(panel_normal, -panel.origin) <= 0.0f) {
        return sphere;
    }

    const Vec3 local{whale::dot(axis_u, panel.origin), whale::dot(axis_v, panel.origin),
                     whale::dot(panel_normal, panel.origin)};

    sphere.axis_u = axis_u;
    sphere.axis_v = axis_v;
    sphere.axis_n = local.z > 0.0f ? panel_normal * -1.0f : panel_normal;

    sphere.x0 = local.x - std::fabs(panel.half_extent.x);
    sphere.x1 = local.x + std::fabs(panel.half_extent.x);
    sphere.y0 = local.y - std::fabs(panel.half_extent.y);
    sphere.y1 = local.y + std::fabs(panel.half_extent.y);
    sphere.z0 = -std::fabs(local.z);

    const f32 z0_squared = local.z * local.z;
    const f32 n0z = -sphere.y0 * safe_rsqrt(z0_squared + sphere.y0 * sphere.y0);
    const f32 n1z = sphere.x1 * safe_rsqrt(z0_squared + sphere.x1 * sphere.x1);
    const f32 n2z = sphere.y1 * safe_rsqrt(z0_squared + sphere.y1 * sphere.y1);
    const f32 n3z = -sphere.x0 * safe_rsqrt(z0_squared + sphere.x0 * sphere.x0);

    const f32 first = spherical_arc_sine(n0z * n1z) + spherical_arc_sine(n1z * n2z);
    const f32 second = spherical_arc_sine(n2z * n3z) + spherical_arc_sine(n3z * n0z);

    sphere.b0 = n0z;
    sphere.b1 = n2z;
    sphere.k = second;
    sphere.solid_angle = first + second;
    if (!std::isfinite(sphere.solid_angle) || sphere.solid_angle < 0.0f) {
        sphere.solid_angle = 0.0f;
    }
    return sphere;
}

PanelSample sample_panel(Vec2 e, const SphericalPanel& sphere) {
    PanelSample result;
    const f32 u = clamp01(e.x);
    const f32 v = clamp01(e.y);

    f32 x = sphere.x0;
    f32 y = sphere.y0;
    if (sphere.solid_angle > kMinSolidAngleForSphereSampling) {
        // The spherical rectangle is sampled by its own solid angle: the first
        // coordinate walks around the rectangle's boundary and the second
        // walks down its width.
        const f32 angle = u * sphere.solid_angle - sphere.k;
        const f32 sine = std::sin(angle);
        if (std::fabs(sine) > 1.0e-6f) {
            const f32 ratio = (std::cos(angle) * sphere.b0 + sphere.b1) / sine;
            f32 cosine = safe_rsqrt(ratio * ratio + sphere.b0 * sphere.b0);
            if (ratio < 0.0f) {
                cosine = -cosine;
            }
            cosine = std::clamp(cosine, -1.0f, 1.0f);
            x = -(cosine * sphere.z0) * safe_rsqrt(std::max(1.0e-12f, 1.0f - cosine * cosine));
            x = std::clamp(x, sphere.x0, sphere.x1);
        }
        const f32 distance_squared = x * x + sphere.z0 * sphere.z0;
        const f32 h0 = sphere.y0 * safe_rsqrt(distance_squared + sphere.y0 * sphere.y0);
        const f32 h1 = sphere.y1 * safe_rsqrt(distance_squared + sphere.y1 * sphere.y1);
        const f32 blended = h0 + v * (h1 - h0);
        const f32 remainder = 1.0f - blended * blended;
        if (remainder > 0.0f) {
            y = blended * distance_squared *
                safe_rsqrt(std::max(1.0e-12f, remainder * distance_squared));
        } else {
            y = sphere.y1;
        }
    } else {
        // Too small for the solid-angle form: a plain area sample is both
        // stable and accurate enough.
        x = sphere.x0 + u * (sphere.x1 - sphere.x0);
        y = sphere.y0 + v * (sphere.y1 - sphere.y0);
    }

    const Vec3 point = sphere.axis_u * x + sphere.axis_v * y + sphere.axis_n * sphere.z0;
    const f32 squared = whale::length_squared(point);
    const f32 inverse_distance = safe_rsqrt(squared);
    result.direction = point * inverse_distance;
    result.distance = squared * inverse_distance;
    result.uv = Vec2{(x - sphere.x0) / std::max(1.0e-12f, sphere.x1 - sphere.x0),
                     (y - sphere.y0) / std::max(1.0e-12f, sphere.y1 - sphere.y0)};

    if (sphere.solid_angle > kMinSolidAngleForSphereSampling) {
        result.inv_pdf = sphere.solid_angle;
    } else {
        const f32 area = (sphere.y1 - sphere.y0) * (sphere.x1 - sphere.x0);
        const f32 no_l = std::fabs(whale::dot(result.direction, sphere.axis_n));
        result.inv_pdf = area * no_l / std::max(1.0e-12f, squared);
    }
    return result;
}

// ---------------------------------------------------------------------------------------------
// Transformed cosines
// ---------------------------------------------------------------------------------------------

CosineTransform cosine_transform(const f32 matrix[4], const f32 amplitude[4], Vec3 f0, Vec3 f90) {
    CosineTransform transform;
    const f32 x = finite_or_zero(matrix[0]);
    const f32 y = finite_or_zero(matrix[1]);
    const f32 z = finite_or_zero(matrix[2]);
    const f32 w = finite_or_zero(matrix[3]);

    transform.matrix = Mat3{Vec3{x, 0.0f, y}, Vec3{0.0f, 1.0f, 0.0f}, Vec3{z, 0.0f, w}};

    const f32 determinant = x * w - y * z;
    if (std::isfinite(determinant) && std::fabs(determinant) > 1.0e-8f) {
        const f32 inverse_determinant = 1.0f / determinant;
        transform.inverse = Mat3{Vec3{w * inverse_determinant, 0.0f, -y * inverse_determinant},
                                 Vec3{0.0f, 1.0f, 0.0f},
                                 Vec3{-z * inverse_determinant, 0.0f, x * inverse_determinant}};
    } else {
        // A singular transform has no inverse. The identity is the least
        // surprising stand-in: it leaves the geometry alone and lets the
        // amplitude carry the answer.
        transform.inverse = Mat3{};
    }

    const f32 amp_normal = finite_or_zero(amplitude[0]);
    const f32 amp_grazing = finite_or_zero(amplitude[1]);
    transform.scale = f0 * amp_normal + f90 * amp_grazing;
    return transform;
}

Vec3 panel_cosine_integral(const CosineTransform& transform, Vec3 normal, Vec3 view,
                            const Panel& panel, u32 samples) {
    const Vec3 n = safe_normalize(normal);
    const Vec3 v = safe_normalize(view);
    if (whale::length_squared(n) <= 0.0f || whale::length_squared(v) <= 0.0f) {
        return Vec3::zero();
    }
    const Vec3 panel_normal = safe_normalize(panel.axis_n());
    if (whale::dot(panel_normal, -panel.origin) <= 0.0f) {
        return Vec3::zero();
    }
    // The tangent frame: one axis along the view's projection onto the
    // surface, one across it, and the normal.
    Vec3 tangent = safe_normalize(v - n * whale::dot(n, v));
    if (whale::length_squared(tangent) <= 0.0f) {
        // The view is along the normal, so the view does not pick a tangent
        // direction. Any orthonormal frame around the normal is as good as
        // another, and the identity transform does not care which is chosen.
        const Vec3 helper = std::fabs(n.z) < 0.9f ? Vec3{0.0f, 0.0f, 1.0f} : Vec3{1.0f, 0.0f, 0.0f};
        tangent = safe_normalize(cross(helper, n));
    }
    const Vec3 bitangent = cross(n, tangent);

    // The source in the tangent frame, which is the frame the transform is
    // defined in.
    Vec3 corners[4];
    for (u32 i = 0; i < 4; ++i) {
        const Vec3 point = panel.corner(i);
        corners[i] = Vec3{whale::dot(tangent, point), whale::dot(bitangent, point),
                          whale::dot(n, point)};
    }

    // The transform maps the canonical frame onto the tangent frame, so the
    // source is pushed back through its inverse to reach the frame the lobe
    // is actually defined in.
    const f32 determinant = transform.matrix.determinant();
    for (u32 i = 0; i < 4; ++i) {
        corners[i] = transform.inverse.apply(corners[i]);
    }
    if (determinant < 0.0f) {
        // The transform turned the source inside out, so the winding has to be
        // reversed: the emitting side has to stay the emitting side.
        const Vec3 swapped = corners[1];
        corners[1] = corners[3];
        corners[3] = swapped;
    }

    // The canonical frame's normal is the surface normal.
    const f32 irradiance = corners_irradiance(corners, Vec3{0.0f, 0.0f, 1.0f}, samples);
    // Pushing a solid angle through a transform multiplies it by the
    // determinant, and the lobe itself is scaled by the same factor, so the
    // two leave a square behind.
    const f32 jacobian = determinant * determinant;
    return transform.scale * (irradiance * jacobian);
}

// ---------------------------------------------------------------------------------------------
// Barn doors
// ---------------------------------------------------------------------------------------------

Panel panel_behind_barn_doors(const Panel& panel, f32 barn_cos_angle, f32 barn_length) {
    Panel result = panel;
    const f32 cos_theta = clamp_cosine(barn_cos_angle);
    // Below this cosine the doors are treated as fully open and there is
    // nothing to hide. The transition is a step, not a fade: just above the
    // threshold the doors already cover almost the whole face.
    if (!(cos_theta > 0.035f)) {
        return result;
    }
    const f32 sin_theta = std::sqrt(std::max(0.0f, 1.0f - cos_theta * cos_theta));
    const f32 length = std::max(0.0f, finite_or_zero(barn_length));

    const Vec3 axis_u = safe_normalize(panel.axis_u);
    const Vec3 axis_v = safe_normalize(panel.axis_v);
    const Vec3 panel_normal = safe_normalize(panel.axis_n());
    if (whale::length_squared(axis_u) <= 0.0f || whale::length_squared(axis_v) <= 0.0f ||
        whale::length_squared(panel_normal) <= 0.0f) {
        return result;
    }

    // The receiver's position in the source's own frame: the source's centre
    // is at `origin`, so the receiver is the other way along.
    const Vec3 to_receiver = panel.origin * -1.0f;
    const f32 depth = whale::dot(to_receiver, panel_normal);
    const f32 lateral_x = whale::dot(to_receiver, axis_u);
    const f32 lateral_y = whale::dot(to_receiver, axis_v);

    const f32 extent_x = std::fabs(panel.half_extent.x);
    const f32 extent_y = std::fabs(panel.half_extent.y);

    // A door is hinged at the source's edge and reaches inwards over its face
    // and forwards away from it. Its inner edge is the edge of the shadow it
    // casts, and where that edge lands on the face is what the receiver can
    // still see.
    const f32 door_depth = cos_theta * length;
    const f32 reach = sin_theta * length;

    // The visible interval along one axis, given the door on its positive side
    // and the door on its negative side.
    auto visible_interval = [&](f32 lateral, f32 extent, f32& low, f32& high) {
        if (!(depth > door_depth + 1.0e-6f)) {
            // The receiver is level with the doors or behind them: they hide
            // the whole of that side.
            low = extent;
            high = -extent;
            return;
        }
        // The positive door: hinged at +extent, reaching inwards to
        // `extent - reach` and forwards to `door_depth`.
        const f32 positive_projection =
            lateral + ((extent - reach) - lateral) * depth / (depth - door_depth);
        high = std::min(high, positive_projection);
        // The negative door: hinged at -extent, reaching inwards to
        // `-extent + reach`.
        const f32 negative_projection =
            lateral + ((-extent + reach) - lateral) * depth / (depth - door_depth);
        low = std::max(low, negative_projection);
    };

    f32 low_x = -extent_x;
    f32 high_x = extent_x;
    visible_interval(lateral_x, extent_x, low_x, high_x);
    f32 low_y = -extent_y;
    f32 high_y = extent_y;
    visible_interval(lateral_y, extent_y, low_y, high_y);

    // The visible face is the rectangle the doors leave open.
    low_x = std::clamp(low_x, -extent_x, extent_x);
    high_x = std::clamp(high_x, -extent_x, extent_x);
    low_y = std::clamp(low_y, -extent_y, extent_y);
    high_y = std::clamp(high_y, -extent_y, extent_y);
    const f32 width = std::max(0.0f, high_x - low_x);
    const f32 height = std::max(0.0f, high_y - low_y);

    const f32 centre_x = 0.5f * (low_x + high_x);
    const f32 centre_y = 0.5f * (low_y + high_y);
    result.half_extent = Vec2{0.5f * width, 0.5f * height};
    result.origin = panel.origin + axis_u * centre_x + axis_v * centre_y;
    return result;
}

} // namespace whale::lamp
