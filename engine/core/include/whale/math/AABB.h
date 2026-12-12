#pragma once

#include <bit>
#include <limits>

#include "whale/math/Mat4.h"
#include "whale/math/Vec.h"
#include "whale/core/Config.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <optional>
#include <span>
#include <utility>
#include <vector>

namespace whale {

// --- Conservative one-ULP outward bounds expansion -------------------------------------------------
// ExpandBounds.
// here. The default is left
// byte-for-byte unchanged; expansion is strictly opt-in via from_center_extents_rounded.
//
// The rule is pure bit math on f32: step the magnitude one representable value away from zero so the
// bound can never shrink, clamp near-zero/subnormal magnitudes to a small normal (a flush-to-zero
// pipeline would otherwise collapse the bound to zero), and pass non-finite inputs through untouched.
namespace detail {

inline constexpr u32 kAabbMagnitudeMask = 0x7fffffffu;
inline constexpr u32 kAabbSignShift = 31u;
inline constexpr u32 kAabbFtZThreshold = 0x00800000u; // smallest normal f32 magnitude
inline constexpr u32 kAabbNonFiniteMask = 0x7f800000u; // infinity / NaN exponent field
inline constexpr u32 kAabbMinFtZBits = 0x80800001u;    // outward min for any |x| <= threshold
inline constexpr u32 kAabbMaxFtZBits = 0x00800001u;    // outward max for any |x| <= threshold

} // namespace detail

// Expand a MINIMUM bound outward (toward -infinity) by exactly one representable f32 step.
[[nodiscard]] inline f32 expand_min_one_ulp(f32 value) noexcept {
    const u32 bits = std::bit_cast<u32>(value);
    const u32 magnitude = bits & detail::kAabbMagnitudeMask;
    if (magnitude >= detail::kAabbNonFiniteMask) {
        return value; // +/-inf or NaN: preserve bit-for-bit
    }
    if (magnitude <= detail::kAabbFtZThreshold) {
        return std::bit_cast<f32>(detail::kAabbMinFtZBits);
    }
    const u32 sign = bits >> detail::kAabbSignShift;
    const u32 shifted = magnitude + 2u * sign - 1u; // away from zero
    return std::bit_cast<f32>((sign << detail::kAabbSignShift) | shifted);
}

// Expand a MAXIMUM bound outward (toward +infinity) by exactly one representable f32 step.
[[nodiscard]] inline f32 expand_max_one_ulp(f32 value) noexcept {
    const u32 bits = std::bit_cast<u32>(value);
    const u32 magnitude = bits & detail::kAabbMagnitudeMask;
    if (magnitude >= detail::kAabbNonFiniteMask) {
        return value; // +/-inf or NaN: preserve bit-for-bit
    }
    if (magnitude <= detail::kAabbFtZThreshold) {
        return std::bit_cast<f32>(detail::kAabbMaxFtZBits);
    }
    const u32 sign = bits >> detail::kAabbSignShift;
    const u32 shifted = magnitude + 1u - 2u * sign; // away from zero
    return std::bit_cast<f32>((sign << detail::kAabbSignShift) | shifted);
}

struct AABB {
    Vec3 min{std::numeric_limits<f32>::max(),
             std::numeric_limits<f32>::max(),
             std::numeric_limits<f32>::max()};
    Vec3 max{std::numeric_limits<f32>::lowest(),
             std::numeric_limits<f32>::lowest(),
             std::numeric_limits<f32>::lowest()};

    [[nodiscard]] static AABB from_min_max(const Vec3& min_value, const Vec3& max_value) {
        return {min_value, max_value};
    }

    [[nodiscard]] static AABB from_center_extents(const Vec3& center, const Vec3& extents) {
        return {center - extents, center + extents};
    }

    // Opt-in conservative sibling of from_center_extents: compute the bounds the usual way, then
    // step every min/max outward by one ULP so rounding in the center-extents arithmetic cannot
    // let geometry fall outside its box. ExpandBounds.
    [[nodiscard]] static AABB from_center_extents_rounded(const Vec3& center, const Vec3& extents) {
        AABB result = from_center_extents(center, extents);
        result.min.x = expand_min_one_ulp(result.min.x);
        result.min.y = expand_min_one_ulp(result.min.y);
        result.min.z = expand_min_one_ulp(result.min.z);
        result.max.x = expand_max_one_ulp(result.max.x);
        result.max.y = expand_max_one_ulp(result.max.y);
        result.max.z = expand_max_one_ulp(result.max.z);
        return result;
    }

    [[nodiscard]] Vec3 center() const { return (min + max) * 0.5f; }
    [[nodiscard]] Vec3 extents() const { return (max - min) * 0.5f; }
    [[nodiscard]] Vec3 size() const { return max - min; }
    [[nodiscard]] bool is_valid() const { return min.x <= max.x && min.y <= max.y && min.z <= max.z; }

    void expand(const Vec3& point) {
        min.x = min_value(min.x, point.x);
        min.y = min_value(min.y, point.y);
        min.z = min_value(min.z, point.z);
        max.x = max_value(max.x, point.x);
        max.y = max_value(max.y, point.y);
        max.z = max_value(max.z, point.z);
    }

    void expand(const AABB& other) {
        expand(other.min);
        expand(other.max);
    }

    [[nodiscard]] bool contains(const Vec3& point) const {
        return point.x >= min.x && point.x <= max.x && point.y >= min.y && point.y <= max.y &&
               point.z >= min.z && point.z <= max.z;
    }

    [[nodiscard]] bool intersects(const AABB& other) const {
        return min.x <= other.max.x && max.x >= other.min.x && min.y <= other.max.y &&
               max.y >= other.min.y && min.z <= other.max.z && max.z >= other.min.z;
    }

    // Transforms all eight corners and rebuilds the bounds. Conservative, not exact.
    [[nodiscard]] AABB transformed(const Mat4& matrix) const {
        static constexpr Vec3 kCorners[8] = {
            {0.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {1.0f, 1.0f, 0.0f},
            {0.0f, 0.0f, 1.0f}, {1.0f, 0.0f, 1.0f}, {0.0f, 1.0f, 1.0f}, {1.0f, 1.0f, 1.0f},
        };

        AABB result;
        for (const Vec3& unit_corner : kCorners) {
            const Vec3 corner{unit_corner.x > 0.5f ? max.x : min.x,
                              unit_corner.y > 0.5f ? max.y : min.y,
                              unit_corner.z > 0.5f ? max.z : min.z};
            result.expand(matrix.transform_point(corner));
        }
        return result;
    }
};



} // namespace whale

#include "whale/math/Frustum.h"

namespace whale {

// ==== sphere (merged into AABB.h) ====

// Sphere: center + radius bounding volumes, in the spirit of the
// engine sphere type (IsInside / Intersects / volume / grow-to-include).
//
// Radii are sanitized to >= 0 inside every query (negative or NaN radii
// read as 0). from_points builds a bounding sphere by the growing-sphere
// method (start at the first point, expand to include each next point) —
// not the minimal enclosing sphere, but a deterministic valid bound.
// merged() gives the smallest sphere containing two spheres exactly.



namespace sphere {

struct Sphere {
    Vec3 center{};
    f32 radius = 0.0f;

    [[nodiscard]] static Sphere from_points(std::span<const Vec3> points);
    [[nodiscard]] static Sphere merged(const Sphere& a, const Sphere& b);

    [[nodiscard]] bool contains_point(const Vec3& point, f32 tolerance = 0.0f) const;
    [[nodiscard]] bool contains_sphere(const Sphere& other, f32 tolerance = 0.0f) const;
    [[nodiscard]] bool intersects(const Sphere& other, f32 tolerance = 0.0f) const;

    [[nodiscard]] f64 volume() const;
    [[nodiscard]] f64 surface_area() const;

    // Grows in place to include the point (no-op when already inside).
    Sphere& expand_to_include(const Vec3& point);
    Sphere& operator+=(const Sphere& other) { return *this = merged(*this, other); }

    // Affine image: center transformed, radius scaled by the largest
    // basis-column length.
    [[nodiscard]] Sphere transformed(const Mat4& matrix) const;

    bool operator==(const Sphere& other) const;
    bool operator!=(const Sphere& other) const { return !(*this == other); }
};

} // namespace whale::sphere


// ==== bounds3 (merged into AABB.h) ====

// Bounds3: the operations a 3D axis-aligned box needs beyond the core
// type's storage — measures, closest points, distances, overlaps,
// growth and motion — as free functions over whale::AABB.
//
// Validity follows the core box (min <= max on every axis; the default
// box is invalid). Every function is defined for invalid boxes:
// measures read 0, containment/intersection are false, closest_point
// returns the query point, and transforms pass the box through
// unchanged. Non-finite point components fall back to the box center
// (or are skipped by from_points) instead of poisoning bounds.



namespace bounds3 {

// Box fitted to the finite points in the span (invalid when none).
[[nodiscard]] AABB from_points(std::span<const Vec3> points);
// Smallest box covering both (an invalid side adopts the other).
[[nodiscard]] AABB hull(const AABB& a, const AABB& b);

[[nodiscard]] f64 volume(const AABB& box);
[[nodiscard]] f64 surface_area(const AABB& box);
[[nodiscard]] f32 diagonal_length(const AABB& box);

// Point on/in the box nearest to `point` (per-axis clamp).
[[nodiscard]] Vec3 closest_point(const AABB& box, const Vec3& point);
[[nodiscard]] f64 distance_squared_to(const AABB& box, const Vec3& point);
[[nodiscard]] f64 distance_to(const AABB& box, const Vec3& point);

// Strict interior test: points on a face do not count.
[[nodiscard]] bool contains_interior(const AABB& box, const Vec3& point);
// Inclusive: every corner of `other` inside `box` (edges count).
[[nodiscard]] bool contains_box(const AABB& box, const AABB& other);

// Closed intersection box (touching boxes overlap degenerately), or
// nullopt when disjoint or either box is invalid.
[[nodiscard]] std::optional<AABB> overlap_box(const AABB& a, const AABB& b);

// Growth. Negative amounts shrink; sides that would cross collapse to
// the center plane instead of inverting the box.
[[nodiscard]] AABB expanded_uniform(const AABB& box, f32 amount);
[[nodiscard]] AABB expanded_by(const AABB& box, const Vec3& amount);
[[nodiscard]] AABB expanded_asymmetric(const AABB& box, const Vec3& negative, const Vec3& positive);

// Translation, and recentering onto a destination point.
[[nodiscard]] AABB shifted_by(const AABB& box, const Vec3& offset);
[[nodiscard]] AABB moved_to(const AABB& box, const Vec3& destination);

// The 8 corners; index bits select max (x=1, y=2, z=4) over min.
[[nodiscard]] std::array<Vec3, 8> corners(const AABB& box);

} // namespace whale::bounds3


// ==== boxsphere (merged into AABB.h) ====

// Boxsphere: a combined bounding volume — an axis-aligned box and a
// bounding sphere that share one origin. The box gives cheap
// overlap tests; the sphere gives a cheap distance reject. The
// sphere radius never exceeds the box extent magnitude, and unions
// follow the classic recipe: hull the boxes, then clamp the sphere
// radius to the larger of the two reach-around distances (and to
// the new extent magnitude).
//
// The default value is the degenerate zero bound at the origin
// (always a valid representation). Factories sanitize: extents are
// taken absolute, radii clamp at 0, non-finite components read as 0.



namespace boxsphere {

struct BoxSphere {
    Vec3 center{};
    Vec3 box_extent{};
    f32 sphere_radius = 0.0f;

    [[nodiscard]] static BoxSphere from_center_extents_radius(Vec3 center, Vec3 box_extent,
                                                              f32 sphere_radius);
    // Sphere radius = extent magnitude (sphere encloses the box).
    [[nodiscard]] static BoxSphere from_aabb(const AABB& box);
    [[nodiscard]] static BoxSphere from_sphere(const sphere::Sphere& sphere);
    // Radius = min(box extent magnitude, sphere reach from box center).
    [[nodiscard]] static BoxSphere from_aabb_and_sphere(const AABB& box,
                                                        const sphere::Sphere& sphere);
    // Box over the finite points; radius = farthest point distance
    // from the box center. Empty/all-non-finite gives the zero bound.
    [[nodiscard]] static BoxSphere from_points(std::span<const Vec3> points);

    [[nodiscard]] AABB get_box() const;
    [[nodiscard]] sphere::Sphere get_sphere() const;

    // Smallest combined bound covering both.
    [[nodiscard]] BoxSphere merged(const BoxSphere& other) const;
    BoxSphere& operator+=(const BoxSphere& other) { return *this = merged(other); }
    BoxSphere operator+(const BoxSphere& other) const { return merged(other); }

    // Grows box extents and sphere radius by amount (clamped at 0).
    [[nodiscard]] BoxSphere expanded_by(f32 amount) const;

    // Affine image: center transformed, box extents by the abs-sum
    // rule, sphere radius by the largest basis scale clamped to the
    // new extent magnitude.
    [[nodiscard]] BoxSphere transformed(const Mat4& matrix) const;

    // Inclusive box containment / sphere containment.
    [[nodiscard]] bool contains(const Vec3& point) const;
    [[nodiscard]] bool contains_in_sphere(const Vec3& point) const;
    [[nodiscard]] f64 distance_squared_to_point(const Vec3& point) const;

    [[nodiscard]] bool is_degenerate() const;

    bool operator==(const BoxSphere& other) const {
        return center.x == other.center.x && center.y == other.center.y &&
               center.z == other.center.z && box_extent.x == other.box_extent.x &&
               box_extent.y == other.box_extent.y && box_extent.z == other.box_extent.z &&
               sphere_radius == other.sphere_radius;
    }
    bool operator!=(const BoxSphere& other) const { return !(*this == other); }
};

// Sphere-sphere and box-box overlap tests between two bounds.
[[nodiscard]] bool spheres_intersect(const BoxSphere& a, const BoxSphere& b,
                                     f32 tolerance = 0.0f);
[[nodiscard]] bool boxes_intersect(const BoxSphere& a, const BoxSphere& b);

// Incremental builder: adopts the first item, then unions the rest.
struct Builder {
    Builder& operator+=(const BoxSphere& other);
    Builder& operator+=(const AABB& box);
    Builder& operator+=(const sphere::Sphere& sphere);
    Builder& operator+=(const Vec3& point);

    [[nodiscard]] bool has_value() const { return current.has_value(); }
    // The zero bound when nothing was ever appended.
    [[nodiscard]] BoxSphere build() const;

    std::optional<BoxSphere> current;
};

} // namespace whale::boxsphere


// ==== box2d (merged into AABB.h) ====

// Box2d: closed axis-aligned boxes in 2D float space, with an explicit
// validity flag. The default box is invalid ("no extent yet"): queries
// on it are defined rather than UB — nothing is contained, nothing
// intersects, size/area read as zero, and it adopts points/boxes fed
// into it. from_min_max normalizes per component, so corners may be
// given in any order.
//
// Containment comes in two flavours mirroring common usage:
// contains(p) is inclusive (on an edge counts), contains_interior(p)
// is strict. Box intersection is closed: boxes sharing an edge or a
// corner intersect, and their overlap() is a degenerate valid box.
//
// Points with non-finite components are ignored by growth operations
// (from_points / expand_to_include / +=), never silently clamped.



namespace box2d {

struct Box2 {
    Vec2 min{};
    Vec2 max{};
    bool valid = false;

    [[nodiscard]] static Box2 from_min_max(Vec2 a, Vec2 b);
    [[nodiscard]] static Box2 from_center_extents(Vec2 center, Vec2 extents);
    [[nodiscard]] static Box2 from_points(std::span<const Vec2> points);

    [[nodiscard]] bool is_valid() const { return valid; }

    [[nodiscard]] Vec2 size() const;
    [[nodiscard]] Vec2 extents() const { return size() * 0.5f; }
    [[nodiscard]] Vec2 center() const;
    [[nodiscard]] f32 area() const;

    // Inclusive: min <= p <= max on both axes.
    [[nodiscard]] bool contains(Vec2 point) const;
    // Strict: min < p < max on both axes (edges do not count).
    [[nodiscard]] bool contains_interior(Vec2 point) const;
    // Inclusive box containment: both of the other's corners inside.
    [[nodiscard]] bool contains_box(const Box2& other) const;

    // Closed intersection: touching edges/corners count.
    [[nodiscard]] bool intersects(const Box2& other) const;
    // Intersection box, or nullopt when disjoint or either is invalid.
    [[nodiscard]] std::optional<Box2> overlap(const Box2& other) const;

    [[nodiscard]] Vec2 closest_point(Vec2 point) const;
    [[nodiscard]] f32 distance_squared_to(Vec2 point) const;

    // Grows to include the point (adopted when invalid). Non-finite
    // points are ignored.
    Box2& expand_to_include(Vec2 point);
    Box2& operator+=(Vec2 point) { return expand_to_include(point); }
    // Grows to cover the other box (adopted when this box is invalid;
    // a no-op when the other box is invalid).
    Box2& include_box(const Box2& other);
    Box2& operator+=(const Box2& other) { return include_box(other); }

    // Copy grown on every side (negative shrinks; clamps so sides do
    // not cross). An invalid box stays invalid.
    [[nodiscard]] Box2 expanded_by(f32 amount) const;
    [[nodiscard]] Box2 expanded_by(Vec2 amount) const;

    [[nodiscard]] Box2 shifted_by(Vec2 offset) const;
    // Same size, center moved to `destination` (invalid stays invalid).
    [[nodiscard]] Box2 moved_to(Vec2 destination) const;

    // Componentwise tolerance comparison; both must share validity.
    [[nodiscard]] bool near_equal(const Box2& other, f32 tolerance) const;

    bool operator==(const Box2& other) const {
        return valid == other.valid && min.x == other.min.x && min.y == other.min.y &&
               max.x == other.max.x && max.y == other.max.y;
    }
    bool operator!=(const Box2& other) const { return !(*this == other); }
};

} // namespace whale::box2d


// ==== rect (merged into AABB.h) ====

// Rect: integer rectangles in 2D, half-open [min, max) like the classic
// IntRect: min edges inclusive, max edges exclusive, so touching rects
// do not overlap and adjacent tiles share edges cleanly. Widths/heights
// are computed in i64 (a full-range rect's area fits), and clipped()
// collapses disjoint intersections to a zero-area rect at the clamped
// corner rather than an inverted one.


namespace rect {

struct IntRect {
    ivec::IVec2 min{};
    ivec::IVec2 max{};

    [[nodiscard]] static IntRect from_min_max(ivec::IVec2 min_value, ivec::IVec2 max_value) {
        return IntRect{min_value, max_value};
    }
    [[nodiscard]] static IntRect from_xyxy(i32 x0, i32 y0, i32 x1, i32 y1) {
        return IntRect{{x0, y0}, {x1, y1}};
    }
    [[nodiscard]] static IntRect from_origin_size(ivec::IVec2 origin, i32 width, i32 height) {
        return IntRect{origin, {origin.x + width, origin.y + height}};
    }

    [[nodiscard]] i64 width() const { return static_cast<i64>(max.x) - min.x; }
    [[nodiscard]] i64 height() const { return static_cast<i64>(max.y) - min.y; }
    [[nodiscard]] i64 area() const { return width() * height(); }
    [[nodiscard]] bool is_empty() const { return width() <= 0 || height() <= 0; }

    // Half-open containment: min <= p < max on both axes.
    [[nodiscard]] bool contains(ivec::IVec2 point) const {
        return point.x >= min.x && point.x < max.x && point.y >= min.y && point.y < max.y;
    }
    [[nodiscard]] bool contains_rect(const IntRect& other) const {
        return other.min.x >= min.x && other.max.x <= max.x && other.min.y >= min.y &&
               other.max.y <= max.y;
    }
    // Strict overlap: coincident borders do not overlap.
    [[nodiscard]] bool overlaps(const IntRect& other) const {
        return other.min.x < max.x && other.max.x > min.x && other.min.y < max.y &&
               other.max.y > min.y;
    }

    // Intersection clipped to zero area when disjoint (never inverted).
    [[nodiscard]] IntRect clipped(const IntRect& other) const;
    // Smallest rect covering both.
    [[nodiscard]] IntRect hull(const IntRect& other) const;

    // Grows (or shrinks, for negative amounts) every side by `amount`.
    [[nodiscard]] IntRect inflated(i32 amount) const {
        return IntRect{{min.x - amount, min.y - amount}, {max.x + amount, max.y + amount}};
    }
    void inflate(i32 amount) { *this = inflated(amount); }

    [[nodiscard]] ivec::IVec2 center() const;
    [[nodiscard]] ivec::IVec2 extents() const;

    bool operator==(const IntRect& other) const {
        return min == other.min && max == other.max;
    }
    bool operator!=(const IntRect& other) const { return !(*this == other); }
};

} // namespace whale::rect


// ==== plane (merged into AABB.h) ====

// Plane: building and transforming whale::Plane values.
//
// whale::Plane lives in Frustum.h, which includes this header, so the two
// cannot include each other. We are already inside namespace whale here, so the
// forward declaration is a bare one: opening a second namespace block would
// create whale::whale.

struct Plane;

// whale::Plane (from Frustum.h) stores a unit normal and a distance with
// the sign convention signed_distance(p) = dot(n, p) + distance, i.e.
// the plane is { p | n.p + d = 0 }. (The engine plane type this is
// modelled on stores n.p = W instead, so its W is our -distance.)
//
// This module is the construction/query layer that type never grew:
// make one from a normal+point or three points, flip it, find the
// closest point on it, and carry it through an affine transform
// (normals via the inverse-transpose, renormalized; a singular linear
// part leaves the plane unchanged).



namespace plane {

// Plane with the given (internally normalized) normal through `point`.
// A degenerate normal yields the default XY plane.
[[nodiscard]] Plane from_normal_and_point(const Vec3& normal, const Vec3& point);

// Plane through three points; nullopt when they are collinear/degenerate.
[[nodiscard]] std::optional<Plane> from_triplet(const Vec3& a, const Vec3& b, const Vec3& c);

// Point on the plane closest to `point` (plane normal assumed unit; a
// non-unit normal is normalized on the fly by this helper's caller
// contract — planes from the constructors above always are).
[[nodiscard]] Vec3 closest_point(const Plane& plane, const Vec3& point);
[[nodiscard]] f32 distance_to_point(const Plane& plane, const Vec3& point);

// Same plane, opposite facing.
[[nodiscard]] Plane flipped(const Plane& plane);

// Carries the plane through an affine transform.
[[nodiscard]] Plane transformed(const Plane& plane, const Mat4& matrix);

} // namespace whale::plane


// ==== closest (merged into AABB.h) ====

// Closest: nearest points on the primitives the engine migrates between
// (segments for capsules and bones, boxes for bounds, spheres for
// probes, triangles for meshes).
//
//  - Segment: parameter t in [0, 1] along a->b plus the point/distance.
//  - AABB: per-axis clamp (inside points return themselves).
//  - Sphere surface: radial projection; points inside project outward
//    to the surface, and the centre maps to center+(radius,0,0).
//  - Triangle: exact closest point by checking the face projection and
//    all three edges and keeping the nearest (degenerate triangles
//    degrade to their longest edge point).
//
// All inputs sanitize non-finite components to zero.


namespace closest {

struct SegmentHit {
    Vec3 point{};
    f32 t = 0.0f;        // along a->b, clamped [0, 1]
    f32 distance = 0.0f;
};

[[nodiscard]] SegmentHit closest_on_segment(const Vec3& point, const Vec3& a, const Vec3& b);
[[nodiscard]] f32 distance_to_segment(const Vec3& point, const Vec3& a, const Vec3& b);

[[nodiscard]] Vec3 closest_on_aabb(const Vec3& point, const AABB& box);
[[nodiscard]] Vec3 closest_on_sphere(const Vec3& point, const Vec3& center, f32 radius);
[[nodiscard]] Vec3 closest_on_triangle(const Vec3& point, const Vec3& a, const Vec3& b,
                                       const Vec3& c);
[[nodiscard]] f32 distance_to_triangle(const Vec3& point, const Vec3& a, const Vec3& b,
                                       const Vec3& c);

} // namespace whale::closest


// ==== capsule (merged into AABB.h) ====

// Capsule: a sphere swept along a segment — the character-controller
// primitive (two hemispheres joined by a cylinder).
//
// Stored as center + unit axis + half_length (half the cylinder section)
// + radius, mirroring the classic capsule shape layout. signed_distance
// is negative inside; closest_surface_point projects onto the skin.
// from_segment builds the canonical form from endpoints (a degenerate
// segment becomes a sphere).



namespace capsule {

struct Capsule {
    Vec3 center{};
    Vec3 axis{0.0f, 1.0f, 0.0f}; // unit axis of the cylinder section
    f32 half_length = 0.0f;
    f32 radius = 0.0f;

    [[nodiscard]] static Capsule from_segment(const Vec3& a, const Vec3& b, f32 radius);
    [[nodiscard]] static Capsule from_axis(const Vec3& center, const Vec3& axis, f32 half_length,
                                           f32 radius);

    // Cylinder-section endpoints a and b (center -/+ axis * half_length).
    [[nodiscard]] std::pair<Vec3, Vec3> segment_endpoints() const;

    // Distance to the centerline segment minus radius (negative inside).
    [[nodiscard]] f32 signed_distance(const Vec3& point) const;
    [[nodiscard]] bool contains(const Vec3& point, f32 tolerance = 0.0f) const;

    // Nearest point on the capsule surface.
    [[nodiscard]] Vec3 closest_surface_point(const Vec3& point) const;
};

} // namespace whale::capsule


// ==== convexhull (merged into AABB.h) ====

// Convexhull: Andrew's monotone-chain convex hull for 2D
// points, in the spirit of the engine's ComputeConvexHull
// (O(n log n): sort by (x, y), sweep lower and upper hulls).
//
// Semantics carried over from the engine version:
//  - Inputs of at most 3 points return every index in input
//    order (the simple-case shortcut), even if collinear or
//    duplicated.
//  - Otherwise the output starts at the lexicographically
//    smallest point and proceeds counterclockwise; collinear
//    points on hull edges are excluded (only the extreme
//    endpoints of each edge remain).
//  - Duplicate coordinates collapse to one hull vertex (the
//    surviving index is whichever the sort leaves there).
//  - compute_determinant(a, b, c) is the 2D cross product
//    (b-a) x (c-a); compare_points is lexicographic (x, then y).
//
// Own deviations, documented:
//  - The legacy gift-wrapping variant is not carried over
//    (the engine itself marks it deprecated-by-design for
//    replacement by the monotone chain).
//  - Vec3 overloads of determinant/compare are provided for
//    naming parity with the engine but operate on x/y only;
//    the primary API is Vec2.
//  - NaN coordinates are not sanitized (ordering is undefined
//    for them, same as the engine).



namespace convexhull {

// Overflow-agnostic free helpers (engine parity names).
[[nodiscard]] inline f32 compute_determinant(const Vec3& a, const Vec3& b,
                                             const Vec3& c) noexcept {
    const f32 u1 = b.x - a.x;
    const f32 v1 = b.y - a.y;
    const f32 u2 = c.x - a.x;
    const f32 v2 = c.y - a.y;
    return u1 * v2 - v1 * u2;
}

[[nodiscard]] inline f32 compute_determinant(const Vec2& a, const Vec2& b,
                                             const Vec2& c) noexcept {
    return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

// True when a is more lower-left than b (lexicographic x, y).
[[nodiscard]] inline bool compare_points(const Vec3& a, const Vec3& b) noexcept {
    if (a.x != b.x) {
        return a.x < b.x;
    }
    return a.y < b.y;
}

[[nodiscard]] inline bool compare_points(const Vec2& a, const Vec2& b) noexcept {
    if (a.x != b.x) {
        return a.x < b.x;
    }
    return a.y < b.y;
}

// Monotone-chain hull indices (see header semantics).
[[nodiscard]] inline std::vector<usize> hull_indices(std::span<const Vec2> points) {
    const usize count = points.size();
    if (count <= 3) {
        std::vector<usize> indices;
        indices.reserve(count);
        for (usize i = 0; i < count; ++i) {
            indices.push_back(i);
        }
        return indices;
    }

    std::vector<usize> sorted(count);
    for (usize i = 0; i < count; ++i) {
        sorted[i] = i;
    }
    std::sort(sorted.begin(), sorted.end(), [&points](usize a, usize b) {
        return compare_points(points[a], points[b]);
    });

    const auto is_clockwise = [](const Vec2& o, const Vec2& a, const Vec2& b) noexcept {
        // cross(a-o, b-o) <= 0: collinear or clockwise turn.
        return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x) <= 0.0f;
    };

    std::vector<usize> hull(count * 2);
    usize hull_size = 0;

    // Lower hull, left to right.
    for (usize i = 0; i < count; ++i) {
        const Vec2& point = points[sorted[i]];
        while (hull_size >= 2 &&
               is_clockwise(points[hull[hull_size - 2]], points[hull[hull_size - 1]], point)) {
            --hull_size;
        }
        hull[hull_size++] = sorted[i];
    }

    // Upper hull, right to left (stopping before the first point,
    // which the lower hull already emitted).
    const usize lower_end = hull_size + 1;
    for (usize i = count; i-- > 1;) {
        const Vec2& point = points[sorted[i - 1]];
        while (hull_size >= lower_end &&
               is_clockwise(points[hull[hull_size - 2]], points[hull[hull_size - 1]], point)) {
            --hull_size;
        }
        hull[hull_size++] = sorted[i - 1];
    }

    // The final slot repeats the first point; drop it.
    hull.resize(hull_size - 1);
    return hull;
}

// The hull points themselves, in hull order (own convenience).
[[nodiscard]] inline std::vector<Vec2> hull_points(std::span<const Vec2> points) {
    const std::vector<usize> indices = hull_indices(points);
    std::vector<Vec2> result;
    result.reserve(indices.size());
    for (const usize index : indices) {
        result.push_back(points[index]);
    }
    return result;
}

} // namespace whale::convexhull


// ==== axis (merged into AABB.h) ====

// Axis: axis enums and the two-vertex edge, merged into one
// header in the spirit of the engine's Math/Axis.h and
// Math/Edge.h -- small shared vocabulary types.
//
// Axis semantics carried over from the engine version:
//  - Axis: None / X / Y / Z.
//  - AxisList bit flags: X/Y/Z/Screen bits, composites
//    XY/XZ/YZ/XYZ/All, aliases ZRotation (= YZ) and Rotate2D
//    (= Screen), and the Left/Up/Forward direction bits with
//    their composites LU/LF/UF/LeftUpForward.
//  - from_axis_list(): X|Forward -> X, Y|Left -> Y, Z|Up -> Z,
//    anything else (including multi-axis lists) -> None.
//  - from_axis(): XYZ coordinate system maps directly;
//    LeftUpForward maps X->Forward, Y->Left, Z->Up; any other
//    coordinate system yields None.
//
// Edge semantics carried over from the engine version:
//  - Two vertices plus a mutable `count` scratch field used by
//    unique-edge builders (kept, zero-initialized here).
//  - Equality is endpoint-order-insensitive.
//
// Own deviations, documented:
//  - Scoped enum classes (the engine's are unscoped mirrors
//    for reflection).
//  - Edge default construction zero-initializes (the engine's
//    default constructor leaves members uninitialized).
//  - Additions: axis_vector(axis_index/from_index,
//    axis_component, contains(list, flag), and Edge helpers
//    length/midpoint/direction/reversed.



namespace axisedge {

enum class Axis : int {
    None = 0,
    X = 1,
    Y = 2,
    Z = 3,
};

enum class AxisList : int {
    None = 0,
    X = 1 << 0,
    Y = 1 << 1,
    Z = 1 << 2,
    Screen = 1 << 3,
    XY = X | Y,
    XZ = X | Z,
    YZ = Y | Z,
    XYZ = X | Y | Z,
    All = XYZ | Screen,
    ZRotation = YZ,
    Rotate2D = Screen,
    Left = 1 << 4,
    Up = 1 << 5,
    Forward = 1 << 6,
    LU = Left | Up,
    LF = Left | Forward,
    UF = Up | Forward,
    LeftUpForward = Left | Up | Forward,
};

[[nodiscard]] inline constexpr AxisList operator|(AxisList a, AxisList b) noexcept {
    using Int = std::underlying_type_t<AxisList>;
    return static_cast<AxisList>(static_cast<Int>(a) | static_cast<Int>(b));
}
[[nodiscard]] inline constexpr AxisList operator&(AxisList a, AxisList b) noexcept {
    using Int = std::underlying_type_t<AxisList>;
    return static_cast<AxisList>(static_cast<Int>(a) & static_cast<Int>(b));
}
[[nodiscard]] inline constexpr bool contains(AxisList list, AxisList flag) noexcept {
    using Int = std::underlying_type_t<AxisList>;
    return (static_cast<Int>(list) & static_cast<Int>(flag)) == static_cast<Int>(flag) &&
           flag != AxisList::None;
}
inline constexpr AxisList& operator|=(AxisList& a, AxisList b) noexcept {
    a = a | b;
    return a;
}

// Single-axis extraction (engine parity; multi-axis -> None).
[[nodiscard]] inline Axis from_axis_list(AxisList list) noexcept {
    switch (list) {
        case AxisList::X:
        case AxisList::Forward: return Axis::X;
        case AxisList::Y:
        case AxisList::Left: return Axis::Y;
        case AxisList::Z:
        case AxisList::Up: return Axis::Z;
        case AxisList::None:
        default: return Axis::None;
    }
}

// Axis -> AxisList under XYZ (default) or LeftUpForward systems;
// any other coordinate system yields None (engine parity).
[[nodiscard]] inline AxisList from_axis(Axis axis,
                                         AxisList coordinate_system = AxisList::XYZ) noexcept {
    if (coordinate_system == AxisList::XYZ) {
        switch (axis) {
            case Axis::X: return AxisList::X;
            case Axis::Y: return AxisList::Y;
            case Axis::Z: return AxisList::Z;
            case Axis::None:
            default: return AxisList::None;
        }
    }
    if (coordinate_system == AxisList::LeftUpForward) {
        switch (axis) {
            case Axis::X: return AxisList::Forward;
            case Axis::Y: return AxisList::Left;
            case Axis::Z: return AxisList::Up;
            case Axis::None:
            default: return AxisList::None;
        }
    }
    return AxisList::None;
}

[[nodiscard]] inline std::optional<int> axis_index(Axis axis) noexcept {
    switch (axis) {
        case Axis::X: return 0;
        case Axis::Y: return 1;
        case Axis::Z: return 2;
        case Axis::None:
        default: return std::nullopt;
    }
}

[[nodiscard]] inline Axis from_index(int index) noexcept {
    switch (index) {
        case 0: return Axis::X;
        case 1: return Axis::Y;
        case 2: return Axis::Z;
        default: return Axis::None;
    }
}

[[nodiscard]] inline Vec3 axis_vector(Axis axis) noexcept {
    switch (axis) {
        case Axis::X: return Vec3{1.0f, 0.0f, 0.0f};
        case Axis::Y: return Vec3{0.0f, 1.0f, 0.0f};
        case Axis::Z: return Vec3{0.0f, 0.0f, 1.0f};
        case Axis::None:
        default: return Vec3{0.0f, 0.0f, 0.0f};
    }
}

[[nodiscard]] inline f32 axis_component(const Vec3& value, Axis axis) noexcept {
    switch (axis) {
        case Axis::X: return value.x;
        case Axis::Y: return value.y;
        case Axis::Z: return value.z;
        case Axis::None:
        default: return 0.0f;
    }
}

// A segment between two vertices (engine FEdge shape).
struct Edge {
    Vec3 vertex[2]{};
    int count = 0; // scratch for unique-edge builders (engine parity)

    Edge() noexcept = default;
    Edge(Vec3 first, Vec3 second) noexcept : vertex{first, second} {}

    // Endpoint-order-insensitive equality (engine parity).
    [[nodiscard]] bool operator==(const Edge& other) const noexcept {
        const bool direct = vertex[0].x == other.vertex[0].x &&
                            vertex[0].y == other.vertex[0].y &&
                            vertex[0].z == other.vertex[0].z &&
                            vertex[1].x == other.vertex[1].x &&
                            vertex[1].y == other.vertex[1].y &&
                            vertex[1].z == other.vertex[1].z;
        const bool swapped = vertex[0].x == other.vertex[1].x &&
                             vertex[0].y == other.vertex[1].y &&
                             vertex[0].z == other.vertex[1].z &&
                             vertex[1].x == other.vertex[0].x &&
                             vertex[1].y == other.vertex[0].y &&
                             vertex[1].z == other.vertex[0].z;
        return direct || swapped;
    }
    [[nodiscard]] bool operator!=(const Edge& other) const noexcept { return !(*this == other); }

    [[nodiscard]] Vec3 delta() const noexcept { return vertex[1] - vertex[0]; }
    [[nodiscard]] f32 length_squared() const noexcept {
        const Vec3 d = delta();
        return d.x * d.x + d.y * d.y + d.z * d.z;
    }
    [[nodiscard]] f32 length() const noexcept { return std::sqrt(length_squared()); }
    [[nodiscard]] Vec3 midpoint() const noexcept {
        return (vertex[0] + vertex[1]) * 0.5f;
    }
    // Unit direction from vertex 0 to vertex 1; zero when the
    // endpoints coincide.
    [[nodiscard]] Vec3 direction() const noexcept {
        const Vec3 d = delta();
        const f32 len = std::sqrt(d.x * d.x + d.y * d.y + d.z * d.z);
        return len > 0.0f ? d * (1.0f / len) : Vec3{0.0f, 0.0f, 0.0f};
    }
    [[nodiscard]] Edge reversed() const noexcept { return Edge{vertex[1], vertex[0]}; }
};

} // namespace whale::axisedge


} // namespace whale
