#pragma once

// Cone: where a sphere, a ray, or a box meets a cone, exactly.
//
// A cone shows up whenever light is aimed rather than spilled: a spot
// light's reach, a shadow caster's shaft, a volumetric beam's volume. The
// questions asked of it are always intersection questions, and they come
// in three shapes:
//
//   * A sphere against the cone's volume -- does any part of the sphere
//     lie inside the cone? The centre's distance to the cone is a
//     meridian-plane problem: the cone is round, so the closest point of
//     the cone to any centre lies in the plane the centre and the axis
//     span, and there it is the distance to a wedge -- zero inside, the
//     distance to the lateral ray or to the apex outside.
//
//   * A ray against the infinite cone -- over which stretch of the ray
//     is the ray inside the cone? Inside-ness along a ray is one
//     quadratic inequality (the ray point stays within the half-angle)
//     and one linear one (the point stays on the apex's forward side),
//     so the inside stretch is read off the signs between their roots.
//
//   * A box against the cone cut off at a reach -- the cone inside the
//     sphere around its apex (the reachable part of a light with a
//     range). That piece is convex, and a box meeting it is decided by
//     the features where the two boundaries can touch: the box's
//     corners and edges, the cone's apex and axis, the rim circle where
//     the lateral surface meets the reach sphere, and the curves where
//     the lateral surface and the reach sphere cut each box face. A box
//     that only grazes a cone through the middle of a face -- no edge
//     crossed, the axis passing beside the box -- is exactly the case
//     the face curves exist for.
//
// Conventions. A cone is an apex, an axis (normalised inside -- any
// positive scale reads the same, and a zero or all-non-finite axis makes
// the cone degenerate: every query on it is empty), and the cosine of
// its half-angle, clamped into [0, 1] with a non-finite value reading as
// 0, so the widest cone is the half-space ahead of the apex and the
// narrowest is the axis ray itself. Non-finite point components read as
// 0. A radius or a reach reads negative or non-finite as 0: a sphere of
// radius 0 is a point membership test, and a curved cone of reach 0 is
// the apex alone.
//
// All three volumes are closed: touching counts as meeting. A ray that
// grazes the cone tangentially, or runs into the apex and straight out
// the other side, reports the single point of contact as its interval.
// The ray's direction need not be unit; the interval is in units of the
// direction vector, clamped to the forward ray (t >= 0), and an
// unbounded end reads as +infinity.
//
// The arithmetic is done in double inside, so the predicates carry no
// float cancellation of their own; what remains is the rounding of the
// inputs. The module tests measure the result against independent
// oracles: 120,000 random spheres against the meridian closest
// distance (no disagreement outside a 1e-4 relative boundary band),
// 600 random rays against dense along-ray classification, and 2,500
// random boxes against a 17^3 grid that certifies both directions -- a
// sampled point inside settles a meeting, and the grid's minimum
// violation minus its covering radius (the violation is 1-Lipschitz)
// settles a miss, leaving only thin slivers undecided.

#include "whale/core/Config.h"
#include "whale/math/AABB.h"
#include "whale/math/Vec.h"

namespace whale::cone {

// An infinite single-nappe cone: every point whose angle from `axis`,
// seen from `apex`, is at most the half-angle whose cosine is
// `cos_half_angle`.
struct Cone {
    Vec3 apex{};
    Vec3 axis{0.0f, 0.0f, 1.0f};
    f32 cos_half_angle = 1.0f;
};

// The stretch of the forward ray `origin + t * direction` (t >= 0) that
// lies inside a cone: `hit` is false when the ray never enters, and an
// unbounded stretch ends at +infinity in `hi`.
struct RayInterval {
    bool hit = false;
    f32 lo = 0.0f;
    f32 hi = 0.0f;
};

// Whether any point of the sphere (centre, radius) lies in the cone.
[[nodiscard]] bool sphere_intersects_cone(const Cone& cone, Vec3 center, f32 radius);

// The part of the forward ray from `origin` along `direction` that lies
// inside the infinite cone.
[[nodiscard]] RayInterval ray_cone_interval(const Cone& cone, Vec3 origin, Vec3 direction);

// Whether the box meets the cone cut off at `reach` from the apex --
// the cone inside the sphere of that radius around the apex. An invalid
// box, or a degenerate cone, meets nothing.
[[nodiscard]] bool aabb_intersects_curved_cone(const Cone& cone, f32 reach, const AABB& box);

} // namespace whale::cone
