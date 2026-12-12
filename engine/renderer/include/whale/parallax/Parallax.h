#pragma once

// Parallax: lookup vectors for shaped reflection captures, and their falloffs.
//
// A capture is stored as seen from its own centre: sampling it with a pure
// direction says where the environment lies *from the centre*, not from the
// shading point. When the shading point sits away from the centre that
// mismatch is visible -- nearby features in the capture do not shift as the
// receiver moves, because every receiver reads the same direction. The
// parallax correction fixes the read-back: the reflection ray is walked from
// the shading point to the capture's own surface, and the vector returned is
// the one from the capture centre to that hit point. Sampled with that
// vector, the capture parallaxes like a room the receiver is actually in.
//
// Three capture shapes are covered, each with its own surface:
//
//   * Box -- the ray's exit from the unit box [-1, 1]^3 in the capture's
//     local space. The local direction is the world direction pushed through
//     `world_to_local`; the local position is the shading point in the same
//     local space. The diffuse variant walks the normal instead of the
//     reflection direction, with one pinned difference below.
//   * Sphere -- the far intersection with a sphere of the given radius around
//     the capture centre, solved directly in world space. The quadratic's
//     leading coefficient is fixed at one, which assumes a unit reflection
//     direction; a non-unit ray keeps that assumption rather than the
//     general quadratic the ellipsoid uses.
//   * Ellipsoid -- the far intersection with the unit sphere in normalised
//     local space, from the general quadratic in the local direction.
//
// A ray that misses the sphere or the ellipsoid returns the reflection
// direction unchanged: no hit, no parallax, and the direction-only read-back
// the caller would have had anyway. The box has no miss case for a shading
// point inside it -- an exit always exists -- and a direction component of
// zero (a ray parallel to that pair of faces) contributes an exit parameter
// of +infinity on its axis, so that axis never limits the exit; the other
// axes decide it. A wholly zero local direction has no exit at all and
// returns the direction unchanged, as a miss would.
//
// This is a lookup-vector correction, not a direction-plus-factor one. The
// uniform-sphere probe correction elsewhere in the renderer
// (`glint_sphere_parallax`) reprojects a direction through a sphere around a
// probe and returns the reprojected direction together with a scalar
// attenuation factor, with its own guards (a positive radius, a forward hit).
// The functions here return capture vectors -- hit point relative to the
// capture centre and offset, unnormalised -- for box, sphere and ellipsoid
// shapes, carry the box/ellipsoid local-space forms and the capture
// falloffs, and apply no attenuation factor. The sphere form here also does
// not require a forward hit: its far root is used as given, and only a
// negative discriminant reads as a miss.
//
// Conventions. `box_local_pos` and `ellipsoid_local_pos` are normalised: the
// box spans [-1, 1] on each axis and the ellipsoid surface is the unit
// sphere, so a shading point inside the capture has local coordinates inside
// those bounds. `world_to_local` is the direction-only world-to-local
// transform (row-major application: `apply` dots each row with the world
// direction), and the local position must come from the same transform as
// the local direction -- see the pinned transfer below. `capture_offset` is
// subtracted together with the capture centre, so the returned vector is
// the hit point relative to `capture_position + capture_offset` (for the
// sphere, relative to the centre in local terms, which is the same point).
// The returned vector is not normalised; a cubemap-style lookup consumes
// its direction.
//
// Two behaviours are preserved as-is rather than corrected, and the tests
// pin both:
//
//   * Unrescaled parameter transfer. The box and ellipsoid exit parameters
//     are solved in local unit space and applied to the world-space ray
//     exactly as solved, with no conversion through the capture extents.
//     The transfer is exact when the local position and direction come from
//     one consistent transform -- in particular for a uniformly scaled
//     capture -- and that is the pairing callers must supply: a position
//     normalised by the extents paired with a rotation-only direction (or
//     the reverse) keeps the mismatched parameter verbatim, overshooting or
//     undershooting the world surface even for a uniform capture. The tests
//     therefore oracle the hit in local space, where it lies on the unit
//     box / unit sphere by construction, and separately pin the mismatched
//     pairing's world-space result.
//
//   * The diffuse floor. The diffuse box variant clamps its exit parameter
//     below at `k_diffuse_min_parameter` (1000) before applying it to the
//     world normal. For a shading point inside the box whose direction
//     transform is rotation-like, the raw exit is at most the corner-to-
//     corner diagonal of the unit box, 2*sqrt(3) ~= 3.46, far below the
//     floor, so the clamp always wins and the result is
//     `world_position + 1000 * normal - (capture_position + capture_offset)`,
//     independent of the box's shape and orientation: the box geometry done
//     in the direction transform does not reach the result at all. (Measured
//     over random rotations with per-axis direction scales in [0.5, 2.5] the
//     raw exit peaked at 5.142, still two orders below the floor, and the
//     result matched that closed form exactly.) The clamp only hands over
//     when a raw exit at or above 1000 is actually produced, which needs a
//     direction transform that shrinks the local direction by orders of
//     magnitude; the floor is applied to the parameter as solved either way.
//
// Falloffs. Each shape fades its contribution out across a transition zone
// at its boundary, and the box fade's measure of "how far outside" is the
// Manhattan (L1) distance to the shrunk box -- the sum of the per-axis
// excesses past the shrunk faces -- not the Euclidean distance. That is a
// deliberately different quantity from the Euclidean point-to-box distance
// the core AABB provides: the two agree on a face but differ at edges and
// corners, where the Manhattan measure is larger by up to a factor of three
// in three axes, and the falloff here keeps the Manhattan one. The box is
// shrunk by half the transition distance plus half the normal adjust on
// every axis, so the fade completes inside the influence volume; the faded
// quantity is `1 - smoothstep(0, max(0.7 * transition, 1e-4), distance)`.
// The sphere fade takes an already-normalised distance (distance over the
// influence radius, biased and saturated by the caller) and returns
// `1 - smoothstep` evaluated through `saturate(2.5*d - 1.5)`: full weight
// at `d <= 0.6`, zero at `d >= 1`, half at `d = 0.8`.
//
// Accuracy, measured in the tests against independent oracles (a slab exit
// test, generic quadratics, clamp-plus-L1 distances, all in double) over
// 20000 random geometries each: the box exit parameter matches the slab
// oracle exit to 1.9e-6 and the local hit sits on the unit-box faces to
// 1.7e-6; the sphere hit lies on the radius to 1.6e-5 with its parameter
// matching the generic quadratic to 6.4e-5 (the largest geometries, where
// the discriminant cancels in single precision); the ellipsoid local hit
// satisfies the unit-sphere equation to 2.7e-6 and its parameter matches
// the quadratic to 1.8e-6; the box falloff matches the clamp-plus-L1 oracle
// to 1.0e-7. The tolerances the tests pin are looser than those numbers, not
// equal to them.

#include "whale/core/Config.h"
#include "whale/math/Vec.h"

namespace whale::parallax {

// The floor the diffuse box variant applies to its exit parameter before
// applying it to the world normal. See the module note: inside the box this
// floor, not the box exit, decides the result.
inline constexpr f32 k_diffuse_min_parameter = 1000.0f;

// A 3x3 direction transform acting on column vectors. Row-major storage, so
// `apply` is the dot of each row with the direction: row_x is the local x
// axis the world direction is measured against, and so on.
struct Mat3 {
    Vec3 row_x{1.0f, 0.0f, 0.0f};
    Vec3 row_y{0.0f, 1.0f, 0.0f};
    Vec3 row_z{0.0f, 0.0f, 1.0f};

    [[nodiscard]] static Mat3 identity() { return Mat3{}; }

    [[nodiscard]] Vec3 apply(const Vec3& value) const;
};

// The Manhattan (L1) distance from a point to an axis-aligned box: the sum
// over axes of the excess past the near face (when below it) plus the excess
// past the far face (when above it), zero for an axis the point is inside.
// This is the distance the box falloff measures with; it is not the
// Euclidean distance to the closest point of the box, and the two differ at
// edges and corners. Inputs are assumed finite, and the box well-formed
// (mins at or below maxs) for the result to read as a distance.
[[nodiscard]] f32 manhattan_distance_to_box(const Vec3& mins, const Vec3& maxs, const Vec3& point);

// The fade of a box capture at `local_pos` (in the capture's local axes, in
// world units), given the box half-extents `extents`, the transition
// distance `transition_distance` and the normal bias `normal_adjust`. The
// box is shrunk by half the transition plus half the normal adjust, the
// Manhattan distance to the shrunk box drives a smoothstep over
// `max(0.7 * transition_distance, 1e-4)`, and the result is one minus that:
// full weight inside the shrunk box, zero a transition past it. A
// non-finite input contributes nothing (zero).
[[nodiscard]] f32 box_capture_falloff(const Vec3& local_pos, const Vec3& extents,
                                      f32 transition_distance, f32 normal_adjust);

// The fade of a uniformly scaled sphere capture at normalised distance
// `normalized_distance` (distance over the influence radius, already biased
// and saturated by the caller): full weight at or below 0.6, zero at or
// above 1, half at 0.8. A non-finite input contributes nothing (zero).
[[nodiscard]] f32 sphere_capture_falloff(f32 normalized_distance);

// The lookup vector for a box capture: `reflection` is walked from
// `world_position` to its exit from the unit box at `box_local_pos` (the
// shading point in normalised local space), with the direction measured in
// local space through `world_to_local`; the result is that hit point
// relative to `capture_position + capture_offset`. The exit parameter is
// solved in local space and applied to the world ray unrescaled -- see the
// module note. A zero or non-finite local direction returns `reflection`
// unchanged.
[[nodiscard]] Vec3 box_capture_lookup(const Vec3& reflection, const Vec3& world_position,
                                      const Vec3& capture_position, const Mat3& world_to_local,
                                      const Vec3& box_local_pos, const Vec3& capture_offset);

// The diffuse form of `box_capture_lookup`: the normal is walked instead of
// the reflection direction, and the exit parameter is floored at
// `k_diffuse_min_parameter` before it is applied, so for a shading point
// inside the box the result is
// `world_position + 1000 * normal - (capture_position + capture_offset)`
// whenever the raw exit is below the floor (see the module note). A zero or
// non-finite local direction returns `normal` unchanged.
[[nodiscard]] Vec3 box_capture_lookup_diffuse(const Vec3& normal, const Vec3& world_position,
                                              const Vec3& capture_position,
                                              const Mat3& world_to_local, const Vec3& box_local_pos,
                                              const Vec3& capture_offset);

// The lookup vector for a uniformly scaled sphere capture of the given
// `radius` around `capture_position`: the far intersection of the reflection
// ray with the sphere, relative to the capture centre and offset by
// `capture_offset`. The quadratic's leading coefficient is fixed at one, so
// `reflection` is assumed unit. A ray that misses the sphere (negative
// discriminant) returns `reflection` unchanged.
[[nodiscard]] Vec3 sphere_capture_lookup(const Vec3& reflection, const Vec3& world_position,
                                         const Vec3& capture_position, f32 radius,
                                         const Vec3& capture_offset);

// The lookup vector for an ellipsoid capture: the far intersection with the
// unit sphere at `ellipsoid_local_pos` (the shading point in normalised
// local space), with the direction measured in local space through
// `world_to_local`. The parameter is solved in local space and applied to
// the world ray unrescaled, as for the box. A ray that misses the ellipsoid
// (negative discriminant), or whose local direction vanishes, returns
// `reflection` unchanged.
[[nodiscard]] Vec3 ellipsoid_capture_lookup(const Vec3& reflection, const Vec3& world_position,
                                            const Vec3& capture_position,
                                            const Mat3& world_to_local,
                                            const Vec3& ellipsoid_local_pos,
                                            const Vec3& capture_offset);

} // namespace whale::parallax
