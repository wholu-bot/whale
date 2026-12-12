#pragma once

// Globe: equal-area maps between the square and the round shapes.
//
// A square grid is what storage looks like -- texels, cache cells, stratified
// taps -- and a disc or a sphere is what the samples are for. The maps here
// connect the two without bunching: every patch of the square of a given area
// covers the same area of disc, or the same solid angle of sphere, as every
// other patch of that area. A uniform forest of square cells therefore lands
// as a uniform forest of directions, a uniform radiance-cache lattice covers
// its sphere evenly, and a Monte Carlo average over directions taken on a
// square lattice needs no per-sample weight correction.
//
// Two maps, plus cone samplers built beside them, are provided.
//
//   * Square to disc, in two pieces. `concentric_circle` reads a square
//     sample as a point of the centred square [-1, 1]^2 and returns the point
//     on the unit circle in the same direction together with the radius of
//     the concentric square ring the sample sits on: the ring coordinate
//     `max(|x|, |y|)` becomes the radius, and the angle inside each octant is
//     rescaled so the ring's corners land at the diagonals. Concentric square
//     rings becoming concentric circles is what makes the map area-preserving
//     -- the area between two rings is the same fraction of the square and of
//     the disc. `concentric_disk` is the product: the uniform point of the
//     unit disc, with density 1/pi over the disc.
//
//   * Square to sphere and back. `square_to_sphere` reads a square sample as
//     a point of the centred square [-1, 1]^2 and writes it in ring
//     coordinates: the diamond coordinate `|x| + |y|` selects the latitude
//     ring. Rings inside the inscribed diamond (`|x| + |y| < 1`) climb to the
//     north pole at the centre of the square; rings outside it descend the
//     other hemisphere, and the four corners of the square all land on the
//     south pole. The angle inside each octant is rescaled like the disc
//     map's, by the ratio of the coordinates' magnitudes. Each square patch
//     covers a solid angle of `4*pi` times its area fraction of the square,
//     so a uniform square sample is a uniform direction with density
//     1/(4*pi) over the sphere. `sphere_to_square` is the inverse: the
//     latitude ring comes from `sqrt(1 - |z|)`, the angle fraction from a
//     polynomial approximation of `atan` (below), the southern hemisphere is
//     unfolded by swapping and complementing, and the quadrant signs are
//     restored from the direction's own sign bits.
//
//   * Square sample to cone. `uniform_cone` reads `e` as azimuth and a
//     uniform cosine height inside a cone around an axis; its robust
//     sibling takes the cone width as sin^2 of the half-angle instead of
//     its cosine, so a very narrow cone keeps its solid angle when the
//     cosine itself would round to one. `uniform_cone_concentric_robust`
//     reads `e` through the concentric disc split above, so neighbouring
//     square samples land on neighbouring cone directions. Each returns
//     the direction together with its density, `1 / (2*pi*(1 - cos_max))`.
//
// This is a different map from the cylindrical cosine coordinates elsewhere
// in the renderer (`glint_cosine_sample_inverse`, which sends a direction to
// `(phi / 2*pi, cos^2(theta))` for reading a cosine-weighted hemisphere out
// of a probe). That map separates azimuth from height and folds the two
// hemispheres onto one another (`cos^2`); it is the right read-back for a
// cosine lobe, not a parametrisation of the sphere by a square lattice. The
// maps here keep the square's own coordinates: texel adjacency in the square
// is adjacency on the disc or sphere, the poles sit at the square's centre
// and corners, and no azimuth wraps. The maps themselves do not orient their
// results -- the disc lies in the xy-plane and the sphere's pole is +z; the
// cone samplers are the exception, building a local frame around the given
// axis so a cone sample lands in world directions directly.
//
// Conventions. Square samples are pairs in the unit square; a component
// outside it clamps to the edge, and a non-finite component reads as zero.
// For the disc the clamp stops one step short of one (the largest float
// below 1), so the radius stays strictly below 1: the far corner of the
// square lands just inside the circle, on the diagonal. Directions given to
// `sphere_to_square` are normalised inside -- any positive scale reads the
// same -- and a zero or all-non-finite direction reads as the square centre,
// which is the north pole. Cone axes are normalised the same way, with a
// zero or all-non-finite axis reading as +z, the maps' pole.
//
// Accuracy, measured in the tests against independent oracles (exact `atan`
// in double, equal-solid-angle latitude/azimuth cells, equal-area disc
// sectors): the inverse's angle fraction is a sixth-degree polynomial
// approximating `atan(x) * 2/pi` on [0, 1] whose largest error is about
// 4.1e-6, and that term dominates the round trips -- square to sphere and
// back agrees to a few times 1e-6 over the square, pulling away only near
// the south pole, where `sqrt(1 - |z|)` cancels in single precision for
// points hugging a corner. The forward maps themselves return unit vectors
// to float rounding. The cone samplers are measured the same way (solid
// angles against a double oracle, including a cone of half-angle 1e-3
// where the direct cosine form has already lost percent-level accuracy
// and the sin^2 form has not; a probe put the direct form's solid-angle
// error at 100% for half-angle 1e-4 and the robust form's at about 1e-8
// there). The measured bounds the tests pin are looser than those
// numbers, not equal to them.

#include "whale/core/Config.h"
#include "whale/math/Vec.h"

namespace whale::globe {

// The density of a uniform square sample read through `concentric_disk`:
// one over the area of the unit disc.
inline constexpr f32 k_disk_pdf = static_cast<f32>(1.0 / 3.14159265358979323846);

// The density of a uniform square sample read through `square_to_sphere`:
// one over the solid angle of the whole sphere.
inline constexpr f32 k_sphere_pdf = static_cast<f32>(1.0 / (4.0 * 3.14159265358979323846));

// One concentric square sample, split: `around` is the point on the unit
// circle in the sample's direction, `radius` is the concentric square ring
// the sample sits on, in [0, 1). The uniform disc point is their product.
struct ConcentricCircle {
    Vec2 around{};
    f32 radius = 0.0f;
};

// The concentric split of a square sample `e` in the unit square: the
// centred square coordinate `2*e - (1 - eps)` (the one-step-short-of-one
// shift keeps the radius below 1), its ring coordinate as the radius, and
// the circle point at the rescaled angle with the sample's quadrant signs
// grafted onto the angle's cosines. At the exact centre the sample reads as
// a tiny positive diagonal, so the circle point is the 45-degree point and
// the disc product is a point next to the origin rather than at it.
[[nodiscard]] ConcentricCircle concentric_circle(Vec2 e);

// The uniform point of the unit disc for a square sample `e`: the circle
// point scaled by its radius. Quadrant-preserving -- the sign of each disc
// coordinate is the sign of the corresponding centred square coordinate,
// axes excepted -- with E[r^2] = 1/2 over a uniform sample.
[[nodiscard]] Vec2 concentric_disk(Vec2 e);

// The unit direction for a square sample `uv`: the centred square's diamond
// coordinate selects the latitude ring (centre and corners are the poles,
// the inscribed diamond is the equator), the angle fraction inside the
// octant sets the azimuth, and the quadrant signs of the centred square
// restore the signs of the horizontal components. A zero centred coordinate
// reads as a zero direction component, so the signed zeros at the corners
// are what let `sphere_to_square` recover the corner a direction came from.
[[nodiscard]] Vec3 square_to_sphere(Vec2 uv);

// The square sample for a direction: the latitude ring `sqrt(1 - |z|)` and
// the octant angle fraction (a polynomial approximation of
// `atan(min/max) * 2/pi`, mirrored across the octant diagonal) place the
// point in the centred square, the southern hemisphere is unfolded by
// swapping and complementing, and the direction's sign bits restore the
// quadrants. The north pole reads as the square centre; the south pole
// reads as the (1, 1) corner for a plainly signed direction.
[[nodiscard]] Vec2 sphere_to_square(Vec3 direction);

// One cone sample: a unit `direction` inside the cone and the density it
// was drawn from, uniform over the cone's solid angle. The density is the
// reciprocal of the cone's solid angle, so direction and pdf always agree:
// `pdf * cone_solid_angle_*` is one, except at the degenerate zero-width
// cone where the solid angle is zero and the pdf is infinite (see below).
struct ConeSample {
    Vec3 direction{};
    f32 pdf = 0.0f;
};

// The solid angle of a cone whose rim cosine is `cos_max`, clamped to
// [-1, 1] (a non-finite `cos_max` reads as zero): `2*pi*(1 - cos_max)`.
// `cos_max = 1` is the zero-width cone (solid angle zero) and
// `cos_max <= -1` is the whole sphere (solid angle `4*pi`).
[[nodiscard]] f32 cone_solid_angle_cos(f32 cos_max);

// The solid angle of a cone whose rim sine squared is `sin2_max`, clamped
// to [0, 1] (a non-finite `sin2_max` reads as zero). The rim cosine is not
// formed on its own: `1 - cos_max` comes from `sin2_max` directly, by a
// series `sin2_max * (0.5 + 0.125 * sin2_max)` below `sin2_max = 0.01` and
// by `1 - sqrt(1 - sin2_max)` above it, so the result stays accurate for
// cones far too narrow for their cosine to be told from one. This
// parameterisation only reaches a hemisphere: `sin2_max = 1` is the
// hemisphere (solid angle `2*pi`), and a cone wider than that -- rim
// cosine negative -- must use `cone_solid_angle_cos` instead, because
// sin^2 alone does not remember the sign of its cosine.
[[nodiscard]] f32 cone_solid_angle_sin2(f32 sin2_max);

// A direction uniform in solid angle inside the cone of rim cosine
// `cos_max` around `axis`, drawn from the square sample `e`: the azimuth
// is `2*pi*e.x`, the rim-to-axis cosine interpolates with `e.y` (`e.y = 0`
// is the rim, `e.y = 1` the axis), and the density is
// `1 / (2*pi*(1 - cos_max))`. `cos_max` clamps to [-1, 1], so
// `cos_max <= -1` samples the whole sphere and `cos_max = 1` returns the
// axis exactly, with an infinite pdf for its zero solid angle.
//
// When to use which cone helper: `scatter::cone_vector` consumes draws
// from a `DeterministicRng`, takes a half-angle, and returns only a
// direction -- use it for throwaway scatter where no weight is needed.
// These functions take the caller's own sample `e` (stratified, Sobol or
// otherwise placed), return the pdf a Monte Carlo estimator needs, and
// orient the result around `axis` themselves. `uniform_cone` is the
// direct form; prefer `uniform_cone_robust` when the cone is narrow and
// its width is known as sin^2, where `cos_max` has already rounded.
[[nodiscard]] ConeSample uniform_cone(Vec2 e, f32 cos_max, Vec3 axis);

// The robust sibling of `uniform_cone`: the cone width is given as
// `sin2_max` (clamped to [0, 1]) and converted through
// `cone_solid_angle_sin2`'s series, never through a cosine that may have
// rounded to one. The azimuth is `2*pi*e.x` and the cosine height runs
// axis-to-rim with `e.y` (`e.y = 0` is the axis, `e.y = 1` the rim -- the
// opposite sense to `uniform_cone`; both are uniform because a uniform
// `e.y` and its complement are the same distribution). Only a hemisphere
// or narrower is reachable, as in
// `cone_solid_angle_sin2`. `sin2_max = 0` returns the axis exactly with
// an infinite pdf. The sine of the polar angle is formed as
// `sqrt((1 - cos)(1 + cos))` rather than `sqrt(1 - cos^2)`, so a narrow
// cone's directions keep their spread instead of collapsing onto the
// axis where the cosine rounds to one.
[[nodiscard]] ConeSample uniform_cone_robust(Vec2 e, f32 sin2_max, Vec3 axis);

// The concentric robust cone: `e` is read through `concentric_circle`, its
// circle point gives the azimuth and its ring coordinate the polar angle
// through `1 - cos(theta) = radius^2 * (1 - cos_max)` -- radius squared,
// not radius times the rim sine, because the disc is equal-area, so
// radius squared is the uniform coordinate and this makes the cosine
// (hence the solid angle) uniform at any width, not only for narrow
// cones. Square neighbours stay cone neighbours and the centre of the
// square is the axis. Uniform in solid angle with the same density and
// the same hemisphere limit as
// `uniform_cone_robust`; use it when samples arrive on a square lattice
// (stratified or texel-placed) and adjacency matters more than separating
// azimuth from polar angle. `sin2_max` clamps to [0, 1]; zero returns the
// axis exactly with an infinite pdf.
[[nodiscard]] ConeSample uniform_cone_concentric_robust(Vec2 e, f32 sin2_max, Vec3 axis);

} // namespace whale::globe
