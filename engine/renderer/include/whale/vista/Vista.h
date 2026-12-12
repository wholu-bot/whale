#pragma once

// Vista: seeing wide without bending the world.
//
// A rectilinear (pinhole) camera has one honest flaw: at a wide field of
// view the picture stretches towards the corners, so a building at the edge
// of the frame leans and swells like a funhouse mirror seen from inside. A
// fisheye fixes the stretch by bending everything, verticals included. The
// projection in this module takes the third road: it keeps vertical lines
// vertical and compresses the horizontal axis towards the edges, the way a
// person actually perceives a wide scene — the geometry of a photograph
// taken by turning one's head.
//
// The input is a ray direction written as slopes: the ray's sideways and
// vertical components per unit of forward travel, so the centre ray is
// (0, 0), a ray 45 degrees to the right is (1, 0), and a ray straight up is
// (0, 1). The output is where that ray lands on the same unit-forward plane,
// after the projection has had its way with it.
//
// Two parameters shape the result:
//
//   * `distance` (d ≥ 0) is where the projection centre sits behind the
//     eye. At d = 0 the projection is the plain rectilinear one and the
//     slopes pass through untouched. As d grows the horizontal axis is
//     squeezed: no ray, however far to the side, lands beyond
//     (d + 1)/d, so a hemisphere of view fits in a finite frame with the
//     edges compressed instead of stretched.
//
//   * `vertical` (s) blends the vertical coordinate between its rectilinear
//     value (s = 0, verticals keep their spacing) and a compressed value
//     (s = 1, verticals tighten towards the edges exactly as the horizontal
//     axis does). Any real number is accepted; values outside [0, 1]
//     extrapolate the blend.
//
// The blurbs worth remembering, because the tests lean on them:
//
//   * A vertical line in the world — every ray with the same sideways slope
//     — stays a vertical line on screen, for every parameter choice. Only
//     its horizontal position changes.
//   * The centre ray is fixed, and the projection never crosses the
//     horizontal asymptote; the closer a ray gets to the side, the harder
//     equal steps in direction are compressed on screen.
//
// Projecting is half the job; picking needs the way back. The inverse is
// available in closed form: the sideways coordinate determines the ray's
// angle through a quadratic, and the vertical coordinate then follows by
// division. A projected point outside the attainable range (past the
// asymptote) is clamped to the edge of that range rather than producing an
// infinite slope.
//
// Non-finite inputs are read as zero and a negative distance as zero, so a
// corrupt parameter degrades the view towards plain perspective instead of
// poisoning the frame.

#include "whale/core/Config.h"
#include "whale/math/Vec.h"

namespace whale::vista {

// Projects a ray direction, written as slopes against the forward axis, onto
// the Panini view plane. `distance` is the projection centre's distance
// behind the eye (0 is plain rectilinear) and `vertical` blends the vertical
// compression between none (0) and full (1).
[[nodiscard]] Vec2 panini_project(Vec2 slope, f32 distance, f32 vertical);

// The inverse of `panini_project`: recovers the ray direction's slopes from a
// point on the view plane. Points past the horizontal asymptote are clamped
// to the attainable edge.
[[nodiscard]] Vec2 panini_unproject(Vec2 projected, f32 distance, f32 vertical);

} // namespace whale::vista
