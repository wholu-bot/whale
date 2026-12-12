#pragma once

// Optics: what a camera does to a point of light.
//
// A lens does not focus a point to a point. It focuses a *plane* to a plane,
// and everything else in the scene becomes a disc whose radius grows with how
// far that thing is from the focused plane. That disc is the circle of
// confusion, and its radius is the single number a depth-of-field pass needs.
//
// The thin-lens form is the reason a wide aperture has a finite depth of field
// rather than an infinite one. Write the lens as focused at distance f and ask
// how big an object at distance d becomes:
//
//   coc(d) = (d - f) / d * aperture
//
// Two things fall out of that shape. First, the blur **saturates**: as the
// object recedes, (d-f)/d tends to one, so a lens has a largest possible blur
// rather than one that grows without bound. Second, the sign carries which side
// of the focal plane the object is on, and a gather pass needs that sign to
// decide whether to sample in front of or behind the point.
//
// The second effect is not in the thin-lens equation at all: a real lens also
// defocuses things that are *infinitely* far away, because the aperture is
// finite. That term is modelled separately as a rate of defocus per metre,
// capped, and it only ever adds to the far-field blur.
//
// Everything here is graphics-independent: the saturation, the sign convention,
// the monotonicity and the focus-distance identity can be pinned by tests
// without a device.

#include "whale/core/Config.h"
#include "whale/math/Vec.h"

namespace whale::optics {

// One lens's defocus. All distances are metres, all radii are pixels.
struct DefocusLens {
    // The plane the lens is focused on. Zero is "focused at infinity": nothing
    // defocuses.
    f32 focus_distance = 10.0f;
    // The CoC radius at infinite distance, in pixels. This is the saturation
    // point of the thin-lens term.
    f32 aperture = 4.0f;
    // Per-metre rate of the atmospheric defocus, and the radius it saturates
    // at. Both zero disables the term, and it then reduces to the pure thin
    // lens.
    f32 depth_blur_rate = 0.0f;
    f32 depth_blur_radius = 0.0f;
};

// Signed circle-of-confusion radius in pixels: negative in front of the focused
// plane, positive behind it. The magnitude never exceeds the lens's aperture
// plus the depth blur's cap.
[[nodiscard]] f32 circle_of_confusion(const DefocusLens& lens, f32 scene_depth);

// Unsigned radius, which is what a gather kernel reads.
[[nodiscard]] f32 defocus_radius(const DefocusLens& lens, f32 scene_depth);

// 0 when the point is in focus and 1 when it is at the maximum blur, used to
// weight a gather's sharp sample against its blurred one.
[[nodiscard]] f32 defocus_blend(f32 coc_pixels, f32 max_coc_pixels);

// The fraction of a blurred disc's energy that lands *outside* its own pixel,
// given the disc's radius and the sensor's pixel pitch. It is the part a
// single-pixel gather cannot reach, so it is zero for a disc smaller than a
// pixel and rises toward one as the disc grows: a wide aperture on a fine
// sensor spills far more than a narrow one on a coarse sensor.
[[nodiscard]] f32 defocus_spill(f32 coc_radius, f32 pixel_pitch);

} // namespace whale::optics