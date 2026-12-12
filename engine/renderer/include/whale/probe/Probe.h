#pragma once

// Probe: does anything between two pixels block the light?
//
// A shadow map answers that by storing where the light reached from the light's
// point of view, which costs a render pass and a slice of memory per light. A
// screen-space probe asks the same question of the depth buffer the scene
// already drew, which costs nothing: march the ray in screen space, and at each
// step compare it against the depth already recorded there. If the ray has
// passed behind something, that something is between the two pixels.
//
// It is not free. A screen-space ray knows only what is on screen, so an
// occluder just outside the frame is invisible to it, and the ray's own pixel
// must be excluded or every ray reports a hit at itself. The march is also a
// sampling problem: a fixed step quantizes the hit distance, so the reference
// dithers the first step's offset per pixel to decorrelate the staircase
// artefacts a fixed grid would produce, and scales its acceptance band by how
// far the ray travels along the thickness axis, so a grazing ray does not punch
// through thin geometry that a steep one would clear.
//
// Everything here is graphics-independent: the march's convergence, the
// self-intersection exclusion, the off-screen masking, the acceptance band and
// the dither's decorrelation can all be pinned by tests without a device.

#include "whale/core/Config.h"
#include "whale/math/Vec.h"

#include <vector>

namespace whale::probe {

// A device-depth buffer, row-major, with values in [0, 1]. It is sampled with
// nearest-neighbour lookup because that is what the reference does: a bilinear
// fetch would let a ray slip between two texels that a nearest one reports.
struct DepthField {
    int width = 0;
    int height = 0;
    std::vector<f32> device_depth{};
};

// A screen-space ray, already projected. Both endpoints are in the same space
// the depth field is indexed by, so the caller owns the world-to-screen
// transform and this module never needs a matrix.
struct ScreenRay {
    Vec2 start_uv{0.0f, 0.0f};  // where the ray leaves the surface
    Vec2 end_uv{0.0f, 0.0f};   // where it would leave after RayLength
    f32 start_thickness = 0.0f; // 0..1 device depth at the start
    f32 end_thickness = 0.0f;   // 0..1 device depth at the end
};

struct RayHit {
    // Distance along the ray of the first blocking sample, or a negative value
    // when nothing blocked it.
    f32 distance = -1.0f;
    // Where the blocking sample was read, so a caller can shade the occluder.
    Vec2 uv{0.5f, 0.5f};
    bool on_screen = false;
    // True when the march reached the end without finding anything, which is a
    // different answer from "found something off screen".
    bool reached_end = false;
};

// Marches the ray and reports the first blocking sample.
//
// `steps` is the sample count (more converges, costs more); `dither` is the
// per-pixel offset in [0, 1) that decorrelates neighbouring rays;
// `thickness_scale` widens the acceptance band; `hair_mode` lets the ray report
// the depth it started on as a hit, which is what a hair strand casting light
// onto skin needs. `ray_length` converts the parameter t into a real distance.
[[nodiscard]] RayHit cast_screen_ray(const ScreenRay& ray, const DepthField& field, u32 steps,
                                    f32 dither, f32 thickness_scale, bool hair_mode, f32 ray_length);

// The acceptance band the march uses, so a caller can reuse the same value for
// its own passes. It scales with how far the ray travels through the thickness
// axis and with the step size, because a long thin ray must not punch through
// thin geometry.
[[nodiscard]] f32 thickness_band(const ScreenRay& ray, u32 steps, f32 thickness_scale);

// Nearest-neighbour device depth at a UV, clamped to the field. A UV outside the
// field reads the border, which is what keeps a march near the edge from
// sampling garbage.
[[nodiscard]] f32 sample_device_depth(const DepthField& field, Vec2 uv);

} // namespace whale::probe