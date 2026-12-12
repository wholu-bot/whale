#pragma once

// Apex: what a camera settles on, and how fast it gets there.
//
// An automatic exposure has two jobs, and they pull against each other.
//
// The first is *where*: a measured average scene luminance has to become a scale
// applied to the image. The mapping is one division -- the luminance an 18% grey
// card would have under this lighting, so a scene that averages to it comes out at
// unity -- and then a pair of clamps, because an unclamped automatic exposure will
// happily open up forever in a black room.
//
// The second is *when*. The eye does not jump: a person walking from daylight into
// a room sees a washed-out white for a moment, and then the room. So the exposure
// does not snap to its target either, and the shape of the approach is where the
// judgement lives. Two failure modes pull in opposite directions:
//
//   * a smooth exponential approach never reaches its target, so a camera cut --
//     or a door opening -- leaves the image riding the wrong exposure for a second
//     or more;
//   * a straight linear approach reaches it exactly, but it is equally slow for a
//     one-percent nudge as for a ten-stop jump, which is what makes a hand-held
//     phone camera feel jerky.
//
// The reference resolves it in log space, where a factor of two is a stop and every
// step is the same size: take an exponential approach when the remaining distance
// is small, and a linear one when it is large. Both run in the same units, so the
// switch is a distance rather than a discontinuity in kind.
//
// Two asymmetries are deliberate and are not oversights to be smoothed away. The
// eye adapts to darkness far more slowly than it adapts to light, so the two
// directions have their own speeds; and the exponential branch carries a multiplier
// that lets it *overshoot*, because a small correction that lands past the target
// settles there quietly instead of crawling. Both are testable, and both are
// pinned.
//
// Everything here is arithmetic on scalars: the two approaches, the switch between
// them, the clamps, the compensation curve's argument, and the log-space blend that
// carries a previous exposure into the current frame.

#include "whale/core/Config.h"
#include "whale/math/Vec.h"

namespace whale::apex {

// The luminance an 18% grey card reflects. Every exposure in this module is a
// division by this, so a scene averaging it comes out at unity.
constexpr f32 kMiddleGrey = 0.18f;

// How the exposure approaches its target over time.
struct Adaptation {
    // Stops per second of change on the exponential branch.
    f32 speed_up = 1.0f;
    f32 speed_down = 1.0f;
    // The exponential branch's multiplier. One never overshoots; above one it is
    // allowed to, and settles there instead of crawling.
    f32 exponential_up_m = 1.0f;
    f32 exponential_down_m = 1.0f;
    // Stops of remaining distance below which the exponential branch is used.
    f32 start_distance = 1.0f;
    // Snaps straight to the target rather than approaching it. For manual mode and
    // camera cuts.
    f32 force_target = 0.0f;
};

// The exposure implied by a scene's average luminance, clamped to what the
// renderer will allow.
[[nodiscard]] f32 target_exposure(f32 average_luminance, f32 min_luminance, f32 max_luminance);

// The exposure value of a scene, in the stops a compensation curve is indexed by.
[[nodiscard]] f32 exposure_value(f32 average_luminance, f32 luminance_max);

// The scale an exposure is applied by: its reciprocal, floored so a fully closed
// exposure does not divide by zero.
[[nodiscard]] f32 exposure_scale(f32 exposure);

// One step of exponential approach, in whatever units current and target are in --
// which for exposure is stops.
[[nodiscard]] f32 exponential_step(f32 current, f32 target, f32 frame_time, f32 speed, f32 m);

// One step of linear approach, which reaches its target exactly and never passes
// it.
[[nodiscard]] f32 linear_step(f32 current, f32 target, f32 frame_time, f32 speed);

// The blended exposure for one frame: the hybrid approach with its asymmetric
// speeds, its overshoot, and its camera-cut escape.
[[nodiscard]] f32 adapt_exposure(f32 old_exposure, f32 target_exposure, f32 frame_time,
                                 const Adaptation& adaptation);

// Blends a previous exposure into the current frame geometrically: alpha of zero
// leaves the value alone, alpha of one divides it out entirely.
[[nodiscard]] f32 blend_exposure(f32 exposure, f32 alpha);

} // namespace whale::apex