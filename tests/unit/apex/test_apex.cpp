#include "whale/apex/Apex.h"
#include "test_framework.h"

#include <cmath>
#include <limits>

namespace {

using namespace whale;
using namespace whale::apex;

// The two approaches' own behaviour, derived rather than observed.


Adaptation make_adaptation() {
    Adaptation adaptation;
    adaptation.speed_up = 2.0f;
    adaptation.speed_down = 0.5f;
    adaptation.exponential_up_m = 1.0f;
    adaptation.exponential_down_m = 1.0f;
    adaptation.start_distance = 1.0f;
    adaptation.force_target = 0.0f;
    return adaptation;
}

} // namespace

TEST_CASE(apex_maps_a_scene_luminance_to_an_exposure) {
    // One division and two clamps: a scene averaging the grey card's luminance
    // comes out at unity, and a renderer will not open up forever in a black room.
    CHECK_NEAR(target_exposure(0.18f, 0.0f, 10.0f), 1.0f, 1.0e-6f);
    CHECK_NEAR(target_exposure(0.36f, 0.0f, 10.0f), 2.0f, 1.0e-6f);
    CHECK_NEAR(target_exposure(0.09f, 0.0f, 10.0f), 0.5f, 1.0e-6f);
    // Below the floor and above the ceiling, the clamps hold rather than the
    // division running away.
    CHECK_NEAR(target_exposure(0.0f, 0.03f, 10.0f), 0.03f / kMiddleGrey, 1.0e-6f);
    CHECK_NEAR(target_exposure(100.0f, 0.03f, 1.8f), 1.8f / kMiddleGrey, 1.0e-6f);
    // A zero ceiling is not a division by zero: it reads as the floor.
    const f32 degenerate = target_exposure(1.0f, 0.0f, 0.0f);
    CHECK(std::isfinite(degenerate));
    CHECK(degenerate > 0.0f);
    // The exposure value is the stops a compensation curve is indexed by, measured
    // against the luminance ceiling: zero when the scene's average reaches
    // eighteen percent of that ceiling, and one stop per doubling of it.
    CHECK_NEAR(exposure_value(kMiddleGrey * 1.8f, 1.8f), 0.0f, 1.0e-6f);
    CHECK_NEAR(exposure_value(2.0f * kMiddleGrey * 1.8f, 1.8f), 1.0f, 1.0e-6f);
    CHECK_NEAR(exposure_value(0.5f * kMiddleGrey * 1.8f, 1.8f), -1.0f, 1.0e-6f);
    // And the scale it is applied by is the reciprocal, floored so a fully closed
    // exposure does not divide by zero.
    CHECK_NEAR(exposure_scale(2.0f), 0.5f, 1.0e-6f);
    CHECK_NEAR(exposure_scale(0.25f), 4.0f, 1.0e-6f);
    CHECK(std::isfinite(exposure_scale(0.0f)));
    CHECK(exposure_scale(0.0f) < 1.0e5f);
}

TEST_CASE(apex_each_approach_reaches_its_target_its_own_way) {
    // The exponential branch closes a fraction of what is left, so it approaches
    // asymptotically and never arrives; the linear branch moves a fixed distance,
    // so it arrives exactly. At a rate of one stop per second, a second closes half
    // of what is left -- which is what "a stop per second" has to mean for the
    // exponential branch to be predictable.
    const f32 from = 1.0f;
    const f32 to = 4.0f;
    const f32 rate = 1.0f;
    CHECK_NEAR(exponential_step(from, to, 1.0f, rate, 1.0f),
               from + (to - from) * (1.0f - 0.5f), 1.0e-6f);
    // Never overshoots at a multiplier of one, whatever the frame time. A frame of
    // zero is the starting point exactly, so it is compared with >= rather than >.
    CHECK_NEAR(exponential_step(from, to, 0.0f, rate, 1.0f), from, 1.0e-9f);
    for (const f32 time : {0.25f, 1.0f, 10.0f, 100.0f}) {
        const f32 value = exponential_step(from, to, time, rate, 1.0f);
        CHECK(value >= from);
        // At a hundred seconds the closed fraction rounds to one in float, and the
        // value lands exactly on the target: that is the limit of the approach
        // rather than a step past it.
        CHECK(value <= to);
        // Monotone in time: more time, further along, never past.
        const f32 slower = exponential_step(from, to, time * 0.5f, rate, 1.0f);
        CHECK(value >= slower - 1.0e-6f);
    }
    // A second of it closes half, and two seconds close three quarters: the
    // remaining distance halves each time, which is the definition.
    CHECK_NEAR(exponential_step(from, to, 2.0f, rate, 1.0f),
               from + (to - from) * 0.75f, 1.0e-6f);
    // A multiplier above one is allowed to overshoot -- a small correction that
    // lands past the target settles there quietly instead of crawling. It does so
    // exactly when the closed fraction passes half.
    const f32 overshooting = exponential_step(from, to, 2.0f, rate, 2.0f);
    CHECK(overshooting > to);
    const f32 not_yet = exponential_step(from, to, 0.5f, rate, 2.0f);
    CHECK(not_yet < to);
    CHECK_NEAR(not_yet, from + (to - from) * (1.0f - std::exp2(-0.5f)) * 2.0f, 1.0e-6f);
    // The linear branch moves a fixed distance and stops at the target.
    CHECK_NEAR(linear_step(from, to, 1.0f, 0.5f), 1.5f, 1.0e-6f);
    CHECK_NEAR(linear_step(to, from, 1.0f, 0.5f), 3.5f, 1.0e-6f);
    // A frame longer than the remaining distance lands exactly on it, not past.
    CHECK_NEAR(linear_step(from, to, 100.0f, 0.5f), to, 1.0e-6f);
    CHECK_NEAR(linear_step(to, from, 100.0f, 0.5f), from, 1.0e-6f);
    CHECK_NEAR(linear_step(from, to, 0.0f, 0.5f), from, 1.0e-6f);
}

TEST_CASE(apex_switches_branches_on_the_remaining_distance) {
    // The hybrid is the whole point: exponential for the last little bit so a
    // settled exposure creeps quietly, linear for a big jump so it arrives. Both run
    // in stops, so the switch is a distance rather than a change in kind -- and a
    // caller can ask which branch a given distance took by computing both.
    const Adaptation adaptation = make_adaptation();
    const f32 from = 1.0f;
    const f32 nearest = 2.0f; // one stop away, inside the switch
    const f32 farthest = 4.0f; // two stops away, past it
    // Below the distance: the exponential branch, which never arrives.
    const f32 small = adapt_exposure(from, nearest, 0.05f, adaptation);
    const f32 small_exponential = std::exp2(
        exponential_step(std::log2(from), std::log2(nearest), 0.05f, adaptation.speed_up,
                         adaptation.exponential_up_m));
    CHECK_NEAR(small, small_exponential, 1.0e-6f);
    CHECK(small < nearest); // still creeping
    // Above it: the linear branch, which does arrive.
    const f32 large = adapt_exposure(from, farthest, 1.0f, adaptation);
    const f32 large_linear = std::exp2(
        linear_step(std::log2(from), std::log2(farthest), 1.0f, adaptation.speed_up));
    CHECK_NEAR(large, large_linear, 1.0e-6f);
    CHECK_NEAR(large, 4.0f, 1.0e-6f); // exactly the target, one second at two stops
    // One stop of remaining distance is *not* past the switch, so a one-stop step
    // still takes the exponential branch and does not arrive.
    const f32 exactly_one_stop = adapt_exposure(1.0f, 2.0f, 1.0f, adaptation);
    CHECK(exactly_one_stop < 2.0f);
    CHECK(exactly_one_stop > 1.0f);
}

TEST_CASE(apex_adapts_at_different_speeds_each_way) {
    // The eye takes far longer to adapt to darkness than to light, so the two
    // directions have their own speeds -- and that asymmetry is the whole reason
    // the parameters exist. Over the same frame, adapting up moves twice the stops
    // of adapting down when the up speed is four times the down speed.
    Adaptation adaptation = make_adaptation();
    adaptation.speed_up = 2.0f;
    adaptation.speed_down = 0.5f;
    const f32 dark = 0.5f;
    const f32 bright = 8.0f;
    const f32 frame = 0.25f;
    const f32 opening = adapt_exposure(dark, bright, frame, adaptation);
    const f32 closing = adapt_exposure(bright, dark, frame, adaptation);
    // In stops, the opening covers four times what the closing does, because the up
    // speed is four times the down speed and both jumps are in the linear branch.
    const f32 opening_stops = std::log2(opening / dark);
    const f32 closing_stops = std::log2(closing / bright);
    CHECK(opening_stops > 0.0f);
    CHECK(closing_stops < 0.0f);
    CHECK_NEAR(opening_stops, 4.0f * -closing_stops, 1.0e-4f);
    // And a camera cut forces the target outright, because a cut is not a scene
    // change the eye should have to follow.
    Adaptation cut = adaptation;
    cut.force_target = 1.0f;
    CHECK_NEAR(adapt_exposure(dark, bright, frame, cut), bright, 1.0e-6f);
    CHECK_NEAR(adapt_exposure(bright, dark, frame, cut), dark, 1.0e-6f);
    // Halfway forced is halfway between the approach and the target.
    const f32 half = adapt_exposure(dark, bright, frame, adaptation);
    Adaptation half_forced = adaptation;
    half_forced.force_target = 0.5f;
    CHECK_NEAR(adapt_exposure(dark, bright, frame, half_forced), 0.5f * (half + bright), 1.0e-6f);
}

TEST_CASE(apex_converges_on_a_constant_target) {
    // The point of the temporal model: hold a target and the exposure settles on
    // it, monotonically, from either side. The hybrid switches to the exponential
    // branch once the remaining distance drops below the switch, so a settled
    // exposure creeps geometrically rather than arriving -- and the remaining
    // distance shrinks by a fixed fraction per frame, which is the definition and
    // so the exact thing to pin.
    const Adaptation adaptation = make_adaptation();
    const f32 speed = adaptation.speed_up;
    const f32 frame = 1.0f / 60.0f;
    const f32 shrink = std::exp2(-frame * speed); // what the exponential branch leaves
    const f32 target = 4.0f;

    f32 value = 1.0f;
    f32 previous = value;
    for (u32 i = 0; i < 240u; ++i) {
        value = adapt_exposure(value, target, frame, adaptation);
        CHECK(value > previous); // monotone approach, never a step back
        CHECK(value < target);   // and never past, at a multiplier of one
        previous = value;
    }
    // The last frames are on the exponential branch, where the remaining distance
    // shrinks by that fixed fraction.
    const f32 remaining_before = std::log2(target / previous);
    value = adapt_exposure(value, target, frame, adaptation);
    const f32 remaining_after = std::log2(target / value);
    CHECK_NEAR(remaining_after, remaining_before * shrink, 1.0e-4f);
    // And it is genuinely converging: a third of a stop still left after four
    // seconds of chasing it.
    CHECK(remaining_after < 0.35f);

    // From the other side, the same shape in the other direction.
    value = 16.0f;
    previous = value;
    for (u32 i = 0; i < 240u; ++i) {
        value = adapt_exposure(value, target, frame, adaptation);
        CHECK(value < previous);
        CHECK(value > target);
    }

    // A linear-only configuration *arrives*, because the linear branch is the one the
    // switch takes when the remaining distance is large -- so the switch has to be
    // set below any distance this test actually walks. That is the escape for a
    // camera cut or a dial that has to be exact.
    Adaptation linear = adaptation;
    linear.start_distance = 1.0e-3f; // every real distance is past the switch
    value = 1.0f;
    // The linear branch arrives in about sixty frames, and the exponential tail it
    // leaves below the switch closes geometrically -- until it reaches the
    // resolution of the log space itself, where a remaining stop this small is
    // smaller than the spacing of the float holding it. That floor is the honest
    // limit of the approach, so the assertion is on the remaining stops.
    for (u32 i = 0; i < 900u; ++i) {
        value = adapt_exposure(value, target, frame, linear);
    }
    CHECK(std::fabs(std::log2(value / target)) < 2.0e-6f);
    // A zero exposure passes through rather than becoming a NaN: a scene that reads
    // no luminance at all has nothing to adapt from.
    CHECK(adapt_exposure(0.0f, 4.0f, 0.1f, adaptation) > 0.0f);
    CHECK(std::isfinite(adapt_exposure(0.0f, 0.0f, 0.1f, adaptation)));
}

TEST_CASE(apex_blends_a_previous_exposure_geometrically) {
    // The blend that carries last frame's exposure into this one is geometric in
    // log space, not linear: alpha of zero leaves the value alone and alpha of one
    // divides it out entirely, and between the two it is a power.
    for (const f32 exposure : {0.5f, 2.0f, 8.0f}) {
        CHECK_NEAR(blend_exposure(exposure, 0.0f), 1.0f, 1.0e-6f);
        CHECK_NEAR(blend_exposure(exposure, 1.0f), 1.0f / exposure, 1.0e-5f);
        CHECK_NEAR(blend_exposure(exposure, 0.5f), std::pow(exposure, -0.5f), 1.0e-5f);
        // Every alpha moves monotonically towards one over the exposure: an
        // exposure above one is divided down, one below is multiplied up. A blend
        // that went the other way would be carrying the exposure *into* the frame.
        const f32 limit = 1.0f / exposure;
        f32 previous = blend_exposure(exposure, 0.0f);
        for (f32 alpha = 0.1f; alpha <= 1.0f; alpha += 0.1f) {
            const f32 value = blend_exposure(exposure, alpha);
            CHECK(std::fabs(value - limit) <= std::fabs(previous - limit) + 1.0e-6f);
            previous = value;
        }
    }
    // A degenerate exposure is floored, not a NaN.
    CHECK(std::isfinite(blend_exposure(0.0f, 0.5f)));
    CHECK(std::isfinite(blend_exposure(std::numeric_limits<f32>::quiet_NaN(), 0.5f)));
}

TEST_CASE(apex_is_deterministic_and_degenerate_safe) {
    // The same inputs always give the same exposure, because a target that drifted
    // between two frames would flicker.
    const Adaptation adaptation = make_adaptation();
    const f32 first = adapt_exposure(1.0f, 4.0f, 1.0f / 60.0f, adaptation);
    for (u32 i = 0; i < 4u; ++i) {
        CHECK_NEAR(adapt_exposure(1.0f, 4.0f, 1.0f / 60.0f, adaptation), first, 0.0f);
    }
    // A negative frame time is no time, not a step backwards.
    CHECK_NEAR(adapt_exposure(1.0f, 4.0f, -1.0f, adaptation), 1.0f, 1.0e-6f);
    CHECK_NEAR(exponential_step(1.0f, 4.0f, -1.0f, 2.0f, 1.0f), 1.0f, 1.0e-6f);
    CHECK_NEAR(linear_step(1.0f, 4.0f, -1.0f, 2.0f), 1.0f, 1.0e-6f);
    // A zero speed does not move, in either branch.
    Adaptation still = adaptation;
    still.speed_up = 0.0f;
    still.speed_down = 0.0f;
    CHECK_NEAR(adapt_exposure(1.0f, 4.0f, 1.0f, still), 1.0f, 1.0e-6f);
    CHECK_NEAR(adapt_exposure(4.0f, 1.0f, 1.0f, still), 4.0f, 1.0e-6f);
    // Non-finite inputs stay finite everywhere.
    CHECK(std::isfinite(adapt_exposure(std::numeric_limits<f32>::quiet_NaN(), 4.0f, 0.1f,
                                       adaptation)));
    CHECK(std::isfinite(
        adapt_exposure(1.0f, std::numeric_limits<f32>::quiet_NaN(), 0.1f, adaptation)));
    CHECK(std::isfinite(exponential_step(1.0f, 4.0f, std::numeric_limits<f32>::quiet_NaN(), 2.0f,
                                        1.0f)));
    CHECK(std::isfinite(linear_step(1.0f, 4.0f, std::numeric_limits<f32>::quiet_NaN(), 2.0f)));
    // An extreme target does not overflow the stops.
    CHECK(std::isfinite(adapt_exposure(1.0f, 1.0e30f, 1.0f, adaptation)));
}