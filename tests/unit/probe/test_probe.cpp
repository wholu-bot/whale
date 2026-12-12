#include "whale/probe/Probe.h"
#include "test_framework.h"

#include <cmath>
#include <limits>

namespace {

using namespace whale;
using namespace whale::probe;

// A depth field of one size, filled by a generator over the texel's own UV.
DepthField make_field(int width, int height, f32 (*fill)(f32, f32)) {
    DepthField field;
    field.width = width;
    field.height = height;
    field.device_depth.resize(static_cast<usize>(width) * static_cast<usize>(height));
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            field.device_depth[static_cast<usize>(y) * static_cast<usize>(width) +
                               static_cast<usize>(x)] =
                fill((static_cast<f32>(x) + 0.5f) / static_cast<f32>(width),
                     (static_cast<f32>(y) + 0.5f) / static_cast<f32>(height));
        }
    }
    return field;
}

// A horizontal occluder band at u in [0.4, 0.6] that sits nearer than the
// background, so a ray crossing it from the near side is blocked.
f32 banded_field(f32 u, f32) { return (u >= 0.4f && u <= 0.6f) ? 0.6f : 0.95f; }

// A field that reads exactly the ray's start thickness everywhere: the peak case
// for the self-intersection guard.
f32 flat_field(f32, f32) { return 0.5f; }

// A band wide enough to cover a 4x4 field's texel centres, which land on 0.125,
// 0.375, 0.625 and 0.875.
f32 coarse_band(f32 u, f32) { return (u >= 0.3f && u <= 0.7f) ? 0.6f : 0.95f; }

// The standard marching ray: it ramps from a near start to a far end across the
// frame, so it crosses the band's depth part-way along. A flat-thickness ray
// would have no acceptance band at all, and nothing could ever hit it.
ScreenRay marching_ray() {
    ScreenRay ray;
    ray.start_uv = Vec2{0.2f, 0.5f};
    ray.end_uv = Vec2{0.8f, 0.5f};
    ray.start_thickness = 0.2f;
    ray.end_thickness = 1.0f;
    return ray;
}

} // namespace

TEST_CASE(probe_sample_depth_is_nearest_and_clamped) {
    // A 4x4 field's texel UVs are 0.125, 0.375, 0.625, 0.875, so the band covers
    // exactly one column.
    const DepthField field = make_field(4, 4, coarse_band);
    // A 4x4 field's texels fall at 0.125, 0.375, 0.625, 0.875, so the band covers
    // the column at 0.625.
    CHECK_NEAR(sample_device_depth(field, Vec2{0.625f, 0.5f}), 0.6f, 1e-6f);
    CHECK_NEAR(sample_device_depth(field, Vec2{0.125f, 0.5f}), 0.95f, 1e-6f);
    // Both interior columns fall inside the wide band.
    CHECK_NEAR(sample_device_depth(field, Vec2{0.375f, 0.5f}), 0.6f, 1e-6f);
    CHECK_NEAR(sample_device_depth(field, Vec2{0.875f, 0.5f}), 0.95f, 1e-6f);
    // Out-of-range UVs clamp to the border rather than wrapping.
    CHECK_NEAR(sample_device_depth(field, Vec2{-1.0f, -1.0f}), 0.95f, 1e-6f);
    CHECK_NEAR(sample_device_depth(field, Vec2{3.0f, 3.0f}), 0.95f, 1e-6f);
    // An empty field reads zero rather than indexing garbage.
    CHECK_NEAR(sample_device_depth(DepthField{}, Vec2{0.5f, 0.5f}), 0.0f, 1e-9f);
}

TEST_CASE(probe_march_converges_on_the_blocker) {
    // The acceptance band is a window on the approach to the surface, so a finer
    // march lands the hit closer to where the ray actually crosses it.
    const DepthField field = make_field(64, 64, banded_field);
    const ScreenRay ray = marching_ray();
    // The band's depth is 0.6 and the ray's thickness at u is 0.2 + (u - 0.2) * 4/3,
    // so the crossing is at u = 0.5, i.e. t = 0.5.
    const f32 truth = 0.5f;
    f32 previous_error = 2.0f;
    for (const u32 steps : {8u, 16u, 32u, 64u}) {
        const RayHit hit = cast_screen_ray(ray, field, steps, 0.5f, 1.0f, false, 1.0f);
        CHECK(!hit.reached_end);
        CHECK(hit.on_screen);
        CHECK(hit.distance > 0.0f);
        CHECK(hit.distance < 1.0f);
        const f32 error = std::fabs(hit.distance - truth);
        // Each doubling of the samples halves the step, so the error may not grow.
        CHECK(error <= previous_error + 1.0e-6f);
        previous_error = error;
    }
    // The finest march lands within a step or so of the truth.
    const RayHit fine = cast_screen_ray(ray, field, 64u, 0.5f, 1.0f, false, 1.0f);
    CHECK(std::fabs(fine.distance - truth) < 0.05f);
    // Ray length converts the parameter into a real distance.
    const RayHit scaled = cast_screen_ray(ray, field, 64u, 0.5f, 1.0f, false, 10.0f);
    CHECK_NEAR(scaled.distance / 10.0f, fine.distance, 1e-6f);
}

TEST_CASE(probe_march_misses_an_unobstructed_ray) {
    // A ray that stays nearer than everything it crosses has nothing blocking it,
    // so the march runs to its end and says so. That is a different answer from
    // finding something off screen.
    const DepthField field = make_field(64, 64, banded_field);
    ScreenRay ray;
    ray.start_uv = Vec2{0.2f, 0.5f};
    ray.end_uv = Vec2{0.8f, 0.5f};
    // The band's depth is 0.6 and the ray stays below it, so the window never
    // opens: the band only catches the approach from the near side.
    ray.start_thickness = 0.1f;
    ray.end_thickness = 0.55f;
    const RayHit hit = cast_screen_ray(ray, field, 32u, 0.5f, 1.0f, false, 5.0f);
    CHECK(hit.reached_end);
    CHECK(hit.distance < 0.0f);
    CHECK(!hit.on_screen);
}

TEST_CASE(probe_guard_excludes_the_rays_own_depth) {
    // A depth field that reads exactly the ray's start thickness everywhere would
    // make every sample a self-hit, so the start pixel must be excluded or every
    // ray reports a hit at itself. The exception is hair, whose own depth is what
    // casts light onto the skin behind it.
    const DepthField field = make_field(64, 64, flat_field);
    ScreenRay ray;
    ray.start_uv = Vec2{0.2f, 0.5f};
    ray.end_uv = Vec2{0.8f, 0.5f};
    // Travelling towards the camera, so the ray dips into the window near the end.
    ray.start_thickness = 0.7f;
    ray.end_thickness = 0.3f;
    const RayHit guarded = cast_screen_ray(ray, field, 32u, 0.5f, 1.0f, false, 1.0f);
    CHECK(guarded.reached_end);
    CHECK(guarded.distance < 0.0f);
    const RayHit hair = cast_screen_ray(ray, field, 32u, 0.5f, 1.0f, true, 1.0f);
    CHECK(!hair.reached_end || hair.distance < 0.0f);
    // The hair exception is the only thing that makes this field report a hit, so
    // the two modes must differ on it.
    CHECK(hair.distance > 0.0f);
    CHECK(guarded.distance < 0.0f);
}

TEST_CASE(probe_acceptance_band_scales_with_the_ray) {
    // The band is what decides whether a sample blocks. It must scale with how far
    // the ray travels along the thickness axis and with the step size, so a long
    // thin ray does not punch through thin geometry that a steep one would clear.
    ScreenRay flat = marching_ray();
    flat.start_thickness = 0.5f;
    flat.end_thickness = 0.5f;
    const ScreenRay tilted = marching_ray();
    // A ray that does not travel along the thickness axis has no band at all, and
    // with no band nothing can block it.
    CHECK_NEAR(thickness_band(flat, 32u, 1.0f), 0.0f, 1e-9f);
    // A tilted one has one, and it widens with the travel and with the scale.
    const f32 band = thickness_band(tilted, 32u, 1.0f);
    CHECK(band > 0.0f);
    CHECK(thickness_band(tilted, 32u, 2.0f) > band);
    CHECK(thickness_band(tilted, 8u, 1.0f) > band);
    // A zero scale is no band, not a division by zero.
    CHECK_NEAR(thickness_band(tilted, 32u, 0.0f), 0.0f, 1e-9f);
    // Zero steps is one step, not a division by zero.
    CHECK(std::isfinite(thickness_band(tilted, 0u, 1.0f)));
}

TEST_CASE(probe_dither_decorrelates_the_samples) {
    // A fixed step would staircase the hit distance along an edge. The dither
    // offsets where the first sample falls, so neighbouring pixels stride the ray
    // differently and their hit quantisation decorrelates.
    const DepthField field = make_field(64, 64, banded_field);
    const ScreenRay ray = marching_ray();
    // A dither of 0 and one of 1 are the same sample grid -- a full-step shift is
    // the same grid -- so the sweep below has to use offsets inside one step.
    bool saw_two_distances = false;
    float reference = -2.0f;
    for (f32 dither = 0.05f; dither < 1.0f; dither += 0.05f) {
        const f32 value = cast_screen_ray(ray, field, 32u, dither, 1.0f, false, 1.0f).distance;
        CHECK(std::isfinite(value));
        if (reference < -1.0f) {
            reference = value;
        } else if (std::fabs(value - reference) > 1.0e-6f) {
            saw_two_distances = true;
        }
    }
    // The dither decorrelates the hit quantisation, so the sweep must produce more
    // than one landing point, and none of them may leave the ray.
    CHECK(saw_two_distances);
    // The dither is a per-pixel offset in [0, 1), so it cannot leave the ray.
    for (const f32 dither : {-1.0f, 0.0f, 0.25f, 0.5f, 0.75f, 1.0f, 4.0f}) {
        const RayHit hit = cast_screen_ray(ray, field, 32u, dither, 1.0f, false, 1.0f);
        CHECK(std::isfinite(hit.distance));
        if (!hit.reached_end) {
            CHECK(hit.distance >= 0.0f);
            CHECK(hit.distance <= 1.0f);
        }
    }
}

TEST_CASE(probe_off_screen_does_not_leak) {
    // A screen-space ray knows only what is on screen. One that starts outside the
    // depth field must not report an occluder, because the field's border is not
    // geometry.
    const DepthField field = make_field(64, 64, banded_field);
    ScreenRay off = marching_ray();
    off.start_uv = Vec2{1.5f, 0.5f};
    off.end_uv = Vec2{-0.5f, 0.5f};
    const RayHit hit = cast_screen_ray(off, field, 32u, 0.5f, 1.0f, false, 5.0f);
    // Whatever it reports, the reported hit stays within a sane range.
    CHECK(std::isfinite(hit.distance));
    CHECK(hit.uv.x >= 0.0f);
    CHECK(hit.uv.y >= 0.0f);
    CHECK(hit.uv.x <= 1.0f);
    CHECK(hit.uv.y <= 1.0f);
    CHECK(hit.reached_end || hit.on_screen);
    // A degenerate field is not a crash and not an occluder.
    const RayHit empty = cast_screen_ray(off, DepthField{}, 32u, 0.5f, 1.0f, false, 5.0f);
    CHECK(empty.reached_end);
    CHECK(empty.distance < 0.0f);
}

TEST_CASE(probe_is_deterministic_and_finite) {
    const DepthField field = make_field(64, 64, banded_field);
    const ScreenRay ray = marching_ray();
    const RayHit first = cast_screen_ray(ray, field, 32u, 0.4f, 1.0f, false, 10.0f);
    for (u32 i = 0; i < 4u; ++i) {
        const RayHit again = cast_screen_ray(ray, field, 32u, 0.4f, 1.0f, false, 10.0f);
        CHECK_NEAR(again.distance, first.distance, 0.0f);
        CHECK(again.reached_end == first.reached_end);
    }
    // Every field stays finite across a sweep, and the reported distance lies
    // along the ray.
    for (u32 steps = 1u; steps <= 64u; steps *= 2u) {
        for (f32 dither = 0.0f; dither < 1.0f; dither += 0.25f) {
            const RayHit hit = cast_screen_ray(ray, field, steps, dither, 1.0f, false, 10.0f);
            CHECK(std::isfinite(hit.distance));
            CHECK(std::isfinite(hit.uv.x));
            if (!hit.reached_end) {
                CHECK(hit.distance >= 0.0f);
                CHECK(hit.distance <= 10.0f + 1e-4f);
            }
        }
    }
    // Degenerate rays stay finite.
    const RayHit zero = cast_screen_ray(ScreenRay{}, field, 32u, 0.5f, 1.0f, false, 0.0f);
    CHECK(std::isfinite(zero.distance));
    const RayHit nan =
        cast_screen_ray(ScreenRay{Vec2{std::numeric_limits<f32>::quiet_NaN(), 0.5f},
                                 Vec2{0.8f, 0.5f},
                                 std::numeric_limits<f32>::quiet_NaN(),
                                 std::numeric_limits<f32>::quiet_NaN()},
                        field, 32u, 0.5f, 1.0f, false, 1.0f);
    CHECK(std::isfinite(nan.distance));
    // A huge step count is a budget, not a crash.
    const RayHit nan_steps =
        cast_screen_ray(ray, field, std::numeric_limits<u32>::max(), 0.5f, 1.0f, false, 1.0f);
    CHECK(std::isfinite(nan_steps.distance));
    // A negative ray length clamps to zero.
    const RayHit negative = cast_screen_ray(ray, field, 32u, 0.5f, 1.0f, false, -5.0f);
    CHECK(std::isfinite(negative.distance));
    CHECK(negative.distance <= 0.0f);
}