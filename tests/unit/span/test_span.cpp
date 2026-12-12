#include "whale/span/Span.h"
#include "test_framework.h"

#include <cmath>
#include <limits>

namespace {

using namespace whale;
using namespace whale::span;

// The projection written out independently of the implementation, so the tests
// assert the spec rather than the code. The half separates a radius from the
// profile's full term; the depth and the viewport/extent ratio are what bend the
// same physical length into a different texture offset.
f64 expected_offset_per_mm(f64 world_unit_scale, f64 radius_scale, f64 depth, f64 viewport,
                           f64 extent) {
    return world_unit_scale * 0.5 * radius_scale * (viewport / extent) / depth;
}

} // namespace

TEST_CASE(span_forward_projection_matches_the_spec) {
    // The forward projection is texture-space offset per millimetre.
    Projection projection;
    projection.world_unit_scale = 1.0f;
    projection.radius_scale = 1.0f;
    projection.depth = 100.0f;
    projection.viewport_width = 1920.0f;
    projection.extent_width = 1920.0f;
    projection.extent_height = 1080.0f;
    for (const f64 world : {0.5, 1.0, 2.0}) {
        for (const f64 radius : {0.5, 1.0, 4.0}) {
            for (const f64 depth : {10.0, 100.0, 1000.0}) {
                projection.world_unit_scale = static_cast<f32>(world);
                projection.radius_scale = static_cast<f32>(radius);
                projection.depth = static_cast<f32>(depth);
                const f64 expected = expected_offset_per_mm(world, radius, depth, 1920.0, 1920.0);
                CHECK_NEAR(offset_per_millimetre(projection).x, static_cast<f32>(expected),
                           1.0e-4f);
            }
        }
    }
    // The two axes disagree when the texture is not square, by exactly the ratio
    // of the texel counts: the vertical axis covers the same frustum with fewer
    // texels, so a millimetre is a larger normalised offset there.
    const Vec2 forward = offset_per_millimetre(projection);
    CHECK_NEAR(forward.y / forward.x, 1920.0 / 1080.0, 1.0e-5f);
    CHECK(forward.x > 0.0f);
    CHECK(forward.y > forward.x);
    // The same distance still spans the same number of texels either way.
    CHECK_NEAR(forward.x * projection.extent_width, forward.y * projection.extent_height, 1.0e-4f);
}

TEST_CASE(span_round_trips_a_length_up_and_back) {
    // The whole point of the projection: a length in millimetres, projected to a
    // texture offset and back, returns the length it started as. That is what
    // lets a profile tuned in millimetres survive being applied in texture space.
    Projection projection;
    projection.world_unit_scale = 1.0f;
    projection.radius_scale = 1.0f;
    projection.depth = 100.0f;
    projection.viewport_width = 1920.0f;
    projection.extent_width = 960.0f;
    projection.extent_height = 540.0f;
    for (const f32 length_mm : {0.5f, 2.0f, 8.0f, 20.0f}) {
        // Forward: millimetres to a texture offset.
        const Vec2 per_mm = offset_per_millimetre(projection);
        const Vec2 offset{per_mm.x * length_mm, per_mm.y * length_mm};
        // Back: a texture offset to millimetres.
        const Vec2 per_offset = millimetres_per_offset(projection);
        const Vec2 back{per_offset.x * offset.x, per_offset.y * offset.y};
        CHECK_NEAR(back.x, length_mm, 1.0e-3f);
        CHECK_NEAR(back.y, length_mm, 1.0e-3f);
    }
    // One texel of the allocation covers a physical width, and that width is
    // the same on both axes because the frustum is square in world space. This
    // is the identity a filter needs when it wants to size itself to the object
    // rather than to the buffer: a texel offset is the normalised offset times
    // the allocation's own extent, so the two measures are two sides of one
    // number.
    CHECK_NEAR(millimetres_per_texel(projection) * offset_per_millimetre(projection).x *
                   projection.extent_width,
               1.0f, 1.0e-3f);
    // Halving the allocation doubles the normalised offset -- a smaller texture
    // covers a larger fraction of itself with the same distance -- while the
    // physical width of the filter's own footprint is unchanged, because the
    // footprint is defined by the extent cancelling out of the texel measure.
    // Those two facts are the same one seen from either side, which is exactly
    // why both measures exist.
    Projection half = projection;
    half.extent_width = 480.0f;
    half.extent_height = 270.0f;
    CHECK_NEAR(millimetres_per_texel(half), millimetres_per_texel(projection), 2.0e-3f);
    CHECK_NEAR(offset_per_millimetre(half).x, 2.0f * offset_per_millimetre(projection).x, 1.0e-5f);
    // The same distance is a larger two-axis texel footprint of the *scene* it
    // was authored against, not of the smaller allocation.
    CHECK_NEAR(millimetres_per_texel(half) * offset_per_millimetre(half).x * half.extent_width,
               1.0f, 1.0e-3f);
}

TEST_CASE(span_scale_obeys_depth_render_scale_and_world) {
    // A skin tuned at arm's length turns to plastic at three metres, so the
    // projection must fall with the surface's distance from the camera.
    Projection near = Projection{};
    near.depth = 10.0f;
    Projection far = near;
    far.depth = 400.0f;
    CHECK(offset_per_millimetre(far).x < offset_per_millimetre(near).x);
    CHECK_NEAR(offset_per_millimetre(far).x * 40.0f, offset_per_millimetre(near).x, 1.0e-4f);

    // Render scale. The offset is normalised, so it measures a *fraction* of the
    // texture: when the allocation is halved but the scene is still framed the
    // same way, the same physical distance covers twice the fraction, even
    // though it covers the same number of texels.
    Projection full = Projection{};
    Projection half = full;
    half.extent_width = 960.0f;
    half.extent_height = 540.0f;
    CHECK_NEAR(offset_per_millimetre(half).x, 2.0f * offset_per_millimetre(full).x, 1.0e-5f);
    // The bytes-per-millimetre answer is unaffected, which is the point of
    // having both numbers.
    CHECK_NEAR(millimetres_per_texel(half), millimetres_per_texel(full), 1.0e-3f);
    // The render scale is the allocation over the viewport.
    CHECK_NEAR(render_scale(full), 1.0f, 1e-6f);
    CHECK_NEAR(render_scale(half), 0.5f, 1e-6f);

    // A bigger world unit (a world where one unit is two centimetres) reaches
    // further, because the same object is physically bigger.
    Projection big = full;
    big.world_unit_scale = 2.0f;
    CHECK_NEAR(offset_per_millimetre(big).x, 2.0f * offset_per_millimetre(full).x, 1.0e-5f);
    // A bigger profile radius scales the offset linearly.
    Projection wide = full;
    wide.radius_scale = 3.0f;
    CHECK_NEAR(offset_per_millimetre(wide).x, 3.0f * offset_per_millimetre(full).x, 1.0e-5f);
}

TEST_CASE(span_diffusion_cdf_is_monotone_and_saturating) {
    // The CDF is what tells a filter how much of the energy lies inside a given
    // radius, so it must be monotone, bounded and saturating.
    const f32 path = 1.5f;
    CHECK_NEAR(diffusion_cdf(path, 0.0f), 0.0f, 1e-7f);
    f32 previous = -1.0f;
    for (f32 radius = 0.0f; radius <= 40.0f; radius += 0.25f) {
        const f32 value = diffusion_cdf(path, radius);
        CHECK(value >= previous - 1.0e-6f);
        CHECK(value <= 1.0f);
        previous = value;
    }
    // A long path concentrates the energy further out.
    CHECK(diffusion_cdf(4.0f, 3.0f) < diffusion_cdf(1.0f, 3.0f));
    // The integral of the profile's density is one, so the CDF saturates.
    CHECK(diffusion_cdf(path, 1000.0f) > 0.999f);
    // A vanishing path puts all of the energy inside any positive radius, not
    // none of it: the radius is enormous compared to the distance light
    // travels.
    CHECK_NEAR(diffusion_cdf(0.0f, 5.0f), 1.0f, 1e-6f);
    CHECK_NEAR(diffusion_cdf(1.0e-9f, 1.0f), 1.0f, 1e-6f);
    // Non-finite and negative inputs stay finite and bounded.
    CHECK(std::isfinite(diffusion_cdf(std::numeric_limits<f32>::quiet_NaN(), 5.0f)));
    CHECK(std::isfinite(diffusion_cdf(1.0f, std::numeric_limits<f32>::quiet_NaN())));
    CHECK(diffusion_cdf(1.0f, -5.0f) >= 0.0f);
    CHECK_NEAR(diffusion_cdf(1.0f, -5.0f), 0.0f, 1e-7f);
    // The cumulative sum at one mean free path is a specific number, not a
    // bound: just over a third of the energy is inside the distance light walks
    // in one step.
    const f64 exact = 1.0 - 0.25 * std::exp(-1.0) - 0.75 * std::exp(-1.0 / 3.0);
    CHECK_NEAR(diffusion_cdf(1.0f, 1.0f), static_cast<f32>(exact), 1.0e-6f);
    // And the same shape at a different path, evaluated from the formula: the
    // ratio r/d is what the profile cares about, not either number alone.
    const f64 again = 1.0 - 0.25 * std::exp(-1.0) - 0.75 * std::exp(-1.0 / 3.0);
    CHECK_NEAR(diffusion_cdf(2.5f, 2.5f), static_cast<f32>(again), 1.0e-6f);
    // A radius six times shorter than the path still sits inside most of the
    // energy, because the profile's tail is what makes a wide filter necessary.
    CHECK_NEAR(diffusion_cdf(6.0f, 1.0f),
               1.0f - 0.25f * std::exp(-1.0f / 6.0f) - 0.75f * std::exp(-1.0f / 18.0f), 1.0e-6f);
    // A path far inside the radius contains essentially all the energy.
    CHECK(diffusion_cdf(0.001f, 10.0f) > 0.9999f);
}

TEST_CASE(span_is_deterministic_and_finite) {
    const Projection projection{};
    const Vec2 first = offset_per_millimetre(projection);
    for (u32 i = 0; i < 4u; ++i) {
        CHECK_NEAR(offset_per_millimetre(projection).x, first.x, 0.0f);
    }
    // Everything stays finite across a sweep, and the reciprocal is the exact
    // reciprocal of the forward projection.
    for (f32 depth = 0.5f; depth <= 5000.0f; depth *= 6.0f) {
        for (f32 extent = 128.0f; extent <= 8192.0f; extent *= 4.0f) {
            Projection swept = projection;
            swept.depth = depth;
            swept.extent_width = extent;
            const Vec2 forward = offset_per_millimetre(swept);
            const Vec2 back = millimetres_per_offset(swept);
            CHECK(std::isfinite(forward.x));
            CHECK(std::isfinite(forward.y));
            CHECK(std::isfinite(back.x));
            CHECK(std::isfinite(back.y));
            CHECK(forward.x > 0.0f);
            CHECK(back.x > 0.0f);
            CHECK_NEAR(forward.x * back.x, 1.0f, 1.0e-4f);
            CHECK_NEAR(forward.y * back.y, 1.0f, 1.0e-4f);
            CHECK(std::isfinite(millimetres_per_texel(swept)));
            CHECK(millimetres_per_texel(swept) > 0.0f);
            CHECK(std::isfinite(render_scale(swept)));
            CHECK(render_scale(swept) >= 0.0f);
        }
    }
    // Degenerate projections stay finite and never divide by zero.
    CHECK(std::isfinite(offset_per_millimetre(Projection{}).x));
    CHECK(std::isfinite(millimetres_per_offset(Projection{}).x));
    CHECK(millimetres_per_offset(Projection{}).x > 0.0f);
    CHECK(std::isfinite(millimetres_per_texel(Projection{0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f})));
    const Projection nan_projection{std::numeric_limits<f32>::quiet_NaN(), 1.0f,
                                    std::numeric_limits<f32>::quiet_NaN(), 1.0f, 1.0f, 1.0f};
    CHECK(std::isfinite(offset_per_millimetre(nan_projection).x));
    CHECK(std::isfinite(millimetres_per_offset(nan_projection).x));
    // A zero depth is the camera inside the surface, not a division by zero.
    Projection at_camera = Projection{};
    at_camera.depth = 0.0f;
    CHECK(std::isfinite(offset_per_millimetre(at_camera).x));
}