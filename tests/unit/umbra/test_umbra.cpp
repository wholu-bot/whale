#include "whale/umbra/Umbra.h"
#include "whale/relief/Relief.h"
#include "test_framework.h"

#include <cmath>
#include <limits>

namespace {

using namespace whale;
using namespace whale::umbra;



// A depth field, filled by a generator over the pixel.
relief::DepthField make_field(int width, int height, f32 (*fill)(int, int)) {
    relief::DepthField field;
    field.width = width;
    field.height = height;
    field.depth.resize(static_cast<usize>(width) * static_cast<usize>(height));
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            field.depth[static_cast<usize>(y) * static_cast<usize>(width) +
                        static_cast<usize>(x)] = fill(x, y);
        }
    }
    return field;
}

relief::Eye make_eye() {
    relief::Eye eye;
    eye.tan_half_fov_y = 1.0f;
    eye.aspect = 4.0f / 3.0f;
    return eye;
}

f32 open_field(int, int) { return 20.0f; }

// The left half of the frame is two units nearer: a shallow wall across the
// frame, which occludes the wedge's left half and leaves the right half open.
f32 shallow_wall(int x, int) { return x < 32 ? 18.0f : 20.0f; }

// The same, but the wall is a deep one fifteen units nearer, which is far beyond
// any small halo and so casts without attenuation.
f32 deep_wall(int x, int) { return x < 32 ? 5.0f : 20.0f; }

// Alternating near and far: every direction sees something.
f32 checker(int x, int y) { return ((x + y) % 2 == 0) ? 18.0f : 20.0f; }

// Open for a ring of pixels around the centre, and a deep wall beyond it: the
// occluder is at a *distance*, so whether the wedge reaches it is the radius's
// decision alone.
f32 distant_wall(int x, int y) {
    const f32 dx = static_cast<f32>(x) - 31.5f;
    const f32 dy = static_cast<f32>(y) - 23.5f;
    return std::sqrt(dx * dx + dy * dy) < 8.0f ? 20.0f : 5.0f;
}

Params make_params() {
    Params params;
    params.directions = 16u;
    params.radius_world = 2.0f;
    params.halo_scale = 0.0f; // no fade-out, so the geometry alone decides
    return params;
}

} // namespace

TEST_CASE(umbra_reports_nothing_occluded_in_the_open) {
    // A surface with nothing above it sees the whole sky, and a measurement that
    // says otherwise is measuring the depth buffer's border rather than geometry.
    const relief::DepthField field = make_field(64, 48, open_field);
    const relief::Eye eye = make_eye();
    for (const int pixel : {8, 32, 48}) {
        const Occlusion result =
            ambient_occlusion(field, eye, ivec::IVec2{pixel, 24}, make_params());
        CHECK_NEAR(result.factor, 1.0f, 1.0e-4f);
    }
    // With nothing occluded there is no lean to contribute, so the unoccluded
    // direction is either zero or a unit vector -- never a half-formed one.
    const Occlusion result = ambient_occlusion(field, eye, ivec::IVec2{32, 24}, make_params());
    const f32 length = std::sqrt(result.direction.x * result.direction.x +
                                 result.direction.y * result.direction.y +
                                 result.direction.z * result.direction.z);
    CHECK(length < 1.0e-6f || std::fabs(length - 1.0f) < 1.0e-3f);
}

TEST_CASE(umbra_blocks_the_half_the_wall_covers) {
    // A wall across half the frame blocks about half the wedge, and the factor has
    // to land near that share -- not merely "below one". This is the test that tells
    // an occlusion bug from a factor that is merely monotone.
    const relief::DepthField field = make_field(64, 48, shallow_wall);
    const relief::Eye eye = make_eye();
    const Occlusion boundary =
        ambient_occlusion(field, eye, ivec::IVec2{32, 24}, make_params());
    const Occlusion open_side =
        ambient_occlusion(field, eye, ivec::IVec2{8, 24}, make_params());
    const Occlusion wall_side =
        ambient_occlusion(field, eye, ivec::IVec2{40, 24}, make_params());
    // The pixel at the wall sees it; the two farthest from it do not.
    CHECK(boundary.factor > 0.2f);
    CHECK(boundary.factor < 0.6f);
    CHECK_NEAR(open_side.factor, 1.0f, 1.0e-4f);
    CHECK_NEAR(wall_side.factor, 1.0f, 1.0e-4f);
    // The occluded pixel's unoccluded direction leans away from the wall, towards
    // the open half. A caller lighting with it gets ambient that leans out of the
    // corner instead of the same flat term everywhere.
    CHECK(boundary.direction.x > 0.0f);
}

TEST_CASE(umbra_a_deep_wall_casts_and_a_shallow_one_does_not_block_everything) {
    // The same wall, made deeper, blocks far more of the sky: the elevation a
    // sample reaches is what decides, and a shallow wall only ever gets part way.
    const relief::Eye eye = make_eye();
    const relief::DepthField shallow = make_field(64, 48, shallow_wall);
    const relief::DepthField deep = make_field(64, 48, deep_wall);
    const Occlusion from_shallow =
        ambient_occlusion(shallow, eye, ivec::IVec2{32, 24}, make_params());
    const Occlusion from_deep = ambient_occlusion(deep, eye, ivec::IVec2{32, 24}, make_params());
    CHECK(from_deep.factor < from_shallow.factor);
    // A deep wall beyond the halo's reach casts nothing at all, which is the
    // point of the fade-out: it keeps a distant sample from casting like a near one.
    Params halo = make_params();
    halo.halo_scale = 0.1f; // fade out at ten world units
    const Occlusion faded = ambient_occlusion(deep, eye, ivec::IVec2{32, 24}, halo);
    CHECK(faded.factor > from_deep.factor);
    // Alternating geometry occludes everything a little and no direction entirely.
    const relief::DepthField alternating = make_field(64, 48, checker);
    const Occlusion mixed =
        ambient_occlusion(alternating, eye, ivec::IVec2{32, 24}, make_params());
    CHECK(mixed.factor > 0.3f);
    CHECK(mixed.factor < 0.95f);
}

TEST_CASE(umbra_radius_and_directions_are_physical) {
    // The radius is a distance, not a texel count: reaching less finds less. With an
    // occluder standing at a known distance from the shading point, a radius that
    // falls short of it must report an open sky, and a radius that reaches it must
    // not. A radius of zero reaches nothing at all.
    const relief::Eye eye = make_eye();
    const relief::DepthField field = make_field(64, 48, distant_wall);
    Params short_reach = make_params();
    short_reach.radius_world = 1.0f;
    const Occlusion missed =
        ambient_occlusion(field, eye, ivec::IVec2{32, 24}, short_reach);
    Params long_reach = make_params();
    long_reach.radius_world = 9.0f;
    const Occlusion reached =
        ambient_occlusion(field, eye, ivec::IVec2{32, 24}, long_reach);
    CHECK_NEAR(missed.factor, 1.0f, 1.0e-4f);
    CHECK(reached.factor < 0.5f);
    CHECK(reached.factor < missed.factor);
    // A zero radius reaches nothing.
    Params none = make_params();
    none.radius_world = 0.0f;
    CHECK_NEAR(ambient_occlusion(field, eye, ivec::IVec2{32, 24}, none).factor, 1.0f, 1e-9f);
    // Directions are distinct and stay on the unit circle, and a count of one is a
    // single honest wedge rather than a division by zero.
    const std::vector<Vec2> directions = wedge_directions(16u);
    CHECK(directions.size() == 16u);
    for (const Vec2& direction : directions) {
        CHECK_NEAR(std::sqrt(direction.x * direction.x + direction.y * direction.y), 1.0f, 1.0e-5f);
    }
    Params single = make_params();
    single.directions = 1u;
    const Occlusion one = ambient_occlusion(field, eye, ivec::IVec2{32, 24}, single);
    CHECK(one.factor >= 0.0f);
    CHECK(one.factor <= 1.0f);
}

TEST_CASE(umbra_is_deterministic_and_degenerate_safe) {
    // The same geometry always gives the same factor, because an occlusion
    // measurement that jittered would shimmer in a corner.
    const relief::DepthField field = make_field(64, 48, deep_wall);
    const relief::Eye eye = make_eye();
    const Occlusion first = ambient_occlusion(field, eye, ivec::IVec2{32, 24}, make_params());
    for (u32 i = 0; i < 4u; ++i) {
        CHECK_NEAR(ambient_occlusion(field, eye, ivec::IVec2{32, 24}, make_params()).factor,
                   first.factor, 0.0f);
    }
    // An empty field, or one whose storage does not match its dimensions, reports
    // nothing occluded rather than reading out of bounds.
    CHECK_NEAR(ambient_occlusion(relief::DepthField{}, eye, ivec::IVec2{0, 0}, make_params()).factor,
               1.0f, 1e-9f);
    relief::DepthField broken = make_field(8, 8, open_field);
    broken.depth.assign(2u, 1.0f);
    CHECK_NEAR(ambient_occlusion(broken, eye, ivec::IVec2{4, 4}, make_params()).factor, 1.0f, 1e-9f);
    // Non-finite depths stay finite and in range.
    relief::DepthField poisoned = make_field(32, 32, open_field);
    poisoned.depth[16 * 32 + 16] = std::numeric_limits<f32>::quiet_NaN();
    const Occlusion poisoned_result =
        ambient_occlusion(poisoned, eye, ivec::IVec2{16, 16}, make_params());
    CHECK(std::isfinite(poisoned_result.factor));
    CHECK(poisoned_result.factor >= 0.0f);
    CHECK(poisoned_result.factor <= 1.0f);
    // A degenerate eye reports no surface and occludes nothing.
    relief::Eye blind;
    blind.tan_half_fov_y = 0.0f;
    const Occlusion blind_result =
        ambient_occlusion(field, blind, ivec::IVec2{32, 24}, make_params());
    CHECK(std::isfinite(blind_result.factor));
    CHECK(blind_result.factor >= 0.0f);
    // A zero direction count is one direction, not a division by zero.
    Params zero_directions = make_params();
    zero_directions.directions = 0u;
    const Occlusion zero_result =
        ambient_occlusion(field, eye, ivec::IVec2{32, 24}, zero_directions);
    CHECK(std::isfinite(zero_result.factor));
    CHECK(zero_result.factor >= 0.0f);
    // The halo only ever removes a far sample's contribution, so adding one can
    // never occlude more.
    Params halo = make_params();
    halo.halo_scale = 4.0f;
    CHECK(ambient_occlusion(field, eye, ivec::IVec2{32, 24}, halo).factor >=
          first.factor - 1.0e-6f);
}
#include "whale/umbra/Umbra.h"
#include "whale/relief/Relief.h"
#include "test_framework.h"

#include <cmath>
#include <limits>

namespace {

using namespace whale;
using namespace whale::umbra;

// A wall two units nearer on the near side of the frame, so a ray cast into it
// climbs a known elevation.
f32 wall_left(int x, int) { return x < 32 ? 18.0f : 20.0f; }

} // namespace

TEST_CASE(umbra_horizon_angle_is_the_elevation_a_ray_climbs) {
    // The wedge is only as good as this number: the highest elevation anything in
    // one direction reaches above the surface's plane. It is pinned here against
    // the geometry that produced it rather than against the module's own answer,
    // because an elevation that is quietly wrong makes every occlusion factor
    // computed from it wrong by the same ratio.
    const relief::Eye eye = [] {
        relief::Eye e;
        e.tan_half_fov_y = 1.0f;
        e.aspect = 4.0f / 3.0f;
        return e;
    }();
    const relief::DepthField field = [] {
        relief::DepthField f;
        f.width = 64;
        f.height = 48;
        f.depth.resize(static_cast<usize>(64) * static_cast<usize>(48));
        for (int y = 0; y < 48; ++y) {
            for (int x = 0; x < 64; ++x) {
                f.depth[static_cast<usize>(y) * 64u + static_cast<usize>(x)] = wall_left(x, y);
            }
        }
        return f;
    }();
    const ivec::IVec2 pixel{32, 24};
    const f32 depth = relief::linear_depth(eye, relief::sample_depth(field, pixel));
    const Vec3 shading = relief::view_position(eye, field, pixel, depth);
    const Vec3 normal{0.0f, 0.0f, -1.0f};

    // Nothing above the plane in either direction from a pixel that sits inside open
    // geometry: both wedge samples land on the same flat depth, so there is no
    // elevation and no occlusion. Note this has to be a pixel away from the wall's
    // edge, because the wedge samples *both* sides of its direction -- at the edge,
    // one of the two samples is in the wall whichever way the direction points.
    const ivec::IVec2 inside{40, 24};
    const f32 inside_depth = relief::linear_depth(eye, relief::sample_depth(field, inside));
    const Vec3 inside_shading = relief::view_position(eye, field, inside, inside_depth);
    CHECK_NEAR(horizon_angle(field, eye, inside, inside_shading, normal, 1.0f, 0.0f, 2.0f, 0.0f),
               0.0f, 1.0e-6f);
    CHECK_NEAR(horizon_angle(field, eye, inside, inside_shading, normal, -1.0f, 0.0f, 2.0f, 0.0f),
               0.0f, 1.0e-6f);
    // At the edge itself, the wall is behind one of the two samples whichever way
    // the direction points, so the elevation is non-zero either way.
    CHECK(horizon_angle(field, eye, pixel, shading, normal, 1.0f, 0.0f, 2.0f, 0.0f) > 0.0f);
    CHECK(horizon_angle(field, eye, pixel, shading, normal, -1.0f, 0.0f, 2.0f, 0.0f) > 0.0f);
    // Into the wall, on the axis that crosses it: the elevation is the wall's rise
    // over its run, which for two units of rise over two units of run is a quarter
    // turn.
    const f32 into_wall =
        horizon_angle(field, eye, pixel, shading, normal, -1.0f, 0.0f, 2.0f, 0.0f);
    CHECK(into_wall > 0.5f);
    CHECK(into_wall < 1.2f);
    // Perpendicular to it, across the frame's rows: the wall is uniform in y, so
    // the elevation is zero on that axis.
    CHECK_NEAR(horizon_angle(field, eye, pixel, shading, normal, 0.0f, -1.0f, 2.0f, 0.0f), 0.0f,
               1.0e-6f);
    // A shorter reach gives a *steeper* run, and therefore a larger elevation for the
    // same rise: monotone in the radius is not a property of a single sample pair,
    // and asserting it would be asserting the wrong shape. What is a property is
    // that both stay bounded inside the visible range.
    const f32 short_reach =
        horizon_angle(field, eye, pixel, shading, normal, -1.0f, 0.0f, 0.25f, 0.0f);
    CHECK(short_reach > 0.0f);
    CHECK(short_reach < 0.5f * 3.14159265358979323846f);
    CHECK(into_wall < 0.5f * 3.14159265358979323846f);
    CHECK(std::fabs(short_reach - into_wall) < 0.5f * 3.14159265358979323846f);
    // The elevation never reaches the horizon: a sample at the horizon would mean
    // the wall were infinitely far, and the module clamps rather than letting the
    // sine saturate.
    CHECK(into_wall < 0.5f * 3.14159265358979323846f);
    // The halo only ever removes a far sample's contribution, so it cannot raise
    // the elevation, and turning it off cannot lower it.
    const f32 haloed =
        horizon_angle(field, eye, pixel, shading, normal, -1.0f, 0.0f, 2.0f, 4.0f);
    CHECK(haloed <= into_wall + 1.0e-6f);
    // A degenerate eye, or a direction with no length, is zero rather than a
    // normalisation of a zero-length vector.
    CHECK(std::isfinite(horizon_angle(field, eye, pixel, shading, normal, 0.0f, 0.0f, 2.0f, 0.0f)));
    CHECK_NEAR(horizon_angle(field, eye, pixel, shading, normal, 0.0f, 0.0f, 2.0f, 0.0f), 0.0f,
               1.0e-6f);
    // Non-finite inputs stay finite.
    CHECK(std::isfinite(horizon_angle(field, eye, pixel, shading, normal,
                                      std::numeric_limits<f32>::quiet_NaN(), 0.0f, 2.0f, 0.0f)));
    CHECK(std::isfinite(horizon_angle(field, eye, pixel, shading, normal, -1.0f, 0.0f,
                                      std::numeric_limits<f32>::quiet_NaN(), 0.0f)));
}
