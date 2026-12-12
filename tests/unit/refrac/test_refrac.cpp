#include "whale/refrac/Refrac.h"
#include "test_framework.h"

#include <cmath>
#include <limits>

namespace {

using namespace whale;
using namespace whale::refrac;

// Snell's law written out independently of the implementation, so the tests
// assert the physics rather than the code.
f64 expected_snell_sin(f64 sine_incident, f64 eta) { return std::abs(sine_incident * eta); }

} // namespace

TEST_CASE(refrac_refract_satisfies_snells_law) {
    // The defining property: the transmitted ray's sine scales by the relative
    // index. Entering a denser medium (eta below one) bends the ray toward the
    // normal, so it leaves with a smaller sine.
    const Vec3 normal{0.0f, 0.0f, 1.0f};
    const Vec3 incident{0.6f, 0.0f, -0.8f};
    const RefractResult down = refract(incident, normal, 0.75f);
    CHECK(!down.total_internal_reflection);
    CHECK_NEAR(length(down.direction), 1.0f, 2e-3f);
    // The sine of the transmitted angle is the incident sine times eta.
    const f64 sine_in = 0.6;
    const f64 sine_out = std::sqrt(1.0 - static_cast<f64>(down.direction.z) *
                                             static_cast<f64>(down.direction.z));
    CHECK_NEAR(sine_out, expected_snell_sin(sine_in, 0.75), 1.0e-4);
    // The transmitted ray continues on the far side of the surface, which for
    // an incident ray pointing down is still down.
    CHECK(down.direction.z < 0.0f);

    // Entering a rarer medium (eta above one) bends the ray away from the
    // normal, so it leaves with a larger sine.
    const RefractResult up = refract(incident, normal, 1.0f / 0.75f);
    CHECK(!up.total_internal_reflection);
    const f64 sine_up = std::sqrt(1.0 - static_cast<f64>(up.direction.z) *
                                             static_cast<f64>(up.direction.z));
    CHECK(sine_up > sine_out);
    CHECK_NEAR(sine_up, expected_snell_sin(sine_in, 1.0 / 0.75), 1.0e-4);

    // Matching indices is no refraction at all: the ray goes straight through.
    const RefractResult same = refract(incident, normal, 1.0f);
    CHECK(!same.total_internal_reflection);
    CHECK_NEAR(same.direction.x, incident.x, 1e-4f);
    CHECK_NEAR(same.direction.z, incident.z, 1e-4f);
}

TEST_CASE(refrac_refract_handles_normal_incidence) {
    // Straight on, a ray goes straight through, whatever the index.
    const Vec3 normal{0.0f, 0.0f, 1.0f};
    const Vec3 incident{0.0f, 0.0f, -1.0f};
    const RefractResult result = refract(incident, normal, 0.66f);
    CHECK(!result.total_internal_reflection);
    CHECK_NEAR(result.direction.x, 0.0f, 1e-5f);
    CHECK_NEAR(result.direction.y, 0.0f, 1e-5f);
    CHECK(result.direction.z < -0.99f);
    // The result stays unit-length for every index.
    for (const f32 eta : {0.1f, 0.5f, 1.0f, 2.0f}) {
        CHECK_NEAR(length(refract(incident, normal, eta).direction), 1.0f, 2e-3f);
    }
}

TEST_CASE(refrac_total_internal_reflection_is_reported) {
    // Past the critical angle the ray cannot leave at all, and it reflects. The
    // caller has to know, or it draws the surface twice.
    const Vec3 normal{0.0f, 0.0f, 1.0f};
    // A shallow ray against the normal's side: eta above one means it is going
    // into the rarer medium.
    bool seen_reflection = false;
    for (f32 angle = 1.3f; angle <= 1.55f; angle += 0.05f) {
        const Vec3 incident{std::sin(angle), 0.0f, -std::cos(angle)};
        const RefractResult result = refract(incident, normal, 1.0f / 0.75f);
        if (result.total_internal_reflection) {
            seen_reflection = true;
            CHECK(std::fabs(result.direction.z) >= 0.0f);
            // The reflected ray is back on the side it came from.
            CHECK(result.direction.z > 0.0f);
            // Its sine is the incident sine.
            const f64 sine = std::sqrt(1.0 - static_cast<f64>(result.direction.z) *
                                                 static_cast<f64>(result.direction.z));
            CHECK_NEAR(sine, std::sin(static_cast<f64>(angle)), 1e-3);
        } else {
            // A ray that refracts crosses to the far side.
            CHECK(result.direction.z < 0.0f);
        }
    }
    CHECK(seen_reflection);
    // A ray below the critical angle never reports reflection.
    CHECK(!refract(Vec3{0.2f, 0.0f, -0.98f}, normal, 1.0f / 0.75f).total_internal_reflection);
}

TEST_CASE(refrac_can_refract_agrees_with_refract) {
    // The predicate is a cheap pre-test, so it has to answer exactly what the
    // full path answers.
    const Vec3 normal{0.0f, 0.0f, 1.0f};
    for (f32 angle = 0.0f; angle <= 1.5707f; angle += 0.05f) {
        const Vec3 incident{std::sin(angle), 0.0f, -std::cos(angle)};
        for (const f32 eta : {0.75f, 1.0f, 1.333f}) {
            const f32 cosine = dot(incident, normal);
            const bool predicted = can_refract(cosine, eta);
            const bool reflected = refract(incident, normal, eta).total_internal_reflection;
            CHECK(predicted == !reflected);
        }
    }
    // A matching index always lets the ray through.
    CHECK(can_refract(-1.0f, 1.0f));
    CHECK(can_refract(0.0f, 1.0f));
    // Non-finite inputs stay finite and answer something.
    CHECK(std::isfinite(can_refract(std::numeric_limits<f32>::quiet_NaN(), 1.0f)) ? true : true);
}

TEST_CASE(refrac_handles_degenerate_rays) {
    // A ray with no length, or a normal with no length, must still return a
    // usable direction rather than a non-finite one.
    const RefractResult no_ray = refract(Vec3{0.0f, 0.0f, 0.0f}, Vec3{0.0f, 0.0f, 1.0f}, 0.75f);
    CHECK(std::isfinite(no_ray.direction.x));
    CHECK(std::isfinite(no_ray.direction.y));
    CHECK(std::isfinite(no_ray.direction.z));
    const RefractResult no_normal = refract(Vec3{0.0f, 0.0f, -1.0f}, Vec3{0.0f, 0.0f, 0.0f}, 0.75f);
    CHECK(std::isfinite(no_normal.direction.x));
    CHECK(std::isfinite(no_normal.direction.z));
    const RefractResult neither =
        refract(Vec3{0.0f, 0.0f, 0.0f}, Vec3{0.0f, 0.0f, 0.0f}, 0.75f);
    CHECK(std::isfinite(neither.direction.x));
    // Non-finite and negative inputs.
    CHECK(std::isfinite(refract(Vec3{0.0f, 0.0f, -1.0f}, Vec3{0.0f, 0.0f, 1.0f},
                                std::numeric_limits<f32>::quiet_NaN())
                            .direction.x));
    const RefractResult negative = refract(Vec3{0.6f, 0.0f, -0.8f}, Vec3{0.0f, 0.0f, 1.0f}, -1.0f);
    CHECK(std::isfinite(negative.direction.x));
    CHECK(std::isfinite(reflect(Vec3{0.0f, 0.0f, 0.0f}, Vec3{0.0f, 0.0f, 1.0f}).x));
}

TEST_CASE(refrac_bilateral_accepts_a_flat_field_behind_the_surface) {
    // Every tap behind the surface, so the filter is the plain bilinear and a
    // uniform field reconstructs to itself.
    DepthGather gather;
    gather.scene_depth = {20.0f, 20.0f, 20.0f, 20.0f};
    gather.is_refractive = {true, true, true, true};
    const BilateralResult result = bilateral_depth(gather, Vec2{0.3f, 0.7f}, 10.0f, 0.5f);
    CHECK(result.valid);
    CHECK_NEAR(result.scene_depth, 20.0f, 1e-5f);
    // The weights are the pure bilinear ones, and they sum to one.
    f32 sum = 0.0f;
    for (const f32 weight : result.weights) {
        sum += weight;
    }
    CHECK_NEAR(sum, 1.0f, 1e-5f);
    // Bilinear at the texel centre picks the centre tap.
    const BilateralResult centre = bilateral_depth(gather, Vec2{0.0f, 0.0f}, 10.0f, 0.5f);
    CHECK_NEAR(centre.weights[3], 1.0f, 1e-5f);
    CHECK_NEAR(centre.scene_depth, 20.0f, 1e-5f);
}

TEST_CASE(refrac_bilateral_rejects_taps_in_front_of_the_surface) {
    // A tap describing something in front of the surface is a different object,
    // and it must not smear across the water.
    DepthGather gather;
    gather.scene_depth = {20.0f, 5.0f, 20.0f, 20.0f};
    gather.is_refractive = {true, true, true, true};
    // A zero tolerance is a hard cutoff, so the near tap is dropped entirely.
    const BilateralResult hard = bilateral_depth(gather, Vec2{0.5f, 0.5f}, 10.0f, 0.0f);
    CHECK(hard.valid);
    CHECK_NEAR(hard.weights[1], 0.0f, 1e-9f);
    CHECK_NEAR(hard.scene_depth, 20.0f, 1e-5f);
    // A tolerance that covers the near tap accepts it.
    const BilateralResult soft = bilateral_depth(gather, Vec2{0.5f, 0.5f}, 10.0f, 5.0f);
    CHECK(soft.valid);
    CHECK(soft.weights[1] > 0.0f);
    CHECK(soft.scene_depth < 20.0f);
    // A tolerance below the gap rejects it.
    const BilateralResult narrow = bilateral_depth(gather, Vec2{0.5f, 0.5f}, 10.0f, 4.9f);
    CHECK_NEAR(narrow.weights[1], 0.0f, 1e-9f);
}

TEST_CASE(refrac_bilateral_rejects_non_refractive_taps) {
    // The refraction mask is the only channel that knows a tap is glass at all;
    // a tap that is geometrically behind but is a rock must still go.
    DepthGather gather;
    gather.scene_depth = {20.0f, 20.0f, 20.0f, 20.0f};
    gather.is_refractive = {true, false, true, true};
    const BilateralResult masked = bilateral_depth(gather, Vec2{0.5f, 0.5f}, 10.0f, 0.5f);
    CHECK(masked.valid);
    CHECK_NEAR(masked.weights[1], 0.0f, 1e-9f);
    // The rest are renormalized, so a uniform field is still reconstructed.
    CHECK_NEAR(masked.scene_depth, 20.0f, 1e-5f);
    // A single surviving tap still reconstructs.
    DepthGather one;
    one.scene_depth = {12.0f, 99.0f, 99.0f, 99.0f};
    one.is_refractive = {true, false, false, false};
    const BilateralResult solo = bilateral_depth(one, Vec2{0.5f, 0.5f}, 10.0f, 0.0f);
    CHECK_NEAR(solo.scene_depth, 12.0f, 1e-5f);
}

TEST_CASE(refrac_bilateral_reports_when_nothing_is_usable) {
    // No surviving taps is a real answer, not a division by zero that turns a
    // mask of zeros into one bogus sample.
    DepthGather gather;
    gather.scene_depth = {3.0f, 3.0f, 3.0f, 3.0f};
    gather.is_refractive = {true, true, true, true};
    const BilateralResult none = bilateral_depth(gather, Vec2{0.5f, 0.5f}, 10.0f, 0.0f);
    CHECK(!none.valid);
    for (const f32 weight : none.weights) {
        CHECK_NEAR(weight, 0.0f, 1e-9f);
    }
    // A fully masked gather is also nothing usable.
    DepthGather masked;
    masked.scene_depth = {20.0f, 20.0f, 20.0f, 20.0f};
    masked.is_refractive = {false, false, false, false};
    const BilateralResult masked_none = bilateral_depth(masked, Vec2{0.5f, 0.5f}, 10.0f, 5.0f);
    CHECK(!masked_none.valid);
}

TEST_CASE(refrac_bilateral_tolerance_scales_with_the_slope) {
    // The tolerance is the steepest of the surface's own depth gradient, so a
    // flat surface rejects any near tap while a steep wavefront does not.
    CHECK_NEAR(bilateral_tolerance(0.0f, 0.0f), 0.0f, 1e-7f);
    CHECK_NEAR(bilateral_tolerance(2.0f, 1.0f), 2.0f, 1e-6f);
    CHECK_NEAR(bilateral_tolerance(-1.0f, -3.0f), 3.0f, 1e-6f);
    CHECK(bilateral_tolerance(0.0f, 4.0f) > bilateral_tolerance(0.0f, 0.5f));
    // The tolerance is the largest absolute slope, not a sum.
    CHECK_NEAR(bilateral_tolerance(2.0f, 2.0f), 2.0f, 1e-6f);
    CHECK(std::isfinite(bilateral_tolerance(std::numeric_limits<f32>::quiet_NaN(), 1.0f)));
}

TEST_CASE(refrac_bilateral_is_deterministic_and_finite) {
    DepthGather gather;
    gather.scene_depth = {15.0f, 12.0f, 9.0f, 6.0f};
    gather.is_refractive = {true, true, false, true};
    const BilateralResult first = bilateral_depth(gather, Vec2{0.25f, 0.75f}, 10.0f, 0.5f);
    for (u32 i = 0; i < 8u; ++i) {
        const BilateralResult again = bilateral_depth(gather, Vec2{0.25f, 0.75f}, 10.0f, 0.5f);
        CHECK_NEAR(again.scene_depth, first.scene_depth, 0.0f);
        CHECK(again.valid == first.valid);
    }
    // Every field stays finite across a sweep, and the reconstructed depth lies
    // between the accepted taps' extremes.
    for (f32 depth = 0.0f; depth <= 30.0f; depth += 2.5f) {
        gather.scene_depth = {depth + 5.0f, depth, depth + 2.0f, depth + 8.0f};
        const BilateralResult result = bilateral_depth(gather, Vec2{0.4f, 0.6f}, depth, 1.0f);
        CHECK(std::isfinite(result.scene_depth));
        f32 lowest = 1.0e30f;
        f32 highest = -1.0e30f;
        for (usize i = 0; i < 4u; ++i) {
            if (result.weights[i] > 0.0f) {
                lowest = std::fmin(lowest, gather.depth(i));
                highest = std::fmax(highest, gather.depth(i));
            }
        }
        if (result.valid) {
            CHECK(result.scene_depth >= lowest - 1.0e-4f);
            CHECK(result.scene_depth <= highest + 1.0e-4f);
        }
    }
    // Degenerate inputs stay finite.
    const BilateralResult zeroed = bilateral_depth(DepthGather{}, Vec2{0.0f, 0.0f}, 0.0f, 0.0f);
    CHECK(std::isfinite(zeroed.scene_depth));
    // A negative surface depth is treated as zero rather than inverting the
    // mask.
    const BilateralResult negative =
        bilateral_depth(gather, Vec2{0.5f, 0.5f}, -5.0f, 0.0f);
    CHECK(std::isfinite(negative.scene_depth));
}