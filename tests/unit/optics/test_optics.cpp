#include "whale/optics/Optics.h"
#include "test_framework.h"

#include <cmath>
#include <limits>

namespace {

using namespace whale;
using namespace whale::optics;

// The thin-lens identity written out independently of the implementation, so
// the tests assert the spec rather than the code.
f64 expected_thin_lens(f64 depth, f64 focus, f64 aperture) {
    if (!(focus > 0.0) || !(depth > 0.0)) {
        return 0.0;
    }
    return (depth - focus) / depth * aperture;
}

} // namespace

TEST_CASE(optics_thin_lens_matches_the_identity) {
    DefocusLens lens;
    lens.focus_distance = 10.0f;
    lens.aperture = 4.0f;
    lens.depth_blur_rate = 0.0f; // pure thin lens
    lens.depth_blur_radius = 0.0f;
    for (const f64 depth : {2.0, 5.0, 9.5, 10.0, 15.0, 40.0, 1000.0}) {
        CHECK_NEAR(circle_of_confusion(lens, static_cast<f32>(depth)),
                   static_cast<f32>(expected_thin_lens(depth, 10.0, 4.0)), 1.0e-5f);
    }
}

TEST_CASE(optics_blur_saturates_at_the_aperture) {
    // The defining property of the thin-lens shape: a receding object stops
    // getting bigger, so the lens has a largest possible blur.
    const DefocusLens lens{10.0f, 4.0f, 0.0f, 0.0f};
    const f32 far = circle_of_confusion(lens, 1.0e9f);
    CHECK(far > 0.0f);
    CHECK(far <= 4.0f + 1.0e-4f);
    CHECK_NEAR(far, 4.0f, 1.0e-3f);
    // Monotone increasing in the far field, and it never overshoots the cap.
    f32 previous = -1.0f;
    for (f64 depth = 10.0; depth <= 1.0e7; depth *= 2.0) {
        const f32 value = circle_of_confusion(lens, static_cast<f32>(depth));
        CHECK(value >= previous - 1.0e-4f);
        CHECK(value <= 4.0f + 1.0e-4f);
        previous = value;
    }
    // A bigger aperture's cap is bigger.
    const DefocusLens wide{10.0f, 12.0f, 0.0f, 0.0f};
    CHECK(circle_of_confusion(wide, 1.0e9f) > far);
}

TEST_CASE(optics_sign_carries_which_side_of_the_plane) {
    // The sign is not decoration: a gather uses it to decide whether to sample
    // in front of or behind the point.
    const DefocusLens lens{10.0f, 4.0f, 0.0f, 0.0f};
    CHECK(circle_of_confusion(lens, 4.0f) < 0.0f);
    CHECK(circle_of_confusion(lens, 25.0f) > 0.0f);
    // Zero exactly at the focus plane.
    CHECK_NEAR(circle_of_confusion(lens, 10.0f), 0.0f, 1.0e-7f);
    // The blur grows faster on the near side: a point at half the focus
    // distance is already at the aperture, while one at double is only half
    // of it.
    const DefocusLens pure{10.0f, 4.0f, 0.0f, 0.0f};
    CHECK_NEAR(defocus_radius(pure, 5.0f), 4.0f, 1e-4f);
    CHECK_NEAR(defocus_radius(pure, 20.0f), 2.0f, 1e-4f);
    CHECK(defocus_radius(pure, 5.0f) > defocus_radius(pure, 20.0f));
    // A lens focused at infinity defocuses nothing at all.
    CHECK_NEAR(circle_of_confusion(DefocusLens{0.0f, 4.0f, 0.0f, 0.0f}, 50.0f), 0.0f, 1.0e-9f);
}

TEST_CASE(optics_depth_blur_only_ever_adds) {
    // The atmospheric term defocuses what is infinitely far away, which the
    // thin-lens equation alone never does. It can only ever add to the far
    // field, never remove from the near.
    const DefocusLens plain{10.0f, 4.0f, 0.0f, 0.0f};
    const DefocusLens hazy{10.0f, 4.0f, 0.05f, 3.0f};
    for (f64 depth = 1.0; depth <= 5000.0; depth *= 1.7) {
        const f32 with = defocus_radius(hazy, static_cast<f32>(depth));
        const f32 without = defocus_radius(plain, static_cast<f32>(depth));
        CHECK(with >= without - 1.0e-5f);
    }
    // At infinite distance the atmospheric term is at its cap.
    const f32 cap_only = defocus_radius(hazy, 1.0e9f);
    // At infinite distance both terms are at their caps, and the total is
    // whichever is larger.
    CHECK_NEAR(cap_only, std::fmax(4.0f, 3.0f), 1e-4f);
    // The term is capped: a distant haze does not grow without bound.
    for (f64 depth = 100.0; depth <= 1.0e9; depth *= 4.0) {
        const f32 value = defocus_radius(hazy, static_cast<f32>(depth));
        CHECK(value <= std::fmax(4.0f, 3.0f) + 1.0e-4f);
    }
    // A zero rate is no atmospheric term at all.
    CHECK_NEAR(circle_of_confusion(DefocusLens{10.0f, 4.0f, 0.0f, 3.0f}, 1.0e9f), 4.0f, 1.0e-4f);
}

TEST_CASE(optics_blend_and_spill_are_bounded) {
    // In focus is no gather; fully blurred is the whole one.
    CHECK_NEAR(defocus_blend(0.0f, 8.0f), 0.0f, 1e-7f);
    CHECK_NEAR(defocus_blend(8.0f, 8.0f), 1.0f, 1e-7f);
    CHECK_NEAR(defocus_blend(2.0f, 8.0f), 0.25f, 1e-7f);
    // Over the maximum clamps rather than extrapolating.
    CHECK_NEAR(defocus_blend(80.0f, 8.0f), 1.0f, 1e-7f);
    // A negative CoC blends by magnitude, so the two sides agree.
    CHECK_NEAR(defocus_blend(-2.0f, 8.0f), defocus_blend(2.0f, 8.0f), 1e-7f);
    // A zero maximum is "no blur at all", not a division by zero.
    CHECK_NEAR(defocus_blend(5.0f, 0.0f), 0.0f, 1.0e-9f);
    // Spill is bounded, grows with the disc, and is zero for a point.
    CHECK_NEAR(defocus_spill(0.0f, 1.0f), 0.0f, 1e-7f);
    CHECK(defocus_spill(1.0f, 1.0f) > 0.0f);
    // Monotone in the disc, and bounded.
    f32 previous_spill = -1.0f;
    for (f32 radius = 0.25f; radius <= 8.0f; radius += 0.25f) {
        const f32 spill = defocus_spill(radius, 1.0f);
        CHECK(spill >= previous_spill);
        CHECK(spill <= 1.0f);
        previous_spill = spill;
    }
    // A much larger disc spills nearly everything.
    CHECK(defocus_spill(1.0e9f, 1.0f) > 0.9999f);
    // A fine sensor spills more of the same disc than a coarse one.
    CHECK(defocus_spill(2.0f, 0.5f) > defocus_spill(2.0f, 2.0f));

    CHECK(std::isfinite(defocus_spill(std::numeric_limits<f32>::quiet_NaN(), 1.0f)));
}

TEST_CASE(optics_is_deterministic_and_finite) {
    const DefocusLens lens{10.0f, 4.0f, 0.05f, 3.0f};
    for (f32 depth = -10.0f; depth <= 5000.0f; depth += 7.0f) {
        const f32 first = circle_of_confusion(lens, depth);
        for (u32 i = 0; i < 4u; ++i) {
            CHECK_NEAR(circle_of_confusion(lens, depth), first, 0.0f);
        }
        CHECK(std::isfinite(first));
        CHECK(defocus_radius(lens, depth) >= 0.0f);
        CHECK(std::isfinite(defocus_radius(lens, depth)));
        CHECK(std::isfinite(defocus_blend(first, 8.0f)));
    }
    // Degenerate and non-finite inputs stay finite.
    CHECK(std::isfinite(circle_of_confusion(DefocusLens{}, -100.0f)));
    CHECK(std::isfinite(
        circle_of_confusion(DefocusLens{std::numeric_limits<f32>::quiet_NaN(), 4.0f, 0.0f, 0.0f},
                            12.0f)));
    CHECK(std::isfinite(circle_of_confusion(DefocusLens{10.0f, 4.0f, 0.05f, 3.0f}, 0.0f)));
    CHECK_NEAR(defocus_radius(lens, 0.0f), 0.0f, 1e-9f);
    // A negative aperture does not invert the blur.
    CHECK_NEAR(circle_of_confusion(DefocusLens{10.0f, -4.0f, 0.0f, 0.0f}, 30.0f), 0.0f, 1e-9f);
}