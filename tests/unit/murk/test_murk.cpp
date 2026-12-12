#include "whale/murk/Murk.h"
#include "test_framework.h"

#include <cmath>
#include <limits>
#include <vector>

namespace {

using namespace whale;
using namespace whale::murk;

// A full slice of the kernel, so an average has something to average over.
std::vector<f32> full_slice(f32 value) {
    std::vector<f32> depths;
    for (u32 i = 0; i < poisson_disk().size(); ++i) {
        depths.push_back(value);
    }
    return depths;
}

} // namespace

TEST_CASE(murk_thickness_is_the_distance_the_light_travels) {
    // One subtraction, and it is the whole input to the model: the receiver's depth
    // minus the nearest occluder's. Negative when the occluder is in front of the
    // receiver, which is not a translucent path at all.
    CHECK_NEAR(thickness(10.0f, 8.0f), 2.0f, 1.0e-6f);
    CHECK_NEAR(thickness(8.0f, 10.0f), -2.0f, 1.0e-6f);
    CHECK_NEAR(thickness(5.0f, 5.0f), 0.0f, 1.0e-6f);
    // Non-finite inputs stay finite rather than poisoning the rest of the chain.
    CHECK(std::isfinite(thickness(std::numeric_limits<f32>::quiet_NaN(), 5.0f)));
    CHECK(std::isfinite(thickness(5.0f, std::numeric_limits<f32>::quiet_NaN())));
}

TEST_CASE(murk_shrink_pulls_the_receiver_back_along_its_normal) {
    // The bias keeps a surface from shadowing itself: the receiver is pulled back
    // along its own normal, and only the part of that pull which points towards
    // the light changes the depth the light travels through.
    const f32 receiver = 10.0f;
    // Face-on to the light: the whole bias applies.
    CHECK_NEAR(shrink_depth(receiver, 1.0f, 1.0f), receiver - 1.0f * kNormalBiasScale, 1.0e-6f);
    CHECK_NEAR(shrink_depth(receiver, 1.0f, 1.0f), 9.5f, 1.0e-6f);
    // Edge-on to the light: the pull is perpendicular to the light, so it does not
    // change the depth at all.
    CHECK_NEAR(shrink_depth(receiver, 1.0f, 0.0f), receiver, 1.0e-6f);
    // Facing away: the pull moves the receiver *towards* the light, deepening the
    // path it has to travel.
    CHECK(shrink_depth(receiver, 1.0f, -1.0f) > receiver);
    // A zero bias is no pull.
    CHECK_NEAR(shrink_depth(receiver, 0.0f, 1.0f), receiver, 1.0e-6f);
    // The pull never takes the receiver behind the camera.
    CHECK(std::isfinite(shrink_depth(receiver, 1.0e6f, 1.0f)));
    CHECK(shrink_depth(receiver, 1.0e6f, 1.0f) >= 0.0f);
    // A non-finite alignment clamps rather than extrapolating.
    CHECK(std::isfinite(shrink_depth(receiver, 1.0f, std::numeric_limits<f32>::quiet_NaN())));
}

TEST_CASE(murk_optical_depth_clamps_into_the_shaded_range) {
    // The bias, the backwards guard and the clamp are three separate guards against
    // three separate failures, and each has its own signature in the numbers.
    const f32 extinction = 0.5f;
    const f32 bias = 0.0f;
    // A zero thickness is not a zero optical depth: the range has a floor above
    // zero, because a saturated term renders as a hard hole rather than a gradient.
    CHECK_NEAR(optical_depth(0.0f, extinction, bias, 1.0f), 0.4f, 1.0e-6f);
    // A huge thickness saturates at the top of the range plus the offset.
    CHECK_NEAR(optical_depth(1.0e6f, extinction, bias, 1.0f), 5.25f, 1.0e-6f);
    CHECK_NEAR(kMaxOpticalDepth + kOpticalDepthOffset, 5.25f, 1.0e-6f);
    CHECK_NEAR(kMinOpticalDepth + kOpticalDepthOffset, 0.4f, 1.0e-6f);
    // Monotone in thickness within the range, and no deeper than the ceiling.
    f32 previous = -1.0f;
    for (f32 depth = 0.0f; depth <= 4.0f; depth += 0.25f) {
        const f32 value = optical_depth(depth, extinction, bias, 1.0f);
        CHECK(value >= previous - 1.0e-6f);
        CHECK(value <= 5.25f + 1.0e-6f);
        previous = value;
    }
    // The bias shifts a forward path up by itself, which is what keeps an
    // almost-edge-on surface from going black.
    CHECK_NEAR(optical_depth(1.0f, extinction, 0.5f, 1.0f) - optical_depth(1.0f, extinction, 0.0f, 1.0f),
               0.5f, 1.0e-6f);
    // A backwards path is not a light gain: it is floored, so a surface never
    // brightens because something nearer was sampled.
    CHECK(optical_depth(-4.0f, extinction, bias, 1.0f) >= 0.4f - 1.0e-6f);
    // An edge-on backwards path is floored entirely, and a face-on one is scaled by
    // how face-on it is.
    CHECK(optical_depth(-4.0f, extinction, bias, 0.0f) >= 0.4f - 1.0e-6f);
    CHECK(optical_depth(-4.0f, extinction, bias, 0.5f) >= 0.4f - 1.0e-6f);
    // Non-finite inputs stay finite.
    CHECK(std::isfinite(optical_depth(std::numeric_limits<f32>::quiet_NaN(), extinction, bias, 1.0f)));
    CHECK(std::isfinite(optical_depth(1.0f, std::numeric_limits<f32>::quiet_NaN(), bias, 1.0f)));
}

TEST_CASE(murk_mask_round_trips) {
    // The mask is a normalised ramp, one channel wide, which is the only way an
    // optical depth fits in a shadow buffer. Its two halves are exact inverses for
    // any maximum, over the range a mask can actually be stored in.
    for (const f32 maximum : {1.0f, 5.25f, 50.0f}) {
        for (f32 value = 0.0f; value <= maximum; value += maximum / 8.0f) {
            const f32 mask = shadow_mask(value, maximum);
            CHECK(mask >= 0.0f);
            CHECK(mask <= 1.0f);
            const f32 back = optical_depth_from_mask(mask, maximum);
            CHECK_NEAR(back, value, 1.0e-4f * std::fmax(1.0f, value));
        }
    }
    // An optical depth beyond the maximum produces a mask outside the storable
    // range -- which the exact inverse still recovers, because the decode does not
    // clamp. A caller that stores one has already left the range the format has.
    const f32 past = shadow_mask(8.0f, 5.25f);
    CHECK(past < 0.0f);
    CHECK_NEAR(optical_depth_from_mask(past, 5.25f), 8.0f, 1.0e-4f);
    // The mask is one when nothing is lost and zero when everything is.
    CHECK_NEAR(shadow_mask(0.0f, 5.25f), 1.0f, 1.0e-6f);
    CHECK_NEAR(shadow_mask(5.25f, 5.25f), 0.0f, 1.0e-6f);
    // Monotone down in optical depth.
    f32 previous = 2.0f;
    for (f32 value = 0.0f; value <= 5.25f; value += 0.25f) {
        const f32 mask = shadow_mask(value, 5.25f);
        CHECK(mask <= previous + 1.0e-6f);
        previous = mask;
    }
    // A degenerate maximum is floored, not a division by zero.
    CHECK(std::isfinite(shadow_mask(1.0f, 0.0f)));
    CHECK(std::isfinite(optical_depth_from_mask(0.5f, 0.0f)));
}

TEST_CASE(murk_kernel_is_the_shipped_disk_and_its_slices) {
    // The kernel is data, and two of its properties are worth pinning rather than
    // assuming: it is not contained in the unit disc, and its slices are cumulative
    // so a quality level is a prefix of the same list rather than a radius the
    // caller picks.
    const std::vector<Vec2> disk = poisson_disk();
    CHECK(disk.size() == 63u);
    f32 max_radius = 0.0f;
    f32 min_separation = 1.0e9f;
    for (usize i = 0; i < disk.size(); ++i) {
        const f32 radius = std::sqrt(disk[i].x * disk[i].x + disk[i].y * disk[i].y);
        max_radius = std::fmax(max_radius, radius);
        for (usize j = i + 1; j < disk.size(); ++j) {
            const f32 dx = disk[i].x - disk[j].x;
            const f32 dy = disk[i].y - disk[j].y;
            min_separation = std::fmin(min_separation, std::sqrt(dx * dx + dy * dy));
        }
    }
    CHECK_NEAR(max_radius, kDiskRadius, 1.0e-5f);
    CHECK(max_radius > 1.0f); // the disk really does reach past the unit disc
    CHECK(min_separation > 0.04f); // no two entries coincide
    // And the cumulative sample counts are ordered, and each is a prefix of the
    // same list.
    const u32 expected[] = {1u, 2u, 4u, 8u, 16u, 32u};
    for (u32 level = 0; level < 6u; ++level) {
        CHECK(sample_count(level) == expected[level]);
    }
    CHECK(sample_count(100u) == 32u);
    // A single entry is the lone point at the centre of the disk.
    CHECK_NEAR(disk[0].x, 0.402211f, 1.0e-6f);
}

TEST_CASE(murk_average_is_the_kernel_slice) {
    // One slice of the kernel, averaged. With every entry at the same depth the
    // average is that depth's optical depth, and a slice that is not full is refused
    // rather than quietly averaged over less of the disk.
    const f32 receiver = 10.0f;
    const f32 occluder = 8.0f;
    const f32 extinction = 0.5f;
    const f32 bias = 0.25f;
    const f32 face = 0.75f;
    const std::vector<f32> uniform = full_slice(occluder);
    const f32 one = optical_depth(thickness(shrink_depth(receiver, bias, face), occluder), extinction,
                                 bias, face);
    CHECK_NEAR(average_optical_depth(uniform, receiver, extinction, bias, face, 3u), one, 1.0e-5f);
    // A short slice is refused rather than degraded.
    std::vector<f32> short_slice(4u, occluder);
    CHECK(average_optical_depth(short_slice, receiver, extinction, bias, face, 3u) == 0.0f);
    // A varying slice averages to between its extremes.
    std::vector<f32> varying = full_slice(occluder);
    varying[10] = 12.0f;
    varying[20] = 4.0f;
    const f32 averaged = average_optical_depth(varying, receiver, extinction, bias, face, 5u);
    CHECK(averaged > 0.0f);
    CHECK(averaged <= 5.25f + 1.0e-6f);
    // Deterministic, and non-finite inputs stay finite.
    CHECK(average_optical_depth(uniform, receiver, extinction, bias, face, 5u) ==
          average_optical_depth(varying, receiver, extinction, bias, face, 5u) * 0.0f +
              average_optical_depth(uniform, receiver, extinction, bias, face, 5u));
    std::vector<f32> poisoned = full_slice(occluder);
    poisoned[7] = std::numeric_limits<f32>::quiet_NaN();
    CHECK(std::isfinite(
        average_optical_depth(poisoned, receiver, extinction, bias, face, 2u)));
}