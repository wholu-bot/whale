#include "whale/murk/Murk.h"

#include <algorithm>
#include <cmath>

namespace whale::murk {
namespace {

// The shipped kernel, as data: 63 entries, the first a lone point and the rest in
// rings around it.
const Vec2 kPoissonDisk[] = {
    {0.402211f, 0.126575f},
    {0.297056f, 0.616830f},
    {0.298156f, -0.001704f},
    {0.019369f, 0.395482f},
    {-0.066918f, -0.367739f},
    {-0.955010f, 0.372377f},
    {0.800057f, 0.120602f},
    {-0.7494944f, 0.1827986f},
    {-0.8572887f, -0.4169083f},
    {-0.1087135f, -0.05238153f},
    {0.1045462f, 0.9657645f},
    {-0.0135659f, -0.698451f},
    {-0.4942278f, 0.7898396f},
    {0.7970678f, -0.4682421f},
    {0.8084122f, 0.533884f},
    {0.4036454f, -0.793536f},
    {0.3826454f, -0.2730118f},
    {-0.04124885f, -0.5971786f},
    {-0.3709261f, -0.9179904f},
    {-0.3795351f, -0.3353493f},
    {-0.3154466f, 0.1069074f},
    {-0.7671808f, -0.6143452f},
    {-0.4865215f, 0.6395131f},
    {0.2359872f, 0.1510548f},
    {0.03092861f, 0.7309022f},
    {-0.82846f, -0.1055831f},
    {-0.8732378f, 0.3034171f},
    {0.9268684f, -0.116035f},
    {0.6980102f, 0.3764873f},
    {0.8239923f, -0.515003f},
    {0.5084407f, 0.7533528f},
    {-0.975402f, -0.0711386f},
    {-0.920347f, -0.41142f},
    {-0.883908f, 0.217872f},
    {-0.884518f, 0.568041f},
    {-0.811945f, 0.90521f},
    {-0.792474f, -0.779962f},
    {-0.614856f, 0.386578f},
    {-0.580859f, -0.208777f},
    {-0.53795f, 0.716666f},
    {-0.515427f, 0.0899991f},
    {-0.454634f, -0.707938f},
    {-0.420942f, 0.991272f},
    {-0.261147f, 0.588488f},
    {-0.211219f, 0.114841f},
    {-0.146336f, -0.259194f},
    {-0.139439f, -0.888668f},
    {0.0116886f, 0.326395f},
    {0.0380566f, 0.625477f},
    {0.0625935f, -0.50853f},
    {0.125584f, 0.0469069f},
    {0.169469f, -0.997253f},
    {0.320597f, 0.291055f},
    {0.359172f, -0.633717f},
    {0.435713f, -0.250832f},
    {0.507797f, -0.916562f},
    {0.545763f, 0.730216f},
    {0.56859f, 0.11655f},
    {0.743156f, -0.505173f},
    {0.736442f, -0.189734f},
    {0.843562f, 0.357036f},
    {0.865413f, 0.763726f},
    {0.872005f, -0.927f},
};

constexpr u32 kPoissonCount = 63u;

// The cumulative sample counts a quality level averages over, in the same order as
// the kernel's rings.
const u32 kSampleCounts[] = {1u, 2u, 4u, 8u, 16u, 32u};
constexpr u32 kSampleLevels = sizeof(kSampleCounts) / sizeof(kSampleCounts[0]);

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 non_negative(f32 value) { return std::fmax(finite_or_zero(value), 0.0f); }

} // namespace

f32 thickness(f32 receiver_depth, f32 occluder_depth) {
    return finite_or_zero(receiver_depth) - finite_or_zero(occluder_depth);
}

f32 shrink_depth(f32 receiver_depth, f32 normal_bias, f32 light_dot_normal) {
    // Pull the receiver back along its own normal by the bias, and read that pull
    // in the light's direction: the projection is what changes the depth the light
    // has to travel through.
    const f32 offset = non_negative(normal_bias) * kNormalBiasScale;
    const f32 alignment = std::clamp(finite_or_zero(light_dot_normal), -1.0f, 1.0f);
    return std::fmax(finite_or_zero(receiver_depth) - offset * alignment, 0.0f);
}

f32 optical_depth(f32 thickness_value, f32 extinction, f32 normal_bias, f32 no_l) {
    const f32 distance = finite_or_zero(thickness_value);
    const f32 bias = non_negative(normal_bias);
    const f32 face = std::clamp(finite_or_zero(no_l), 0.0f, 1.0f);
    const f32 scaled = distance * non_negative(extinction);
    // A forward path is biased straight; a backwards one is scaled by how face-on
    // the surface is and floored, because a negative optical depth is a light gain.
    const f32 adjusted =
        distance > 0.0f ? scaled + bias : std::fmax(scaled * face + bias, 0.0f);
    // Clamped into the shaded range with a floor above zero, so a fully saturated
    // term is a deep shadow rather than a hard hole.
    return std::clamp(std::fabs(adjusted), kMinOpticalDepth, kMaxOpticalDepth) +
           kOpticalDepthOffset;
}

std::vector<Vec2> poisson_disk() {
    return std::vector<Vec2>(kPoissonDisk, kPoissonDisk + kPoissonCount);
}

u32 sample_count(u32 quality) {
    const u32 level = quality < kSampleLevels ? quality : kSampleLevels - 1u;
    return kSampleCounts[level];
}

f32 average_optical_depth(const std::vector<f32>& occluder_depths, f32 receiver_depth,
                          f32 extinction, f32 normal_bias, f32 no_l, u32 quality) {
    const u32 count = sample_count(quality);
    const u32 available = static_cast<u32>(occluder_depths.size());
    if (available < count || count == 0u) {
        // Without a full slice there is no average to take.
        return 0.0f;
    }
    const f32 shrunk = shrink_depth(receiver_depth, normal_bias, no_l);
    f32 total = 0.0f;
    for (u32 i = 0; i < count; ++i) {
        total += optical_depth(thickness(shrunk, occluder_depths[i]), extinction, normal_bias, no_l);
    }
    return total / static_cast<f32>(count);
}

f32 shadow_mask(f32 optical_depth_value, f32 max_optical_depth) {
    const f32 ceiling = std::fmax(finite_or_zero(max_optical_depth), 1.0e-6f);
    return 1.0f - non_negative(optical_depth_value) / ceiling;
}

f32 optical_depth_from_mask(f32 mask, f32 max_optical_depth) {
    // The exact inverse, with no clamp on the way back: clamping here would make a
    // mask that arrived out of the storable range unreadable, and the round trip is
    // the property the mask is for. A caller that stores one is responsible for
    // keeping it inside [0, 1] in the first place.
    const f32 ceiling = std::fmax(finite_or_zero(max_optical_depth), 1.0e-6f);
    return (1.0f - finite_or_zero(mask)) * ceiling;
}

} // namespace whale::murk