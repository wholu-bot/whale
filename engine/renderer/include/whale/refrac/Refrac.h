#pragma once

// Refrac: light crossing a surface, and the depth it has to reach behind it.
//
// Two problems live side by side whenever a renderer draws something see-through.
//
// The first is the ray itself. Snell's law says a ray entering a denser medium
// bends toward the surface's normal, by a ratio of the two indices of
// refraction. Doing that as a *vector* rather than a screen-space offset is
// what keeps the bend correct at grazing angles, where a screen-space offset
// runs out. There is one case the law cannot satisfy: when the bend would be
// past ninety degrees the ray cannot leave at all, and it reflects instead.
// That total internal reflection is not an error to be smoothed over; it is
// what makes the far side of a water surface mirror the sky at a grazing angle.
//
// The second problem is which depth to bend toward. A refraction pass samples
// what is behind the surface, and what is behind it is a full scene: the fish
// *and* the rock it is swimming in front of. Taking the nearest sample is
// wrong, because then the rock's edge smears across the water. Taking the
// farthest is wrong too. The reconstruction here keeps a tap only when it lies
// at or behind the refractive surface, with a tolerance that scales by how
// fast the surface's own depth changes, and it normalizes what survives. A tap
// that describes something in front of the surface is not "less valid"; it is
// describing a different object.
//
// Everything is graphics-independent: the Snell relation, the total internal
// reflection condition, and the mask's tolerance can be pinned by tests without
// a device.

#include "whale/core/Config.h"
#include "whale/math/Vec.h"

#include <array>

namespace whale::refrac {

// ---------------------------------------------------------------------------------------------
// The ray
// ---------------------------------------------------------------------------------------------

struct RefractResult {
    Vec3 direction{0.0f, 0.0f, 1.0f};
    // True when the ray could not cross and was reflected instead. The caller
    // must not blend twice: the returned direction is already the reflected one.
    bool total_internal_reflection = false;
};

// Refracts `incident` through a surface with unit `normal`. `eta` is the
// relative index, the ratio of the incident medium's index to the transmitted
// medium's; one is no refraction, below one is entering a denser medium. Both
// vectors are normalized internally, and a degenerate input reflects back along
// the incident direction rather than producing a non-finite one.
[[nodiscard]] RefractResult refract(const Vec3& incident, const Vec3& normal, f32 eta);

// Mirrors `incident` about `normal`. Split out because every total-internal
// reflection path needs it and it is the fallback for a degenerate refract.
[[nodiscard]] Vec3 reflect(const Vec3& incident, const Vec3& normal);

// Whether a ray at `cosine` of incidence on a surface can cross at `eta`, which
// is what lets a caller decide before it commits to a refraction path.
[[nodiscard]] bool can_refract(f32 cosine, f32 eta);

// ---------------------------------------------------------------------------------------------
// The reconstruction
// ---------------------------------------------------------------------------------------------

// Four gathered depths from one refraction texel, in the order the weights
// below are written. Keeping the order caller-defined is deliberate: GPU
// texture-gather channels are ordered by platform convention, and this kernel
// should not have to know which one it is running on.
struct DepthGather {
    std::array<f32, 4> scene_depth{};
    // One bit per tap: is this texel a see-through surface? A non-water tap can
    // still be geometrically behind the surface, and this is the only channel
    // that knows.
    std::array<bool, 4> is_refractive{};

    [[nodiscard]] f32& depth(usize index) { return scene_depth[index]; }
    [[nodiscard]] f32 depth(usize index) const { return scene_depth[index]; }
};

struct BilateralResult {
    // The reconstructed depth behind the surface, and the weights that made it.
    f32 scene_depth = 0.0f;
    std::array<f32, 4> weights{};
    // True when no tap was usable. The caller should treat this as "no depth
    // behind the surface", not as "zero depth".
    bool valid = false;
};

// Reconstructs the depth behind a refractive surface.
//
// `texel` is the fractional texel position minus the texel centre, so a sample
// exactly on a centre is (0, 0) and one on the far edge is near (1, 1); the
// standard bilinear weights follow from it. `surface_depth` is the eye distance
// to the refractive surface itself, and `tolerance` is how far in front of it a
// tap may sit before it counts as a different object. A tolerance of zero is a
// hard cutoff.
[[nodiscard]] BilateralResult bilateral_depth(const DepthGather& gather, Vec2 texel,
                                             f32 surface_depth, f32 tolerance);

// The tolerance implied by how fast the surface's own depth changes across the
// screen, which is what lets the filter accept the near edge of a wave without
// accepting the cliff behind it.
[[nodiscard]] f32 bilateral_tolerance(f32 depth_slope_x, f32 depth_slope_y);

} // namespace whale::refrac