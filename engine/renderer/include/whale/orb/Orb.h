#pragma once

// Orb: a soft lobe of light on the sphere, and the algebra that moves it.
//
// A single direction is too sharp a description for most of the light a
// renderer actually carries. A cloudy sky, a rough reflection, the ambient
// term of a bent normal: all of them spread over a patch of directions, and
// all of them are cheaper to carry as one smooth bump than as a table. This
// module is that bump:
//
//     G(v) = amplitude * exp( sharpness * (axis . v - 1) )
//
// `axis` is the direction the lobe favours, `sharpness` says how tightly it
// gathers around that axis -- zero is a uniform lobe covering the whole
// sphere, and a sharpness of fifty is a narrow beam -- and `amplitude` is the
// height at the axis. The shape is the von Mises-Fisher bump on the sphere:
// rotationally symmetric, positive everywhere, and closed under the three
// operations a shading path reaches for most.
//
// The exact operations keep their closed forms. The integral over the sphere
// is `2*pi*amplitude/sharpness * (1 - exp(-2*sharpness))`; the product of two
// lobes is again a lobe, pointwise and exactly; and the integral of a product
// -- the dot product of two lobes -- is a closed form in the length of the
// summed sharpness vectors. Those three are the load-bearing identities, and
// the tests measure them against brute-force quadrature over the sphere.
//
// The other operations are fits, and they are honest about it. A sum of two
// lobes is not a lobe; it is replaced by the single lobe carrying the same
// total integral and the same first moment, recovered from that moment by an
// approximate inversion. In the measured configurations the integral is
// preserved to rounding and the first moment to within about two percent.
// Convolution with a kernel lobe is likewise a fit: it is exact at the peak,
// and for sharp lobes it tracks the true spherical convolution to a few
// percent of the local value, while broad lobes drift by more.
//
// Three named lobes cover the shapes a shading path asks for by name: the
// clamped cosine a Lambertian surface answers with, the hemisphere, and the
// occluded hemisphere of a bent normal. Each is a fit with a stated error,
// not a disguised identity.
//
// Conventions. `axis` is a unit vector and directions handed to `evaluate`
// are unit vectors; non-finite components read as zero rather than poisoning
// the result. A lobe is not required to be normalized unless a function's
// documentation says so.

#include "whale/core/Config.h"
#include "whale/math/Vec.h"

namespace whale::orb {

// A spherical lobe: `amplitude * exp(sharpness * (axis . v - 1))` over the
// unit sphere. The default lobe is zero everywhere.
struct Lobe {
    Vec3 axis{0.0f, 0.0f, 1.0f};
    f32 sharpness = 0.0f;
    f32 amplitude = 0.0f;
};

// The lobe's value in the given unit direction: the amplitude on its own
// axis, falling off exponentially with the cosine of the angle away from it.
[[nodiscard]] f32 evaluate(const Lobe& lobe, const Vec3& direction);

// The lobe's integral over the whole sphere, `2*pi*a/L * (1 - exp(-2L))`. A
// uniform lobe (sharpness zero) integrates to `4*pi*a`, which is the limit of
// the formula as the sharpness vanishes.
[[nodiscard]] f32 integral(const Lobe& lobe);

// The same lobe scaled to integrate to one. Only the amplitude changes, so a
// uniform lobe normalizes to the constant `1/(4*pi)` everywhere.
[[nodiscard]] Lobe normalized(const Lobe& lobe);

// The pointwise product of two lobes, which is exactly a lobe: the sharpness
// vectors add, and the product peaks along their sum. Two lobes of equal
// sharpness facing opposite ways multiply to a uniform lobe whose height is
// the product of the amplitudes dimmed by `exp(-2L)`.
[[nodiscard]] Lobe multiply(const Lobe& first, const Lobe& second);

// The integral of the pointwise product: how much the two lobes overlap,
// weighted by both heights. This is the product lobe's integral written
// without building the product.
[[nodiscard]] f32 dot(const Lobe& first, const Lobe& second);

// The first lobe blurred by the second, as a spherical convolution: the
// kernel is turned to face each direction in turn and integrated against the
// lobe, so only the kernel's sharpness and amplitude enter and the result
// keeps the first lobe's axis. The fit is exact at the peak; for sharp lobes
// it tracks the discrete convolution to a few percent, and its integral
// approaches the product of the two integrals as the lobes sharpen.
[[nodiscard]] Lobe convolve(const Lobe& lobe, const Lobe& kernel);

// The lobe carrying a given integral `value` and first moment `moment`, where
// the moment of a lobe is its integral-weighted mean direction -- a vector
// along the axis whose length lies in [0, 1): zero for a uniform lobe,
// approaching one as the lobe sharpens to a spike. The sharpness is recovered
// from the moment's length by an approximate inversion of the moment curve;
// the recovered moment of the result differs from the input by a few percent
// at most, and its integral is `value` exactly. A moment longer than unit --
// which no positive lobe can produce -- is clamped to the same spike limit
// rather than turning inside out. A zero moment gives the uniform lobe of
// height `value/(4*pi)`.
[[nodiscard]] Lobe from_moment(const Vec3& moment, f32 value);

// The sum of two lobes, replaced by the single lobe with the same integral
// and (to the inversion's accuracy) the same first moment, through the moment
// vectors of the two lobes. Equal opposing lobes sum to the uniform lobe of
// their combined integral.
[[nodiscard]] Lobe add(const Lobe& first, const Lobe& second);

// The lobe's angular radius, `sqrt(2/L)`: the half-angle of the cone that
// holds the bulk of a sharp lobe. A lobe with no positive sharpness has no
// such cone -- it covers everything -- and reads as a half-angle of pi, as
// does any lobe broad enough that the estimate would exceed it.
[[nodiscard]] f32 cone_angle(const Lobe& lobe);

// The response of a *normalized* lobe to a clamped cosine about `normal`:
// the integral of the lobe against `max(normal . v, 0)`. The closed form is a
// fitted curve in the cosine between the lobe's axis and the normal.
//
// The fit is made for sharp lobes. Measured against quadrature, its error
// stays within about 0.02 (the response itself lies in [0, 1]) for sharpness
// of roughly 1.5 and above, grows to about 0.11 for a lobe as broad as the
// hemisphere fit, and below that it leaves the physical range altogether --
// a sharpness of 0.5 already answers negatively at the peak. Broad lobes
// should be integrated against the cosine by quadrature instead. A lobe with
// no positive sharpness reads as the uniform limit, a quarter.
[[nodiscard]] f32 dot_cosine_lobe(const Lobe& lobe, const Vec3& normal);

// The clamped cosine about `normal` as a lobe: the fit that stays within
// about 0.17 of `max(normal . v, 0)` pointwise. Its integral over the sphere
// is about 3.398 against the clamped cosine's pi -- an eight percent excess
// that is the price of one exponential standing in for a function with a
// crease.
[[nodiscard]] Lobe clamped_cosine_lobe(const Vec3& normal);

// The hemisphere about `normal` as a lobe, normalized so its integral over
// the sphere is exactly `2*pi`. Pointwise it is a soft stand-in for the
// hemisphere's indicator: near a third of its peak at the rim, a fifth at the
// antipode.
[[nodiscard]] Lobe hemisphere_lobe(const Vec3& normal);

// The occluded hemisphere of a bent normal: a lobe about `bent_normal` whose
// cone narrows as the ambient occlusion `ambient_occlusion` drops from one
// (the open hemisphere) towards zero. The amplitude is held at the hemisphere
// lobe's amplitude at every occlusion, which carries one documented wrinkle:
// at full occlusion the fitted sharpness is 0.75 rather than the hemisphere
// lobe's 0.81, so the integral at `ambient_occlusion = 1` is about 6.572 --
// some 4.6 percent above the `2*pi` of the open hemisphere it is meant to
// stand in for -- and falls off from there as the cone narrows. An occlusion
// of zero (or below) is the zero lobe.
[[nodiscard]] Lobe bent_normal_ao_lobe(const Vec3& bent_normal, f32 ambient_occlusion);

} // namespace whale::orb
