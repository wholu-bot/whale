#pragma once

// Moment: carrying a lobe of light across a rough interface as its first two
// moments -- a mean direction, an energy, and a variance.
//
// A layered surface is a stack of interfaces, and light crossing one of them
// does not stay a single ray: a sharp incoming direction leaves spread over a
// patch of directions, a spread patch leaves spread wider, and transmission
// through a tinted slab dims it without necessarily moving it. Carrying the
// full distribution through every layer of a stack is not an option at shading
// time, so this module carries the distribution's summary instead: where it
// points on average (`mean`), how much of it there is (`energy`, per colour
// channel), and how widely it spreads (`sigma`). Three numbers per lobe, and
// the operators below are the whole algebra of passing one through an
// interface:
//
//   * reflection against a rough interface keeps the side, mirrors the mean
//     over the normal, scales the energy by the interface's directional
//     albedo, and adds the interface's variance to the lobe's;
//   * refraction crosses to the other side, bends the mean by the refractive
//     index ratio, and likewise adds variance;
//   * transmission through a medium dims the energy by a Beer factor and
//     flips the mean to the far side, leaving the variance alone;
//   * weighting and horizontal mixing fade a lobe between two states, with
//     the mean renormalized after the fade so it stays a direction.
//
// The mean lives in the surface frame: its x and y are the projection of the
// main direction onto the surface plane, and its z is the component that
// completes it to a unit vector. Keeping the mean a unit vector is what makes
// the refraction arithmetic below well defined -- the refracted z is derived
// from the refracted projection, never carried across.
//
// Roughness and variance are two names for the spread, joined by a fitted
// curve: `sigma = r^1.1 / (1 - r^1.1)` for a perceptual roughness `r`, with
// its algebraic inverse. The curve is a fit to the lobe a rough GGX interface
// actually returns, not an identity -- the tests measure the sampled lobe
// against it and state the band the fit holds to. Variance is the quantity
// that adds across interfaces, which is the point of the curve: two rough
// layers in series spread the lobe by the sum of their variances, and the
// inverse curve reads the sum back as a roughness. Note the variance is
// unbounded -- it tends to infinity as roughness tends to one -- so it is a
// spread in slope-like terms, not a variance of direction components, which
// no distribution on the sphere could push past one.
//
// Conventions. A zero lobe (`null_lobe`) carries no energy, no variance and
// no mean direction. A Dirac lobe (`dirac_lobe`) is a single direction: unit
// energy in every channel and zero variance, the sharpest statement this
// representation can make. Non-finite inputs read as zero throughout, so a
// corrupt roughness degrades to a sharp lobe rather than poisoning the stack.
//
// Two points in the operators below are stated conventions of this module,
// chosen where the algebra alone does not settle the answer:
//
//   * The refracted mean's z is rebuilt from its projection with the opposite
//     sign of the incoming mean's z, and the refracted variance applies no
//     directional scaling: it is the incoming variance rescaled by the index
//     ratio plus the interface variance at full strength. A directional
//     scaling exists in the underlying theory, but it is unstable in sign
//     behaviour near the horizon and does not hold a single layer's roughness
//     range, so until that is understood this module scales nothing -- the
//     tests pin this convention, not a physical claim.
//
//   * Rebuilding a mean's z from its projection clamps the radicand at zero.
//     A projected mean longer than unit -- refraction past the critical
//     angle, a weight above one -- lands exactly on the horizon with its
//     projection untouched, rather than turning non-finite. A mean exactly on
//     the horizon likewise rebuilds to the positive side, so a horizontal
//     mean stays a unit vector instead of collapsing its z to zero; only the
//     zero mean itself stays zero.

#include "whale/core/Config.h"
#include "whale/math/Vec.h"

namespace whale::moment {

// A lobe of light summarized by its first two moments, in the surface frame.
//
// `mean` is the main direction: the x and y components are its projection
// onto the surface plane and z completes it to unit length. `energy` is the
// carried amount per channel. `sigma` is the variance -- the spread in the
// unbounded sense of `roughness_to_variance`, zero for a Dirac lobe.
struct LobeStatistic {
    Vec3 mean{};
    Vec3 energy{};
    f32 sigma = 0.0f;
};

// The variance a roughness spreads a lobe by: `r^1.1 / (1 - r^1.1)`, a fitted
// curve with the roughness clamped to [0, 0.999] so the variance stays
// finite. Zero roughness is a sharp interface (zero variance); the clamp
// bounds the variance of a fully rough one at about 908.
[[nodiscard]] f32 roughness_to_variance(f32 roughness);

// The inverse curve: the roughness whose fitted variance is `variance`,
// `(v / (1 + v))^(1/1.1)`. A non-positive variance reads as zero roughness.
[[nodiscard]] f32 variance_to_roughness(f32 variance);

// The empty lobe: no energy, no mean direction, no variance. The identity
// element for fading a lobe away.
[[nodiscard]] LobeStatistic null_lobe();

// A single sharp direction as a lobe: unit energy in every channel, the
// direction itself as the mean, zero variance. `direction` is a unit vector
// in the surface frame pointing the way the lobe travels.
[[nodiscard]] LobeStatistic dirac_lobe(const Vec3& direction);

// The same lobe facing the opposite way: the mean negated, energy and
// variance untouched. This turns a lobe expressed as an outgoing direction
// into one expressed as an incoming direction (or the reverse), which is the
// change of viewpoint a lobe needs when it is handed from one side of a
// surface to the other. Applying it twice is the identity.
[[nodiscard]] LobeStatistic opposite_lobe(const LobeStatistic& lobe);

// The lobe reflected off a rough interface: the energy scaled per channel by
// the interface's directional albedo `interface_fdg`, the mean mirrored over
// the surface normal (the projection negated, the normal component kept, so
// the lobe stays on the incoming side), and the interface's variance added
// to the lobe's. A Dirac lobe in and a sharp interface (`interface_roughness`
// zero) return the mirror direction at full albedo unchanged.
[[nodiscard]] LobeStatistic reflected_lobe(const LobeStatistic& incoming, const Vec3& interface_fdg,
                                           f32 interface_roughness);

// The lobe refracted through a rough interface: the energy scaled by what the
// interface does not reflect, the mean carried to the far side with its
// projection scaled by `interface_eta12` (the ratio of the incoming medium's
// refractive index to the outgoing one's) and its z rebuilt on the far side,
// and the variance rescaled by the index ratio with the interface variance
// added at full strength -- the no-directional-scaling convention stated in
// the module note above. A projection scaled past unit length (past the
// critical angle) lands on the horizon rather than turning non-finite.
//
// `interface_eta12` is expected positive; a non-positive value reads as one,
// the no-bend case.
[[nodiscard]] LobeStatistic refracted_lobe(const LobeStatistic& incoming, const Vec3& interface_fdg,
                                           f32 interface_roughness, f32 interface_eta12);

// The lobe transmitted straight through a medium of the given per-channel
// optical depth: the energy dimmed by `exp(-tau)` channel by channel (Beer
// attenuation), the mean flipped to the far side along the incoming
// direction, and the variance untouched -- a medium dims a lobe without
// spreading it. Zero optical depth flips the mean at full energy.
[[nodiscard]] LobeStatistic transmitted_lobe(const LobeStatistic& incoming,
                                             const Vec3& optical_depth);

// The lobe faded by `weight`: energy and variance scaled by the weight, and
// the mean's projection scaled with them, its z rebuilt so the mean stays a
// unit vector on the same side. Weight one is the lobe itself; weight zero
// is the null lobe's energy and variance with the mean left on its normal
// axis. The weight is a coverage fraction and is not clamped -- a weight
// above one extrapolates, and the rebuilt z then clamps at the horizon as
// described in the module note. Fading is a fade, not a mixture: the part
// that disappears is not replaced by a sharp lobe here.
[[nodiscard]] LobeStatistic weighted_lobe(const LobeStatistic& lobe, f32 weight);

// The horizontal mixture of two lobes at fraction `mix` from `first` to
// `second`: energy and variance lerped, the mean's projection lerped and its
// z rebuilt so the mean stays a unit vector on the side of the lerped mean.
// Mix zero and one return the two lobes (with their means renormalized onto
// the unit sphere). The mix is not clamped.
[[nodiscard]] LobeStatistic horizontal_mix_lobes(const LobeStatistic& first,
                                                 const LobeStatistic& second, f32 mix);

} // namespace whale::moment
