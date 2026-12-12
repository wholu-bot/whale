#pragma once

// Streak: a velocity range for a tile, kept in polar form.
//
// A motion-blur tile flatten that keeps only the longest velocity in the tile
// is right for the tile it was designed for -- one surface moving one way --
// and wrong for the tile that straddles an edge. There the longest vector
// belongs to the foreground, the background behind it moves some other way,
// and blurring the whole tile along the foreground vector smears the
// background along a streak it never travelled. The tile needs to remember
// more than its longest motion:
//
//   * `max0`, the longest velocity in the range;
//   * `max1`, the longest velocity whose direction is at least 5 degrees away
//     from `max0`'s -- the second motion a mixed tile is hiding, or zero when
//     every velocity in the range points essentially the same way;
//   * `min`, the shortest velocity in the range.
//
// Keeping the three in polar form -- a length and an angle -- is what makes
// the range cheap to merge: comparing two velocities is comparing their
// lengths, and telling whether two motions are really two directions is
// comparing their angles. Reducing two ranges is a handful of length
// comparisons, so a tile can fold its velocities one by one, or in any
// grouping, and arrive at the same three answers most of the time (see the
// grouping note on `reduce_polar_velocity_range`).
//
// Conventions. A `PolarVelocity` is a length and an angle in radians, taken
// in [-pi, pi]. A zero-length velocity has angle 0: a stationary texel has no
// direction, and 0 is the one the range algebra can compare for free.
// Lengths built by this module are never negative. A non-finite component
// reads as zero everywhere, so a corrupt velocity degrades towards a
// stationary one instead of poisoning the range it folds into. The range
// size is fixed at two maxima (`max0` and `max1`); there is no third slot.

#include "whale/core/Config.h"
#include "whale/math/Vec.h"

#include <span>

namespace whale::streak {

// Two motions count as the same direction when the angle between them is
// below this: 5 degrees, in radians. A second maximum closer than that to the
// first is the same streak, not a second one.
inline constexpr f32 k_same_direction_angle = static_cast<f32>(3.14159265358979323846 / 36.0);

// A velocity as a length and an angle in radians. `angle` lies in [-pi, pi]
// for velocities this module builds, and is 0 when `length` is 0.
struct PolarVelocity {
    f32 length = 0.0f;
    f32 angle = 0.0f;
};

// The polar velocity range of a set of velocities: the longest, the longest
// pointing at least `k_same_direction_angle` away from it (zero when there is
// none), and the shortest. `max1` is a length-and-angle pair like any other
// here, so a range converts slot by slot between polar and cartesian form.
struct VelocityRange {
    PolarVelocity max0{};
    PolarVelocity max1{};
    PolarVelocity min{};
};

// The cartesian form of the same three slots, for the code that stores a
// flattened tile as vectors again.
struct CartesianVelocityRange {
    Vec2 max0{};
    Vec2 max1{};
    Vec2 min{};
};

// A cartesian velocity in polar form: its length, and the angle of its
// direction. A zero velocity reads as length 0, angle 0, so converting a
// still texel never produces a non-finite angle.
[[nodiscard]] PolarVelocity cartesian_to_polar(Vec2 velocity);

// A polar velocity as a cartesian vector: `length` along `angle`. A zero
// length reads as the zero vector whatever the angle says. The length is
// read as given, so a negative length points back along the angle; ranges
// built by this module never carry one.
[[nodiscard]] Vec2 polar_to_cartesian(PolarVelocity velocity);

// The smaller angle between two directions, in [0, pi]. Directions pi apart
// are opposite (relative angle pi); directions at +pi and -pi are the same
// direction (relative angle 0), because the angle wraps at the seam. Angles
// outside [-pi, pi] are folded onto the circle first, so the result is always
// in range.
[[nodiscard]] f32 polar_relative_angle(f32 first_angle, f32 second_angle);

// The longer of two polar velocities. On an exact length tie the second
// candidate is kept, so the answer names a definite velocity rather than
// whichever one happened to be tested first.
[[nodiscard]] PolarVelocity max_polar_velocity(PolarVelocity first, PolarVelocity second);

// The longer of three polar velocities, by the same rule pairwise.
[[nodiscard]] PolarVelocity max_polar_velocity(PolarVelocity first, PolarVelocity second,
                                               PolarVelocity third);

// The shorter of two polar velocities. On an exact length tie the first
// candidate is kept.
[[nodiscard]] PolarVelocity min_polar_velocity(PolarVelocity first, PolarVelocity second);

// The packed form of a (min, max) pair of polar velocities: `first` and
// `second` each pack a minimum in `.xy` and a maximum
// in `.zw`, and the result packs the shorter minimum and the longer maximum
// the same way. Lengths are the `.x` of a minimum and the `.z` of a maximum.
[[nodiscard]] Vec4 min_max_length_polar(Vec4 first, Vec4 second);

// The range of a single polar velocity: it is at once the longest, the
// shortest, and -- there being no second direction yet -- not a second
// maximum at all, which reads as zero.
[[nodiscard]] VelocityRange setup_polar_velocity_range(PolarVelocity velocity);

// Merges two polar velocity ranges into the range of their union.
//
// The longest and the shortest merge by length alone. The second maximum
// merges by direction: when the two longest velocities point within
// `k_same_direction_angle` of each other they are the same streak, so the
// merged second maximum is the longer of the two existing second maxima;
// when they point apart, the shorter of the two longest is itself a
// candidate, because it is the longest velocity known to travel a different
// way from the merged longest.
//
// Merging is commutative whenever the candidates it compares differ in
// length; on an exact length tie the pick follows the operand order, as
// documented on `max_polar_velocity` and `min_polar_velocity`. It is not
// associative in general. Directions can chain across the 5-degree gate --
// one 4 degrees from the longest, a third 8 degrees from it but 4 from the
// second -- and whether the third survives as the second maximum depends on
// which ranges merged first, because a range that has forgotten its
// same-direction runner-up cannot recover it. Groupings that keep clusters
// of near-parallel directions together, as a tile reduction naturally does,
// are unaffected; the longest and shortest slots are grouping-independent
// either way.
[[nodiscard]] VelocityRange reduce_polar_velocity_range(const VelocityRange& first,
                                                        const VelocityRange& second);

// A cartesian range in polar form, slot by slot. The slots are converted as
// they stand -- no re-reduction -- so a cartesian range whose second slot is
// longer than its first stays that way in polar form.
[[nodiscard]] VelocityRange cartesian_range_to_polar(const CartesianVelocityRange& range);

// A polar range as cartesian vectors, slot by slot. A zero polar slot reads
// as the zero vector, whatever angle it carries.
[[nodiscard]] CartesianVelocityRange polar_range_to_cartesian(const VelocityRange& range);

// One velocity as a tile flatten consumes it: scaled by `scale`, read in
// polar form, and with its length clamped to `velocity_max`. The clamp is
// per velocity, before any range is built, so it preserves the ordering of
// lengths inside the range: the shortest and longest of a clamped tile are
// the clamp of its shortest and longest. A non-finite or negative
// `velocity_max` reads as 0, clamping every length to a still tile rather
// than letting a corrupt limit invert the range.
[[nodiscard]] PolarVelocity polar_velocity_for_flatten(Vec2 velocity, f32 scale, f32 velocity_max);

// The range of the single flattened velocity above.
[[nodiscard]] VelocityRange velocity_range_for_flatten(Vec2 velocity, f32 scale, f32 velocity_max);

// The polar velocity range of a tile's cartesian velocities, each one scaled
// and clamped as above and folded in the order given. An empty tile reads as
// the zero range -- all three slots zero -- which is the range of a tile in
// which nothing moves.
[[nodiscard]] VelocityRange velocity_range_for_tile(std::span<const Vec2> velocities, f32 scale,
                                                    f32 velocity_max);

} // namespace whale::streak
