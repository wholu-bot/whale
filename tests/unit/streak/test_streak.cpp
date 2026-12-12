#include "whale/streak/Streak.h"
#include "test_framework.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace {

using namespace whale;
using namespace whale::streak;

constexpr f64 kPiD = 3.14159265358979323846;

struct Lcg {
    u64 state = 0x9E3779B97F4A7C15ULL;
    f64 next() {
        state = state * 6364136223846793005ULL + 1442695040888963407ULL;
        return static_cast<f64>(state >> 11) * (1.0 / 9007199254740992.0);
    }
    void shuffle(std::vector<int>& values) {
        for (usize i = values.size(); i > 1; --i) {
            const usize j = static_cast<usize>(next() * static_cast<f64>(i));
            std::swap(values[i - 1], values[j < i ? j : i - 1]);
        }
    }
};

f64 oracle_relative_angle(f64 first, f64 second) {
    f64 difference = std::fabs(first - second);
    difference = std::fmod(difference, 2.0 * kPiD);
    return difference > kPiD ? 2.0 * kPiD - difference : difference;
}

PolarVelocity polar_of_degrees(f32 length, f64 degrees) {
    return {length, static_cast<f32>(degrees * kPiD / 180.0)};
}

bool polar_exact(const PolarVelocity& a, const PolarVelocity& b) {
    return a.length == b.length && a.angle == b.angle;
}

bool range_exact(const VelocityRange& a, const VelocityRange& b) {
    return polar_exact(a.max0, b.max0) && polar_exact(a.max1, b.max1) && polar_exact(a.min, b.min);
}

bool close_to(f32 actual, f64 expected, f64 tolerance) {
    return std::fabs(static_cast<f64>(actual) - expected) <= tolerance;
}

// The flattened polar form of one cartesian velocity, computed in double
// straight from the definition: sanitise, scale, length and angle, clamp.
struct OraclePolar {
    f64 length = 0.0;
    f64 angle = 0.0;
    f64 x = 0.0;
    f64 y = 0.0;
};

OraclePolar oracle_flatten(Vec2 velocity, f64 scale, f64 velocity_max) {
    const f64 x = std::isfinite(velocity.x) ? velocity.x : 0.0;
    const f64 y = std::isfinite(velocity.y) ? velocity.y : 0.0;
    const f64 limit = velocity_max > 0.0 && std::isfinite(velocity_max) ? velocity_max : 0.0;
    OraclePolar out;
    out.x = std::min(x * scale, 1.0e300);
    out.y = y * scale;
    // The clamped length is reported, the direction is the scaled vector's.
    const f64 raw = std::hypot(out.x, out.y);
    out.length = std::min(raw, limit);
    out.angle = raw > 0.0 ? std::atan2(out.y, out.x) : 0.0;
    if (raw > 0.0 && limit < raw) {
        out.x *= limit / raw;
        out.y *= limit / raw;
    }
    return out;
}

bool vec_near(Vec2 actual, const OraclePolar& expected, f64 tolerance) {
    return std::fabs(static_cast<f64>(actual.x) - expected.x) <= tolerance &&
           std::fabs(static_cast<f64>(actual.y) - expected.y) <= tolerance;
}

} // namespace

TEST_CASE(streak_cartesian_polar_round_trip_grid) {
    // Zero has angle 0 by the guard, and the round trip is exact there.
    const PolarVelocity zero = cartesian_to_polar(Vec2{0.0f, 0.0f});
    CHECK(zero.length == 0.0f);
    CHECK(zero.angle == 0.0f);
    const Vec2 zero_back = polar_to_cartesian(zero);
    CHECK(zero_back.x == 0.0f);
    CHECK(zero_back.y == 0.0f);

    // The whole grid of headings, at several scales.
    for (i32 ix = -20; ix <= 20; ++ix) {
        for (i32 iy = -20; iy <= 20; ++iy) {
            const Vec2 velocity{static_cast<f32>(ix) * 0.37f, static_cast<f32>(iy) * 0.53f};
            const PolarVelocity polar = cartesian_to_polar(velocity);
            const f64 oracle_length = std::hypot(static_cast<f64>(velocity.x),
                                                 static_cast<f64>(velocity.y));
            CHECK(std::isfinite(polar.length));
            CHECK(std::isfinite(polar.angle));
            CHECK(close_to(polar.length, oracle_length, 1.0e-5 * (1.0 + oracle_length)));
            if (oracle_length > 0.0) {
                const f64 oracle_angle = std::atan2(static_cast<f64>(velocity.y),
                                                    static_cast<f64>(velocity.x));
                CHECK(oracle_relative_angle(polar.angle, oracle_angle) <= 2.0e-6);
            }
            const Vec2 back = polar_to_cartesian(polar);
            const f64 tol = 1.0e-5 * (1.0 + oracle_length);
            CHECK(std::fabs(static_cast<f64>(back.x) - static_cast<f64>(velocity.x)) <= tol);
            CHECK(std::fabs(static_cast<f64>(back.y) - static_cast<f64>(velocity.y)) <= tol);
        }
    }

    // Very small and very large magnitudes keep the same relative accuracy.
    for (Vec2 velocity : {Vec2{1.0e-6f, 0.0f}, Vec2{0.0f, -2.0e-6f}, Vec2{1000.0f, -2000.0f},
                          Vec2{-12345.0f, 6789.0f}}) {
        const PolarVelocity polar = cartesian_to_polar(velocity);
        const Vec2 back = polar_to_cartesian(polar);
        const f64 oracle_length = std::hypot(static_cast<f64>(velocity.x),
                                             static_cast<f64>(velocity.y));
        const f64 tol = 1.0e-5 * (1.0 + oracle_length);
        CHECK(std::fabs(static_cast<f64>(back.x) - static_cast<f64>(velocity.x)) <= tol);
        CHECK(std::fabs(static_cast<f64>(back.y) - static_cast<f64>(velocity.y)) <= tol);
    }
}

TEST_CASE(streak_polar_cartesian_known_angles) {
    const f32 pi_f = static_cast<f32>(kPiD);
    CHECK_NEAR(polar_to_cartesian(PolarVelocity{2.0f, 0.0f}).x, 2.0, 1.0e-6);
    CHECK_NEAR(polar_to_cartesian(PolarVelocity{2.0f, 0.0f}).y, 0.0, 1.0e-6);
    CHECK_NEAR(polar_to_cartesian(PolarVelocity{2.0f, pi_f}).x, -2.0, 1.0e-5);
    CHECK_NEAR(polar_to_cartesian(PolarVelocity{2.0f, pi_f}).y, 0.0, 1.0e-5);
    CHECK_NEAR(polar_to_cartesian(PolarVelocity{3.0f, pi_f / 2.0f}).x, 0.0, 1.0e-5);
    CHECK_NEAR(polar_to_cartesian(PolarVelocity{3.0f, pi_f / 2.0f}).y, 3.0, 1.0e-5);
    // 30 degrees at length 4: (4 cos 30, 4 sin 30) = (2 sqrt(3), 2).
    const Vec2 thirty = polar_to_cartesian(polar_of_degrees(4.0f, 30.0));
    CHECK_NEAR(thirty.x, 3.4641016151377544, 1.0e-5);
    CHECK_NEAR(thirty.y, 2.0, 1.0e-5);
    // Zero length is the zero vector whatever the angle says.
    const Vec2 still = polar_to_cartesian(PolarVelocity{0.0f, 2.0f});
    CHECK(still.x == 0.0f);
    CHECK(still.y == 0.0f);
    // A negative length is read as given: back along the angle.
    const Vec2 backwards = polar_to_cartesian(PolarVelocity{-2.0f, 0.0f});
    CHECK_NEAR(backwards.x, -2.0, 1.0e-9);
    CHECK_NEAR(backwards.y, 0.0, 1.0e-9);
}

TEST_CASE(streak_polar_relative_angle_wrap_and_symmetry) {
    const f32 pi_f = static_cast<f32>(kPiD);
    CHECK_NEAR(polar_relative_angle(0.0f, 0.0f), 0.0, 1.0e-9);
    CHECK_NEAR(polar_relative_angle(0.0f, pi_f), kPiD, 1.0e-6);
    CHECK_NEAR(polar_relative_angle(1.0f, -1.0f), 2.0, 1.0e-6);
    // The seam: +pi and -pi are the same direction.
    CHECK_NEAR(polar_relative_angle(pi_f, -pi_f), 0.0, 1.0e-6);
    CHECK_NEAR(polar_relative_angle(-pi_f, pi_f), 0.0, 1.0e-6);
    const f32 near_pi = static_cast<f32>(kPiD - 0.01);
    const f32 near_minus_pi = static_cast<f32>(-(kPiD - 0.01));
    CHECK_NEAR(polar_relative_angle(near_pi, near_minus_pi), 0.02, 1.0e-5);
    // Angles outside [-pi, pi] fold onto the circle.
    CHECK_NEAR(polar_relative_angle(0.0f, static_cast<f32>(2.0 * kPiD)), 0.0, 1.0e-5);
    CHECK_NEAR(polar_relative_angle(0.0f, static_cast<f32>(1.5 * kPiD)), kPiD / 2.0, 1.0e-5);

    Lcg rng{};
    for (i32 i = 0; i < 20000; ++i) {
        const f32 a = static_cast<f32>((rng.next() * 2.0 - 1.0) * kPiD);
        const f32 b = static_cast<f32>((rng.next() * 2.0 - 1.0) * kPiD);
        const f32 rel = polar_relative_angle(a, b);
        CHECK(rel >= 0.0f);
        CHECK(rel <= pi_f);
        CHECK(rel == polar_relative_angle(b, a));
        CHECK(polar_relative_angle(a, a) == 0.0f);
        CHECK_NEAR(rel, oracle_relative_angle(a, b), 1.0e-6);
    }
}

TEST_CASE(streak_max_min_polar_by_length_and_ties) {
    const PolarVelocity short_way{2.0f, 0.3f};
    const PolarVelocity long_way{5.0f, -1.0f};
    CHECK(polar_exact(max_polar_velocity(short_way, long_way), long_way));
    CHECK(polar_exact(max_polar_velocity(long_way, short_way), long_way));
    CHECK(polar_exact(min_polar_velocity(short_way, long_way), short_way));
    CHECK(polar_exact(min_polar_velocity(long_way, short_way), short_way));
    CHECK(polar_exact(max_polar_velocity(short_way, long_way, PolarVelocity{3.0f, 2.0f}),
                      long_way));

    // Equal lengths: max keeps the second candidate, min keeps the first.
    const PolarVelocity tie_a{2.0f, 0.3f};
    const PolarVelocity tie_b{2.0f, -1.2f};
    CHECK(polar_exact(max_polar_velocity(tie_a, tie_b), tie_b));
    CHECK(polar_exact(max_polar_velocity(tie_b, tie_a), tie_a));
    CHECK(polar_exact(min_polar_velocity(tie_a, tie_b), tie_a));
    CHECK(polar_exact(min_polar_velocity(tie_b, tie_a), tie_b));
}

TEST_CASE(streak_min_max_length_polar_packed) {
    // Packed (min, max): the shorter min and the longer max win, slot by slot.
    const Vec4 first{1.0f, 0.1f, 5.0f, 0.5f};
    const Vec4 second{3.0f, -0.2f, 4.0f, 2.0f};
    const Vec4 merged = min_max_length_polar(first, second);
    CHECK(merged.x == 1.0f);
    CHECK(merged.y == 0.1f);
    CHECK(merged.z == 5.0f);
    CHECK(merged.w == 0.5f);

    const Vec4 merged_swapped = min_max_length_polar(second, first);
    CHECK(merged_swapped.x == 1.0f);
    CHECK(merged_swapped.z == 5.0f);

    // On ties both slots take the second packed pair.
    const Vec4 tie_first{1.0f, 0.3f, 5.0f, -0.4f};
    const Vec4 tie_second{1.0f, 1.1f, 5.0f, 2.2f};
    const Vec4 tie_merged = min_max_length_polar(tie_first, tie_second);
    CHECK(tie_merged.y == 1.1f);
    CHECK(tie_merged.w == 2.2f);
}

TEST_CASE(streak_setup_and_idempotent_reduce) {
    const PolarVelocity samples[] = {{0.0f, 0.0f}, {3.0f, 0.7f}, {10.0f, -2.9f}, {0.25f, 3.1f}};
    for (const PolarVelocity& value : samples) {
        const VelocityRange range = setup_polar_velocity_range(value);
        CHECK(polar_exact(range.max0, value));
        CHECK(polar_exact(range.min, value));
        CHECK(range.max1.length == 0.0f);
        CHECK(range.max1.angle == 0.0f);
        // Folding a velocity into itself changes nothing.
        CHECK(range_exact(reduce_polar_velocity_range(range, range), range));
    }
}

TEST_CASE(streak_reduce_commutative_distinct_lengths) {
    Lcg rng{};
    // Lengths are a shuffled 1..12, so no two candidates ever tie and the
    // merge must be order-independent exactly, slot for slot.
    for (i32 trial = 0; trial < 4000; ++trial) {
        std::vector<int> lengths{1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};
        rng.shuffle(lengths);
        auto slot = [&](usize index) {
            return PolarVelocity{static_cast<f32>(lengths[index]),
                                 static_cast<f32>((rng.next() * 2.0 - 1.0) * kPiD)};
        };
        VelocityRange a{slot(0), slot(1), slot(2)};
        VelocityRange b{slot(3), slot(4), slot(5)};
        CHECK(range_exact(reduce_polar_velocity_range(a, b), reduce_polar_velocity_range(b, a)));
    }

    // The pinned tie: equal longest lengths pointing apart. Both orders
    // report length 10 for both maxima; the angle of max0 is the second
    // operand's, which is the documented tie rule.
    const VelocityRange a = setup_polar_velocity_range(polar_of_degrees(10.0f, 0.0));
    const VelocityRange b = setup_polar_velocity_range(polar_of_degrees(10.0f, 90.0));
    const VelocityRange ab = reduce_polar_velocity_range(a, b);
    const VelocityRange ba = reduce_polar_velocity_range(b, a);
    CHECK(ab.max0.length == 10.0f);
    CHECK(ba.max0.length == 10.0f);
    CHECK(ab.max1.length == 10.0f);
    CHECK(ba.max1.length == 10.0f);
    CHECK(polar_exact(ab.max0, b.max0));
    CHECK(polar_exact(ba.max0, a.max0));
}

TEST_CASE(streak_reduce_second_direction_threshold) {
    const VelocityRange east = setup_polar_velocity_range(polar_of_degrees(10.0f, 0.0));
    // A second motion 90 degrees away is the second maximum.
    const VelocityRange far = reduce_polar_velocity_range(
        east, setup_polar_velocity_range(polar_of_degrees(8.0f, 90.0)));
    CHECK(polar_exact(far.max0, east.max0));
    CHECK(polar_exact(far.max1, polar_of_degrees(8.0f, 90.0)));
    CHECK(polar_exact(far.min, far.max1));
    // Opposite is as far as directions get.
    const VelocityRange opposite = reduce_polar_velocity_range(
        east, setup_polar_velocity_range(polar_of_degrees(8.0f, 180.0)));
    CHECK(polar_exact(opposite.max1, polar_of_degrees(8.0f, 180.0)));
    // 4 degrees is the same streak: no second maximum survives.
    const VelocityRange near = reduce_polar_velocity_range(
        east, setup_polar_velocity_range(polar_of_degrees(8.0f, 4.0)));
    CHECK(near.max1.length == 0.0f);
    CHECK(near.max1.angle == 0.0f);
    CHECK(polar_exact(near.min, polar_of_degrees(8.0f, 4.0)));
    // 6 degrees is a second streak.
    const VelocityRange past = reduce_polar_velocity_range(
        east, setup_polar_velocity_range(polar_of_degrees(8.0f, 6.0)));
    CHECK(polar_exact(past.max1, polar_of_degrees(8.0f, 6.0)));
    // Exactly at the gate the directions count as apart (the gate is a
    // strict less-than), so the shorter longest becomes the second maximum.
    const PolarVelocity at_gate{8.0f, k_same_direction_angle};
    const VelocityRange gated =
        reduce_polar_velocity_range(east, setup_polar_velocity_range(at_gate));
    CHECK(polar_exact(gated.max1, at_gate));
}

TEST_CASE(streak_reduce_chained_directions_grouping_pinned) {
    // Directions can chain across the 5-degree gate: b is 4 degrees from the
    // longest a, c is 8 degrees from a but 4 from b. Depending on which pair
    // merges first, c either survives as the second maximum or is forgotten
    // with b. This pins that grouping dependence as the semantics, while the
    // longest and shortest agree either way.
    const VelocityRange a = setup_polar_velocity_range(polar_of_degrees(10.0f, 0.0));
    const VelocityRange b = setup_polar_velocity_range(polar_of_degrees(9.0f, 4.0));
    const VelocityRange c = setup_polar_velocity_range(polar_of_degrees(5.0f, 8.0));

    const VelocityRange left = reduce_polar_velocity_range(reduce_polar_velocity_range(a, b), c);
    const VelocityRange right = reduce_polar_velocity_range(a, reduce_polar_velocity_range(b, c));
    CHECK(polar_exact(left.max1, c.max0));
    CHECK(right.max1.length == 0.0f);
    CHECK(polar_exact(left.max0, right.max0));
    CHECK(polar_exact(left.min, right.min));
    CHECK(polar_exact(left.max0, a.max0));
    CHECK(polar_exact(left.min, c.max0));
}

TEST_CASE(streak_flatten_scale_clamp_and_guards) {
    // (3, 4) scaled by 2 has length 10 in the direction of (3, 4).
    const PolarVelocity scaled = polar_velocity_for_flatten(Vec2{3.0f, 4.0f}, 2.0f, 100.0f);
    CHECK_NEAR(scaled.length, 10.0, 1.0e-5);
    CHECK_NEAR(scaled.angle, std::atan2(4.0, 3.0), 1.0e-6);
    // The clamp bites at velocity_max, keeping the direction.
    const PolarVelocity clamped = polar_velocity_for_flatten(Vec2{3.0f, 4.0f}, 2.0f, 6.0f);
    CHECK_NEAR(clamped.length, 6.0, 1.0e-6);
    CHECK_NEAR(clamped.angle, std::atan2(4.0, 3.0), 1.0e-6);
    // A zero velocity stays zero at any scale, and finite.
    const PolarVelocity still = polar_velocity_for_flatten(Vec2{0.0f, 0.0f}, 3.0f, 10.0f);
    CHECK(still.length == 0.0f);
    CHECK(still.angle == 0.0f);
    // A negative scale flips the direction, the length stays positive.
    const PolarVelocity flipped = polar_velocity_for_flatten(Vec2{1.0f, 0.0f}, -2.0f, 10.0f);
    CHECK_NEAR(flipped.length, 2.0, 1.0e-6);
    CHECK_NEAR(std::fabs(static_cast<f64>(flipped.angle)), kPiD, 1.0e-5);
    // Non-finite components read as zero, per component.
    const f32 nan = std::numeric_limits<f32>::quiet_NaN();
    const f32 inf = std::numeric_limits<f32>::infinity();
    const PolarVelocity nan_guarded = polar_velocity_for_flatten(Vec2{nan, 1.0f}, 1.0f, 10.0f);
    CHECK_NEAR(nan_guarded.length, 1.0, 1.0e-6);
    CHECK_NEAR(nan_guarded.angle, kPiD / 2.0, 1.0e-6);
    CHECK(polar_exact(polar_velocity_for_flatten(Vec2{inf, 0.0f}, 1.0f, 10.0f),
                      PolarVelocity{}));
    // A non-finite or negative limit reads as 0: nothing moves.
    CHECK(polar_velocity_for_flatten(Vec2{3.0f, 4.0f}, 1.0f, nan).length == 0.0f);
    CHECK(polar_velocity_for_flatten(Vec2{3.0f, 4.0f}, 1.0f, inf).length == 0.0f);
    CHECK(polar_velocity_for_flatten(Vec2{3.0f, 4.0f}, 1.0f, -5.0f).length == 0.0f);
    CHECK(polar_velocity_for_flatten(Vec2{3.0f, 4.0f}, nan, 10.0f).length == 0.0f);

    // Clamping before the fold preserves the tile's length ordering: the
    // lengths 1, 5, 100 clamp to a shortest of 1 and a longest of 32.
    const Vec2 tile[] = {{1.0f, 0.0f}, {5.0f, 0.0f}, {100.0f, 0.0f}};
    const VelocityRange range = velocity_range_for_tile(tile, 1.0f, 32.0f);
    CHECK_NEAR(range.min.length, 1.0, 1.0e-6);
    CHECK_NEAR(range.max0.length, 32.0, 1.0e-6);
    CHECK(range.min.length <= range.max0.length);
}

TEST_CASE(streak_tile_range_brute_force_containment) {
    Lcg rng{};

    // Uniform headings: the longest and shortest slots are the oracle's
    // extrema under every traversal order, and every clamped length lies
    // between them.
    for (i32 trial = 0; trial < 200; ++trial) {
        const usize count = 8;
        std::vector<int> order{0, 1, 2, 3, 4, 5, 6, 7};
        rng.shuffle(order);
        std::vector<Vec2> velocities;
        for (usize i = 0; i < count; ++i) {
            const f64 angle = (rng.next() * 2.0 - 1.0) * kPiD;
            const f64 length = static_cast<f64>(order[i] + 1) * 1.37;
            velocities.push_back(Vec2{static_cast<f32>(length * std::cos(angle)),
                                      static_cast<f32>(length * std::sin(angle))});
        }
        const f64 scale = 1.5;
        const f64 limit = 100.0; // above every scaled length: clamp inactive
        std::vector<OraclePolar> oracle;
        for (const Vec2& v : velocities) {
            oracle.push_back(oracle_flatten(v, scale, limit));
        }
        f64 lo = 1.0e300;
        f64 hi = -1.0;
        usize argmax = 0;
        usize argmin = 0;
        for (usize i = 0; i < count; ++i) {
            if (oracle[i].length < lo) {
                lo = oracle[i].length;
                argmin = i;
            }
            if (oracle[i].length > hi) {
                hi = oracle[i].length;
                argmax = i;
            }
        }
        for (i32 shuffle_round = 0; shuffle_round < 5; ++shuffle_round) {
            std::vector<Vec2> shuffled = velocities;
            std::vector<int> perm{0, 1, 2, 3, 4, 5, 6, 7};
            rng.shuffle(perm);
            for (usize i = 0; i < count; ++i) {
                shuffled[i] = velocities[static_cast<usize>(perm[i])];
            }
            const VelocityRange range =
                velocity_range_for_tile(shuffled, static_cast<f32>(scale),
                                        static_cast<f32>(limit));
            CHECK_NEAR(range.min.length, lo, 1.0e-4 * (1.0 + lo));
            CHECK_NEAR(range.max0.length, hi, 1.0e-4 * (1.0 + hi));
            CHECK(vec_near(polar_to_cartesian(range.max0), oracle[argmax],
                           1.0e-4 * (1.0 + hi)));
            CHECK(vec_near(polar_to_cartesian(range.min), oracle[argmin],
                           1.0e-4 * (1.0 + lo)));
            for (const OraclePolar& entry : oracle) {
                CHECK(entry.length >= static_cast<f64>(range.min.length) - 1.0e-4);
                CHECK(entry.length <= static_cast<f64>(range.max0.length) + 1.0e-4);
            }
        }
    }

    // Two well-separated direction clusters: the second maximum is the
    // longer cluster's longest member away from the dominant direction,
    // under every traversal order.
    for (i32 trial = 0; trial < 120; ++trial) {
        const usize count = 8;
        std::vector<int> order{0, 1, 2, 3, 4, 5, 6, 7};
        rng.shuffle(order);
        std::vector<Vec2> velocities;
        for (usize i = 0; i < count; ++i) {
            const f64 centre = (i % 2 == 0) ? 0.0 : kPiD / 2.0;
            const f64 angle = centre + (rng.next() - 0.5) * (2.0 * kPiD / 180.0);
            const f64 length = static_cast<f64>(order[i] + 1) * 1.13;
            velocities.push_back(Vec2{static_cast<f32>(length * std::cos(angle)),
                                      static_cast<f32>(length * std::sin(angle))});
        }
        const f64 scale = 1.0;
        std::vector<OraclePolar> oracle;
        for (const Vec2& v : velocities) {
            oracle.push_back(oracle_flatten(v, scale, 1.0e30));
        }
        usize argmax = 0;
        for (usize i = 1; i < count; ++i) {
            if (oracle[i].length > oracle[argmax].length) {
                argmax = i;
            }
        }
        f64 second = 0.0;
        usize argsecond = argmax;
        for (usize i = 0; i < count; ++i) {
            if (oracle_relative_angle(oracle[i].angle, oracle[argmax].angle) >=
                    static_cast<f64>(k_same_direction_angle) &&
                oracle[i].length > second) {
                second = oracle[i].length;
                argsecond = i;
            }
        }
        CHECK(second > 0.0);
        for (i32 shuffle_round = 0; shuffle_round < 5; ++shuffle_round) {
            std::vector<Vec2> shuffled = velocities;
            std::vector<int> perm{0, 1, 2, 3, 4, 5, 6, 7};
            rng.shuffle(perm);
            for (usize i = 0; i < count; ++i) {
                shuffled[i] = velocities[static_cast<usize>(perm[i])];
            }
            const VelocityRange range = velocity_range_for_tile(shuffled, 1.0f, 1.0e30f);
            CHECK_NEAR(range.max1.length, second, 1.0e-4 * (1.0 + second));
            CHECK(vec_near(polar_to_cartesian(range.max1), oracle[argsecond],
                           1.0e-4 * (1.0 + second)));
        }
    }

    // With the clamp active the extrema are the clamped oracle's extrema.
    for (i32 trial = 0; trial < 60; ++trial) {
        std::vector<Vec2> velocities;
        for (i32 i = 0; i < 6; ++i) {
            const f64 angle = (rng.next() * 2.0 - 1.0) * kPiD;
            const f64 length = 1.0 + rng.next() * 90.0;
            velocities.push_back(Vec2{static_cast<f32>(length * std::cos(angle)),
                                      static_cast<f32>(length * std::sin(angle))});
        }
        f64 lo = 1.0e300;
        f64 hi = -1.0;
        for (const Vec2& v : velocities) {
            const OraclePolar entry = oracle_flatten(v, 1.0, 32.0);
            lo = std::min(lo, entry.length);
            hi = std::max(hi, entry.length);
        }
        const VelocityRange range = velocity_range_for_tile(velocities, 1.0f, 32.0f);
        CHECK_NEAR(range.min.length, lo, 1.0e-4 * (1.0 + lo));
        CHECK_NEAR(range.max0.length, hi, 1.0e-4 * (1.0 + hi));
        CHECK(range.max0.length <= 32.0f);
    }
}

TEST_CASE(streak_range_conversions_slotwise) {
    // Conversion is slot by slot, with no re-reduction: a cartesian second
    // slot longer than the first stays longer in polar form.
    const CartesianVelocityRange cartesian{Vec2{3.0f, 4.0f}, Vec2{-1.0f, 2.0f},
                                           Vec2{0.5f, 0.0f}};
    const VelocityRange polar = cartesian_range_to_polar(cartesian);
    CHECK_NEAR(polar.max0.length, 5.0, 1.0e-5);
    CHECK_NEAR(polar.max0.angle, std::atan2(4.0, 3.0), 1.0e-6);
    CHECK_NEAR(polar.max1.length, std::sqrt(5.0), 1.0e-5);
    CHECK_NEAR(polar.min.length, 0.5, 1.0e-6);
    CHECK_NEAR(polar.min.angle, 0.0, 1.0e-9);

    const CartesianVelocityRange back = polar_range_to_cartesian(polar);
    CHECK_NEAR(back.max0.x, 3.0, 1.0e-5);
    CHECK_NEAR(back.max0.y, 4.0, 1.0e-5);
    CHECK_NEAR(back.max1.x, -1.0, 1.0e-5);
    CHECK_NEAR(back.max1.y, 2.0, 1.0e-5);
    CHECK_NEAR(back.min.x, 0.5, 1.0e-6);

    // A zero polar slot converts to the zero vector, and its angle is lost
    // on the way back: zero, angle 0.
    const VelocityRange with_zero{PolarVelocity{5.0f, 0.5f}, PolarVelocity{0.0f, 1.2f},
                                  PolarVelocity{1.0f, -0.5f}};
    const CartesianVelocityRange flat = polar_range_to_cartesian(with_zero);
    CHECK(flat.max1.x == 0.0f);
    CHECK(flat.max1.y == 0.0f);
    const VelocityRange round_trip = cartesian_range_to_polar(flat);
    CHECK(round_trip.max1.length == 0.0f);
    CHECK(round_trip.max1.angle == 0.0f);
    CHECK_NEAR(round_trip.max0.length, 5.0, 1.0e-5);
    CHECK_NEAR(round_trip.max0.angle, 0.5, 1.0e-6);
    CHECK_NEAR(round_trip.min.angle, -0.5, 1.0e-6);
}

TEST_CASE(streak_degenerate_and_empty_inputs) {
    const f32 nan = std::numeric_limits<f32>::quiet_NaN();
    const f32 inf = std::numeric_limits<f32>::infinity();

    const PolarVelocity from_bad = cartesian_to_polar(Vec2{nan, inf});
    CHECK(from_bad.length == 0.0f);
    CHECK(from_bad.angle == 0.0f);

    const Vec2 bad_cartesian = polar_to_cartesian(PolarVelocity{nan, nan});
    CHECK(bad_cartesian.x == 0.0f);
    CHECK(bad_cartesian.y == 0.0f);
    const Vec2 zero_with_bad_angle = polar_to_cartesian(PolarVelocity{0.0f, nan});
    CHECK(zero_with_bad_angle.x == 0.0f);
    CHECK(zero_with_bad_angle.y == 0.0f);
    const Vec2 inf_length = polar_to_cartesian(PolarVelocity{inf, 0.0f});
    CHECK(inf_length.x == 0.0f);
    CHECK(inf_length.y == 0.0f);
    const Vec2 inf_angle = polar_to_cartesian(PolarVelocity{5.0f, inf});
    CHECK_NEAR(inf_angle.x, 5.0, 1.0e-6);
    CHECK_NEAR(inf_angle.y, 0.0, 1.0e-6);

    // A non-finite angle reads as 0, so this is the angle from 0 to 0.5.
    CHECK_NEAR(polar_relative_angle(nan, 0.5f), 0.5, 1.0e-6);
    CHECK(polar_exact(max_polar_velocity(PolarVelocity{nan, 1.0f}, PolarVelocity{2.0f, 0.0f}),
                      PolarVelocity{2.0f, 0.0f}));
    CHECK(polar_exact(min_polar_velocity(PolarVelocity{nan, 1.0f}, PolarVelocity{2.0f, 0.0f}),
                      PolarVelocity{0.0f, 1.0f}));

    const VelocityRange bad_setup = setup_polar_velocity_range(PolarVelocity{nan, inf});
    CHECK(range_exact(bad_setup, VelocityRange{}));
    const VelocityRange zero_range = velocity_range_for_flatten(Vec2{0.0f, 0.0f}, 2.0f, 10.0f);
    CHECK(range_exact(zero_range, VelocityRange{}));
    CHECK(range_exact(reduce_polar_velocity_range(VelocityRange{}, VelocityRange{}),
                      VelocityRange{}));

    // An empty tile is the zero range; a tile of one is that velocity's range.
    const std::vector<Vec2> empty;
    CHECK(range_exact(velocity_range_for_tile(empty, 1.0f, 32.0f), VelocityRange{}));
    const Vec2 single[] = {{3.0f, 4.0f}};
    const VelocityRange one = velocity_range_for_tile(single, 1.0f, 100.0f);
    CHECK(polar_exact(one.max0, one.min));
    CHECK_NEAR(one.max0.length, 5.0, 1.0e-5);
    CHECK(one.max1.length == 0.0f);
}
