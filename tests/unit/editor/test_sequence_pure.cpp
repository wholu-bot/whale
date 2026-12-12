// Direct oracles for the pure Sequence helpers named in Sequence.h:
// sequence_ticks_to_seconds, sequence_range_contains,
// sequence_channel_tangent, sequence_sample_transform and
// sequence_set_transform_interpolation.
//
// These cases deliberately avoid Scene/Sequencer: the helpers above are
// plain functions over SequenceChannel/SequenceTrack values, and every
// expected value below is derived by hand (tick arithmetic, half-open
// interval membership, finite differences over the authored keys, linear
// interpolation between two authored poses) rather than by re-running the
// code under test through a player.
#include "whale/editor/Sequence.h"
#include "test_framework.h"

#include <cmath>
#include <initializer_list>

using namespace whale;
using namespace whale::editor;

namespace {

SequenceChannel channel_of(std::initializer_list<SequenceScalarKey> keys) {
    SequenceChannel channel;
    channel.enabled = true;
    for (const SequenceScalarKey& key : keys) {
        channel.keys.push_back(key);
    }
    return channel;
}

SequenceScalarKey key(i64 tick, f32 value, SequenceInterpolation interpolation = SequenceInterpolation::Linear,
                      bool auto_tangent = true, f32 tangent = 0.0f) {
    return SequenceScalarKey{tick, value, interpolation, auto_tangent, tangent};
}

void add_key(SequenceTrack& track, SequenceTransformChannel channel, i64 tick, f32 value,
             SequenceInterpolation interpolation = SequenceInterpolation::Linear) {
    SequenceChannel& target = track.channels[static_cast<usize>(channel)];
    target.enabled = true;
    target.keys.push_back(key(tick, value, interpolation));
}

// Two authored poses over ticks [0, 1000], linear on every channel:
//   tick 0:    loc (0, 10, -5),  rot deg (0, 0, 0),   scale (1, 2, 4)
//   tick 1000: loc (10, 20, 15), rot deg (0, 90, 0),  scale (3, 4, 8)
SequenceTrack make_two_pose_track() {
    SequenceTrack track;
    track.id = 1;
    track.kind = SequenceTrackKind::Transform;
    const f32 first[9] = {0.0f, 10.0f, -5.0f, 0.0f, 0.0f, 0.0f, 1.0f, 2.0f, 4.0f};
    const f32 second[9] = {10.0f, 20.0f, 15.0f, 0.0f, 90.0f, 0.0f, 3.0f, 4.0f, 8.0f};
    for (usize index = 0; index < kSequenceTransformChannels; ++index) {
        const SequenceTransformChannel channel = static_cast<SequenceTransformChannel>(index);
        add_key(track, channel, 0, first[index]);
        add_key(track, channel, 1000, second[index]);
    }
    return track;
}

void check_pose(const Transform& pose, const Vec3& position, const Vec3& scale) {
    CHECK_NEAR(pose.position.x, position.x, 1.0e-4f);
    CHECK_NEAR(pose.position.y, position.y, 1.0e-4f);
    CHECK_NEAR(pose.position.z, position.z, 1.0e-4f);
    CHECK_NEAR(pose.scale.x, scale.x, 1.0e-4f);
    CHECK_NEAR(pose.scale.y, scale.y, 1.0e-4f);
    CHECK_NEAR(pose.scale.z, scale.z, 1.0e-4f);
}

} // namespace

TEST_CASE(sequence_pure_ticks_to_seconds_hand_oracle) {
    // Fixed 24 kHz tick rate: seconds = ticks / 24000, by hand.
    CHECK(kSequenceTickResolution == 24000);
    CHECK_NEAR(sequence_ticks_to_seconds(0), 0.0, 1.0e-12);
    CHECK_NEAR(sequence_ticks_to_seconds(24000), 1.0, 1.0e-12);
    CHECK_NEAR(sequence_ticks_to_seconds(12000), 0.5, 1.0e-12);
    CHECK_NEAR(sequence_ticks_to_seconds(6000), 0.25, 1.0e-12);
    CHECK_NEAR(sequence_ticks_to_seconds(5 * 24000), 5.0, 1.0e-12);
    CHECK_NEAR(sequence_ticks_to_seconds(-24000), -1.0, 1.0e-12);
    // One tick and an arbitrary tick, as an independent division oracle.
    CHECK_NEAR(sequence_ticks_to_seconds(1), 1.0 / 24000.0, 1.0e-12);
    CHECK_NEAR(sequence_ticks_to_seconds(12345), 12345.0 / 24000.0, 1.0e-12);
}

TEST_CASE(sequence_pure_range_contains_half_open_bounds) {
    // [start, end): start is inside, end is outside.
    CHECK(sequence_range_contains(0, 100, 0));
    CHECK(sequence_range_contains(0, 100, 99));
    CHECK(!sequence_range_contains(0, 100, 100));
    CHECK(!sequence_range_contains(0, 100, 101));
    CHECK(!sequence_range_contains(0, 100, -1));

    CHECK(sequence_range_contains(24000, 48000, 24000));
    CHECK(sequence_range_contains(24000, 48000, 47999));
    CHECK(!sequence_range_contains(24000, 48000, 48000));
    CHECK(!sequence_range_contains(24000, 48000, 23999));

    // Negative ranges follow the same half-open rule.
    CHECK(sequence_range_contains(-50, 0, -50));
    CHECK(sequence_range_contains(-50, 0, -1));
    CHECK(!sequence_range_contains(-50, 0, 0));

    // An empty or inverted range contains nothing.
    CHECK(!sequence_range_contains(100, 100, 100));
    CHECK(!sequence_range_contains(100, 50, 75));
    CHECK(!sequence_range_contains(100, 50, 100));
}

TEST_CASE(sequence_pure_channel_tangent_auto_finite_difference) {
    // Keys (0,0) (100,10) (300,70). Hand-derived slopes (value per tick):
    //   first:  one-sided  (10 - 0) / (100 - 0)   = 0.1
    //   middle: central    (70 - 0) / (300 - 0)   = 7/30
    //   last:   one-sided  (70 - 10) / (300 - 100) = 0.3
    const SequenceChannel channel =
        channel_of({key(0, 0.0f), key(100, 10.0f), key(300, 70.0f)});
    CHECK_NEAR(sequence_channel_tangent(channel, 0), 0.1f, 1.0e-6f);
    CHECK_NEAR(sequence_channel_tangent(channel, 1), 70.0f / 300.0f, 1.0e-6f);
    CHECK_NEAR(sequence_channel_tangent(channel, 1), 0.2333333f, 1.0e-6f);
    CHECK_NEAR(sequence_channel_tangent(channel, 2), 0.3f, 1.0e-6f);

    // The middle slope is the central difference, not either one-sided
    // slope: neighbours here are deliberately asymmetric in spacing and
    // value so the three candidate formulas all differ.
    const SequenceChannel uneven =
        channel_of({key(0, 0.0f), key(10, 100.0f), key(110, 110.0f)});
    CHECK_NEAR(sequence_channel_tangent(uneven, 0), 10.0f, 1.0e-5f);
    CHECK_NEAR(sequence_channel_tangent(uneven, 1), 1.0f, 1.0e-6f);
    CHECK_NEAR(sequence_channel_tangent(uneven, 2), 0.1f, 1.0e-6f);
}

TEST_CASE(sequence_pure_channel_tangent_explicit_and_guards) {
    // An explicit tangent is returned verbatim, at any index.
    const SequenceChannel explicit_channel = channel_of({
        key(0, 0.0f, SequenceInterpolation::Cubic, false, -1.25f),
        key(100, 10.0f, SequenceInterpolation::Cubic, false, 2.5f),
        key(300, 70.0f, SequenceInterpolation::Cubic, false, 0.0f),
    });
    CHECK_NEAR(sequence_channel_tangent(explicit_channel, 0), -1.25f, 1.0e-6f);
    CHECK_NEAR(sequence_channel_tangent(explicit_channel, 1), 2.5f, 1.0e-6f);
    CHECK_NEAR(sequence_channel_tangent(explicit_channel, 2), 0.0f, 1.0e-6f);

    // Guards: empty channel, single auto key, and out-of-range indices
    // all report a zero slope instead of reading neighbours.
    const SequenceChannel empty;
    CHECK_NEAR(sequence_channel_tangent(empty, 0), 0.0f, 1.0e-6f);
    const SequenceChannel single = channel_of({key(50, 3.0f)});
    CHECK_NEAR(sequence_channel_tangent(single, 0), 0.0f, 1.0e-6f);
    CHECK_NEAR(sequence_channel_tangent(single, 1), 0.0f, 1.0e-6f);
    CHECK_NEAR(sequence_channel_tangent(explicit_channel, 3), 0.0f, 1.0e-6f);
    CHECK_NEAR(sequence_channel_tangent(explicit_channel, 9999), 0.0f, 1.0e-6f);

    // Duplicate ticks must not divide by zero: the affected one-sided
    // slope is 0, while a central difference spanning distinct outer
    // ticks still uses those outer keys.
    const SequenceChannel dup_first =
        channel_of({key(100, 0.0f), key(100, 5.0f), key(200, 15.0f)});
    CHECK_NEAR(sequence_channel_tangent(dup_first, 0), 0.0f, 1.0e-6f);
    CHECK_NEAR(sequence_channel_tangent(dup_first, 1), 0.15f, 1.0e-6f);
    CHECK_NEAR(sequence_channel_tangent(dup_first, 2), 0.1f, 1.0e-6f);

    const SequenceChannel dup_last =
        channel_of({key(0, 0.0f), key(100, 10.0f), key(100, 20.0f)});
    CHECK_NEAR(sequence_channel_tangent(dup_last, 1), 0.2f, 1.0e-6f);
    CHECK_NEAR(sequence_channel_tangent(dup_last, 2), 0.0f, 1.0e-6f);
}

TEST_CASE(sequence_pure_sample_transform_endpoints_and_midpoint) {
    const SequenceTrack track = make_two_pose_track();

    // Both authored ends are reproduced exactly.
    const Transform first = sequence_sample_transform(track, 0);
    check_pose(first, Vec3{0.0f, 10.0f, -5.0f}, Vec3{1.0f, 2.0f, 4.0f});
    CHECK_NEAR(std::fabs(first.rotation.dot(Quat::identity())), 1.0f, 1.0e-4f);

    const Transform last = sequence_sample_transform(track, 1000);
    check_pose(last, Vec3{10.0f, 20.0f, 15.0f}, Vec3{3.0f, 4.0f, 8.0f});
    // 90 degrees of yaw about Y: q = (0, sin45, 0, cos45).
    const double half_turn = 3.14159265358979323846 / 4.0;
    CHECK_NEAR(last.rotation.x, 0.0f, 1.0e-4f);
    CHECK_NEAR(last.rotation.y, static_cast<f32>(std::sin(half_turn)), 1.0e-4f);
    CHECK_NEAR(last.rotation.z, 0.0f, 1.0e-4f);
    CHECK_NEAR(last.rotation.w, static_cast<f32>(std::cos(half_turn)), 1.0e-4f);

    // Linear midpoint (and quarter point) by hand: a + 0.5 * (b - a).
    const Transform midpoint = sequence_sample_transform(track, 500);
    check_pose(midpoint, Vec3{5.0f, 15.0f, 5.0f}, Vec3{2.0f, 3.0f, 6.0f});
    // 45 degrees of yaw about Y: q = (0, sin22.5, 0, cos22.5).
    const double quarter_turn = 3.14159265358979323846 / 8.0;
    CHECK_NEAR(midpoint.rotation.y, static_cast<f32>(std::sin(quarter_turn)), 1.0e-4f);
    CHECK_NEAR(midpoint.rotation.w, static_cast<f32>(std::cos(quarter_turn)), 1.0e-4f);

    const Transform quarter = sequence_sample_transform(track, 250);
    check_pose(quarter, Vec3{2.5f, 12.5f, 0.0f}, Vec3{1.5f, 2.5f, 5.0f});

    // Outside the keyed span the sample clamps to the nearest authored end.
    check_pose(sequence_sample_transform(track, -500), Vec3{0.0f, 10.0f, -5.0f},
               Vec3{1.0f, 2.0f, 4.0f});
    check_pose(sequence_sample_transform(track, 2000), Vec3{10.0f, 20.0f, 15.0f},
               Vec3{3.0f, 4.0f, 8.0f});
}

TEST_CASE(sequence_pure_set_transform_interpolation_contract) {
    SequenceTrack track = make_two_pose_track();

    // Setting tick 1000 changes only the keys at that tick, on every
    // channel: values, ticks and the tick-0 keys are untouched.
    sequence_set_transform_interpolation(track, 1000, SequenceInterpolation::Step);
    for (const SequenceChannel& channel : track.channels) {
        REQUIRE(channel.keys.size() == 2);
        CHECK(channel.keys[0].tick == 0);
        CHECK(channel.keys[0].interpolation == SequenceInterpolation::Linear);
        CHECK(channel.keys[1].tick == 1000);
        CHECK(channel.keys[1].interpolation == SequenceInterpolation::Step);
    }
    CHECK(sequence_transform_interpolation(track, 0) == SequenceInterpolation::Linear);
    CHECK(sequence_transform_interpolation(track, 1000) == SequenceInterpolation::Step);

    // Re-setting the same tick moves every channel together again.
    sequence_set_transform_interpolation(track, 1000, SequenceInterpolation::Cubic);
    CHECK(sequence_transform_interpolation(track, 1000) == SequenceInterpolation::Cubic);
    for (const SequenceChannel& channel : track.channels) {
        CHECK(channel.keys[1].interpolation == SequenceInterpolation::Cubic);
        CHECK(channel.keys[0].interpolation == SequenceInterpolation::Linear);
    }

    // A tick with no key is a no-op: nothing is created or re-moded, and
    // the getter falls back to Linear for the missing tick.
    sequence_set_transform_interpolation(track, 500, SequenceInterpolation::Step);
    for (const SequenceChannel& channel : track.channels) {
        REQUIRE(channel.keys.size() == 2);
        CHECK(channel.keys[0].interpolation == SequenceInterpolation::Linear);
        CHECK(channel.keys[1].interpolation == SequenceInterpolation::Cubic);
    }
    CHECK(sequence_transform_interpolation(track, 500) == SequenceInterpolation::Linear);

    // The mode change is observable through sampling: a Step segment
    // holds its first value, a Linear segment interpolates.
    SequenceTrack step_track;
    step_track.id = 2;
    step_track.kind = SequenceTrackKind::Transform;
    add_key(step_track, SequenceTransformChannel::LocationX, 0, 0.0f);
    add_key(step_track, SequenceTransformChannel::LocationX, 1000, 10.0f);
    CHECK_NEAR(sequence_sample_transform(step_track, 500).position.x, 5.0f, 1.0e-4f);
    sequence_set_transform_interpolation(step_track, 0, SequenceInterpolation::Step);
    CHECK_NEAR(sequence_sample_transform(step_track, 500).position.x, 0.0f, 1.0e-4f);
    CHECK_NEAR(sequence_sample_transform(step_track, 1000).position.x, 10.0f, 1.0e-4f);
    sequence_set_transform_interpolation(step_track, 0, SequenceInterpolation::Linear);
    CHECK_NEAR(sequence_sample_transform(step_track, 500).position.x, 5.0f, 1.0e-4f);

    // An empty track stays empty.
    SequenceTrack empty_track;
    sequence_set_transform_interpolation(empty_track, 0, SequenceInterpolation::Cubic);
    for (const SequenceChannel& channel : empty_track.channels) {
        CHECK(channel.keys.empty());
    }
}
