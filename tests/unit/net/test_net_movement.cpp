#include "whale/net/NetMovement.h"

#include "test_framework.h"

#include <cmath>
#include <string>
#include <vector>

// Direct pure-helper and extended-codec tests for NetMovement, complementing
// test_net_prediction.cpp, which exercises the legacy codecs through the
// prediction client/server and a Jolt-backed motor.
//
// Oracles are hand-computed from the documented contracts:
//   * command_pitch_deg: pitch is hundredths of a degree (NetMovement.h:79,
//     NetMovement.cpp:175-177), so the result is pitch * 0.01.
//   * shortest_angle_deg: signed a - b wrapped into [-180, 180]
//     (NetMovement.h:118-119, NetMovement.cpp:183-191).
//   * move_reject_reason_name: snake_case table (NetMovement.cpp:95-109),
//     "unknown" outside the enumerated range.
//   * decode_move_command_extended / decode_move_bundle_extended: legacy
//     bytes are accepted as-is (extension fields zero); an opted-in command
//     appends a 9-byte tail (u64 action_id + u8 replay flag) and bundles
//     append one tail per command (NetMovement.cpp:439,444-593). Legacy
//     decoders reject the extended form as trailing bytes.
//   * write_character_state / read_character_state: fixed 39-byte quantized
//     layout -- 3x i32 position at 1/1024 m, 4x i16 rotation at 1/32767,
//     3x i16 velocity at 1/64 m/s, 3x i16 normal at 1/16384, 3x i16 ground
//     velocity at 1/64 m/s, u8 ground flags (NetMovement.cpp:304-394).
//     Round-trip error is therefore bounded by half a quantum per field.

namespace {

using namespace whale;
using namespace whale::net;

constexpr f32 kTolerance = 1.0e-4f;

MoveCommand command_for(u32 seq) {
    MoveCommand command;
    command.seq = seq;
    command.move_x = -37;
    command.move_z = 64;
    command.yaw = 0x1234u;
    command.pitch = -4550;
    command.buttons = kMoveButtonJump | kMoveButtonSprint;
    command.dt_ticks = 3;
    return command;
}

void check_command_equal(const MoveCommand& actual, const MoveCommand& expected) {
    CHECK(actual.seq == expected.seq);
    CHECK(actual.move_x == expected.move_x);
    CHECK(actual.move_z == expected.move_z);
    CHECK(actual.yaw == expected.yaw);
    CHECK(actual.pitch == expected.pitch);
    CHECK(actual.buttons == expected.buttons);
    CHECK(actual.dt_ticks == expected.dt_ticks);
    CHECK(actual.action_id == expected.action_id);
    CHECK(actual.replay_unconfirmed == expected.replay_unconfirmed);
}

physics::CharacterState sample_state() {
    physics::CharacterState state;
    state.position = Vec3{1.234f, -2.345f, -3.456f};
    state.rotation = Quat::from_axis_angle(Vec3::unit_y(), 37.5f * 0.017453292f);
    state.linear_velocity = Vec3{5.51f, -2.26f, 0.13f};
    state.ground_normal = Vec3{0.0f, 1.0f, 0.0f};
    state.ground_velocity = Vec3{0.51f, 0.0f, -0.26f};
    state.ground = physics::GroundState::OnGround;
    state.supported = true;
    state.on_ground = true;
    return state;
}

bool read_state_exact(const std::vector<u8>& bytes, physics::CharacterState& state) {
    BitReader reader(bytes);
    return read_character_state(reader, state) && reader.at_end();
}

} // namespace

TEST_CASE(net_movement_command_pitch_deg_hand_computed) {
    const struct {
        i16 pitch;
        f32 expected_deg;
    } cases[] = {
        {0, 0.0f},      {1, 0.01f},    {-1, -0.01f},   {123, 1.23f},
        {-4550, -45.5f}, {4500, 45.0f}, {9000, 90.0f}, {-9000, -90.0f},
    };
    for (const auto& test_case : cases) {
        MoveCommand command = command_for(1u);
        command.pitch = test_case.pitch;
        CHECK_NEAR(command_pitch_deg(command), test_case.expected_deg, 1.0e-3f);
    }

    // make_move_command quantizes degrees to hundredths and clamps to
    // [-90, 90] degrees before scaling, so pitch input round-trips through
    // command_pitch_deg at the clamp bounds too.
    const auto positive = make_move_command(2u, [] {
        MoveInput input;
        input.pitch_deg = 135.0f;
        return input;
    }());
    REQUIRE(positive.has_value());
    CHECK(positive->pitch == 9000);
    CHECK_NEAR(command_pitch_deg(*positive), 90.0f, kTolerance);

    const auto negative = make_move_command(3u, [] {
        MoveInput input;
        input.pitch_deg = -45.25f;
        return input;
    }());
    REQUIRE(negative.has_value());
    CHECK(negative->pitch == -4525);
    CHECK_NEAR(command_pitch_deg(*negative), -45.25f, 1.0e-3f);
}

TEST_CASE(net_movement_shortest_angle_deg_hand_computed) {
    const struct {
        f32 a;
        f32 b;
        f32 expected;
    } cases[] = {
        {0.0f, 0.0f, 0.0f},
        {45.0f, 45.0f, 0.0f},
        {90.0f, 0.0f, 90.0f},
        {10.0f, 350.0f, 20.0f},    // -340 wraps up by one turn.
        {350.0f, 10.0f, -20.0f},   // +340 wraps down by one turn.
        {179.0f, 0.0f, 179.0f},
        {180.0f, 0.0f, 180.0f},    // Boundary stays at +180 (not > 180).
        {-180.0f, 0.0f, -180.0f},  // Boundary stays at -180 (not < -180).
        {181.0f, 0.0f, -179.0f},
        {-181.0f, 0.0f, 179.0f},
        {360.0f, 0.0f, 0.0f},
        {540.0f, 0.0f, 180.0f},  // One turn plus the +180 boundary.
        {721.0f, 0.0f, 1.0f},    // Two full turns plus one degree.
        {-721.0f, 0.0f, -1.0f},
        {90.5f, -90.5f, -179.0f},             // 181 wraps to -179.
        {1'000'000.0f, 0.0f, -80.0f},         // 2777 turns (999720) leave 280 -> -80.
    };
    for (const auto& test_case : cases) {
        const f32 result = shortest_angle_deg(test_case.a, test_case.b);
        CHECK_NEAR(result, test_case.expected, 1.0e-3f);
        CHECK(result >= -180.0f && result <= 180.0f);
    }

    // Antisymmetry away from the +-180 boundary, where the sign is ambiguous.
    CHECK_NEAR(shortest_angle_deg(30.0f, 200.0f), -shortest_angle_deg(200.0f, 30.0f),
               kTolerance);
}

TEST_CASE(net_movement_reject_reason_name_table) {
    const struct {
        MoveRejectReason reason;
        const char* expected;
    } cases[] = {
        {MoveRejectReason::None, "none"},
        {MoveRejectReason::NonFiniteInput, "non_finite_input"},
        {MoveRejectReason::BadSequence, "bad_sequence"},
        {MoveRejectReason::BadDtTicks, "bad_dt_ticks"},
        {MoveRejectReason::MagnitudeTooLarge, "magnitude_too_large"},
        {MoveRejectReason::UnknownPlayer, "unknown_player"},
        {MoveRejectReason::QueueFull, "queue_full"},
        {MoveRejectReason::RateLimited, "rate_limited"},
        {MoveRejectReason::JumpNotGrounded, "jump_not_grounded"},
        {MoveRejectReason::MalformedBundle, "malformed_bundle"},
    };
    for (const auto& test_case : cases) {
        CHECK(std::string(move_reject_reason_name(test_case.reason)) == test_case.expected);
    }
    // Every enumerated name is distinct, so log lines stay unambiguous.
    for (const auto& lhs : cases) {
        for (const auto& rhs : cases) {
            if (&lhs != &rhs) {
                CHECK(std::string(move_reject_reason_name(lhs.reason)) !=
                      move_reject_reason_name(rhs.reason));
            }
        }
    }
    CHECK(std::string(move_reject_reason_name(static_cast<MoveRejectReason>(250u))) ==
          "unknown");
}

TEST_CASE(net_movement_decode_command_extended_round_trip) {
    const struct {
        u64 action_id;
        bool replay_unconfirmed;
        usize expected_size;
    } shapes[] = {
        {0u, false, kMoveCommandBytes},                    // Legacy form, no tail.
        {0xDEADBEEF55331122ull, false, kMoveCommandBytes + 9u},  // Action id only.
        {0u, true, kMoveCommandBytes + 9u},                      // Replay flag only.
        {42u, true, kMoveCommandBytes + 9u},                     // Both opt-ins.
    };
    for (const auto& shape : shapes) {
        MoveCommand command = command_for(7u);
        command.action_id = shape.action_id;
        command.replay_unconfirmed = shape.replay_unconfirmed;

        const std::vector<u8> bytes = encode_move_command_extended(command);
        CHECK(bytes.size() == shape.expected_size);
        if (shape.action_id == 0u && !shape.replay_unconfirmed) {
            CHECK(bytes == encode_move_command(command));
        }

        MoveCommand decoded;
        REQUIRE(decode_move_command_extended(bytes, decoded));
        check_command_equal(decoded, command);

        if (bytes.size() > kMoveCommandBytes) {
            // The legacy decoder rejects the extended form as trailing bytes.
            CHECK(!decode_move_command(bytes, decoded));

            std::vector<u8> bad_flag = bytes;
            bad_flag.back() = 2u;  // Replay flag must be 0 or 1.
            CHECK(!decode_move_command_extended(bad_flag, decoded));

            std::vector<u8> partial_tail(bytes.begin(), bytes.end() - 1);
            CHECK(!decode_move_command_extended(partial_tail, decoded));
        }
    }

    // A partial tail after a legacy command is malformed, as is any prefix
    // shorter than the 13-byte legacy command itself.
    std::vector<u8> partial_tail = encode_move_command(command_for(9u));
    partial_tail.insert(partial_tail.end(), {1u, 2u, 3u, 4u, 5u});
    MoveCommand decoded;
    CHECK(!decode_move_command_extended(partial_tail, decoded));

    const std::vector<u8> legacy = encode_move_command(command_for(9u));
    const std::vector<u8> truncated(legacy.begin(), legacy.end() - 1);
    CHECK(!decode_move_command_extended(truncated, decoded));
    CHECK(!decode_move_command_extended(std::span<const u8>{}, decoded));
}

TEST_CASE(net_movement_decode_bundle_extended_round_trip) {
    std::vector<MoveCommand> commands{command_for(10u), command_for(11u), command_for(12u)};
    commands[0].action_id = 100u;
    commands[2].replay_unconfirmed = true;

    const std::vector<u8> bytes = encode_move_bundle_extended(commands);
    // 1 count byte + 3 x 13-byte commands + 3 x 9-byte extension tails: the
    // tail block is written for every command once any command opts in.
    CHECK(bytes.size() == 1u + 3u * kMoveCommandBytes + 3u * 9u);
    CHECK(bytes[0] == 3u);

    std::vector<MoveCommand> decoded;
    REQUIRE(decode_move_bundle_extended(bytes, decoded));
    REQUIRE(decoded.size() == commands.size());
    for (usize index = 0; index < commands.size(); ++index) {
        check_command_equal(decoded[index], commands[index]);
    }

    // The legacy bundle decoder rejects the extended payload (trailing tails).
    CHECK(!decode_move_bundle(bytes, decoded));
    CHECK(decoded.empty());

    // All-legacy bundles are byte-identical and decode with zeroed extensions.
    const std::vector<MoveCommand> legacy_commands{command_for(20u), command_for(21u)};
    CHECK(encode_move_bundle_extended(legacy_commands) == encode_move_bundle(legacy_commands));
    REQUIRE(decode_move_bundle_extended(encode_move_bundle(legacy_commands), decoded));
    REQUIRE(decoded.size() == 2u);
    CHECK(decoded[0].action_id == 0u && !decoded[0].replay_unconfirmed);
    CHECK(decoded[1].action_id == 0u && !decoded[1].replay_unconfirmed);

    // Dropping one 9-byte tail leaves a partial extension block.
    std::vector<u8> partial_tail(bytes.begin(), bytes.end() - 9);
    CHECK(!decode_move_bundle_extended(partial_tail, decoded));
    CHECK(decoded.empty());

    // Corrupting the first tail's replay flag (byte 8 of the first tail,
    // right after the 40-byte legacy bundle) is rejected.
    std::vector<u8> bad_flag = bytes;
    bad_flag[1u + 3u * kMoveCommandBytes + 8u] = 2u;
    CHECK(!decode_move_bundle_extended(bad_flag, decoded));
    CHECK(decoded.empty());

    // Non-increasing sequence numbers are rejected on the extended path too.
    const std::vector<MoveCommand> reversed{commands[1], commands[0]};
    CHECK(!decode_move_bundle_extended(encode_move_bundle_extended(reversed), decoded));
    CHECK(decoded.empty());

    const std::vector<u8> too_many{static_cast<u8>(kMaxBundledMoves + 1u)};
    CHECK(!decode_move_bundle_extended(too_many, decoded));
    CHECK(!decode_move_bundle_extended(std::span<const u8>{}, decoded));
}

TEST_CASE(net_movement_character_state_direct_round_trip) {
    const physics::CharacterState state = sample_state();

    BitWriter writer;
    write_character_state(writer, state);
    // 3x i32 + 4x i16 + 3x i16 + 3x i16 + 3x i16 + 1x u8 = 39 bytes.
    CHECK(writer.size() == 39u);
    const std::vector<u8> bytes = writer.take();
    CHECK(bytes.size() == 39u);

    physics::CharacterState decoded;
    REQUIRE(read_state_exact(bytes, decoded));

    // Position quantum is 1/1024 m, so each axis is within half a quantum.
    CHECK(std::fabs(decoded.position.x - state.position.x) <= 0.5f / 1024.0f + 1.0e-6f);
    CHECK(std::fabs(decoded.position.y - state.position.y) <= 0.5f / 1024.0f + 1.0e-6f);
    CHECK(std::fabs(decoded.position.z - state.position.z) <= 0.5f / 1024.0f + 1.0e-6f);
    CHECK(distance(decoded.position, state.position) < 1.0e-3f);

    // Velocities quantize at 1/64 m/s; the unit normal at 1/16384.
    CHECK(std::fabs(decoded.linear_velocity.x - state.linear_velocity.x) < 0.5f / 64.0f + 1.0e-6f);
    CHECK(std::fabs(decoded.linear_velocity.y - state.linear_velocity.y) < 0.5f / 64.0f + 1.0e-6f);
    CHECK(std::fabs(decoded.linear_velocity.z - state.linear_velocity.z) < 0.5f / 64.0f + 1.0e-6f);
    CHECK(std::fabs(decoded.ground_velocity.x - state.ground_velocity.x) < 0.5f / 64.0f + 1.0e-6f);
    CHECK(std::fabs(decoded.ground_velocity.y - state.ground_velocity.y) < 0.5f / 64.0f + 1.0e-6f);
    CHECK(std::fabs(decoded.ground_velocity.z - state.ground_velocity.z) < 0.5f / 64.0f + 1.0e-6f);
    CHECK(std::fabs(decoded.ground_normal.y - state.ground_normal.y) < 0.5f / 16384.0f + 1.0e-6f);

    const f32 dot = std::fabs(decoded.rotation.dot(state.rotation));
    CHECK(dot > 0.99999f);

    CHECK(decoded.ground == physics::GroundState::OnGround);
    CHECK(decoded.supported);
    CHECK(decoded.on_ground);
    CHECK(!decoded.on_steep_ground);

    // read_character_state itself does not demand end-of-stream; callers such
    // as decode_move_ack check at_end() to reject trailing bytes.
    BitWriter trailing_writer;
    write_character_state(trailing_writer, state);
    trailing_writer.write_u8(0xEEu);
    BitReader trailing_reader(trailing_writer.data());
    CHECK(read_character_state(trailing_reader, decoded));
    CHECK(!trailing_reader.at_end());
}

TEST_CASE(net_movement_character_state_ground_variants_and_rejects) {
    const struct {
        physics::GroundState ground;
        bool supported;
        bool on_ground;
        bool on_steep_ground;
    } variants[] = {
        {physics::GroundState::OnGround, true, true, false},
        {physics::GroundState::OnSteepGround, true, false, true},
        {physics::GroundState::InAir, false, false, false},
        {physics::GroundState::NotSupported, false, false, false},
    };
    for (const auto& variant : variants) {
        physics::CharacterState state;
        state.position = Vec3{0.5f, -1.25f, 3.75f};
        state.ground = variant.ground;
        state.supported = variant.supported;
        state.on_ground = variant.on_ground;
        state.on_steep_ground = variant.on_steep_ground;

        BitWriter writer;
        write_character_state(writer, state);
        physics::CharacterState decoded;
        REQUIRE(read_state_exact(writer.take(), decoded));
        CHECK(decoded.ground == variant.ground);
        CHECK(decoded.supported == variant.supported);
        CHECK(decoded.on_ground == variant.on_ground);
        CHECK(decoded.on_steep_ground == variant.on_steep_ground);
        CHECK_NEAR(decoded.position.x, 0.5f, 1.0e-3f);
        CHECK_NEAR(decoded.position.y, -1.25f, 1.0e-3f);
        CHECK_NEAR(decoded.position.z, 3.75f, 1.0e-3f);
    }

    const physics::CharacterState state = sample_state();
    BitWriter writer;
    write_character_state(writer, state);
    const std::vector<u8> bytes = writer.take();

    physics::CharacterState decoded;
    const std::vector<u8> missing_flags(bytes.begin(), bytes.end() - 1);
    CHECK(!read_state_exact(missing_flags, decoded));
    const std::vector<u8> position_only(bytes.begin(), bytes.begin() + 12);
    CHECK(!read_state_exact(position_only, decoded));
    CHECK(!read_state_exact(std::vector<u8>{}, decoded));

    // A zero rotation quantizes to all-zero i16 components, whose squared
    // length is below the reader's 0.5 floor, so the read fails instead of
    // normalizing a degenerate quaternion.
    physics::CharacterState degenerate = sample_state();
    degenerate.rotation = Quat{0.0f, 0.0f, 0.0f, 0.0f};
    BitWriter degenerate_writer;
    write_character_state(degenerate_writer, degenerate);
    BitReader degenerate_reader(degenerate_writer.data());
    CHECK(!read_character_state(degenerate_reader, decoded));
}
