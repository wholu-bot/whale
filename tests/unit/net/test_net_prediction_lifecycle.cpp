#include "whale/net/NetPrediction.h"

#include "test_framework.h"

#include <vector>

// Small-instance lifecycle tests for the NetPrediction names that had no
// direct caller in tests/: PredictionServer::remove_player / has_player and
// PredictionClient::disable_forced_resim / disable_timeout_landing.
//
// The existing test_net_prediction.cpp cannot host these cases standalone: it
// includes Scene/Jolt-backed integration fixtures. Here the fixtures are the
// smallest ones the headers allow:
//   * PredictionServer registers players by id with a plain CharacterState
//     (add_player, NetPrediction.h:377-382); no motor, bundle, or live
//     session is needed to observe has_player/remove_player.
//   * PredictionClient is default-constructed; the opt-in switches are
//     flipped with enable_* and turned off with disable_* (NetPrediction.h:
//     204-233), and the polls after a disable are observed through a purely
//     synthetic IPredictedMotor below (no JoltPredictedMotor is built).
//
// Oracles are derived from the header/impl contracts:
//   * add_player rejects id 0 and duplicates without overwriting the seeded
//     ack state (NetPrediction.cpp:619-633).
//   * remove_player erases the whole channel: ack_state/queued/acked_seq
//     fall back to the unknown-player answers and a later re-add starts
//     fresh (NetPrediction.cpp:635-637,929-947).
//   * disable_forced_resim forwards to ForcedResimScheduler::disable, which
//     clears the enable bit and all runtime state, so no accumulated gap
//     survives into a later enable (ForcedResimScheduler.h:49-50,
//     ForcedResimScheduler.cpp:118-130). Latency alone never enables the
//     scheduler; simulate_corrections is the only switch (NetPrediction.h:
//     204-206, ForcedResimScheduler.cpp:110-116).
//   * disable_timeout_landing assigns a default TimeoutLandingConfig
//     (NetPrediction.cpp:453-455), so enabled resets to false while
//     wait_for_capture returns to its default true — unlike the
//     wait_for_capture=false killswitch, which keeps the stored config but
//     reports disabled (NetPrediction.h:224-233, NetPrediction.cpp:457-459).
//     While disabled, poll_timeout_landings counts nothing and touches no
//     motor state (NetPrediction.cpp:466-468).

namespace {

using namespace whale;
using namespace whale::net;

class CountingMotor final : public IPredictedMotor {
public:
    void apply(const MoveCommand&) override {
        ++applies;
        state_.position.x += 1.0f;
    }

    [[nodiscard]] physics::CharacterState state() const override { return state_; }

    void restore(const physics::CharacterState& value) override {
        ++restores;
        state_ = value;
    }

    [[nodiscard]] f32 fixed_dt() const override { return 1.0f / 60.0f; }

    u32 applies = 0;
    u32 restores = 0;

private:
    physics::CharacterState state_{};
};

physics::CharacterState state_at_x(f32 x) {
    physics::CharacterState state;
    state.position = Vec3{x, 0.0f, 0.0f};
    return state;
}

MoveInput forward_input() {
    MoveInput input;
    input.move = Vec3{1.0f, 0.0f, 0.0f};
    input.yaw_deg = 0.0f;
    return input;
}

std::vector<u8> bundle_for_seq1() {
    const auto command = make_move_command(1u, forward_input());
    if (!command.has_value()) {
        return {};
    }
    return encode_move_bundle(std::vector<MoveCommand>{*command});
}

} // namespace

TEST_CASE(net_prediction_server_has_player_and_remove_player_lifecycle) {
    PredictionServer server;
    CountingMotor motor;

    CHECK(!server.has_player(7u));
    CHECK(!server.has_player(0u));

    // Id 0 is never registrable, and a duplicate registration must not
    // overwrite the ack state seeded by the first add.
    CHECK(!server.add_player(0u, state_at_x(9.0f), 0u));
    REQUIRE(server.add_player(7u, state_at_x(3.25f), 100u));
    CHECK(server.has_player(7u));
    CHECK(!server.add_player(7u, state_at_x(-8.0f), 200u));
    const physics::CharacterState* seeded = server.ack_state(7u);
    REQUIRE(seeded != nullptr);
    CHECK(seeded->position.x == 3.25f);
    CHECK(server.acked_seq(7u) == 0u);
    CHECK(server.queued(7u) == 0u);

    // Queue one real command so removal has channel state to drop.
    REQUIRE(server.add_player(8u, state_at_x(1.0f), 100u));
    const std::vector<u8> bundle = bundle_for_seq1();
    REQUIRE(!bundle.empty());
    CHECK(server.receive_bundle(7u, bundle, 100u) == MoveRejectReason::None);
    CHECK(server.queued(7u) == 1u);

    server.remove_player(7u);
    CHECK(!server.has_player(7u));
    CHECK(server.has_player(8u)); // removal is scoped to the one player id
    CHECK(server.ack_state(7u) == nullptr);
    CHECK(server.queued(7u) == 0u);
    CHECK(server.acked_seq(7u) == 0u);
    CHECK(server.last_reject(7u) == MoveRejectReason::UnknownPlayer);

    // The removed channel is inert: no ack bytes, no step, no motor work.
    CHECK(server.build_ack(7u, 300u).empty());
    CHECK(server.step(7u, motor, 300u) == 0u);
    CHECK(motor.applies == 0u);
    CHECK(motor.restores == 0u);

    const u64 rejected_before = server.stats().rejected_commands;
    CHECK(server.receive_bundle(7u, bundle, 300u) == MoveRejectReason::UnknownPlayer);
    CHECK(server.stats().rejected_commands == rejected_before + 1u);

    // Removal is idempotent, including for ids that were never registered.
    server.remove_player(7u);
    server.remove_player(999u);
    CHECK(!server.has_player(7u));
    CHECK(server.has_player(8u));

    // Re-adding the same id starts a fresh channel: the pre-removal queue
    // and sequence progress are gone, so seq 1 is accepted again.
    REQUIRE(server.add_player(7u, state_at_x(-1.5f), 400u));
    CHECK(server.has_player(7u));
    const physics::CharacterState* reseeded = server.ack_state(7u);
    REQUIRE(reseeded != nullptr);
    CHECK(reseeded->position.x == -1.5f);
    CHECK(server.acked_seq(7u) == 0u);
    CHECK(server.queued(7u) == 0u);
    CHECK(server.receive_bundle(7u, bundle, 400u) == MoveRejectReason::None);
    CHECK(server.queued(7u) == 1u);
}

TEST_CASE(net_prediction_client_disable_forced_resim_resets_runtime) {
    PredictionClient client;
    CountingMotor motor;

    CHECK(!client.forced_resim_enabled());
    client.disable_forced_resim(); // harmless on a fresh client
    CHECK(!client.forced_resim_enabled());

    // Latency alone never enables: simulate_corrections is the only switch.
    ForcedResimConfig latency_only;
    latency_only.simulate_corrections = false;
    latency_only.latency_ms = 5000.0f;
    client.enable_forced_resim(latency_only);
    CHECK(!client.forced_resim_enabled());

    ForcedResimConfig config;
    config.simulate_corrections = true;
    config.interval_ms = 1000.0f / 30.0f;
    client.enable_forced_resim(config);
    REQUIRE(client.forced_resim_enabled());
    CHECK(client.forced_resim().config().simulate_corrections);

    // One valid poll seeds the scheduler runtime (frame base + EMA sample);
    // the first poll never fires, it only seeds.
    CHECK(!client.poll_forced_resim(motor, 100u, 1.0f / 60.0f, 7u));
    REQUIRE(client.forced_resim().seeded());
    CHECK(client.forced_resim().last_frame() == 100u);
    CHECK(client.forced_resim().smoothed_dispatch_steps() == 7.0f);

    // Disable clears the enable bit and every piece of runtime state, so no
    // accumulated gap can be charged after a later re-enable.
    client.disable_forced_resim();
    CHECK(!client.forced_resim_enabled());
    CHECK(!client.forced_resim().seeded());
    CHECK(client.forced_resim().last_frame() == 0u);
    CHECK(client.forced_resim().smoothed_dispatch_steps() == 0.0f);
    CHECK(client.forced_resim().interval_steps() == 0u);

    // While disabled the poll is inert: no resim, no motor traffic, no stats.
    client.disable_forced_resim(); // idempotent
    CHECK(!client.poll_forced_resim(motor, 10'000u, 1.0f / 60.0f, 7u));
    CHECK(motor.applies == 0u);
    CHECK(motor.restores == 0u);
    CHECK(client.stats().forced_resims == 0u);
    CHECK(client.stats().forced_resim_deferred == 0u);

    // Disable is not terminal: a later enable turns the scheduler back on.
    client.enable_forced_resim(config);
    CHECK(client.forced_resim_enabled());
}

TEST_CASE(net_prediction_client_disable_timeout_landing_resets_config) {
    PredictionClient client;
    CountingMotor motor;

    CHECK(!client.timeout_landing_enabled());
    CHECK(!client.timeout_landing_config().enabled);
    CHECK(client.timeout_landing_config().wait_for_capture);
    client.disable_timeout_landing(); // harmless on a fresh client
    CHECK(!client.timeout_landing_enabled());
    CHECK(!client.timeout_landing_config().enabled);
    CHECK(client.timeout_landing_config().wait_for_capture);

    TimeoutLandingConfig on;
    on.enabled = true;
    on.wait_for_capture = true;
    client.enable_timeout_landing(on);
    REQUIRE(client.timeout_landing_enabled());
    CHECK(client.timeout_landing_config().enabled);
    CHECK(client.timeout_landing_config().wait_for_capture);

    // The wait_for_capture=false killswitch reports disabled but retains the
    // stored opt-in, unlike disable_timeout_landing below.
    TimeoutLandingConfig killswitch;
    killswitch.enabled = true;
    killswitch.wait_for_capture = false;
    client.enable_timeout_landing(killswitch);
    CHECK(!client.timeout_landing_enabled());
    CHECK(client.timeout_landing_config().enabled);
    CHECK(!client.timeout_landing_config().wait_for_capture);

    client.enable_timeout_landing(on);
    REQUIRE(client.timeout_landing_enabled());
    REQUIRE(client.record_input(motor, forward_input()).has_value());
    REQUIRE(client.record_input(motor, forward_input()).has_value());
    REQUIRE(client.pending_count() == 2u);
    const u32 applies_before = motor.applies;
    const u32 restores_before = motor.restores;

    // Disable resets the whole config to defaults (enabled=false,
    // wait_for_capture=true), not just the derived enabled query.
    client.disable_timeout_landing();
    CHECK(!client.timeout_landing_enabled());
    CHECK(!client.timeout_landing_config().enabled);
    CHECK(client.timeout_landing_config().wait_for_capture);

    // While disabled the poll counts nothing and touches no motor state,
    // even with a pending ring and a correction on offer.
    TimeoutCorrection correction;
    correction.baseline_frame = 0u;
    correction.coverage_head_frame = 1u;
    correction.state = state_at_x(4.0f);
    const std::vector<TimeoutCorrection> corrections{correction};
    CHECK(!client.poll_timeout_landings(motor, 2u, corrections));
    CHECK(motor.applies == applies_before);
    CHECK(motor.restores == restores_before);
    CHECK(client.stats().timeout_landings == 0u);
    CHECK(client.stats().timeout_deferred == 0u);
    CHECK(client.stats().timeout_live_landings == 0u);

    client.disable_timeout_landing(); // idempotent
    CHECK(!client.timeout_landing_enabled());

    // Disable is not terminal: a later enable restores the opt-in.
    client.enable_timeout_landing(on);
    CHECK(client.timeout_landing_enabled());
    CHECK(client.timeout_landing_config().enabled);
    CHECK(client.timeout_landing_config().wait_for_capture);
}

TEST_CASE(net_prediction_client_disable_switches_are_independent) {
    PredictionClient client;

    ForcedResimConfig forced;
    forced.simulate_corrections = true;
    TimeoutLandingConfig landing;
    landing.enabled = true;
    landing.wait_for_capture = true;

    client.enable_forced_resim(forced);
    client.enable_timeout_landing(landing);
    REQUIRE(client.forced_resim_enabled());
    REQUIRE(client.timeout_landing_enabled());

    client.disable_forced_resim();
    CHECK(!client.forced_resim_enabled());
    CHECK(client.timeout_landing_enabled());

    client.enable_forced_resim(forced);
    REQUIRE(client.forced_resim_enabled());
    client.disable_timeout_landing();
    CHECK(!client.timeout_landing_enabled());
    CHECK(client.forced_resim_enabled());
}
