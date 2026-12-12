#include "whale/net/NetHandshake.h"

#include "test_framework.h"

#include <array>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

// Direct wire-codec tests for NetHandshake (encode_*/decode_* and the
// role/phase type-byte allowlist), complementing test_net_handshake.cpp,
// which exercises the same messages only through a loopback client/server.
//
// Legacy wire layout (size-envelope guard OFF; BitWriter/BitReader are
// explicit little-endian, NetBitStream.h:20-37): one NetMessageType byte,
// then fields in struct order, LE:
//   Hello     u8=1, u32 session_hash, u32 build_id, u64 nonce       (17 B)
//   Challenge u8=2, u64 nonce, u64 server_tick                      (17 B)
//   Auth      u8=3, u64 token                                       ( 9 B)
//   Welcome   u8=4, u32 player_id, u64 server_tick                  (13 B)
//   Ready     u8=5, u32 content_hash                                ( 5 B)
//   Reject    u8=6, u8 reason, u32 session_hash_low32               ( 6 B)
// The Rust mirror (engine/net/src/handshake.rs) uses the identical layout;
// its tests.rs:88-159 round-trips all six messages, spot-checks the
// allowlist and requires make_auth_token(1,2) != make_auth_token(2,1).
//
// Two impl behaviours are pinned here because the header does not promise
// otherwise, and in-tree callers always ignore `out` when decode returns
// false (NetClient.cpp:148,169,185; NetServer.cpp:187,218,247):
//   * a field read into `message` is only overwritten once that read fully
//     succeeds, so a truncated buffer leaves earlier fields holding the new
//     values and the interrupted/later fields holding the caller's old
//     values (reads are chained with && in NetHandshake.cpp:372-418);
//   * Reject is the exception: the reason byte is read into a local and only
//     stored after the trailing u32 also succeeds (NetHandshake.cpp:426-431),
//     so every truncated Reject leaves `out` completely untouched.
// With extra trailing bytes all fields ARE stored, then at_end() fails.

namespace {

using namespace whale;
using namespace whale::net;

// encode_* wraps the legacy payload in a size envelope while the opt-in size
// guard is on (NetHandshake.cpp:67-78), and decode_* expects the legacy body
// span the handlers extract. Force the legacy form for direct codec tests
// and restore the previous flag on scope exit.
class SizeGuardOffScope {
public:
    SizeGuardOffScope() : previous_(handshake_size_guard_enabled()) {
        set_handshake_size_guard_enabled(false);
    }
    ~SizeGuardOffScope() { set_handshake_size_guard_enabled(previous_); }
    SizeGuardOffScope(const SizeGuardOffScope&) = delete;
    SizeGuardOffScope& operator=(const SizeGuardOffScope&) = delete;

private:
    bool previous_;
};

// Independent oracle for mix_u64/make_auth_token, transcribed from the
// constants in NetHandshake.cpp:12,108-117 (splitmix64 finalizer; the auth
// secret is the same golden-gamma constant the mixer adds first).
u64 oracle_mix_u64(u64 value) {
    value += 0x9E3779B97F4A7C15ull;
    value = (value ^ (value >> 30u)) * 0xBF58476D1CE4E5B9ull;
    value = (value ^ (value >> 27u)) * 0x94D049BB133111EBull;
    return value ^ (value >> 31u);
}

u64 oracle_make_auth_token(u64 client_nonce, u64 server_nonce) {
    return oracle_mix_u64(client_nonce ^ oracle_mix_u64(server_nonce ^ 0x9E3779B97F4A7C15ull));
}

// Expected allowlist, transcribed from the contract comment at
// NetHandshake.h:60-66 and the switch in NetHandshake.cpp:119-152.
bool expected_supported(u8 type_byte, HandshakeWireRole role, HandshakeState phase) {
    if (type_byte == static_cast<u8>(NetMessageType::Reject)) {
        return phase != HandshakeState::Active;
    }
    if (role == HandshakeWireRole::Client) {
        return (phase == HandshakeState::Connecting &&
                type_byte == static_cast<u8>(NetMessageType::Challenge)) ||
               (phase == HandshakeState::Authenticating &&
                type_byte == static_cast<u8>(NetMessageType::Welcome));
    }
    return (phase == HandshakeState::Connecting &&
            type_byte == static_cast<u8>(NetMessageType::Hello)) ||
           (phase == HandshakeState::Challenging &&
            type_byte == static_cast<u8>(NetMessageType::Auth)) ||
           (phase == HandshakeState::Loading &&
            type_byte == static_cast<u8>(NetMessageType::Ready));
}

constexpr HelloMessage kHello{0x11223344u, 0x55667788u, 0x99AABBCCDDEEFF00ull};
constexpr ChallengeMessage kChallenge{0x0123456789ABCDEFull, 0xFEDCBA9876543210ull};
constexpr AuthMessage kAuth{0xDEADBEEFCAFEBABEull};
constexpr WelcomeMessage kWelcome{0xAABBCCDDu, 0x1122334455667788ull};
constexpr ReadyMessage kReady{0x0BADF00Du};
constexpr RejectMessage kReject{HandshakeRejectReason::BadToken, 0x12345678u};

} // namespace

TEST_CASE(net_handshake_codec_encode_layout_hello_challenge_auth) {
    SizeGuardOffScope guard;

    const std::vector<u8> hello = encode_hello(kHello);
    const std::vector<u8> expected_hello = {1u, 0x44u, 0x33u, 0x22u, 0x11u, 0x88u, 0x77u,
                                            0x66u, 0x55u, 0x00u, 0xFFu, 0xEEu, 0xDDu, 0xCCu,
                                            0xBBu, 0xAAu, 0x99u};
    CHECK(hello.size() == 17u);
    CHECK(hello == expected_hello);

    const std::vector<u8> challenge = encode_challenge(kChallenge);
    const std::vector<u8> expected_challenge = {2u, 0xEFu, 0xCDu, 0xABu, 0x89u, 0x67u,
                                                0x45u, 0x23u, 0x01u, 0x10u, 0x32u, 0x54u,
                                                0x76u, 0x98u, 0xBAu, 0xDCu, 0xFEu};
    CHECK(challenge.size() == 17u);
    CHECK(challenge == expected_challenge);

    const std::vector<u8> auth = encode_auth(kAuth);
    const std::vector<u8> expected_auth = {3u, 0xBEu, 0xBAu, 0xFEu, 0xCAu, 0xEFu, 0xBEu, 0xADu,
                                           0xDEu};
    CHECK(auth.size() == 9u);
    CHECK(auth == expected_auth);
}

TEST_CASE(net_handshake_codec_encode_layout_welcome_ready_reject) {
    SizeGuardOffScope guard;

    const std::vector<u8> welcome = encode_welcome(kWelcome);
    const std::vector<u8> expected_welcome = {4u, 0xDDu, 0xCCu, 0xBBu, 0xAAu, 0x88u, 0x77u,
                                              0x66u, 0x55u, 0x44u, 0x33u, 0x22u, 0x11u};
    CHECK(welcome.size() == 13u);
    CHECK(welcome == expected_welcome);

    const std::vector<u8> ready = encode_ready(kReady);
    const std::vector<u8> expected_ready = {5u, 0x0Du, 0xF0u, 0xADu, 0x0Bu};
    CHECK(ready.size() == 5u);
    CHECK(ready == expected_ready);

    const std::vector<u8> reject = encode_reject(kReject);
    const std::vector<u8> expected_reject = {6u, 3u, 0x78u, 0x56u, 0x34u, 0x12u};
    CHECK(reject.size() == 6u);
    CHECK(reject == expected_reject);
}

TEST_CASE(net_handshake_codec_round_trip_all_messages) {
    SizeGuardOffScope guard;

    { // Hello: fixture values, then all-zero and all-ones extremes.
        HelloMessage out{0xAAAAAAAAu, 0xBBBBBBBBu, 0xCCCCCCCCCCCCCCCCull};
        REQUIRE(decode_hello(encode_hello(kHello), out));
        CHECK(out.session_hash == kHello.session_hash);
        CHECK(out.build_id == kHello.build_id);
        CHECK(out.nonce == kHello.nonce);

        const HelloMessage zero{};
        HelloMessage zero_out{1u, 2u, 3ull};
        REQUIRE(decode_hello(encode_hello(zero), zero_out));
        CHECK(zero_out.session_hash == 0u);
        CHECK(zero_out.build_id == 0u);
        CHECK(zero_out.nonce == 0ull);

        const HelloMessage max{0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFFFFFFFFFull};
        HelloMessage max_out{};
        REQUIRE(decode_hello(encode_hello(max), max_out));
        CHECK(max_out.session_hash == max.session_hash);
        CHECK(max_out.build_id == max.build_id);
        CHECK(max_out.nonce == max.nonce);
    }
    { // Challenge.
        ChallengeMessage out{0xAAAAAAAAAAAAAAAAull, 0xBBBBBBBBBBBBBBBBull};
        REQUIRE(decode_challenge(encode_challenge(kChallenge), out));
        CHECK(out.nonce == kChallenge.nonce);
        CHECK(out.server_tick == kChallenge.server_tick);

        const ChallengeMessage zero{};
        ChallengeMessage zero_out{1ull, 2ull};
        REQUIRE(decode_challenge(encode_challenge(zero), zero_out));
        CHECK(zero_out.nonce == 0ull);
        CHECK(zero_out.server_tick == 0ull);

        const ChallengeMessage max{0xFFFFFFFFFFFFFFFFull, 0xFFFFFFFFFFFFFFFFull};
        ChallengeMessage max_out{};
        REQUIRE(decode_challenge(encode_challenge(max), max_out));
        CHECK(max_out.nonce == max.nonce);
        CHECK(max_out.server_tick == max.server_tick);
    }
    { // Auth, including the token the Rust mirror round-trips (tests.rs:106).
        AuthMessage out{0xAAAAAAAAAAAAAAAAull};
        REQUIRE(decode_auth(encode_auth(kAuth), out));
        CHECK(out.token == kAuth.token);

        const AuthMessage token_auth{make_auth_token(1u, 2u)};
        AuthMessage token_out{};
        REQUIRE(decode_auth(encode_auth(token_auth), token_out));
        CHECK(token_out.token == token_auth.token);

        const AuthMessage zero{};
        AuthMessage zero_out{1ull};
        REQUIRE(decode_auth(encode_auth(zero), zero_out));
        CHECK(zero_out.token == 0ull);
    }
    { // Welcome.
        WelcomeMessage out{0xAAAAAAAAu, 0xBBBBBBBBBBBBBBBBull};
        REQUIRE(decode_welcome(encode_welcome(kWelcome), out));
        CHECK(out.player_id == kWelcome.player_id);
        CHECK(out.server_tick == kWelcome.server_tick);

        const WelcomeMessage zero{};
        WelcomeMessage zero_out{1u, 2ull};
        REQUIRE(decode_welcome(encode_welcome(zero), zero_out));
        CHECK(zero_out.player_id == 0u);
        CHECK(zero_out.server_tick == 0ull);

        const WelcomeMessage max{0xFFFFFFFFu, 0xFFFFFFFFFFFFFFFFull};
        WelcomeMessage max_out{};
        REQUIRE(decode_welcome(encode_welcome(max), max_out));
        CHECK(max_out.player_id == max.player_id);
        CHECK(max_out.server_tick == max.server_tick);
    }
    { // Ready.
        ReadyMessage out{0xAAAAAAAAu};
        REQUIRE(decode_ready(encode_ready(kReady), out));
        CHECK(out.content_hash == kReady.content_hash);

        const ReadyMessage zero{};
        ReadyMessage zero_out{1u};
        REQUIRE(decode_ready(encode_ready(zero), zero_out));
        CHECK(zero_out.content_hash == 0u);

        const ReadyMessage max{0xFFFFFFFFu};
        ReadyMessage max_out{};
        REQUIRE(decode_ready(encode_ready(max), max_out));
        CHECK(max_out.content_hash == max.content_hash);
    }
    { // Reject: every named reason value round-trips with its hash.
        const std::array<HandshakeRejectReason, 6> reasons = {
            HandshakeRejectReason::None,       HandshakeRejectReason::VersionMismatch,
            HandshakeRejectReason::ServerFull, HandshakeRejectReason::BadToken,
            HandshakeRejectReason::Timeout,    HandshakeRejectReason::ProtocolError};
        for (const HandshakeRejectReason reason : reasons) {
            const RejectMessage in{reason, 0xABC00000u | static_cast<u8>(reason)};
            RejectMessage out{HandshakeRejectReason::Timeout, 0x55555555u};
            REQUIRE(decode_reject(encode_reject(in), out));
            CHECK(out.reason == reason);
            CHECK(out.session_hash_low32 == in.session_hash_low32);
        }
    }
}

// Every proper prefix of every message must be rejected (no crash), with the
// exact partial-`out` state the chained-read impl produces (see file header):
// a field completed before the cut holds the new value, the field being read
// at the cut and every later field keep the sentinel.
TEST_CASE(net_handshake_codec_decode_rejects_truncated_prefixes) {
    SizeGuardOffScope guard;

    { // Hello: session_hash complete at len>=5, build_id at len>=9, nonce at 17.
        const std::vector<u8> wire = encode_hello(kHello);
        const std::span<const u8> span(wire);
        const HelloMessage sentinel{0x11111111u, 0x22222222u, 0x3333333333333333ull};
        for (usize len = 0; len < wire.size(); ++len) {
            HelloMessage out = sentinel;
            CHECK(!decode_hello(span.first(len), out));
            CHECK(out.session_hash == (len >= 5u ? kHello.session_hash : sentinel.session_hash));
            CHECK(out.build_id == (len >= 9u ? kHello.build_id : sentinel.build_id));
            CHECK(out.nonce == sentinel.nonce);
        }
    }
    { // Challenge: nonce complete at len>=9, server_tick at 17.
        const std::vector<u8> wire = encode_challenge(kChallenge);
        const std::span<const u8> span(wire);
        const ChallengeMessage sentinel{0xAAAAAAAAAAAAAAAAull, 0xBBBBBBBBBBBBBBBBull};
        for (usize len = 0; len < wire.size(); ++len) {
            ChallengeMessage out = sentinel;
            CHECK(!decode_challenge(span.first(len), out));
            CHECK(out.nonce == (len >= 9u ? kChallenge.nonce : sentinel.nonce));
            CHECK(out.server_tick == sentinel.server_tick);
        }
    }
    { // Auth: the single u64 is complete only at len==9, so mutating reads
      // never land; decode_auth reads it into a local pair first.
        const std::vector<u8> wire = encode_auth(kAuth);
        const std::span<const u8> span(wire);
        const AuthMessage sentinel{0x5555555555555555ull};
        for (usize len = 0; len < wire.size(); ++len) {
            AuthMessage out = sentinel;
            CHECK(!decode_auth(span.first(len), out));
            CHECK(out.token == sentinel.token);
        }
    }
    { // Welcome: player_id complete at len>=5, server_tick at 13.
        const std::vector<u8> wire = encode_welcome(kWelcome);
        const std::span<const u8> span(wire);
        const WelcomeMessage sentinel{0x99999999u, 0x7777777777777777ull};
        for (usize len = 0; len < wire.size(); ++len) {
            WelcomeMessage out = sentinel;
            CHECK(!decode_welcome(span.first(len), out));
            CHECK(out.player_id == (len >= 5u ? kWelcome.player_id : sentinel.player_id));
            CHECK(out.server_tick == sentinel.server_tick);
        }
    }
    { // Ready: content_hash complete only at len==5.
        const std::vector<u8> wire = encode_ready(kReady);
        const std::span<const u8> span(wire);
        const ReadyMessage sentinel{0x66666666u};
        for (usize len = 0; len < wire.size(); ++len) {
            ReadyMessage out = sentinel;
            CHECK(!decode_ready(span.first(len), out));
            CHECK(out.content_hash == sentinel.content_hash);
        }
    }
    { // Reject: reason is stored only after the u32 succeeds, so every
      // truncated Reject (len<6) leaves `out` completely untouched.
        const std::vector<u8> wire = encode_reject(kReject);
        const std::span<const u8> span(wire);
        const RejectMessage sentinel{HandshakeRejectReason::ServerFull, 0x77777777u};
        for (usize len = 0; len < wire.size(); ++len) {
            RejectMessage out = sentinel;
            CHECK(!decode_reject(span.first(len), out));
            CHECK(out.reason == sentinel.reason);
            CHECK(out.session_hash_low32 == sentinel.session_hash_low32);
        }
    }
}

TEST_CASE(net_handshake_codec_decode_rejects_wrong_type_and_extra_bytes) {
    SizeGuardOffScope guard;

    // Wrong type byte: begin_message fails before any field read, so `out`
    // is untouched. Checked with 0xFF and cross-type (Hello bytes fed to
    // decode_challenge and vice versa).
    {
        std::vector<u8> bad = encode_hello(kHello);
        bad.front() = 0xFFu;
        HelloMessage out{0x11111111u, 0x22222222u, 0x3333333333333333ull};
        CHECK(!decode_hello(bad, out));
        CHECK(out.session_hash == 0x11111111u);
        CHECK(out.build_id == 0x22222222u);
        CHECK(out.nonce == 0x3333333333333333ull);

        ChallengeMessage challenge_out{0xAAAAAAAAAAAAAAAAull, 0xBBBBBBBBBBBBBBBBull};
        CHECK(!decode_challenge(encode_hello(kHello), challenge_out));
        CHECK(challenge_out.nonce == 0xAAAAAAAAAAAAAAAAull);
        CHECK(challenge_out.server_tick == 0xBBBBBBBBBBBBBBBBull);

        CHECK(!decode_hello(encode_challenge(kChallenge), out));
        CHECK(out.session_hash == 0x11111111u);
        CHECK(out.build_id == 0x22222222u);
        CHECK(out.nonce == 0x3333333333333333ull);
    }

    // Trailing byte(s): every field read succeeds and is stored, then the
    // at_end() check fails -- decode returns false with `out` fully filled.
    // Callers must ignore `out` on false (both tree handlers do).
    for (const u8 extra : {static_cast<u8>(0x00u), static_cast<u8>(0xFFu)}) {
        {
            std::vector<u8> wire = encode_hello(kHello);
            wire.push_back(extra);
            HelloMessage out{0x11111111u, 0x22222222u, 0x3333333333333333ull};
            CHECK(!decode_hello(wire, out));
            CHECK(out.session_hash == kHello.session_hash);
            CHECK(out.build_id == kHello.build_id);
            CHECK(out.nonce == kHello.nonce);
        }
        {
            std::vector<u8> wire = encode_challenge(kChallenge);
            wire.push_back(extra);
            ChallengeMessage out{};
            CHECK(!decode_challenge(wire, out));
            CHECK(out.nonce == kChallenge.nonce);
            CHECK(out.server_tick == kChallenge.server_tick);
        }
        {
            std::vector<u8> wire = encode_auth(kAuth);
            wire.push_back(extra);
            AuthMessage out{};
            CHECK(!decode_auth(wire, out));
            CHECK(out.token == kAuth.token);
        }
        {
            std::vector<u8> wire = encode_welcome(kWelcome);
            wire.push_back(extra);
            WelcomeMessage out{};
            CHECK(!decode_welcome(wire, out));
            CHECK(out.player_id == kWelcome.player_id);
            CHECK(out.server_tick == kWelcome.server_tick);
        }
        {
            std::vector<u8> wire = encode_ready(kReady);
            wire.push_back(extra);
            ReadyMessage out{};
            CHECK(!decode_ready(wire, out));
            CHECK(out.content_hash == kReady.content_hash);
        }
        {
            std::vector<u8> wire = encode_reject(kReject);
            wire.push_back(extra);
            RejectMessage out{HandshakeRejectReason::None, 0u};
            CHECK(!decode_reject(wire, out));
            CHECK(out.reason == kReject.reason);
            CHECK(out.session_hash_low32 == kReject.session_hash_low32);
        }
    }
}

TEST_CASE(net_handshake_codec_decode_reject_validates_reason_byte) {
    SizeGuardOffScope guard;

    // The reason byte is range-checked against the named enumerators
    // (None..ProtocolError): an unnamed reason is a protocol error, matching
    // the Rust mirror's validation, and the stored reason is not overwritten.
    for (const u8 bogus : {static_cast<u8>(6u), static_cast<u8>(0xFFu)}) {
        std::vector<u8> wire = encode_reject(kReject);
        wire[1] = bogus; // reason byte, after the type byte
        RejectMessage out{HandshakeRejectReason::ServerFull, 0x77777777u};
        CHECK(!decode_reject(wire, out));
        CHECK(out.reason == HandshakeRejectReason::ServerFull);
    }
    // The highest named reason still decodes.
    {
        std::vector<u8> wire = encode_reject(kReject);
        wire[1] = static_cast<u8>(HandshakeRejectReason::ProtocolError);
        RejectMessage out{HandshakeRejectReason::None, 0u};
        REQUIRE(decode_reject(wire, out));
        CHECK(out.reason == HandshakeRejectReason::ProtocolError);
        CHECK(out.session_hash_low32 == kReject.session_hash_low32);
    }
}

TEST_CASE(net_handshake_codec_allowlist_role_phase_table) {
    const std::array<HandshakeWireRole, 2> roles = {HandshakeWireRole::Client,
                                                    HandshakeWireRole::Server};
    const std::array<HandshakeState, 9> phases = {
        HandshakeState::Idle,          HandshakeState::Connecting, HandshakeState::Challenging,
        HandshakeState::Authenticating, HandshakeState::Loading,   HandshakeState::Active,
        HandshakeState::Rejected,      HandshakeState::TimedOut,   HandshakeState::Closed};
    const std::array<u8, 10> type_bytes = {
        0u, static_cast<u8>(NetMessageType::Hello), static_cast<u8>(NetMessageType::Challenge),
        static_cast<u8>(NetMessageType::Auth),     static_cast<u8>(NetMessageType::Welcome),
        static_cast<u8>(NetMessageType::Ready),    static_cast<u8>(NetMessageType::Reject),
        static_cast<u8>(NetMessageType::Snapshot), 21u, 255u};

    for (const HandshakeWireRole role : roles) {
        for (const HandshakeState phase : phases) {
            for (const u8 type_byte : type_bytes) {
                CHECK(is_supported_handshake_type(type_byte, role, phase) ==
                      expected_supported(type_byte, role, phase));
            }
        }
    }

    // The exact spot-checks the Rust mirror asserts (tests.rs:133-157).
    CHECK(is_supported_handshake_type(static_cast<u8>(NetMessageType::Challenge),
                                      HandshakeWireRole::Client, HandshakeState::Connecting));
    CHECK(!is_supported_handshake_type(static_cast<u8>(NetMessageType::Welcome),
                                       HandshakeWireRole::Client, HandshakeState::Connecting));
    CHECK(is_supported_handshake_type(static_cast<u8>(NetMessageType::Hello),
                                      HandshakeWireRole::Server, HandshakeState::Connecting));
    CHECK(is_supported_handshake_type(static_cast<u8>(NetMessageType::Reject),
                                      HandshakeWireRole::Server, HandshakeState::Challenging));
    CHECK(!is_supported_handshake_type(static_cast<u8>(NetMessageType::Hello),
                                       HandshakeWireRole::Server, HandshakeState::Active));
}

TEST_CASE(net_handshake_codec_make_auth_token_oracle) {
    // mix_u64 against the transcribed splitmix64 finalizer.
    const std::array<u64, 7> mix_inputs = {0ull,
                                           1ull,
                                           2ull,
                                           42ull,
                                           0x9E3779B97F4A7C15ull,
                                           0xFFFFFFFFFFFFFFFFull,
                                           123456789ull};
    for (const u64 input : mix_inputs) {
        CHECK(mix_u64(input) == oracle_mix_u64(input));
    }
    CHECK(mix_u64(0ull) != mix_u64(1ull));

    // make_auth_token(c,s) = mix(c ^ mix(s ^ secret)) against the oracle.
    const std::array<std::pair<u64, u64>, 6> pairs = {
        std::pair{0ull, 0ull},
        std::pair{1ull, 2ull},
        std::pair{2ull, 1ull},
        std::pair{0xFFFFFFFFFFFFFFFFull, 0ull},
        std::pair{123ull, 456ull},
        std::pair{999999ull, 0xDEADBEEFull}};
    for (const auto& [client_nonce, server_nonce] : pairs) {
        CHECK(make_auth_token(client_nonce, server_nonce) ==
              oracle_make_auth_token(client_nonce, server_nonce));
    }

    // Deterministic for identical inputs.
    const u64 token = make_auth_token(1u, 2u);
    CHECK(token == make_auth_token(1u, 2u));
    CHECK(token == oracle_make_auth_token(1u, 2u));

    // Asymmetric in nonce order (Rust tests.rs:158), and sensitive to each
    // nonce independently: with one nonce fixed the mixer chain is a
    // bijection, so changing either input must change the token.
    CHECK(token != make_auth_token(2u, 1u));
    CHECK(token != make_auth_token(1u, 3u));
    CHECK(token != make_auth_token(2u, 2u));
    CHECK(make_auth_token(0u, 0u) != make_auth_token(0u, 1ull));
}

TEST_CASE(net_handshake_codec_size_rejection_and_handler_counter) {
    // Every size-check outcome maps to the same ProtocolError rejection
    // (NetHandshake.cpp:314-317 discards the check value).
    CHECK(handshake_size_rejection(HandshakeSizeCheck::Allowed) ==
          HandshakeRejectReason::ProtocolError);
    CHECK(handshake_size_rejection(HandshakeSizeCheck::InvalidValue) ==
          HandshakeRejectReason::ProtocolError);
    CHECK(handshake_size_rejection(HandshakeSizeCheck::BitstreamError) ==
          HandshakeRejectReason::ProtocolError);

    // note_size_handler_invocation counts only while the size guard is on
    // (NetHandshake.cpp:319-323). Restore flag and counters afterwards so
    // other cases in the process see the documented defaults.
    const bool previous = handshake_size_guard_enabled();
    reset_handshake_size_guard();
    set_handshake_size_guard_enabled(false);
    note_size_handler_invocation();
    CHECK(handshake_size_handler_invocations() == 0u);

    set_handshake_size_guard_enabled(true);
    note_size_handler_invocation();
    note_size_handler_invocation();
    CHECK(handshake_size_handler_invocations() == 2u);

    set_handshake_size_guard_enabled(previous);
    reset_handshake_size_guard();
}
