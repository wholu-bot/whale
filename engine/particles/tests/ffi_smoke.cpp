// FFI smoke test for the Rust particles bridge
// (WHALE_PARTICLES_RUST_BRIDGE): the scalar PCG32 methods through the
// public C++ class interface.

#include "whale/particles/ParticleRng.h"

#include <cstdio>

namespace {

int failures = 0;

void check(bool condition, const char* what) {
    if (!condition) {
        std::fprintf(stderr, "ffi_smoke: check failed: %s\n", what);
        ++failures;
    }
}

} // namespace

int main() {
    using namespace whale::particles;

    Pcg32 rng(42, 7);
    const std::uint64_t seeded_state = rng.state();
    const std::uint32_t a = rng.next_u32();
    const std::uint32_t b = rng.next_u32();
    const std::uint64_t c = rng.next_u64();
    check(rng.state() != seeded_state, "state advances after draws");

    Pcg32 replay(42, 7);
    check(replay.state() == seeded_state, "same seed reproduces the seeded state");
    check(replay.next_u32() == a && replay.next_u32() == b, "sequence is deterministic");
    check(replay.next_u64() == c, "next_u64 is two next_u32 draws");

    const float unit = rng.next_f32();
    check(unit >= 0.0f && unit < 1.0f, "next_f32 stays in [0, 1)");
    const float ranged = rng.range(2.0f, 3.0f);
    check(ranged >= 2.0f && ranged < 3.0f, "range stays in bounds");
    check(rng.range(5.0f, 5.0f) == 5.0f, "empty range returns min");
    const std::uint32_t ranged_int = rng.range_u32(5, 9);
    check(ranged_int >= 5 && ranged_int <= 9, "range_u32 stays in bounds");
    check(rng.range_u32(4, 4) == 4, "empty integer range returns min");

    check(mix_particle_seed(9, 3) == mix_particle_seed(9, 3), "seed mix is deterministic");
    check(mix_particle_seed(9, 3) != mix_particle_seed(9, 4), "emitter id changes the mix");

    return failures == 0 ? 0 : 1;
}
