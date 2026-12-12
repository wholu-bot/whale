#pragma once

// Portable, allocation-free PRNG with an inspectable u64 state. Unlike
// std::mt19937 the stream is identical across standard libraries and platforms,
// which is what replay tapes and seeded world generation need. The whole state
// is one word, so a session can snapshot it at a checkpoint and restore it on
// replay (the "ReplayTape records inputs, not RNG state" gap).
//
// The core mixer is splitmix64 (the same stream already used by the particles,
// fracture and loopback modules), so this is a reusable home for it rather than
// a fifth private copy.

#include "whale/core/Config.h"

#include <cmath>
#include <limits>
#include "whale/core/DeterministicRng.h"
#include "whale/math/AABB.h"
#include "whale/math/Vec.h"
#include <array>
#include <bit>
#include <cstdint>
#include <span>
#include <vector>

namespace whale {

class DeterministicRng {
public:
    constexpr explicit DeterministicRng(u64 seed = 1u) noexcept : state_(seed == 0u ? 1u : seed) {}

    // Raw next value. The state advances even when the seed was zero (mapped to 1).
    [[nodiscard]] u64 next_u64() noexcept {
        state_ += 0x9E3779B97F4A7C15ull;
        u64 z = state_;
        z = (z ^ (z >> 30u)) * 0xBF58476D1CE4E5B9ull;
        z = (z ^ (z >> 27u)) * 0x94D049BB133111EBull;
        return z ^ (z >> 31u);
    }

    [[nodiscard]] u32 next_u32() noexcept { return static_cast<u32>(next_u64() >> 32u); }

    // Uniform in [0, 1). Uses the top 53 bits so the value maps exactly onto a
    // double's significand with no rounding drift.
    [[nodiscard]] f64 next_f64() noexcept {
        constexpr f64 kInv = 1.0 / 9007199254740992.0; // 2^-53
        return static_cast<f64>(next_u64() >> 11u) * kInv;
    }

    [[nodiscard]] f32 next_f32() noexcept { return static_cast<f32>(next_f64()); }

    // Uniform integer in [low, high]. Returns low for an empty or inverted range.
    [[nodiscard]] u32 next_range(u32 low, u32 high) noexcept {
        if (high <= low) {
            return low;
        }
        const u64 span = static_cast<u64>(high) - low + 1u;
        return low + static_cast<u32>(next_u64() % span);
    }

    // Derives an independent sub-stream from the current state without consuming
    // the parent beyond the seed mix (useful for per-entity RNGs).
    [[nodiscard]] static DeterministicRng fork(u64 tag) noexcept {
        return DeterministicRng(0x9E3779B97F4A7C15ull ^ (tag + 0xBF58476D1CE4E5B9ull));
    }

    [[nodiscard]] u64 state() const noexcept { return state_; }
    void set_state(u64 state) noexcept { state_ = state; }

    // Checkpoint helpers used by replay/save.
    [[nodiscard]] u64 snapshot() const noexcept { return state_; }
    void restore(u64 saved) noexcept { state_ = saved; }

private:
    u64 state_;
};


// ==== scatter (merged into DeterministicRng.h) ====

// Scatter: uniform random directions and points, built on the
// core DeterministicRng (splitmix64 — identical streams on every
// platform, which makes scatter reproducible in replays/tests).
//
// Distributions: unit vectors by rejection inside the unit sphere
// (uniform on the surface), points in a sphere by radius *
// cbrt(uniform) scaling (uniform in volume), cone samples uniform
// in solid angle, hemisphere by reflection of a full-sphere sample.


namespace scatter {

// Uniformly distributed unit vector (rejection sampling).
[[nodiscard]] Vec3 unit_vector(DeterministicRng& rng);
// Uniform point inside the unit sphere (not normalized).
[[nodiscard]] Vec3 point_in_unit_sphere(DeterministicRng& rng);
// Uniform unit vector in the 2D plane.
[[nodiscard]] Vec2 unit_vector_2d(DeterministicRng& rng);
// Uniform unit vector with dot(result, normal) >= 0.
[[nodiscard]] Vec3 hemisphere_vector(DeterministicRng& rng, const Vec3& normal);
// Uniform unit vector within a cone of the given half-angle
// (radians, clamped to [0, pi]) around dir.
[[nodiscard]] Vec3 cone_vector(DeterministicRng& rng, const Vec3& dir, f32 half_angle_radians);

// Uniform point in an axis-aligned box (invalid box: its center).
[[nodiscard]] Vec3 point_in_box(DeterministicRng& rng, const AABB& box);
// Uniform point in a sphere (radius sanitized to >= 0).
[[nodiscard]] Vec3 point_in_sphere(DeterministicRng& rng, const Vec3& center, f32 radius);

// Uniform integer in [lo, hi] inclusive (lo > hi swaps).
[[nodiscard]] i64 rand_range_i64(DeterministicRng& rng, i64 lo, i64 hi);
// Uniform double in [lo, hi) (degenerate range returns lo).
[[nodiscard]] f64 rand_range_f64(DeterministicRng& rng, f64 lo, f64 hi);

} // namespace whale::scatter


// ==== lfsr (merged into DeterministicRng.h) ====

// Lfsr: maximal-length linear feedback shift registers for
// widths 2..12 bits, in the spirit of the engine's
// FLinearFeedbackShiftRegister. The register cycles through
// every nonzero state (period 2^n - 1); returned values are
// (state - 1) after each step, a permutation of [0, 2^n - 1).
// The with-last variant inserts the final value 2^n - 1 once
// per cycle (via a 0 sentinel state), permuting [0, 2^n).
//
// One instance holds one state shared across widths, exactly
// like the engine class: mixing widths on one instance is
// legal but the state carries over between the calls.
//
// Documented correction: the engine's 11-bit tap pair repeats
// bit 10 twice, which XORs to a permanent 0 feedback; the
// state then shifts itself to death (0) and sticks. Whale uses
// bits {10, 1} there -- verified maximal (full period 2047) --
// and every other width keeps the engine's taps verbatim, so
// sequences match the engine for n != 11. Verified exhaustively
// in tests: period and permutation for every width 2..12.
//
// Own deviations, documented:
//  - Widths outside [2, 12] return 0 without advancing the
//    state instead of asserting.
//  - reset()/state()/period_for() are Whale additions.



namespace lfsr {

class LinearFeedbackShiftRegister {
public:
    LinearFeedbackShiftRegister() = default;

    // Next value in [0, 2^n - 2]; the sequence over one period
    // (2^n - 1 values) is a permutation of that range.
    [[nodiscard]] u32 next_value(u32 bits) {
        return step(bits, /*include_last=*/false);
    }

    // Next value in [0, 2^n - 1]; over a full cycle of 2^n
    // calls every value in the range appears exactly once.
    [[nodiscard]] u32 next_value_with_last(u32 bits) {
        return step(bits, /*include_last=*/true);
    }

    void reset() noexcept { state_ = kStartState; }
    [[nodiscard]] u32 state() const noexcept { return state_; }

    [[nodiscard]] static bool is_valid_bits(u32 bits) noexcept {
        return bits >= 2 && bits <= 12;
    }
    // Full-period length 2^n - 1; 0 for an unsupported width.
    [[nodiscard]] static constexpr u32 period_for(u32 bits) noexcept {
        return is_valid_bits(bits) ? static_cast<u32>((1u << bits) - 1u) : 0u;
    }

private:
    static constexpr u32 kStartState = 1;

    struct TapSet {
        std::array<u32, 4> taps{};
        int count = 0;
        u32 mask = 0;
    };

    [[nodiscard]] static TapSet taps_for(u32 bits) noexcept {
        TapSet set;
        set.mask = (1u << bits) - 1u;
        switch (bits) {
            case 2: set.taps = {1u << 1, 1u << 0}; set.count = 2; break;
            case 3: set.taps = {1u << 2, 1u << 1}; set.count = 2; break;
            case 4: set.taps = {1u << 3, 1u << 2}; set.count = 2; break;
            case 5: set.taps = {1u << 4, 1u << 2}; set.count = 2; break;
            case 6: set.taps = {1u << 5, 1u << 4}; set.count = 2; break;
            case 7: set.taps = {1u << 6, 1u << 5}; set.count = 2; break;
            case 8: set.taps = {1u << 7, 1u << 5, 1u << 4, 1u << 3}; set.count = 4; break;
            case 9: set.taps = {1u << 8, 1u << 4}; set.count = 2; break;
            case 10: set.taps = {1u << 9, 1u << 6}; set.count = 2; break;
            // Corrected pair (engine repeats bit 10; see header).
            case 11: set.taps = {1u << 10, 1u << 1}; set.count = 2; break;
            case 12: set.taps = {1u << 11, 1u << 10, 1u << 9, 1u << 3}; set.count = 4; break;
            default: break;
        }
        return set;
    }

    u32 step(u32 bits, bool include_last) noexcept {
        if (!is_valid_bits(bits)) {
            return 0;
        }
        const TapSet taps = taps_for(bits);
        if (include_last && state_ == 0) {
            state_ = kStartState;
            return taps.mask;
        }
        u32 tap = 0;
        for (int i = 0; i < taps.count; ++i) {
            tap ^= (taps.taps[static_cast<usize>(i)] & state_) != 0 ? 1u : 0u;
        }
        state_ = ((state_ << 1) | tap) & taps.mask;
        const u32 value = (state_ - 1u) % taps.mask;
        if (include_last && state_ == kStartState) {
            state_ = 0;
        }
        return value;
    }

    u32 state_ = kStartState;
};

} // namespace whale::lfsr


// ==== sobol-tables (merged into DeterministicRng.h) ====

// Sobol direction numbers: the standard 24-bit Joe-Kuo tables
// for dimensions 0..15, 32 entries each (index bit i pairs with
// entry i). Mathematical constants of the Sobol sequence,
// laid out as [dim][bit].


namespace sobol::detail {

inline constexpr u32 kDirectionNumbers[16][32] = {
    { 0x000001, 0x000002, 0x000004, 0x000008, 0x000010, 0x000020, 0x000040, 0x000080, 0x000100, 0x000200, 0x000400, 0x000800, 0x001000, 0x002000, 0x004000, 0x008000, 0x010000, 0x020000, 0x040000, 0x080000, 0x100000, 0x200000, 0x400000, 0x800000, 0x000000, 0x000000, 0x000000, 0x000000, 0x000000, 0x000000, 0x000000, 0x000000 },
    { 0x800000, 0x400000, 0x200000, 0x100000, 0x080000, 0x040000, 0x020000, 0x010000, 0x008000, 0x004000, 0x002000, 0x001000, 0x000800, 0x000400, 0x000200, 0x000100, 0x000080, 0x000040, 0x000020, 0x000010, 0x000008, 0x000004, 0x000002, 0x000001, 0x000000, 0x000000, 0x000000, 0x000000, 0x000000, 0x000000, 0x000000, 0x000000 },
    { 0x800000, 0xc00000, 0xa00000, 0xf00000, 0x880000, 0xcc0000, 0xaa0000, 0xff0000, 0x808000, 0xc0c000, 0xa0a000, 0xf0f000, 0x888800, 0xcccc00, 0xaaaa00, 0xffff00, 0x800080, 0xc000c0, 0xa000a0, 0xf000f0, 0x880088, 0xcc00cc, 0xaa00aa, 0xff00ff, 0x808080, 0xc0c0c0, 0xa0a0a0, 0xf0f0f0, 0x888888, 0xcccccc, 0xaaaaaa, 0xffffff },
    { 0x800000, 0xc00000, 0x600000, 0x900000, 0xe80000, 0x5c0000, 0x8e0000, 0xc50000, 0x688000, 0x9cc000, 0xee6000, 0x559000, 0x806800, 0xc09c00, 0x60ee00, 0x905500, 0xe88080, 0x5cc0c0, 0x8e6060, 0xc59090, 0x6868e8, 0x9c9c5c, 0xeeee8e, 0x5555c5, 0x8000e8, 0xc0005c, 0x60008e, 0x9000c5, 0xe80068, 0x5c009c, 0x8e00ee, 0xc50055 },
    { 0x800000, 0xc00000, 0x200000, 0x500000, 0xf80000, 0x740000, 0xa20000, 0x930000, 0xd88000, 0x254000, 0x59e000, 0xe6d000, 0x780800, 0xb40c00, 0x820200, 0xc30500, 0x208f80, 0x514740, 0xfbea20, 0x75d930, 0xa08588, 0x914e54, 0xdbe79e, 0x25db6d, 0x588000, 0xe54000, 0x79e000, 0xb6d000, 0x800800, 0xc00c00, 0x200200, 0x500500 },
    { 0x800000, 0x400000, 0x200000, 0xb00000, 0xf80000, 0xdc0000, 0x7a0000, 0x9d0000, 0x5a8000, 0x2fc000, 0xa16000, 0xf0b000, 0xda8800, 0x6fc400, 0x816200, 0x40bb00, 0x228780, 0xb3c9c0, 0xfb65a0, 0xddb2d0, 0x780228, 0x9c0b3c, 0x5a0fb6, 0x2d0ddb, 0xa28780, 0xf3c9c0, 0xdb65a0, 0x6db2d0, 0x800228, 0x400b3c, 0x200fb6, 0xb00ddb },
    { 0x800000, 0x400000, 0x600000, 0x300000, 0xc80000, 0x240000, 0x560000, 0xfb0000, 0xe08000, 0x704000, 0xa86000, 0x143000, 0x9ec800, 0xdf2400, 0xb6d600, 0x8bbb00, 0x480080, 0x640040, 0x360060, 0xcb0030, 0x2880c8, 0x544024, 0xfe6056, 0xef30fb, 0x7e48e0, 0xaf6470, 0x1eb6a8, 0x9f8b14, 0xd6c81e, 0xbb249f, 0x80d6d6, 0x40bbbb },
    { 0x800000, 0xc00000, 0xa00000, 0xd00000, 0x580000, 0x940000, 0x3e0000, 0xe30000, 0xbe8000, 0x23c000, 0x1e2000, 0xf31000, 0x467800, 0x678400, 0x784600, 0x846700, 0xc67880, 0xa784c0, 0xd846a0, 0x5467d0, 0x9e78d8, 0x338454, 0xe6469e, 0xb76733, 0x20f866, 0x104477, 0xf86680, 0x4477c0, 0x668020, 0x77c010, 0x8020f8, 0xc01044 },
    { 0x800000, 0x400000, 0xa00000, 0x500000, 0x880000, 0x240000, 0x120000, 0x2d0000, 0x768000, 0x9e4000, 0x082000, 0x641000, 0xb22800, 0x7d1400, 0xfea200, 0xba4900, 0x1a2480, 0x491b40, 0xc4b5a0, 0xe37390, 0xf68008, 0xde4004, 0xa8200a, 0x341005, 0x3a2808, 0x591402, 0xeca201, 0x974902, 0x6ca487, 0xd75b49, 0xcc95a0, 0x876396 },
    { 0x800000, 0x400000, 0xa00000, 0x500000, 0x280000, 0xd40000, 0x6a0000, 0x710000, 0x388000, 0x584000, 0xea2000, 0x311000, 0x98a800, 0x085400, 0xc22a00, 0xe52500, 0xf2b280, 0x794840, 0xfaa420, 0xbd7310, 0x18a808, 0x485404, 0x622a0a, 0xb52505, 0xdab282, 0xad484d, 0x90a426, 0xcc7317, 0x20280b, 0x101401, 0x880a04, 0x843506 },
    { 0x800000, 0x400000, 0xe00000, 0xb00000, 0x980000, 0x940000, 0x8a0000, 0x5b0000, 0x338000, 0xd9c000, 0x722000, 0x3f1000, 0xc1b800, 0xa6ec00, 0x538600, 0x29f500, 0x0a3a80, 0x1b2ac0, 0xd392e0, 0x69ff70, 0xea3808, 0xab2c04, 0x4ba60e, 0xfde50b, 0x600289, 0xf006c9, 0x7834e8, 0x241a75, 0x123a8b, 0xcf2ac9, 0xb992e9, 0x82ff78 },
    { 0x800000, 0x400000, 0xa00000, 0x100000, 0x080000, 0x6c0000, 0x9e0000, 0x230000, 0x578000, 0xadc000, 0x7fa000, 0x91d000, 0x498800, 0xced400, 0x880a00, 0x2c0f00, 0x3e0d80, 0x3317c0, 0x5fb060, 0xc1f8b0, 0xe18d88, 0xb2d7c4, 0x1e106a, 0x6328b1, 0xf78588, 0xbdc3c2, 0x77ba63, 0xfdf7b3, 0xd7800d, 0xedc008, 0xdfa004, 0x81d00a },
    { 0x800000, 0x400000, 0x200000, 0x300000, 0x580000, 0xac0000, 0x960000, 0x2b0000, 0xd48000, 0x094000, 0xe2a000, 0x525000, 0x4e2800, 0xc71c00, 0x629e00, 0x126700, 0x6e1380, 0xf731c0, 0x3a98a0, 0xbe4490, 0xf83b88, 0xdc2dc4, 0xee06a2, 0xb72393, 0x1aa80d, 0x8e5c0e, 0xa03e0b, 0x703701, 0x783b88, 0x9c2dca, 0xce06a7, 0x872397 },
    { 0x800000, 0xc00000, 0xa00000, 0x500000, 0xf80000, 0x8c0000, 0xe20000, 0x330000, 0x0f8000, 0x214000, 0x95a000, 0x5e7000, 0xd80800, 0x1c2400, 0xba1600, 0xef3700, 0x158680, 0x9e6fc0, 0x781b60, 0x4c3490, 0x420e88, 0x630bcc, 0xf7ad6a, 0xad7395, 0x778007, 0x6d4004, 0xd7a004, 0x3d7006, 0x2f880f, 0xb1640a, 0xcdb607, 0x824706 },
    { 0x800000, 0xc00000, 0x600000, 0x900000, 0x380000, 0xc40000, 0x420000, 0xa30000, 0xf18000, 0xaa4000, 0xfce000, 0x851000, 0xe00800, 0x500c00, 0x580600, 0x540900, 0x7a0380, 0x670c40, 0xb38420, 0x094a30, 0x0d6f18, 0x2f5aa4, 0x1ce7ce, 0xd51451, 0xb80000, 0x040000, 0x220000, 0x330000, 0xc98000, 0x6e4000, 0xbee000, 0x261000 },
    { 0x800000, 0x400000, 0x200000, 0xf00000, 0xa80000, 0x540000, 0x9a0000, 0x9d0000, 0x1e8000, 0x5cc000, 0x7d2000, 0x8d1000, 0x248800, 0x71c400, 0xeba200, 0x75df00, 0x6ba280, 0x35d140, 0x4ba3a0, 0xc5d2d0, 0xe3a168, 0x91db8c, 0x79aef2, 0x0cdf41, 0x672a80, 0x501540, 0x1a01a0, 0xdd0dd0, 0x3e83e8, 0xaccacc, 0xd52d52, 0xd91d91 },
};

} // namespace whale::sobol::detail


// ==== sobol (merged into DeterministicRng.h) ====

// Sobol: Sobol quasi-random sequences in the spirit of the
// engine's FSobol -- low-discrepancy points in [0, 1) for
// dimensions 0..15, evaluated directly from the index (each
// set index bit XORs one 24-bit direction number) or stepped
// incrementally through Gray-code transitions.
//
// Semantics carried over from the engine version:
//  - evaluate(index, dim, seed): result bits start from
//    seed & 0xFFFFFF, then XOR direction_number[dim][i] for
//    every set index bit i; scaled by 2^-24 into [0, 1).
//  - next(index, dim, value): value at index-1 advanced to
//    index by XORing the Gray number for ctz(index); index 0
//    returns the input value unchanged.
//  - Gray numbers are the cumulative XOR of direction numbers
//    (gray[c] = D[0] ^ ... ^ D[c]), matching the engine's
//    dedicated Gray table (spot-verified in tests).
//
// Not carried over: the engine's per-cell scrambled variants
// (2D/3D cell Sobol with their own large tables) are omitted;
// use seed scrambling per dimension instead.
//
// Own additions, documented:
//  - Dimensions outside [0, 15] evaluate to 0 / pass through
//    instead of asserting (fail-safe house style).
//  - direction_number()/gray_number() accessors and the
//    stateful Sequence generator.




namespace sobol {

class Sobol {
public:
    static constexpr int max_dimension = 15;

    [[nodiscard]] static bool is_valid_dimension(int dimension) noexcept {
        return dimension >= 0 && dimension <= max_dimension;
    }

    [[nodiscard]] static u32 direction_number(int dimension, int bit) noexcept {
        if (!is_valid_dimension(dimension) || bit < 0 || bit >= 32) {
            return 0;
        }
        return detail::kDirectionNumbers[dimension][bit];
    }

    // Cumulative XOR of direction numbers [0..changed_bit].
    [[nodiscard]] static u32 gray_number(int dimension, int changed_bit) noexcept {
        u32 result = 0;
        for (int i = 0; i <= changed_bit; ++i) {
            result ^= direction_number(dimension, i);
        }
        return result;
    }

    [[nodiscard]] static f32 evaluate(u32 index, int dimension, u32 seed = 0) noexcept {
        if (!is_valid_dimension(dimension)) {
            return 0.0f;
        }
        u32 result = seed & 0xFFFFFFu;
        for (int i = 0; i < 32; ++i) {
            if (((index >> i) & 1u) != 0) {
                result ^= detail::kDirectionNumbers[dimension][i];
            }
        }
        return static_cast<f32>(result) * 5.96046448e-08f; // 2^-24
    }

    [[nodiscard]] static f32 next(u32 index, int dimension, f32 value) noexcept {
        if (index == 0) {
            return value;
        }
        if (!is_valid_dimension(dimension)) {
            return value;
        }
        u32 result = 0;
        if (value > 0.0f) {
            result = value >= 1.0f ? 0xFFFFFFu
                                   : static_cast<u32>(value * 16777216.0f) & 0xFFFFFFu;
        }
        const int changed_bit = std::countr_zero(index) & 31;
        result ^= gray_number(dimension, changed_bit);
        return static_cast<f32>(result) * 5.96046448e-08f; // 2^-24
    }
};

// Stateful generator: repeated next_value() walks the sequence
// for one dimension/seed, starting from index 0's value.
class Sequence {
public:
    explicit Sequence(int dimension, u32 seed = 0) noexcept
        : dimension_(dimension), value_(Sobol::evaluate(0, dimension, seed)) {}

    f32 next_value() noexcept {
        ++index_;
        value_ = Sobol::next(index_, dimension_, value_);
        return value_;
    }

    [[nodiscard]] f32 current() const noexcept { return value_; }
    [[nodiscard]] u32 index() const noexcept { return index_; }
    [[nodiscard]] int dimension() const noexcept { return dimension_; }

    void reset(u32 seed = 0) noexcept {
        index_ = 0;
        value_ = Sobol::evaluate(0, dimension_, seed);
    }

private:
    int dimension_;
    u32 index_ = 0;
    f32 value_ = 0.0f;
};

} // namespace whale::sobol


// Sobol direction numbers: the standard 24-bit Joe-Kuo tables
// for dimensions 0..15, 32 entries each (index bit i pairs with
// entry i). Mathematical constants of the Sobol sequence,
// laid out as [dim][bit].


namespace sobol::detail {


} // namespace whale::sobol::detail


// ==== halton (merged into DeterministicRng.h) ====

// Halton: Halton radical-inverse quasi-random sequences in the
// spirit of the engine's Halton() -- the digit-reversal of the
// index in a given base, accumulated as a base-B fraction.
// Dimension 1 in base 2 is the van der Corput sequence; the
// classic multidimensional Halton uses the first primes as
// bases per dimension (2, 3, 5, 7, 11, ...). Index 0 maps to
// the origin; callers usually start at index 1 to skip it.
//
// Semantics carried over from the engine version:
//  - halton(index, base) sums digit_i * base^-(i+1) over the
//    base-B digits of index, least significant digit first.
//  - Index 0 yields 0.
//
// Own deviations, documented:
//  - Bases below 2 return 0 instead of hanging (base 1) or
//    dividing by zero (base 0).
//  - The accumulation runs in double and casts once to float
//    (the engine accumulates in float); dyadic values such as
//    base 2 agree bit-for-bit either way.
//  - halton_2d()/halton_point() convenience wrappers.



namespace halton {

// Radical inverse of index in the given base, in [0, 1).
// Bases below 2 return 0.
[[nodiscard]] inline f32 halton(u32 index, u32 base) noexcept {
    if (base < 2) {
        return 0.0f;
    }
    f64 result = 0.0;
    f64 fraction = 1.0 / static_cast<f64>(base);
    u32 remaining = index;
    while (remaining > 0) {
        result += static_cast<f64>(remaining % base) * fraction;
        remaining /= base;
        fraction /= static_cast<f64>(base);
    }
    return static_cast<f32>(result);
}

// The classic (2, 3) Halton point (index 1 starts the sequence
// past the origin).
[[nodiscard]] inline Vec2 halton_2d(u32 index) noexcept {
    return Vec2{halton(index, 2), halton(index, 3)};
}

// One Halton point with a caller-chosen base per dimension.
[[nodiscard]] inline std::vector<f32> halton_point(u32 index,
                                                   std::span<const u32> bases) noexcept {
    std::vector<f32> point;
    point.reserve(bases.size());
    for (const u32 base : bases) {
        point.push_back(halton(index, base));
    }
    return point;
}

} // namespace whale::halton


} // namespace whale
