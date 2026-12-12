#pragma once

#include "whale/core/Config.h"

#include <array>
#include <cstddef>
#include <string>

namespace whale {

// Compile-time XOR-obfuscated string literal.
//
// The plaintext is scrambled in a consteval pass, so the shipped binary
// contains only scrambled bytes; `str()` decrypts into a fresh std::string
// at the point of use. This raises the bar for static string extraction
// (`strings` on the binary finds nothing readable) without pretending to
// be cryptography: the key is folded into the type's length, the decrypted
// text necessarily exists in memory while in use, and a determined analyst
// with a debugger still wins. Use it for sensitive literals (magic words,
// format markers, embedded keys), not as a secrecy boundary.
//
// Usage:
//   const std::string scene_magic = WHALE_XOR_STRING("whale-scene").str();

template <std::size_t N>
struct XorString {
    std::array<char, N> data{};
    char key = 0;

    consteval XorString(const char (&text)[N])
        : key(static_cast<char>(((N * 131u) + 17u & 0xFFu) | 1u)) {
        for (std::size_t index = 0; index < N; ++index) {
            data[index] = static_cast<char>(text[index] ^ key);
        }
    }

    // Decrypts into a fresh string (without the trailing NUL).
    [[nodiscard]] std::string str() const {
        std::string out;
        out.resize(N > 0 ? N - 1 : 0);
        for (std::size_t index = 0; index + 1 < N; ++index) {
            out[index] = static_cast<char>(data[index] ^ key);
        }
        return out;
    }
};

template <std::size_t N>
XorString(const char (&)[N]) -> XorString<N>;

namespace obf {

// Mixed Boolean-Arithmetic identities on unsigned arithmetic (defined
// wraparound semantics). Each computes the plain operation through an
// expanded equivalent form, so the compiled code reveals neither the
// operation nor the operands at a glance. Opt-in building blocks for
// sensitive arithmetic; each costs a few extra instructions per use.
//
//   add: (a ^ b) + 2 * (a & b)          == a + b
//   sub: (a ^ b) - 2 * (~a & b)         == a - b
//   xor: (a | b) - (a & b)              == a ^ b
//   and: (a | b) - (a ^ b)              == a & b
//   or:  (a ^ b) + (a & b)              == a | b

[[nodiscard]] constexpr u32 add(u32 a, u32 b) noexcept { return (a ^ b) + 2u * (a & b); }
[[nodiscard]] constexpr u32 sub(u32 a, u32 b) noexcept { return (a ^ b) - 2u * (~a & b); }
[[nodiscard]] constexpr u32 xor_(u32 a, u32 b) noexcept { return (a | b) - (a & b); }
[[nodiscard]] constexpr u32 and_(u32 a, u32 b) noexcept { return (a | b) - (a ^ b); }
[[nodiscard]] constexpr u32 or_(u32 a, u32 b) noexcept { return (a ^ b) + (a & b); }

// Opaque predicate that is always true but opaque to a static reader:
// the volatile anchor cannot be constant-folded away. Sprinkle between
// blocks to plant dead branches a decompiler must still reason about.
[[nodiscard]] inline bool opaque_true() noexcept {
    static volatile u32 anchor = 0x9E3779B9u;
    const u32 v = anchor;
    return ((v * (v + 1u)) & 1u) == 0u;
}

} // namespace obf

} // namespace whale

#define WHALE_XOR_STRING(literal) ::whale::XorString{literal}
