// FFI smoke test for the Rust material bridge (WHALE_MATERIAL_RUST_BRIDGE).
// The hashing helpers are header-inline, so with the bridge on every
// consumer sees the delegation to the Rust staticlib.

#include "whale/material/MaterialHash.h"

#include <bit>
#include <cstdint>
#include <cstdio>
#include <string_view>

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
    using namespace whale::material;

    // Independent FNV-1a walk written straight from the definition.
    std::uint64_t expected = kMaterialHashOffset;
    for (const char c : std::string_view("abc")) {
        expected ^= static_cast<std::uint64_t>(static_cast<std::uint8_t>(c));
        expected *= kMaterialHashPrime;
    }
    check(hash_bytes(kMaterialHashOffset, "abc", 3) == expected, "hash_bytes matches FNV walk");
    check(hash_bytes(7, "", 0) == 7, "empty input returns the seed");
    check(hash_string(7, "abc") == hash_bytes(hash_u64(7, 3), "abc", 3),
          "hash_string folds length then bytes");
    check(hash_bool(9, true) == hash_u32(9, 1), "hash_bool delegates to hash_u32(1)");
    check(hash_f32(9, 1.5f) == hash_u32(9, std::bit_cast<std::uint32_t>(1.5f)),
          "hash_f32 hashes the bit pattern");

    return failures == 0 ? 0 : 1;
}
