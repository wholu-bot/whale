// FFI smoke test for the Rust core bridge (WHALE_CORE_RUST_BRIDGE): the
// PageKeyHash functor delegates to the Rust staticlib when the bridge is
// on. The expected value is recomputed here straight from the documented
// mix so a drift in either copy is caught.

#include "whale/terrain/PagedHeightfield.h"

#include <cstdint>
#include <cstdio>

namespace {

int failures = 0;

void check(bool condition, const char* what) {
    if (!condition) {
        std::fprintf(stderr, "ffi_smoke: check failed: %s\n", what);
        ++failures;
    }
}

std::uint64_t expected_hash(std::uint32_t level, std::int32_t x, std::int32_t z) {
    std::uint64_t value = static_cast<std::uint64_t>(level) * 0x9E3779B97F4A7C15ull;
    value ^= static_cast<std::uint64_t>(static_cast<std::uint32_t>(x)) * 0xC2B2AE3D27D4EB4Full;
    value ^= static_cast<std::uint64_t>(static_cast<std::uint32_t>(z)) * 0x165667B19E3779F9ull;
    value ^= value >> 29u;
    return value;
}

} // namespace

int main() {
    using namespace whale::terrain;

    const PageKeyHash hash;
    check(hash(PageKey{2, -3, 5}) == static_cast<std::size_t>(expected_hash(2, -3, 5)),
          "hash matches the documented mix");
    check(hash(PageKey{0, 0, 0}) == static_cast<std::size_t>(expected_hash(0, 0, 0)),
          "zero key hashes through the same mix");
    check(hash(PageKey{2, -3, 5}) != hash(PageKey{2, -3, 6}), "distinct keys hash apart");

    return failures == 0 ? 0 : 1;
}
