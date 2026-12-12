// FFI smoke test for the Rust ECS bridge (WHALE_ECS_RUST_BRIDGE):
// EntityHandle validity delegation and pack/unpack helpers.

#include "whale/ecs/Ecs.h"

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
    using namespace whale::ecs;

    check(EntityHandle{3, 7}.is_valid(), "live handle is valid");
    check(!EntityHandle{kInvalidIndex, 7}.is_valid(), "invalid index is not valid");
    check(!EntityHandle{3, 0}.is_valid(), "serial zero is not valid");
    check(!EntityHandle{}.is_valid(), "default handle is not valid");

    const std::uint64_t packed = pack_entity(EntityHandle{3, 7});
    check(packed == ((7ull << 32u) | 3ull), "pack puts serial in the high half");
    const EntityHandle unpacked = unpack_entity(packed);
    check(unpacked.index == 3 && unpacked.serial == 7, "unpack round-trips");
    check(unpack_entity(pack_entity(EntityHandle{kInvalidIndex, 0})).index == kInvalidIndex,
          "invalid sentinel round-trips");

    return failures == 0 ? 0 : 1;
}
