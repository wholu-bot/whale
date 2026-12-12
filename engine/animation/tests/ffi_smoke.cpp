// FFI smoke test for the Rust animation bridge
// (WHALE_ANIMATION_RUST_BRIDGE): clip-time wrapping, retarget time,
// name hashing and motion-tag naming through the public C++ API.

#include "whale/animation/MotionDatabase.h"
#include "whale/animation/Retarget.h"
#include "whale/animation/Sampler.h"
#include "whale/animation/Skeleton.h"

#include <cstdio>
#include <string>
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
    using namespace whale::anim;

    check(wrap_clip_time(5.0f, 2.0f, true) == 1.0f, "looping wraps past the end");
    check(wrap_clip_time(-0.5f, 2.0f, true) == 1.5f, "looping wraps before the start");
    check(wrap_clip_time(5.0f, 2.0f, false) == 2.0f, "clamped time stops at duration");
    check(wrap_clip_time(1.0f, 0.0f, true) == 0.0f, "zero duration collapses to zero");
    check(retarget_time(0.25f, 2.0f, true) == 0.5f, "retarget maps normalized time");

    check(hash_name("hips") == hash_name("hips"), "hash is deterministic");
    check(hash_name("hips") != hash_name("spine"), "distinct names hash apart");

    const std::uint32_t walk = motion_tag_from_name("walk");
    check(walk != 0, "known tag name resolves to a bit");
    check(std::string_view(motion_tag_name(walk)) == "walk", "tag name round-trips");
    check(motion_tag_from_name("nope") == 0, "unknown tag name is zero");
    const std::string list = motion_tag_list(motion_tag_from_name("idle") | walk);
    check(list == "idle|walk", "tag list joins with pipes");

    return failures == 0 ? 0 : 1;
}
