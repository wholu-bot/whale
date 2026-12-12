// FFI smoke test for the Rust scene bridge (WHALE_SCENE_RUST_BRIDGE):
// scene-JSON discrimination and entity counting through the public API.

#include "whale/scene/Scene.h"
#include "whale/scene/SceneSerialization.h"

#include <cstdio>
#include <string>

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
    whale::Scene scene;
    whale::ComponentRegistry components;
    (void)scene.create();
    (void)scene.create();

    const std::string saved = whale::save_scene_json(scene, components);
    check(whale::is_scene_json(saved), "saved document is recognized");
    std::uint32_t count = 0;
    check(whale::count_scene_json_entities(saved, count), "entity count succeeds");
    check(count == 2, "entity count matches the created entities");
    check(!whale::is_scene_json("{}"), "empty object is not a scene document");
    std::uint32_t ignored = 0;
    check(!whale::count_scene_json_entities("{}", ignored), "non-scene text has no count");

    return failures == 0 ? 0 : 1;
}
