// FFI smoke test for the Rust cloth bridge (WHALE_CLOTH_RUST_BRIDGE):
// procedural cape generation through the public C++ API.

#include "whale/cloth/ClothCharacter.h"

#include <cmath>
#include <cstdio>

namespace {

int failures = 0;

void check(bool condition, const char* what) {
    if (!condition) {
        std::fprintf(stderr, "ffi_smoke: check failed: %s\n", what);
        ++failures;
    }
}

bool near(float a, float b, float eps = 1e-5f) {
    return std::fabs(a - b) <= eps;
}

} // namespace

int main() {
    using namespace whale::cloth;

    CapeDesc desc;
    desc.columns = 4;
    desc.rows = 3;
    desc.width = 0.9f;
    desc.length = 1.2f;
    desc.top_center = {0.0f, 1.5f, -0.1f};
    desc.right = {1.0f, 0.0f, 0.0f};
    desc.down = {0.0f, -1.0f, 0.0f};
    desc.pinned_rows = 1;
    desc.upper_joint = 0;
    desc.lower_joint = 1;
    desc.blend_rows = 1.0f;

    const ClothDesc cape = make_cape(desc);
    check(cape.rest_positions.size() == 12, "4x3 grid has 12 vertices");
    check(cape.indices.size() == 36, "triangle list has 18 triangles");
    check(cape.uvs.size() == 12 && cape.pinned.size() == 12 && cape.skin.size() == 12,
          "per-vertex arrays match the grid");
    check(cape.pinned[0] == 1 && cape.pinned[4] == 0, "only the top row is pinned");
    check(near(cape.rest_positions[0].x, -0.45f) && near(cape.rest_positions[0].y, 1.5f) &&
              near(cape.rest_positions[0].z, -0.1f),
          "first vertex sits at the top-left corner");
    check(cape.skin[0].joint[0] == 0 && cape.skin[0].joint[1] == 1, "skin joints are wired");
    check(near(cape.animation_weights[0], 1.0f), "pinned row is fully goal-driven");

    CapeDesc degenerate = desc;
    degenerate.columns = 1;
    const ClothDesc empty = make_cape(degenerate);
    check(empty.rest_positions.empty(), "degenerate cape stays empty");

    return failures == 0 ? 0 : 1;
}
