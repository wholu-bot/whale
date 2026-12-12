// FFI smoke test for the Rust physics bridge
// (WHALE_PHYSICS_RUST_BRIDGE): analytic volumes through the public
// ShapeDesc API and shape cache keys through the C ABI directly
// (make_key itself is private and Jolt shape creation is out of scope
// for this smoke).

#include "whale/physics/PhysicsTypes.h"

#include <cmath>
#include <cstdint>
#include <cstdio>

extern "C" {

struct WhalePhysicsShapeDescView {
    std::uint8_t ty;
    float half_extents[3];
    float radius;
    float half_height;
    float offset[3];
    float rotation[4];
    std::uint64_t geometry;
};

struct WhalePhysicsShapeKeyView {
    std::uint8_t ty;
    std::uint64_t geometry;
    std::int32_t values[12];
};

bool whale_physics_shape_make_key(const WhalePhysicsShapeDescView* view,
                                  WhalePhysicsShapeKeyView* out);
float whale_physics_shape_analytic_volume(const WhalePhysicsShapeDescView* view);

} // extern "C"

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
    using namespace whale;
    using namespace whale::physics;

    const ShapeDesc box = ShapeDesc::box({0.5f, 0.25f, 1.0f});
    check(near(box.analytic_volume(), 1.0f), "box analytic volume is 8*he product");

    const ShapeDesc sphere = ShapeDesc::sphere(0.5f);
    check(near(sphere.analytic_volume(), 4.0f / 3.0f * 3.14159265358979323846f * 0.125f),
          "sphere analytic volume");

    const ShapeDesc capsule = ShapeDesc::capsule(0.5f, 0.5f);
    check(capsule.analytic_volume() > sphere.analytic_volume(), "capsule contains its sphere");

    const WhalePhysicsShapeDescView view{0,
                                         {0.5f, 0.25f, 1.0f},
                                         0.0f,
                                         0.0f,
                                         {0.0f, 0.0f, 0.0f},
                                         {0.0f, 0.0f, 0.0f, 1.0f},
                                         7};
    WhalePhysicsShapeKeyView key{};
    check(whale_physics_shape_make_key(&view, &key), "make_key succeeds for a box desc");
    check(key.ty == 0 && key.geometry == 7, "key carries type and geometry");
    check(key.values[0] == 5000 && key.values[1] == 2500 && key.values[2] == 10000,
          "half extents quantize to 1e-4 units");
    check(near(whale_physics_shape_analytic_volume(&view), box.analytic_volume()),
          "FFI analytic volume matches the C++ method");

    WhalePhysicsShapeDescView bad = view;
    bad.ty = 99;
    check(!whale_physics_shape_make_key(&bad, &key), "unknown type tag is refused");
    check(whale_physics_shape_analytic_volume(&bad) == 0.0f, "unknown type volume is zero");
    check(!whale_physics_shape_make_key(nullptr, &key), "null desc is refused");

    return failures == 0 ? 0 : 1;
}
