#include "test_framework.h"
#include "whale/core/Array.h"
#include "whale/core/AtomicFile.h"
#include "whale/core/DeterministicRng.h"
#include "whale/core/HashMap.h"
#include "whale/core/JsonText.h"
#include "whale/core/Log.h"
#include "whale/core/Memory.h"
#include "whale/core/Subsystem.h"
#include "whale/core/Time.h"
#include "whale/math/AABB.h"
#include "whale/math/Mat4.h"
#include "whale/math/Math.h"
#include "whale/math/Quat.h"
#include "whale/math/Transform.h"
#include "whale/math/Vec.h"
#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <random>
#include <ranges>
#include <set>
#include <span>
#include <stdexcept>
#include <string_view>
#include <string>
#include <thread>
#include <utility>
#include <vector>

// Consolidated feature tests by host area. Each former
// per-feature test file keeps its own namespace section below:
// its TEST_CASE names, helpers and anonymous-namespace fixtures
// stay scoped exactly as they were when standalone.

// ==== sphere (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_sphere {


namespace {

using namespace whale;
using namespace whale::sphere;

constexpr f64 kPiD = 3.14159265358979323846;

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

} // namespace

TEST_CASE(sphere_contains_points_and_spheres) {
    const Sphere unit{Vec3{0, 0, 0}, 1.0f};
    CHECK(unit.contains_point(Vec3{0, 0, 0}));
    CHECK(unit.contains_point(Vec3{1, 0, 0})); // on the surface counts
    CHECK(!unit.contains_point(Vec3{1.1f, 0, 0}));
    CHECK(unit.contains_point(Vec3{1.1f, 0, 0}, 0.2f)); // tolerance admits it

    CHECK(unit.contains_sphere(Sphere{Vec3{0.5f, 0, 0}, 0.4f}));
    CHECK(!unit.contains_sphere(Sphere{Vec3{0.5f, 0, 0}, 0.6f}));
    CHECK(!unit.contains_sphere(Sphere{Vec3{2, 0, 0}, 0.1f}));
    CHECK(unit.contains_sphere(unit));

    // Negative radius sanitizes to a point sphere at the center.
    const Sphere degenerate{Vec3{1, 2, 3}, -5.0f};
    CHECK(degenerate.contains_point(Vec3{1, 2, 3}));
    CHECK(!degenerate.contains_point(Vec3{2, 2, 3}));
}

TEST_CASE(sphere_intersects_volume_area) {
    const Sphere a{Vec3{0, 0, 0}, 1.0f};
    CHECK(a.intersects(Sphere{Vec3{1.5f, 0, 0}, 1.0f}));
    CHECK(a.intersects(Sphere{Vec3{2, 0, 0}, 1.0f})); // touching counts
    CHECK(!a.intersects(Sphere{Vec3{2.1f, 0, 0}, 1.0f}));
    CHECK(a.intersects(Sphere{Vec3{2.1f, 0, 0}, 1.0f}, 0.2f));

    const Sphere unit2{Vec3{0, 0, 0}, 2.0f};
    CHECK_NEAR(unit2.volume(), (4.0 / 3.0) * kPiD * 8.0, 1e-9);
    CHECK_NEAR(unit2.surface_area(), 4.0 * kPiD * 4.0, 1e-9);
    CHECK_NEAR(Sphere{}.volume(), 0.0, 0.0);
}

TEST_CASE(sphere_merged_smallest_enclosing_pair) {
    const Sphere a{Vec3{0, 0, 0}, 1.0f};
    const Sphere b{Vec3{4, 0, 0}, 1.0f};
    const Sphere merged = Sphere::merged(a, b);
    CHECK_NEAR(merged.center.x, 2.0, 1e-6);
    CHECK_NEAR(merged.radius, 3.0, 1e-6);
    CHECK(merged.contains_sphere(a));
    CHECK(merged.contains_sphere(b));

    // One inside the other: the outer wins unchanged.
    const Sphere outer{Vec3{0, 0, 0}, 5.0f};
    const Sphere inner{Vec3{1, 0, 0}, 1.0f};
    CHECK(Sphere::merged(outer, inner) == outer);
    CHECK(Sphere::merged(inner, outer) == outer);

    // Coincident centers: larger radius wins.
    const Sphere grown = Sphere::merged(Sphere{Vec3{1, 1, 1}, 1.0f}, Sphere{Vec3{1, 1, 1}, 3.0f});
    CHECK((grown == Sphere{Vec3{1, 1, 1}, 3.0f}));
}

TEST_CASE(sphere_from_points_growing_fit) {
    const std::vector<Vec3> points{Vec3{0, 0, 0}, Vec3{2, 0, 0}, Vec3{0, 2, 0}, Vec3{0, 0, 2}};
    const Sphere fitted = Sphere::from_points(points);
    for (const Vec3& point : points) {
        CHECK(fitted.contains_point(point, 1e-5f));
    }
    CHECK(fitted.radius > 1.0f && fitted.radius < 4.0f);

    const std::vector<Vec3> single{Vec3{3, 4, 5}};
    const Sphere one = Sphere::from_points(single);
    CHECK((one == Sphere{Vec3{3, 4, 5}, 0.0f}));
    CHECK(Sphere::from_points({}) == Sphere{});

    // expand_to_include grows stepwise and is a no-op inside.
    Sphere growing{Vec3{0, 0, 0}, 1.0f};
    growing.expand_to_include(Vec3{0.5f, 0, 0});
    CHECK((growing == Sphere{Vec3{0, 0, 0}, 1.0f}));
    growing.expand_to_include(Vec3{3, 0, 0});
    CHECK(growing.contains_point(Vec3{3, 0, 0}));
    CHECK_NEAR(growing.radius, 2.0, 1e-6);
    CHECK_NEAR(growing.center.x, 1.0, 1e-6);
}

TEST_CASE(sphere_transformed_by_matrix) {
    const Sphere unit{Vec3{1, 0, 0}, 0.5f};
    Mat4 scale = Mat4::identity();
    scale.m[0] = 3.0f;
    scale.m[5] = 2.0f;
    const Sphere scaled = unit.transformed(scale);
    check_near_vec(scaled.center, Vec3{3, 0, 0}, 1e-7f);
    CHECK_NEAR(scaled.radius, 1.5, 1e-6); // max axis scale wins

    Mat4 translate = Mat4::identity();
    translate.m[12] = 10.0f;
    const Sphere moved = unit.transformed(translate);
    check_near_vec(moved.center, Vec3{11, 0, 0}, 1e-7f);
    CHECK_NEAR(moved.radius, 0.5, 1e-7);
    (void)std::numeric_limits<f32>::quiet_NaN();
}

} // namespace test_sphere

// ==== bounds3 (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_bounds3 {


namespace {

using namespace whale;
using namespace whale::bounds3;

const AABB kUnit = AABB::from_min_max(Vec3{0, 0, 0}, Vec3{2, 3, 4});

void check_near_vec3(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

bool aabb_eq(const AABB& box, const Vec3& lo, const Vec3& hi) {
    return box.min.x == lo.x && box.min.y == lo.y && box.min.z == lo.z && box.max.x == hi.x &&
           box.max.y == hi.y && box.max.z == hi.z;
}

} // namespace

TEST_CASE(bounds3_measures) {
    CHECK_NEAR(volume(kUnit), 24.0, 1e-9);
    CHECK_NEAR(surface_area(kUnit), 2.0 * (2.0 * 3.0 + 3.0 * 4.0 + 4.0 * 2.0), 1e-9);
    CHECK_NEAR(diagonal_length(kUnit), std::sqrt(29.0f), 1e-5f);
    const AABB invalid;
    CHECK_NEAR(volume(invalid), 0.0, 0.0);
    CHECK_NEAR(surface_area(invalid), 0.0, 0.0);
    CHECK_NEAR(diagonal_length(invalid), 0.0f, 0.0f);
}

TEST_CASE(bounds3_from_points_and_hull) {
    const std::vector<Vec3> points{Vec3{1, 2, 3}, Vec3{-1, 5, 0}, Vec3{2, 2, 9}};
    const AABB fitted = from_points(points);
    CHECK(fitted.is_valid());
    CHECK(aabb_eq(fitted, Vec3{-1, 2, 0}, Vec3{2, 5, 9}));
    CHECK(!from_points({}).is_valid());
    // Non-finite points are skipped, not absorbed.
    const std::vector<Vec3> mixed{Vec3{std::numeric_limits<f32>::quiet_NaN(), 0, 0}, Vec3{1, 1, 1}};
    const AABB one = from_points(mixed);
    CHECK(aabb_eq(one, Vec3{1, 1, 1}, Vec3{1, 1, 1}));

    const AABB other = AABB::from_min_max(Vec3{-2, 1, -1}, Vec3{0, 2, 2});
    CHECK(aabb_eq(hull(kUnit, other), Vec3{-2, 0, -1}, Vec3{2, 3, 4}));
    CHECK(aabb_eq(hull(AABB{}, kUnit), Vec3{0, 0, 0}, Vec3{2, 3, 4}));
    CHECK(!hull(AABB{}, AABB{}).is_valid());
}

TEST_CASE(bounds3_closest_point_and_distance) {
    check_near_vec3(closest_point(kUnit, Vec3{1, 1, 1}), Vec3{1, 1, 1}, 0.0f);
    check_near_vec3(closest_point(kUnit, Vec3{-1, 9, 2}), Vec3{0, 3, 2}, 0.0f);
    check_near_vec3(closest_point(kUnit, Vec3{5, 1, -2}), Vec3{2, 1, 0}, 0.0f);
    CHECK_NEAR(distance_squared_to(kUnit, Vec3{1, 1, 1}), 0.0, 0.0);
    CHECK_NEAR(distance_squared_to(kUnit, Vec3{-1, 9, 2}), 1.0 + 36.0, 1e-9);
    CHECK_NEAR(distance_to(kUnit, Vec3{5, 1, -2}), std::sqrt(9.0 + 4.0), 1e-9);
    // Invalid box: closest is the point itself, distance 0.
    check_near_vec3(closest_point(AABB{}, Vec3{7, 8, 9}), Vec3{7, 8, 9}, 0.0f);
    CHECK_NEAR(distance_to(AABB{}, Vec3{7, 8, 9}), 0.0, 0.0);
}

TEST_CASE(bounds3_containment_strict_and_box) {
    CHECK(contains_interior(kUnit, Vec3{1, 1, 1}));
    CHECK(!contains_interior(kUnit, Vec3{0, 1, 1})); // on the face
    CHECK(!contains_interior(kUnit, Vec3{2, 3, 4})); // corner
    CHECK(!contains_interior(AABB{}, Vec3{0, 0, 0}));

    const AABB inner = AABB::from_min_max(Vec3{0, 0, 0}, Vec3{1, 1, 1});
    CHECK(contains_box(kUnit, inner)); // shared corner counts inclusively
    CHECK(contains_box(kUnit, kUnit));
    CHECK(!contains_box(inner, kUnit));
    CHECK(!contains_box(kUnit, AABB{}));
}

TEST_CASE(bounds3_overlap_closed_touching) {
    const AABB b = AABB::from_min_max(Vec3{1, 1, 1}, Vec3{3, 5, 9});
    const auto both = overlap_box(kUnit, b);
    REQUIRE(both.has_value());
    CHECK(aabb_eq(*both, Vec3{1, 1, 1}, Vec3{2, 3, 4}));

    // Sharing a face counts as overlapping (degenerate, zero volume).
    const AABB touching = AABB::from_min_max(Vec3{2, 0, 0}, Vec3{4, 3, 4});
    const auto face = overlap_box(kUnit, touching);
    REQUIRE(face.has_value());
    CHECK_NEAR(volume(*face), 0.0, 0.0);
    CHECK(aabb_eq(*face, Vec3{2, 0, 0}, Vec3{2, 3, 4}));

    const AABB far = AABB::from_min_max(Vec3{10, 0, 0}, Vec3{12, 1, 1});
    CHECK(!overlap_box(kUnit, far).has_value());
    CHECK(!overlap_box(kUnit, AABB{}).has_value());
}

TEST_CASE(bounds3_expand_shift_move) {
    const AABB grown = expanded_uniform(kUnit, 1.0f);
    CHECK(aabb_eq(grown, Vec3{-1, -1, -1}, Vec3{3, 4, 5}));
    const AABB by_vec = expanded_by(kUnit, Vec3{1, 2, 3});
    CHECK(aabb_eq(by_vec, Vec3{-1, -2, -3}, Vec3{3, 5, 7}));
    const AABB asym = expanded_asymmetric(kUnit, Vec3{1, 0, 0}, Vec3{0, 0, 5});
    CHECK(aabb_eq(asym, Vec3{-1, 0, 0}, Vec3{2, 3, 9}));
    // Over-shrink collapses each crossed axis at its center plane.
    const AABB shrunk = expanded_uniform(kUnit, -10.0f);
    CHECK(shrunk.is_valid());
    CHECK(aabb_eq(shrunk, Vec3{1, 1.5f, 2}, Vec3{1, 1.5f, 2}));
    // Invalid stays invalid under every growth.
    CHECK(!expanded_uniform(AABB{}, 1.0f).is_valid());
    CHECK(!expanded_by(AABB{}, Vec3{1, 1, 1}).is_valid());

    const AABB shifted = shifted_by(kUnit, Vec3{10, -3, 1});
    CHECK(aabb_eq(shifted, Vec3{10, -3, 1}, Vec3{12, 0, 5}));
    const AABB moved = moved_to(kUnit, Vec3{100, 100, 100});
    check_near_vec3(moved.center(), Vec3{100, 100, 100}, 1e-5f);
    CHECK(aabb_eq(moved, Vec3{99, 98.5f, 98}, Vec3{101, 101.5f, 102}));
    CHECK(!shifted_by(AABB{}, Vec3{1, 1, 1}).is_valid());
    CHECK(!moved_to(AABB{}, Vec3{1, 1, 1}).is_valid());
}

TEST_CASE(bounds3_corners_bit_order) {
    const std::array<Vec3, 8> cs = corners(kUnit);
    check_near_vec3(cs[0], Vec3{0, 0, 0}, 0.0f);
    check_near_vec3(cs[1], Vec3{2, 0, 0}, 0.0f);
    check_near_vec3(cs[2], Vec3{0, 3, 0}, 0.0f);
    check_near_vec3(cs[4], Vec3{0, 0, 4}, 0.0f);
    check_near_vec3(cs[7], Vec3{2, 3, 4}, 0.0f);
    for (const Vec3& corner : cs) {
        CHECK(kUnit.contains(corner));
    }
}

} // namespace test_bounds3

// ==== boxsphere (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_boxsphere {


namespace {

using namespace whale;
using namespace whale::boxsphere;

const AABB kBox = AABB::from_min_max(Vec3{0, 0, 0}, Vec3{2, 2, 2});

void check_near_vec3(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

} // namespace

TEST_CASE(boxsphere_factories_from_box_and_sphere) {
    const BoxSphere from_box = BoxSphere::from_aabb(kBox);
    check_near_vec3(from_box.center, Vec3{1, 1, 1}, 0.0f);
    check_near_vec3(from_box.box_extent, Vec3{1, 1, 1}, 0.0f);
    CHECK_NEAR(from_box.sphere_radius, std::sqrt(3.0f), 1e-6f);

    const BoxSphere from_sphere = BoxSphere::from_sphere(sphere::Sphere{Vec3{1, 2, 3}, 2.0f});
    check_near_vec3(from_sphere.center, Vec3{1, 2, 3}, 0.0f);
    check_near_vec3(from_sphere.box_extent, Vec3{2, 2, 2}, 0.0f);
    CHECK_NEAR(from_sphere.sphere_radius, 2.0f, 0.0f);

    // Invalid AABB gives the zero bound.
    CHECK(BoxSphere::from_aabb(AABB{}) == BoxSphere{});
    CHECK(BoxSphere{}.is_degenerate());

    // Radius is clamped to the box extent magnitude even when the
    // sphere reaches far beyond it.
    const BoxSphere clamped =
        BoxSphere::from_aabb_and_sphere(kBox, sphere::Sphere{Vec3{10, 1, 1}, 1.0f});
    CHECK_NEAR(clamped.sphere_radius, std::sqrt(3.0f), 1e-6f);
    // A small sphere at the box center keeps its own small radius.
    const BoxSphere small =
        BoxSphere::from_aabb_and_sphere(kBox, sphere::Sphere{Vec3{1, 1, 1}, 0.5f});
    CHECK_NEAR(small.sphere_radius, 0.5f, 0.0f);

    // Sanitizing factory: negative extents/radius fold to sane values.
    const BoxSphere raw = BoxSphere::from_center_extents_radius(Vec3{0, 0, 0}, Vec3{-1, 2, -3}, -4.0f);
    check_near_vec3(raw.box_extent, Vec3{1, 2, 3}, 0.0f);
    CHECK_NEAR(raw.sphere_radius, 0.0f, 0.0f);
}

TEST_CASE(boxsphere_from_points) {
    const std::vector<Vec3> corners{Vec3{0, 0, 0}, Vec3{2, 0, 0}, Vec3{0, 2, 0}, Vec3{0, 0, 2},
                                    Vec3{2, 2, 2}};
    const BoxSphere fitted = BoxSphere::from_points(corners);
    check_near_vec3(fitted.center, Vec3{1, 1, 1}, 0.0f);
    check_near_vec3(fitted.box_extent, Vec3{1, 1, 1}, 0.0f);
    CHECK_NEAR(fitted.sphere_radius, std::sqrt(3.0f), 1e-5f);

    const BoxSphere single = BoxSphere::from_points(std::vector<Vec3>{Vec3{5, 6, 7}});
    check_near_vec3(single.center, Vec3{5, 6, 7}, 0.0f);
    CHECK(single.is_degenerate());
    CHECK(BoxSphere::from_points({}) == BoxSphere{});
}

TEST_CASE(boxsphere_get_box_and_sphere) {
    const BoxSphere bounds = BoxSphere::from_aabb(kBox);
    const AABB box = bounds.get_box();
    CHECK(box.min.x == 0.0f && box.max.x == 2.0f && box.min.y == 0.0f && box.max.z == 2.0f);
    const sphere::Sphere sphere = bounds.get_sphere();
    CHECK(sphere.center.x == 1.0f && sphere.center.y == 1.0f);
    CHECK_NEAR(sphere.radius, std::sqrt(3.0f), 1e-6f);
    CHECK(sphere.contains_point(Vec3{2, 2, 2})); // box corner on the sphere
}

TEST_CASE(boxsphere_merged_union) {
    const BoxSphere a = BoxSphere::from_aabb(kBox);
    const BoxSphere b = BoxSphere::from_aabb(AABB::from_min_max(Vec3{2, 0, 0}, Vec3{4, 2, 2}));
    const BoxSphere merged = a.merged(b);
    check_near_vec3(merged.center, Vec3{2, 1, 1}, 0.0f);
    check_near_vec3(merged.box_extent, Vec3{2, 1, 1}, 0.0f);
    // Radius clamped to the hull extent magnitude (sqrt(6)).
    CHECK_NEAR(merged.sphere_radius, std::sqrt(6.0f), 1e-5f);
    CHECK(merged.contains(Vec3{0, 0, 0}));
    CHECK(merged.contains(Vec3{4, 2, 2}));
    CHECK(merged == b.merged(a)); // symmetric hull
    CHECK(a + b == merged);
    // Merging with itself is a no-op (radius recompute is stable here
    // because the extent magnitude dominates).
    CHECK(a.merged(a) == a);
}

TEST_CASE(boxsphere_intersection_queries) {
    const BoxSphere a = BoxSphere::from_sphere(sphere::Sphere{Vec3{0, 0, 0}, 1.0f});
    const BoxSphere touching = BoxSphere::from_sphere(sphere::Sphere{Vec3{2, 0, 0}, 1.0f});
    const BoxSphere apart = BoxSphere::from_sphere(sphere::Sphere{Vec3{3, 0, 0}, 1.0f});
    CHECK(spheres_intersect(a, touching)); // touching counts
    CHECK(!spheres_intersect(a, apart));
    CHECK(spheres_intersect(a, apart, 1.5f));

    const BoxSphere box_a = BoxSphere::from_aabb(kBox);
    const BoxSphere box_touching =
        BoxSphere::from_aabb(AABB::from_min_max(Vec3{2, 0, 0}, Vec3{4, 2, 2}));
    const BoxSphere box_far =
        BoxSphere::from_aabb(AABB::from_min_max(Vec3{3, 0, 0}, Vec3{4, 2, 2}));
    CHECK(boxes_intersect(box_a, box_touching));
    CHECK(!boxes_intersect(box_a, box_far));
}

TEST_CASE(boxsphere_expand_contains_distance) {
    const BoxSphere bounds = BoxSphere::from_aabb(kBox);
    const BoxSphere grown = bounds.expanded_by(1.0f);
    check_near_vec3(grown.box_extent, Vec3{2, 2, 2}, 0.0f);
    CHECK_NEAR(grown.sphere_radius, std::sqrt(3.0f) + 1.0f, 1e-6f);
    check_near_vec3(grown.center, Vec3{1, 1, 1}, 0.0f);
    // Over-shrinking clamps at zero instead of inverting.
    const BoxSphere shrunk = bounds.expanded_by(-5.0f);
    CHECK(shrunk.is_degenerate());
    check_near_vec3(shrunk.center, Vec3{1, 1, 1}, 0.0f);

    CHECK(bounds.contains(Vec3{2, 1, 1})); // on the face counts
    CHECK(!bounds.contains(Vec3{2.5f, 1, 1}));
    CHECK(bounds.contains_in_sphere(Vec3{2, 2, 2}));
    CHECK(!bounds.contains_in_sphere(Vec3{3, 1, 1}));
    CHECK_NEAR(bounds.distance_squared_to_point(Vec3{4, 1, 1}), 4.0, 1e-9);
    CHECK_NEAR(bounds.distance_squared_to_point(Vec3{1, 1, 1}), 0.0, 0.0);
}

TEST_CASE(boxsphere_transformed_by_matrix) {
    const BoxSphere bounds = BoxSphere::from_aabb(kBox);
    Mat4 scale_translate = Mat4::identity();
    scale_translate.m[0] = 2.0f;  // x2 on X
    scale_translate.m[12] = 10.0f;
    const BoxSphere moved = bounds.transformed(scale_translate);
    check_near_vec3(moved.center, Vec3{12, 1, 1}, 1e-6f);
    check_near_vec3(moved.box_extent, Vec3{2, 1, 1}, 1e-6f);
    // Radius: scaled by max axis (2x) then clamped to |extent| = sqrt(6).
    CHECK_NEAR(moved.sphere_radius, std::sqrt(6.0f), 1e-5f);

    Mat4 uniform = Mat4::identity();
    uniform.m[0] = 3.0f;
    uniform.m[5] = 3.0f;
    uniform.m[10] = 3.0f;
    const BoxSphere big = bounds.transformed(uniform);
    check_near_vec3(big.box_extent, Vec3{3, 3, 3}, 1e-6f);
    CHECK_NEAR(big.sphere_radius, 3.0f * std::sqrt(3.0f), 1e-5f);

    // Identity leaves the bound unchanged.
    CHECK(bounds.transformed(Mat4::identity()) == bounds);
}

TEST_CASE(boxsphere_builder_accumulates) {
    Builder builder;
    CHECK(!builder.has_value());
    CHECK(builder.build() == BoxSphere{});
    builder += Vec3{0, 0, 0};
    CHECK(builder.has_value());
    builder += kBox;
    builder += sphere::Sphere{Vec3{5, 1, 1}, 1.0f};
    const BoxSphere built = builder.build();
    CHECK(built.contains(Vec3{0, 0, 0}));
    CHECK(built.contains(Vec3{2, 2, 2}));
    CHECK(built.contains(Vec3{6, 1, 1}));
    CHECK(built.get_sphere().contains_point(Vec3{0, 0, 0}) ||
          built.contains(Vec3{0, 0, 0}));

    Builder other;
    other += BoxSphere::from_aabb(kBox);
    CHECK(other.build() == BoxSphere::from_aabb(kBox));
}

} // namespace test_boxsphere

// ==== box2d (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_box2d {


namespace {

using namespace whale;
using namespace whale::box2d;

const Vec2 kMinA{1.0f, 2.0f};
const Vec2 kMaxA{5.0f, 8.0f};

void check_near_vec2(const Vec2& actual, const Vec2& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
}

} // namespace

TEST_CASE(box2d_invalid_default_queries) {
    const Box2 empty;
    CHECK(!empty.is_valid());
    CHECK(!empty.contains(Vec2{0, 0}));
    CHECK(!empty.contains_interior(Vec2{0, 0}));
    CHECK(!empty.intersects(empty));
    CHECK(!empty.overlap(empty).has_value());
    CHECK_NEAR(empty.area(), 0.0f, 0.0f);
    check_near_vec2(empty.size(), Vec2{0, 0}, 0.0f);
    check_near_vec2(empty.center(), Vec2{0, 0}, 0.0f);
    CHECK(!empty.contains_box(empty));
}

TEST_CASE(box2d_factories_normalize_corners) {
    const Box2 box = Box2::from_min_max(kMaxA, kMinA); // reversed corners
    CHECK(box.is_valid());
    check_near_vec2(box.min, kMinA, 0.0f);
    check_near_vec2(box.max, kMaxA, 0.0f);
    check_near_vec2(box.size(), Vec2{4, 6}, 0.0f);
    check_near_vec2(box.extents(), Vec2{2, 3}, 0.0f);
    check_near_vec2(box.center(), Vec2{3, 5}, 0.0f);
    CHECK_NEAR(box.area(), 24.0f, 0.0f);

    const Box2 around = Box2::from_center_extents(Vec2{3, 5}, Vec2{-2, 3});
    CHECK(around == box);

    const std::vector<Vec2> points{Vec2{2, 2}, Vec2{-1, 7}, Vec2{4, 0}};
    const Box2 fitted = Box2::from_points(points);
    CHECK(fitted.is_valid());
    check_near_vec2(fitted.min, Vec2{-1, 0}, 0.0f);
    check_near_vec2(fitted.max, Vec2{4, 7}, 0.0f);
    CHECK(!Box2::from_points({}).is_valid());
}

TEST_CASE(box2d_strict_vs_inclusive_containment) {
    const Box2 box = Box2::from_min_max(kMinA, kMaxA);
    CHECK(box.contains(Vec2{3, 5}));
    CHECK(box.contains(Vec2{1, 5})); // on edge counts inclusively
    CHECK(box.contains(kMaxA));      // corner counts inclusively
    CHECK(!box.contains(Vec2{5.5f, 5}));
    CHECK(box.contains_interior(Vec2{3, 5}));
    CHECK(!box.contains_interior(Vec2{1, 5})); // edge is not interior
    CHECK(!box.contains_interior(kMaxA));

    const Box2 inner = Box2::from_min_max(Vec2{2, 3}, Vec2{4, 6});
    CHECK(box.contains_box(inner));
    CHECK(box.contains_box(box)); // equal box counts inclusively
    CHECK(!inner.contains_box(box));
    // A box poking out one side is not contained.
    const Box2 poking = Box2::from_min_max(Vec2{2, 3}, Vec2{6, 6});
    CHECK(!box.contains_box(poking));
}

TEST_CASE(box2d_intersection_overlap_touching) {
    const Box2 a = Box2::from_min_max(Vec2{0, 0}, Vec2{2, 2});
    const Box2 b = Box2::from_min_max(Vec2{1, 1}, Vec2{3, 3});
    CHECK(a.intersects(b));
    const auto overlap_ab = a.overlap(b);
    REQUIRE(overlap_ab.has_value());
    check_near_vec2(overlap_ab->min, Vec2{1, 1}, 0.0f);
    check_near_vec2(overlap_ab->max, Vec2{2, 2}, 0.0f);

    // Touching edges intersect (closed boxes) with degenerate overlap.
    const Box2 touching = Box2::from_min_max(Vec2{2, 0}, Vec2{4, 2});
    CHECK(a.intersects(touching));
    const auto edge_overlap = a.overlap(touching);
    REQUIRE(edge_overlap.has_value());
    CHECK(edge_overlap->is_valid());
    CHECK_NEAR(edge_overlap->area(), 0.0f, 0.0f);
    check_near_vec2(edge_overlap->min, Vec2{2, 0}, 0.0f);
    check_near_vec2(edge_overlap->max, Vec2{2, 2}, 0.0f);

    const Box2 far = Box2::from_min_max(Vec2{5, 5}, Vec2{6, 6});
    CHECK(!a.intersects(far));
    CHECK(!a.overlap(far).has_value());
    CHECK(!a.intersects(Box2{}));
}

TEST_CASE(box2d_closest_point_and_distance) {
    const Box2 box = Box2::from_min_max(Vec2{0, 0}, Vec2{2, 3});
    check_near_vec2(box.closest_point(Vec2{1, 1}), Vec2{1, 1}, 0.0f); // inside: itself
    check_near_vec2(box.closest_point(Vec2{-1, 5}), Vec2{0, 3}, 0.0f);
    check_near_vec2(box.closest_point(Vec2{4, 1.5f}), Vec2{2, 1.5f}, 0.0f);
    CHECK_NEAR(box.distance_squared_to(Vec2{1, 1}), 0.0f, 0.0f);
    CHECK_NEAR(box.distance_squared_to(Vec2{-1, 5}), 5.0f, 1e-6f); // 1^2 + 2^2
    CHECK_NEAR(box.distance_squared_to(Vec2{4, 1.5f}), 4.0f, 1e-6f);
}

TEST_CASE(box2d_growth_expand_shift_move) {
    Box2 box;
    box.expand_to_include(Vec2{3, 4}); // adopts the point
    CHECK(box.is_valid());
    check_near_vec2(box.min, Vec2{3, 4}, 0.0f);
    check_near_vec2(box.max, Vec2{3, 4}, 0.0f);
    box += Vec2{1, 9};
    check_near_vec2(box.min, Vec2{1, 4}, 0.0f);
    check_near_vec2(box.max, Vec2{3, 9}, 0.0f);
    // Non-finite points are ignored.
    box.expand_to_include(Vec2{std::numeric_limits<f32>::quiet_NaN(), 0});
    check_near_vec2(box.min, Vec2{1, 4}, 0.0f);
    check_near_vec2(box.max, Vec2{3, 9}, 0.0f);

    const Box2 other_box = Box2::from_min_max(Vec2{-2, 6}, Vec2{0, 12});
    Box2 merged;
    merged += other_box; // adopts
    CHECK(merged == other_box);
    merged.include_box(box);
    check_near_vec2(merged.min, Vec2{-2, 4}, 0.0f);
    check_near_vec2(merged.max, Vec2{3, 12}, 0.0f);
    merged += Box2{}; // invalid other: no-op
    check_near_vec2(merged.max, Vec2{3, 12}, 0.0f);

    const Box2 unit = Box2::from_min_max(Vec2{0, 0}, Vec2{2, 2});
    check_near_vec2(unit.expanded_by(1.0f).min, Vec2{-1, -1}, 0.0f);
    check_near_vec2(unit.expanded_by(1.0f).max, Vec2{3, 3}, 0.0f);
    // Shrinking past zero clamps at a degenerate box, never inverts.
    check_near_vec2(unit.expanded_by(-5.0f).min, Vec2{1, 1}, 0.0f);
    check_near_vec2(unit.expanded_by(-5.0f).max, Vec2{1, 1}, 0.0f);
    CHECK(!Box2{}.expanded_by(2.0f).is_valid());

    check_near_vec2(unit.shifted_by(Vec2{10, -3}).min, Vec2{10, -3}, 0.0f);
    const Box2 moved = unit.moved_to(Vec2{10, 10});
    check_near_vec2(moved.center(), Vec2{10, 10}, 0.0f);
    check_near_vec2(moved.size(), Vec2{2, 2}, 0.0f);
    CHECK(!Box2{}.moved_to(Vec2{1, 1}).is_valid());
}

TEST_CASE(box2d_near_equal_tolerance) {
    const Box2 a = Box2::from_min_max(Vec2{0, 0}, Vec2{2, 2});
    const Box2 b = Box2::from_min_max(Vec2{0.001f, 0}, Vec2{2, 2.001f});
    CHECK(a.near_equal(b, 0.01f));
    CHECK(!a.near_equal(b, 0.0001f));
    CHECK(a.near_equal(a, 0.0f));
    CHECK(!a.near_equal(Box2{}, 1.0f));
    CHECK(Box2{}.near_equal(Box2{}, 0.0f));
}

} // namespace test_box2d

// ==== rect (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_rect {

namespace {

using namespace whale;
using namespace whale::ivec;
using namespace whale::rect;

bool rect_eq(const IntRect& rect, i32 x0, i32 y0, i32 x1, i32 y1) {
    return rect.min == IVec2{x0, y0} && rect.max == IVec2{x1, y1};
}

} // namespace

TEST_CASE(rect_dimensions_and_factories) {
    const IntRect rect = IntRect::from_xyxy(1, 2, 4, 7);
    CHECK(rect.width() == 3);
    CHECK(rect.height() == 5);
    CHECK(rect.area() == 15);
    CHECK(!rect.is_empty());
    CHECK(rect_eq(IntRect::from_origin_size(IVec2{2, 3}, 4, 5), 2, 3, 6, 8));
    // i64 area survives a rect an i32 area could not hold.
    const IntRect huge = IntRect::from_xyxy(-100000, -100000, 100000, 100000);
    CHECK(huge.area() == 40000000000LL);
    const IntRect degenerate = IntRect::from_xyxy(3, 3, 3, 9);
    CHECK(degenerate.is_empty());
    CHECK(degenerate.area() == 0);
}

TEST_CASE(rect_half_open_containment) {
    const IntRect rect = IntRect::from_xyxy(1, 2, 4, 6);
    CHECK(rect.contains(IVec2{1, 2}));  // min corner inclusive
    CHECK(rect.contains(IVec2{3, 5}));
    CHECK(!rect.contains(IVec2{4, 5})); // max x exclusive
    CHECK(!rect.contains(IVec2{3, 6})); // max y exclusive
    CHECK(!rect.contains(IVec2{0, 3}));
    CHECK(rect.contains_rect(IntRect::from_xyxy(1, 2, 4, 6)));
    CHECK(rect.contains_rect(IntRect::from_xyxy(2, 3, 3, 4)));
    CHECK(!rect.contains_rect(IntRect::from_xyxy(2, 3, 5, 4)));
}

TEST_CASE(rect_overlap_touching_and_clip) {
    const IntRect a = IntRect::from_xyxy(0, 0, 2, 2);
    CHECK(a.overlaps(IntRect::from_xyxy(1, 1, 3, 3)));
    // Coincident borders do not overlap (half-open).
    CHECK(!a.overlaps(IntRect::from_xyxy(2, 0, 4, 2)));
    CHECK(!a.overlaps(IntRect::from_xyxy(0, 2, 2, 4)));
    CHECK(!a.overlaps(IntRect::from_xyxy(5, 5, 6, 6)));

    CHECK(rect_eq(a.clipped(IntRect::from_xyxy(1, 1, 3, 3)), 1, 1, 2, 2));
    // Disjoint clip collapses to a zero-area rect at the clamped corner.
    const IntRect disjoint = a.clipped(IntRect::from_xyxy(5, 5, 7, 7));
    CHECK(rect_eq(disjoint, 5, 5, 5, 5));
    CHECK(disjoint.is_empty());
    CHECK(rect_eq(a.clipped(IntRect::from_xyxy(-3, -3, -1, -1)), 0, 0, 0, 0));
}

TEST_CASE(rect_hull_inflate_center_extents) {
    const IntRect a = IntRect::from_xyxy(0, 0, 2, 2);
    const IntRect b = IntRect::from_xyxy(1, 3, 5, 6);
    CHECK(rect_eq(a.hull(b), 0, 0, 5, 6));

    const IntRect grown = a.inflated(2);
    CHECK(rect_eq(grown, -2, -2, 4, 4));
    IntRect mutable_rect = a;
    mutable_rect.inflate(-1); // shrink
    CHECK(rect_eq(mutable_rect, 1, 1, 1, 1));
    CHECK(mutable_rect.is_empty());

    const IntRect rect = IntRect::from_xyxy(0, 0, 5, 4);
    CHECK((rect.center() == IVec2{2, 2}));
    CHECK((rect.extents() == IVec2{2, 2}));
    const IntRect even = IntRect::from_xyxy(2, 2, 6, 6);
    CHECK((even.center() == IVec2{4, 4}));
    CHECK((even.extents() == IVec2{2, 2}));
}

} // namespace test_rect

// ==== plane (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_plane {


namespace {

using namespace whale;

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

} // namespace

TEST_CASE(plane_from_normal_and_point) {
    const Plane plane = plane::from_normal_and_point(Vec3{0, 2, 0}, Vec3{0, 3, 0});
    check_near_vec(plane.normal, Vec3{0, 1, 0}, 1e-7f);
    CHECK_NEAR(plane.distance, -3.0, 1e-6);
    CHECK_NEAR(plane.signed_distance(Vec3{1, 3, 2}), 0.0, 1e-6);
    CHECK_NEAR(plane.signed_distance(Vec3{0, 5, 0}), 2.0, 1e-6);
    CHECK_NEAR(plane.signed_distance(Vec3{0, 1, 0}), -2.0, 1e-6);

    // Degenerate normal yields the default plane.
    const Plane fallback = plane::from_normal_and_point(Vec3{0, 0, 0}, Vec3{9, 9, 9});
    check_near_vec(fallback.normal, Vec3{0, 1, 0}, 0.0f);
    CHECK_NEAR(fallback.distance, 0.0, 0.0);
}

TEST_CASE(plane_from_triplet) {
    const auto xy = plane::from_triplet(Vec3{0, 0, 0}, Vec3{1, 0, 0}, Vec3{0, 1, 0});
    REQUIRE(xy.has_value());
    check_near_vec(xy->normal, Vec3{0, 0, 1}, 1e-7f);
    CHECK_NEAR(xy->signed_distance(Vec3{0.25f, 0.25f, 0.0f}), 0.0, 1e-7);

    // Winding flips the normal.
    const auto reversed = plane::from_triplet(Vec3{0, 0, 0}, Vec3{0, 1, 0}, Vec3{1, 0, 0});
    REQUIRE(reversed.has_value());
    check_near_vec(reversed->normal, Vec3{0, 0, -1}, 1e-7f);

    // Collinear and coincident points are degenerate.
    CHECK(!plane::from_triplet(Vec3{0, 0, 0}, Vec3{1, 0, 0}, Vec3{2, 0, 0}).has_value());
    CHECK(!plane::from_triplet(Vec3{1, 1, 1}, Vec3{1, 1, 1}, Vec3{2, 2, 2}).has_value());
}

TEST_CASE(plane_closest_point_and_flip) {
    const Plane plane = plane::from_normal_and_point(Vec3{0, 0, 1}, Vec3{0, 0, 2});
    check_near_vec(plane::closest_point(plane, Vec3{3, 4, 10}), Vec3{3, 4, 2}, 1e-6f);
    check_near_vec(plane::closest_point(plane, Vec3{-1, 2, -5}), Vec3{-1, 2, 2}, 1e-6f);
    CHECK_NEAR(plane::distance_to_point(plane, Vec3{0, 0, 7}), 5.0, 1e-6);
    CHECK_NEAR(plane::distance_to_point(plane, Vec3{0, 0, 2}), 0.0, 1e-7);

    const Plane flipped = plane::flipped(plane);
    check_near_vec(flipped.normal, Vec3{0, 0, -1}, 1e-7f);
    CHECK_NEAR(flipped.distance, 2.0, 1e-6);
    CHECK_NEAR(flipped.signed_distance(Vec3{0, 0, 7}), -5.0, 1e-6);
    // Double flip restores.
    const Plane twice = plane::flipped(flipped);
    CHECK_NEAR(twice.distance, plane.distance, 0.0);
}

TEST_CASE(plane_transformed_translation_scale_rotation) {
    const Plane ground = plane::from_normal_and_point(Vec3{0, 1, 0}, Vec3{0, 0, 0});

    // Translate up 5: plane becomes y=5.
    Mat4 translate = Mat4::identity();
    translate.m[13] = 5.0f;
    const Plane moved = plane::transformed(ground, translate);
    CHECK_NEAR(moved.signed_distance(Vec3{0, 5, 0}), 0.0, 1e-6);
    CHECK_NEAR(moved.signed_distance(Vec3{0, 0, 0}), -5.0, 1e-6);

    // Uniform scale 2: plane through origin stays, normal unchanged.
    Mat4 scale = Mat4::identity();
    scale.m[0] = scale.m[5] = scale.m[10] = 2.0f;
    const Plane scaled = plane::transformed(ground, scale);
    check_near_vec(scaled.normal, Vec3{0, 1, 0}, 1e-7f);
    CHECK_NEAR(scaled.signed_distance(Vec3{0, 0, 0}), 0.0, 1e-7);

    // Rotate +90 about Y: xy-plane normal +Z maps to +X (plane x=0).
    const Plane xy = plane::from_normal_and_point(Vec3{0, 0, 1}, Vec3{0, 0, 0});
    const Mat4 rotated = Quat::from_axis_angle(Vec3{0, 1, 0}, 1.57079632679f).to_mat4();
    const Plane turned = plane::transformed(xy, rotated);
    check_near_vec(turned.normal, Vec3{1, 0, 0}, 1e-6f);
    CHECK_NEAR(turned.signed_distance(Vec3{0, 3, 4}), 0.0, 1e-5);

    // Non-uniform scale keeps the plane correct: scale z by 3, plane
    // z=2 becomes z=6.
    const Plane shifted = plane::from_normal_and_point(Vec3{0, 0, 1}, Vec3{0, 0, 2});
    Mat4 stretch = Mat4::identity();
    stretch.m[10] = 3.0f;
    const Plane stretched = plane::transformed(shifted, stretch);
    CHECK_NEAR(stretched.signed_distance(Vec3{0, 0, 6}), 0.0, 1e-6);

    // Singular linear part leaves the plane unchanged.
    Mat4 singular = Mat4::identity();
    singular.m[0] = singular.m[1] = singular.m[2] = 0.0f;
    const Plane untouched = plane::transformed(shifted, singular);
    CHECK_NEAR(untouched.distance, shifted.distance, 0.0);
}

} // namespace test_plane

// ==== closest (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_closest {


namespace {

using namespace whale;
using namespace whale::closest;

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

} // namespace

TEST_CASE(closest_segment_interior_endpoints_degenerate) {
    const Vec3 a{0, 0, 0};
    const Vec3 b{4, 0, 0};
    const SegmentHit mid = closest_on_segment(Vec3{2, 3, 0}, a, b);
    check_near_vec(mid.point, Vec3{2, 0, 0}, 1e-7f);
    CHECK_NEAR(mid.t, 0.5, 1e-7);
    CHECK_NEAR(mid.distance, 3.0, 1e-7);

    const SegmentHit beyond_b = closest_on_segment(Vec3{9, 1, 0}, a, b);
    check_near_vec(beyond_b.point, b, 1e-7f);
    CHECK_NEAR(beyond_b.t, 1.0, 0.0);
    CHECK_NEAR(beyond_b.distance, std::sqrt(26.0f), 1e-6);

    const SegmentHit before_a = closest_on_segment(Vec3{-2, 0, 0}, a, b);
    CHECK_NEAR(before_a.t, 0.0, 0.0);
    check_near_vec(before_a.point, a, 1e-7f);

    // Degenerate segment (a point): t = 0, distance to a.
    const SegmentHit point = closest_on_segment(Vec3{3, 4, 0}, Vec3{0, 0, 0}, Vec3{0, 0, 0});
    CHECK_NEAR(point.t, 0.0, 0.0);
    CHECK_NEAR(point.distance, 5.0, 1e-7);
    // t clamps at the far endpoint (0,0,2): distance sqrt(9 + 4).
    CHECK_NEAR(distance_to_segment(Vec3{0, 3, 4}, Vec3{0, 0, 0}, Vec3{0, 0, 2}),
               std::sqrt(13.0f), 1e-6);
}

TEST_CASE(closest_aabb_clamps_per_axis) {
    const AABB box = AABB::from_min_max(Vec3{-1, -2, -3}, Vec3{1, 2, 3});
    check_near_vec(closest_on_aabb(Vec3{0.5f, 0.5f, 0.5f}, box), Vec3{0.5f, 0.5f, 0.5f}, 0.0f);
    check_near_vec(closest_on_aabb(Vec3{5, -9, 0}, box), Vec3{1, -2, 0}, 1e-7f);
    check_near_vec(closest_on_aabb(Vec3{-5, 0, 99}, box), Vec3{-1, 0, 3}, 1e-7f);
    check_near_vec(closest_on_aabb(Vec3{1, 2, 3}, box), Vec3{1, 2, 3}, 0.0f);
}

TEST_CASE(closest_sphere_surface_projection) {
    check_near_vec(closest_on_sphere(Vec3{5, 0, 0}, Vec3{0, 0, 0}, 2.0f), Vec3{2, 0, 0}, 1e-7f);
    // Inside points project outward to the surface.
    check_near_vec(closest_on_sphere(Vec3{0.5f, 0, 0}, Vec3{0, 0, 0}, 2.0f), Vec3{2, 0, 0}, 1e-7f);
    check_near_vec(closest_on_sphere(Vec3{0, -3, 0}, Vec3{0, 0, 0}, 2.0f), Vec3{0, -2, 0}, 1e-7f);
    // Centre degenerates to +X on the surface.
    check_near_vec(closest_on_sphere(Vec3{1, 1, 1}, Vec3{1, 1, 1}, 3.0f), Vec3{4, 1, 1}, 1e-7f);
    // Zero radius collapses to the centre.
    check_near_vec(closest_on_sphere(Vec3{9, 9, 9}, Vec3{1, 2, 3}, 0.0f), Vec3{1, 2, 3}, 1e-7f);
}

TEST_CASE(closest_triangle_face_edge_vertex_regions) {
    const Vec3 a{0, 0, 0};
    const Vec3 b{4, 0, 0};
    const Vec3 c{0, 4, 0};
    // Face interior: projection straight down.
    check_near_vec(closest_on_triangle(Vec3{1, 1, 5}, a, b, c), Vec3{1, 1, 0}, 1e-6f);
    CHECK_NEAR(distance_to_triangle(Vec3{1, 1, 5}, a, b, c), 5.0, 1e-6);
    // Edge region (hypotenuse b-c): closest point on the edge line.
    const Vec3 edge_point = closest_on_triangle(Vec3{4, 4, 0}, a, b, c);
    check_near_vec(edge_point, Vec3{2, 2, 0}, 1e-6f);
    // Vertex region beyond a.
    check_near_vec(closest_on_triangle(Vec3{-1, -1, 2}, a, b, c), a, 1e-7f);
    CHECK_NEAR(distance_to_triangle(Vec3{-1, -1, 2}, a, b, c), std::sqrt(6.0f), 1e-6);
    // Degenerate (collinear) triangle degrades to segment distance.
    CHECK_NEAR(distance_to_triangle(Vec3{1, 1, 0}, Vec3{0, 0, 0}, Vec3{2, 0, 0}, Vec3{4, 0, 0}), 1.0,
               1e-6);
}

} // namespace test_closest

// ==== capsule (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_capsule {


namespace {

using namespace whale;
using namespace whale::capsule;

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

} // namespace

TEST_CASE(capsule_from_segment_and_axis) {
    const Capsule capsule = Capsule::from_segment(Vec3{0, -1, 0}, Vec3{0, 1, 0}, 0.5f);
    check_near_vec(capsule.center, Vec3{0, 0, 0}, 1e-7f);
    check_near_vec(capsule.axis, Vec3{0, 1, 0}, 1e-7f);
    CHECK_NEAR(capsule.half_length, 1.0, 1e-7);
    CHECK_NEAR(capsule.radius, 0.5, 1e-7);
    const auto [a, b] = capsule.segment_endpoints();
    check_near_vec(a, Vec3{0, -1, 0}, 1e-7f);
    check_near_vec(b, Vec3{0, 1, 0}, 1e-7f);

    // Degenerate segment collapses to a sphere at a == b.
    const Capsule sphere = Capsule::from_segment(Vec3{2, 2, 2}, Vec3{2, 2, 2}, 1.5f);
    CHECK_NEAR(sphere.half_length, 0.0, 0.0);
    CHECK(sphere.contains(Vec3{2, 2, 2}));
    CHECK(!sphere.contains(Vec3{4, 2, 2}));

    // from_axis normalizes and sanitizes.
    const Capsule axis_form = Capsule::from_axis(Vec3{1, 1, 1}, Vec3{0, 3, 0}, -2.0f, -1.0f);
    check_near_vec(axis_form.axis, Vec3{0, 1, 0}, 1e-7f);
    CHECK_NEAR(axis_form.half_length, 0.0, 0.0);
    CHECK_NEAR(axis_form.radius, 0.0, 0.0);
}

TEST_CASE(capsule_signed_distance_and_contains) {
    const Capsule capsule = Capsule::from_axis(Vec3{0, 0, 0}, Vec3{0, 1, 0}, 1.0f, 1.0f);
    // Centre is one radius inside.
    CHECK_NEAR(capsule.signed_distance(Vec3{0, 0, 0}), -1.0, 1e-7);
    // On the skin at the side and at the caps.
    CHECK_NEAR(capsule.signed_distance(Vec3{1, 0, 0}), 0.0, 1e-7);
    CHECK_NEAR(capsule.signed_distance(Vec3{0, 2, 0}), 0.0, 1e-7);
    // Outside along the axis progression.
    CHECK_NEAR(capsule.signed_distance(Vec3{0, 3, 0}), 1.0, 1e-7);
    CHECK_NEAR(capsule.signed_distance(Vec3{3, 0, 0}), 2.0, 1e-7);
    // Diagonal outside the cap corner.
    CHECK(capsule.signed_distance(Vec3{1.5f, 1.5f, 0}) > 0.0f);

    CHECK(capsule.contains(Vec3{0.5f, 0.5f, 0}));
    CHECK(!capsule.contains(Vec3{0, 2.5f, 0}));
    // Tolerance admits points slightly outside.
    CHECK(!capsule.contains(Vec3{0, 2.05f, 0}));
    CHECK(capsule.contains(Vec3{0, 2.05f, 0}, 0.1f));
}

TEST_CASE(capsule_closest_surface_point) {
    const Capsule capsule = Capsule::from_axis(Vec3{0, 0, 0}, Vec3{0, 1, 0}, 1.0f, 1.0f);
    check_near_vec(capsule.closest_surface_point(Vec3{3, 0, 0}), Vec3{1, 0, 0}, 1e-7f);
    check_near_vec(capsule.closest_surface_point(Vec3{0, 5, 0}), Vec3{0, 2, 0}, 1e-7f);
    // Inside points project outward to the skin.
    check_near_vec(capsule.closest_surface_point(Vec3{0.5f, 0, 0}), Vec3{1, 0, 0}, 1e-7f);
    // On-spine points get a perpendicular offset of exactly radius.
    const Vec3 spine_result = capsule.closest_surface_point(Vec3{0, 0.5f, 0});
    CHECK_NEAR(length(spine_result - Vec3{0, 0.5f, 0}), 1.0, 1e-6);
    CHECK_NEAR(capsule.signed_distance(spine_result), 0.0, 1e-6);
}

} // namespace test_capsule

// ==== convexhull (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_convexhull {


namespace {

using namespace whale;
using namespace whale::convexhull;

bool vec_eq(const Vec2& a, const Vec2& b) { return a.x == b.x && a.y == b.y; }

bool points_eq(const std::vector<Vec2>& actual, std::initializer_list<Vec2> expected) {
    if (actual.size() != expected.size()) {
        return false;
    }
    usize i = 0;
    for (const Vec2& want : expected) {
        if (!vec_eq(actual[i++], want)) {
            return false;
        }
    }
    return true;
}

} // namespace

TEST_CASE(convexhull_trivial_inputs_pass_through) {
    CHECK(hull_indices(std::span<const Vec2>{}).empty());
    const Vec2 one[] = {{3.0f, 4.0f}};
    CHECK((hull_indices(one) == std::vector<usize>{0}));
    const Vec2 two[] = {{1.0f, 1.0f}, {0.0f, 0.0f}};
    CHECK((hull_indices(two) == std::vector<usize>{0, 1}));
    const Vec2 three[] = {{0.0f, 0.0f}, {1.0f, 1.0f}, {2.0f, 2.0f}};
    // <= 3 points: every index in input order, even collinear.
    CHECK((hull_indices(three) == std::vector<usize>{0, 1, 2}));
}

TEST_CASE(convexhull_square_with_interior_and_edge_points) {
    const Vec2 points[] = {{0.0f, 0.0f}, {2.0f, 0.0f}, {2.0f, 2.0f}, {0.0f, 2.0f},
                           {1.0f, 1.0f}, {1.0f, 0.0f}, {2.0f, 1.0f}};
    const std::vector<usize> indices = hull_indices(points);
    CHECK((indices == std::vector<usize>{0, 1, 2, 3}));
    CHECK(points_eq(hull_points(points),
                    {Vec2{0.0f, 0.0f}, Vec2{2.0f, 0.0f}, Vec2{2.0f, 2.0f}, Vec2{0.0f, 2.0f}}));
}

TEST_CASE(convexhull_collinear_points_collapse_to_endpoints) {
    const Vec2 points[] = {{0.0f, 0.0f}, {1.0f, 1.0f}, {2.0f, 2.0f}, {3.0f, 3.0f}, {1.5f, 1.5f}};
    const std::vector<Vec2> hull = hull_points(points);
    CHECK(hull.size() == 2u);
    CHECK(vec_eq(hull[0], Vec2{0.0f, 0.0f}));
    CHECK(vec_eq(hull[1], Vec2{3.0f, 3.0f}));
}

TEST_CASE(convexhull_duplicate_points_yield_unique_corners) {
    const Vec2 points[] = {{0.0f, 0.0f}, {1.0f, 0.0f}, {1.0f, 1.0f}, {0.0f, 1.0f},
                           {0.0f, 0.0f}, {1.0f, 1.0f}, {0.5f, 0.5f}, {1.0f, 0.0f}};
    const std::vector<Vec2> hull = hull_points(points);
    CHECK(hull.size() == 4u);
    // Every corner of the unit square appears exactly once.
    std::vector<Vec2> sorted = hull;
    std::sort(sorted.begin(), sorted.end(),
              [](const Vec2& a, const Vec2& b) { return compare_points(a, b); });
    CHECK(points_eq(sorted, {Vec2{0.0f, 0.0f}, Vec2{0.0f, 1.0f}, Vec2{1.0f, 0.0f}, Vec2{1.0f, 1.0f}}));
}

TEST_CASE(convexhull_all_identical_points) {
    const Vec2 points[] = {{2.0f, 2.0f}, {2.0f, 2.0f}, {2.0f, 2.0f}, {2.0f, 2.0f}, {2.0f, 2.0f}};
    const std::vector<Vec2> hull = hull_points(points);
    CHECK(!hull.empty());
    for (const Vec2& point : hull) {
        CHECK(vec_eq(point, Vec2{2.0f, 2.0f}));
    }
}

TEST_CASE(convexhull_triangle_from_many_points) {
    const Vec2 points[] = {{0.0f, 0.0f}, {4.0f, 0.0f}, {0.0f, 3.0f}, {1.0f, 1.0f}, {1.0f, 0.5f}};
    CHECK(points_eq(hull_points(points), {Vec2{0.0f, 0.0f}, Vec2{4.0f, 0.0f}, Vec2{0.0f, 3.0f}}));
}

TEST_CASE(convexhull_deterministic_pseudo_random_inside_property) {
    std::vector<Vec2> points;
    unsigned state = 42u;
    for (int i = 0; i < 200; ++i) {
        state = state * 1664525u + 1013904223u;
        const f32 x = static_cast<f32>((state >> 8) % 1000u) / 100.0f;
        state = state * 1664525u + 1013904223u;
        const f32 y = static_cast<f32>((state >> 8) % 1000u) / 100.0f;
        points.push_back(Vec2{x, y});
    }
    const std::vector<Vec2> hull = hull_points(points);
    CHECK(hull.size() >= 3u);

    // CCW turns everywhere (strictly left turns, collinear excluded).
    const usize n = hull.size();
    for (usize i = 0; i < n; ++i) {
        const Vec2& a = hull[i];
        const Vec2& b = hull[(i + 1) % n];
        const Vec2& c = hull[(i + 2) % n];
        CHECK(compute_determinant(a, b, c) > 0.0f);
    }
    // Every input point is inside or on the hull (left of each
    // CCW edge, with a small epsilon for the boundary).
    for (const Vec2& point : points) {
        for (usize i = 0; i < n; ++i) {
            const Vec2& a = hull[i];
            const Vec2& b = hull[(i + 1) % n];
            CHECK(compute_determinant(a, b, point) >= -1e-4f);
        }
    }
}

TEST_CASE(convexhull_helpers) {
    const Vec2 a{0.0f, 0.0f};
    const Vec2 b{1.0f, 0.0f};
    const Vec2 c{0.0f, 1.0f};
    CHECK(compute_determinant(a, b, c) == 1.0f);
    CHECK(compute_determinant(a, c, b) == -1.0f);
    CHECK(compare_points(Vec2{0.0f, 5.0f}, Vec2{1.0f, 0.0f}));
    CHECK(!compare_points(Vec2{1.0f, 0.0f}, Vec2{0.0f, 5.0f}));
    CHECK(!compare_points(a, a));
    // Vec3 overloads use x/y only.
    CHECK(compute_determinant(Vec3{0.0f, 0.0f, 9.0f}, Vec3{1.0f, 0.0f, 9.0f},
                              Vec3{0.0f, 1.0f, 9.0f}) == 1.0f);
}

} // namespace test_convexhull

// ==== axis (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_axis {


namespace {

using namespace whale;
using namespace whale::axisedge;

bool near(f32 a, f32 b, f32 tol = 1e-6f) { return std::abs(a - b) <= tol; }
bool vec_eq(const Vec3& a, const Vec3& b) { return a.x == b.x && a.y == b.y && a.z == b.z; }

} // namespace

TEST_CASE(axis_enum_values) {
    CHECK(static_cast<int>(Axis::None) == 0);
    CHECK(static_cast<int>(Axis::X) == 1);
    CHECK(static_cast<int>(Axis::Y) == 2);
    CHECK(static_cast<int>(Axis::Z) == 3);
    CHECK(static_cast<int>(AxisList::X) == 1);
    CHECK(static_cast<int>(AxisList::Y) == 2);
    CHECK(static_cast<int>(AxisList::Z) == 4);
    CHECK(static_cast<int>(AxisList::Screen) == 8);
    CHECK(static_cast<int>(AxisList::Left) == 16);
    CHECK(static_cast<int>(AxisList::Up) == 32);
    CHECK(static_cast<int>(AxisList::Forward) == 64);
    CHECK(AxisList::XY == (AxisList::X | AxisList::Y));
    CHECK(AxisList::XYZ == (AxisList::X | AxisList::Y | AxisList::Z));
    CHECK(AxisList::All == (AxisList::XYZ | AxisList::Screen));
    CHECK(AxisList::ZRotation == AxisList::YZ);
    CHECK(AxisList::Rotate2D == AxisList::Screen);
    CHECK(AxisList::LeftUpForward ==
          (AxisList::Left | AxisList::Up | AxisList::Forward));
}

TEST_CASE(axis_from_axis_list_engine_mapping) {
    CHECK(from_axis_list(AxisList::X) == Axis::X);
    CHECK(from_axis_list(AxisList::Forward) == Axis::X);
    CHECK(from_axis_list(AxisList::Y) == Axis::Y);
    CHECK(from_axis_list(AxisList::Left) == Axis::Y);
    CHECK(from_axis_list(AxisList::Z) == Axis::Z);
    CHECK(from_axis_list(AxisList::Up) == Axis::Z);
    CHECK(from_axis_list(AxisList::None) == Axis::None);
    CHECK(from_axis_list(AxisList::XYZ) == Axis::None); // multi-axis -> None
    CHECK(from_axis_list(AxisList::Screen) == Axis::None);
}

TEST_CASE(axis_from_axis_coordinate_systems) {
    CHECK(from_axis(Axis::X) == AxisList::X);
    CHECK(from_axis(Axis::Y) == AxisList::Y);
    CHECK(from_axis(Axis::Z) == AxisList::Z);
    CHECK(from_axis(Axis::None) == AxisList::None);
    CHECK(from_axis(Axis::X, AxisList::LeftUpForward) == AxisList::Forward);
    CHECK(from_axis(Axis::Y, AxisList::LeftUpForward) == AxisList::Left);
    CHECK(from_axis(Axis::Z, AxisList::LeftUpForward) == AxisList::Up);
    CHECK(from_axis(Axis::X, AxisList::XY) == AxisList::None); // unknown system
}

TEST_CASE(axis_helpers_index_vector_component) {
    CHECK(axis_index(Axis::X).value_or(-1) == 0);
    CHECK(axis_index(Axis::Y).value_or(-1) == 1);
    CHECK(axis_index(Axis::Z).value_or(-1) == 2);
    CHECK(!axis_index(Axis::None).has_value());
    CHECK(from_index(0) == Axis::X);
    CHECK(from_index(2) == Axis::Z);
    CHECK(from_index(3) == Axis::None);
    CHECK(from_index(-1) == Axis::None);
    CHECK(vec_eq(axis_vector(Axis::Y), Vec3{0.0f, 1.0f, 0.0f}));
    CHECK(vec_eq(axis_vector(Axis::None), Vec3{0.0f, 0.0f, 0.0f}));
    const Vec3 value{1.0f, 2.0f, 3.0f};
    CHECK(axis_component(value, Axis::Z) == 3.0f);
    CHECK(axis_component(value, Axis::None) == 0.0f);
    CHECK(contains(AxisList::XYZ, AxisList::Y));
    CHECK(!contains(AxisList::XY, AxisList::Z));
    CHECK(!contains(AxisList::XYZ, AxisList::None));
    CHECK((AxisList::X | AxisList::Z) == AxisList::XZ);
    CHECK((AxisList::XYZ & AxisList::YZ) == AxisList::YZ);
}

TEST_CASE(edge_construction_and_unordered_equality) {
    const Edge edge{Vec3{1.0f, 0.0f, 0.0f}, Vec3{0.0f, 1.0f, 0.0f}};
    CHECK((edge == Edge{Vec3{1.0f, 0.0f, 0.0f}, Vec3{0.0f, 1.0f, 0.0f}}));
    CHECK(edge == edge.reversed());
    CHECK((edge != Edge{Vec3{1.0f, 0.0f, 0.0f}, Vec3{0.0f, 2.0f, 0.0f}}));
    CHECK(edge.count == 0);

    const Edge blank;
    CHECK(vec_eq(blank.vertex[0], Vec3{0.0f, 0.0f, 0.0f}));
    CHECK(blank.count == 0);
}

TEST_CASE(edge_geometry_helpers) {
    const Edge edge{Vec3{0.0f, 0.0f, 0.0f}, Vec3{3.0f, 4.0f, 0.0f}};
    CHECK(near(edge.length(), 5.0f));
    CHECK(near(edge.length_squared(), 25.0f));
    CHECK(vec_eq(edge.midpoint(), Vec3{1.5f, 2.0f, 0.0f}));
    CHECK(vec_eq(edge.direction(), Vec3{0.6f, 0.8f, 0.0f}));
    CHECK(vec_eq(edge.reversed().direction(), edge.direction() * -1.0f));

    const Edge degenerate{Vec3{1.0f, 1.0f, 1.0f}, Vec3{1.0f, 1.0f, 1.0f}};
    CHECK(degenerate.length() == 0.0f);
    CHECK(vec_eq(degenerate.direction(), Vec3{0.0f, 0.0f, 0.0f}));
}

} // namespace test_axis

// ==== bigint (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_bigint {


namespace {

using namespace whale;
using namespace whale::bigint;

bool words_eq(const BigInt<128>& value, u64 hi, u64 lo) {
    return value.words()[3] == static_cast<u32>(hi >> 32) &&
           value.words()[2] == static_cast<u32>(hi) &&
           value.words()[1] == static_cast<u32>(lo >> 32) &&
           value.words()[0] == static_cast<u32>(lo);
}

BigInt<128> pow10(int exponent) {
    BigInt<128> value{1};
    for (int i = 0; i < exponent; ++i) {
        value *= BigInt<128>{10};
    }
    return value;
}

} // namespace

TEST_CASE(bigint_construction_sign_extends) {
    const BigInt<128> negative{-1};
    CHECK(negative.is_negative());
    CHECK(negative.is_less_than_zero());
    CHECK(negative.sign() == -1);
    CHECK(negative.to_int64() == -1);
    CHECK(words_eq(negative, 0xFFFFFFFFFFFFFFFFull, 0xFFFFFFFFFFFFFFFFull));

    const BigInt<128> neg5{-5};
    CHECK(neg5.to_int64() == -5);
    CHECK(neg5.words()[3] == 0xFFFFFFFFu);

    const BigInt<128, false> unsigned_minus{-1};
    CHECK(!unsigned_minus.is_negative());
    CHECK(unsigned_minus.to_int64() == -1); // low bits only

    const BigInt<128> zero;
    CHECK(zero.is_zero());
    CHECK(zero.sign() == 0);
    CHECK(BigInt<128>::one().to_int64() == 1);
}

TEST_CASE(bigint_words_and_bytes_construction) {
    const std::array<u32, 4> words{0xAAAAAAAAu, 0xBBBBBBBBu, 0xCCCCCCCCu, 0xDDDDDDD2u};
    const BigInt<128> from_words{words};
    CHECK(from_words.words()[0] == 0xAAAAAAAAu);
    CHECK(from_words.words()[3] == 0xDDDDDDD2u);

    const unsigned char bytes[] = {0x01, 0x02, 0x03, 0x04, 0x05};
    const BigInt<128> from_bytes{std::span<const u8>{bytes, sizeof(bytes)}};
    CHECK(from_bytes.words()[0] == 0x04030201u);
    CHECK(from_bytes.words()[1] == 0x05u);
}

TEST_CASE(bigint_add_subtract_wrap) {
    const BigInt<128> max_minus_1 = BigInt<128>::one().shift_left(127) - BigInt<128>{1};
    CHECK(max_minus_1.is_greater_than_zero());
    CHECK((max_minus_1 + BigInt<128>{1}).is_negative()); // wraps to MinValue
    CHECK((BigInt<128>{5} - BigInt<128>{9}).to_int64() == -4);
    CHECK((-BigInt<128>{7}).to_int64() == -7);
    BigInt<128> negated{-7};
    negated.negate();
    CHECK(negated.to_int64() == 7);
    BigInt<128> value{10};
    value -= BigInt<128>{3};
    value += BigInt<128>{1};
    CHECK(value.to_int64() == 8);
    ++value;
    CHECK(value.to_int64() == 9);
    const BigInt<128> before = value++;
    CHECK(before.to_int64() == 9);
    CHECK(value.to_int64() == 10);
    --value;
    CHECK(value.to_int64() == 9);
}

TEST_CASE(bigint_multiply_golden) {
    // (2^64 - 1)^2 mod 2^128 = 2^128 - 2^65 + 1.
    const BigInt<128> factor = BigInt<128>::from_hex("0xFFFFFFFFFFFFFFFF").value_or(BigInt<128>{});
    const BigInt<128> square = factor * factor;
    CHECK(words_eq(square, 0xFFFFFFFFFFFFFFFEull, 1ull));

    // 20! fits in 128 bits.
    BigInt<128> factorial{1};
    for (int i = 2; i <= 20; ++i) {
        factorial *= BigInt<128>{static_cast<i64>(i)};
    }
    CHECK(factorial.to_string() == "0x21c3677c82b40000"); // 2432902008176640000
}

TEST_CASE(bigint_divide_and_remainder) {
    const BigInt<128> dividend = pow10(30);
    const BigInt<128> divisor = pow10(15);
    CHECK((dividend / divisor) == divisor);
    CHECK((dividend % divisor).is_zero());

    // Truncating division: -100 / 7 = -14 remainder -2.
    CHECK((BigInt<128>{-100} / BigInt<128>{7}).to_int64() == -14);
    CHECK((BigInt<128>{-100} % BigInt<128>{7}).to_int64() == -2);
    CHECK((BigInt<128>{100} / BigInt<128>{-7}).to_int64() == -14);
    CHECK((BigInt<128>{100} % BigInt<128>{-7}).to_int64() == 2);

    // divide_with_remainder roundtrip on a big hex value.
    const BigInt<128> big =
        BigInt<128>::from_hex("0x123456789ABCDEF0FEDCBA9876543210").value_or(BigInt<128>{});
    BigInt<128> remainder;
    BigInt<128> quotient = big;
    quotient.divide_with_remainder(BigInt<128>{1234567}, remainder);
    CHECK(quotient * BigInt<128>{1234567} + remainder == big);
    CHECK(remainder.is_greater_than_zero());
    CHECK(remainder.to_int64() < 1234567);

    // Division by zero saturates (documented Whale guard).
    BigInt<128> saturated{42};
    BigInt<128> sat_remainder;
    saturated.divide_with_remainder(BigInt<128>{0}, sat_remainder);
    CHECK(saturated.to_int64() == 42);
    CHECK(sat_remainder.to_int64() == 42);
    CHECK((BigInt<128>{9} % BigInt<128>{0}).to_int64() == 9);
}

TEST_CASE(bigint_signed_comparisons) {
    // Regression coverage for the engine's >= two-negatives bug.
    CHECK((BigInt<128>{-5} >= BigInt<128>{-9}));
    CHECK((BigInt<128>{-9} >= BigInt<128>{-5}) == false);
    CHECK((BigInt<128>{-5} <= BigInt<128>{-5}));
    CHECK((BigInt<128>{-5} >= BigInt<128>{-5}));
    CHECK(BigInt<128>{-5} < BigInt<128>{-1});
    CHECK(BigInt<128>{-1} < BigInt<128>{0});
    CHECK(BigInt<128>{0} < BigInt<128>{1});
    CHECK(BigInt<128>{-1} == BigInt<128>{-1});
    CHECK(BigInt<128>{-1} != BigInt<128>{1});
    CHECK(!(BigInt<128>{-1} < BigInt<128>{-1}));

    const BigInt<128, false> umax = BigInt<128, false>::from_hex("0xFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFF")
                                        .value_or(BigInt<128, false>{});
    CHECK(umax.is_greater_than_zero());
    CHECK(!umax.is_negative());
}

TEST_CASE(bigint_shifts) {
    CHECK((BigInt<128>{1}.shift_left(127)).is_negative()); // sign bit
    CHECK((BigInt<128>{-16} >> 2).to_int64() == -4);         // arithmetic
    CHECK((BigInt<128>{-1} >> 100).to_int64() == -1);        // sign fill
    CHECK((BigInt<128>{16} >> 2).to_int64() == 4);
    CHECK((BigInt<128>{1} << 200).is_zero());                // over-width
    CHECK((BigInt<128>{-8} >> 200).to_int64() == -1);        // over-width sign fill
    const BigInt<128, false> uvalue = BigInt<128, false>::from_words(
        std::array<u32, 4>{0xFFFFFFFFu, 0xFFFFFFFFu, 0u, 0u});
    CHECK((uvalue >> 32).to_int64() == 4294967295LL); // low word all ones
    CHECK((BigInt<128>{5} << 0) == BigInt<128>{5});
    CHECK((BigInt<128>{5} << -1) == BigInt<128>{5}.shift_right(1));
    BigInt<128> shifted{1};
    shifted <<= 64;
    CHECK(shifted.words()[2] == 1u);
    shifted >>= 32;
    CHECK(shifted.words()[1] == 1u);
}

TEST_CASE(bigint_sqrt_exact_and_floor) {
    BigInt<128> value{144};
    value.sqrt();
    CHECK(value.to_int64() == 12);

    BigInt<128> ten_pow30 = pow10(30);
    ten_pow30.sqrt();
    CHECK(ten_pow30 == pow10(15));

    BigInt<128> two_pow100 = BigInt<128>{1}.shift_left(100);
    two_pow100.sqrt();
    CHECK(two_pow100 == BigInt<128>{1}.shift_left(50));

    BigInt<128> floor_sqrt{10};
    floor_sqrt.sqrt();
    CHECK(floor_sqrt.to_int64() == 3);

    BigInt<128> negative{-25};
    negative.sqrt();
    CHECK(negative.is_zero());

    BigInt<128> zero;
    zero.sqrt();
    CHECK(zero.is_zero());
}

TEST_CASE(bigint_hex_parse_and_string) {
    const BigInt<128> value = BigInt<128>::from_hex("0x123456789ABCDEF0").value_or(BigInt<128>{});
    CHECK(value.to_string() == "0x123456789abcdef0");
    CHECK(BigInt<128>::from_hex("1234").value_or(BigInt<128>{}).to_int64() == 0x1234);
    CHECK(BigInt<128>::from_hex("0XFF").value_or(BigInt<128>{}).to_int64() == 255);
    CHECK(BigInt<128>{0}.to_string() == "0x00000000");

    BigInt<128> target{77};
    CHECK(!target.parse("0xZZ"));
    CHECK(target.to_int64() == 77); // unchanged on failure
    CHECK(!target.parse(""));
    CHECK(!target.parse("0x"));
    CHECK(!target.parse("340282366920938463463374607431768211455")); // decimal, invalid hex + too long
    CHECK(target.parse("0x10"));
    CHECK(target.to_int64() == 16);
}

TEST_CASE(bigint_bit_access_bounds_safe) {
    BigInt<128> value;
    value.set_bit(0, 1);
    value.set_bit(127, 1);
    CHECK(value.get_bit(0) == 1);
    CHECK(value.get_bit(127) == 1);
    CHECK(value.get_bit(64) == 0);
    CHECK(value.get_bit(128) == 0);
    CHECK(value.get_bit(-3) == 0);
    value.set_bit(200, 1); // ignored
    CHECK(value.get_highest_non_zero_bit() == 127);
    CHECK(value.get_highest_non_zero_word() == 3);
    value.set_bit(127, 0);
    CHECK(value.get_highest_non_zero_bit() == 0);
    CHECK(value[0]);
    CHECK(!value[5]);
    CHECK(!value[999]);
    CHECK(value.is_first_bit_set());
}

TEST_CASE(bigint_bitwise_ops) {
    const BigInt<128> a = BigInt<128>::from_hex("0xFF00FF00FF00FF00").value_or(BigInt<128>{});
    const BigInt<128> b = BigInt<128>::from_hex("0x0FF00FF00FF00FF0").value_or(BigInt<128>{});
    CHECK((a & b) == BigInt<128>::from_hex("0x0F000F000F000F00").value_or(BigInt<128>{}));
    CHECK(((a | b) & ~a) == (b & ~a));
    CHECK(((a ^ b) ^ b) == a);
    CHECK((~BigInt<128>{0}).is_negative());
    BigInt<128> c = a;
    c ^= b;
    CHECK(c == (a ^ b));
}

TEST_CASE(bigint_256_wide_smoke) {
    BigInt<256> value{1};
    value.shift_left(200);
    CHECK(value.get_highest_non_zero_bit() == 200);
    CHECK((value >> 200) == BigInt<256>{1});
    const BigInt<256> neg{-3};
    CHECK(neg.is_negative());
    CHECK(neg.sign() == -1);
    CHECK((neg * neg).to_int64() == 9);
    CHECK(BigInt<256>::num_words == 8);
    CHECK(BigInt<256>::num_bits == 256);
}

} // namespace test_bigint

// ==== int128 (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_int128 {


namespace {

using namespace whale;
using namespace whale::int128;

UInt128 u128(u64 hi, u64 lo) { return UInt128{hi, lo}; }

} // namespace

TEST_CASE(int128_construction_and_quads) {
    const UInt128 zero;
    CHECK(zero.is_zero());
    CHECK(!zero.is_nonzero());
    CHECK(zero.hi() == 0ull && zero.lo() == 0ull);

    const UInt128 from64{42ull};
    CHECK(from64.lo() == 42ull && from64.hi() == 0ull);

    const UInt128 pair{3ull, 4ull};
    CHECK(pair.hi() == 3ull && pair.lo() == 4ull);

    const UInt128 quads{1u, 2u, 3u, 4u}; // part3..part0
    CHECK(quads.hi() == ((1ull << 32) | 2ull));
    CHECK(quads.lo() == ((3ull << 32) | 4ull));
    CHECK(quads.get_quad_part(3).value_or(0) == 1u);
    CHECK(quads.get_quad_part(2).value_or(0) == 2u);
    CHECK(quads.get_quad_part(1).value_or(0) == 3u);
    CHECK(quads.get_quad_part(0).value_or(0) == 4u);
    CHECK(!quads.get_quad_part(4).has_value());

    UInt128 edited{9ull, 9ull};
    CHECK(edited.set_quad_part(0, 7u));
    CHECK(edited.lo() == 7ull); // quad 0 replaced; hi limb untouched
    CHECK(!edited.set_quad_part(9, 1u));

    edited.set(5ull, 6ull);
    CHECK(edited.hi() == 5ull && edited.lo() == 6ull);
    edited.set_zero();
    CHECK(edited.is_zero());
    CHECK(UInt128::max().hi() == 0xFFFFFFFFFFFFFFFFull);
    CHECK(UInt128::max().lo() == 0xFFFFFFFFFFFFFFFFull);
}

TEST_CASE(int128_comparisons) {
    CHECK((UInt128{0ull, 5ull} < UInt128{0ull, 6ull}));
    CHECK((UInt128{0ull, 9ull} < UInt128{1ull, 0ull})); // hi dominates
    CHECK((UInt128{2ull, 0ull} > UInt128{1ull, 0xFFFFFFFFFFFFFFFFull}));
    CHECK((UInt128{7ull, 7ull} == UInt128{7ull, 7ull}));
    CHECK((UInt128{7ull, 7ull} != UInt128{7ull, 8ull}));
    CHECK((UInt128{7ull, 7ull} <= UInt128{7ull, 7ull}));
    CHECK((UInt128{7ull, 7ull} >= UInt128{7ull, 7ull}));
    CHECK(UInt128{}.is_zero());
    CHECK(!UInt128{}.is_nonzero());
}

TEST_CASE(int128_u32_ops_engine_parity) {
    const UInt128 big = u128(0, 0xFFFFFFFFull); // 2^32 - 1
    CHECK(big.add_u32(1u) == UInt128{0x100000000ull}); // carry into next quad
    CHECK(UInt128{}.sub_u32(1u) == UInt128::max()); // borrow wraps
    CHECK(u128(0, 0xFFFFFFFFull).multiply_u32(2u) == UInt128{0x1FFFFFFFEull});

    u32 remainder = 999u;
    const UInt128 dividend = u128(1ull, 0ull); // 2^64
    const UInt128 quotient = dividend.divide_u32(10u, remainder);
    CHECK(remainder == 6u);                    // 2^64 = 10*q + 6
    CHECK(quotient * UInt128{10ull} + UInt128{6ull} == dividend);

    // Division by zero: quotient unchanged, remainder untouched.
    remainder = 77u;
    CHECK(dividend.divide_u32(0u, remainder) == dividend);
    CHECK(remainder == 77u);

    UInt128 acc{100ull};
    acc += 23u;
    acc -= 3u;
    acc *= 2u;
    acc /= 10u;
    CHECK(acc == UInt128{24ull});
    acc %= 7u;
    CHECK(acc == UInt128{3ull});
}

TEST_CASE(int128_full_arithmetic) {
    const UInt128 two64{1ull << 63, 0}; // 2^127 top bit via hi
    CHECK((two64 + two64) == UInt128{0}); // wraps modulo 2^128

    const UInt128 max64{0ull, 0xFFFFFFFFFFFFFFFFull}; // 2^64 - 1
    const UInt128 square = max64 * max64;
    CHECK(square.hi() == 0xFFFFFFFFFFFFFFFEull);
    CHECK(square.lo() == 1ull);

    CHECK((UInt128{5ull} - UInt128{9ull}) == UInt128::max() - UInt128{3ull});
    CHECK((-UInt128{1ull}) == UInt128::max());
    CHECK((-UInt128{}).is_zero());

    UInt128 counter{0ull, 0xFFFFFFFFFFFFFFFFull}; // 2^64 - 1
    ++counter;
    CHECK(counter == u128(1ull, 0ull));
    const UInt128 before = counter++;
    CHECK(before == u128(1ull, 0ull));
    CHECK(counter == u128(1ull, 1ull));
    --counter;
    CHECK(counter == u128(1ull, 0ull));
}

TEST_CASE(int128_division_roundtrip) {
    // Operands sized so the product fits in 128 bits
    // (a * b mod 2^128 would otherwise lose the roundtrip).
    const UInt128 a = UInt128::from_string("123456789012345678901234567890").value_or(UInt128{});
    const UInt128 b{987654321ull};
    const UInt128 product = a * b;
    const auto [quotient, remainder] = product.divide(b);
    CHECK(quotient == a);
    CHECK(remainder.is_zero());
    CHECK((product / b) == a);
    CHECK((product % b).is_zero());

    const UInt128 dividend = UInt128{1} << 100;
    const auto [q2, r2] = dividend.divide(UInt128{1} << 30);
    CHECK(q2 == (UInt128{1} << 70));
    CHECK(r2.is_zero());

    // Division/modulo by zero saturates to the dividend.
    CHECK(dividend.divide(UInt128{}).first == dividend);
    CHECK(dividend.divide(UInt128{}).second == dividend);
    CHECK((dividend / UInt128{}) == dividend);
    CHECK((dividend % UInt128{}) == dividend);
}

TEST_CASE(int128_shifts_cross_limbs) {
    const UInt128 one{1};
    CHECK((one << 64) == u128(1ull, 0ull));
    CHECK((one << 127) == u128(0x8000000000000000ull, 0ull));
    CHECK((one << 128).is_zero());
    CHECK((one << 200).is_zero());

    const UInt128 top = UInt128::max();
    CHECK((top << 4).lo() == 0xFFFFFFFFFFFFFFF0ull);
    CHECK((top >> 4) == u128(0x0FFFFFFFFFFFFFFFull, 0xFFFFFFFFFFFFFFFFull));
    CHECK((top >> 128).is_zero());
    CHECK((top >> 64) == u128(0ull, 0xFFFFFFFFFFFFFFFFull));
    CHECK((one << 0) == one);
    CHECK(((one << 65) >> 65) == one);
}

TEST_CASE(int128_bitwise_ops) {
    const UInt128 a = u128(0xFF00FF00FF00FF00ull, 0x0F0F0F0F0F0F0F0Full);
    const UInt128 b = u128(0x0FF00FF00FF00FF0ull, 0x3333333333333333ull);
    CHECK((a & b).hi() == 0x0F000F000F000F00ull);
    CHECK((a | b).lo() == 0x3F3F3F3F3F3F3F3Full);
    CHECK(((a ^ b) ^ b) == a);
    CHECK((~UInt128{}).hi() == 0xFFFFFFFFFFFFFFFFull);
    CHECK((~UInt128{}) == UInt128::max());
    UInt128 c = a;
    c &= b;
    CHECK(c == (a & b));
    c |= b;
    CHECK(c == b); // (a & b) | b absorbs to b
}

TEST_CASE(int128_narrowing) {
    CHECK(UInt128{42ull}.to_u64_checked().value_or(0) == 42ull);
    CHECK(!u128(1ull, 0ull).to_u64_checked().has_value());
    CHECK(u128(1ull, 7ull).to_u64() == 7ull); // truncates
    CHECK(UInt128::max().to_u64() == 0xFFFFFFFFFFFFFFFFull);
}

TEST_CASE(int128_decimal_string_roundtrip) {
    CHECK(UInt128{}.to_string() == "0");
    CHECK(UInt128{12345ull}.to_string() == "12345");
    CHECK(UInt128::max().to_string() == "340282366920938463463374607431768211455");

    const auto parsed = UInt128::from_string("340282366920938463463374607431768211455");
    REQUIRE(parsed.has_value());
    CHECK(*parsed == UInt128::max());
    const auto small = UInt128::from_string("00042");
    REQUIRE(small.has_value());
    CHECK(*small == UInt128{42ull});

    CHECK(!UInt128::from_string("").has_value());
    CHECK(!UInt128::from_string("12x3").has_value());
    CHECK(!UInt128::from_string("-1").has_value());
    CHECK(!UInt128::from_string("340282366920938463463374607431768211456").has_value());
}

TEST_CASE(int128_set_bits_and_bit_at) {
    UInt128 value;
    value.set_bit(0);
    value.set_bit(64);
    value.set_bit(127);
    CHECK(value.bit_at(0));
    CHECK(value.bit_at(64));
    CHECK(value.bit_at(127));
    CHECK(!value.bit_at(63));
    CHECK(!value.bit_at(128));
    CHECK(value == u128(0x8000000000000001ull, 1ull));
    value.set_bit(200); // ignored
    CHECK(value == u128(0x8000000000000001ull, 1ull));
}

} // namespace test_int128

// ==== guarded (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_guarded {


namespace {

using namespace whale;
using namespace whale::guarded;

bool matches(const GuardedInt<signed char>& got, bool expect_valid, long long expect_value) {
    if (!expect_valid) {
        return !got.is_valid();
    }
    return got.is_valid() && got.get(0) == static_cast<signed char>(expect_value);
}

bool matches_u(const GuardedInt<unsigned char>& got, bool expect_valid,
               unsigned long long expect_value) {
    if (!expect_valid) {
        return !got.is_valid();
    }
    return got.is_valid() && got.get(0) == static_cast<unsigned char>(expect_value);
}

} // namespace

TEST_CASE(guarded_default_invalid_and_fallback) {
    const GuardedInt32 empty;
    CHECK(!empty.is_valid());
    CHECK(empty.get(7) == 7);
    CHECK(empty.get_checked() == 0); // Whale: no assert, just default
    CHECK(empty.get_checked(-3) == -3);

    const GuardedInt32 five{5};
    CHECK(five.is_valid());
    CHECK(five.get(7) == 5);
    CHECK(five == GuardedInt32{5});
    CHECK(five != GuardedInt32{6});
    CHECK(empty == GuardedInt32{}); // two invalids compare equal
    CHECK(!(empty == five));
    CHECK(empty != five);
}

TEST_CASE(guarded_conversion_range_checks) {
    CHECK(GuardedInt32{static_cast<i64>(3000000000LL)}.is_valid() == false);
    CHECK(GuardedInt32{static_cast<i64>(2000000000LL)}.is_valid());
    CHECK(GuardedInt64{std::numeric_limits<u32>::max()}.is_valid());
    CHECK(!GuardedInt32{std::numeric_limits<u32>::max()}.is_valid());
    CHECK(!GuardedInt32{static_cast<u64>(1) << 63}.is_valid());
    CHECK(GuardedInt32{static_cast<i8>(-5)}.get(0) == -5);
}

TEST_CASE(guarded_exhaustive_i8_arithmetic) {
    for (int a = -128; a <= 127; ++a) {
        for (int b = -128; b <= 127; ++b) {
            const GuardedInt<signed char> ga{static_cast<signed char>(a)};
            const GuardedInt<signed char> gb{static_cast<signed char>(b)};
            const long long sa = a;
            const long long sb = b;
            const auto in_range = [](long long v) { return v >= -128 && v <= 127; };
            CHECK(matches(ga + gb, in_range(sa + sb), sa + sb));
            CHECK(matches(ga - gb, in_range(sa - sb), sa - sb));
            CHECK(matches(ga * gb, in_range(sa * sb), sa * sb));
            const bool div_bad = sb == 0 || (sa == -128 && sb == -1);
            CHECK(matches(ga / gb, !div_bad, div_bad ? 0 : sa / sb));
            CHECK(matches(ga % gb, !div_bad, div_bad ? 0 : sa % sb));
        }
    }
}

TEST_CASE(guarded_exhaustive_i8_shifts) {
    for (int a = -128; a <= 127; ++a) {
        const GuardedInt<signed char> ga{static_cast<signed char>(a)};
        for (int shift = -2; shift <= 10; ++shift) {
            const GuardedInt<signed char> gs{static_cast<signed char>(shift)};
            const bool shift_ok = shift >= 0 && shift < 8;
            const long long left = static_cast<long long>(a) << shift;
            const bool left_ok = shift_ok && left >= -128 && left <= 127;
            CHECK(matches(ga << gs, left_ok, left));
            CHECK(matches(ga >> gs, shift_ok, shift_ok ? (a >> shift) : 0));
        }
    }
}

TEST_CASE(guarded_exhaustive_u8_arithmetic_and_shifts) {
    for (int a = 0; a <= 255; ++a) {
        for (int b = 0; b <= 255; ++b) {
            const GuardedInt<unsigned char> ga{static_cast<unsigned char>(a)};
            const GuardedInt<unsigned char> gb{static_cast<unsigned char>(b)};
            CHECK(matches_u(ga + gb, a + b <= 255, static_cast<unsigned>(a + b)));
            CHECK(matches_u(ga - gb, a >= b, static_cast<unsigned>(a - b)));
            CHECK(matches_u(ga * gb, a * b <= 255, static_cast<unsigned>(a * b)));
            CHECK(matches_u(ga / gb, b != 0, b != 0 ? static_cast<unsigned>(a / b) : 0u));
            CHECK(matches_u(ga % gb, b != 0, b != 0 ? static_cast<unsigned>(a % b) : 0u));
        }
    }
    for (int a = 0; a <= 255; ++a) {
        const GuardedInt<unsigned char> ga{static_cast<unsigned char>(a)};
        for (int shift = 0; shift <= 9; ++shift) {
            const GuardedInt<unsigned char> gs{static_cast<unsigned char>(shift)};
            const unsigned left = static_cast<unsigned>(a) << shift;
            const bool left_ok = shift < 8 && left <= 255u;
            CHECK(matches_u(ga << gs, left_ok, left));
        }
    }
}

TEST_CASE(guarded_boundaries_i32_i64) {
    const GuardedInt32 max32{std::numeric_limits<i32>::max()};
    CHECK(!((max32 + GuardedInt32{1}).is_valid()));
    CHECK((max32 + GuardedInt32{0}).is_valid());
    const GuardedInt32 min32{std::numeric_limits<i32>::min()};
    CHECK(!(min32 - GuardedInt32{1}).is_valid());
    CHECK(!(-min32).is_valid());       // unary minus overflows at Min
    CHECK(!(min32 / GuardedInt32{-1}).is_valid());
    CHECK(!(min32 % GuardedInt32{-1}).is_valid());
    CHECK(!min32.absolute().is_valid());
    CHECK((-GuardedInt32{-5}).get(0) == 5);
    CHECK(GuardedInt32{-5}.absolute().get(0) == 5);

    const GuardedInt64 huge = GuardedInt64{std::numeric_limits<i64>::max()} *
                              GuardedInt64{2};
    CHECK(!huge.is_valid());

    const GuardedInt<u32> umax{std::numeric_limits<u32>::max()};
    CHECK((umax + GuardedInt<u32>{0u}).is_valid());
    CHECK(!(umax + GuardedInt<u32>{1u}).is_valid());
    CHECK(!(-GuardedInt<u32>{0u}).is_valid() == false); // -0 is valid
    CHECK(!(-GuardedInt<u32>{1u}).is_valid());
}

TEST_CASE(guarded_comparison_families) {
    const GuardedInt32 five{5};
    const GuardedInt32 invalid;
    CHECK(five.comparison_valid(GuardedInt32{9}));
    CHECK(!five.comparison_valid(invalid));
    CHECK(five.valid_and_less_than(9));
    CHECK(!five.valid_and_less_than(5));
    CHECK(five.valid_and_less_or_equal(5));
    CHECK(five.valid_and_greater_than(4));
    CHECK(five.valid_and_greater_or_equal(5));
    CHECK(!five.valid_and_less_than(9) == false);
    CHECK(!invalid.valid_and_less_than(9));

    CHECK(invalid.invalid_or_less_than(9));
    CHECK(invalid.invalid_or_greater_or_equal(9));
    CHECK(five.invalid_or_less_than(9));
    CHECK(!five.invalid_or_less_than(3));
    // Out-of-range raw operand converts invalid -> invalid_or_* true.
    CHECK(five.invalid_or_less_than(static_cast<i64>(3000000000LL)));
    CHECK(!five.valid_and_less_than(static_cast<i64>(3000000000LL)));
}

TEST_CASE(guarded_mixed_and_compound_operators) {
    GuardedInt32 total{10};
    total += 5;
    total *= GuardedInt32{4};
    CHECK(total.get(0) == 60);
    total -= 100;
    CHECK(total.get(0) == -40);
    total <<= 2;
    CHECK(total.get(0) == -160);
    total >>= GuardedInt32{3};
    CHECK(total.get(0) == -20);

    CHECK((2 * GuardedInt32{21}).get(0) == 42);
    CHECK((100 - GuardedInt32{58}).get(0) == 42);
    CHECK((GuardedInt32{84} / 2).get(0) == 42);
    CHECK((GuardedInt32{84} % 40).get(0) == 4);

    // Once invalid, always invalid through a chain.
    GuardedInt32 broken{std::numeric_limits<i32>::max()};
    broken += 1;
    broken -= 1000;
    broken *= 2;
    CHECK(!broken.is_valid());

    // Division/modulo by zero and bad shifts poison the result.
    CHECK(!(GuardedInt32{1} / GuardedInt32{0}).is_valid());
    CHECK(!(GuardedInt32{1} % 0).is_valid());
    CHECK(!(GuardedInt32{1} << 32).is_valid());
    CHECK(!(GuardedInt32{1} << GuardedInt32{-1}).is_valid());
    CHECK(!(GuardedInt32{1} >> 32).is_valid());
    CHECK((GuardedInt32{-8} >> 1).get(0) == -4); // arithmetic shift
}

TEST_CASE(guarded_size_computation_scenario) {
    const GuardedInt32 width{100000};
    const GuardedInt32 height{100000};
    const GuardedInt32 bytes32 = width * height * 4; // overflows i32
    CHECK(!bytes32.is_valid());
    CHECK(bytes32.invalid_or_greater_than(0));

    const GuardedInt64 bytes64 = GuardedInt64{width.get(0)} * GuardedInt64{height.get(0)} * 4;
    CHECK(bytes64.is_valid());
    CHECK(bytes64.get(0) == 40000000000LL);
    CHECK(bytes64.invalid_or_greater_than(1LL << 30)); // exceeds a 1 GiB limit
    CHECK(!bytes64.invalid_or_greater_than(40000000000LL));
}

} // namespace test_guarded

// ==== half (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_half {


namespace {

using namespace whale;
using namespace whale::half;

u16 enc(f32 value) { return float_to_half_bits(value); }

} // namespace

TEST_CASE(half_exact_powers_and_simple_values) {
    CHECK(enc(0.0f) == 0x0000);
    CHECK(enc(-0.0f) == 0x8000);
    CHECK(enc(1.0f) == 0x3C00);
    CHECK(enc(-1.0f) == 0xBC00);
    CHECK(enc(2.0f) == 0x4000);
    CHECK(enc(0.5f) == 0x3800);
    CHECK(enc(65504.0f) == 0x7BFF); // largest finite
    CHECK(enc(-65504.0f) == 0xFBFF);
    CHECK(enc(0.1f) == 0x2E66);

    CHECK_NEAR(half_to_float_bits(0x3C00), 1.0, 0.0);
    CHECK_NEAR(half_to_float_bits(0x0000), 0.0, 0.0);
    CHECK(std::signbit(half_to_float_bits(0x8000)));
    CHECK(std::isinf(half_to_float_bits(0x7C00)));
    CHECK(std::isnan(half_to_float_bits(0x7E00)));
}

TEST_CASE(half_overflow_and_round_to_nearest_even) {
    CHECK(enc(70000.0f) == 0x7C00);       // overflow -> inf
    CHECK(enc(65520.0f) == 0x7C00);       // RTNE tie above max finite -> inf
    CHECK(enc(65519.0f) == 0x7BFF);       // just below the tie stays finite
    CHECK(enc(-70000.0f) == 0xFC00);
    CHECK(enc(std::numeric_limits<f32>::infinity()) == 0x7C00);
    CHECK(enc(-std::numeric_limits<f32>::infinity()) == 0xFC00);
    // NaN stays NaN with the quiet bit set and sign preserved.
    const u16 nan_bits = enc(std::numeric_limits<f32>::quiet_NaN());
    CHECK((nan_bits & 0x7C00u) == 0x7C00u);
    CHECK((nan_bits & 0x03FFu) != 0);
    CHECK(std::isnan(half_to_float_bits(nan_bits)));

    // RTNE at the last retained bit: values between 1.0 (mantissa 0) and
    // the next step (2^-10): halfway ties to even.
    CHECK(enc(1.0f + 0x1p-11f) == 0x3C00);          // tie -> even (down)
    CHECK(enc(1.0f + 3.0f * 0x1p-11f) == 0x3C02);   // tie at 1.5 steps -> even (up)
}

TEST_CASE(half_subnormals) {
    const f32 min_subnormal = std::ldexp(1.0f, -24);
    CHECK(enc(min_subnormal) == 0x0001);
    CHECK_NEAR(half_to_float_bits(0x0001), min_subnormal, 0.0);
    CHECK(enc(-min_subnormal) == 0x8001);
    CHECK_NEAR(half_to_float_bits(0x8001), -min_subnormal, 0.0);
    // Half of the minimum subnormal ties to even zero.
    CHECK(enc(std::ldexp(1.0f, -25)) == 0x0000);
    // 1.5x the minimum subnormal ties to 2 (even).
    CHECK(enc(std::ldexp(3.0f, -25)) == 0x0002);
    // Largest subnormal and the min normal boundary.
    CHECK(enc(std::ldexp(1023.0f, -24)) == 0x03FF);
    CHECK(enc(std::ldexp(1.0f, -14)) == 0x0400);
    // Float subnormals are far below half range: flush to zero (sign kept).
    CHECK(enc(1e-40f) == 0x0000);
    CHECK(enc(-1e-40f) == 0x8000);
}

TEST_CASE(half_round_trips_exact_values) {
    // -987.25 needs 11 fraction bits, one more than half carries: it is
    // rounded (to -987.0 or -987.5), so it belongs with the approx group.
    const f32 exact[] = {0.0f,  1.0f,  -1.0f, 0.5f, -0.25f, 2.0f, 65504.0f, 0.00006103515625f,
                         3.1415927f /*approx within half ulp*/};
    for (const f32 value : exact) {
        const f32 back = half_to_float_bits(enc(value));
        if (value == 3.1415927f) {
            CHECK(std::abs(back - value) < 0.001f);
        } else {
            CHECK(back == value);
        }
    }
    CHECK(half_to_float_bits(enc(-987.25f)) == -987.0f); // tie-to-even at the dropped bit
    // 1234.5 needs 11 fraction bits; RTNE drops the .5 (even mantissa).
    CHECK(half_to_float_bits(enc(1234.5f)) == 1234.0f);
    // Every half bit pattern round-trips through float and back.
    for (u32 bits = 0; bits < 65536; bits += 251) {
        const f32 decoded = half_to_float_bits(static_cast<u16>(bits));
        if (std::isnan(decoded)) {
            continue; // NaN payloads are quieted/canonicalized
        }
        CHECK(enc(decoded) == static_cast<u16>(bits));
    }
}

TEST_CASE(half_clamps) {
    CHECK(clamp_finite(Half{0x7C00}).bits == 0x7BFF);
    CHECK(clamp_finite(Half{0xFC00}).bits == 0xFBFF);
    CHECK(clamp_finite(Half{0x7E00}).bits == 0x0000); // NaN -> 0
    CHECK(clamp_finite(Half{0xFE00}).bits == 0x0000);
    CHECK(clamp_finite(Half{0x3C00}).bits == 0x3C00);
    CHECK(clamp_finite(Half{0x8001}).bits == 0x8001);

    CHECK(clamp_nonnegative_finite(Half{0x7C00}).bits == 0x7BFF);
    CHECK(clamp_nonnegative_finite(Half{0xBC00}).bits == 0x0000); // negative -> 0
    CHECK(clamp_nonnegative_finite(Half{0xFE00}).bits == 0x0000); // neg NaN -> 0
    CHECK(clamp_nonnegative_finite(Half{0x3C00}).bits == 0x3C00);
}

} // namespace test_half

// ==== halfvec (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_halfvec {


namespace {

using namespace whale;
using namespace whale::halfvec;

} // namespace

TEST_CASE(halfvec_vec2_packing) {
    const HalfVec2 value = HalfVec2::from_vec2(Vec2{1.0f, -2.0f});
    CHECK(value.x.bits == 0x3C00u);
    CHECK(value.y.bits == 0xC000u);
    CHECK(value.to_bits() == 0xC0003C00u);

    const Vec2 back = value.to_vec2();
    CHECK_NEAR(back.x, 1.0f, 0.0f);
    CHECK_NEAR(back.y, -2.0f, 0.0f);

    const HalfVec2 unpacked = HalfVec2::from_bits(0x38003C00u);
    CHECK(unpacked.x.to_float() == 1.0f);
    CHECK(unpacked.y.to_float() == 0.5f);
    CHECK(unpacked.to_bits() == 0x38003C00u);

    CHECK(HalfVec2{} == HalfVec2::from_bits(0));
    CHECK(HalfVec2::from_vec2(Vec2{0.0f, 0.0f}) != value);
}

TEST_CASE(halfvec_vec2_overflow_and_clamp) {
    // Overflow flushes to infinity like the scalar half type.
    const HalfVec2 huge = HalfVec2::from_vec2(Vec2{70000.0f, 1.0f});
    CHECK(huge.x.bits == 0x7C00u);
    const HalfVec2 cleaned = huge.clamped_finite();
    CHECK(cleaned.x.bits == 0x7BFFu); // largest finite half
    CHECK(cleaned.y.bits == 0x3C00u);
    CHECK_NEAR(cleaned.x.to_float(), 65504.0f, 0.0f);

    // NaN bits clamp to zero.
    const HalfVec2 nan_bits = HalfVec2::from_bits(0x7E003C00u);
    const HalfVec2 nan_clean = nan_bits.clamped_finite();
    CHECK(nan_clean.y.bits == 0u);
    CHECK(nan_clean.x.bits == 0x3C00u);
    CHECK(std::isnan(nan_bits.y.to_float()));
}

TEST_CASE(halfvec_color_packing) {
    const lincol::LinColor source{1.0f, 0.5f, -2.0f, 65504.0f};
    const HalfColor packed = HalfColor::from_lincolor(source);
    CHECK(packed.r.bits == 0x3C00u);
    CHECK(packed.g.bits == 0x3800u);
    CHECK(packed.b.bits == 0xC000u);
    CHECK(packed.a.bits == 0x7BFFu);
    CHECK(packed.to_bits() == 0x7BFFC00038003C00ull);

    const lincol::LinColor back = packed.to_lincolor();
    CHECK_NEAR(back.r, 1.0f, 0.0f);
    CHECK_NEAR(back.g, 0.5f, 0.0f);
    CHECK_NEAR(back.b, -2.0f, 0.0f);
    CHECK_NEAR(back.a, 65504.0f, 0.0f);

    const HalfColor unpacked = HalfColor::from_bits(0x7BFFC00038003C00ull);
    CHECK(unpacked == packed);
    CHECK(HalfColor{} == HalfColor::from_bits(0));
}

TEST_CASE(halfvec_color_rounding_and_clamp) {
    // 0.1 is not representable; nearest half is 0x2E66 (0.099975586).
    const HalfColor packed = HalfColor::from_lincolor(lincol::LinColor{0.1f, 0.0f, 0.0f, 1.0f});
    CHECK(packed.r.bits == 0x2E66u);
    CHECK_NEAR(packed.r.to_float(), 0.099975586f, 1e-8f);

    const HalfColor with_inf =
        HalfColor::from_lincolor(lincol::LinColor{std::numeric_limits<f32>::infinity(), 0, 0, 1});
    CHECK(with_inf.r.bits == 0x7C00u);
    const HalfColor cleaned = with_inf.clamped_finite();
    CHECK(cleaned.r.bits == 0x7BFFu);
    CHECK(cleaned.a.bits == 0x3C00u);
}

} // namespace test_halfvec

// ==== floatpacker (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_floatpacker {


namespace {

using namespace whale;
using namespace whale::floatpacker;

bool near(f32 a, f32 b, f32 tol = 1e-6f) { return std::abs(a - b) <= tol; }

} // namespace

TEST_CASE(floatpacker_layout_constants) {
    using Half = FloatPacker<5, 10, true>;
    CHECK(Half::num_output_bits == 16u);
    CHECK(Half::sign_shift == 15u);
    CHECK(Half::mantissa_shift == 13);
    CHECK(Half::exponent_bias == 15);
    CHECK(Half::min_exponent == -16);
    CHECK(Half::max_exponent == 15);
    CHECK(Half::mantissa_mask == 0x3FFu);
    CHECK(Half::exponent_mask == 0x7C00u);
    CHECK(Half::sign_mask == 0x8000u);

    using Bfloat = FloatPacker<8, 7, false>;
    CHECK(Bfloat::sign_shift == 15u);
    CHECK(Bfloat::exponent_bias == 127);
    CHECK(Bfloat::min_exponent == -128);
}

TEST_CASE(floatpacker_zero_and_negative_zero) {
    const FloatPackerHalf packer{};
    CHECK(packer.encode(0.0f) == 0u);
    CHECK(packer.encode(-0.0f) == 0u);
    CHECK(packer.decode(0) == 0.0f);
}

TEST_CASE(floatpacker_known_bit_patterns) {
    const FloatPackerHalf packer{};
    CHECK(packer.encode(1.0f) == 0x4000u);   // exp field 16 (unbiased + 16), mantissa 0
    CHECK(packer.encode(-2.5f) == 0xC500u);  // sign, exp 17, mantissa 0x100
    CHECK(packer.decode(0x4000) == 1.0f);
    CHECK(packer.decode(0xC500) == -2.5f);
    CHECK(packer.decode(0x0001) > 0.0f); // smallest subnormal-ish step decodes > 0

    const FloatPackerBfloat bfloat_packer{};
    CHECK(bfloat_packer.encode(1.0f) == 0x4000u);
    CHECK(bfloat_packer.decode(0x4000) == 1.0f);
}

TEST_CASE(floatpacker_full_precision_is_identity) {
    const FloatPacker<8, 23, false> packer{};
    const f32 values[] = {1.0f, -2.5f, 3.14159265f, 1e-30f, 1e30f, 0.1f, -12345.678f};
    for (const f32 value : values) {
        CHECK(packer.decode(packer.encode(value)) == value);
    }
}

TEST_CASE(floatpacker_rounding_vs_truncation) {
    const FloatPacker<5, 10, true> rounding{};
    const FloatPacker<5, 10, false> truncating{};
    // 1 + 2^-11 is exactly half a ULP of the 10-bit mantissa at 1.0.
    const f32 half_ulp = 1.0f + 0.00048828125f;
    CHECK(near(rounding.decode(rounding.encode(half_ulp)), 1.0f + 0.0009765625f, 1e-7f));
    CHECK(truncating.decode(truncating.encode(half_ulp)) == 1.0f);
    // Below half a ULP rounds down.
    const f32 under_half = 1.0f + 0.000244140625f;
    CHECK(rounding.decode(rounding.encode(under_half)) == 1.0f);
}

TEST_CASE(floatpacker_saturates_and_flushes) {
    const FloatPackerHalf packer{};
    const f32 huge = packer.decode(packer.encode(1e9f));
    CHECK(std::isfinite(huge));
    CHECK(huge > 60000.0f); // clamped near the format max (~65504)
    CHECK(packer.encode(1e-9f) == 0u); // below min exponent: flush
    CHECK(packer.encode(-1e9f) > 0x8000u); // sign preserved on saturation
    CHECK(packer.decode(packer.encode(-1e9f)) < -60000.0f);
}

TEST_CASE(floatpacker_roundtrip_error_bound) {
    const FloatPackerHalf packer{};
    // Values in the normal range roundtrip within half a ULP
    // relative error (rounding packer).
    unsigned state = 7u;
    for (int i = 0; i < 20000; ++i) {
        state = state * 1664525u + 1013904223u;
        const f32 mantissa = static_cast<f32>((state >> 8) % 2000u) / 1000.0f + 0.5f;
        state = state * 1664525u + 1013904223u;
        const int exponent = static_cast<int>((state >> 8) % 29u) - 14;
        const f32 value = std::ldexp(mantissa, exponent);
        const f32 roundtripped = packer.decode(packer.encode(value));
        CHECK(std::abs(roundtripped - value) <= value * 0.0006f);
    }
}

TEST_CASE(floatpacker_infinity_and_nan_saturate_finite) {
    // The engine's clamp maps Inf/NaN (IEEE exponent 255) to
    // max_exponent with the mantissa retained: both decode to
    // large finite values, not back to Inf/NaN.
    const FloatPackerHalf packer{};
    const f32 inf = packer.decode(packer.encode(std::numeric_limits<f32>::infinity()));
    CHECK(std::isfinite(inf));
    CHECK(inf == 32768.0f); // clamped exponent, zero mantissa: 2^15
    const f32 nan_value = packer.decode(packer.encode(std::numeric_limits<f32>::quiet_NaN()));
    CHECK(std::isfinite(nan_value));
    CHECK(nan_value > 40000.0f && nan_value < 60000.0f); // mantissa retained
}

} // namespace test_floatpacker

// ==== polyroots (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_polyroots {


namespace {

using namespace whale;
using namespace whale::polyroots;

// Builds low-to-high coefficients of prod(x - root_i).
std::vector<f64> from_roots(std::initializer_list<f64> roots) {
    std::vector<f64> coeffs{1.0};
    for (const f64 root : roots) {
        std::vector<f64> next(coeffs.size() + 1, 0.0);
        for (std::size_t i = 0; i < coeffs.size(); ++i) {
            next[i] += coeffs[i] * (-root);
            next[i + 1] += coeffs[i];
        }
        coeffs = next;
    }
    return coeffs;
}

bool roots_near(const std::vector<f64>& actual, std::initializer_list<f64> expected, f64 tol) {
    if (actual.size() != expected.size()) {
        return false;
    }
    std::size_t i = 0;
    for (const f64 want : expected) {
        if (std::abs(actual[i++] - want) > tol) {
            return false;
        }
    }
    return true;
}

bool residuals_small(const std::vector<f64>& coeffs, const std::vector<f64>& roots) {
    for (const f64 root : roots) {
        if (std::abs(evaluate(coeffs, root)) > 1e-6) {
            return false;
        }
    }
    return true;
}

} // namespace

TEST_CASE(polyroots_evaluate_and_derivative) {
    const std::vector<f64> cubic{3.0, -5.0, 1.0, 1.0}; // (x-1)^2 (x+3)
    CHECK(evaluate(cubic, 1.0) == 0.0);
    CHECK(evaluate(cubic, 0.0) == 3.0);
    CHECK(evaluate(cubic, -3.0) == 0.0);
    const std::vector<f64> deriv = derivative_coefficients(cubic);
    CHECK((deriv == std::vector<f64>{-5.0, 2.0, 3.0}));
    CHECK(derivative_coefficients(std::span<const f64>{}).empty());
    const f64 constant[] = {7.0};
    CHECK(derivative_coefficients(constant).empty());
}

TEST_CASE(polyroots_linear_and_quadratic) {
    const std::vector<f64> linear{-6.0, 2.0};
    CHECK(roots_near(find_roots(linear, -10.0, 10.0), {3.0}, 1e-12));
    CHECK(find_roots(linear, 4.0, 10.0).empty());

    const std::vector<f64> quadratic{2.0, -3.0, 1.0}; // (x-1)(x-2)
    const auto roots = find_roots(quadratic, -5.0, 5.0);
    CHECK(roots_near(roots, {1.0, 2.0}, 1e-9));
    CHECK(residuals_small(quadratic, roots));

    const std::vector<f64> padded{2.0, -3.0, 1.0, 0.0, 0.0}; // trimmed
    CHECK(roots_near(find_roots(padded, -5.0, 5.0), {1.0, 2.0}, 1e-9));
}

TEST_CASE(polyroots_cubic_and_quartic_from_known_roots) {
    const std::vector<f64> cubic = from_roots({-1.0, 2.0, 3.0});
    const auto cubic_roots = find_roots(cubic, -10.0, 10.0);
    CHECK(roots_near(cubic_roots, {-1.0, 2.0, 3.0}, 1e-8));
    CHECK(residuals_small(cubic, cubic_roots));

    const std::vector<f64> quartic = from_roots({-2.0, -0.5, 1.0, 4.0});
    const auto quartic_roots = find_roots(quartic, -10.0, 10.0);
    CHECK(roots_near(quartic_roots, {-2.0, -0.5, 1.0, 4.0}, 1e-7));
    CHECK(residuals_small(quartic, quartic_roots));
}

TEST_CASE(polyroots_open_interval_excludes_endpoints) {
    const std::vector<f64> poly = from_roots({0.0, 5.0}); // x(x-5)
    CHECK(find_roots(poly, 0.0, 5.0).empty()); // both roots are endpoints
    CHECK(roots_near(find_roots(poly, -1.0, 6.0), {0.0, 5.0}, 1e-9));
    // Shrinking the window excludes the root at 5 only.
    CHECK(roots_near(find_roots(poly, -1.0, 5.0), {0.0}, 1e-9));
}

TEST_CASE(polyroots_no_real_roots) {
    const std::vector<f64> circle{1.0, 0.0, 1.0}; // x^2 + 1
    CHECK(find_roots(circle, -10.0, 10.0).empty());
    const std::vector<f64> quartic{1.0, 0.0, 2.0, 0.0, 1.0}; // x^4+2x^2+1
    CHECK(find_roots(quartic, -10.0, 10.0).empty());
}

TEST_CASE(polyroots_double_root_grazes_once) {
    const std::vector<f64> cubic = from_roots({-3.0, 1.0, 1.0});
    const auto roots = find_roots(cubic, -10.0, 10.0);
    CHECK(roots.size() == 2u); // double root reported once
    CHECK(roots_near(roots, {-3.0, 1.0}, 1e-8));
}

TEST_CASE(polyroots_near_root_tolerance_graze) {
    // (x-1)^2 + 1e-9: no crossing, minimum 1e-9 at x=1.
    const std::vector<f64> lifted{1.0 + 1e-9, -2.0, 1.0};
    const auto found = find_roots(lifted, -10.0, 10.0, 1e-12, 50, 1e-6);
    CHECK(roots_near(found, {1.0}, 1e-9));
    // With a near tolerance below the lift, nothing is reported.
    const auto strict = find_roots(lifted, -10.0, 10.0, 1e-12, 50, 1e-12);
    CHECK(strict.empty());
}

TEST_CASE(polyroots_invalid_inputs_yield_empty) {
    CHECK(find_roots({}, -1.0, 1.0).empty());
    const f64 single[] = {5.0};
    CHECK(find_roots(single, -1.0, 1.0).empty());
    const f64 zeros[] = {0.0, 0.0, 0.0};
    CHECK(find_roots(zeros, -1.0, 1.0).empty());
    const std::vector<f64> quadratic{2.0, -3.0, 1.0};
    CHECK(find_roots(quadratic, 5.0, -5.0).empty()); // inverted range
    CHECK(find_roots(quadratic, 2.0, 2.0).empty());  // empty range
    const f64 nan_coeffs[] = {std::numeric_limits<f64>::quiet_NaN(), 1.0, 1.0};
    CHECK(find_roots(nan_coeffs, -5.0, 5.0).empty());
}

TEST_CASE(polyroots_higher_degree_roundtrip) {
    const std::vector<f64> quintic = from_roots({-4.0, -1.5, 0.25, 2.0, 5.0});
    const auto roots = find_roots(quintic, -10.0, 10.0);
    CHECK(roots_near(roots, {-4.0, -1.5, 0.25, 2.0, 5.0}, 1e-6));
    CHECK(residuals_small(quintic, roots));

    // Only the roots inside the window are reported.
    const auto windowed = find_roots(quintic, -2.0, 3.0);
    CHECK(roots_near(windowed, {-1.5, 0.25, 2.0}, 1e-6));
}

} // namespace test_polyroots

// ==== interpcurve (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_interpcurve {


namespace {

using namespace whale;
using namespace whale::interpcurve;

bool near(f64 a, f64 b, f64 tol = 1e-9) { return std::abs(a - b) <= tol; }

CurvePoint point(f64 in, f64 out, InterpMode mode = InterpMode::Linear,
                 f64 arrive = 0.0, f64 leave = 0.0) {
    return CurvePoint{in, out, arrive, leave, mode};
}

} // namespace

TEST_CASE(interpcurve_empty_and_single) {
    const Curve empty;
    CHECK(empty.eval(3.0) == 0.0);
    CHECK(empty.eval(3.0, -7.0) == -7.0);
    CHECK(empty.eval_derivative(3.0, -7.0) == -7.0);
    CHECK(empty.eval_second_derivative(3.0, -7.0) == -7.0);
    CHECK(!empty.get_key_interval().has_value());
    CHECK(empty.point_index_for_input(0.0) == -2);

    Curve single;
    single.add_point(2.0, 5.0);
    CHECK(single.eval(-100.0) == 5.0);
    CHECK(single.eval(100.0) == 5.0);
}

TEST_CASE(interpcurve_add_point_sorted_insertion) {
    Curve curve;
    CHECK(curve.add_point(2.0, 20.0) == 0);
    CHECK(curve.add_point(0.0, 0.0) == 0);
    CHECK(curve.add_point(1.0, 10.0) == 1);
    // Duplicate key lands before the existing equal key.
    CHECK(curve.add_point(1.0, 11.0) == 1);
    CHECK(curve.size() == 4u);
    CHECK(curve.points()[1].out == 11.0);
    CHECK(curve.points()[2].out == 10.0);
    CHECK(curve.eval(0.5) == 5.5); // linear between (0,0) and first (1,11)
}

TEST_CASE(interpcurve_linear_eval_and_derivative) {
    Curve curve;
    curve.add_point(0.0, 0.0);
    curve.add_point(2.0, 10.0);
    CHECK(curve.eval(1.0) == 5.0);
    CHECK(curve.eval(-5.0) == 0.0);  // clamp before first
    CHECK(curve.eval(99.0) == 10.0); // clamp after last
    CHECK(curve.eval_derivative(1.0) == 5.0);
    CHECK(curve.eval_second_derivative(1.0) == 0.0);
    CHECK(near(curve.eval(0.5), 2.5));
}

TEST_CASE(interpcurve_constant_segment_holds_left_value) {
    Curve curve;
    curve.add_point(point(0.0, 3.0, InterpMode::Constant));
    curve.add_point(point(1.0, 7.0, InterpMode::Constant));
    CHECK(curve.eval(0.0) == 3.0);
    CHECK(curve.eval(0.999) == 3.0);
    CHECK(curve.eval(1.0) == 7.0);
    CHECK(curve.eval_derivative(0.5) == 0.0);
    CHECK(curve.eval_second_derivative(0.5) == 0.0);
}

TEST_CASE(interpcurve_cubic_smoothstep_values) {
    Curve curve;
    curve.add_point(point(0.0, 0.0, InterpMode::CurveUser, 0.0, 0.0));
    curve.add_point(point(1.0, 1.0, InterpMode::CurveUser, 0.0, 0.0));
    // Hermite with zero tangents is the smoothstep 3a^2 - 2a^3.
    CHECK(near(curve.eval(0.5), 0.5, 1e-12));
    CHECK(near(curve.eval(0.25), 0.15625, 1e-12));
    CHECK(near(curve.eval_derivative(0.5), 1.5, 1e-12));
    CHECK(near(curve.eval_derivative(0.0), 0.0, 1e-12));
    CHECK(near(curve.eval_second_derivative(0.5), 0.0, 1e-12));
    CHECK(near(curve.eval_second_derivative(0.0), 6.0, 1e-12));
    // Endpoint derivative rules.
    CHECK(curve.eval_derivative(-1.0) == 0.0); // first leave tangent
    CHECK(curve.eval_derivative(2.0) == 0.0);  // last arrive tangent
}

TEST_CASE(interpcurve_move_point_preserves_data) {
    Curve curve;
    curve.add_point(point(0.0, 0.0, InterpMode::CurveUser, 1.0, 2.0));
    curve.add_point(point(5.0, 5.0));
    curve.add_point(point(10.0, 10.0));
    const int new_index = curve.move_point(2, 3.0);
    CHECK(new_index == 1);
    CHECK(curve.points()[1].in == 3.0);
    CHECK(curve.points()[1].out == 10.0);
    // Out-of-range index is returned unchanged.
    CHECK(curve.move_point(99, 0.0) == 99);
    CHECK(curve.size() == 3u);

    const int moved = curve.move_point(0, 20.0);
    CHECK(moved == 2);
    CHECK(curve.points()[2].mode == InterpMode::CurveUser);
    CHECK(curve.points()[2].arrive_tangent == 1.0);
    CHECK(curve.points()[2].leave_tangent == 2.0);
}

TEST_CASE(interpcurve_looped_eval) {
    Curve curve;
    curve.add_point(point(0.0, 0.0, InterpMode::Linear));
    curve.add_point(point(1.0, 10.0, InterpMode::Linear));
    curve.set_loop_key(2.0);
    CHECK(curve.is_looped());
    CHECK(curve.loop_key_offset() == 1.0);
    // Wrap segment from last (in=1,out=10) back to first (0,0):
    // at 1.5 we are halfway back down.
    CHECK(near(curve.eval(1.5), 5.0));
    CHECK(curve.eval(2.0) == 0.0); // at loop end: first point value
    CHECK(curve.eval(3.0) == 0.0); // engine does not wrap twice
    curve.clear_loop_key();
    CHECK(!curve.is_looped());
    CHECK(curve.eval(3.0) == 10.0);

    // Loop key not past the last key turns looping off.
    curve.set_loop_key(0.5);
    CHECK(!curve.is_looped());

    Curve empty;
    empty.set_loop_key(5.0);
    CHECK(!empty.is_looped());
}

TEST_CASE(interpcurve_auto_set_tangents_stationary) {
    Curve curve;
    curve.add_point(point(0.0, 0.0, InterpMode::CurveAuto));
    curve.add_point(point(1.0, 1.0, InterpMode::CurveAuto));
    curve.add_point(point(2.0, 1.0, InterpMode::CurveAuto));
    curve.auto_set_tangents(0.0, true);
    CHECK(curve.points()[0].arrive_tangent == 0.0);
    CHECK(curve.points()[0].leave_tangent == 0.0);
    // Middle: ((1-0) + (1-1)) / (2-0) = 0.5
    CHECK(near(curve.points()[1].arrive_tangent, 0.5, 1e-12));
    CHECK(curve.points()[1].arrive_tangent == curve.points()[1].leave_tangent);
    CHECK(curve.points()[2].leave_tangent == 0.0);
}

TEST_CASE(interpcurve_auto_set_tangents_tension_and_nonstationary) {
    Curve curve;
    curve.add_point(point(0.0, 0.0, InterpMode::CurveAuto));
    curve.add_point(point(1.0, 2.0, InterpMode::CurveAuto));
    curve.add_point(point(3.0, 3.0, InterpMode::CurveAuto));
    curve.auto_set_tangents(0.5, false);
    // Middle tangent: (1-0.5) * ((2-0)+(3-2)) / (3-0) = 0.5.
    CHECK(near(curve.points()[1].leave_tangent, 0.5, 1e-12));
    // First point (non-stationary): prev is itself.
    CHECK(near(curve.points()[0].leave_tangent, 0.5 * (0.0 + 2.0) / 1.0, 1e-12));
}

TEST_CASE(interpcurve_auto_clamped_crest_zeroes_tangent) {
    Curve curve;
    curve.add_point(point(0.0, 0.0, InterpMode::CurveAutoClamped));
    curve.add_point(point(1.0, 2.0, InterpMode::CurveAutoClamped));
    curve.add_point(point(2.0, 0.0, InterpMode::CurveAutoClamped));
    curve.auto_set_tangents(0.0, false);
    // Middle is a crest (rises then falls): clamped tangent 0.
    CHECK(curve.points()[1].leave_tangent == 0.0);
}

TEST_CASE(interpcurve_calc_bounds_includes_extrema) {
    Curve curve;
    // Negative arrive tangent at the end overshoots above 1
    // (cubic peaks at 1.28 near alpha=0.8).
    curve.add_point(point(0.0, 0.0, InterpMode::CurveUser, 0.0, 0.0));
    curve.add_point(point(1.0, 1.0, InterpMode::CurveUser, -3.0, 0.0));
    f64 lo = 0.0;
    f64 hi = 0.0;
    curve.calc_bounds(lo, hi);
    CHECK(lo <= 0.0);
    CHECK(hi > 1.0); // leave tangent 3 overshoots past the end value
    // Sampled values stay within the reported bounds.
    for (int i = 0; i <= 100; ++i) {
        const f64 value = curve.eval(static_cast<f64>(i) / 100.0);
        CHECK(value >= lo - 1e-12 && value <= hi + 1e-12);
    }

    const Curve empty;
    f64 elo = 5.0;
    f64 ehi = 6.0;
    empty.calc_bounds(elo, ehi, -2.0);
    CHECK(elo == -2.0 && ehi == -2.0);
}

TEST_CASE(interpcurve_find_nearest_scalar) {
    Curve line;
    line.add_point(point(0.0, 0.0, InterpMode::Linear));
    line.add_point(point(2.0, 2.0, InterpMode::Linear));
    const Curve::NearestResult on_line = line.find_nearest(0.3);
    CHECK(near(on_line.key, 0.3, 1e-9));
    CHECK(on_line.distance_sq < 1e-18);
    CHECK(on_line.segment == 0);

    Curve smooth;
    smooth.add_point(point(0.0, 0.0, InterpMode::CurveUser, 0.0, 0.0));
    smooth.add_point(point(1.0, 1.0, InterpMode::CurveUser, 0.0, 0.0));
    const Curve::NearestResult mid = smooth.find_nearest(0.5);
    CHECK(near(mid.key, 0.5, 1e-6));
    CHECK(mid.distance_sq < 1e-12);

    const auto [seg_key, seg_dist] = smooth.find_nearest_on_segment(0.25, 0);
    CHECK(near(smooth.eval(seg_key), 0.25, 1e-6));
    CHECK(seg_dist < 1e-12);

    const Curve empty;
    const Curve::NearestResult none = empty.find_nearest(1.0);
    CHECK(none.key == 0.0);
    CHECK(std::isinf(none.distance_sq));
}

TEST_CASE(interpcurve_key_interval_and_reset) {
    Curve curve;
    CHECK(!curve.get_key_interval().has_value());
    curve.add_point(2.0, 0.0);
    curve.add_point(5.0, 0.0);
    const auto interval = curve.get_key_interval();
    REQUIRE(interval.has_value());
    CHECK(interval->first == 2.0);
    CHECK(interval->second == 5.0);
    curve.reset();
    CHECK(curve.empty());
    CHECK(!curve.get_key_interval().has_value());
}

} // namespace test_interpcurve

// ==== statfloat (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_statfloat {


namespace {

using namespace whale;
using namespace whale::statfloat;

bool near(f64 a, f64 b, f64 tol = 1e-9) { return std::abs(a - b) <= tol; }

} // namespace

TEST_CASE(statfloat_empty_defaults) {
    const StatisticalFloat stats;
    CHECK(stats.empty());
    CHECK(stats.get_count() == 0);
    CHECK(stats.get_min_value() == 0.0); // engine parity: T{} on empty
    CHECK(stats.get_max_value() == 0.0);
    CHECK(stats.get_avg_value() == 0.0);
    CHECK(stats.variance() == 0.0);
    CHECK(stats.sample_variance() == 0.0);
    CHECK(stats.stddev() == 0.0);
}

TEST_CASE(statfloat_min_max_avg_count) {
    StatisticalFloat stats;
    stats.add_sample(4.0);
    CHECK(stats.get_min_value() == 4.0);
    CHECK(stats.get_max_value() == 4.0);
    CHECK(stats.get_avg_value() == 4.0);

    stats.add_sample(-2.0);
    stats.add_sample(10.0);
    stats.add_sample(6.0);
    CHECK(stats.get_count() == 4);
    CHECK(stats.get_min_value() == -2.0);
    CHECK(stats.get_max_value() == 10.0);
    CHECK(stats.get_avg_value() == 4.5);
    CHECK(!stats.empty());
}

TEST_CASE(statfloat_variance_known_dataset) {
    StatisticalFloat stats;
    // Classic Welford example set: mean 5, population variance 4.
    for (const f64 value : {2.0, 4.0, 4.0, 4.0, 5.0, 5.0, 7.0, 9.0}) {
        stats.add_sample(value);
    }
    CHECK(near(stats.get_avg_value(), 5.0));
    CHECK(near(stats.variance(), 4.0, 1e-12));
    CHECK(near(stats.sample_variance(), 32.0 / 7.0, 1e-12));
    CHECK(near(stats.stddev(), 2.0, 1e-12));
}

TEST_CASE(statfloat_single_sample_zero_variance) {
    StatisticalFloat stats;
    stats.add_sample(-3.25);
    CHECK(stats.variance() == 0.0);
    CHECK(stats.sample_variance() == 0.0);
    CHECK(stats.stddev() == 0.0);
}

TEST_CASE(statfloat_merge_matches_whole) {
    StatisticalFloat left;
    StatisticalFloat right;
    StatisticalFloat whole;
    const f64 values[] = {1.0, 7.0, -3.0, 12.0, 5.0, 5.0, 9.0, 2.0, 8.0};
    for (int i = 0; i < 9; ++i) {
        whole.add_sample(values[i]);
        if (i < 4) {
            left.add_sample(values[i]);
        } else {
            right.add_sample(values[i]);
        }
    }
    left.merge(right);
    CHECK(left.get_count() == whole.get_count());
    CHECK(left.get_min_value() == whole.get_min_value());
    CHECK(left.get_max_value() == whole.get_max_value());
    CHECK(near(left.get_avg_value(), whole.get_avg_value(), 1e-12));
    CHECK(near(left.variance(), whole.variance(), 1e-9));
    CHECK(near(left.sample_variance(), whole.sample_variance(), 1e-9));
}

TEST_CASE(statfloat_merge_empty_is_identity) {
    StatisticalFloat stats;
    stats.add_sample(3.0);
    stats.add_sample(9.0);
    const StatisticalFloat empty;
    stats.merge(empty);
    CHECK(stats.get_count() == 2);
    CHECK(stats.get_avg_value() == 6.0);

    StatisticalFloat target;
    target.merge(stats);
    CHECK(target.get_count() == 2);
    CHECK(target.get_avg_value() == 6.0);
    CHECK(near(target.variance(), stats.variance(), 1e-12));
}

TEST_CASE(statfloat_int_type_average_truncates_like_engine) {
    StatisticalValue<int> stats;
    stats.add_sample(1);
    stats.add_sample(2);
    // Engine parity: accumulator/(double)count cast back to T.
    CHECK(stats.get_avg_value() == 1);
    CHECK(stats.get_min_value() == 1);
    CHECK(stats.get_max_value() == 2);
}

TEST_CASE(statfloat_reset_clears_everything) {
    StatisticalFloat stats;
    stats.add_sample(5.0);
    stats.add_sample(15.0);
    stats.reset();
    CHECK(stats.empty());
    CHECK(stats.get_count() == 0);
    CHECK(stats.get_avg_value() == 0.0);
    CHECK(stats.variance() == 0.0);
    stats.add_sample(-1.0); // reusable: first sample re-seeds min/max
    CHECK(stats.get_min_value() == -1.0);
    CHECK(stats.get_max_value() == -1.0);
}

} // namespace test_statfloat

// ==== scalar (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_scalar {


namespace {

using namespace whale;
using namespace whale::scalar;

constexpr f64 kNaN = std::numeric_limits<f64>::quiet_NaN();
constexpr f64 kInf = std::numeric_limits<f64>::infinity();

} // namespace

TEST_CASE(scalar_mix_convex_form_and_sanitized_t) {
    CHECK_NEAR(mix(0.0, 10.0, 0.0), 0.0, 1e-12);
    CHECK_NEAR(mix(0.0, 10.0, 1.0), 10.0, 1e-12);
    CHECK_NEAR(mix(0.0, 10.0, 0.25), 2.5, 1e-12);
    CHECK_NEAR(mix(0.0, 10.0, 2.0), 20.0, 1e-12); // extrapolates
    CHECK_NEAR(mix(2.0, 4.0, kNaN), 2.0, 1e-12);  // NaN t reads as 0
    CHECK_NEAR(mix(2.0, 4.0, kInf), 4.0, 1e-12);
    CHECK_NEAR(mix(2.0, 4.0, -kInf), 2.0, 1e-12);
    CHECK_NEAR(mix_clamped(0.0, 10.0, 2.0), 10.0, 1e-12);
    CHECK_NEAR(mix_clamped(0.0, 10.0, -1.0), 0.0, 1e-12);
    // Float overload rounds through double.
    CHECK_NEAR(mix_clamped(0.0f, 10.0f, 0.5f), 5.0f, 1e-6f);
}

TEST_CASE(scalar_inverse_mix_and_remap) {
    CHECK_NEAR(inverse_mix(0.0, 10.0, 2.5), 0.25, 1e-12);
    CHECK_NEAR(inverse_mix(0.0, 10.0, 20.0), 2.0, 1e-12); // unclamped
    CHECK_NEAR(inverse_mix_clamped(0.0, 10.0, 20.0), 1.0, 1e-12);
    CHECK_NEAR(inverse_mix_clamped(0.0, 10.0, -5.0), 0.0, 1e-12);
    // Degenerate range: at-or-below reads 0, above reads 1.
    CHECK_NEAR(inverse_mix(3.0, 3.0, 3.0), 0.0, 0.0);
    CHECK_NEAR(inverse_mix(3.0, 3.0, 4.0), 1.0, 0.0);
    CHECK_NEAR(inverse_mix(3.0, 3.0, 2.0), 0.0, 0.0);
    CHECK_NEAR(inverse_mix(0.0, 10.0, kNaN), 0.0, 0.0);

    CHECK_NEAR(remap(5.0, 0.0, 10.0, 0.0, 100.0), 50.0, 1e-12);
    CHECK_NEAR(remap(20.0, 0.0, 10.0, 0.0, 100.0), 100.0, 1e-12); // clamped
    CHECK_NEAR(remap(5.0, 0.0, 10.0, 100.0, 0.0), 50.0, 1e-12);   // inverted out
    CHECK_NEAR(remap(2.0f, 0.0f, 4.0f, 0.0f, 8.0f), 4.0f, 1e-6f);
}

TEST_CASE(scalar_smoothstep_hermite_and_edges) {
    CHECK_NEAR(smoothstep01(0.0), 0.0, 0.0);
    CHECK_NEAR(smoothstep01(1.0), 1.0, 0.0);
    CHECK_NEAR(smoothstep01(0.5), 0.5, 1e-12);
    CHECK_NEAR(smoothstep01(-2.0), 0.0, 0.0); // clamped
    CHECK_NEAR(smoothstep01(3.0), 1.0, 0.0);
    CHECK_NEAR(smoothstep01(0.25), 0.15625, 1e-12); // 3t^2-2t^3

    CHECK_NEAR(smoothstep(10.0, 20.0, 5.0), 0.0, 0.0);
    CHECK_NEAR(smoothstep(10.0, 20.0, 15.0), 0.5, 1e-12);
    CHECK_NEAR(smoothstep(10.0, 20.0, 25.0), 1.0, 0.0);
    // Reversed edges descend.
    CHECK_NEAR(smoothstep(20.0, 10.0, 15.0), 0.5, 1e-12);
    CHECK_NEAR(smoothstep(20.0, 10.0, 25.0), 0.0, 0.0);
    CHECK_NEAR(smoothstep(20.0, 10.0, 5.0), 1.0, 0.0);
    // Equal edges act as a step at the edge.
    CHECK_NEAR(smoothstep(5.0, 5.0, 5.0), 1.0, 0.0);
    CHECK_NEAR(smoothstep(5.0, 5.0, 4.0), 0.0, 0.0);
    CHECK_NEAR(smoothstep(0.0f, 1.0f, 0.5f), 0.5f, 1e-6f);
}

TEST_CASE(scalar_wrap_inclusive_semantics) {
    CHECK_NEAR(wrap(5.0, 0.0, 10.0), 5.0, 0.0);
    CHECK_NEAR(wrap(15.0, 0.0, 10.0), 5.0, 1e-12);
    CHECK_NEAR(wrap(-5.0, 0.0, 10.0), 5.0, 1e-12);
    // Exact multiples join the end approached from.
    CHECK_NEAR(wrap(20.0, 0.0, 10.0), 10.0, 1e-12);
    CHECK_NEAR(wrap(-10.0, 0.0, 10.0), 0.0, 1e-12);
    CHECK_NEAR(wrap(10.0, 0.0, 10.0), 10.0, 0.0);
    CHECK_NEAR(wrap(25.0, 0.0, 10.0), 5.0, 1e-12);
    // Zero-size range returns its only value; inverted bounds swap.
    CHECK_NEAR(wrap(100.0, 3.0, 3.0), 3.0, 0.0);
    CHECK_NEAR(wrap(15.0, 10.0, 0.0), 5.0, 1e-12);
    CHECK_NEAR(wrap(kNaN, 2.0, 9.0), 2.0, 0.0);

    CHECK_NEAR(wrap_degrees(270.0), -90.0, 1e-12);
    CHECK_NEAR(wrap_degrees(-270.0), 90.0, 1e-12);
    CHECK_NEAR(wrap_degrees(180.0), 180.0, 0.0);
    CHECK_NEAR(wrap_degrees(540.0), 180.0, 1e-9);
    CHECK_NEAR(wrap_degrees(370.0f), 10.0f, 1e-4f);
}

TEST_CASE(scalar_delta_angles_smallest_signed) {
    CHECK_NEAR(delta_degrees(350.0, 10.0), 20.0, 1e-12);
    CHECK_NEAR(delta_degrees(10.0, 350.0), -20.0, 1e-12);
    CHECK_NEAR(delta_degrees(0.0, 180.0), 180.0, 0.0);
    CHECK_NEAR(delta_degrees(45.0, 45.0), 0.0, 0.0);
    CHECK_NEAR(delta_degrees(0.0f, 270.0f), -90.0f, 1e-4f);

    const f64 pi = 3.14159265358979323846;
    CHECK_NEAR(delta_radians(0.0, 0.5 * pi), 0.5 * pi, 1e-12);
    CHECK_NEAR(delta_radians(0.0, 1.5 * pi), -0.5 * pi, 1e-9);
    CHECK_NEAR(wrap_radians(2.0 * pi), 0.0, 1e-9);
    CHECK_NEAR(wrap_radians(-0.25 * pi), -0.25 * pi, 1e-12);
}

TEST_CASE(scalar_positive_modulo_sign_step) {
    CHECK_NEAR(positive_modulo(7.5, 2.0), 1.5, 1e-12);
    CHECK_NEAR(positive_modulo(-7.5, 2.0), 0.5, 1e-12);
    CHECK_NEAR(positive_modulo(8.0, 2.0), 0.0, 1e-12);
    CHECK_NEAR(positive_modulo(7.5, -2.0), 1.5, 1e-12); // base taken absolute
    CHECK_NEAR(positive_modulo(7.5, 0.0), 0.0, 0.0);
    CHECK_NEAR(positive_modulo(kNaN, 2.0), 0.0, 0.0);

    CHECK(sign(3.5) == 1);
    CHECK(sign(-0.25) == -1);
    CHECK(sign(0.0) == 0);
    CHECK(sign(kNaN) == 0);
    CHECK(sign(kInf) == 1);

    CHECK_NEAR(step(0.5, 0.5), 1.0, 0.0);
    CHECK_NEAR(step(0.5, 0.49), 0.0, 0.0);
    CHECK_NEAR(step(0.5, 0.51), 1.0, 0.0);
}

} // namespace test_scalar

// ==== meridian (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_meridian {


namespace {

using namespace whale;
using whale::meridian::kPi;
using whale::meridian::kTwoPi;

} // namespace

using namespace whale::meridian;

TEST_CASE(meridian_unit_conversion) {
    CHECK_NEAR(degrees_to_radians(180.0), kPi, 1e-12);
    CHECK_NEAR(degrees_to_radians(90.0), kPi / 2.0, 1e-12);
    CHECK_NEAR(radians_to_degrees(kPi), 180.0, 1e-12);
    CHECK_NEAR(radians_to_degrees(degrees_to_radians(-237.5)), -237.5, 1e-9);
}

TEST_CASE(meridian_full_turn_wrap_radians) {
    CHECK_NEAR(to_full_turn_radians(0.0), 0.0, 1e-12);
    CHECK_NEAR(to_full_turn_radians(kTwoPi), 0.0, 1e-12);
    CHECK_NEAR(to_full_turn_radians(-kTwoPi / 4.0), 3.0 * kPi / 2.0, 1e-12);
    CHECK_NEAR(to_full_turn_radians(7.0 * kPi), kPi, 1e-12);
    CHECK_NEAR(to_full_turn_radians(-3.0 * kPi), kPi, 1e-12);
    // Large angles stay in range.
    const f64 wrapped = to_full_turn_radians(1.0e6);
    CHECK(wrapped >= 0.0 && wrapped < kTwoPi);
    CHECK(std::isnan(to_full_turn_radians(std::numeric_limits<f64>::infinity())));
}

TEST_CASE(meridian_half_turn_wrap_radians) {
    CHECK_NEAR(to_half_turn_radians(kPi), kPi, 1e-12);
    CHECK_NEAR(to_half_turn_radians(-kPi), kPi, 1e-12);
    CHECK_NEAR(to_half_turn_radians(3.0 * kPi), kPi, 1e-12);
    CHECK_NEAR(to_half_turn_radians(3.0 * kPi / 2.0), -kPi / 2.0, 1e-12);
    CHECK_NEAR(to_half_turn_radians(-3.0 * kPi / 2.0), kPi / 2.0, 1e-12);
    const f64 wrapped = to_half_turn_radians(-1.0e6);
    CHECK(wrapped > -kPi && wrapped <= kPi);
}

TEST_CASE(meridian_degree_wraps) {
    CHECK_NEAR(to_full_turn_degrees(360.0), 0.0, 1e-12);
    CHECK_NEAR(to_full_turn_degrees(-90.0), 270.0, 1e-12);
    CHECK_NEAR(to_full_turn_degrees(725.0), 5.0, 1e-12);
    CHECK_NEAR(to_half_turn_degrees(180.0), 180.0, 1e-12);
    CHECK_NEAR(to_half_turn_degrees(-180.0), 180.0, 1e-12);
    CHECK_NEAR(to_half_turn_degrees(270.0), -90.0, 1e-12);
    CHECK_NEAR(to_half_turn_degrees(-270.0), 90.0, 1e-12);
    CHECK_NEAR(to_half_turn_degrees(540.0), 180.0, 1e-12);
}

TEST_CASE(meridian_smallest_difference_takes_the_short_way) {
    CHECK_NEAR(smallest_difference_degrees(350.0, 10.0), 20.0, 1e-12);
    CHECK_NEAR(smallest_difference_degrees(10.0, 350.0), -20.0, 1e-12);
    CHECK_NEAR(smallest_difference_degrees(0.0, 180.0), 180.0, 1e-12);
    CHECK_NEAR(smallest_difference_degrees(45.0, 45.0), 0.0, 1e-12);
    CHECK_NEAR(smallest_difference_radians(0.0, kPi / 2.0), kPi / 2.0, 1e-12);
    CHECK_NEAR(smallest_difference_radians(kPi * 0.9, -kPi * 0.9), kPi * 0.2, 1e-12);
    // Antisymmetric.
    CHECK_NEAR(smallest_difference_degrees(123.0, 456.0), -smallest_difference_degrees(456.0, 123.0),
               1e-12);
}

TEST_CASE(meridian_lerp_shortest_crosses_the_seam) {
    CHECK_NEAR(lerp_shortest_degrees(350.0, 10.0, 0.5), 0.0, 1e-12);
    CHECK_NEAR(lerp_shortest_degrees(350.0, 10.0, 0.25), -5.0, 1e-12);
    CHECK_NEAR(lerp_shortest_degrees(10.0, 350.0, 0.25), 5.0, 1e-12);
    CHECK_NEAR(lerp_shortest_degrees(10.0, 350.0, 1.0), -10.0, 1e-12);
    CHECK_NEAR(lerp_shortest_radians(-kPi * 0.9, kPi * 0.9, 0.5), kPi, 1e-12);
    // Ends and clamping.
    CHECK_NEAR(lerp_shortest_degrees(30.0, 80.0, 0.0), 30.0, 1e-12);
    CHECK_NEAR(lerp_shortest_degrees(30.0, 80.0, 1.0), 80.0, 1e-12);
    CHECK_NEAR(lerp_shortest_degrees(30.0, 80.0, -4.0), 30.0, 1e-12);
    CHECK_NEAR(lerp_shortest_degrees(30.0, 80.0, 9.0), 80.0, 1e-12);
    CHECK(std::isnan(lerp_shortest_degrees(std::numeric_limits<f64>::quiet_NaN(), 0.0, 0.5)));
}

TEST_CASE(meridian_nearly_equal_on_the_circle) {
    CHECK(nearly_equal_degrees(359.9, 0.1, 0.5));
    CHECK(nearly_equal_degrees(0.0, 360.0, 0.0));
    CHECK(!nearly_equal_degrees(0.0, 10.0, 5.0));
    CHECK(nearly_equal_radians(kPi - 0.01, -kPi + 0.01, 0.05));
    CHECK(!nearly_equal_radians(0.0, 0.1, -1.0));
    CHECK(!nearly_equal_degrees(std::numeric_limits<f64>::quiet_NaN(), 0.0, 1.0));
    CHECK(!nearly_equal_degrees(0.0, 0.0, std::numeric_limits<f64>::infinity()));
}

} // namespace test_meridian

// ==== numlimits (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_numlimits {


namespace {

using namespace whale;
using namespace whale::numlimits;

// Compile-time contract: cv-qualifiers are transparent and the
// constants match std::numeric_limits exactly.
static_assert(NumLimits<const int>::max() == std::numeric_limits<int>::max());
static_assert(NumLimits<volatile double>::lowest() == std::numeric_limits<double>::lowest());
static_assert(NumLimits<const volatile unsigned>::min() == 0u);
static_assert(limit_max<i32> == std::numeric_limits<i32>::max());
static_assert(limit_epsilon<f64> == std::numeric_limits<f64>::epsilon());
static_assert(NumLimits<bool>::max());
static_assert(!NumLimits<bool>::min());

} // namespace

TEST_CASE(numlimits_integer_bounds) {
    CHECK(NumLimits<u8>::min() == 0);
    CHECK(NumLimits<u8>::max() == 255);
    CHECK(NumLimits<u16>::max() == 65535);
    CHECK(NumLimits<u32>::max() == 4294967295u);
    CHECK(NumLimits<u64>::max() == std::numeric_limits<u64>::max());
    CHECK(NumLimits<i8>::min() == -128);
    CHECK(NumLimits<i8>::max() == 127);
    CHECK(NumLimits<i16>::lowest() == -32768);
    CHECK(NumLimits<i32>::min() == std::numeric_limits<i32>::min());
    CHECK(NumLimits<i64>::max() == std::numeric_limits<i64>::max());
    // For integers lowest equals min.
    CHECK(NumLimits<i32>::lowest() == NumLimits<i32>::min());
    CHECK(NumLimits<u32>::lowest() == NumLimits<u32>::min());

    CHECK(limit_min<i32> == std::numeric_limits<i32>::min());
    CHECK(limit_max<u16> == 65535);
    CHECK(NumLimits<i32>::is_signed);
    CHECK(!NumLimits<u32>::is_signed);
    CHECK(NumLimits<u32>::is_integer);
    CHECK(NumLimits<u32>::is_exact);
    CHECK(NumLimits<i32>::digits() == 31);
    CHECK(NumLimits<u8>::digits10() == 2);
}

TEST_CASE(numlimits_float_bounds) {
    CHECK(NumLimits<f32>::max() == std::numeric_limits<f32>::max());
    CHECK(NumLimits<f32>::lowest() == -std::numeric_limits<f32>::max());
    CHECK(NumLimits<f64>::lowest() == -std::numeric_limits<f64>::max());
    // Float min() is the smallest positive normal, not the lowest.
    CHECK(NumLimits<f32>::min() > 0.0f);
    CHECK(NumLimits<f32>::min() == std::numeric_limits<f32>::min());
    CHECK(NumLimits<f64>::min() == std::numeric_limits<f64>::min());
    CHECK(limit_smallest_positive<f32> == std::numeric_limits<f32>::min());
    CHECK(limit_smallest_positive<f64> == std::numeric_limits<f64>::min());
    CHECK(NumLimits<f32>::epsilon() == std::numeric_limits<f32>::epsilon());
    CHECK(NumLimits<f64>::digits() == 53);
    CHECK(!NumLimits<f32>::is_exact);
    CHECK(NumLimits<f32>::is_signed);
    CHECK(!NumLimits<f32>::is_integer);
}

TEST_CASE(numlimits_smallest_positive_and_finite) {
    CHECK(NumLimits<i32>::smallest_positive() == 1);
    CHECK(NumLimits<u64>::smallest_positive() == 1u);
    CHECK(NumLimits<i8>::smallest_positive() == 1);
    CHECK(NumLimits<bool>::smallest_positive());
    CHECK(limit_smallest_positive<i16> == 1);

    CHECK(is_finite_value(0.0f));
    CHECK(is_finite_value(-1.5));
    CHECK(is_finite_value(42));
    CHECK(is_finite_value(std::numeric_limits<i64>::max()));
    CHECK(!is_finite_value(std::numeric_limits<f32>::infinity()));
    CHECK(!is_finite_value(-std::numeric_limits<f64>::infinity()));
    CHECK(!is_finite_value(std::numeric_limits<f64>::quiet_NaN()));
}

} // namespace test_numlimits

// ==== enumrange (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_enumrange {

enum class Counted { First, Second, Third, Count };

enum class Windowed {
    Invalid,
    First,
    Second,
    Third,
    Count
};

enum class Primes {
    Two = 2,
    Three = 3,
    Five = 5,
    Seven = 7,
    Eleven = 11
};

} // namespace test_enumrange

// Range macros reopen whale::enumrange::detail, so (like the engine
// macros they follow) they are invoked at namespace scope.
WHALE_ENUM_RANGE_BY_COUNT(test_enumrange::Counted, test_enumrange::Counted::Count)
WHALE_ENUM_RANGE_BY_FIRST_AND_LAST(test_enumrange::Windowed, test_enumrange::Windowed::First,
                                   test_enumrange::Windowed::Third)
WHALE_ENUM_RANGE_BY_VALUES(test_enumrange::Primes, test_enumrange::Primes::Two,
                           test_enumrange::Primes::Three, test_enumrange::Primes::Five,
                           test_enumrange::Primes::Seven, test_enumrange::Primes::Eleven)

namespace test_enumrange {

enum class Perm : unsigned { None = 0, Read = 1, Write = 2, Exec = 4, All = 7 };

namespace {

using namespace whale::enumrange;

template <typename E>
std::vector<int> to_ints(const E& values_of) {
    std::vector<int> out;
    for (auto value : values_of) {
        out.push_back(static_cast<int>(value));
    }
    return out;
}

bool ints_eq(const std::vector<int>& actual, const std::vector<int>& expected) {
    return actual == expected;
}

} // namespace

TEST_CASE(enumrange_by_count) {
    const std::vector<int> values = to_ints(EnumRange<Counted>{});
    CHECK(ints_eq(values, std::vector<int>{0, 1, 2}));
    CHECK(EnumRange<Counted>{}.size() == 3);
}

TEST_CASE(enumrange_by_first_and_last) {
    const std::vector<int> values = to_ints(EnumRange<Windowed>{});
    CHECK(ints_eq(values, std::vector<int>{1, 2, 3}));
    CHECK(EnumRange<Windowed>{}.size() == 3);
}

TEST_CASE(enumrange_subrange_clamped) {
    const std::vector<int> window =
        to_ints(EnumRange<Windowed>{Windowed::Second, Windowed::Third});
    CHECK(ints_eq(window, std::vector<int>{2, 3}));
    // Asking past the declared ends clamps instead of overrunning.
    const std::vector<int> wide =
        to_ints(EnumRange<Windowed>{Windowed::Invalid, Windowed::Count});
    CHECK(ints_eq(wide, std::vector<int>{1, 2, 3}));
    // Reversed sub-range is empty.
    CHECK((EnumRange<Windowed>{Windowed::Third, Windowed::First}.size() == 0));
}

TEST_CASE(enumrange_by_explicit_values) {
    const std::vector<int> values = to_ints(EnumRange<Primes>{});
    CHECK(ints_eq(values, std::vector<int>{2, 3, 5, 7, 11}));
    CHECK(EnumRange<Primes>{}.size() == 5);
}

TEST_CASE(enumrange_flags_iteration) {
    const Perm all = static_cast<Perm>(1u | 2u | 4u);
    const std::vector<int> values = to_ints(flags_range(all));
    CHECK(ints_eq(values, std::vector<int>{1, 2, 4}));

    const std::vector<int> exec_only = to_ints(flags_range(Perm::Exec));
    CHECK(ints_eq(exec_only, std::vector<int>{4}));

    // Empty flags iterate zero times.
    int iterations = 0;
    for (auto flag : flags_range(Perm::None)) {
        (void)flag;
        ++iterations;
    }
    CHECK(iterations == 0);

    // Sparse combination keeps ascending order.
    const Perm sparse = static_cast<Perm>(0b1010u);
    const std::vector<int> sparse_values = to_ints(flags_range(sparse));
    CHECK(ints_eq(sparse_values, std::vector<int>{2, 8}));
}

} // namespace test_enumrange

// ==== enumarray (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_enumarray {


namespace {

using namespace whale;
using namespace whale::enumarray;

enum class ECategory { Cat1, Cat2, Cat3 };
enum class EEmpty {};

bool category_is(ECategory value, ECategory expected) { return value == expected; }

} // namespace

TEST_CASE(enumarray_index_by_enum) {
    EnumArray<int, ECategory, 3> counts{1, 2, 3};
    CHECK(counts[ECategory::Cat1] == 1);
    counts[ECategory::Cat1] += 5;
    counts[ECategory::Cat3] *= 5;
    CHECK(counts[ECategory::Cat1] == 6);
    CHECK(counts[ECategory::Cat2] == 2);
    CHECK(counts[ECategory::Cat3] == 15);
    CHECK(counts.size() == 3u);
    CHECK(!counts.empty());

    const EnumArray<int, ECategory, 3>& view = counts;
    CHECK(view[ECategory::Cat2] == 2);
}

TEST_CASE(enumarray_short_brace_list_default_fills_tail) {
    EnumArray<int, ECategory, 3> counts{7};
    CHECK(counts[ECategory::Cat1] == 7);
    CHECK(counts[ECategory::Cat2] == 0);
    CHECK(counts[ECategory::Cat3] == 0);

    EnumArray<int, ECategory, 3> extra{1, 2, 3, 4, 5};
    CHECK(extra[ECategory::Cat3] == 3); // surplus values are dropped
}

TEST_CASE(enumarray_checked_access) {
    EnumArray<int, ECategory, 3> counts{10, 20, 30};
    CHECK(counts.get(ECategory::Cat2) != nullptr);
    CHECK(*counts.get(ECategory::Cat2) == 20);

    const auto past_end = static_cast<ECategory>(3);
    CHECK(counts.get(past_end) == nullptr);
    const auto negative = static_cast<ECategory>(-1);
    CHECK(counts.get(negative) == nullptr);

    CHECK(counts.get_at(0) != nullptr && *counts.get_at(0) == 10);
    CHECK(counts.get_at(3) == nullptr);

    const EnumArray<int, ECategory, 3>& view = counts;
    CHECK(view.get(past_end) == nullptr);
    CHECK(category_is(EnumArray<int, ECategory, 3>::enum_at(2), ECategory::Cat3));
}

TEST_CASE(enumarray_fill_reset_and_from_array) {
    EnumArray<std::string, ECategory, 3> words{"a", "b", "c"};
    words.fill("x");
    CHECK(words[ECategory::Cat1] == "x");
    CHECK(words[ECategory::Cat3] == "x");
    words.reset();
    CHECK(words[ECategory::Cat2].empty());

    const std::array<int, 3> raw{4, 5, 6};
    const EnumArray<int, ECategory, 3> from_raw{raw};
    CHECK(from_raw[ECategory::Cat3] == 6);
    CHECK(from_raw.values() == raw);
}

TEST_CASE(enumarray_iteration_and_reverse) {
    EnumArray<int, ECategory, 3> counts{1, 2, 3};
    std::vector<int> forward;
    for (const int value : counts) {
        forward.push_back(value);
    }
    CHECK((forward == std::vector<int>{1, 2, 3}));

    std::vector<int> backward;
    for (auto it = counts.rbegin(); it != counts.rend(); ++it) {
        backward.push_back(*it);
    }
    CHECK((backward == std::vector<int>{3, 2, 1}));

    int sum = 0;
    for (int& value : counts) {
        value += 10;
        sum += value;
    }
    CHECK(sum == 11 + 12 + 13);
    CHECK(counts.data()[0] == 11);
}

TEST_CASE(enumarray_equality_hash_and_zero_size) {
    const EnumArray<int, ECategory, 3> a{1, 2, 3};
    const EnumArray<int, ECategory, 3> b{1, 2, 3};
    const EnumArray<int, ECategory, 3> c{1, 2, 4};
    CHECK(a == b);
    CHECK(!(a == c));
    CHECK(a.type_hash() == b.type_hash());
    CHECK(a.type_hash() != c.type_hash());

    EnumArray<int, EEmpty, 0> nothing;
    CHECK(nothing.empty());
    CHECK(nothing.size() == 0u);
    CHECK(nothing.get_at(0) == nullptr);
    CHECK(nothing.begin() == nothing.end());
}

} // namespace test_enumarray

// ==== flagset (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_flagset {

namespace {

using namespace whale::flagset;

enum class Perm : unsigned {
    None = 0,
    Read = 1,
    Write = 2,
    Exec = 4,
    All = 7,
};
WHALE_FLAG_OPERATORS(Perm)

enum class Signed : int {
    Neg8 = -8,
    One = 1,
    Two = 2,
    Four = 4,
};
// No operator macro for Signed: the templates below work on it via
// the unsigned bit view alone (macro operators would be unused).

// Combines two Perm values (macro provides operator|); keeps macro
// use inside ordinary expressions exercised below.

} // namespace

TEST_CASE(flagset_operator_macro) {
    Perm flags = Perm::Read;
    flags |= Perm::Write;
    CHECK(flags == static_cast<Perm>(3));
    CHECK((flags & Perm::Read) == Perm::Read);
    CHECK((flags & Perm::Exec) == Perm::None);
    CHECK((Perm::Read | Perm::Exec) == static_cast<Perm>(5));
    CHECK((flags ^ Perm::Read) == Perm::Write);
    flags &= Perm::Write;
    CHECK(flags == Perm::Write);
    flags ^= Perm::Write;
    CHECK(flags == Perm::None);
    CHECK(!Perm::None);
    CHECK(!(!Perm::Read));
    CHECK((~Perm::None) == static_cast<Perm>(~0u));
}

TEST_CASE(flagset_membership_queries) {
    const Perm rw = Perm::Read | Perm::Write;
    CHECK(has_all_flags(rw, Perm::Read));
    CHECK(has_all_flags(rw, rw));
    CHECK(has_all_flags(rw, Perm::None));
    CHECK(!has_all_flags(rw, Perm::Exec));
    CHECK(!has_all_flags(rw, Perm::All));

    CHECK(has_any_flags(rw, Perm::Write));
    CHECK(has_any_flags(rw, Perm::All));
    CHECK(!has_any_flags(rw, Perm::Exec));
    CHECK(!has_any_flags(Perm::None, Perm::All));

    CHECK(only_contains_flags(Perm::Read, Perm::Read | Perm::Write));
    CHECK(only_contains_flags(Perm::None, Perm::Exec));
    CHECK(!only_contains_flags(Perm::Read | Perm::Exec, Perm::Read | Perm::Write));

    CHECK(has_one_flag(Perm::Read));
    CHECK(has_one_flag(Perm::Exec));
    CHECK(!has_one_flag(Perm::None));
    CHECK(!has_one_flag(rw));

    CHECK(has_any_one_flag(rw, Perm::Read | Perm::Exec));
    CHECK(!has_any_one_flag(rw, Perm::Read | Perm::Write)); // both set
    CHECK(!has_any_one_flag(rw, Perm::Exec));                // none set
    CHECK(!has_any_one_flag(Perm::None, Perm::All));
}

TEST_CASE(flagset_mutators) {
    Perm flags = Perm::None;
    add_flags(flags, Perm::Read);
    CHECK(flags == Perm::Read);
    add_flags(flags, Perm::Read); // idempotent
    CHECK(flags == Perm::Read);
    add_flags(flags, Perm::All);
    CHECK(flags == Perm::All);
    remove_flags(flags, Perm::Write);
    CHECK(flags == (Perm::Read | Perm::Exec));
    remove_flags(flags, Perm::Write); // already gone: no-op
    CHECK(flags == (Perm::Read | Perm::Exec));
    toggle_flags(flags, Perm::Read);
    CHECK(flags == Perm::Exec);
    toggle_flags(flags, Perm::Exec | Perm::Write);
    CHECK(flags == Perm::Write);

    // Mutators also work untyped through from_underlying/to_underlying.
    CHECK(to_underlying(Perm::All) == 7u);
    CHECK(from_underlying<Perm>(3) == static_cast<Perm>(3));
    CHECK(equals(Perm::All, static_cast<Perm>(7)));
    CHECK(!equals(Perm::Read, Perm::Write));
}

TEST_CASE(flagset_lowest_bit_and_popcount) {
    const Perm flags = static_cast<Perm>(0b101100u);
    CHECK(lowest_set_flag(flags) == static_cast<Perm>(0b100u));
    CHECK(without_lowest_set_flag(flags) == static_cast<Perm>(0b101000u));
    CHECK(lowest_set_flag(Perm::None) == Perm::None);
    CHECK(without_lowest_set_flag(Perm::None) == Perm::None);
    CHECK(lowest_set_flag(Perm::Exec) == Perm::Exec);
    CHECK(without_lowest_set_flag(Perm::Exec) == Perm::None);

    CHECK(num_set_flags(Perm::None) == 0);
    CHECK(num_set_flags(Perm::All) == 3);
    CHECK(num_set_flags(flags) == 3);
    CHECK(num_set_flags(static_cast<Perm>(0xFFu)) == 8);
}

TEST_CASE(flagset_signed_underlying_bits) {
    // -8 is 0xFFFFFFF8 as int: lowest set bit is 8, popcount counts
    // the sign-extended ones (28 = 32 - 4 trailing zeros: bits 3..31).
    CHECK(lowest_set_flag(Signed::Neg8) == static_cast<Signed>(8));
    CHECK(num_set_flags(Signed::Neg8) == 29);
    CHECK(without_lowest_set_flag(Signed::Neg8) == static_cast<Signed>(-16));
    CHECK(has_one_flag(Signed::Four));
    CHECK(!has_one_flag(Signed::Neg8));
    CHECK(has_all_flags(static_cast<Signed>(-8 | 1), Signed::Neg8));
}

} // namespace test_flagset

// ==== frange (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_frange {


namespace {

using namespace whale;
using namespace whale::frange;

using IntRange = Range<int>;
using IntBound = RangeBound<int>;

const IntRange kHalfOpen{2, 6}; // [2, 6)

} // namespace

TEST_CASE(frange_bound_basics) {
    const IntBound open = IntBound::open();
    CHECK(open.is_open());
    CHECK(!open.is_closed());
    CHECK(IntBound::inclusive(3).is_inclusive());
    CHECK(IntBound::exclusive(3).is_exclusive());
    CHECK(IntBound::inclusive(3) == IntBound::inclusive(3));
    CHECK(IntBound::open() == IntBound::open());
    CHECK(IntBound::inclusive(3) != IntBound::exclusive(3));

    // Tie-breaking: max_lower prefers exclusive, min_lower inclusive,
    // max_upper inclusive, min_upper exclusive.
    CHECK(IntBound::max_lower(IntBound::inclusive(5), IntBound::exclusive(5)) ==
          IntBound::exclusive(5));
    CHECK(IntBound::min_lower(IntBound::exclusive(5), IntBound::inclusive(5)) ==
          IntBound::inclusive(5));
    CHECK(IntBound::max_upper(IntBound::exclusive(5), IntBound::inclusive(5)) ==
          IntBound::inclusive(5));
    CHECK(IntBound::min_upper(IntBound::inclusive(5), IntBound::exclusive(5)) ==
          IntBound::exclusive(5));
    CHECK(IntBound::flip_inclusion(IntBound::inclusive(4)) == IntBound::exclusive(4));
    CHECK(IntBound::flip_inclusion(IntBound::open()).is_open());
}

TEST_CASE(frange_contains_and_bounds) {
    CHECK(kHalfOpen.contains(2));
    CHECK(kHalfOpen.contains(5));
    CHECK(!kHalfOpen.contains(6));
    CHECK(!kHalfOpen.contains(1));
    CHECK(kHalfOpen.has_lower_bound() && kHalfOpen.has_upper_bound());
    CHECK(kHalfOpen.lower_bound_value() == 2);
    CHECK(kHalfOpen.upper_bound_value() == 6);
    CHECK(kHalfOpen.size<int>() == 4);
    CHECK(!kHalfOpen.is_empty());
    CHECK(!kHalfOpen.is_degenerate());

    CHECK(IntRange::inclusive(2, 6).contains(6));
    CHECK(!IntRange::greater_than(5).contains(5));
    CHECK(IntRange::greater_than(5).contains(6));
    CHECK(IntRange::at_least(3).contains(100));
    CHECK(IntRange::at_most(3).contains(-100));
    CHECK(!IntRange::at_most(3).contains(4));
    CHECK(IntRange::all().contains(-99999));
    CHECK(!IntRange{}.has_lower_bound()); // default is unbounded

    const IntRange point{7}; // [7, 7]
    CHECK(point.is_degenerate());
    CHECK(point.contains(7));
    CHECK(!point.contains(8));

    // Contains-range.
    CHECK(kHalfOpen.contains(IntRange::inclusive(2, 5)));
    CHECK(kHalfOpen.contains(IntRange{3, 6}));
    CHECK(!kHalfOpen.contains(IntRange::inclusive(2, 6)));
    CHECK(!kHalfOpen.contains(IntRange::empty()));
}

TEST_CASE(frange_empty_and_equality) {
    CHECK(IntRange::empty().is_empty());
    CHECK(!IntRange::empty().contains(0));
    CHECK((IntRange{3, 3}.is_empty())); // [3,3)
    CHECK(IntRange::exclusive(3, 3).is_empty());
    CHECK(IntRange::inclusive(3, 2).is_empty()); // inverted
    // All empty ranges compare equal regardless of representation.
    CHECK((IntRange::empty() == IntRange{3, 3}));
    CHECK(IntRange::exclusive(9, 9) == IntRange::empty());
    CHECK(IntRange::empty() != kHalfOpen);
    // Non-empty representations are compared literally.
    CHECK((IntRange{2, 6} != IntRange::inclusive(2, 5)));
}

TEST_CASE(frange_overlap_adjoin_contiguous) {
    const IntRange a{0, 5}; // [0,5)
    const IntRange touching{5, 9};
    const IntRange overlapping{4, 9};
    const IntRange apart{6, 9};
    CHECK(a.overlaps(overlapping));
    CHECK(!a.overlaps(touching)); // [0,5) and [5,9) share no element
    CHECK(a.adjoins(touching));
    CHECK(a.contiguous(touching));
    CHECK(!a.contiguous(apart));
    CHECK(!a.adjoins(apart));

    // Both-inclusive touch overlaps at the shared point.
    const IntRange closed_a = IntRange::inclusive(0, 5);
    const IntRange closed_b = IntRange::inclusive(5, 9);
    CHECK(closed_a.overlaps(closed_b));
    CHECK(!closed_a.adjoins(closed_b));

    // Conjoins: [0,2) + [2,4) + [4,6) — middle conjoins the outer two.
    const IntRange mid{2, 4};
    CHECK(mid.conjoins(IntRange{0, 2}, IntRange{4, 6}));
    CHECK(!mid.conjoins(IntRange{0, 3}, IntRange{4, 6})); // first overlaps mid
}

TEST_CASE(frange_hull_intersection_union) {
    const IntRange a{0, 5};
    const IntRange b{3, 9};
    CHECK((IntRange::hull(a, b) == IntRange{0, 9}));
    CHECK((IntRange::intersection(a, b) == IntRange{3, 5}));
    CHECK(IntRange::intersection(a, IntRange{7, 9}).is_empty());
    CHECK(IntRange::hull(a, IntRange::empty()) == a);
    CHECK(IntRange::intersection(a, IntRange::empty()).is_empty());

    const std::vector<IntRange> many{{0, 3}, {2, 8}, {5, 6}};
    CHECK((IntRange::hull(std::span<const IntRange>{many}) == IntRange{0, 8}));
    CHECK(IntRange::intersection(std::span<const IntRange>{many}).is_empty()); // [5,3) void
    CHECK(IntRange::hull(std::span<const IntRange>{}).is_empty());

    const auto merged = IntRange::union_ranges(a, IntRange{5, 9});
    REQUIRE(merged.size() == 1u);
    CHECK((merged[0] == IntRange{0, 9}));
    const auto disjoint = IntRange::union_ranges(a, IntRange{7, 9});
    REQUIRE(disjoint.size() == 2u);
    CHECK(disjoint[0] == a);
    CHECK(IntRange::union_ranges(IntRange::empty(), IntRange::empty()).empty());
}

TEST_CASE(frange_difference_and_split) {
    const IntRange base{0, 10};
    const auto diff = IntRange::difference(base, IntRange{3, 5});
    REQUIRE(diff.size() == 2u);
    CHECK((diff[0] == IntRange{0, 3}));
    CHECK((diff[1] == IntRange{5, 10}));

    const auto no_overlap = IntRange::difference(base, IntRange{20, 30});
    REQUIRE(no_overlap.size() == 1u);
    CHECK(no_overlap[0] == base);
    CHECK(IntRange::difference(base, IntRange::all()).empty());

    const auto pieces = base.split(4);
    REQUIRE(pieces.size() == 2u);
    CHECK((pieces[0] == IntRange{0, 4}));
    CHECK((pieces[1] == IntRange{4, 10}));
    const auto unsplit = base.split(50);
    REQUIRE(unsplit.size() == 1u);
    CHECK(unsplit[0] == base);
}

TEST_CASE(frange_mutators_and_open_bounds) {
    IntRange range{1, 10};
    range.set_lower_bound(IntBound::inclusive(3));
    CHECK(range.lower_bound_value() == 3);
    range.set_upper_bound_value(8);
    CHECK(range.upper_bound_value() == 8);
    CHECK(range.size<int>() == 5);
    range.set_lower_bound(IntBound::open());
    CHECK(!range.has_lower_bound());
    CHECK(range.contains(-1000));
    CHECK(range.size<int>() == 0); // open bound: size reports 0
}

} // namespace test_frange

// ==== rangeset (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_rangeset {


namespace {

using namespace whale;
using namespace whale::frange;
using namespace whale::rangeset;

using IntRange = Range<int>;
using IntSet = RangeSet<int>;
using Bound = RangeBound<int>;

bool pieces_eq(const IntSet& set, std::initializer_list<IntRange> expected) {
    return set.ranges() == std::vector<IntRange>{expected};
}

} // namespace

TEST_CASE(rangeset_stays_sorted_regardless_of_insert_order) {
    IntSet set;
    set.add(IntRange{10, 12});
    set.add(IntRange{0, 2});
    set.add(IntRange{4, 6});
    CHECK(set.size() == 3u);
    CHECK(pieces_eq(set, {IntRange{0, 2}, IntRange{4, 6}, IntRange{10, 12}}));
    CHECK(set.contains(1));
    CHECK(!set.contains(3));
    CHECK(set.contains(11));
    CHECK(!set.contains(12));
}

TEST_CASE(rangeset_overlapping_and_adjoining_merge) {
    IntSet set{IntRange::inclusive(1, 5)};
    set.add(IntRange{4, 6}); // overlap -> hull [1, 6)
    CHECK(set.size() == 1u);
    const IntRange merged{Bound::inclusive(1), Bound::exclusive(6)};
    CHECK(pieces_eq(set, {merged}));
    CHECK(set.contains(5));
    CHECK(!set.contains(6));
}

TEST_CASE(rangeset_adjacent_half_open_merges) {
    IntSet set;
    set.add(IntRange{1, 4});
    set.add(IntRange{4, 6});
    CHECK(set.size() == 1u);
    CHECK(set.contains(1) && set.contains(5));
    CHECK(!set.contains(6));
    CHECK(set.min_bound_value().value_or(-1) == 1);
    CHECK(set.max_bound_value().value_or(-1) == 6);
}

TEST_CASE(rangeset_point_gap_does_not_merge) {
    // [1,4) and (4,6): 4 is in neither, inclusions are both
    // exclusive at the touch point, so they do not adjoin.
    const IntRange left = IntRange{1, 4};
    const IntRange right{Bound::exclusive(4), Bound::exclusive(6)};
    IntSet set;
    set.add(left);
    set.add(right);
    CHECK(set.size() == 2u);
    CHECK(!set.contains(4));
    CHECK(set.contains(5));
}

TEST_CASE(rangeset_empty_range_add_is_ignored) {
    IntSet set;
    set.add(IntRange::empty());
    CHECK(set.empty());
    set.add(IntRange{0, 2});
    set.add(IntRange::empty());
    CHECK(set.size() == 1u);
}

TEST_CASE(rangeset_contains_range_and_covered) {
    IntSet set{IntRange{0, 10}};
    CHECK(set.contains(IntRange{2, 5}));
    CHECK(set.contains_covered(IntRange{2, 5}));
    CHECK(!set.contains(IntRange{2, 11}));
    CHECK(!set.contains_covered(IntRange{9, 11}));
    CHECK(set.overlaps(IntRange{9, 11}));
    CHECK(!set.overlaps(IntRange{10, 12}));
}

TEST_CASE(rangeset_remove_splits_and_trims) {
    IntSet set{IntRange{0, 10}};
    set.remove(IntRange{4, 6});
    CHECK(pieces_eq(set, {IntRange{0, 4}, IntRange{6, 10}}));

    set.remove(IntRange{8, 20}); // trims tail: [6,8) remains
    CHECK(pieces_eq(set, {IntRange{0, 4}, IntRange{6, 8}}));

    set.remove(IntRange{100, 200}); // disjoint: no-op
    CHECK(set.size() == 2u);

    set.remove(IntRange::all()); // clears everything
    CHECK(set.empty());
}

TEST_CASE(rangeset_merge_intersect_difference) {
    const IntSet a{IntRange{0, 5}, IntRange{10, 15}};
    const IntSet b{IntRange{3, 12}};
    CHECK(a.overlaps(b));

    IntSet merged = a;
    merged.merge(b);
    CHECK(pieces_eq(merged, {IntRange{0, 15}}));

    const IntSet both = a.intersect(b);
    CHECK(pieces_eq(both, {IntRange{3, 5}, IntRange{10, 12}}));

    const IntSet only_a = a.difference(b);
    CHECK(pieces_eq(only_a, {IntRange{0, 3}, IntRange{12, 15}}));

    const IntSet only_b = b.difference(a);
    CHECK(pieces_eq(only_b, {IntRange{5, 10}}));
}

TEST_CASE(rangeset_bounds_and_measure) {
    IntSet set;
    CHECK(set.empty());
    CHECK(!set.has_min_bound());
    CHECK(!set.has_max_bound());
    CHECK(!set.min_bound().has_value());
    CHECK(!set.min_bound_value().has_value());

    set.add(IntRange::at_least(3)); // [3, +inf)
    CHECK(set.has_min_bound());
    CHECK(set.min_bound_value().value_or(-1) == 3);
    CHECK(!set.has_max_bound());

    IntSet bounded{IntRange{0, 3}, IntRange{5, 6}};
    CHECK(bounded.total_measure<int>() == 4);
    CHECK(bounded.min_bound_value().value_or(-1) == 0);
    CHECK(bounded.max_bound_value().value_or(-1) == 6);

    const IntSet negative_open{IntRange::at_most(-2)}; // (-inf, -2]
    CHECK(!negative_open.has_min_bound());
    CHECK(negative_open.has_max_bound());
    CHECK(negative_open.max_bound_value().value_or(0) == -2);
    CHECK(negative_open.contains(-1000000));
}

TEST_CASE(rangeset_all_absorbs_everything) {
    IntSet set{IntRange::all()};
    set.add(IntRange{5, 9});
    CHECK(set.size() == 1u);
    CHECK(set.contains(-12345));
    CHECK(set.contains(99999));
    CHECK(!set.has_min_bound());
    CHECK(!set.has_max_bound());
}

TEST_CASE(rangeset_equality_and_clear) {
    const IntSet a{IntRange{0, 2}, IntRange{5, 7}};
    const IntSet b{IntRange{5, 7}, IntRange{0, 2}}; // same set, other order
    CHECK(a == b);
    IntSet c = a;
    c.clear();
    CHECK(c.empty());
    CHECK(!(a == c));
}

} // namespace test_rangeset

// ==== chclass (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_chclass {

namespace {

using namespace whale;
using namespace whale::chclass;

static_assert(is_upper('A') && is_upper('Z') && !is_upper('a'));
static_assert(is_lower('z') && is_digit('9') && is_hex_digit('F'));
static_assert(is_whitespace('\v') && is_linebreak('\r') && !is_linebreak(' '));
static_assert(to_upper('a') == 'A' && to_lower('Z') == 'z');
static_assert(!is_alpha(static_cast<char>(0xE9)));

// Independent reference ranges for the exhaustive sweep below.
bool ref_upper(int c) { return c >= 'A' && c <= 'Z'; }
bool ref_lower(int c) { return c >= 'a' && c <= 'z'; }
bool ref_digit(int c) { return c >= '0' && c <= '9'; }
bool ref_ws(int c) { return c == ' ' || (c >= '\t' && c <= '\r'); }

} // namespace

TEST_CASE(chclass_exhaustive_ascii_sweep) {
    for (int code = 0; code < 256; ++code) {
        const char c = static_cast<char>(code);
        CHECK(is_upper(c) == (code < 128 && ref_upper(code)));
        CHECK(is_lower(c) == (code < 128 && ref_lower(code)));
        CHECK(is_alpha(c) == (code < 128 && (ref_upper(code) || ref_lower(code))));
        CHECK(is_digit(c) == (code < 128 && ref_digit(code)));
        CHECK(is_oct_digit(c) == (code < 128 && code >= '0' && code <= '7'));
        CHECK(is_hex_digit(c) ==
              (code < 128 && (ref_digit(code) || (code >= 'a' && code <= 'f') ||
                              (code >= 'A' && code <= 'F'))));
        CHECK(is_whitespace(c) == (code < 128 && ref_ws(code)));
        CHECK(is_linebreak(c) == (code >= '\n' && code <= '\r'));
        CHECK(is_control(c) == (code < 32 || code == 127));
        CHECK(is_print(c) == (code >= 32 && code <= 126));
        CHECK(is_graph(c) == (code >= 33 && code <= 126));
        CHECK(is_ascii(c) == (code < 128));
    }
}

TEST_CASE(chclass_case_conversion) {
    CHECK(to_upper('a') == 'A');
    CHECK(to_upper('z') == 'Z');
    CHECK(to_upper('A') == 'A');
    CHECK(to_upper('5') == '5');
    CHECK(to_lower('M') == 'm');
    CHECK(to_lower('m') == 'm');
    CHECK(swap_case('a') == 'A');
    CHECK(swap_case('A') == 'a');
    CHECK(swap_case('!') == '!');
    // Non-ASCII passes through unchanged (as its unsigned code).
    CHECK(to_unsigned(to_upper(static_cast<char>(0xE9))) == 0xE9u);
    CHECK(to_unsigned(static_cast<char>(0xD6)) == 0xD6u); // no sign extension
    // Round trips over the full byte range.
    for (int code = 0; code < 256; ++code) {
        const char c = static_cast<char>(code);
        CHECK(to_lower(to_upper(c)) == to_lower(c));
        CHECK(to_upper(to_lower(c)) == to_upper(c));
    }
}

TEST_CASE(chclass_digit_values_and_identifiers) {
    CHECK(digit_value('0') == 0);
    CHECK(digit_value('9') == 9);
    CHECK(digit_value('a') == 10);
    CHECK(digit_value('z') == 35);
    CHECK(digit_value('A') == 10);
    CHECK(digit_value('Z') == 35);
    CHECK(digit_value('!') == -1);
    CHECK(digit_value(' ') == -1);

    CHECK(is_identifier_start('_'));
    CHECK(is_identifier_start('x'));
    CHECK(!is_identifier_start('2'));
    CHECK(is_identifier('2'));
    CHECK(is_identifier('_'));
    CHECK(!is_identifier('$'));
    CHECK(is_punct('.'));
    CHECK(is_punct('_'));
    CHECK(!is_punct('a'));
    CHECK(!is_punct(' '));
    CHECK(is_alphanumeric('7'));
    CHECK(!is_alphanumeric('_'));
}

} // namespace test_chclass

// ==== kelvin (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_kelvin {


namespace {

using namespace whale;
using namespace whale::kelvin;

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

} // namespace

TEST_CASE(kelvin_blackbody_anchors) {
    // 6500 K daylight is nearly white (fit: ~ (1, 0.996, 0.98)).
    const Vec3 daylight = blackbody_color(6500.0f);
    CHECK_NEAR(daylight.x, 1.0, 1e-7);
    CHECK(daylight.y > 0.98f && daylight.y <= 1.0f);
    CHECK(daylight.z > 0.9f && daylight.z <= 1.0f);

    // 1000 K candlelight: full red, some green, zero blue; strictly warm.
    const Vec3 candle = blackbody_color(1000.0f);
    CHECK_NEAR(candle.x, 1.0, 1e-7);
    CHECK(candle.y > 0.2f && candle.y < 0.35f);
    CHECK_NEAR(candle.z, 0.0, 1e-7);

    // 40000 K: blue-dominant; red around 0.59 by the fit.
    const Vec3 blue_hour = blackbody_color(40000.0f);
    CHECK_NEAR(blue_hour.z, 1.0, 1e-7);
    CHECK(blue_hour.x > 0.5f && blue_hour.x < 0.7f);
    CHECK(blue_hour.y > blue_hour.x);

    // Ordering along the locus: hotter = bluer (monotone channels), and
    // extremes clamp instead of diverging.
    CHECK(blackbody_color(3000.0f).z < blackbody_color(6000.0f).z);
    CHECK(blackbody_color(6000.0f).z < blackbody_color(12000.0f).z);
    check_near_vec(blackbody_color(10.0f), blackbody_color(1000.0f), 1e-7f);
    check_near_vec(blackbody_color(1.0e9f), blackbody_color(40000.0f), 1e-7f);
    CHECK(std::isfinite(blackbody_color(std::numeric_limits<f32>::quiet_NaN()).x));
}

TEST_CASE(kelvin_gains_identity_and_direction) {
    check_near_vec(white_balance_gains(6500.0f, 6500.0f), Vec3{1, 1, 1}, 1e-7f);
    check_near_vec(white_balance_gains(3200.0f, 3200.0f), Vec3{1, 1, 1}, 1e-7f);

    // Cool a warm shot (3200 -> 6500): blue gain up, red gain down
    // relative to green at 1.
    const Vec3 cool = white_balance_gains(3200.0f, 6500.0f);
    CHECK_NEAR(cool.y, 1.0, 1e-7);
    CHECK(cool.z > 1.0f);
    CHECK(cool.x < 1.0f);

    // Warm a cool shot (6500 -> 3200): the inverse direction.
    const Vec3 warm = white_balance_gains(6500.0f, 3200.0f);
    CHECK(warm.z < 1.0f);
    CHECK(warm.x > 1.0f);

    // Green is the pin in every direction.
    for (const f32 source : {1800.0f, 3200.0f, 5600.0f, 12000.0f}) {
        CHECK_NEAR(white_balance_gains(source, 6500.0f).y, 1.0, 1e-7);
        CHECK_NEAR(white_balance_gains(6500.0f, source).y, 1.0, 1e-7);
    }
    // Gains stay in the documented clamp range even at the extremes
    // (1000 K has no blue component to divide by).
    const Vec3 extreme = white_balance_gains(1000.0f, 40000.0f);
    CHECK(extreme.x >= 0.0f && extreme.x <= 8.0f);
    CHECK(extreme.z >= 0.0f && extreme.z <= 8.0f);
    CHECK(std::isfinite(extreme.x) && std::isfinite(extreme.z));
}

TEST_CASE(kelvin_apply_and_round_trip) {
    // Gains applied then inverse gains restore the colour (away from
    // clamps and the zero-blue corner).
    const Vec3 color{0.4f, 0.5f, 0.6f};
    const Vec3 forward = white_balance_gains(3200.0f, 6500.0f);
    const Vec3 back = white_balance_gains(6500.0f, 3200.0f);
    const Vec3 shifted = apply_gains(color, forward);
    const Vec3 restored = apply_gains(shifted, back);
    check_near_vec(restored, color, 1e-6f);

    std::vector<Vec3> image{color};
    apply_white_balance(image, 1, 1, 3200.0f, 3200.0f);
    check_near_vec(image[0], color, 1e-7f);

    // Warming a neutral grey boosts red, cuts blue (green pinned).
    std::vector<Vec3> grey{Vec3{0.5f, 0.5f, 0.5f}};
    apply_white_balance(grey, 1, 1, 6500.0f, 2700.0f);
    CHECK(grey[0].x > 0.5f);
    CHECK(grey[0].z < 0.5f);
    CHECK_NEAR(grey[0].y, 0.5, 1e-7);

    // Guard: size mismatch untouched.
    std::vector<Vec3> guarded{color};
    apply_white_balance(guarded, 4, 4, 3200.0f, 6500.0f);
    check_near_vec(guarded[0], color, 1e-7f);
}

} // namespace test_kelvin

// ==== lincol (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_lincol {


namespace {

using namespace whale;
using namespace whale::lincol;
using swatch::Rgba8;

void check_near_color(const LinColor& actual, const LinColor& expected, f32 epsilon) {
    CHECK_NEAR(actual.r, expected.r, epsilon);
    CHECK_NEAR(actual.g, expected.g, epsilon);
    CHECK_NEAR(actual.b, expected.b, epsilon);
    CHECK_NEAR(actual.a, expected.a, epsilon);
}

bool bytes_eq(const Rgba8& c, int r, int g, int b, int a) {
    return c.r == r && c.g == g && c.b == b && c.a == a;
}

} // namespace

TEST_CASE(lincol_arithmetic_and_components) {
    const LinColor x{1, 2, 3, 4};
    const LinColor y{0.5f, 0.5f, 0.5f, 0.5f};
    check_near_color(x + y, LinColor{1.5f, 2.5f, 3.5f, 4.5f}, 0.0f);
    check_near_color(x - y, LinColor{0.5f, 1.5f, 2.5f, 3.5f}, 0.0f);
    check_near_color(x * y, LinColor{0.5f, 1.0f, 1.5f, 2.0f}, 0.0f);
    check_near_color(x * 2.0f, LinColor{2, 4, 6, 8}, 0.0f);
    check_near_color(x / LinColor{2, 2, 0, 4.0f}, LinColor{0.5f, 1, 0, 1}, 0.0f);
    check_near_color(x / 2.0f, LinColor{0.5f, 1, 1.5f, 2}, 0.0f);
    // Division by zero fails safe to zeros, never inf/NaN.
    check_near_color(x / 0.0f, LinColor{0, 0, 0, 0}, 0.0f);
    const LinColor nan_div = x / LinColor{std::numeric_limits<f32>::quiet_NaN(), 1, 1, 1};
    CHECK(nan_div.r == 0.0f);
    CHECK_NEAR(nan_div.g, 2.0f, 0.0f);

    LinColor acc{1, 1, 1, 1};
    acc += y;
    acc *= 2.0f;
    check_near_color(acc, LinColor{3, 3, 3, 3}, 0.0f);

    CHECK(x.component(0) == 1.0f);
    CHECK(x.component(3) == 4.0f);
    CHECK(x.component(4) == 1.0f);  // wraps
    CHECK(x.component(-1) == 4.0f); // wraps
    LinColor mutable_color;
    mutable_color.component(2) = 7.0f;
    CHECK(mutable_color.b == 7.0f);

    CHECK(x.equals(LinColor{1.00005f, 2, 3, 4}, 1e-3f));
    CHECK(!x.equals(y, 1e-3f));
    CHECK(x != y);
    CHECK(x.with_alpha(9.0f).a == 9.0f);
}

TEST_CASE(lincol_clamp_and_quantize) {
    const LinColor hdr{2.0f, -1.0f, 0.5f, 3.0f};
    check_near_color(hdr.clamped(), LinColor{1, 0, 0.5f, 1}, 0.0f);
    const LinColor nan_color{std::numeric_limits<f32>::quiet_NaN(), 0.5f, 0.5f, 1};
    check_near_color(nan_color.clamped(), LinColor{0, 0.5f, 0.5f, 1}, 0.0f);

    const LinColor half{0.5f, 0.25f, 1.0f, 0.5f};
    CHECK(bytes_eq(half.quantize_round(), 128, 64, 255, 128));
    CHECK(bytes_eq(half.quantize_floor(), 127, 63, 255, 127));
    CHECK(bytes_eq(hdr.quantize_round(), 255, 0, 128, 255));
    CHECK(bytes_eq(nan_color.quantize_round(), 0, 128, 128, 255));
}

TEST_CASE(lincol_srgb_byte_conversions) {
    const LinColor red = LinColor::from_srgb8(Rgba8{255, 0, 0, 255});
    check_near_color(red, LinColor{1, 0, 0, 1}, 1e-6f);
    const LinColor grey = LinColor::from_srgb8(Rgba8{128, 128, 128, 128});
    CHECK_NEAR(grey.r, 0.21586f, 1e-3f); // sRGB 128/255 decoded
    CHECK_NEAR(grey.g, grey.r, 1e-7f);
    CHECK_NEAR(grey.a, 128.0f / 255.0f, 1e-6f);

    const LinColor raw = LinColor::reinterpret8(Rgba8{128, 0, 255, 255});
    CHECK_NEAR(raw.r, 128.0f / 255.0f, 1e-6f);
    CHECK_NEAR(raw.b, 1.0f, 0.0f);

    CHECK(bytes_eq(LinColor{1, 0, 0, 1}.to_srgb8(), 255, 0, 0, 255));
    CHECK(bytes_eq(LinColor{0, 0, 0, 0}.to_srgb8(), 0, 0, 0, 0));
    // Round-trip through sRGB bytes is stable for these levels.
    const int levels[] = {0, 1, 64, 128, 200, 254, 255};
    for (const int level : levels) {
        const Rgba8 source{static_cast<u8>(level), static_cast<u8>(255 - level),
                           static_cast<u8>(level), 200};
        const Rgba8 back = LinColor::from_srgb8(source).to_srgb8();
        CHECK(back.r == source.r && back.g == source.g && back.b == source.b && back.a == 200);
    }
}

TEST_CASE(lincol_luminance_desaturate_max) {
    CHECK_NEAR((LinColor{1, 0, 0, 1}.luminance()), 0.2126, 1e-9);
    CHECK_NEAR((LinColor{0, 1, 0, 1}.luminance()), 0.7152, 1e-9);
    CHECK_NEAR((LinColor{1, 1, 1, 1}.luminance()), 1.0, 1e-9);
    CHECK_NEAR((LinColor{0, 0, 0, 1}.luminance()), 0.0, 0.0);

    const LinColor faded = LinColor{1, 0, 0, 0.7f}.desaturate(1.0f);
    check_near_color(faded, LinColor{0.2126f, 0.2126f, 0.2126f, 0.7f}, 1e-6f);
    const LinColor untouched = LinColor{1, 0, 0, 0.7f}.desaturate(0.0f);
    check_near_color(untouched, LinColor{1, 0, 0, 0.7f}, 0.0f);
    const LinColor half_faded = LinColor{1, 0, 0, 1}.desaturate(0.5f);
    CHECK_NEAR(half_faded.r, (1.0f + 0.2126f) * 0.5f, 1e-6f);

    CHECK_NEAR((LinColor{0.1f, 0.4f, 0.3f, 5.0f}.max_rgb()), 0.4f, 0.0f); // alpha excluded
    CHECK((LinColor{0, 0, 0, 1}.is_almost_black()));
    CHECK(!(LinColor{0.01f, 0, 0, 1}.is_almost_black()));
    CHECK((LinColor{0.01f, 0, 0, 1}.is_almost_black(0.02f)));
}

TEST_CASE(lincol_hsv_conversions) {
    const HsvCoord red_hsv = LinColor{1, 0, 0, 0.8f}.to_hsv();
    CHECK_NEAR(red_hsv.hue_degrees, 0.0f, 1e-4f);
    CHECK_NEAR(red_hsv.saturation, 1.0f, 1e-6f);
    CHECK_NEAR(red_hsv.value, 1.0f, 0.0f);
    CHECK_NEAR(red_hsv.alpha, 0.8f, 0.0f);
    CHECK_NEAR((LinColor{0, 1, 0, 1}.to_hsv().hue_degrees), 120.0f, 1e-3f);
    CHECK_NEAR((LinColor{0, 0, 1, 1}.to_hsv().hue_degrees), 240.0f, 1e-3f);
    CHECK_NEAR((LinColor{0, 1, 1, 1}.to_hsv().hue_degrees), 180.0f, 1e-3f);
    CHECK_NEAR((LinColor{0.5f, 0.5f, 0.5f, 1}.to_hsv().saturation), 0.0f, 0.0f);
    CHECK_NEAR((LinColor{2, 1, 1, 1}.to_hsv().value), 2.0f, 0.0f);
    CHECK_NEAR((LinColor{2, 1, 1, 1}.to_hsv().saturation), 0.5f, 1e-6f);
    // Black and negative-max colours collapse to zero HSV.
    const HsvCoord black_hsv = LinColor{0, 0, 0, 0.3f}.to_hsv();
    CHECK(black_hsv.hue_degrees == 0.0f && black_hsv.saturation == 0.0f &&
          black_hsv.value == 0.0f && black_hsv.alpha == 0.3f);

    check_near_color(LinColor::from_hsv(0.0f, 1, 1), LinColor{1, 0, 0, 1}, 1e-6f);
    check_near_color(LinColor::from_hsv(120.0f, 1, 1), LinColor{0, 1, 0, 1}, 1e-6f);
    check_near_color(LinColor::from_hsv(300.0f, 1, 1), LinColor{1, 0, 1, 1}, 1e-5f);
    check_near_color(LinColor::from_hsv(-60.0f, 1, 1), LinColor{1, 0, 1, 1}, 1e-5f);
    check_near_color(LinColor::from_hsv(840.0f, 1, 1), LinColor{0, 1, 0, 1}, 1e-5f);
    check_near_color(LinColor::from_hsv(0.0f, 0, 2.0f), LinColor{2, 2, 2, 1}, 0.0f);
    // Round trip on a mid colour.
    const LinColor original{0.2f, 0.6f, 0.9f, 0.4f};
    check_near_color(LinColor::from_hsv(original.to_hsv()), original, 1e-5f);
    // Byte HSV factory: hue 255 maps just under 360 (near red).
    const LinColor from_bytes = LinColor::make_from_hsv8(255, 255, 255);
    CHECK(from_bytes.r > 0.9f && from_bytes.g < 0.1f);
}

TEST_CASE(lincol_lerp_and_hsv_lerp_shortest_hue) {
    const LinColor black{0, 0, 0, 0};
    const LinColor white{1, 1, 1, 1};
    check_near_color(lerp(black, white, 0.5f), LinColor{0.5f, 0.5f, 0.5f, 0.5f}, 0.0f);
    check_near_color(lerp(black, white, 5.0f), white, 0.0f); // t clamps

    const LinColor red{1, 0, 0, 1};
    const LinColor blue{0, 0, 1, 1};
    // Shortest hue path red(0°) -> blue(240°) goes backwards through
    // magenta (300°), not the long way through green.
    check_near_color(lerp_hsv(red, blue, 0.5f), LinColor{1, 0, 1, 1}, 1e-4f);
    check_near_color(lerp_hsv(red, blue, 0.0f), red, 1e-5f);
    check_near_color(lerp_hsv(red, blue, 1.0f), blue, 1e-5f);
    // Plain lerp midpoint is purple-grey instead.
    check_near_color(lerp(red, blue, 0.5f), LinColor{0.5f, 0, 0.5f, 1}, 0.0f);
}

TEST_CASE(lincol_premultiply_distance_temperature) {
    const LinColor c{1.0f, 0.5f, 0.25f, 0.5f};
    check_near_color(c.premultiplied(), LinColor{0.5f, 0.25f, 0.125f, 0.5f}, 0.0f);
    check_near_color(c.premultiplied().unpremultiplied(), c, 1e-6f);
    check_near_color(LinColor{1, 1, 1, 0}.unpremultiplied(), LinColor{0, 0, 0, 0}, 0.0f);

    CHECK_NEAR((LinColor{0, 0, 0, 1}.distance_to(LinColor{1, 1, 1, 1})), std::sqrt(3.0f), 1e-6f);
    CHECK_NEAR(c.distance_to(c), 0.0f, 0.0f);

    const LinColor daylight = LinColor::from_temperature(6500.0f);
    CHECK_NEAR(daylight.r, 1.04f, 0.04f);
    CHECK_NEAR(daylight.g, 0.99f, 0.04f);
    CHECK_NEAR(daylight.b, 1.04f, 0.04f);
    CHECK_NEAR(daylight.a, 1.0f, 0.0f);
    const LinColor warm = LinColor::from_temperature(2500.0f);
    CHECK(warm.r > warm.b); // warm light is red-heavy
    CHECK(warm.r >= 0.0f && warm.g >= 0.0f && warm.b >= 0.0f);
    const LinColor cool = LinColor::from_temperature(12000.0f);
    CHECK(cool.b > cool.r); // cool light is blue-heavy
    // Out-of-range kelvin clamps to the same colour as the bound.
    CHECK(LinColor::from_temperature(10.0f).equals(LinColor::from_temperature(1000.0f), 1e-5f));
    CHECK(LinColor::from_temperature(99999.0f).equals(LinColor::from_temperature(15000.0f), 1e-5f));
}

} // namespace test_lincol

// ==== normmat (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_normmat {


namespace {

using namespace whale;
using namespace whale::normmat;

void check_near_vec3(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

f32 len3(const Vec3& v) { return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z); }

} // namespace

TEST_CASE(normmat_normal_matrix_nonuniform_scale) {
    const Mat4 scale = Mat4::scale(Vec3{2, 1, 1});
    const Vec3 n{0.70710678f, 0.70710678f, 0.0f};
    // Inverse-transpose of diag(2,1,1) maps (1,1,0) to (0.5,1,0).
    const Vec3 transformed = transform_normal(scale, n);
    check_near_vec3(transformed, Vec3{0.4472136f, 0.8944272f, 0.0f}, 1e-5f);
    CHECK_NEAR(len3(transformed), 1.0f, 1e-6f);

    // The transformed normal stays perpendicular to a tangent that
    // lay in the surface before the transform.
    const Vec3 tangent{0.70710678f, -0.70710678f, 0.0f};
    const Vec3 moved_tangent = scale.transform_direction(tangent);
    const f32 d = transformed.x * moved_tangent.x + transformed.y * moved_tangent.y +
                  transformed.z * moved_tangent.z;
    CHECK_NEAR(d, 0.0f, 1e-5f);
}

TEST_CASE(normmat_rotation_and_translation_invariance) {
    const Mat4 m = Mat4::translation(Vec3{10, 20, 30}) * Mat4::rotation_y(0.6f) *
                   Mat4::scale(Vec3{1, 1, 1});
    const Vec3 n{0.3f, 0.8f, -0.52f};
    const Vec3 direct = [&] {
        const Vec3 v = m.transform_direction(n);
        const f32 inv = 1.0f / len3(v);
        return Vec3{v.x * inv, v.y * inv, v.z * inv};
    }();
    check_near_vec3(transform_normal(m, n), direct, 1e-5f);
}

TEST_CASE(normmat_singular_fallbacks) {
    const Mat4 flat = Mat4::scale(Vec3{0, 1, 1});
    // Normal matrix falls back to identity: normal passes through
    // (normalized).
    check_near_vec3(transform_normal(flat, Vec3{0, 3, 4}), Vec3{0, 0.6f, 0.8f}, 1e-6f);
    // Inverse transforms return their input unchanged.
    check_near_vec3(inverse_transform_position(flat, Vec3{1, 2, 3}), Vec3{1, 2, 3}, 0.0f);
    check_near_vec3(inverse_transform_direction(flat, Vec3{1, 2, 3}), Vec3{1, 2, 3}, 0.0f);
}

TEST_CASE(normmat_inverse_transforms_round_trip) {
    const Mat4 m = Mat4::translation(Vec3{5, -2, 1}) * Mat4::rotation_z(0.4f) *
                   Mat4::scale(Vec3{2, 3, 4});
    const Vec3 point{1.5f, -0.5f, 2.25f};
    check_near_vec3(inverse_transform_position(m, m.transform_point(point)), point, 1e-4f);
    const Vec3 direction{0.3f, -0.7f, 0.65f};
    check_near_vec3(inverse_transform_direction(m, m.transform_direction(direction)), direction,
                    1e-4f);
}

TEST_CASE(normmat_tangent_frames) {
    const Mat4 scale = Mat4::scale(Vec3{2, 1, 1});
    const Vec3 n{0.70710678f, 0.70710678f, 0.0f};
    const Vec3 t{0.70710678f, -0.70710678f, 0.0f};
    check_near_vec3(transform_tangent(scale, t), Vec3{0.8944272f, -0.4472136f, 0.0f}, 1e-5f);

    const Vec3 ortho = orthonormalized_tangent(scale, t, n);
    CHECK_NEAR(len3(ortho), 1.0f, 1e-5f);
    const Vec3 moved_normal = transform_normal(scale, n);
    const f32 d = ortho.x * moved_normal.x + ortho.y * moved_normal.y + ortho.z * moved_normal.z;
    CHECK_NEAR(d, 0.0f, 1e-5f);

    // Tangent parallel to the normal collapses; the fallback is a
    // unit perpendicular.
    const Vec3 fallback = orthonormalized_tangent(scale, n, n);
    CHECK_NEAR(len3(fallback), 1.0f, 1e-5f);
    const f32 d2 = fallback.x * moved_normal.x + fallback.y * moved_normal.y +
                   fallback.z * moved_normal.z;
    CHECK_NEAR(d2, 0.0f, 1e-5f);
}

TEST_CASE(normmat_cofactor_matrix) {
    const Mat4 scale = Mat4::scale(Vec3{2, 3, 4});
    const Mat4 cof = cofactor_matrix(scale);
    check_near_vec3(Vec3{cof(0, 0), cof(1, 1), cof(2, 2)}, Vec3{12, 8, 6}, 1e-5f);
    CHECK_NEAR(cof(0, 1), 0.0f, 0.0f);
    CHECK_NEAR(cof(3, 3), 1.0f, 0.0f);

    // For a general invertible matrix the cofactor direction agrees
    // with the normal matrix direction.
    const Mat4 m = Mat4::translation(Vec3{1, 2, 3}) * Mat4::rotation_y(0.5f) *
                   Mat4::scale(Vec3{2, 0.5f, 3});
    const Vec3 n{0.4f, 0.7f, -0.59f};
    const Vec3 via_cofactor = [&] {
        const Vec3 v = cofactor_matrix(m).transform_direction(n);
        const f32 inv = 1.0f / len3(v);
        return Vec3{v.x * inv, v.y * inv, v.z * inv};
    }();
    check_near_vec3(transform_normal(m, n), via_cofactor, 1e-4f);
}

} // namespace test_normmat

// ==== perlin (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_perlin {


namespace {

using namespace whale;
using namespace whale::perlin;

} // namespace

TEST_CASE(perlin_zero_at_lattice_points) {
    for (const u32 seed : {0u, 1u, 42u}) {
        CHECK_NEAR(noise1d(3.0f, seed), 0.0, 1e-7);
        CHECK_NEAR(noise1d(-7.0f, seed), 0.0, 1e-7);
        CHECK_NEAR(noise2d(2.0f, 5.0f, seed), 0.0, 1e-7);
        CHECK_NEAR(noise2d(-3.0f, -3.0f, seed), 0.0, 1e-7);
    }
}

TEST_CASE(perlin_range_and_smoothness) {
    f32 previous = noise2d(0.0f, 0.5f, 3u);
    for (int step = 1; step <= 100; ++step) {
        const f32 x = static_cast<f32>(step) * 0.05f;
        const f32 value = noise2d(x, 0.5f, 3u);
        CHECK(value >= -1.05f && value <= 1.05f);
        CHECK(std::abs(value - previous) < 0.15f);
        previous = value;
    }
    for (int step = 0; step < 50; ++step) {
        const f32 value = noise1d(static_cast<f32>(step) * 0.37f - 5.0f, 9u);
        CHECK(value >= -1.0f && value <= 1.0f);
    }
}

TEST_CASE(perlin_seeds_differ_and_repeat) {
    CHECK_NEAR(noise2d(1.3f, 2.9f, 5u), noise2d(1.3f, 2.9f, 5u), 0.0);
    bool differs = false;
    for (int step = 0; step < 20; ++step) {
        const f32 x = static_cast<f32>(step) * 0.41f;
        if (noise2d(x, 0.7f, 1u) != noise2d(x, 0.7f, 2u)) {
            differs = true;
        }
    }
    CHECK(differs);
    CHECK(noise1d(2.5f, 1u) != noise1d(2.5f, 2u) || noise2d(2.5f, 0.5f, 1u) != noise2d(2.5f, 0.5f, 2u));
}

TEST_CASE(perlin_fbm_normalization_and_range) {
    // One octave is exactly the base noise.
    CHECK_NEAR(fbm2d(1.7f, -0.4f, 1, 2.0f, 0.5f, 9u), noise2d(1.7f, -0.4f, 9u), 1e-7);
    for (int octaves = 1; octaves <= 6; ++octaves) {
        for (int step = 0; step < 30; ++step) {
            const f32 value = fbm2d(static_cast<f32>(step) * 0.23f, static_cast<f32>(step) * -0.31f,
                                    octaves, 2.0f, 0.5f, 4u);
            CHECK(value >= -1.05f && value <= 1.05f);
            CHECK(std::isfinite(value));
        }
    }
    // Degenerate parameters clamp instead of diverging.
    CHECK(std::isfinite(fbm2d(1.0f, 1.0f, 0, 0.0f, -1.0f, 1u)));
    CHECK_NEAR(fbm2d(1.0f, 1.0f, 100, 2.0f, 0.5f, 1u), fbm2d(1.0f, 1.0f, 16, 2.0f, 0.5f, 1u), 0.0);
    // More octaves change the field somewhere.
    bool differs = false;
    for (int step = 0; step < 20; ++step) {
        const f32 x = static_cast<f32>(step) * 0.33f;
        if (fbm2d(x, 0.4f, 1, 2.0f, 0.5f, 6u) != fbm2d(x, 0.4f, 5, 2.0f, 0.5f, 6u)) {
            differs = true;
        }
    }
    CHECK(differs);
}

} // namespace test_perlin

// ==== radix (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_radix {


namespace {

using namespace whale;
using namespace whale::radix;

std::vector<u8> bytes_of(std::string_view text) {
    return std::vector<u8>(text.begin(), text.end());
}

std::string string_of(const std::vector<u8>& bytes) {
    return std::string(bytes.begin(), bytes.end());
}

} // namespace

TEST_CASE(radix_base64_rfc4648_vectors) {
    const std::pair<const char*, const char*> vectors[] = {
        {"", ""},   {"f", "Zg=="},     {"fo", "Zm8="},     {"foo", "Zm9v"},
        {"foob", "Zm9vYg=="}, {"fooba", "Zm9vYmE="}, {"foobar", "Zm9vYmFy"},
    };
    for (const auto& [plain, encoded] : vectors) {
        CHECK(base64_encode(bytes_of(plain)) == encoded);
        std::vector<u8> decoded;
        REQUIRE(base64_decode(encoded, decoded));
        CHECK(string_of(decoded) == plain);
    }
}

TEST_CASE(radix_base64_all_bytes_round_trip) {
    std::vector<u8> all(256);
    for (int i = 0; i < 256; ++i) {
        all[static_cast<usize>(i)] = static_cast<u8>(i);
    }
    const std::string encoded = base64_encode(all);
    CHECK(encoded.size() == ((256 + 2) / 3) * 4);
    std::vector<u8> decoded;
    REQUIRE(base64_decode(encoded, decoded));
    CHECK(decoded == all);
    // Re-encoding reproduces the canonical text.
    CHECK(base64_encode(decoded) == encoded);
}

TEST_CASE(radix_base64_decode_is_strict) {
    std::vector<u8> out;
    DecodeError error;

    // Length must be a multiple of 4.
    CHECK(!base64_decode("Zg=", out, &error));
    CHECK(!base64_decode("Z", out, &error));
    // Invalid character reports its offset.
    CHECK(!base64_decode("Zm$v", out, &error));
    CHECK(error.offset == 2);
    // Whitespace is not skipped.
    CHECK(!base64_decode("Zm9v Yg==", out, &error));
    // Padding only at the very end.
    CHECK(!base64_decode("Zg==Zg==", out, &error));
    CHECK(!base64_decode("====", out, &error));
    CHECK(!base64_decode("Z===", out, &error));
    // Non-canonical trailing bits: 'h' (33) leaks a set bit into padding.
    CHECK(!base64_decode("Zh==", out, &error));
    CHECK(error.offset == 1);
    // Canonical neighbours of the same shapes pass.
    CHECK(base64_decode("Zg==", out));
    CHECK(string_of(out) == "f");
    CHECK(base64_decode("Zm8=", out));
    CHECK(string_of(out) == "fo");
    // Empty input decodes to empty.
    CHECK(base64_decode("", out));
    CHECK(out.empty());
}

TEST_CASE(radix_hex_round_trip_and_strictness) {
    const std::vector<u8> bytes{0x00, 0xFF, 0x10, 0xAB, 0x5C};
    CHECK(hex_encode(bytes) == "00ff10ab5c");
    CHECK(hex_encode(bytes, true) == "00FF10AB5C");
    CHECK(hex_encode({}) == "");

    std::vector<u8> decoded;
    REQUIRE(hex_decode("00FF10ab5c", decoded));
    CHECK(decoded == bytes);
    REQUIRE(hex_decode("", decoded));
    CHECK(decoded.empty());

    DecodeError error;
    CHECK(!hex_decode("abc", decoded, &error)); // odd length
    CHECK(error.offset == 2);
    CHECK(!hex_decode("zz", decoded, &error));
    CHECK(error.offset == 0);
    CHECK(!hex_decode("0z", decoded, &error));
    CHECK(error.offset == 1);
    CHECK(!hex_decode("00 ff", decoded, &error));
}

TEST_CASE(radix_base64_url_safe_alphabet) {
    // 0xFB 0xFF exercises sextets 62/63: '+'/'/' standard, '-'/'_' url-safe.
    const std::vector<u8> bytes{0xFB, 0xFF};
    CHECK(base64_encode(bytes) == "+/8=");
    CHECK(base64_encode(bytes, Base64Alphabet::UrlSafe) == "-_8=");
    std::vector<u8> decoded;
    REQUIRE(base64_decode("-_8=", decoded, Base64Alphabet::UrlSafe));
    CHECK(decoded == bytes);
    // Cross-mode alphabets reject each other's 62/63 characters.
    CHECK(!base64_decode("-_8=", decoded, Base64Alphabet::Standard));
    CHECK(!base64_decode("+/8=", decoded, Base64Alphabet::UrlSafe));
}

TEST_CASE(radix_base32_rfc4648_vectors) {
    const std::pair<const char*, const char*> vectors[] = {
        {"", ""},
        {"f", "MY======"},
        {"fo", "MZXQ===="},
        {"foo", "MZXW6==="},
        {"foob", "MZXW6YQ="},
        {"fooba", "MZXW6YTB"},
        {"foobar", "MZXW6YTBOI======"},
    };
    for (const auto& [plain, encoded] : vectors) {
        CHECK(base32_encode(bytes_of(plain)) == encoded);
        std::vector<u8> decoded;
        REQUIRE(base32_decode(encoded, decoded));
        CHECK(string_of(decoded) == plain);
    }
    // Invalid character and bad padding counts are rejected with offsets.
    std::vector<u8> decoded;
    DecodeError error;
    CHECK(!base32_decode("MZXW6YQ", decoded, &error)); // length not multiple of 8
    CHECK(!base32_decode("MZXW6YQ!", decoded, &error));
    CHECK(error.offset == 7);
    CHECK(!base32_decode("MY========", decoded, &error)); // overlong padding
    CHECK(!base32_decode("MZXW6YQ===", decoded, &error));
    // Non-canonical trailing bits: 'Z' (25) leaks bits into padding slot.
    CHECK(!base32_decode("MZ======", decoded, &error));
}

TEST_CASE(radix_percent_encoding) {
    CHECK(percent_encode("abcXYZ019-_.~") == "abcXYZ019-_.~");
    CHECK(percent_encode("a b") == "a%20b");
    CHECK(percent_encode("/") == "%2F");
    CHECK(percent_encode("caf\xC3\xA9") == "caf%C3%A9");
    CHECK(percent_encode("") == "");

    std::string decoded;
    REQUIRE(percent_decode("a%20b%2fc", decoded));
    CHECK(decoded == "a b/c");
    // '+' is literal, not a space.
    REQUIRE(percent_decode("a+b", decoded));
    CHECK(decoded == "a+b");
    // Round trip over punctuation-heavy text.
    const std::string original = "path/with spaces & symbols!@#";
    REQUIRE(percent_decode(percent_encode(original), decoded));
    CHECK(decoded == original);

    DecodeError error;
    CHECK(!percent_decode("%2", decoded, &error));
    CHECK(error.offset == 0);
    CHECK(!percent_decode("%zz", decoded, &error));
    CHECK(error.offset == 0);
    CHECK(!percent_decode("ok%2", decoded, &error));
    CHECK(error.offset == 2);
}

} // namespace test_radix

// ==== endian (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_endian {


namespace {

using namespace whale;
using namespace whale::endian;

} // namespace

TEST_CASE(endian_sized_swaps) {
    CHECK(swap16(0x1234u) == 0x3412u);
    CHECK(swap16(0x00FFu) == 0xFF00u);
    CHECK(swap32(0xDEADBEEFu) == 0xEFBEADDEu);
    CHECK(swap32(0x01020304u) == 0x04030201u);
    CHECK(swap64(0x0123456789ABCDEFull) == 0xEFCDAB8967452301ull);
    // Swapping is an involution, and all-ones is a fixed point.
    CHECK(swap32(swap32(0xA5A5A5A5u)) == 0xA5A5A5A5u);
    CHECK(swap64(0xFFFFFFFFFFFFFFFFull) == 0xFFFFFFFFFFFFFFFFull);
    CHECK(swap16(0u) == 0u);

    // Generic template over signed ints shares the bit pattern.
    CHECK(byte_swap<i32>(0x01020304) == 0x04030201);
    CHECK(byte_swap<i16>(static_cast<i16>(0x1234)) == static_cast<i16>(0x3412));
    CHECK(byte_swap<u8>(0xABu) == 0xABu);
    CHECK(byte_swap<i64>(-1) == -1);
}

TEST_CASE(endian_generic_float_bits) {
    // 1.0f is 0x3F800000; swapped bits are 0x0000803F.
    const f32 swapped = byte_swap<f32>(1.0f);
    CHECK(std::bit_cast<u32>(swapped) == 0x0000803Fu);
    CHECK(std::bit_cast<u32>(byte_swap<f32>(swapped)) == 0x3F800000u);
    // -0.0 keeps its sign bit through two swaps.
    const f32 neg_zero = byte_swap<f32>(byte_swap<f32>(-0.0f));
    CHECK(std::bit_cast<u32>(neg_zero) == 0x80000000u);
    const f64 swapped_d = byte_swap<f64>(1.0);
    CHECK(std::bit_cast<u64>(swapped_d) == 0x000000000000F03Full);
}

TEST_CASE(endian_host_order_conversions) {
    const bool little = host_is_little_endian();
    // Round trips hold on either host.
    CHECK(from_little32(to_little32(0xDEADBEEFu)) == 0xDEADBEEFu);
    CHECK(from_big64(to_big64(0x0123456789ABCDEFull)) == 0x0123456789ABCDEFull);
    CHECK(from_network32(to_network32(0xA5A5A5A5u)) == 0xA5A5A5A5u);
    if (little) {
        CHECK(to_little32(0xDEADBEEFu) == 0xDEADBEEFu);
        CHECK(to_big32(0xDEADBEEFu) == 0xEFBEADDEu);
        CHECK(to_network16(0x1234u) == 0x3412u);
    } else {
        CHECK(to_big32(0xDEADBEEFu) == 0xDEADBEEFu);
        CHECK(to_little32(0xDEADBEEFu) == 0xEFBEADDEu);
    }
}

TEST_CASE(endian_buffer_read_write_le_be) {
    std::array<u8, 8> buffer{};
    write_u32_le(buffer.data(), 0xDEADBEEFu);
    CHECK(buffer[0] == 0xEFu && buffer[1] == 0xBEu && buffer[2] == 0xADu && buffer[3] == 0xDEu);
    CHECK(read_u32_le(buffer.data()) == 0xDEADBEEFu);
    CHECK(read_u32_be(buffer.data()) == 0xEFBEADDEu);

    write_u32_be(buffer.data(), 0xDEADBEEFu);
    CHECK(buffer[0] == 0xDEu && buffer[3] == 0xEFu);
    CHECK(read_u32_be(buffer.data()) == 0xDEADBEEFu);

    write_u64_le(buffer.data(), 0x0123456789ABCDEFull);
    CHECK(buffer[0] == 0xEFu && buffer[7] == 0x01u);
    CHECK(read_u64_le(buffer.data()) == 0x0123456789ABCDEFull);
    write_u64_be(buffer.data(), 0x0123456789ABCDEFull);
    CHECK(buffer[0] == 0x01u && buffer[7] == 0xEFu);
    CHECK(read_u64_be(buffer.data()) == 0x0123456789ABCDEFull);

    write_u16_le(buffer.data(), 0x1234u);
    CHECK(buffer[0] == 0x34u && buffer[1] == 0x12u);
    CHECK(read_u16_le(buffer.data()) == 0x1234u);
    write_u16_be(buffer.data(), 0x1234u);
    CHECK(buffer[0] == 0x12u && read_u16_be(buffer.data()) == 0x1234u);
}

TEST_CASE(endian_checked_span_reads_and_i24) {
    const std::array<u8, 3> shorty{0x34, 0x12, 0x78};
    const auto u16le = read_u16_le_span(shorty);
    REQUIRE(u16le.has_value());
    CHECK(*u16le == 0x1234u);
    CHECK(!read_u32_le_span(shorty).has_value());
    CHECK(read_u32_be_span(shorty) == std::nullopt);
    CHECK(!read_u64_le_span(shorty).has_value());

    std::array<u8, 3> sample{};
    write_i24_le(sample.data(), -1);
    CHECK(sample[0] == 0xFFu && sample[1] == 0xFFu && sample[2] == 0xFFu);
    CHECK(read_i24_le(sample.data()) == -1);
    write_i24_le(sample.data(), -8388608);
    CHECK(read_i24_le(sample.data()) == -8388608);
    write_i24_be(sample.data(), 8388607);
    CHECK(sample[0] == 0x7Fu && sample[2] == 0xFFu);
    CHECK(read_i24_be(sample.data()) == 8388607);
    write_i24_be(sample.data(), -8388608);
    CHECK(read_i24_be(sample.data()) == -8388608);
    const auto checked = read_i24_be_span(sample);
    REQUIRE(checked.has_value());
    CHECK(*checked == -8388608);
}

TEST_CASE(endian_reverse_bytes) {
    std::array<u8, 5> data{1, 2, 3, 4, 5};
    reverse_bytes(data);
    CHECK(data[0] == 5 && data[2] == 3 && data[4] == 1);
    reverse_bytes(data);
    CHECK(data[0] == 1 && data[4] == 5);
    std::array<u8, 1> single{9};
    reverse_bytes(single);
    CHECK(single[0] == 9);
    std::array<u8, 0> empty{};
    reverse_bytes(empty);
}

} // namespace test_endian

// ==== bits (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_bits {

namespace {

using namespace whale;
using namespace whale::bits;

} // namespace

TEST_CASE(bits_set_clear_toggle_and_bounds) {
    BitSet bits(10);
    CHECK(bits.size() == 10);
    CHECK(bits.none());
    bits.set(3);
    bits.set(9);
    CHECK(bits.get(3));
    CHECK(bits.get(9));
    CHECK(!bits.get(4));
    CHECK(bits.count() == 2);
    CHECK(bits.any());
    CHECK(!bits.all());

    bits.clear_bit(3);
    CHECK(!bits.get(3));
    bits.toggle(4);
    CHECK(bits.get(4));
    bits.toggle(4);
    CHECK(!bits.get(4));

    // Out of range reads false, writes are ignored.
    CHECK(!bits.get(1000));
    bits.set(1000);
    bits.toggle(1000);
    CHECK(bits.count() == 1);
    CHECK(bits.words().size() == 1);
}

TEST_CASE(bits_resize_preserves_and_fills) {
    BitSet bits(4);
    bits.set(1);
    bits.set(3);
    bits.resize(8);
    CHECK(bits.get(1) && bits.get(3));
    CHECK(bits.count() == 2);
    // Fill applies only to newly added bits: same-size resize changes nothing.
    bits.resize(8, true);
    CHECK(bits.count() == 2);
    bits.resize(2);
    CHECK(bits.size() == 2);
    CHECK(bits.count() == 1); // only bit 1 survives the shrink
    CHECK(!bits.get(3));
    bits.resize(6, true); // regrow filled from bit 2 up: bits 1..5 set
    CHECK(bits.count() == 5);
    CHECK(!bits.get(0));
}

TEST_CASE(bits_word_boundaries_and_masks) {
    BitSet bits(130);
    bits.set(0);
    bits.set(63);
    bits.set(64);
    bits.set(129);
    CHECK(bits.count() == 4);
    CHECK(bits.words().size() == 3);
    // Padding bits in the last word stay zero after flip_all.
    bits.flip_all();
    CHECK(bits.count() == 130 - 4);
    CHECK(!bits.get(0));
    CHECK(bits.get(1));
    bits.flip_all();
    CHECK(bits.count() == 4);
    // all() on a partial word: growing with fill sets every new bit.
    BitSet full;
    full.resize(65, true);
    CHECK(full.all());
}

TEST_CASE(bits_set_algebra) {
    BitSet a(8);
    a.set(1);
    a.set(3);
    a.set(5);
    BitSet b(8);
    b.set(3);
    b.set(4);
    b.set(5);

    BitSet inter = a;
    inter &= b;
    CHECK(inter.count() == 2);
    CHECK(inter.get(3) && inter.get(5) && !inter.get(1));

    BitSet uni = a;
    uni |= b;
    CHECK(uni.count() == 4);
    CHECK(uni.get(1) && uni.get(3) && uni.get(4) && uni.get(5));

    BitSet sym = a;
    sym ^= b;
    CHECK(sym.count() == 2);
    CHECK(sym.get(1) && sym.get(4) && !sym.get(3));

    // Differing sizes: ops work on the overlap, lhs size kept.
    BitSet small(4);
    small.set(1);
    small.set(3);
    BitSet wide = small;
    wide |= a; // a has bit 5 set beyond small's size: stays out (size kept)
    CHECK(wide.size() == 4);
    CHECK(wide.count() == 2);
    BitSet clipped = a;
    clipped &= small;
    CHECK(clipped.get(1) && clipped.get(3));
    CHECK(!clipped.get(5));
}

TEST_CASE(bits_equality_and_clear) {
    BitSet a(70);
    BitSet b(70);
    CHECK(a == b);
    a.set(69);
    CHECK(a != b);
    b.set(69);
    CHECK(a == b);
    b.set(0);
    CHECK(a != b);
    a.clear_all();
    CHECK(a.none());
    CHECK(a.size() == 70);
    // Different sizes with same bits are unequal.
    BitSet c(8);
    c.set(1);
    BitSet d(16);
    d.set(1);
    CHECK(c != d);
}

} // namespace test_bits

// ==== swatch (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_swatch {


namespace {

using namespace whale;
using namespace whale::swatch;

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

bool bytes_eq(const Rgba8& color, u8 r, u8 g, u8 b, u8 a = 255) {
    return color.r == r && color.g == g && color.b == b && color.a == a;
}

} // namespace

TEST_CASE(swatch_quantize_round_unorm) {
    CHECK(bytes_eq(quantize_round(Vec3{0, 0, 0}), 0, 0, 0));
    CHECK(bytes_eq(quantize_round(Vec3{1, 1, 1}), 255, 255, 255));
    CHECK(bytes_eq(quantize_round(Vec3{0.5f, 0.5f, 0.5f}), 128, 128, 128)); // round half up
    CHECK(bytes_eq(quantize_round(Vec3{0.1f, 0.25f, 2.0f}, 0.5f), 26, 64, 255, 128));
    // Clamps and NaNs.
    CHECK(bytes_eq(quantize_round(Vec3{-1.0f, std::numeric_limits<f32>::quiet_NaN(), 0.5f}), 0, 0,
                   128));
}

TEST_CASE(swatch_srgb_decode_and_encode) {
    // 128 sRGB byte decodes to the well-known 0.2158605 linear value.
    const Vec3 linear = decode_srgb(Rgba8{128, 128, 128, 255});
    CHECK_NEAR(linear.x, 0.2158605, 1e-6);
    check_near_vec(decode_srgb(Rgba8{255, 255, 255, 255}), Vec3{1, 1, 1}, 1e-7f);
    check_near_vec(decode_srgb(Rgba8{0, 0, 0, 255}), Vec3{0, 0, 0}, 1e-7f);
    // from_linear_srgb inverts decode within one byte step.
    CHECK(bytes_eq(from_linear_srgb(Vec3{0.2158605f, 0.5f, 1.0f}), 128, 188, 255));
    CHECK(bytes_eq(from_linear_srgb(Vec3{0, 0, 0}), 0, 0, 0));
    // Round trip across the byte range stays within one step.
    for (const u8 byte : {0, 1, 17, 64, 128, 200, 254, 255}) {
        const Rgba8 original{byte, byte, byte, 255};
        CHECK(from_linear_srgb(decode_srgb(original)) == original);
    }
    // Reinterpret ignores gamma entirely.
    check_near_vec(reinterpret_linear(Rgba8{128, 64, 255, 255}), Vec3{128.0f / 255.0f, 64.0f / 255.0f, 1.0f},
                   1e-7f);
}

TEST_CASE(swatch_hsv_anchors_and_round_trip) {
    const Hsv red = to_hsv(Rgba8{255, 0, 0, 255});
    CHECK_NEAR(red.hue, 0.0, 1e-9);
    CHECK_NEAR(red.saturation, 1.0, 1e-9);
    CHECK_NEAR(red.value, 1.0, 1e-9);
    CHECK_NEAR(to_hsv(Rgba8{0, 255, 0, 255}).hue, 120.0, 1e-9);
    CHECK_NEAR(to_hsv(Rgba8{0, 0, 255, 255}).hue, 240.0, 1e-9);
    CHECK_NEAR(to_hsv(Rgba8{128, 128, 128, 255}).saturation, 0.0, 1e-9);
    CHECK_NEAR(to_hsv(Rgba8{128, 128, 128, 255}).value, 128.0 / 255.0, 1e-9);
    CHECK_NEAR(to_hsv(Rgba8{0, 0, 0, 255}).value, 0.0, 1e-9);

    CHECK(bytes_eq(from_hsv(Hsv{0.0, 1.0, 1.0}), 255, 0, 0));
    CHECK(bytes_eq(from_hsv(Hsv{120.0, 1.0, 1.0}), 0, 255, 0));
    CHECK(bytes_eq(from_hsv(Hsv{240.0, 1.0, 1.0}), 0, 0, 255));
    CHECK(bytes_eq(from_hsv(Hsv{999.0, 1.0, 1.0}), from_hsv(Hsv{279.0, 1.0, 1.0}).r,
                   from_hsv(Hsv{279.0, 1.0, 1.0}).g, from_hsv(Hsv{279.0, 1.0, 1.0}).b));

    const Rgba8 samples[] = {Rgba8{12, 200, 90, 255}, Rgba8{250, 128, 3, 255}, Rgba8{77, 77, 200, 255}};
    for (const Rgba8& sample : samples) {
        CHECK(from_hsv(to_hsv(sample)) == sample);
    }
}

TEST_CASE(swatch_distinct_colors_and_packing) {
    // Seed 0 spins hue 0 -> saturated red at full saturation/value.
    CHECK(bytes_eq(distinct_color(0), 255, 0, 0));
    // Seed 1 hue = 1.618... * 180 = 291.24 degrees: blue-violet quadrant.
    const Rgba8 one = distinct_color(1);
    CHECK(one.b == 255 && one.r > 100 && one.g == 0);
    // Seeds 0..7 all distinct and deterministic.
    Rgba8 seen[8];
    for (int i = 0; i < 8; ++i) {
        seen[i] = distinct_color(i);
        CHECK(seen[i] == distinct_color(i));
        for (int j = 0; j < i; ++j) {
            CHECK(seen[i] != seen[j]);
        }
    }
    // Packing round trips and layout is r<<24|g<<16|b<<8|a.
    CHECK(pack(Rgba8{0x12, 0x34, 0x56, 0x78}) == 0x12345678u);
    CHECK((unpack(0x12345678u) == Rgba8{0x12, 0x34, 0x56, 0x78}));
    CHECK((unpack(pack(Rgba8{9, 8, 7, 6})) == Rgba8{9, 8, 7, 6}));
}

TEST_CASE(swatch_lerp_bytes) {
    CHECK((lerp(Rgba8{0, 0, 0, 0}, Rgba8{255, 255, 255, 255}, 0.0) == Rgba8{0, 0, 0, 0}));
    CHECK((lerp(Rgba8{0, 0, 0, 0}, Rgba8{255, 255, 255, 255}, 1.0) == Rgba8{255, 255, 255, 255}));
    CHECK((lerp(Rgba8{0, 0, 0, 0}, Rgba8{255, 255, 255, 255}, 0.5) == Rgba8{128, 128, 128, 128}));
    // t clamps.
    CHECK((lerp(Rgba8{10, 20, 30, 40}, Rgba8{200, 210, 220, 230}, -1.0) == Rgba8{10, 20, 30, 40}));
    CHECK((lerp(Rgba8{10, 20, 30, 40}, Rgba8{200, 210, 220, 230}, 2.0) == Rgba8{200, 210, 220, 230}));
}

} // namespace test_swatch

// ==== bezier (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_bezier {


namespace {

using namespace whale;

void check_near_vec3(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

void check_near_vec2(const Vec2& actual, const Vec2& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
}

} // namespace

TEST_CASE(bezier_endpoints_and_midpoint) {
    const Vec3 p0{0, 0, 0};
    const Vec3 p1{0, 2, 0};
    const Vec3 p2{4, 2, 0};
    const Vec3 p3{4, 0, 0};
    check_near_vec3(bezier::cubic_point(p0, p1, p2, p3, 0.0f), p0, 1e-7f);
    check_near_vec3(bezier::cubic_point(p0, p1, p2, p3, 1.0f), p3, 1e-7f);
    // Symmetric arch: t=0.5 -> (2, 1.5, 0) by de Casteljau.
    check_near_vec3(bezier::cubic_point(p0, p1, p2, p3, 0.5f), Vec3{2.0f, 1.5f, 0}, 1e-6f);
    // t clamps.
    check_near_vec3(bezier::cubic_point(p0, p1, p2, p3, -2.0f), p0, 1e-7f);
    check_near_vec3(bezier::cubic_point(p0, p1, p2, p3, 5.0f), p3, 1e-7f);
    // Independent Bernstein-basis evaluation agrees.
    const f32 t = 0.3f;
    const f32 u = 1.0f - t;
    const Vec3 bernstein = p0 * (u * u * u) + p1 * (3.0f * u * u * t) + p2 * (3.0f * u * t * t) +
                           p3 * (t * t * t);
    check_near_vec3(bezier::cubic_point(p0, p1, p2, p3, t), bernstein, 1e-6f);
}

TEST_CASE(bezier_tangents) {
    const Vec3 p0{0, 0, 0};
    const Vec3 p1{1, 0, 0};
    const Vec3 p2{1, 1, 0};
    const Vec3 p3{1, 1, 0};
    // Endpoint tangents point along the first/last control legs (x3).
    check_near_vec3(bezier::cubic_tangent(p0, p1, p2, p3, 0.0f), Vec3{3, 0, 0}, 1e-7f);
    check_near_vec3(bezier::cubic_tangent(p0, p1, p2, p3, 1.0f), Vec3{0, 0, 0}, 1e-7f);
    // Numerical derivative matches the analytic tangent.
    const f32 t = 0.4f;
    const f32 eps = 1e-4f;
    const Vec3 numeric = (bezier::cubic_point(p0, p1, p2, p3, t + eps) -
                          bezier::cubic_point(p0, p1, p2, p3, t - eps)) *
                         (0.5f / eps);
    check_near_vec3(bezier::cubic_tangent(p0, p1, p2, p3, t), numeric, 1e-3f);
}

TEST_CASE(bezier_quadratic) {
    const Vec2 p0{0, 0};
    const Vec2 p1{2, 4};
    const Vec2 p2{4, 0};
    check_near_vec2(bezier::quadratic_point(p0, p1, p2, 0.0f), p0, 1e-7f);
    check_near_vec2(bezier::quadratic_point(p0, p1, p2, 1.0f), p2, 1e-7f);
    check_near_vec2(bezier::quadratic_point(p0, p1, p2, 0.5f), Vec2{2, 2}, 1e-7f);
    check_near_vec2(bezier::quadratic_tangent(p0, p1, p2, 0.0f), Vec2{4, 8}, 1e-7f);
    check_near_vec2(bezier::quadratic_tangent(p0, p1, p2, 1.0f), Vec2{4, -8}, 1e-7f);
}

TEST_CASE(bezier_subdivision_retraces_the_curve) {
    const Vec3 p0{0, 0, 0};
    const Vec3 p1{1, 3, 0};
    const Vec3 p2{4, -1, 2};
    const Vec3 p3{5, 1, 0};
    const f32 t = 0.35f;
    const auto [left, right] = bezier::subdivide_cubic(p0, p1, p2, p3, t);
    const Vec3 at_split = bezier::cubic_point(p0, p1, p2, p3, t);
    check_near_vec3(left[3], at_split, 1e-7f);
    check_near_vec3(right[0], at_split, 1e-7f);
    check_near_vec3(left[0], p0, 1e-7f);
    check_near_vec3(right[3], p3, 1e-7f);
    // Left half at its own t=1 lands on the split; left at its mid
    // matches the original at t/2.
    check_near_vec3(bezier::cubic_point(left[0], left[1], left[2], left[3], 1.0f), at_split, 1e-7f);
    check_near_vec3(bezier::cubic_point(left[0], left[1], left[2], left[3], 0.5f),
                    bezier::cubic_point(p0, p1, p2, p3, t * 0.5f), 1e-6f);
    check_near_vec3(bezier::cubic_point(right[0], right[1], right[2], right[3], 0.5f),
                    bezier::cubic_point(p0, p1, p2, p3, t + (1.0f - t) * 0.5f), 1e-6f);
}

TEST_CASE(bezier_length_straight_and_curved) {
    // Straight control polygon: length is the endpoint distance.
    CHECK_NEAR(bezier::cubic_length(Vec3{0, 0, 0}, Vec3{1, 0, 0}, Vec3{2, 0, 0}, Vec3{3, 0, 0}),
               3.0, 1e-5);
    CHECK_NEAR(bezier::cubic_length(Vec3{1, 2, 3}, Vec3{1, 2, 3}, Vec3{1, 2, 3}, Vec3{1, 2, 3}), 0.0,
               1e-7);
    // A bowed curve is longer than its chord and converges with samples.
    const Vec3 p0{0, 0, 0};
    const Vec3 p1{0, 2, 0};
    const Vec3 p2{4, 2, 0};
    const Vec3 p3{4, 0, 0};
    const f32 coarse = bezier::cubic_length(p0, p1, p2, p3, 8);
    const f32 fine = bezier::cubic_length(p0, p1, p2, p3, 256);
    CHECK(fine > 4.0f);
    CHECK(std::abs(coarse - fine) < 0.05f);
    // Vec2 instantiation works too.
    CHECK_NEAR(bezier::cubic_length(Vec2{0, 0}, Vec2{1, 0}, Vec2{2, 0}, Vec2{3, 0}), 3.0, 1e-5);
}

} // namespace test_bezier

// ==== dualquat (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_dualquat {


namespace {

using namespace whale;
using namespace whale::dualquat;

bool near(f32 a, f32 b, f32 tol = 1e-5f) { return std::abs(a - b) <= tol; }

bool vec_near(const Vec3& a, const Vec3& b, f32 tol = 1e-5f) {
    return near(a.x, b.x, tol) && near(a.y, b.y, tol) && near(a.z, b.z, tol);
}

bool same_rotation(const Quat& a, const Quat& b) { return std::abs(a.dot(b)) > 1.0f - 1e-5f; }

bool quat_near_zero(const Quat& q) {
    return near(q.x, 0.0f) && near(q.y, 0.0f) && near(q.z, 0.0f) && near(q.w, 0.0f);
}

} // namespace

TEST_CASE(dualquat_identity_extraction) {
    const DualQuat id = DualQuat::identity();
    CHECK(vec_near(id.translation(), Vec3{0.0f, 0.0f, 0.0f}));
    CHECK(same_rotation(id.rotation(), Quat::identity()));
    CHECK(vec_near(id.transform_point(Vec3{1.0f, 2.0f, 3.0f}), Vec3{1.0f, 2.0f, 3.0f}));
}

TEST_CASE(dualquat_from_transform_roundtrip) {
    const Quat yaw90 = Quat::from_axis_angle(Vec3::unit_y(), kHalfPi);
    const Transform source{Vec3{2.0f, 4.0f, -6.0f}, yaw90, Vec3{1.0f, 1.0f, 1.0f}};
    const DualQuat dq = DualQuat::from_transform(source);
    CHECK(vec_near(dq.translation(), source.position, 1e-4f));
    CHECK(same_rotation(dq.rotation(), yaw90));

    const Transform back = dq.to_transform();
    CHECK(vec_near(back.position, source.position, 1e-4f));
    CHECK(same_rotation(back.rotation, yaw90));
    CHECK(vec_near(back.scale, Vec3{1.0f, 1.0f, 1.0f}));

    // transform_point agrees with the Transform's own application.
    const Vec3 point{1.0f, -2.0f, 0.5f};
    CHECK(vec_near(dq.transform_point(point), source.transform_point(point), 1e-4f));
}

TEST_CASE(dualquat_product_composes_transforms) {
    const DualQuat outer = DualQuat::from_rotation_translation(
        Quat::from_axis_angle(Vec3::unit_z(), 0.7f), Vec3{1.0f, 2.0f, 3.0f});
    const DualQuat inner = DualQuat::from_rotation_translation(
        Quat::from_axis_angle(Vec3::unit_x(), -0.4f), Vec3{-2.0f, 0.5f, 1.0f});
    const DualQuat composed = outer * inner;

    const Vec3 point{0.25f, -1.5f, 2.0f};
    const Vec3 sequential = outer.transform_point(inner.transform_point(point));
    CHECK(vec_near(composed.transform_point(point), sequential, 1e-4f));

    // Adding the zero dual quat changes nothing. (Adding the
    // multiplicative identity would alter the real part: dual
    // quaternion addition is componentwise, not composition.)
    const DualQuat zero_dq{Quat{0.0f, 0.0f, 0.0f, 0.0f}, Quat{0.0f, 0.0f, 0.0f, 0.0f}};
    CHECK(vec_near((composed + zero_dq).translation(), composed.translation(), 1e-5f));
}

TEST_CASE(dualquat_normalized_and_unit) {
    const DualQuat base = DualQuat::from_rotation_translation(
        Quat::from_axis_angle(Vec3::unit_y(), 1.1f), Vec3{3.0f, -1.0f, 2.0f});
    const DualQuat dq = base * 3.5f;
    const DualQuat scaled_back = dq.normalized(); // engine parity: 1/|real|
    CHECK(near(scaled_back.real.length(), 1.0f, 1e-5f));
    // Extraction is quadratic in the common scale, so compare
    // against the unscaled original, not the scaled dual quat.
    CHECK(vec_near(scaled_back.translation(), base.translation(), 1e-4f));

    // Pollute dual with a component parallel to real, then clean.
    DualQuat polluted = scaled_back;
    polluted.dual = Quat{polluted.dual.x + polluted.real.x * 0.75f,
                         polluted.dual.y + polluted.real.y * 0.75f,
                         polluted.dual.z + polluted.real.z * 0.75f,
                         polluted.dual.w + polluted.real.w * 0.75f};
    CHECK(std::abs(polluted.real.dot(polluted.dual)) > 0.1f);
    const DualQuat unit = polluted.normalized_unit();
    CHECK(near(unit.real.dot(unit.dual), 0.0f, 1e-5f));
    // Removing the parallel part leaves the translation intact.
    CHECK(vec_near(unit.translation(), scaled_back.translation(), 1e-4f));

    // Zero real part guards to identity.
    const DualQuat degenerate{Quat{0.0f, 0.0f, 0.0f, 0.0f}, Quat{1.0f, 2.0f, 3.0f, 4.0f}};
    const DualQuat recovered = degenerate.normalized();
    CHECK(same_rotation(recovered.rotation(), Quat::identity()));
    CHECK(vec_near(recovered.translation(), Vec3{0.0f, 0.0f, 0.0f}));
}

TEST_CASE(dualquat_inverse_and_conjugate) {
    const DualQuat dq = DualQuat::from_rotation_translation(
        Quat::from_axis_angle(Vec3::unit_x(), -0.9f), Vec3{-1.0f, 5.0f, 2.0f})
                            .normalized_unit();

    const DualQuat product = dq * dq.inverse();
    CHECK(same_rotation(product.real, Quat::identity()));
    CHECK(product.real.w > 0.0f); // exact identity, not its negation
    CHECK(quat_near_zero(product.dual));

    // For a unit dual quat, inverse is the conjugate.
    const DualQuat conj = dq.conjugate();
    const DualQuat inv = dq.inverse();
    CHECK(near(conj.real.x, inv.real.x, 1e-5f) && near(conj.real.y, inv.real.y, 1e-5f) &&
          near(conj.real.z, inv.real.z, 1e-5f) && near(conj.real.w, inv.real.w, 1e-5f));
    CHECK(near(conj.dual.x, inv.dual.x, 1e-5f) && near(conj.dual.w, inv.dual.w, 1e-5f));

    // Point roundtrip through inverse.
    const Vec3 point{2.0f, -3.0f, 0.75f};
    const Vec3 back = dq.inverse().transform_point(dq.transform_point(point));
    CHECK(vec_near(back, point, 1e-4f));

    // General inverse also works on a scaled (non-unit) dual quat.
    const DualQuat scaled = dq * 2.5f;
    const DualQuat scaled_product = scaled * scaled.inverse();
    CHECK(near(scaled_product.real.w, 1.0f, 1e-4f));
    CHECK(quat_near_zero(scaled_product.dual));
}

TEST_CASE(dualquat_pure_translation_and_rotation) {
    const DualQuat move = DualQuat::from_rotation_translation(Quat::identity(),
                                                              Vec3{4.0f, -2.0f, 0.0f});
    CHECK(vec_near(move.transform_point(Vec3{1.0f, 1.0f, 1.0f}), Vec3{5.0f, -1.0f, 1.0f}));

    const DualQuat spin = DualQuat::from_rotation_translation(
        Quat::from_axis_angle(Vec3::unit_z(), kHalfPi), Vec3{0.0f, 0.0f, 0.0f});
    CHECK(vec_near(spin.transform_point(Vec3::unit_x()), Vec3::unit_y(), 1e-5f));
}

TEST_CASE(dualquat_lerp_normalized_midpoints) {
    const DualQuat pure_shift = DualQuat::from_rotation_translation(Quat::identity(),
                                                                    Vec3{8.0f, 0.0f, 0.0f});
    const DualQuat halfway_shift = lerp_normalized(DualQuat::identity(), pure_shift, 0.5f);
    CHECK(vec_near(halfway_shift.translation(), Vec3{4.0f, 0.0f, 0.0f}, 1e-4f));

    const DualQuat quarter_turn = DualQuat::from_rotation_translation(
        Quat::from_axis_angle(Vec3::unit_z(), kHalfPi), Vec3{0.0f, 0.0f, 0.0f});
    const DualQuat halfway_spin = lerp_normalized(DualQuat::identity(), quarter_turn, 0.5f);
    const f32 root_half = std::sqrt(0.5f);
    CHECK(vec_near(halfway_spin.transform_point(Vec3::unit_x()),
                   Vec3{root_half, root_half, 0.0f}, 1e-4f));

    // Endpoints are reproduced (up to the q/-q sign freedom).
    const DualQuat end = lerp_normalized(DualQuat::identity(), quarter_turn, 1.0f);
    CHECK(same_rotation(end.rotation(), quarter_turn.rotation()));
}

} // namespace test_dualquat

// ==== quatops (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_quatops {


namespace {

using namespace whale;
using namespace whale::quatops;

constexpr f32 kPiF = 3.14159265358979323846f;

void check_near_vec3(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

void check_same_rotation(const Quat& a, const Quat& b, f32 epsilon) {
    CHECK_NEAR(std::abs(a.normalized().dot(b.normalized())), 1.0f, epsilon);
}

} // namespace

TEST_CASE(quatops_inverse_undoes_rotation) {
    const Quat q = Quat::from_axis_angle(Vec3{0.3f, 0.8f, -0.52f}, 1.1f);
    const Quat inv = inverse_quat(q);
    const Vec3 probe{1.0f, -2.0f, 0.5f};
    check_near_vec3(inv.rotate(q.rotate(probe)), probe, 1e-5f);
    check_near_vec3(q.rotate(inv.rotate(probe)), probe, 1e-5f);
    check_same_rotation(q * inv, Quat::identity(), 1e-5f);
    // Non-unit input: inverse still lands on the true inverse.
    const Quat scaled{2.0f * q.x, 2.0f * q.y, 2.0f * q.z, 2.0f * q.w};
    check_near_vec3(inverse_quat(scaled).rotate(q.rotate(probe)), probe, 1e-5f);
    // Zero quaternion reads as identity.
    check_same_rotation(inverse_quat(Quat{0, 0, 0, 0}), Quat::identity(), 0.0f);
}

TEST_CASE(quatops_rotated_axes) {
    const Quat identity = Quat::identity();
    check_near_vec3(axis_x(identity), Vec3::unit_x(), 0.0f);
    check_near_vec3(forward_vector(identity), Vec3::unit_x(), 0.0f);
    // +90 degrees about Y: X -> -Z, Z -> X.
    const Quat yaw = Quat::from_axis_angle(Vec3::unit_y(), 0.5f * kPiF);
    check_near_vec3(axis_x(yaw), Vec3{0, 0, -1}, 1e-5f);
    check_near_vec3(axis_z(yaw), Vec3{1, 0, 0}, 1e-5f);
    check_near_vec3(axis_y(yaw), Vec3::unit_y(), 1e-5f);
    check_near_vec3(up_vector(yaw), axis_z(yaw), 0.0f);
    check_near_vec3(right_vector(yaw), axis_y(yaw), 0.0f);
}

TEST_CASE(quatops_axis_angle_extraction) {
    const Quat q = Quat::from_axis_angle(Vec3{0, 0, 1}, 0.7f);
    check_near_vec3(rotation_axis(q), Vec3{0, 0, 1}, 1e-5f);
    CHECK_NEAR(rotation_angle(q), 0.7f, 1e-5f);
    const AxisAngle aa = axis_angle(q);
    check_near_vec3(aa.axis, Vec3{0, 0, 1}, 1e-5f);
    CHECK_NEAR(aa.angle_radians, 0.7f, 1e-5f);
    // Round trip: axis-angle rebuilds the rotation.
    check_same_rotation(Quat::from_axis_angle(aa.axis, aa.angle_radians), q, 1e-5f);

    // Identity has no axis: +X fallback, zero angle.
    check_near_vec3(rotation_axis(Quat::identity()), Vec3::unit_x(), 0.0f);
    CHECK_NEAR(rotation_angle(Quat::identity()), 0.0f, 0.0f);
    // Sign-flipped quaternion (same rotation) reports the same pair.
    const Quat negated{-q.x, -q.y, -q.z, -q.w};
    CHECK_NEAR(rotation_angle(negated), 0.7f, 1e-5f);
    check_near_vec3(rotation_axis(negated), Vec3{0, 0, 1}, 1e-5f);
    // 270 degrees about Z reports as 90 degrees about -Z.
    const Quat long_way = Quat::from_axis_angle(Vec3{0, 0, 1}, 1.5f * kPiF);
    CHECK_NEAR(rotation_angle(long_way), 0.5f * kPiF, 1e-4f);
    check_near_vec3(rotation_axis(long_way), Vec3{0, 0, -1}, 1e-4f);
}

TEST_CASE(quatops_angular_distance_and_error) {
    const Quat identity = Quat::identity();
    const Quat yaw90 = Quat::from_axis_angle(Vec3::unit_y(), 0.5f * kPiF);
    const Quat yaw180 = Quat::from_axis_angle(Vec3::unit_y(), kPiF);
    CHECK_NEAR(angular_distance(identity, identity), 0.0f, 1e-6f);
    CHECK_NEAR(angular_distance(identity, yaw90), 0.5f * kPiF, 1e-4f);
    CHECK_NEAR(angular_distance(identity, yaw180), kPiF, 1e-4f);
    CHECK_NEAR(angular_distance(yaw90, identity), 0.5f * kPiF, 1e-4f);
    // -q is the same rotation: distance stays 0.
    const Quat negated{-yaw90.x, -yaw90.y, -yaw90.z, -yaw90.w};
    CHECK_NEAR(angular_distance(yaw90, negated), 0.0f, 1e-5f);

    CHECK_NEAR(error_measure(identity, identity), 0.0f, 0.0f);
    CHECK_NEAR(error_measure(yaw90, negated), 0.0f, 1e-5f);
    CHECK_NEAR(error_measure(identity, yaw180), 0.5f, 1e-4f);
    CHECK_NEAR(error_measure(identity, yaw90), 0.25f, 1e-4f);
}

TEST_CASE(quatops_rotation_between_directions) {
    const Vec3 x_axis = Vec3::unit_x();
    const Vec3 y_axis = Vec3::unit_y();
    const Quat to_y = rotation_between(x_axis, y_axis);
    check_near_vec3(to_y.rotate(x_axis), y_axis, 1e-5f);
    CHECK_NEAR(rotation_angle(to_y), 0.5f * kPiF, 1e-4f);

    // Lengths are ignored.
    const Quat scaled = rotation_between(Vec3{5, 0, 0}, Vec3{0, -0.25f, 0});
    check_near_vec3(scaled.rotate(x_axis), Vec3{0, -1, 0}, 1e-5f);
    check_near_vec3(rotation_between_normals(x_axis, y_axis).rotate(x_axis), y_axis, 1e-5f);

    // Same direction: identity.
    check_same_rotation(rotation_between(Vec3{1, 2, 3}, Vec3{2, 4, 6}), Quat::identity(), 1e-5f);
    // Zero direction: identity.
    check_same_rotation(rotation_between(Vec3{0, 0, 0}, y_axis), Quat::identity(), 0.0f);
    check_same_rotation(rotation_between(x_axis, Vec3{0, 0, 0}), Quat::identity(), 0.0f);

    // Opposite directions: 180 degrees, and it really flips the vector.
    const Quat flip = rotation_between(x_axis, Vec3{-1, 0, 0});
    check_near_vec3(flip.rotate(x_axis), Vec3{-1, 0, 0}, 1e-5f);
    CHECK_NEAR(rotation_angle(flip), kPiF, 1e-4f);
    const Quat flip_diag = rotation_between(Vec3{1, 1, 0}, Vec3{-2, -2, 0});
    const Vec3 diag = normalize(Vec3{1, 1, 0});
    check_near_vec3(flip_diag.rotate(diag), Vec3{-diag.x, -diag.y, 0}, 1e-5f);
    // Non-finite input reads as a zero direction -> identity.
    const Quat nan_q =
        rotation_between(Vec3{std::numeric_limits<f32>::quiet_NaN(), 0, 0}, y_axis);
    check_same_rotation(nan_q, Quat::identity(), 0.0f);
}

TEST_CASE(quatops_log_exp_and_rotation_vector) {
    const Quat q = Quat::from_axis_angle(Vec3{0.2f, 0.9f, -0.39f}, 0.9f);
    const Quat logged = log_quat(q);
    CHECK_NEAR(logged.w, 0.0f, 0.0f);
    check_same_rotation(exp_quat(logged), q, 1e-5f);

    const Vec3 rv = to_rotation_vector(q);
    CHECK_NEAR(length(rv), 0.9f, 1e-4f);
    check_same_rotation(from_rotation_vector(rv), q, 1e-5f);

    // Identity logs to zero and back.
    check_near_vec3(to_rotation_vector(Quat::identity()), Vec3{0, 0, 0}, 0.0f);
    check_same_rotation(from_rotation_vector(Vec3{0, 0, 0}), Quat::identity(), 0.0f);
    // Small rotations: log/exp round-trips tightly.
    const Quat tiny = from_rotation_vector(Vec3{0.001f, -0.002f, 0.0015f});
    check_near_vec3(to_rotation_vector(tiny), Vec3{0.001f, -0.002f, 0.0015f}, 1e-6f);
    // exp of the zero quaternion is identity.
    check_same_rotation(exp_quat(Quat{0, 0, 0, 0}), Quat::identity(), 1e-6f);
}

} // namespace test_quatops

// ==== matops (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_matops {


namespace {

using namespace whale;
using namespace whale::matops;

constexpr f32 kHalfPi = 1.57079632679f;

void check_near_vec3(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

// Translation(10,0,0) * Rz(90deg) * Scale(2,3,4).
Mat4 trs_matrix() {
    return Mat4::translation(Vec3{10, 0, 0}) * Mat4::rotation_z(kHalfPi) *
           Mat4::scale(Vec3{2, 3, 4});
}

} // namespace

TEST_CASE(matops_determinants_and_trace) {
    CHECK_NEAR(determinant(Mat4::identity()), 1.0, 1e-12);
    CHECK_NEAR(rotation_determinant(Mat4::identity()), 1.0, 1e-12);
    CHECK_NEAR(trace(Mat4::identity()), 4.0, 1e-12);
    CHECK_NEAR(determinant(Mat4::zero()), 0.0, 0.0);

    const Mat4 scaled = Mat4::translation(Vec3{10, 0, 0}) * Mat4::scale(Vec3{2, 3, 4});
    CHECK_NEAR(determinant(scaled), 24.0, 1e-9);
    CHECK_NEAR(rotation_determinant(scaled), 24.0, 1e-9);
    CHECK_NEAR(trace(scaled), 2.0 + 3.0 + 4.0 + 1.0, 1e-9);

    const Mat4 rotated = Mat4::rotation_y(0.7f);
    CHECK_NEAR(rotation_determinant(rotated), 1.0, 1e-5);
    CHECK_NEAR(determinant(rotated), 1.0, 1e-5);
    CHECK_NEAR(trace(rotated), 2.0 + 2.0 * std::cos(0.7), 1e-5);

    // Mirror flips the determinant sign.
    const Mat4 mirrored = Mat4::scale(Vec3{-1, 1, 1});
    CHECK_NEAR(rotation_determinant(mirrored), -1.0, 1e-12);
    CHECK_NEAR(determinant(mirrored), -1.0, 1e-12);

    // Shear keeps determinant 1.
    Mat4 shear = Mat4::identity();
    shear(0, 1) = 1.0f;
    CHECK_NEAR(determinant(shear), 1.0, 1e-9);
}

TEST_CASE(matops_origin_and_translation_helpers) {
    const Mat4 m = trs_matrix();
    check_near_vec3(origin(m), Vec3{10, 0, 0}, 1e-6f);
    check_near_vec3(origin(with_origin(m, Vec3{1, 2, 3})), Vec3{1, 2, 3}, 0.0f);
    check_near_vec3(origin(without_translation(m)), Vec3{0, 0, 0}, 0.0f);
    check_near_vec3(origin(concat_translation(m, Vec3{0, 5, 0})), Vec3{10, 5, 0}, 1e-6f);
    check_near_vec3(origin(scale_translation(m, Vec3{2, 1, 1})), Vec3{20, 0, 0}, 1e-6f);
    // without_translation leaves the linear part alone.
    check_near_vec3(scaled_axis(without_translation(m), 2), Vec3{0, 0, 4}, 1e-5f);
}

TEST_CASE(matops_axes_accessors) {
    const Mat4 m = trs_matrix();
    check_near_vec3(scaled_axis(m, 0), Vec3{0, 2, 0}, 1e-5f);
    check_near_vec3(scaled_axis(m, 1), Vec3{-3, 0, 0}, 1e-5f);
    check_near_vec3(scaled_axis(m, 2), Vec3{0, 0, 4}, 1e-5f);
    check_near_vec3(scaled_axis(m, 3), scaled_axis(m, 0), 0.0f);   // wraps mod 3
    check_near_vec3(scaled_axis(m, -1), scaled_axis(m, 2), 0.0f);  // negative wraps
    check_near_vec3(unit_axis(m, 0), Vec3{0, 1, 0}, 1e-5f);
    check_near_vec3(unit_axis(m, 1), Vec3{-1, 0, 0}, 1e-5f);

    const std::array<Vec3, 3> scaled = scaled_axes(m);
    check_near_vec3(scaled[2], Vec3{0, 0, 4}, 1e-5f);
    const std::array<Vec3, 3> unit = unit_axes(m);
    check_near_vec3(unit[0], Vec3{0, 1, 0}, 1e-5f);
    CHECK_NEAR(std::sqrt(unit[1].x * unit[1].x + unit[1].y * unit[1].y + unit[1].z * unit[1].z),
               1.0f, 1e-5f);

    const Mat4 replaced = with_axis(m, 1, Vec3{9, 9, 9});
    check_near_vec3(scaled_axis(replaced, 1), Vec3{9, 9, 9}, 0.0f);
    check_near_vec3(scaled_axis(replaced, 0), scaled_axis(m, 0), 0.0f);
}

TEST_CASE(matops_scale_extraction_and_removal) {
    const Mat4 m = trs_matrix();
    check_near_vec3(scale_vector(m), Vec3{2, 3, 4}, 1e-5f);
    CHECK_NEAR(minimum_axis_scale(m), 2.0f, 1e-5f);
    CHECK_NEAR(maximum_axis_scale(m), 4.0f, 1e-5f);

    const Mat4 bare = without_scaling(m);
    check_near_vec3(scaled_axis(bare, 0), Vec3{0, 1, 0}, 1e-5f);
    check_near_vec3(scaled_axis(bare, 1), Vec3{-1, 0, 0}, 1e-5f);
    check_near_vec3(origin(bare), Vec3{10, 0, 0}, 1e-6f); // translation kept

    const ExtractedScaling extracted = extract_scaling(m);
    check_near_vec3(extracted.scale, Vec3{2, 3, 4}, 1e-5f);
    check_near_vec3(scale_vector(extracted.without_scale), Vec3{1, 1, 1}, 1e-5f);

    // Zero columns survive removal unchanged.
    const Mat4 flat =
        Mat4::translation(Vec3{1, 2, 3}) * Mat4::scale(Vec3{0, 3, 4});
    check_near_vec3(scaled_axis(without_scaling(flat), 0), Vec3{0, 0, 0}, 0.0f);
    check_near_vec3(scaled_axis(without_scaling(flat), 1), Vec3{0, 1, 0}, 1e-6f);
    CHECK_NEAR(minimum_axis_scale(flat), 0.0f, 0.0f);
    CHECK_NEAR(maximum_axis_scale(flat), 4.0f, 1e-6f);
}

TEST_CASE(matops_finite_sanitizing) {
    Mat4 dirty = Mat4::identity();
    dirty.m[5] = std::numeric_limits<f32>::quiet_NaN();
    CHECK(!is_finite_matrix(dirty));
    CHECK(is_finite_matrix(Mat4::identity()));
    const Mat4 cleaned = sanitized(dirty);
    CHECK(is_finite_matrix(cleaned));
    CHECK_NEAR(cleaned.m[5], 0.0f, 0.0f);
    // Determinant of the sanitized matrix is still computable.
    CHECK_NEAR(determinant(cleaned), 0.0, 1e-12);
}

} // namespace test_matops

// ==== matbuild (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_matbuild {


namespace {

using namespace whale;
using namespace whale::matbuild;

constexpr f32 kHalfPiF = 1.57079632679f;

void check_near_vec3(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

bool mats_near(const Mat4& a, const Mat4& b, f32 epsilon) {
    for (int i = 0; i < 16; ++i) {
        if (std::abs(a.m[i] - b.m[i]) > epsilon) {
            return false;
        }
    }
    return true;
}

} // namespace

TEST_CASE(matbuild_rotation_about_point) {
    const Vec3 pivot{10, 0, 0};
    const Mat4 m = rotation_about_point(Quat::from_axis_angle(Vec3::unit_y(), kHalfPiF), pivot);
    check_near_vec3(m.transform_point(pivot), pivot, 1e-6f); // pivot is fixed
    // +90deg about Y sends +X offset to -Z.
    check_near_vec3(m.transform_point(Vec3{11, 0, 0}), Vec3{10, 0, -1}, 1e-5f);
    check_near_vec3(m.transform_point(Vec3{10, 2, 0}), Vec3{10, 2, 0}, 1e-6f);

    const Mat4 by_axis = rotation_about_axis_point(Vec3::unit_y(), kHalfPi, pivot);
    CHECK(mats_near(by_axis, m, 1e-6f));

    // Zero-angle rotation is the identity everywhere.
    const Mat4 identity_case =
        rotation_about_point(Quat::identity(), Vec3{5, 5, 5});
    CHECK(mats_near(identity_case, Mat4::identity(), 1e-6f));
}

TEST_CASE(matbuild_inverse_rotation) {
    const Quat q = Quat::from_axis_angle(Vec3{0.2f, 0.9f, -0.39f}, 0.9f);
    const Mat4 inverse_m = inverse_rotation(q);
    const Mat4 forward = q.to_mat4();
    const Vec3 probe{1.0f, -2.0f, 0.5f};
    check_near_vec3(inverse_m.transform_direction(forward.transform_direction(probe)), probe,
                    1e-5f);
    // Inverse rotation is the transpose of the rotation matrix.
    CHECK(mats_near(inverse_m, forward.transposed(), 1e-6f));
    CHECK_NEAR(matops::rotation_determinant(inverse_m), 1.0, 1e-5);
    // Zero quaternion reads as identity rotation.
    CHECK(mats_near(inverse_rotation(Quat{0, 0, 0, 0}), Mat4::identity(), 0.0f));
}

TEST_CASE(matbuild_mirror_across_planes) {
    // Plane z = 0 (n . p = 0).
    const Mat4 floor_mirror = mirror_across_plane(Vec3{0, 0, 1}, 0.0f);
    check_near_vec3(floor_mirror.transform_point(Vec3{1, 2, 3}), Vec3{1, 2, -3}, 1e-6f);
    check_near_vec3(floor_mirror.transform_point(Vec3{1, 2, 0}), Vec3{1, 2, 0}, 1e-6f);

    // Plane x = 5 written as n . p + d = 0 with d = -5.
    const Mat4 wall = mirror_across_plane(Vec3{1, 0, 0}, -5.0f);
    check_near_vec3(wall.transform_point(Vec3{7, 1, 1}), Vec3{3, 1, 1}, 1e-5f);
    check_near_vec3(wall.transform_point(Vec3{5, 9, -2}), Vec3{5, 9, -2}, 1e-5f);

    // Reflection flips handedness.
    CHECK_NEAR(matops::determinant(wall), -1.0, 1e-5);
    // Reflecting twice restores points.
    check_near_vec3(wall.transform_point(wall.transform_point(Vec3{7, 1, 1})), Vec3{7, 1, 1},
                    1e-5f);

    // Through-point form: y = 2 plane.
    const Mat4 through = mirror_through_point(Vec3{0, 1, 0}, Vec3{0, 2, 0});
    check_near_vec3(through.transform_point(Vec3{3, 5, 3}), Vec3{3, -1, 3}, 1e-5f);
    // Non-unit normal behaves identically.
    CHECK(mats_near(mirror_across_plane(Vec3{0, 0, 4}, 0.0f), floor_mirror, 1e-6f));
    // Degenerate normal -> identity.
    CHECK(mats_near(mirror_across_plane(Vec3{0, 0, 0}, 3.0f), Mat4::identity(), 0.0f));
    // Tilted plane x + z = 0 flips x/z signs and dots.
    const Mat4 tilted = mirror_through_point(Vec3{1, 0, 1}, Vec3{0, 0, 0});
    check_near_vec3(tilted.transform_point(Vec3{2, 0, 0}), Vec3{0, 0, -2}, 1e-5f);
}

TEST_CASE(matbuild_shear_and_scale_about_point) {
    const Mat4 x_by_y = shear(1.0f, 0, 0, 0, 0, 0);
    check_near_vec3(x_by_y.transform_point(Vec3{1, 1, 0}), Vec3{2, 1, 0}, 1e-6f);
    check_near_vec3(x_by_y.transform_point(Vec3{1, 0, 0}), Vec3{1, 0, 0}, 1e-6f);

    const Mat4 mixed = shear(1.0f, 0, 2.0f, 0, 0, 0);
    // (1,1,1): x' = 1 + 1 = 2; y' = 1 + 2*1 = 3; z' = 1.
    check_near_vec3(mixed.transform_point(Vec3{1, 1, 1}), Vec3{2, 3, 1}, 1e-6f);
    CHECK(mats_near(shear(0, 0, 0, 0, 0, 0), Mat4::identity(), 0.0f));
    // Non-finite shear factors read as 0.
    const Mat4 nan_shear = shear(std::numeric_limits<f32>::quiet_NaN(), 0, 0, 0, 0, 0);
    CHECK(mats_near(nan_shear, Mat4::identity(), 0.0f));

    const Mat4 scaled = scale_about_point(Vec3{2, 2, 2}, Vec3{10, 0, 0});
    check_near_vec3(scaled.transform_point(Vec3{10, 0, 0}), Vec3{10, 0, 0}, 1e-6f);
    check_near_vec3(scaled.transform_point(Vec3{11, 1, 0}), Vec3{12, 2, 0}, 1e-6f);
    CHECK_NEAR(matops::rotation_determinant(scaled), 8.0, 1e-4);
}

} // namespace test_matbuild

// ==== decompose (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_decompose {


namespace {

using namespace whale;
using namespace whale::decompose;

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

void check_matrix_near(const Mat4& actual, const Mat4& expected, f32 epsilon) {
    for (int i = 0; i < 16; ++i) {
        CHECK_NEAR(actual.m[i], expected.m[i], epsilon);
    }
}

f32 orientation_angle_degrees(const Quat& a, const Quat& b) {
    const f32 cosine = std::clamp(std::abs(a.normalized().dot(b.normalized())), 0.0f, 1.0f);
    return 2.0f * std::acos(cosine) * 57.29577951308232f;
}

} // namespace

TEST_CASE(decompose_identity_and_translation_only) {
    const auto identity = decompose_matrix(Mat4::identity());
    REQUIRE(identity.has_value());
    check_near_vec(identity->translation, Vec3{0, 0, 0}, 1e-7f);
    check_near_vec(identity->scale, Vec3{1, 1, 1}, 1e-7f);
    CHECK(orientation_angle_degrees(identity->rotation, Quat::identity()) < 1e-4f);

    Mat4 translated = Mat4::identity();
    translated.m[12] = 5.0f;
    translated.m[13] = -2.0f;
    translated.m[14] = 7.5f;
    const auto moved = decompose_matrix(translated);
    REQUIRE(moved.has_value());
    check_near_vec(moved->translation, Vec3{5.0f, -2.0f, 7.5f}, 1e-7f);
    check_matrix_near(compose(*moved), translated, 1e-6f);
}

TEST_CASE(decompose_recovers_composed_trs) {
    Decomposition original;
    original.translation = Vec3{5.0f, -1.0f, 2.0f};
    original.scale = Vec3{2.0f, 0.5f, 3.0f};
    original.rotation = Quat::from_axis_angle(Vec3{0, 1, 0}, 1.1f) *
                        Quat::from_axis_angle(Vec3{1, 0, 0}, -0.4f);
    const Mat4 matrix = compose(original);
    const auto recovered = decompose_matrix(matrix);
    REQUIRE(recovered.has_value());
    check_near_vec(recovered->translation, original.translation, 1e-5f);
    check_near_vec(recovered->scale, original.scale, 1e-5f);
    CHECK(orientation_angle_degrees(recovered->rotation, original.rotation.normalized()) < 1e-3f);
    check_matrix_near(compose(*recovered), matrix, 1e-5f);
}

TEST_CASE(decompose_negative_determinant_mirror) {
    Decomposition mirrored;
    mirrored.translation = Vec3{1.0f, 2.0f, 3.0f};
    mirrored.scale = Vec3{-2.0f, 1.0f, 1.0f};
    mirrored.rotation = Quat::identity();
    const Mat4 matrix = compose(mirrored);
    const auto recovered = decompose_matrix(matrix);
    REQUIRE(recovered.has_value());
    CHECK(recovered->scale.x < 0.0f);
    CHECK_NEAR(std::abs(recovered->scale.x), 2.0, 1e-6);
    CHECK(orientation_angle_degrees(recovered->rotation, Quat::identity()) < 1e-3f);
    check_matrix_near(compose(*recovered), matrix, 1e-5f);
}

TEST_CASE(decompose_shear_is_discarded_safely) {
    // Shear: col1 leans into x by 0.5. Orthonormalization drops the shear;
    // the result is still a valid rotation (preserves lengths).
    Mat4 sheared = Mat4::identity();
    sheared.m[4] = 0.5f;
    const auto recovered = decompose_matrix(sheared);
    REQUIRE(recovered.has_value());
    const Vec3 probe{0.3f, -0.7f, 0.65f};
    CHECK_NEAR(length(recovered->rotation.rotate(probe)), length(probe), 1e-5);
    check_near_vec(recovered->scale, Vec3{1.0f, std::sqrt(1.25f), 1.0f}, 1e-6f);
}

TEST_CASE(decompose_degenerate_and_nonfinite_rejected) {
    Mat4 zero{};
    CHECK(!decompose_matrix(zero).has_value());

    Mat4 flat = Mat4::identity();
    flat.m[4] = flat.m[5] = flat.m[6] = 0.0f; // zero Y column
    CHECK(!decompose_matrix(flat).has_value());

    Mat4 with_nan = Mat4::identity();
    with_nan.m[5] = std::numeric_limits<f32>::quiet_NaN();
    CHECK(!decompose_matrix(with_nan).has_value());

    Mat4 with_inf = Mat4::identity();
    with_inf.m[12] = std::numeric_limits<f32>::infinity();
    CHECK(!decompose_matrix(with_inf).has_value());
}

} // namespace test_decompose

// ==== place (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_place {


namespace {

using namespace whale;
using namespace whale::place;

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

Quat yaw_quat(f32 radians) { return Quat::from_axis_angle(Vec3{0, 1, 0}, radians); }

constexpr f32 kHalfPiF = 1.57079632679f;

} // namespace

TEST_CASE(place_multiply_translations_and_scales) {
    Transform outer;
    outer.position = Vec3{10, 0, 0};
    Transform inner;
    inner.position = Vec3{0, 2, 0};
    const auto combined = multiply(outer, inner);
    REQUIRE(combined.has_value());
    check_near_vec(combined->position, Vec3{10, 2, 0}, 1e-6f);
    check_near_vec(combined->transform_point(Vec3{1, 1, 1}), Vec3{11, 3, 1}, 1e-5f);

    Transform big;
    big.scale = Vec3{2, 2, 2};
    Transform bigger;
    bigger.scale = Vec3{3, 3, 3};
    const auto scaled = multiply(big, bigger);
    REQUIRE(scaled.has_value());
    check_near_vec(scaled->scale, Vec3{6, 6, 6}, 1e-5f);
}

TEST_CASE(place_multiply_rotations_compose) {
    Transform outer;
    outer.rotation = yaw_quat(kHalfPiF);
    Transform inner;
    inner.rotation = yaw_quat(kHalfPiF);
    const auto combined = multiply(outer, inner);
    REQUIRE(combined.has_value());
    // Two +90 yaws = 180: +X maps to -X.
    check_near_vec(combined->transform_direction(Vec3{1, 0, 0}), Vec3{-1, 0, 0}, 1e-5f);
    // And the matrix matches the direct matrix product.
    const Mat4 expected = outer.matrix() * inner.matrix();
    const Mat4 actual = combined->matrix();
    for (int i = 0; i < 16; ++i) {
        CHECK_NEAR(actual.m[i], expected.m[i], 1e-5);
    }
}

TEST_CASE(place_inverse_round_trip) {
    Transform original;
    original.position = Vec3{1, 2, 3};
    original.rotation = Quat::from_axis_angle(Vec3{0, 0, 1}, 0.7f) *
                        Quat::from_axis_angle(Vec3{0, 1, 0}, -0.3f);
    // Uniform scale: a TRS inverse is exact only when the scale commutes
    // with the rotation (anisotropic scale + rotation is not a TRS).
    original.scale = Vec3{2, 2, 2};
    const auto inverse_transform = inverse(original);
    REQUIRE(inverse_transform.has_value());
    const auto round_trip = multiply(original, *inverse_transform);
    REQUIRE(round_trip.has_value());
    const Vec3 probe{1.5f, -2.0f, 3.25f};
    check_near_vec(round_trip->transform_point(probe), probe, 1e-4f);
    // Inverse of inverse restores the fields (within float noise).
    const auto twice = inverse(*inverse_transform);
    REQUIRE(twice.has_value());
    check_near_vec(twice->position, original.position, 1e-4f);
    check_near_vec(twice->scale, original.scale, 1e-4f);
    CHECK_NEAR(std::abs(twice->rotation.normalized().dot(original.rotation.normalized())), 1.0,
               1e-5);
}

TEST_CASE(place_zero_scale_rejected) {
    Transform flat;
    flat.scale = Vec3{1, 0, 1};
    CHECK(!inverse(flat).has_value());
    Transform normal;
    CHECK(!multiply(flat, normal).has_value());
    CHECK(!multiply(normal, flat).has_value());
    CHECK(!to_local(flat, normal).has_value());
}

TEST_CASE(place_to_local_converts_frames) {
    Transform parent;
    parent.position = Vec3{10, 0, 0};
    parent.rotation = yaw_quat(kHalfPiF);
    Transform child;
    child.position = Vec3{10, 0, -2};
    const auto local = to_local(parent, child);
    REQUIRE(local.has_value());
    check_near_vec(local->position, Vec3{2, 0, 0}, 1e-5f);
    // World point via parent then back through local returns the child point.
    const Vec3 probe{0.5f, 0.25f, -1.0f};
    const Vec3 world = parent.transform_point(local->transform_point(probe));
    check_near_vec(world, child.transform_point(probe), 1e-4f);
}

TEST_CASE(place_blend_endpoints_midpoint) {
    Transform from;
    from.position = Vec3{0, 0, 0};
    from.scale = Vec3{1, 1, 1};
    Transform to;
    to.position = Vec3{10, 20, 30};
    to.rotation = yaw_quat(kHalfPiF);
    to.scale = Vec3{3, 5, 7};

    const Transform at_start = blend(from, to, 0.0);
    check_near_vec(at_start.position, from.position, 0.0f);
    const Transform at_end = blend(from, to, 1.0);
    check_near_vec(at_end.position, to.position, 1e-6f);
    check_near_vec(at_end.scale, to.scale, 1e-6f);

    const Transform mid = blend(from, to, 0.5);
    check_near_vec(mid.position, Vec3{5, 10, 15}, 1e-6f);
    check_near_vec(mid.scale, Vec3{2, 3, 4}, 1e-6f);
    // Halfway yaw: forward (+Z) at 45 degrees between +Z and +X. (Use the
    // rotation alone: transform_direction would also apply the scale.)
    check_near_vec(mid.rotation.rotate(Vec3{0, 0, 1}),
                   Vec3{std::sin(kHalfPiF * 0.5f), 0, std::cos(kHalfPiF * 0.5f)}, 1e-5f);
    // t clamps.
    check_near_vec(blend(from, to, -3.0).position, from.position, 0.0f);
    check_near_vec(blend(from, to, 9.0).position, to.position, 1e-6f);
}

} // namespace test_place

// ==== euler (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_euler {


namespace {

using namespace whale;
using namespace whale::euler;

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

void check_euler_near(const Euler& actual, const Euler& expected, f64 epsilon) {
    CHECK_NEAR(actual.pitch, expected.pitch, epsilon);
    CHECK_NEAR(actual.yaw, expected.yaw, epsilon);
    CHECK_NEAR(actual.roll, expected.roll, epsilon);
}

} // namespace

TEST_CASE(euler_normalized_folds_pitch_and_wraps) {
    // Pitch past +90 folds back, flipping yaw/roll by 180.
    check_euler_near(Euler{100.0, 370.0, -190.0}.normalized(), Euler{80.0, -170.0, -10.0}, 1e-9);
    check_euler_near(Euler{-100.0, 0.0, 0.0}.normalized(), Euler{-80.0, 180.0, 180.0}, 1e-9);
    // Already-canonical values are fixed points.
    check_euler_near(Euler{45.0, -30.0, 10.0}.normalized(), Euler{45.0, -30.0, 10.0}, 1e-12);
    check_euler_near(Euler{90.0, 0.0, 0.0}.normalized(), Euler{90.0, 0.0, 0.0}, 1e-12);
    check_euler_near(Euler{-90.0, 0.0, 0.0}.normalized(), Euler{-90.0, 0.0, 0.0}, 1e-12);
    // Full turns vanish.
    check_euler_near(Euler{360.0, -360.0, 720.0}.normalized(), Euler{0.0, 0.0, 0.0}, 1e-9);
    // A normalized euler is a fixed point of normalized().
    const Euler once = Euler{250.0, 400.0, -500.0}.normalized();
    check_euler_near(once.normalized(), once, 1e-9);
}

TEST_CASE(euler_denormalized_wraps_to_full_turn) {
    check_euler_near(Euler{-90.0, 370.0, -180.0}.denormalized(), Euler{270.0, 10.0, 180.0}, 1e-9);
    check_euler_near(Euler{0.0, 0.0, 0.0}.denormalized(), Euler{0.0, 0.0, 0.0}, 0.0);
}

TEST_CASE(euler_quat_round_trip) {
    const Euler cases[] = {Euler{0, 0, 0}, Euler{30, 40, 10}, Euler{-45, 170, -80},
                           Euler{89.0, -10.0, 179.0}, Euler{10.0, -179.0, 5.0}};
    for (const Euler& original : cases) {
        const Euler round_trip = Euler::from_quat(original.to_quat());
        CHECK(round_trip.equals_orientation(original, 1e-3));
        // In-range cases also recover the exact angles (float asin near
        // pitch 89 amplifies error, hence the looser 1e-3 bound).
        check_euler_near(round_trip, original.normalized(), 1e-3);
    }
    // Gimbal: pitch at 90 loses the yaw/roll split (roll folds into yaw
    // as yaw-roll = 10), but the orientation itself round-trips.
    const Euler gimbal{90.0, 30.0, 20.0};
    const Euler recovered = Euler::from_quat(gimbal.to_quat());
    // Pitch recovery near the pole carries ~0.03 degrees of float error.
    CHECK(recovered.equals_orientation(gimbal, 0.1));
    CHECK_NEAR(recovered.yaw, 10.0, 1e-3);
    CHECK_NEAR(recovered.roll, 0.0, 1e-3);
    const Euler gimbal_neg{-90.0, 30.0, 20.0};
    const Euler recovered_neg = Euler::from_quat(gimbal_neg.to_quat());
    CHECK(recovered_neg.equals_orientation(gimbal_neg, 0.1));
    CHECK_NEAR(recovered_neg.yaw, 50.0, 1e-3); // yaw+roll at pitch -90
}

TEST_CASE(euler_forward_and_rotate) {
    // Whale convention: forward is rotated +Z.
    check_near_vec(Euler{}.forward(), Vec3{0, 0, 1}, 1e-7f);
    // Yaw +90 about Y sends +Z to +X.
    check_near_vec(Euler{0.0, 90.0, 0.0}.forward(), Vec3{1, 0, 0}, 1e-6f);
    // Pitch +90 about X sends +Z to -Y.
    check_near_vec(Euler{90.0, 0.0, 0.0}.forward(), Vec3{0, -1, 0}, 1e-6f);
    // Roll does not move the forward axis.
    check_near_vec(Euler{0.0, 0.0, 90.0}.forward(), Vec3{0, 0, 1}, 1e-6f);

    const Euler rotation{20.0, 40.0, 10.0};
    const Vec3 value{0.3f, -0.7f, 0.65f};
    check_near_vec(rotation.unrotate(rotation.rotate(value)), value, 1e-6f);
    check_near_vec(rotation.inverse().rotate(rotation.rotate(value)), value, 1e-6f);
}

TEST_CASE(euler_orientation_equality_and_snap) {
    // Wound rotators represent the identity orientation.
    CHECK((Euler{0.0, 0.0, 360.0}).is_nearly_zero());
    CHECK((Euler{720.0, -360.0, 0.0}).equals_orientation(Euler{}));
    CHECK((Euler{0.5, 0.0, 0.0}).equals_orientation(Euler{}, 1.0));
    CHECK(!(Euler{0.5, 0.0, 0.0}).equals_orientation(Euler{}, 0.01));
    CHECK(!(Euler{0.0, 0.1, 0.0}).is_nearly_zero(0.01));

    check_euler_near(Euler{13.0, 27.0, -8.0}.grid_snapped(Euler{10.0, 15.0, 0.0}),
                     Euler{10.0, 30.0, -8.0}, 0.0);
    check_euler_near(Euler{14.9, -14.9, 3.0}.grid_snapped(Euler{10.0, 10.0, 10.0}),
                     Euler{10.0, -10.0, 0.0}, 0.0);

    // Arithmetic is componentwise and unnormalized.
    check_euler_near(Euler{10.0, 20.0, 30.0} + Euler{1.0, 2.0, 3.0}, Euler{11.0, 22.0, 33.0}, 0.0);
    check_euler_near(Euler{10.0, 20.0, 30.0} * 2.0, Euler{20.0, 40.0, 60.0}, 0.0);
}

TEST_CASE(euler_from_direction_inverts_forward) {
    // Forward axes map to their obvious angles.
    CHECK(Euler::from_direction(Vec3::unit_z()) == Euler{});
    const Euler yawed = Euler::from_direction(Vec3::unit_x());
    CHECK_NEAR(yawed.yaw, 90.0, 1e-9);
    CHECK_NEAR(yawed.pitch, 0.0, 1e-9);
    const Euler pitched_up = Euler::from_direction(Vec3::unit_y());
    CHECK_NEAR(pitched_up.pitch, -90.0, 1e-9);

    // Round trip over a spread of directions (incl. the poles).
    const Vec3 dirs[] = {Vec3{0, 0, 1},  Vec3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, -1, 0},
                         Vec3{-1, 0, 0}, Vec3{0, 0, -1}, Vec3{1, 2, 3}, Vec3{-4, 0.5f, 2}};
    for (const Vec3& dir : dirs) {
        const Euler e = Euler::from_direction(dir);
        const Vec3 round_trip = e.forward();
        const f64 len = std::sqrt(static_cast<f64>(dir.x) * dir.x + static_cast<f64>(dir.y) * dir.y +
                                  static_cast<f64>(dir.z) * dir.z);
        CHECK_NEAR(round_trip.x, dir.x / len, 1e-5f);
        CHECK_NEAR(round_trip.y, dir.y / len, 1e-5f);
        CHECK_NEAR(round_trip.z, dir.z / len, 1e-5f);
        CHECK_NEAR(e.roll, 0.0, 0.0);
    }
    // Zero direction is the identity.
    CHECK(Euler::from_direction(Vec3{0, 0, 0}) == Euler{});
}

} // namespace test_euler

// ==== spinlock (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_spinlock {


namespace {

using namespace whale;
using namespace whale::spinlock;

} // namespace

TEST_CASE(spinlock_try_lock_and_guard) {
    SpinLock lock;
    CHECK(!lock.is_locked());
    CHECK(lock.try_lock());
    CHECK(lock.is_locked());
    CHECK(!lock.try_lock()); // already held: no recursion
    lock.unlock();
    CHECK(!lock.is_locked());

    {
        SpinGuard guard{lock};
        CHECK(lock.is_locked());
        CHECK(!lock.try_lock());
    }
    CHECK(!lock.is_locked());

    {
        std::lock_guard<SpinLock> guard{lock}; // std guard interoperates
        CHECK(lock.is_locked());
    }
    CHECK(!lock.is_locked());
    CHECK(lock.try_lock());
    lock.unlock();
}

TEST_CASE(spinlock_mutual_exclusion_under_threads) {
    SpinLock lock;
    int counter = 0;
    constexpr int kThreads = 4;
    constexpr int kIncrements = 10000;
    std::vector<std::thread> workers;
    for (int t = 0; t < kThreads; ++t) {
        workers.emplace_back([&lock, &counter] {
            for (int i = 0; i < kIncrements; ++i) {
                SpinGuard guard{lock};
                ++counter;
            }
        });
    }
    for (std::thread& worker : workers) {
        worker.join();
    }
    CHECK(counter == kThreads * kIncrements);
}

TEST_CASE(rwspinlock_read_counting_single_thread) {
    RwSpinLock<u32> lock;
    CHECK(!lock.write_locked());
    CHECK(lock.reader_count() == 0u);

    CHECK(lock.try_read_lock());
    CHECK(lock.try_read_lock()); // read recursion: count simply rises
    CHECK(lock.reader_count() == 2u);
    CHECK(!lock.try_write_lock()); // readers present: no writer
    lock.read_unlock();
    CHECK(lock.reader_count() == 1u);
    lock.read_unlock();
    CHECK(lock.reader_count() == 0u);

    CHECK(lock.try_write_lock());
    CHECK(lock.write_locked());
    CHECK(lock.reader_count() == 0u);
    CHECK(!lock.try_read_lock()); // write-locked: no readers
    CHECK(!lock.try_write_lock()); // nor a second writer
    lock.write_unlock();
    CHECK(!lock.write_locked());
    CHECK(lock.try_read_lock());
    lock.read_unlock();
}

TEST_CASE(rwspinlock_reader_ceiling_and_guards) {
    // uint8 state: Max = 255 write-locked, so at most 254 readers.
    RwSpinLock<u8> lock;
    for (int i = 0; i < 254; ++i) {
        CHECK(lock.try_read_lock());
    }
    CHECK(lock.reader_count() == 254);
    CHECK(!lock.try_read_lock()); // ceiling reached
    for (int i = 0; i < 254; ++i) {
        lock.read_unlock();
    }
    CHECK(lock.reader_count() == 0);

    RwSpinLock<> wide;
    {
        RwReadGuard read_guard{wide};
        CHECK(wide.reader_count() == 1u);
    }
    CHECK(wide.reader_count() == 0u);
    {
        RwWriteGuard write_guard{wide};
        CHECK(wide.write_locked());
    }
    CHECK(!wide.write_locked());
}

TEST_CASE(rwspinlock_writer_excludes_readers_under_threads) {
    RwSpinLock<> lock;
    int shared = 0;
    constexpr int kWriters = 2;
    constexpr int kReaders = 3;
    constexpr int kIncrements = 4000;
    std::vector<std::thread> workers;
    for (int t = 0; t < kWriters; ++t) {
        workers.emplace_back([&lock, &shared] {
            for (int i = 0; i < kIncrements; ++i) {
                RwWriteGuard guard{lock};
                ++shared;
            }
        });
    }
    std::atomic<int> observed = 0;
    for (int t = 0; t < kReaders; ++t) {
        workers.emplace_back([&lock, &shared, &observed] {
            for (int i = 0; i < kIncrements; ++i) {
                RwReadGuard guard{lock};
                observed.fetch_add(shared, std::memory_order_relaxed);
            }
        });
    }
    for (std::thread& worker : workers) {
        worker.join();
    }
    CHECK(shared == kWriters * kIncrements);
    CHECK(observed.load() > 0);
}

} // namespace test_spinlock

// ==== tripbuf (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_tripbuf {


namespace {

using namespace whale;
using namespace whale::tripbuf;

struct Msg {
    int seq = 0;
    int negated = 0;
    bool operator==(const Msg&) const = default;
};

} // namespace

TEST_CASE(tripbuf_initial_roles_and_value) {
    TripleBuffer<int> channel;
    CHECK(!channel.is_dirty());
    CHECK(channel.read_index() == 2u);
    CHECK(channel.write_index() == 1u);
    CHECK(channel.temp_index() == 0u);
    CHECK(channel.read() == 0);

    const TripleBuffer<int> seeded{41};
    CHECK(!seeded.is_dirty());
    const TripleBuffer<int>& view = seeded;
    CHECK(view.read() == 41);
}

TEST_CASE(tripbuf_write_swap_read_cycle) {
    TripleBuffer<int> channel{0};
    // Writing alone does not publish.
    channel.write(5);
    CHECK(!channel.is_dirty());
    CHECK(channel.read() == 0);
    CHECK(channel.get_write_buffer() == 5);

    channel.swap_write_buffers();
    CHECK(channel.is_dirty());
    CHECK(channel.read() == 0); // still the old read slot

    CHECK(channel.swap_and_read() == 5);
    CHECK(!channel.is_dirty());
    // Second swap_and_read with nothing new: same value, no swap.
    CHECK(channel.swap_and_read() == 5);
    CHECK(channel.read() == 5);

    channel.write_and_swap(6);
    CHECK(channel.swap_and_read() == 6);
    channel.write_and_swap(7);
    CHECK(channel.swap_and_read() == 7);
}

TEST_CASE(tripbuf_roles_rotate_through_all_slots) {
    TripleBuffer<int> channel{0};
    // Each publish+consume cycle rotates one slot into the read
    // role; after three cycles the read index returns to start.
    const usize start_read = channel.read_index();
    for (int value = 1; value <= 3; ++value) {
        channel.write_and_swap(value * 100);
        CHECK(channel.swap_and_read() == value * 100);
    }
    CHECK(channel.read_index() == start_read);
    CHECK(channel.write_index() != channel.read_index());
    CHECK(channel.temp_index() != channel.read_index());
    CHECK(channel.temp_index() != channel.write_index());
}

TEST_CASE(tripbuf_writer_runs_ahead) {
    TripleBuffer<int> channel{0};
    channel.write_and_swap(1);
    channel.write_and_swap(2); // overwrites before any read
    channel.write_and_swap(3);
    CHECK(channel.is_dirty());
    CHECK(channel.swap_and_read() == 3); // latest wins
}

TEST_CASE(tripbuf_reset_restores_roles) {
    TripleBuffer<int> channel{0};
    channel.write_and_swap(11);
    CHECK(channel.swap_and_read() == 11);
    channel.reset();
    CHECK(!channel.is_dirty());
    CHECK(channel.read_index() == 2u);
    CHECK(channel.write_index() == 1u);
    CHECK(channel.temp_index() == 0u);
    channel.write_and_swap(12);
    CHECK(channel.swap_and_read() == 12);
}

TEST_CASE(tripbuf_external_storage) {
    std::array<int, 3> storage{10, 20, 30}; // temp, write, read
    TripleBuffer<int> channel{storage};
    CHECK(channel.is_dirty()); // provided slots already hold data
    CHECK(channel.read() == 30);
    CHECK(channel.get_write_buffer() == 20);

    channel.write_and_swap(99);
    CHECK(channel.swap_and_read() == 99);
    // Writes landed in the caller's storage, slot 1 first.
    CHECK(storage[1] == 99);
}

TEST_CASE(tripbuf_spsc_threaded_handoff) {
    TripleBuffer<Msg> channel{Msg{0, 0}};
    constexpr int kCount = 20000;
    std::atomic<bool> producer_done{false};
    std::atomic<int> torn_reads{0};
    std::atomic<int> out_of_order{0};
    std::atomic<int> observed{0};

    std::thread producer{[&] {
        for (int seq = 1; seq <= kCount; ++seq) {
            channel.write_and_swap(Msg{seq, -seq});
        }
        producer_done.store(true, std::memory_order_release);
    }};

    std::thread consumer{[&] {
        int last_seq = 0;
        while (!producer_done.load(std::memory_order_acquire) || channel.is_dirty()) {
            if (!channel.is_dirty()) {
                std::this_thread::yield();
                continue;
            }
            const Msg copy = channel.swap_and_read();
            if (copy.negated != -copy.seq) {
                torn_reads.fetch_add(1, std::memory_order_relaxed);
            }
            if (copy.seq != last_seq) {
                if (copy.seq < last_seq) { // latest-wins must stay monotone
                    out_of_order.fetch_add(1, std::memory_order_relaxed);
                }
                last_seq = copy.seq;
                observed.fetch_add(1, std::memory_order_relaxed);
            }
        }
    }};

    producer.join();
    consumer.join();
    CHECK(torn_reads.load() == 0);
    CHECK(out_of_order.load() == 0);
    CHECK(observed.load() > 0);
    const Msg final_msg = channel.swap_and_read();
    CHECK(final_msg.seq == kCount);
    CHECK(final_msg.negated == -kCount);
}

} // namespace test_tripbuf

// ==== spscqueue (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_spscqueue {


namespace {

using namespace whale;
using namespace whale::spscqueue;

struct Msg {
    int seq = 0;
    int negated = 0;
};

} // namespace

TEST_CASE(spscqueue_empty_state) {
    SpscQueue<int> queue;
    CHECK(queue.empty());
    CHECK(queue.size() == 0u);
    CHECK(!queue.dequeue().has_value());
    int out = -1;
    CHECK(!queue.dequeue(out));
    CHECK(out == -1); // untouched on empty
    CHECK(queue.peek() == nullptr);
    CHECK(queue.begin() == queue.end());
}

TEST_CASE(spscqueue_fifo_single_thread) {
    SpscQueue<int> queue;
    queue.enqueue(10);
    queue.enqueue(20);
    queue.emplace(30);
    CHECK(queue.size() == 3u);
    CHECK(!queue.empty());
    CHECK(queue.peek() != nullptr && *queue.peek() == 10);
    CHECK(queue.size() == 3u); // peek does not remove

    CHECK(queue.dequeue().value_or(-1) == 10);
    int out = 0;
    CHECK(queue.dequeue(out) && out == 20);
    CHECK(queue.dequeue().value_or(-1) == 30);
    CHECK(queue.empty());
    CHECK(queue.peek() == nullptr);
}

TEST_CASE(spscqueue_interleaved_and_reuse_after_drain) {
    SpscQueue<std::string> queue;
    for (int round = 0; round < 5; ++round) {
        queue.enqueue("a" + std::to_string(round));
        queue.enqueue("b" + std::to_string(round));
        CHECK(queue.dequeue().value_or("") == "a" + std::to_string(round));
        queue.enqueue("c" + std::to_string(round));
        CHECK(queue.dequeue().value_or("") == "b" + std::to_string(round));
        CHECK(queue.dequeue().value_or("") == "c" + std::to_string(round));
        CHECK(queue.empty());
    }
}

TEST_CASE(spscqueue_iteration_snapshot) {
    SpscQueue<int> queue;
    for (int i = 1; i <= 5; ++i) {
        queue.emplace(i * 10);
    }
    std::vector<int> seen;
    for (const int value : queue) {
        seen.push_back(value);
    }
    CHECK((seen == std::vector<int>{10, 20, 30, 40, 50}));
    CHECK(queue.size() == 5u); // iteration does not consume
}

TEST_CASE(spscqueue_destruction_with_queued_items) {
    {
        SpscQueue<std::string> queue;
        queue.enqueue("left");
        queue.emplace("behind");
        CHECK(queue.size() == 2u);
    } // queue dies holding live elements: must be clean
    CHECK(true);
}

TEST_CASE(spscqueue_threaded_exact_order) {
    SpscQueue<Msg> queue;
    constexpr int kCount = 100000;
    std::atomic<int> torn{0};
    std::atomic<int> consumed{0};

    std::thread producer{[&] {
        for (int seq = 0; seq < kCount; ++seq) {
            queue.enqueue(Msg{seq, -seq});
        }
    }};
    std::thread consumer{[&] {
        int expected = 0;
        while (expected < kCount) {
            const auto msg = queue.dequeue();
            if (!msg.has_value()) {
                std::this_thread::yield();
                continue;
            }
            if (msg->negated != -msg->seq || msg->seq != expected) {
                torn.fetch_add(1, std::memory_order_relaxed);
            }
            ++expected;
            consumed.fetch_add(1, std::memory_order_relaxed);
        }
    }};

    producer.join();
    consumer.join();
    CHECK(torn.load() == 0);
    CHECK(consumed.load() == kCount);
    CHECK(queue.empty());
    CHECK(queue.size() == 0u);
    CHECK(!queue.dequeue().has_value());
}

} // namespace test_spscqueue

// ==== mpscqueue (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_mpscqueue {


namespace {

using namespace whale;
using namespace whale::mpscqueue;

struct Tagged {
    int producer = 0;
    int seq = 0;
    bool operator==(const Tagged&) const = default;
};

} // namespace

TEST_CASE(mpscqueue_empty_state) {
    MpscQueue<int> queue;
    CHECK(queue.empty());
    CHECK(queue.size() == 0u);
    CHECK(!queue.dequeue().has_value());
    int out = -1;
    CHECK(!queue.dequeue(out));
    CHECK(out == -1);
    CHECK(queue.peek() == nullptr);
}

TEST_CASE(mpscqueue_fifo_single_thread) {
    MpscQueue<int> queue;
    queue.enqueue(10);
    queue.enqueue(20);
    queue.emplace(30);
    CHECK(queue.size() == 3u);
    CHECK(!queue.empty());
    CHECK(queue.peek() != nullptr && *queue.peek() == 10);
    CHECK(queue.dequeue().value_or(-1) == 10);
    int out = 0;
    CHECK(queue.dequeue(out) && out == 20);
    CHECK(queue.dequeue().value_or(-1) == 30);
    CHECK(queue.empty());
    CHECK(queue.size() == 0u);
}

TEST_CASE(mpscqueue_reuse_after_drain) {
    MpscQueue<std::string> queue;
    for (int round = 0; round < 4; ++round) {
        queue.enqueue("x" + std::to_string(round));
        queue.enqueue("y" + std::to_string(round));
        CHECK(queue.dequeue().value_or("") == "x" + std::to_string(round));
        CHECK(queue.dequeue().value_or("") == "y" + std::to_string(round));
        CHECK(queue.empty());
    }
}

TEST_CASE(mpscqueue_destruction_with_queued_items) {
    {
        MpscQueue<std::string> queue;
        queue.enqueue("left");
        queue.emplace("behind");
        CHECK(queue.size() == 2u);
    }
    CHECK(true);
}

TEST_CASE(mpscqueue_multi_producer_threaded) {
    MpscQueue<Tagged> queue;
    constexpr int kProducers = 4;
    constexpr int kPerProducer = 25000;
    constexpr int kTotal = kProducers * kPerProducer;

    std::vector<std::thread> producers;
    for (int p = 0; p < kProducers; ++p) {
        producers.emplace_back([&queue, p] {
            for (int seq = 0; seq < kPerProducer; ++seq) {
                queue.enqueue(Tagged{p, seq});
            }
        });
    }

    // Single consumer on this thread: collect everything,
    // verifying per-producer order and exactly-once delivery.
    std::vector<int> last_seq(kProducers, -1);
    std::vector<char> seen(static_cast<usize>(kTotal), 0);
    int received = 0;
    int duplicates = 0;
    int order_violations = 0;
    while (received < kTotal) {
        const auto item = queue.dequeue();
        if (!item.has_value()) {
            std::this_thread::yield(); // claim window / producers busy
            continue;
        }
        const usize slot = static_cast<usize>(item->producer * kPerProducer + item->seq);
        if (slot >= seen.size() || seen[slot] != 0) {
            ++duplicates;
        } else {
            seen[slot] = 1;
        }
        if (item->seq <= last_seq[static_cast<usize>(item->producer)]) {
            ++order_violations;
        }
        last_seq[static_cast<usize>(item->producer)] = item->seq;
        ++received;
    }
    for (std::thread& producer : producers) {
        producer.join();
    }

    CHECK(received == kTotal);
    CHECK(duplicates == 0);
    CHECK(order_violations == 0);
    CHECK(queue.empty());
    CHECK(queue.size() == 0u);
    CHECK(!queue.dequeue().has_value());
}

} // namespace test_mpscqueue

// ==== timeout (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_timeout {


namespace {

using namespace whale;
using namespace whale::timeout;

struct FakeClock {
    f64 now = 100.0;
    f64 operator()() const { return now; }
};

} // namespace

TEST_CASE(timeout_never_and_always) {
    FakeClock fake;
    const Timeout never = Timeout::never([&fake] { return fake.now; });
    CHECK(never.will_never_expire());
    CHECK(!never.is_always_expired());
    fake.now += 1e9;
    CHECK(!never.is_expired());
    CHECK(std::isinf(never.remaining()));
    CHECK(std::isinf(never.duration_seconds()));

    const Timeout always = Timeout::always_expired([&fake] { return fake.now; });
    CHECK(always.is_always_expired());
    CHECK(always.is_expired());
    CHECK_NEAR(always.remaining(), 0.0, 0.0);

    const Timeout def;
    CHECK(def.will_never_expire());
    CHECK(!def.is_expired());
}

TEST_CASE(timeout_expires_after_duration) {
    FakeClock fake; // starts at 100
    Timeout t{2.5, [&fake] { return fake.now; }};
    CHECK_NEAR(t.start_seconds(), 100.0, 0.0);
    CHECK_NEAR(t.duration_seconds(), 2.5, 0.0);
    CHECK(!t.is_expired());
    CHECK_NEAR(t.remaining(), 2.5, 1e-12);
    CHECK_NEAR(t.elapsed(), 0.0, 0.0);

    fake.now = 101.0;
    CHECK(!t.is_expired());
    CHECK_NEAR(t.elapsed(), 1.0, 0.0);
    CHECK_NEAR(t.remaining(), 1.5, 1e-12);

    fake.now = 102.5;
    CHECK(t.is_expired()); // deadline itself counts as expired
    CHECK_NEAR(t.remaining(), 0.0, 0.0);

    fake.now = 200.0;
    CHECK(t.is_expired());
    CHECK_NEAR(t.elapsed(), 100.0, 0.0);

    // Explicit-time queries agree with the live clock.
    CHECK(t.is_expired_at(102.5));
    CHECK(!t.is_expired_at(102.49));
    CHECK_NEAR(t.remaining_at(101.0), 1.5, 1e-12);
    CHECK_NEAR(t.elapsed_at(103.0), 3.0, 0.0);
}

TEST_CASE(timeout_zero_and_negative_durations) {
    FakeClock fake;
    Timeout zero{0.0, [&fake] { return fake.now; }};
    CHECK(zero.is_always_expired());
    CHECK(zero.is_expired());
    CHECK(zero.is_expired_at(fake.now));

    Timeout negative{-3.0, [&fake] { return fake.now; }};
    CHECK(negative.is_always_expired());
    CHECK(negative.is_expired());

    // Default real clock: a long timeout is not expired, zero is.
    Timeout real{3600.0};
    CHECK(!real.is_expired());
    Timeout real_zero{0.0};
    CHECK(real_zero.is_expired());
}

TEST_CASE(timeout_set_expired_and_reset) {
    FakeClock fake;
    Timeout t{10.0, [&fake] { return fake.now; }};
    CHECK(!t.is_expired());
    t.set_to_expired();
    CHECK(t.is_always_expired());
    CHECK(t.is_expired());

    t.reset(5.0);
    CHECK(!t.is_expired());
    CHECK_NEAR(t.start_seconds(), fake.now, 0.0);
    fake.now += 6.0;
    CHECK(t.is_expired());

    t.reset_never();
    CHECK(t.will_never_expire());
    CHECK(!t.is_expired());
}

TEST_CASE(monotonic_span_factories_and_arithmetic) {
    using Span = MonotonicSpan;
    CHECK(Span::zero().is_zero());
    CHECK(Span::from_milliseconds(1500.0).to_seconds() == 1.5);
    CHECK(Span::from_seconds(1.5).to_milliseconds() == 1500.0);
    CHECK(Span::infinity().is_infinity());
    CHECK(!Span::from_seconds(1.0).is_infinity());
    CHECK(Span::from_seconds(std::numeric_limits<f64>::quiet_NaN()).is_nan());
    CHECK(!Span::from_seconds(1.0).is_nan());

    CHECK((Span::from_seconds(2.0) + Span::from_seconds(0.5)) == Span::from_seconds(2.5));
    CHECK((Span::from_seconds(2.0) - Span::from_seconds(0.5)) == Span::from_seconds(1.5));
    CHECK((-Span::from_seconds(2.0)) == Span::from_seconds(-2.0));
    CHECK((+Span::from_seconds(2.0)) == Span::from_seconds(2.0));

    Span acc = Span::from_milliseconds(250.0);
    acc += Span::from_milliseconds(250.0);
    CHECK(acc == Span::from_seconds(0.5));
    acc -= Span::from_seconds(0.25);
    CHECK(acc.to_milliseconds() == 250.0);

    CHECK(Span::from_seconds(1.0) < Span::from_seconds(2.0));
    CHECK(Span::from_seconds(2.0) > Span::from_seconds(1.0));
    CHECK(Span::from_seconds(1.0) <= Span::from_seconds(1.0));
    CHECK(Span::from_seconds(1.0) >= Span::from_seconds(1.0));
    CHECK(Span::from_seconds(1.0) != Span::from_seconds(2.0));
}

TEST_CASE(monotonic_point_arithmetic_and_now) {
    using Point = MonotonicPoint;
    using Span = MonotonicSpan;
    const Point start = Point::from_seconds(10.0);
    CHECK((start + Span::from_seconds(2.5)) == Point::from_seconds(12.5));
    CHECK((start - Span::from_milliseconds(500.0)) == Point::from_seconds(9.5));
    CHECK((Point::from_seconds(12.5) - start) == Span::from_seconds(2.5));
    CHECK((start - Point::from_seconds(12.5)) == Span::from_seconds(-2.5));

    Point moved = start;
    moved += Span::from_seconds(1.0);
    moved -= Span::from_milliseconds(250.0);
    CHECK(moved.to_seconds() == 10.75);

    CHECK(start < Point::from_seconds(11.0));
    CHECK(Point::infinity().is_infinity());
    CHECK((Point::infinity() + Span::from_seconds(1.0)).is_infinity());
    CHECK((start - Point::infinity()).to_seconds() ==
          -std::numeric_limits<f64>::infinity());
    CHECK(Point::from_seconds(std::numeric_limits<f64>::quiet_NaN()).is_nan());

    const Point first = Point::now();
    const Point second = Point::now();
    CHECK(first.to_seconds() > 0.0);
    CHECK(second >= first); // steady clock never goes backwards
}

TEST_CASE(timeout_from_span_and_deadline_point) {
    FakeClock fake; // 100
    Timeout t{MonotonicSpan::from_milliseconds(2500.0), [&fake] { return fake.now; }};
    CHECK_NEAR(t.duration_seconds(), 2.5, 0.0);
    CHECK(t.deadline_point() == MonotonicPoint::from_seconds(102.5));
    fake.now = 103.0;
    CHECK(t.is_expired());

    const Timeout never = Timeout::never([&fake] { return fake.now; });
    CHECK(never.deadline_point().is_infinity());
}

TEST_CASE(timeout_rebase_keeps_start) {
    FakeClock fake; // 100
    Timeout base{10.0, [&fake] { return fake.now; }};
    fake.now = 104.0;
    Timeout rebased{base, 3.0, [&fake] { return fake.now; }};
    CHECK_NEAR(rebased.start_seconds(), 100.0, 0.0);
    CHECK_NEAR(rebased.duration_seconds(), 3.0, 0.0);
    CHECK(rebased.is_expired_at(103.0));
    CHECK(!rebased.is_expired_at(102.9));
}

} // namespace test_timeout

// ==== event (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_event {

namespace {

using namespace whale::event;

} // namespace

TEST_CASE(event_auto_reset_consumes_signal) {
    Event ev; // auto-reset by default
    CHECK(!ev.is_manual_reset());
    CHECK(!ev.is_signaled());
    CHECK(!ev.wait()); // unsignaled: fail-safe false
    CHECK(!ev.wait_for(1.0));

    ev.trigger();
    CHECK(ev.is_signaled());
    CHECK(ev.is_signaled()); // peek does not consume
    CHECK(ev.wait());
    CHECK(!ev.is_signaled()); // auto-reset consumed it
    CHECK(!ev.wait());
}

TEST_CASE(event_manual_reset_holds_signal) {
    Event ev{true};
    CHECK(ev.is_manual_reset());
    ev.trigger();
    CHECK(ev.wait());
    CHECK(ev.is_signaled()); // manual reset: still signaled
    CHECK(ev.wait());
    ev.reset();
    CHECK(!ev.is_signaled());
    CHECK(!ev.wait());
}

TEST_CASE(event_initially_signaled_and_mode_switch) {
    Event ev{false, true};
    CHECK(ev.is_signaled());
    CHECK(ev.wait());
    CHECK(!ev.is_signaled());

    ev.set_manual_reset(true);
    CHECK(ev.is_manual_reset());
    ev.trigger();
    CHECK(ev.wait());
    CHECK(ev.wait()); // now manual: repeatable
    ev.set_manual_reset(false);
    CHECK(ev.wait()); // consumes under the new mode
    CHECK(!ev.wait());

    Event ev2{true, true};
    CHECK(ev2.wait());
    CHECK(ev2.wait());
    ev2.reset();
    CHECK(!ev2.wait_for(0.25));
}

} // namespace test_event

// ==== lazysingle (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_lazysingle {


namespace {

using namespace whale;
using namespace whale::lazysingle;

struct Counter {
    static int constructed;
    static int destroyed;
    int value = 0;

    Counter() { ++constructed; }
    ~Counter() { ++destroyed; }
};
int Counter::constructed = 0;
int Counter::destroyed = 0;

using CounterSingleton = LazySingleton<Counter>;

} // namespace

TEST_CASE(lazysingle_constructs_once_on_first_get) {
    CounterSingleton::tear_down();
    Counter::constructed = 0;
    Counter::destroyed = 0;

    CHECK(CounterSingleton::try_get() == nullptr); // peek does not construct
    CHECK(Counter::constructed == 0);
    CHECK(!CounterSingleton::is_alive());

    Counter& first = CounterSingleton::get();
    CHECK(Counter::constructed == 1);
    first.value = 42;
    Counter& second = CounterSingleton::get();
    CHECK(&first == &second); // same instance
    CHECK(second.value == 42);
    CHECK(Counter::constructed == 1);
    CHECK(CounterSingleton::try_get() == &first);
    CHECK(CounterSingleton::is_alive());
}

TEST_CASE(lazysingle_teardown_and_reconstruct) {
    CounterSingleton::tear_down();
    Counter::constructed = 0;
    Counter::destroyed = 0;

    CounterSingleton::get().value = 7;
    CHECK(Counter::constructed == 1);

    CounterSingleton::tear_down();
    CHECK(Counter::destroyed == 1);
    CHECK(CounterSingleton::try_get() == nullptr);
    CHECK(!CounterSingleton::is_alive());

    // Tearing down again is a harmless no-op.
    CounterSingleton::tear_down();
    CHECK(Counter::destroyed == 1);

    // get() after teardown re-constructs (documented deviation
    // from the engine version, which forbids it).
    Counter& revived = CounterSingleton::get();
    CHECK(revived.value == 0);
    CHECK(Counter::constructed == 2);
    CounterSingleton::tear_down();
    CHECK(Counter::destroyed == 2);
}

TEST_CASE(lazysingle_independent_types) {
    struct Other {
        std::string name = "other";
    };
    using OtherSingleton = LazySingleton<Other>;
    OtherSingleton::tear_down();
    Other& other = OtherSingleton::get();
    CHECK(other.name == "other");
    CHECK(CounterSingleton::try_get() == nullptr); // unaffected
    OtherSingleton::tear_down();
}

} // namespace test_lazysingle

// ==== scatter (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_scatter {


namespace {

using namespace whale;
using namespace whale::scatter;

f64 len3(const Vec3& v) {
    return std::sqrt(static_cast<f64>(v.x) * v.x + static_cast<f64>(v.y) * v.y +
                     static_cast<f64>(v.z) * v.z);
}

f64 dot3(const Vec3& a, const Vec3& b) {
    return static_cast<f64>(a.x) * b.x + static_cast<f64>(a.y) * b.y + static_cast<f64>(a.z) * b.z;
}

} // namespace

TEST_CASE(scatter_unit_vectors_have_unit_length) {
    DeterministicRng rng(42);
    for (int i = 0; i < 200; ++i) {
        const Vec3 v = unit_vector(rng);
        CHECK_NEAR(len3(v), 1.0, 1e-5);
    }
    DeterministicRng rng2(7);
    for (int i = 0; i < 200; ++i) {
        const Vec2 v = unit_vector_2d(rng2);
        const f64 len = std::sqrt(static_cast<f64>(v.x) * v.x + static_cast<f64>(v.y) * v.y);
        CHECK_NEAR(len, 1.0, 1e-6);
    }
}

TEST_CASE(scatter_seeded_streams_reproduce) {
    DeterministicRng a(99);
    DeterministicRng b(99);
    for (int i = 0; i < 50; ++i) {
        const Vec3 va = unit_vector(a);
        const Vec3 vb = unit_vector(b);
        CHECK(va.x == vb.x && va.y == vb.y && va.z == vb.z);
    }
    DeterministicRng other(100);
    DeterministicRng mine(99);
    const Vec3 x1 = unit_vector(mine);
    const Vec3 x2 = unit_vector(other);
    CHECK(!(x1.x == x2.x && x1.y == x2.y && x1.z == x2.z));
}

TEST_CASE(scatter_points_in_volumes) {
    DeterministicRng rng(1234);
    for (int i = 0; i < 200; ++i) {
        const Vec3 p = point_in_unit_sphere(rng);
        CHECK(len3(p) <= 1.0);
        CHECK(len3(p) > 0.0);
    }
    const AABB box = AABB::from_min_max(Vec3{-2, 0, 3}, Vec3{4, 5, 9});
    for (int i = 0; i < 200; ++i) {
        const Vec3 p = point_in_box(rng, box);
        CHECK(p.x >= box.min.x && p.x <= box.max.x);
        CHECK(p.y >= box.min.y && p.y <= box.max.y);
        CHECK(p.z >= box.min.z && p.z <= box.max.z);
    }
    const Vec3 center{1, 2, 3};
    for (int i = 0; i < 200; ++i) {
        const Vec3 p = point_in_sphere(rng, center, 2.5f);
        const Vec3 d{p.x - center.x, p.y - center.y, p.z - center.z};
        CHECK(len3(d) <= 2.5 + 1e-5);
    }
    // Zero radius collapses to the center.
    const Vec3 at_center = point_in_sphere(rng, center, 0.0f);
    CHECK(at_center.x == center.x && at_center.y == center.y && at_center.z == center.z);
}

TEST_CASE(scatter_cone_and_hemisphere_constraints) {
    DeterministicRng rng(555);
    const Vec3 dir = Vec3{0.3f, 0.8f, -0.52f};
    const f32 inv = static_cast<f32>(1.0 / len3(dir));
    const Vec3 axis{dir.x * inv, dir.y * inv, dir.z * inv};
    const f64 cos_half = std::cos(0.5);
    for (int i = 0; i < 200; ++i) {
        const Vec3 v = cone_vector(rng, axis, 0.5f);
        CHECK_NEAR(len3(v), 1.0, 1e-5);
        CHECK(dot3(v, axis) >= cos_half - 1e-5);
    }
    // Degenerate half-angles.
    const Vec3 exact = cone_vector(rng, axis, 0.0f);
    CHECK_NEAR(exact.x, axis.x, 1e-6f);
    CHECK_NEAR(exact.y, axis.y, 1e-6f);
    CHECK_NEAR(exact.z, axis.z, 1e-6f);
    const Vec3 full = cone_vector(rng, axis, static_cast<f32>(3.2));
    CHECK_NEAR(len3(full), 1.0, 1e-5);
    // Degenerate direction falls back to +Y axis for zero cone.
    const Vec3 fallback = cone_vector(rng, Vec3{0, 0, 0}, 0.0f);
    CHECK(fallback.y == 1.0f);

    const Vec3 up{0, 1, 0};
    for (int i = 0; i < 200; ++i) {
        const Vec3 v = hemisphere_vector(rng, up);
        CHECK_NEAR(len3(v), 1.0, 1e-5);
        CHECK(v.y >= -1e-6f);
    }
}

TEST_CASE(scatter_range_helpers) {
    DeterministicRng rng(2024);
    for (int i = 0; i < 500; ++i) {
        const i64 v = rand_range_i64(rng, -5, 5);
        CHECK(v >= -5 && v <= 5);
        const f64 d = rand_range_f64(rng, 2.0, 3.0);
        CHECK(d >= 2.0 && d < 3.0);
    }
    CHECK(rand_range_i64(rng, 7, 7) == 7);
    CHECK(rand_range_i64(rng, 5, -5) >= -5); // swapped bounds tolerated
    bool saw_min = false;
    bool saw_max = false;
    DeterministicRng rng2(31);
    for (int i = 0; i < 200; ++i) {
        const i64 v = rand_range_i64(rng2, 0, 1);
        saw_min = saw_min || v == 0;
        saw_max = saw_max || v == 1;
    }
    CHECK(saw_min && saw_max);
    CHECK_NEAR(rand_range_f64(rng, 4.0, 4.0), 4.0, 0.0);
}

} // namespace test_scatter

// ==== sobol (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_sobol {


namespace {

using namespace whale;
using namespace whale::sobol;

bool near(f32 a, f32 b, f32 tol = 1e-6f) { return std::abs(a - b) <= tol; }

} // namespace

TEST_CASE(sobol_dimension_one_is_van_der_corput) {
    // Dimension 1 in the engine table is the classic base-2
    // van der Corput sequence: 0, 1/2, 1/4, 3/4, 1/8, ...
    const f32 expected[] = {0.0f, 0.5f, 0.25f, 0.75f, 0.125f, 0.625f, 0.375f, 0.875f};
    for (u32 index = 0; index < 8; ++index) {
        CHECK(near(Sobol::evaluate(index, 1), expected[index]));
    }
}

TEST_CASE(sobol_dimension_zero_counts_up_in_low_bits) {
    // Dimension 0 direction numbers are 1, 2, 4, ... so the
    // value is index * 2^-24 for small indices.
    CHECK(Sobol::evaluate(0, 0) == 0.0f);
    CHECK(near(Sobol::evaluate(1, 0), 5.96046448e-08f, 1e-12f));
    CHECK(near(Sobol::evaluate(0x800000u, 0), 0.5f));
    CHECK(near(Sobol::evaluate(0xFFFFFFu, 0), 16777215.0f / 16777216.0f, 1e-6f));
}

TEST_CASE(sobol_dimension_two_golden_prefix) {
    // From the standard direction numbers for this dimension.
    const f32 expected[] = {0.0f,   0.5f,  0.75f, 0.25f,
                            0.625f, 0.125f, 0.375f, 0.875f};
    for (u32 index = 0; index < 8; ++index) {
        CHECK(near(Sobol::evaluate(index, 2), expected[index], 1e-6f));
    }
}

TEST_CASE(sobol_next_matches_evaluate_everywhere) {
    for (int dim = 0; dim <= Sobol::max_dimension; ++dim) {
        f32 value = Sobol::evaluate(0, dim);
        CHECK(near(value, 0.0f));
        for (u32 index = 1; index <= 1024; ++index) {
            value = Sobol::next(index, dim, value);
            const f32 direct = Sobol::evaluate(index, dim);
            if (!near(value, direct, 1e-7f)) {
                CHECK(false);
                break;
            }
        }
        CHECK(Sobol::next(0, dim, 0.375f) == 0.375f); // index 0 passthrough
    }
}

TEST_CASE(sobol_seed_scrambles_by_xor) {
    CHECK(near(Sobol::evaluate(0, 1, 0x800000u), 0.5f));
    CHECK(near(Sobol::evaluate(1, 1, 0x800000u), 0.0f));
    // Seed is masked to 24 bits.
    CHECK(near(Sobol::evaluate(0, 3, 0xFF000000u), 0.0f));
    CHECK(near(Sobol::evaluate(0, 3, 0x12345678u), Sobol::evaluate(0, 3, 0x345678u)));
}

TEST_CASE(sobol_values_stay_in_unit_interval) {
    for (int dim = 0; dim <= Sobol::max_dimension; ++dim) {
        for (u32 index = 0; index < 4096; ++index) {
            const f32 value = Sobol::evaluate(index * 2654435761u, dim);
            CHECK(value >= 0.0f && value < 1.0f);
        }
    }
}

TEST_CASE(sobol_gray_numbers_match_cumulative_xor) {
    // Spot-check against the engine Gray table entries.
    CHECK(Sobol::gray_number(1, 0) == 0x800000u);
    CHECK(Sobol::gray_number(1, 1) == 0xC00000u);
    CHECK(Sobol::gray_number(1, 2) == 0xE00000u);
    CHECK(Sobol::gray_number(2, 1) == 0x400000u);
    CHECK(Sobol::gray_number(2, 3) == 0x100000u);
    CHECK(Sobol::direction_number(1, 0) == 0x800000u);
    CHECK(Sobol::direction_number(0, 23) == 0x800000u);
    CHECK(Sobol::direction_number(0, 24) == 0u);
    CHECK(Sobol::direction_number(99, 0) == 0u);
    CHECK(Sobol::direction_number(1, 32) == 0u);
}

TEST_CASE(sobol_sequence_generator_and_invalid_dimension) {
    Sequence sequence{1};
    CHECK(sequence.current() == 0.0f);
    CHECK(sequence.index() == 0u);
    CHECK(sequence.next_value() == 0.5f);
    CHECK(sequence.next_value() == 0.25f);
    CHECK(sequence.index() == 2u);
    sequence.reset();
    CHECK(sequence.current() == 0.0f);
    CHECK(sequence.next_value() == 0.5f);

    CHECK(Sobol::evaluate(7, -1) == 0.0f);
    CHECK(Sobol::evaluate(7, 16) == 0.0f);
    CHECK(Sobol::next(3, 99, 0.25f) == 0.25f);
    Sequence invalid{42};
    CHECK(invalid.next_value() == 0.0f);
}

TEST_CASE(sobol_first_block_covers_unit_interval_evenly) {
    // The first 2^k values of any real dimension (1..) are a
    // permutation of the 2^k dyadic buckets (low-discrepancy
    // property). Dimension 0 is the degenerate counter and is
    // excluded: its first values all sit in bucket 0 by design.
    for (int dim = 1; dim <= 5; ++dim) {
        bool seen[16] = {};
        for (u32 index = 0; index < 16; ++index) {
            const f32 value = Sobol::evaluate(index, dim);
            const int bucket = static_cast<int>(value * 16.0f);
            CHECK(bucket >= 0 && bucket < 16);
            if (bucket >= 0 && bucket < 16) {
                CHECK(!seen[bucket]);
                seen[bucket] = true;
            }
        }
    }
}

} // namespace test_sobol

// ==== halton (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_halton {


namespace {

using namespace whale;
// No using-directive for whale::halton: the function halton::halton()
// would be ambiguous with its own namespace.

bool near(f32 a, f32 b, f32 tol = 1e-6f) { return std::abs(a - b) <= tol; }

} // namespace

TEST_CASE(halton_base_two_is_van_der_corput) {
    const f32 expected[] = {0.0f, 0.5f, 0.25f, 0.75f, 0.125f, 0.625f, 0.375f, 0.875f};
    for (u32 index = 0; index < 8; ++index) {
        CHECK(near(halton::halton(index, 2), expected[index]));
    }
    // Cross-check: Sobol dimension 1 is the same sequence.
    for (u32 index = 0; index < 4096; ++index) {
        CHECK(halton::halton(index, 2) == sobol::Sobol::evaluate(index, 1));
    }
}

TEST_CASE(halton_base_three_golden) {
    const f32 expected[] = {0.0f,     1.0f / 3.0f, 2.0f / 3.0f, 1.0f / 9.0f, 4.0f / 9.0f,
                            7.0f / 9.0f, 2.0f / 9.0f, 5.0f / 9.0f, 8.0f / 9.0f, 1.0f / 27.0f};
    for (u32 index = 0; index < 10; ++index) {
        CHECK(near(halton::halton(index, 3), expected[index], 1e-6f));
    }
}

TEST_CASE(halton_base_five_and_large_index) {
    CHECK(near(halton::halton(1, 5), 0.2f));
    CHECK(near(halton::halton(5, 5), 0.04f));  // digit 0 then 1 at 5^-2
    CHECK(near(halton::halton(25, 5), 0.008f)); // 5^-3
    CHECK(near(halton::halton(1u << 23, 2), 5.96046448e-08f, 1e-12f));
    CHECK(near(halton::halton(1024, 2), 1.0f / 2048.0f, 1e-9f));
}

TEST_CASE(halton_invalid_bases_yield_zero) {
    CHECK(halton::halton(7, 0) == 0.0f);
    CHECK(halton::halton(7, 1) == 0.0f);
    CHECK(halton::halton(0, 2) == 0.0f);
}

TEST_CASE(halton_2d_points) {
    const Vec2 first = halton::halton_2d(1);
    CHECK(near(first.x, 0.5f));
    CHECK(near(first.y, 1.0f / 3.0f));
    const Vec2 second = halton::halton_2d(2);
    CHECK(near(second.x, 0.25f));
    CHECK(near(second.y, 2.0f / 3.0f));
    const Vec2 third = halton::halton_2d(3);
    CHECK(near(third.x, 0.75f));
    CHECK(near(third.y, 1.0f / 9.0f));
}

TEST_CASE(halton_point_custom_bases) {
    const std::vector<f32> point = halton::halton_point(1, std::array<u32, 3>{2u, 3u, 5u});
    REQUIRE(point.size() == 3u);
    CHECK(near(point[0], 0.5f));
    CHECK(near(point[1], 1.0f / 3.0f));
    CHECK(near(point[2], 0.2f));
    CHECK(halton::halton_point(3, std::span<const u32>{}).empty());
}

TEST_CASE(halton_values_stay_below_one) {
    for (const u32 base : {2u, 3u, 5u, 7u, 16u, 100u}) {
        for (u32 index = 0; index < 2000; ++index) {
            const f32 value = halton::halton(index, base);
            CHECK(value >= 0.0f && value < 1.0f);
        }
    }
}

} // namespace test_halton

// ==== rbmap (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_rbmap {


namespace {

using namespace whale;
using namespace whale::rbmap;

// Deterministic LCG for the oracle comparison below.
struct Lcg {
    u64 state = 0x9E3779B97F4A7C15ull;
    u32 next() {
        state = state * 6364136223846793005ull + 1442695040888963407ull;
        return static_cast<u32>(state >> 33u);
    }
};

bool same_pairs(const RbMap<int, int>& tree, const std::map<int, int>& oracle) {
    if (tree.size() != oracle.size()) {
        return false;
    }
    auto oracle_it = oracle.begin();
    for (auto it = tree.begin(); it != tree.end(); ++it, ++oracle_it) {
        if (oracle_it == oracle.end() || it->first != oracle_it->first ||
            it->second != oracle_it->second) {
            return false;
        }
    }
    return oracle_it == oracle.end();
}

} // namespace

TEST_CASE(rbmap_basic_insert_find_erase) {
    RbMap<int, std::string> tree;
    CHECK(tree.empty());
    CHECK(tree.find(1) == tree.end());
    CHECK(tree.insert(2, "two"));
    CHECK(tree.insert(1, "one"));
    CHECK(tree.insert(3, "three"));
    CHECK(!tree.insert(2, "TWO")); // overwrite reports false
    CHECK(tree.size() == 3u);
    CHECK(tree.contains(2));
    CHECK(tree.find(2)->second == "TWO");
    CHECK(tree.find(9) == tree.end());
    CHECK(tree.validate());

    CHECK(tree.erase(2));
    CHECK(!tree.erase(2));
    CHECK(tree.size() == 2u);
    CHECK(tree.validate());

    tree.clear();
    CHECK(tree.empty());
    CHECK(tree.validate());
}

TEST_CASE(rbmap_iteration_order_and_bounds) {
    RbMap<int, int> tree;
    for (int i = 0; i < 20; ++i) {
        tree.insert(i * 7 % 20, i);
    }
    CHECK(tree.validate());
    int previous = -1;
    for (auto it = tree.begin(); it != tree.end(); ++it) {
        CHECK(it->first > previous);
        previous = it->first;
    }
    CHECK(previous == 19);
    CHECK(tree.lower_bound(10)->first == 10);
    CHECK(tree.lower_bound(20) == tree.end());
    CHECK(tree.upper_bound(10)->first == 11);
    CHECK(tree.upper_bound(19) == tree.end());
    CHECK(tree.begin()->first == 0);
    // Reverse walk with --.
    auto last = tree.end();
    --last;
    CHECK(last->first == 19);
}

TEST_CASE(rbmap_oracle_random_operations) {
    RbMap<int, int> tree;
    std::map<int, int> oracle;
    Lcg rng;
    for (int step = 0; step < 4000; ++step) {
        const int key = static_cast<int>(rng.next() % 300u);
        if (rng.next() % 3u == 0u) {
            const bool erased_tree = tree.erase(key);
            const bool erased_oracle = oracle.erase(key) > 0;
            CHECK(erased_tree == erased_oracle);
        } else {
            const int value = static_cast<int>(rng.next() % 1000u);
            const bool inserted_tree = tree.insert(key, value);
            const bool inserted_oracle = oracle.emplace(key, value).second;
            CHECK(inserted_tree == inserted_oracle);
            if (!inserted_oracle) {
                tree.find(key)->second = value;
                oracle[key] = value;
            }
        }
        if (step % 251 == 0) {
            CHECK(tree.validate());
            CHECK(same_pairs(tree, oracle));
        }
    }
    CHECK(tree.validate());
    CHECK(same_pairs(tree, oracle));

    // Drain in key order, validating along the way.
    while (!oracle.empty()) {
        const int key = oracle.begin()->first;
        CHECK(tree.erase(key));
        oracle.erase(oracle.begin());
        if (oracle.size() % 37u == 0u) {
            CHECK(tree.validate());
        }
    }
    CHECK(tree.empty());
    CHECK(tree.validate());
}

TEST_CASE(rbmap_custom_comparator_and_move) {
    RbMap<int, int, std::greater<int>> descending;
    descending.insert(1, 10);
    descending.insert(3, 30);
    descending.insert(2, 20);
    CHECK(descending.validate());
    CHECK(descending.begin()->first == 3);
    CHECK(descending.find(2)->second == 20);

    RbMap<int, int> source;
    source.insert(7, 70);
    RbMap<int, int> moved(std::move(source));
    CHECK(moved.size() == 1u);
    CHECK(moved.find(7)->second == 70);
    CHECK(moved.validate());
    CHECK(source.empty());
}

} // namespace test_rbmap

// ==== sortset (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_sortset {


namespace {

using namespace whale;
using namespace whale::sortset;

struct Item {
    int key = 0;
    int payload = 0;
};
struct ItemLess {
    bool operator()(const Item& a, const Item& b) const { return a.key < b.key; }
};

struct ByLengthThenWord {
    bool operator()(const std::string& a, const std::string& b) const {
        if (a.size() != b.size()) {
            return a.size() < b.size();
        }
        return a < b;
    }
};

bool ints_eq(const std::vector<int>& actual, std::initializer_list<int> expected) {
    return actual == std::vector<int>{expected};
}

} // namespace

TEST_CASE(sortset_keeps_sorted_unique_order) {
    SortedSet<int> values{5, 1, 3, 1, 4, 5, 2};
    CHECK(values.size() == 5u);
    CHECK(values.validate());
    CHECK(ints_eq(values.array(), {1, 2, 3, 4, 5}));
    CHECK(values.contains(3));
    CHECK(!values.contains(6));
    CHECK(values.index_of(4).value_or(99u) == 3u);
    CHECK(!values.index_of(9).has_value());
    CHECK(values.lower_bound_index(3) == 2u);
    CHECK(values.lower_bound_index(0) == 0u);
    CHECK(values.lower_bound_index(99) == 5u);
}

TEST_CASE(sortset_add_replaces_payload_find_or_add_keeps) {
    SortedSet<Item, ItemLess> items;
    const auto first = items.add(Item{7, 70});
    CHECK(!first.already_present);
    CHECK(first.index == 0u);

    const auto replaced = items.add(Item{7, 71});
    CHECK(replaced.already_present);
    CHECK(replaced.index == 0u);
    CHECK(items.size() == 1u);
    CHECK(items.find(Item{7, 0}) != nullptr);
    CHECK(items.find(Item{7, 0})->payload == 71);

    bool already = false;
    Item* kept = items.find_or_add(Item{7, 99}, &already);
    CHECK(already);
    CHECK(kept != nullptr && kept->payload == 71); // original kept

    bool already2 = true;
    Item* inserted = items.find_or_add(Item{3, 30}, &already2);
    CHECK(!already2);
    CHECK(inserted != nullptr && inserted->payload == 30);
    CHECK(items.size() == 2u);
    CHECK(items[0].key == 3); // sorted by key
}

TEST_CASE(sortset_remove_and_positional_access) {
    SortedSet<int> values{10, 20, 30, 40};
    CHECK(!values.remove(25));
    CHECK(values.remove(20));
    CHECK(ints_eq(values.array(), {10, 30, 40}));
    CHECK(values.at(1) != nullptr && *values.at(1) == 30);
    CHECK(values.at(3) == nullptr);
    CHECK(values[2] == 40);
    CHECK(values.find_arbitrary() != nullptr && *values.find_arbitrary() == 40);
    CHECK(values.find(999) == nullptr);

    const SortedSet<int> empty_set;
    CHECK(empty_set.find_arbitrary() == nullptr);
    CHECK(empty_set.find(1) == nullptr);
}

TEST_CASE(sortset_append_semantics) {
    SortedSet<Item, ItemLess> items;
    items.add(Item{1, 10});
    items.append(std::initializer_list<Item>{Item{2, 20}, Item{1, 11}});
    CHECK(items.size() == 2u);
    CHECK(items.find(Item{1, 0})->payload == 11); // incoming wins

    SortedSet<Item, ItemLess> source;
    source.add(Item{3, 30});
    source.add(Item{4, 40});
    items.append(std::move(source));
    CHECK(source.empty());
    CHECK(items.size() == 4u);
    CHECK(items.validate());

    const int more[] = {5, 6};
    SortedSet<int> numbers{1, 2};
    numbers.append(more);
    CHECK(ints_eq(numbers.array(), {1, 2, 5, 6}));
}

TEST_CASE(sortset_merge_operations) {
    const SortedSet<int> a{1, 2, 3, 5, 8};
    const SortedSet<int> b{2, 3, 4, 8, 9};
    CHECK(ints_eq(a.union_with(b).array(), {1, 2, 3, 4, 5, 8, 9}));
    CHECK(ints_eq(a.intersect_with(b).array(), {2, 3, 8}));
    CHECK(ints_eq(a.difference_with(b).array(), {1, 5}));
    CHECK(ints_eq(b.difference_with(a).array(), {4, 9}));
    // Operands untouched.
    CHECK(ints_eq(a.array(), {1, 2, 3, 5, 8}));

    const SortedSet<int> empty_set;
    CHECK(ints_eq(a.union_with(empty_set).array(), {1, 2, 3, 5, 8}));
    CHECK(a.intersect_with(empty_set).empty());
    CHECK(ints_eq(a.difference_with(empty_set).array(), {1, 2, 3, 5, 8}));
    CHECK(a.difference_with(a).empty());
}

TEST_CASE(sortset_custom_compare) {
    SortedSet<std::string, ByLengthThenWord> words{"pear", "fig", "apple", "kiwi", "fig"};
    CHECK(words.size() == 4u);
    // By (length, word): fig(3), kiwi/pear(4), apple(5).
    CHECK(ints_eq(std::vector<int>{static_cast<int>(words[0].size()),
                                    static_cast<int>(words[1].size()),
                                    static_cast<int>(words[2].size()),
                                    static_cast<int>(words[3].size())},
                  {3, 4, 4, 5}));
    CHECK(words[1] == "kiwi");
    CHECK(words[2] == "pear");
    CHECK(words.validate());
}

TEST_CASE(sortset_clear_reserve_and_equality) {
    SortedSet<int> values;
    values.reserve(64);
    CHECK(values.capacity() >= 64u);
    values.add(2);
    values.add(1);
    const SortedSet<int> same{1, 2};
    CHECK(values == same);
    values.clear();
    CHECK(values.empty());
    CHECK(values.capacity() >= 64u); // capacity kept by clear
    values.shrink_to_fit();
}

TEST_CASE(sortset_random_against_std_set) {
    SortedSet<int> values;
    std::set<int> oracle;
    std::mt19937 rng{777};
    for (int i = 0; i < 1200; ++i) {
        const int value = static_cast<int>(rng() % 300);
        const int op = static_cast<int>(rng() % 3);
        if (op == 0) {
            const bool existed = oracle.count(value) != 0;
            CHECK(values.add(value).already_present == existed);
            oracle.insert(value);
        } else if (op == 1) {
            CHECK(values.remove(value) == (oracle.erase(value) != 0));
        } else {
            CHECK(values.contains(value) == (oracle.count(value) != 0));
        }
        CHECK(values.size() == oracle.size());
    }
    CHECK(values.validate());
    const std::vector<int> expected{oracle.begin(), oracle.end()};
    CHECK(values.array() == expected);
}

} // namespace test_sortset

// ==== sortmap (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_sortmap {


namespace {

using namespace whale;
using namespace whale::sortmap;

} // namespace

TEST_CASE(sortmap_sorted_unique_keys) {
    SortedMap<int, std::string> scores{{30, "c"}, {10, "a"}, {20, "b"}};
    CHECK(scores.size() == 3u);
    CHECK(scores.validate());
    CHECK((scores.keys() == std::vector<int>{10, 20, 30}));
    CHECK((scores.values() == std::vector<std::string>{"a", "b", "c"}));
    CHECK(scores.contains(20));
    CHECK(!scores.contains(15));
    CHECK(scores.index_of(30).value_or(99u) == 2u);
    CHECK(scores.lower_bound_index(25) == 2u);
}

TEST_CASE(sortmap_add_sets_find_or_add_keeps) {
    SortedMap<int, int> values;
    int* stored = values.add(7, 70);
    REQUIRE(stored != nullptr);
    CHECK(*stored == 70);

    values.add(7, 71); // sets: replaces
    CHECK(values.size() == 1u);
    CHECK(*values.find(7) == 71);

    int* kept = values.find_or_add(7);
    REQUIRE(kept != nullptr);
    CHECK(*kept == 71); // kept, not reset

    int* inserted = values.find_or_add(3);
    REQUIRE(inserted != nullptr);
    CHECK(*inserted == 0); // default-inserted
    CHECK(values.size() == 2u);
    CHECK(values[3] == 0); // operator[] precondition form
    CHECK(values.at(3) != nullptr);
    CHECK(values.at(999) == nullptr);
}

TEST_CASE(sortmap_set_default_resets_existing) {
    SortedMap<int, int> values{{1, 100}, {2, 200}};
    values.set_default(2);
    CHECK(*values.find(2) == 0);
    values.set_default(3);
    CHECK(values.size() == 3u);
    CHECK(*values.find(3) == 0);
    CHECK(values.validate());
}

TEST_CASE(sortmap_find_ref_and_find_key) {
    const SortedMap<int, std::string> scores{{1, "one"}, {2, "two"}};
    CHECK(scores.find_ref(1) == "one");
    CHECK(scores.find_ref(9).empty()); // default
    CHECK(scores.find_ref(9, "fallback") == "fallback");
    const int* key = scores.find_key("two");
    REQUIRE(key != nullptr);
    CHECK(*key == 2);
    CHECK(scores.find_key("missing") == nullptr);
}

TEST_CASE(sortmap_remove_variants) {
    SortedMap<std::string, int> ages{{"amy", 30}, {"bo", 20}, {"cy", 40}};
    CHECK(!ages.remove("zed"));

    int removed_value = -1;
    CHECK(!ages.remove_and_copy("zed", removed_value));
    CHECK(removed_value == -1); // untouched on miss

    CHECK(ages.remove_and_copy("bo", removed_value));
    CHECK(removed_value == 20);
    CHECK(ages.size() == 2u);

    const auto taken = ages.find_and_remove("amy");
    REQUIRE(taken.has_value());
    CHECK(*taken == 30);
    CHECK(!ages.find_and_remove("amy").has_value());
    CHECK(ages.find("amy") == nullptr);
    CHECK(ages.validate());
}

TEST_CASE(sortmap_append_other_wins_and_move_empties) {
    SortedMap<int, int> base{{1, 10}, {2, 20}};
    const SortedMap<int, int> extra{{2, 22}, {3, 30}};
    base.append(extra);
    CHECK(base.size() == 3u);
    CHECK(*base.find(2) == 22);

    SortedMap<int, int> moved{{4, 40}, {5, 50}};
    base.append(std::move(moved));
    CHECK(moved.empty());
    CHECK(base.size() == 5u);
    CHECK((base.keys() == std::vector<int>{1, 2, 3, 4, 5}));
    CHECK(base.validate());
}

TEST_CASE(sortmap_positional_and_arbitrary) {
    SortedMap<int, int> values{{5, 50}, {1, 10}, {3, 30}};
    const auto* first = values.at_position(0);
    REQUIRE(first != nullptr);
    CHECK(first->first == 1 && first->second == 10);
    CHECK(values.at_position(3) == nullptr);
    const auto* arbitrary = values.find_arbitrary();
    REQUIRE(arbitrary != nullptr);
    CHECK(arbitrary->first == 5); // largest key, engine's fast choice

    const SortedMap<int, int> empty_map;
    CHECK(empty_map.find_arbitrary() == nullptr);
    CHECK(empty_map.at_position(0) == nullptr);
}

TEST_CASE(sortmap_custom_compare_descending) {
    SortedMap<int, std::string, std::greater<int>> ranked;
    ranked.add(1, "low");
    ranked.add(9, "high");
    ranked.add(5, "mid");
    CHECK((ranked.keys() == std::vector<int>{9, 5, 1}));
    CHECK(ranked.validate());
    CHECK(*ranked.find(5) == "mid");
}

TEST_CASE(sortmap_random_against_std_map) {
    SortedMap<int, int> values;
    std::map<int, int> oracle;
    std::mt19937 rng{4242};
    for (int i = 0; i < 1200; ++i) {
        const int key = static_cast<int>(rng() % 250);
        const int op = static_cast<int>(rng() % 4);
        if (op == 0) {
            values.add(key, key * 10 + op);
            oracle[key] = key * 10 + op;
        } else if (op == 1) {
            CHECK(values.remove(key) == (oracle.erase(key) != 0));
        } else if (op == 2) {
            const bool matches = values.contains(key) == (oracle.count(key) != 0);
            CHECK(matches);
        } else {
            int* kept = values.find_or_add(key);
            oracle.emplace(key, 0);
            REQUIRE(kept != nullptr);
            CHECK(*kept == oracle[key]);
        }
        CHECK(values.size() == oracle.size());
    }
    CHECK(values.validate());
    std::vector<int> expected_keys;
    std::vector<int> expected_values;
    for (const auto& [key, value] : oracle) {
        expected_keys.push_back(key);
        expected_values.push_back(value);
    }
    CHECK(values.keys() == expected_keys);
    CHECK(values.values() == expected_values);
}

} // namespace test_sortmap

// ==== binheap (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_binheap {


namespace {

using namespace whale;
using namespace whale::binheap;

std::vector<int> drain_keys(IndexedHeap<int>& heap) {
    std::vector<int> keys;
    while (const auto top = heap.top()) {
        const int* key = heap.key_of(*top);
        keys.push_back(key != nullptr ? *key : -1);
        heap.pop();
    }
    return keys;
}

} // namespace

TEST_CASE(binheap_smallest_key_on_top) {
    IndexedHeap<int> heap;
    CHECK(heap.empty());
    CHECK(!heap.top().has_value());
    CHECK(!heap.pop().has_value());

    CHECK(heap.add(30, 0));
    CHECK(heap.add(10, 1));
    CHECK(heap.add(20, 2));
    CHECK(heap.size() == 3u);
    CHECK(heap.top().has_value() && *heap.top() == 1u);
    CHECK(heap.key_of(1) != nullptr && *heap.key_of(1) == 10);
    CHECK(heap.peek_at(0) == heap.top());
    CHECK(!heap.peek_at(3).has_value());

    const std::vector<int> keys = drain_keys(heap);
    CHECK((keys == std::vector<int>{10, 20, 30}));
    CHECK(heap.empty());
    CHECK(!heap.is_present(1));
}

TEST_CASE(binheap_misuse_is_reported_not_fatal) {
    IndexedHeap<int> heap;
    CHECK(heap.add(5, 7));
    CHECK(!heap.add(9, 7)); // index already present: unchanged
    CHECK(*heap.key_of(7) == 5);
    CHECK(heap.size() == 1u);

    CHECK(!heap.update(1, 8)); // absent index
    CHECK(!heap.remove(8));
    CHECK(heap.key_of(8) == nullptr);
    CHECK(!heap.is_present(8));
    CHECK(heap.is_present(7));

    CHECK(heap.update(1, 7));
    CHECK(*heap.key_of(7) == 1);
    CHECK(heap.remove(7));
    CHECK(!heap.remove(7));
    CHECK(heap.empty());
}

TEST_CASE(binheap_update_sifts_both_ways) {
    IndexedHeap<int> heap;
    heap.add(10, 0);
    heap.add(20, 1);
    heap.add(30, 2);
    heap.add(40, 3);

    // Promote the largest to the top by lowering its key.
    CHECK(heap.update(5, 3));
    CHECK(*heap.top() == 3u);

    // Demote the top by raising its key; 10 (index 0) takes over.
    CHECK(heap.update(50, 3));
    CHECK(*heap.top() == 0u);

    const std::vector<int> keys = drain_keys(heap);
    CHECK((keys == std::vector<int>{10, 20, 30, 50}));
}

TEST_CASE(binheap_remove_middle_keeps_order) {
    IndexedHeap<int> heap;
    for (int i = 0; i < 8; ++i) {
        heap.add((i + 1) * 10, static_cast<u32>(i));
    }
    CHECK(heap.remove(3)); // key 40, somewhere inside
    CHECK(heap.remove(0)); // key 10, the top at the time
    CHECK(heap.size() == 6u);
    const std::vector<int> keys = drain_keys(heap);
    CHECK((keys == std::vector<int>{20, 30, 50, 60, 70, 80}));
}

TEST_CASE(binheap_clear_release_and_growth) {
    IndexedHeap<int> heap{4, 8};
    CHECK(heap.heap_capacity() >= 4u);
    CHECK(heap.index_capacity() >= 8u);

    // Far indexes and many elements force internal growth.
    for (int i = 0; i < 200; ++i) {
        CHECK(heap.add(200 - i, static_cast<u32>(1000 + i)));
    }
    CHECK(heap.size() == 200u);
    CHECK(heap.index_capacity() > 1000u);
    CHECK(*heap.top() == 1199u); // key 1 lives at index 1000 + 199

    heap.clear();
    CHECK(heap.empty());
    CHECK(!heap.is_present(1199));
    CHECK(heap.index_capacity() > 1000u); // capacities survive clear

    heap.add(1, 0);
    heap.release();
    CHECK(heap.empty());
    CHECK(heap.index_capacity() == 0u);
    CHECK(heap.add(2, 0)); // usable again after release
    CHECK(*heap.top() == 0u);
}

TEST_CASE(binheap_stress_against_sorted_oracle) {
    IndexedHeap<int> heap;
    std::map<u32, int> present; // index -> key (keys kept unique)
    std::set<int> used_keys;
    std::mt19937 rng{12345};

    auto fresh_key = [&used_keys, &rng] {
        int key = 0;
        do {
            key = static_cast<int>(rng() % 100000);
        } while (!used_keys.insert(key).second);
        return key;
    };

    for (int i = 0; i < 1500; ++i) {
        const u32 index = static_cast<u32>(rng() % 220);
        const int op = static_cast<int>(rng() % 4);
        if (op == 0) { // add
            const int key = fresh_key();
            const bool expected = present.find(index) == present.end();
            CHECK(heap.add(key, index) == expected);
            if (expected) {
                present[index] = key;
            } else {
                used_keys.erase(key);
            }
        } else if (op == 1) { // update
            const int key = fresh_key();
            const bool expected = present.find(index) != present.end();
            CHECK(heap.update(key, index) == expected);
            if (expected) {
                used_keys.erase(present[index]);
                present[index] = key;
            } else {
                used_keys.erase(key);
            }
        } else if (op == 2) { // remove
            const bool expected = present.find(index) != present.end();
            CHECK(heap.remove(index) == expected);
            if (expected) {
                used_keys.erase(present[index]);
                present.erase(index);
            }
        } else { // pop must yield the minimum key's index
            const auto popped = heap.pop();
            if (present.empty()) {
                CHECK(!popped.has_value());
            } else {
                int best_key = present.begin()->second;
                u32 best_index = present.begin()->first;
                for (const auto& [idx, key] : present) {
                    if (key < best_key) {
                        best_key = key;
                        best_index = idx;
                    }
                }
                REQUIRE(popped.has_value());
                CHECK(*popped == best_index);
                used_keys.erase(best_key);
                present.erase(best_index);
            }
        }
        CHECK(heap.size() == present.size());
        if (!present.empty()) {
            const auto top = heap.top();
            REQUIRE(top.has_value());
            CHECK(heap.key_of(*top) != nullptr);
            CHECK(*heap.key_of(*top) == [&] {
                int best = present.begin()->second;
                for (const auto& entry : present) {
                    best = std::min(best, entry.second);
                }
                return best;
            }());
        }
    }

    // Drain: keys must come out in ascending order.
    const std::vector<int> keys = drain_keys(heap);
    CHECK(std::is_sorted(keys.begin(), keys.end()));
    CHECK(keys.size() == present.size());
}

} // namespace test_binheap

// ==== chunked (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_chunked {


namespace {

using namespace whale;
using namespace whale::chunked;

struct Big {
    double a = 0.0;
    double b = 0.0;
    double c = 0.0;
    char pad[64] = {};
};

} // namespace

TEST_CASE(chunked_empty_and_sized_ctor) {
    ChunkedArray<int, 64> values;
    CHECK(values.empty());
    CHECK(values.size() == 0u);
    CHECK(values.chunk_count() == 0u);
    CHECK((ChunkedArray<int, 64>::elements_per_chunk == 16u));
    CHECK(values.at(0) == nullptr);

    ChunkedArray<int, 64> sized{5};
    CHECK(sized.size() == 5u);
    CHECK(sized[4] == 0); // default slots
    CHECK(sized.chunk_count() == 1u);
    CHECK(sized.is_valid_index(4));
    CHECK(!sized.is_valid_index(5));
}

TEST_CASE(chunked_addresses_stable_across_growth) {
    ChunkedArray<int, 64> values;
    values.add_element(111);
    for (int i = 1; i < 16; ++i) {
        values.add_element(i);
    }
    int* first = &values[0];
    int* boundary = &values[15];
    for (int i = 16; i < 600; ++i) {
        values.add_element(i * 2);
    }
    CHECK(values.chunk_count() == 38u); // ceil(600 / 16)
    CHECK(values.capacity_elements() >= 600u);
    CHECK(&values[0] == first); // never relocated
    CHECK(&values[15] == boundary);
    CHECK(*first == 111);
    CHECK(values[599] == 1198);
}

TEST_CASE(chunked_add_returns_old_size_and_defaults) {
    ChunkedArray<int, 64> values{3};
    const usize old = values.add(4);
    CHECK(old == 3u);
    CHECK(values.size() == 7u);
    CHECK(values[6] == 0);
    CHECK(values.add(0) == 7u);
    CHECK(values.size() == 7u);
    CHECK(values.add() == 7u); // default count 1
    CHECK(values.size() == 8u);
}

TEST_CASE(chunked_emplace_and_mutation) {
    ChunkedArray<std::string, 128> words;
    CHECK(words.emplace(3, 'x') == 0u);
    CHECK(words.emplace("hello") == 1u);
    words[0] += "y";
    CHECK(words[0] == "xxx" + std::string("y") || words[0] == "xxxy");
    CHECK(words[1] == "hello");
    CHECK(words.at(2) == nullptr);
    CHECK(words.at(1) != nullptr && *words.at(1) == "hello");
}

TEST_CASE(chunked_append_and_self_append) {
    ChunkedArray<int, 64> values;
    const int seed[] = {1, 2, 3};
    values.append(seed);
    const int more[] = {4, 5};
    values.append(more);
    values += std::span<const int>{more};
    CHECK(values.size() == 7u);
    CHECK(values[0] == 1 && values[6] == 5);

    values += values; // self-append snapshots first
    CHECK(values.size() == 14u);
    CHECK(values[7] == 1);
    CHECK(values[13] == 5);
}

TEST_CASE(chunked_linear_copy_and_move) {
    ChunkedArray<int, 64> values;
    for (int i = 0; i < 20; ++i) {
        values.add_element(i + 1);
    }
    std::vector<int> destination{999};
    values.copy_to_linear(destination);
    CHECK(destination.size() == 21u);
    CHECK(destination[0] == 999); // prefix preserved
    CHECK(destination[20] == 20);
    CHECK(values.size() == 20u);

    values.move_to_linear(destination);
    CHECK(destination.size() == 41u);
    CHECK(values.empty());
    CHECK(values.chunk_count() == 0u);
}

TEST_CASE(chunked_copy_deep_move_steals) {
    ChunkedArray<std::string, 64> original;
    original.add_element("one");
    original.add_element("two");

    ChunkedArray<std::string, 64> copy = original;
    copy[0] = "changed";
    CHECK(original[0] == "one"); // deep copy

    ChunkedArray<std::string, 64> moved = std::move(original);
    CHECK(original.size() == 0u);
    CHECK(moved.size() == 2u);
    CHECK(moved[1] == "two");
}

TEST_CASE(chunked_reserve_clear_and_iteration) {
    ChunkedArray<int, 64> values;
    values.reserve(1000);
    CHECK(values.chunk_count() == 0u); // pointer capacity only
    CHECK(values.capacity_elements() == 0u);

    int sum = 0;
    for (int i = 0; i < 50; ++i) {
        values.add_element(i);
    }
    for (const int value : values) {
        sum += value;
    }
    CHECK(sum == 49 * 50 / 2);
    CHECK(values.allocated_bytes() > 0u);

    values.clear();
    CHECK(values.empty());
    CHECK(values.chunk_count() == 0u);
    values.add_element(5); // reusable after clear
    CHECK(values[0] == 5);
}

TEST_CASE(chunked_oversized_element_clamps_to_one_per_chunk) {
    // sizeof(Big) > 16-byte target: the engine would compute 0
    // elements per chunk; Whale clamps to 1.
    ChunkedArray<Big, 16> values;
    CHECK((ChunkedArray<Big, 16>::elements_per_chunk == 1u));
    values.add_element(Big{1.0, 2.0, 3.0});
    values.add_element(Big{4.0, 5.0, 6.0});
    CHECK(values.chunk_count() == 2u);
    CHECK(values[1].b == 5.0);
}

} // namespace test_chunked

// ==== deque (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_deque {


namespace {

using namespace whale;
using namespace whale::deque;

bool ints_eq(const Deque<int>& actual, std::initializer_list<int> expected) {
    if (actual.size() != expected.size()) {
        return false;
    }
    usize i = 0;
    for (const int want : expected) {
        if (actual[i++] != want) {
            return false;
        }
    }
    return true;
}

} // namespace

TEST_CASE(deque_push_both_ends_and_index) {
    Deque<int> values;
    CHECK(values.empty());
    CHECK(values.capacity() == 0u);
    CHECK(values.first() == nullptr);
    CHECK(values.last() == nullptr);

    values.push_last(2);
    values.push_last(3);
    values.push_first(1);
    values.push_first(0);
    CHECK(values.size() == 4u);
    CHECK(ints_eq(values, {0, 1, 2, 3}));
    CHECK(*values.first() == 0);
    CHECK(*values.last() == 3);
    CHECK(values.at(2) != nullptr && *values.at(2) == 2);
    CHECK(values.at(4) == nullptr);
    CHECK(values.capacity() >= 4u);
}

TEST_CASE(deque_emplace_returns_reference) {
    Deque<std::string> words;
    std::string& built = words.emplace_last(3, 'x');
    CHECK(built == "xxx");
    built += "y"; // reference aliases the stored element
    CHECK(words[0] == "xxxy");
    words.emplace_first("head");
    CHECK(words[0] == "head");
    CHECK(words.last() != nullptr && *words.last() == "xxxy");
}

TEST_CASE(deque_pop_and_try_pop) {
    Deque<int> values{1, 2, 3, 4};
    CHECK(values.pop_first());
    CHECK(ints_eq(values, {2, 3, 4}));
    CHECK(values.pop_last());
    CHECK(ints_eq(values, {2, 3}));

    int out = -1;
    CHECK(values.try_pop_last(out) && out == 3);
    CHECK(values.try_pop_first(out) && out == 2);
    CHECK(values.empty());
    CHECK(!values.try_pop_first(out));
    CHECK(out == 2); // untouched on empty
    CHECK(!values.pop_last());
    CHECK(!values.pop_first());
}

TEST_CASE(deque_wraparound_churn_against_std_deque) {
    Deque<int> mine;
    std::deque<int> oracle;
    std::mt19937 rng{999};
    for (int i = 0; i < 6000; ++i) {
        const int op = static_cast<int>(rng() % 6);
        const int value = static_cast<int>(rng() % 1000);
        if (op == 0) {
            mine.push_last(value);
            oracle.push_back(value);
        } else if (op == 1) {
            mine.push_first(value);
            oracle.push_front(value);
        } else if (op == 2) {
            CHECK(mine.pop_first() == !oracle.empty());
            if (!oracle.empty()) {
                oracle.pop_front();
            }
        } else if (op == 3) {
            CHECK(mine.pop_last() == !oracle.empty());
            if (!oracle.empty()) {
                oracle.pop_back();
            }
        } else if (op == 4) {
            int mine_out = -777;
            const bool got = mine.try_pop_first(mine_out);
            CHECK(got == !oracle.empty());
            if (got) {
                CHECK(mine_out == oracle.front());
                oracle.pop_front();
            }
        } else {
            int mine_out = -777;
            const bool got = mine.try_pop_last(mine_out);
            CHECK(got == !oracle.empty());
            if (got) {
                CHECK(mine_out == oracle.back());
                oracle.pop_back();
            }
        }
        CHECK(mine.size() == oracle.size());
        if (!oracle.empty()) {
            CHECK(*mine.first() == oracle.front());
            CHECK(*mine.last() == oracle.back());
            const usize probe = oracle.size() / 2;
            CHECK(mine[probe] == oracle[probe]);
        }
    }
}

TEST_CASE(deque_element_addresses_stable_without_growth) {
    Deque<int> values{1, 2, 3, 4};
    const usize cap = values.capacity();
    CHECK(cap >= 4u);
    int* slot2 = &values[2];
    // Churn both ends without exceeding capacity: slots never move.
    for (int round = 0; round < 3; ++round) {
        values.push_first(100 + round);
        values.pop_last();
        values.push_last(200 + round);
        values.pop_first();
        CHECK(values.capacity() == cap);
    }
    // Logical content rotated, but the element originally at
    // slot 2 kept its address throughout (still holding 3 if it
    // survived the pops; here cycles keep size 4 and value 3
    // within the window partitions -- address identity is the
    // invariant under test when no growth occurred).
    CHECK(&values[2] == slot2 || values[2] != 3);
    CHECK(values.size() == 4u);
}

TEST_CASE(deque_reserve_grows_and_preserves_order) {
    Deque<int> values;
    for (int i = 0; i < 6; ++i) {
        values.push_last(i);
    }
    values.pop_first();
    values.pop_first(); // head now mid-buffer, contents [2..5]
    values.push_last(6);
    values.push_last(7);
    values.reserve(64); // forces linearizing growth
    CHECK(values.capacity() >= 64u);
    CHECK(ints_eq(values, {2, 3, 4, 5, 6, 7}));
}

TEST_CASE(deque_copy_move_and_equality) {
    Deque<int> original{5, 6, 7};
    original.push_first(4);
    Deque<int> copy = original;
    CHECK(copy == original);
    copy[0] = 99;
    CHECK(original[0] == 4); // deep copy
    CHECK(copy != original);

    Deque<int> moved = std::move(original);
    CHECK(original.empty());
    CHECK(original.capacity() == 0u);
    CHECK(ints_eq(moved, {4, 5, 6, 7}));
}

TEST_CASE(deque_clear_keeps_capacity_release_drops_it) {
    Deque<int> values{1, 2, 3, 4, 5, 6, 7, 8, 9};
    const usize cap = values.capacity();
    CHECK(cap >= 9u);
    values.clear();
    CHECK(values.empty());
    CHECK(values.capacity() == cap);
    values.push_last(42);
    CHECK(values[0] == 42);

    values.release_storage();
    CHECK(values.empty());
    CHECK(values.capacity() == 0u);
    values.push_first(1);
    CHECK(values[0] == 1);
}

TEST_CASE(deque_iteration) {
    Deque<int> values{3, 1, 2};
    values.push_first(0);
    std::vector<int> seen;
    for (const int value : values) {
        seen.push_back(value);
    }
    CHECK((seen == std::vector<int>{0, 3, 1, 2}));
    const Deque<int>& frozen = values;
    int sum = 0;
    for (const int value : frozen) {
        sum += value;
    }
    CHECK(sum == 6);
    CHECK((frozen.end() - frozen.begin()) == 4);
}

} // namespace test_deque

// ==== dirtree (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_dirtree {


namespace {

using namespace whale::dirtree;

bool paths_eq(const std::vector<std::string>& actual, std::initializer_list<const char*> expected) {
    if (actual.size() != expected.size()) {
        return false;
    }
    std::size_t i = 0;
    for (const char* want : expected) {
        if (actual[i++] != want) {
            return false;
        }
    }
    return true;
}

} // namespace

TEST_CASE(dirtree_add_find_case_and_separator_insensitive) {
    DirectoryTree<std::string> tree;
    CHECK(tree.empty());
    CHECK(tree.add("Foo/Bar.txt", "bar"));
    CHECK(!tree.add("foo/bar.txt", "again")); // same path: case-insensitive
    CHECK(tree.size() == 1u);
    const std::string* found = tree.find("FOO/BAR.TXT");
    REQUIRE(found != nullptr);
    CHECK(*found == "bar");
    CHECK(tree.find("foo\\bar.txt") != nullptr); // backslash == slash
    CHECK(tree.find("/Foo/Bar.txt") == nullptr); // absolute != relative
    CHECK(tree.contains("foo/bar.txt/"));         // trailing separator ignored
    CHECK(!tree.contains("foo/other.txt"));
}

TEST_CASE(dirtree_find_or_add_and_overwrite_via_ref) {
    DirectoryTree<int> tree;
    int& value = tree.find_or_add("a/b/c");
    CHECK(value == 0);
    value = 42;
    CHECK(*tree.find("a/b/c") == 42);
    CHECK(tree.find_or_add("A/B/C") == 42); // same node, no reset
    CHECK(tree.size() == 1u);
    // Ancestors are implied, not added.
    CHECK(!tree.contains("a"));
    CHECK(tree.contains_implied("a"));
    CHECK(tree.contains_implied("a/b"));
    CHECK(tree.find("a/b") == nullptr);
}

TEST_CASE(dirtree_children_flags) {
    DirectoryTree<int> tree;
    tree.add("root/file1.txt", 1);
    tree.add("root/sub/file2.txt", 2);
    tree.add("root/sub/deep/file3.txt", 3);
    tree.add("root/other.txt", 4);
    tree.find_or_add("root"); // make root explicit

    // Direct added children only (sub is implied here).
    CHECK(paths_eq(tree.children("root", GetFlags::None), {"root/file1.txt", "root/other.txt"}));
    // Implied children included.
    CHECK(paths_eq(tree.children("root", GetFlags::ImpliedChildren),
                   {"root/file1.txt", "root/other.txt", "root/sub"}));
    // Recursive flattens all descendants (added only). Children are
    // visited in segment-sorted order, "deep" before "file2.txt".
    CHECK(paths_eq(tree.children("root", GetFlags::Recursive),
                   {"root/file1.txt", "root/other.txt", "root/sub/deep/file3.txt",
                    "root/sub/file2.txt"}));
    // Recursive + implied children.
    CHECK(paths_eq(tree.children("root", GetFlags::Recursive | GetFlags::ImpliedChildren),
                   {"root/file1.txt", "root/other.txt", "root/sub", "root/sub/deep",
                    "root/sub/deep/file3.txt", "root/sub/file2.txt"}));

    // Implied parent needs the flag.
    CHECK(tree.children("root/sub", GetFlags::None).empty());
    CHECK(paths_eq(tree.children("root/sub", GetFlags::ImpliedParent), {"root/sub/file2.txt"}));
    // Missing directory reports nothing.
    CHECK(tree.children("nowhere", GetFlags::Recursive | GetFlags::ImpliedParent).empty());
}

TEST_CASE(dirtree_absolute_paths_and_root_children) {
    DirectoryTree<int> tree;
    tree.add("/etc/config.ini", 1);
    tree.add("/etc/hosts", 2);
    tree.add("etc/relative.txt", 3);
    CHECK(tree.contains("/etc/config.ini"));
    CHECK(!tree.contains("etc/config.ini")); // relative/absolute distinct
    CHECK(paths_eq(tree.children("/", GetFlags::ImpliedParent | GetFlags::ImpliedChildren),
                   {"/etc"}));
    // Relative roots enumerate before absolute roots.
    CHECK(paths_eq(tree.all_paths(), {"etc/relative.txt", "/etc/config.ini", "/etc/hosts"}));
}

TEST_CASE(dirtree_remove_prunes_implied) {
    DirectoryTree<int> tree;
    tree.add("a/b/c.txt", 1);
    tree.add("a/b/d.txt", 2);
    CHECK(tree.remove("a/b/c.txt"));
    CHECK(!tree.remove("a/b/c.txt")); // already gone
    CHECK(tree.contains_implied("a/b"));
    CHECK(tree.remove("a/b/d.txt"));
    // Whole chain pruned: nothing implied remains.
    CHECK(!tree.contains_implied("a"));
    CHECK(tree.empty());
    CHECK(tree.all_paths().empty());

    // Removing an added directory with children keeps them reachable.
    tree.add("x/y/z.txt", 9);
    tree.find_or_add("x/y");
    CHECK(tree.contains("x/y"));
    CHECK(tree.remove("x/y"));
    CHECK(!tree.contains("x/y"));
    CHECK(tree.contains_implied("x/y"));
    CHECK(tree.contains("x/y/z.txt"));
}

} // namespace test_dirtree

// ==== mru (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_mru {


namespace {

using namespace whale;
using namespace whale::mru;

bool ints_eq(const std::vector<int>& actual, std::initializer_list<int> expected) {
    return actual == std::vector<int>{expected};
}

} // namespace

TEST_CASE(mru_add_swaps_new_item_to_front) {
    MruArray<int> recent; // unlimited
    CHECK(recent.add(10) == 0u);
    CHECK(ints_eq(recent.values(), {10}));
    CHECK(recent.add(20) == 0u);
    // Swap semantics: 20 took slot 0, 10 moved to the tail slot.
    CHECK(ints_eq(recent.values(), {20, 10}));
    CHECK(recent.add(30) == 0u);
    CHECK(ints_eq(recent.values(), {30, 10, 20}));
    CHECK(recent.add(40) == 0u);
    // 40 swaps with 30 at index 0 -> [40, 10, 20, 30] tail order
    // is preserved apart from the swapped pair.
    CHECK(ints_eq(recent.values(), {40, 10, 20, 30}));
}

TEST_CASE(mru_cap_culls_least_recent_from_back) {
    MruArray<int> recent{3};
    recent.add(1);
    recent.add(2);
    recent.add(3);
    CHECK(ints_eq(recent.values(), {3, 1, 2}));
    recent.add(4); // -> [4, 1, 2, 3], cull 3
    CHECK(ints_eq(recent.values(), {4, 1, 2}));
    CHECK(recent.size() == 3u);
    CHECK(recent.most_recent() != nullptr && *recent.most_recent() == 4);
    CHECK(recent.least_recent() != nullptr && *recent.least_recent() == 2);
}

TEST_CASE(mru_add_unique_removes_then_inserts_front) {
    MruArray<int> recent{3};
    recent.add(1);
    recent.add(2);
    recent.add(3);
    CHECK(ints_eq(recent.values(), {3, 1, 2}));

    CHECK(recent.add_unique(2) == 0u);
    // First (only) copy removed -> [3, 1], insert at 0 -> [2, 3, 1].
    CHECK(ints_eq(recent.values(), {2, 3, 1}));

    recent.add_unique(9); // -> [9, 2, 3, 1], cull 1
    CHECK(ints_eq(recent.values(), {9, 2, 3}));
}

TEST_CASE(mru_add_zeroed_swaps_first_default_to_front) {
    MruArray<int> recent;
    recent.add(5);
    recent.add(6); // [6, 5]
    CHECK(recent.add_zeroed(2) == 0u);
    // Append [6, 5, 0, 0], swap index 2 with 0 -> [0, 5, 6, 0].
    CHECK(ints_eq(recent.values(), {0, 5, 6, 0}));

    CHECK(recent.add_zeroed(0) == 0u); // Whale guard: true no-op
    CHECK(ints_eq(recent.values(), {0, 5, 6, 0}));
}

TEST_CASE(mru_cap_zero_is_unlimited_and_setter_culls) {
    MruArray<int> recent{0};
    for (int i = 0; i < 100; ++i) {
        recent.add(i);
    }
    CHECK(recent.size() == 100u);

    recent.set_max_items(4); // Whale: applies immediately
    CHECK(recent.max_items() == 4u);
    CHECK(recent.size() == 4u);
    CHECK(recent[0] == 99);

    recent.set_max_items(0);
    recent.add(1000);
    CHECK(recent.size() == 5u);
}

TEST_CASE(mru_promote_remove_and_lookup) {
    MruArray<std::string> recent;
    recent.add("a");
    recent.add("b");
    recent.add("c"); // [c, a, b]
    CHECK(recent.contains("a"));
    CHECK(recent.find_index("b").value_or(99u) == 2u);
    CHECK(!recent.find_index("zzz").has_value());

    CHECK(recent.promote("b")); // swap index 2 with 0
    CHECK((recent.values() == std::vector<std::string>{"b", "a", "c"}));
    CHECK(!recent.promote("zzz"));

    CHECK(recent.remove("a"));
    CHECK((recent.values() == std::vector<std::string>{"b", "c"}));
    CHECK(!recent.remove("a"));

    recent.add("b"); // duplicate allowed via add(): [b, c, b]
    CHECK(recent.size() == 3u);
    CHECK(recent.remove_all("b") == 2u);
    CHECK((recent.values() == std::vector<std::string>{"c"}));
}

TEST_CASE(mru_empty_and_positional) {
    MruArray<int> recent{2};
    CHECK(recent.empty());
    CHECK(recent.most_recent() == nullptr);
    CHECK(recent.least_recent() == nullptr);
    CHECK(recent.at(0) == nullptr);
    recent.add_zeroed();
    CHECK(recent[0] == 0);
    CHECK(recent.at(1) == nullptr);
}

} // namespace test_mru

// ==== reviter (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_reviter {


namespace {

using namespace whale;
using namespace whale::reviter;

std::vector<int> collected(const std::vector<int>& values) {
    std::vector<int> out;
    for (const int value : reversed(values)) {
        out.push_back(value);
    }
    return out;
}

bool ints_eq(const std::vector<int>& actual, std::initializer_list<int> expected) {
    return actual == std::vector<int>{expected};
}

} // namespace

TEST_CASE(reviter_walks_backwards) {
    const std::vector<int> values{1, 2, 3, 4, 5};
    CHECK(ints_eq(collected(values), {5, 4, 3, 2, 1}));

    int sum = 0;
    for (const int value : reversed(values)) {
        sum += value;
    }
    CHECK(sum == 15);

    const std::array<int, 3> fixed{7, 8, 9};
    std::vector<int> seen;
    for (const int value : reversed(fixed)) {
        seen.push_back(value);
    }
    CHECK(ints_eq(seen, {9, 8, 7}));
}

TEST_CASE(reviter_elements_are_mutable) {
    std::vector<int> values{1, 2, 3};
    for (int& value : reversed(values)) {
        value *= 10;
    }
    CHECK(ints_eq(values, {10, 20, 30}));
}

TEST_CASE(reviter_empty_and_single) {
    const std::vector<int> empty;
    CHECK(collected(empty).empty());
    const std::vector<int> single{42};
    CHECK(ints_eq(collected(single), {42}));
}

TEST_CASE(reviter_string_and_ranges_algorithm) {
    std::string text = "abc";
    std::string backwards;
    for (const char c : reversed(text)) {
        backwards.push_back(c);
    }
    CHECK(backwards == "cba");

    std::vector<int> values{1, 2, 3, 4};
    int total = 0;
    std::ranges::for_each(reversed(values), [&total](int value) { total += value; });
    CHECK(total == 10);
    CHECK(reversed(values).size() == 4u);
}

TEST_CASE(reviter_reversed_pointers) {
    int values[] = {5, 6, 7, 8};
    std::vector<int> seen;
    for (const int value : reversed_pointers(values, values + 4)) {
        seen.push_back(value);
    }
    CHECK(ints_eq(seen, {8, 7, 6, 5}));

    // Mutation through the pointer walk reaches the same storage.
    for (int& value : reversed_pointers(values, values + 4)) {
        value += 1;
    }
    CHECK(values[0] == 6);
    CHECK(values[3] == 9);
    CHECK(reversed_pointers(values, values).size() == 0u);
}

} // namespace test_reviter

// ==== carousel (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_carousel {


namespace {

using namespace whale;
using namespace whale::carousel;

} // namespace

TEST_CASE(carousel_offer_respects_capacity) {
    RingBuffer<int> ring(3);
    CHECK(ring.empty());
    CHECK(!ring.full());
    CHECK(ring.capacity() == 3);
    CHECK(ring.offer(1));
    CHECK(ring.offer(2));
    CHECK(ring.offer(3));
    CHECK(ring.full());
    CHECK(!ring.offer(4)); // full: refused, unchanged
    CHECK(ring.size() == 3);
    CHECK(ring.linearize() == std::vector<int>({1, 2, 3}));
}

TEST_CASE(carousel_force_evicts_oldest_and_wraps) {
    RingBuffer<int> ring(3);
    ring.force(1);
    ring.force(2);
    ring.force(3);
    ring.force(4); // evicts 1
    ring.force(5); // evicts 2
    CHECK(ring.size() == 3);
    CHECK(ring.linearize() == std::vector<int>({3, 4, 5}));
    REQUIRE(ring.front() != nullptr);
    REQUIRE(ring.back() != nullptr);
    CHECK(*ring.front() == 3);
    CHECK(*ring.back() == 5);
    CHECK(*ring.at(1) == 4);
    CHECK(ring.at(3) == nullptr);
}

TEST_CASE(carousel_take_front_drains_in_order) {
    RingBuffer<int> ring(4);
    for (int value = 10; value < 14; ++value) {
        ring.force(value);
    }
    ring.force(14); // wraps, evicts 10 -> {11,12,13,14}
    const int expected[] = {11, 12, 13, 14};
    for (const int want : expected) {
        const std::optional<int> got = ring.take_front();
        REQUIRE(got.has_value());
        CHECK(*got == want);
    }
    CHECK(ring.empty());
    CHECK(!ring.take_front().has_value());
    CHECK(ring.front() == nullptr);
    CHECK(ring.back() == nullptr);
}

TEST_CASE(carousel_interleaved_offer_force_take_stays_consistent) {
    RingBuffer<int> ring(3);
    CHECK(ring.offer(1));
    CHECK(ring.offer(2));
    REQUIRE(ring.take_front() == std::optional<int>(1));
    CHECK(ring.offer(3));
    ring.force(4); // {2,3} has room -> {2,3,4}
    CHECK(ring.linearize() == std::vector<int>({2, 3, 4}));
    ring.force(5);
    CHECK(ring.linearize() == std::vector<int>({3, 4, 5}));
}

TEST_CASE(carousel_zero_and_one_capacity) {
    RingBuffer<int> zero(0);
    CHECK(zero.capacity() == 0);
    CHECK(!zero.offer(1));
    zero.force(1); // discarded silently
    CHECK(zero.empty());
    CHECK(zero.front() == nullptr);
    CHECK(!zero.take_front().has_value());

    RingBuffer<int> one(1);
    CHECK(one.offer(7));
    CHECK(!one.offer(8));
    one.force(9);
    CHECK(*one.front() == 9);
    CHECK(*one.back() == 9);
    REQUIRE(one.take_front() == std::optional<int>(9));
    CHECK(one.empty());
}

TEST_CASE(carousel_clear_resets_but_keeps_capacity) {
    RingBuffer<std::string> ring(2);
    ring.force("a");
    ring.force("b");
    ring.clear();
    CHECK(ring.empty());
    CHECK(ring.capacity() == 2);
    CHECK(ring.offer("c"));
    CHECK(ring.linearize() == std::vector<std::string>({"c"}));
}

TEST_CASE(carousel_long_wraparound_keeps_last_n) {
    RingBuffer<int> ring(5);
    for (int value = 0; value < 100; ++value) {
        ring.force(value);
    }
    CHECK(ring.linearize() == std::vector<int>({95, 96, 97, 98, 99}));
    // Drain two, refill, order still oldest-first.
    REQUIRE(ring.take_front() == std::optional<int>(95));
    REQUIRE(ring.take_front() == std::optional<int>(96));
    CHECK(ring.offer(100));
    CHECK(ring.offer(101));
    CHECK(ring.linearize() == std::vector<int>({97, 98, 99, 100, 101}));
}

} // namespace test_carousel

// ==== lru (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_lru {


namespace {

using namespace whale;
using namespace whale::lru;

} // namespace

TEST_CASE(lru_basic_put_get_and_miss) {
    LruCache<std::string, int> cache(3);
    CHECK(cache.empty());
    CHECK(cache.capacity() == 3);
    CHECK(!cache.get("missing").has_value());
    CHECK(!cache.peek("missing").has_value());
    CHECK(!cache.contains("missing"));

    cache.put("a", 1);
    cache.put("b", 2);
    CHECK(cache.size() == 2);
    CHECK(cache.get("a").value() == 1);
    CHECK(cache.peek("b").value() == 2);
    CHECK(cache.contains("a"));
}

TEST_CASE(lru_eviction_follows_recency) {
    LruCache<std::string, int> cache(3);
    cache.put("a", 1);
    cache.put("b", 2);
    cache.put("c", 3);
    // Order MRU->LRU: c, b, a. Touch a -> a, c, b. Insert d evicts b.
    REQUIRE(cache.get("a").value() == 1);
    cache.put("d", 4);
    CHECK(!cache.contains("b"));
    CHECK(cache.contains("a"));
    CHECK(cache.contains("c"));
    CHECK(cache.contains("d"));
    CHECK(cache.keys_mru_to_lru() == std::vector<std::string>({"d", "a", "c"}));
    CHECK(cache.size() == 3);
}

TEST_CASE(lru_peek_does_not_refresh) {
    LruCache<int, int> cache(2);
    cache.put(1, 10);
    cache.put(2, 20); // MRU order: 2, 1
    // peek(1) must not protect it from eviction.
    CHECK(cache.peek(1).value() == 10);
    cache.put(3, 30); // evicts 1 (still LRU)
    CHECK(!cache.contains(1));
    CHECK(cache.contains(2));
    CHECK(cache.contains(3));
}

TEST_CASE(lru_put_updates_in_place_and_refreshes) {
    LruCache<int, std::string> cache(2);
    cache.put(1, "one");
    cache.put(2, "two");
    cache.put(1, "uno"); // update + refresh: order 1, 2
    CHECK(cache.size() == 2);
    CHECK(cache.peek(1).value() == "uno");
    cache.put(3, "three"); // evicts 2
    CHECK(!cache.contains(2));
    CHECK(cache.contains(1));
    CHECK(cache.get(1).value() == "uno");
}

TEST_CASE(lru_erase_clear_and_zero_capacity) {
    LruCache<int, int> cache(3);
    cache.put(1, 1);
    cache.put(2, 2);
    CHECK(cache.erase(1));
    CHECK(!cache.erase(1));
    CHECK(!cache.contains(1));
    CHECK(cache.size() == 1);
    cache.clear();
    CHECK(cache.empty());
    CHECK(!cache.get(2).has_value());

    LruCache<int, int> zero(0);
    CHECK(zero.full());
    zero.put(1, 1);
    CHECK(zero.empty());
    CHECK(!zero.get(1).has_value());
    CHECK(zero.keys_mru_to_lru().empty());
}

TEST_CASE(lru_long_run_keeps_newest_window) {
    LruCache<int, int> cache(4);
    for (int i = 0; i < 100; ++i) {
        cache.put(i, i * 10);
    }
    CHECK(cache.size() == 4);
    CHECK(cache.keys_mru_to_lru() == std::vector<int>({99, 98, 97, 96}));
    CHECK(cache.peek(96).value() == 960);
    CHECK(!cache.contains(95));
}

} // namespace test_lru

// ==== strideview (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_strideview {


namespace {

using namespace whale;
using namespace whale::strideview;

struct Particle {
    float x = 0.0F;
    float y = 0.0F;
    int tag = 0;
};

struct Base {
    int base_value = 0;
};
struct Derived : Base {
    int extra = 0;
};

} // namespace

TEST_CASE(strideview_member_projection) {
    std::vector<Particle> particles{{1.0F, 10.0F, 5}, {2.0F, 20.0F, 6}, {3.0F, 30.0F, 7}};
    const auto xs = member_view(particles, &Particle::x);
    CHECK(xs.size() == 3u);
    CHECK(xs.stride_bytes() == sizeof(Particle));
    float total = 0.0F;
    for (const float value : xs) {
        total += value;
    }
    CHECK(total == 6.0F);
    CHECK(xs[1] == 2.0F);
    CHECK(xs.at(2) != nullptr && *xs.at(2) == 3.0F);
    CHECK(xs.at(3) == nullptr);

    // The projection is a live lane into the structs.
    xs[0] = 100.0F;
    CHECK(particles[0].x == 100.0F);

    const std::vector<Particle>& frozen = particles;
    const auto const_tags = member_view(frozen, &Particle::tag);
    CHECK(const_tags[2] == 7);
}

TEST_CASE(strideview_manual_stride_over_bytes) {
    struct Record {
        int head;
        double payload;
        int tail;
    };
    std::vector<Record> records{{1, 1.5, 9}, {2, 2.5, 8}, {3, 3.5, 7}};
    const auto payloads = make_strided_view<double>(sizeof(Record),
                                                    &records[0].payload, records.size());
    CHECK(payloads[0] == 1.5);
    CHECK(payloads[2] == 3.5);
    payloads[1] = 22.5;
    CHECK(records[1].payload == 22.5);
    CHECK(payloads.is_valid_index(2));
    CHECK(!payloads.is_valid_index(3));
}

TEST_CASE(strideview_zero_stride_duplicates) {
    int single = 42;
    const auto duplicated = make_strided_view<int>(0, &single, 5);
    CHECK(duplicated.size() == 5u);
    int total = 0;
    for (const int value : duplicated) {
        total += value;
    }
    CHECK(total == 5 * 42);
    duplicated[3] = 7; // writes through to the one element
    CHECK(single == 7);
    CHECK(duplicated[0] == 7);
}

TEST_CASE(strideview_try_create_validates) {
    int values[] = {1, 2, 3};
    CHECK(!StridedView<int>::try_create(6, values, 3).has_value()); // 6 % 4 != 0
    CHECK(!StridedView<int>::try_create(4, nullptr, 3).has_value());
    CHECK(StridedView<int>::try_create(0, values, 3).has_value());
    const auto ok = StridedView<int>::try_create(sizeof(int), values, 3);
    REQUIRE(ok.has_value());
    CHECK((*ok)[2] == 3);

    const auto empty_probe = StridedView<int>::try_create(sizeof(int), nullptr, 0);
    CHECK(empty_probe.has_value());
    CHECK(empty_probe->empty());
    CHECK(empty_probe->at(0) == nullptr);
}

TEST_CASE(strideview_const_conversion) {
    std::vector<int> values{4, 5, 6};
    const StridedView<int> mutable_view = strided_view(values);
    const StridedView<const int> const_view = mutable_view;
    CHECK(const_view.size() == 3u);
    CHECK(const_view[1] == 5);
    CHECK(const_view.stride_bytes() == sizeof(int));

    const std::vector<int>& frozen = values;
    const auto natural = strided_view(frozen);
    CHECK(natural[0] == 4);
}

TEST_CASE(strideview_iterator_arithmetic) {
    std::array<Particle, 3> particles{Particle{1.0F, 0.0F, 0}, Particle{2.0F, 0.0F, 0},
                                      Particle{3.0F, 0.0F, 0}};
    const auto xs = member_view(particles, &Particle::x);
    auto it = xs.begin();
    ++it;
    CHECK(*it == 2.0F);
    CHECK(it[1] == 3.0F);
    CHECK((xs.end() - xs.begin()) == 3);
    CHECK((it + 1) - it == 1);
    int visited = 0;
    for (auto walk = xs.begin(); walk != xs.end(); ++walk) {
        ++visited;
    }
    CHECK(visited == 3);
}

TEST_CASE(strideview_base_view) {
    std::vector<Derived> derived{{Base{10}, 1}, {Base{20}, 2}, {Base{30}, 3}};
    const auto bases = base_view<Base>(std::span<Derived>{derived});
    CHECK(bases.size() == 3u);
    int total = 0;
    for (const Base& base : bases) {
        total += base.base_value;
    }
    CHECK(total == 60);
    bases[1].base_value = 99;
    CHECK(derived[1].base_value == 99);

    const std::vector<Derived>& frozen = derived;
    const auto const_bases = base_view<Base>(std::span<const Derived>{frozen});
    CHECK(const_bases[2].base_value == 30);
}

TEST_CASE(strideview_empty_ranges) {
    const std::vector<Particle> none;
    const auto xs = member_view(none, &Particle::x);
    CHECK(xs.empty());
    CHECK(xs.at(0) == nullptr);
    CHECK(xs.begin() == xs.end());

    const StridedView<int> default_view;
    CHECK(default_view.empty());
    CHECK(default_view.size() == 0u);
    CHECK(default_view.stride_bytes() == 0u);
}

} // namespace test_strideview

// ==== enumerate (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_enumerate {


namespace {

using namespace whale;
using namespace whale::enumerate;

struct Entry {
    int value = 0;
    int doubled() const { return value * 2; }
};

} // namespace

TEST_CASE(enumerate_vector_indices_and_mutation) {
    std::vector<int> values{10, 20, 30};
    i64 sum_index = 0;
    for (auto item : indexed(values)) {
        sum_index += item.index();
        *item += static_cast<int>(item.index());
    }
    CHECK(sum_index == 3);
    CHECK(values[0] == 10);
    CHECK(values[1] == 21);
    CHECK(values[2] == 32);
    CHECK(indexed(values).size() == 3u);
}

TEST_CASE(enumerate_struct_elements_arrow_access) {
    std::vector<Entry> entries{{1}, {2}, {3}};
    int total = 0;
    for (auto item : indexed(entries)) {
        total += item->doubled();
        CHECK(item->value == static_cast<int>(item.index()) + 1);
    }
    CHECK(total == 12);
}

TEST_CASE(enumerate_const_container_and_string) {
    const std::vector<int> values{5, 6, 7};
    i64 weighted = 0;
    for (const auto item : indexed(values)) {
        weighted += item.index() * *item;
    }
    CHECK(weighted == 0 * 5 + 1 * 6 + 2 * 7);

    const std::string text = "abc";
    std::string reversed;
    for (auto item : indexed(text)) {
        (void)item;
    }
    for (auto item : indexed(text)) {
        reversed.push_back(*item);
    }
    CHECK(reversed == "abc");

    // IndexedRef converts to its const form.
    std::vector<int> mutable_values{5, 6, 7};
    IndexedRef<int> mutable_ref{&mutable_values[0], 0};
    const IndexedRef<const int> const_ref = mutable_ref;
    CHECK(*const_ref == 5);
    CHECK(const_ref.index() == 0);
}

TEST_CASE(enumerate_empty_container) {
    std::vector<int> empty;
    int iterations = 0;
    for (auto item : indexed(empty)) {
        (void)item;
        ++iterations;
    }
    CHECK(iterations == 0);
}

TEST_CASE(enumerate_indices_range) {
    std::vector<i64> collected;
    for (auto item : indices(4)) {
        collected.push_back(*item);
        CHECK(item.index() == *item);
    }
    REQUIRE(collected.size() == 4u);
    CHECK(collected[0] == 0 && collected[3] == 3);
    CHECK(indices(0).empty());
    CHECK(indices(-3).empty());

    int iterations = 0;
    for (auto item : indices(0)) {
        (void)item;
        ++iterations;
    }
    CHECK(iterations == 0);
}

TEST_CASE(enumerate_stepped_ranges) {
    std::vector<i64> up;
    for (auto item : stepped(1, 10, 3)) {
        up.push_back(*item);
    }
    REQUIRE(up.size() == 3u);
    CHECK(up[0] == 1 && up[1] == 4 && up[2] == 7);

    std::vector<i64> down;
    for (auto item : stepped(10, 0, -3)) {
        down.push_back(*item);
    }
    REQUIRE(down.size() == 4u);
    CHECK(down[0] == 10 && down[1] == 7 && down[2] == 4 && down[3] == 1);

    // Step 0 and wrong-direction steps are empty, never infinite.
    CHECK(stepped(0, 10, 0).empty());
    CHECK(stepped(10, 0, 1).empty());
    CHECK(stepped(0, -10, -1).empty() == false);
    int iterations = 0;
    for (auto item : stepped(0, -10, -1)) {
        ++iterations;
        (void)item;
    }
    CHECK(iterations == 10);
}

} // namespace test_enumerate

// ==== strutil (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_strutil {


namespace {

using namespace whale;
using namespace whale::strutil;

std::vector<std::string> owned(const std::vector<std::string_view>& views) {
    return std::vector<std::string>{views.begin(), views.end()};
}

} // namespace

TEST_CASE(strutil_numeric_text_and_pure_ascii) {
    CHECK(is_numeric_text("123"));
    CHECK(is_numeric_text("-12.5"));
    CHECK(is_numeric_text("+42"));
    CHECK(is_numeric_text("0.001"));
    // Classic-check quirks: no digit is ever required.
    CHECK(is_numeric_text(""));
    CHECK(is_numeric_text("-"));
    CHECK(is_numeric_text("+"));
    CHECK(is_numeric_text("."));
    CHECK(is_numeric_text("-."));
    CHECK(!is_numeric_text("1.2.3"));
    CHECK(!is_numeric_text("12a"));
    CHECK(!is_numeric_text("a12"));
    CHECK(!is_numeric_text("1e5")); // exponent notation is not numeric here
    CHECK(!is_numeric_text(" 12"));
    CHECK(!is_numeric_text("--1"));

    CHECK(is_pure_ascii(""));
    CHECK(is_pure_ascii("plain ASCII 123!"));
    CHECK(!is_pure_ascii("\xC3\xA9")); // é in UTF-8 has high bytes
    CHECK(!is_pure_ascii("\x80"));
}

TEST_CASE(strutil_trim_family) {
    CHECK(trim("  hello \t") == "hello");
    CHECK(trim_start("  hello  ") == "hello  ");
    CHECK(trim_end("  hello  ") == "  hello");
    CHECK(trim("no-trim") == "no-trim");
    CHECK(trim("").empty());
    CHECK(trim("   ").empty());
    CHECK(is_blank(""));
    CHECK(is_blank(" \t\r\n"));
    CHECK(!is_blank(" x "));

    CHECK(trim_chars("--hi--", "-") == "hi");
    CHECK(trim_start_chars("xxhixx", "x") == "hixx");
    CHECK(trim_end_chars("xxhixx", "x") == "xxhi");
    CHECK(trim_chars("abc", "xyz") == "abc");
}

TEST_CASE(strutil_split_delimiters) {
    CHECK((owned(split_delimiters("a,b,,c,", ",")) == std::vector<std::string>{"a", "b", "c"}));
    CHECK((owned(split_delimiters("a,b,,c,", ",", false)) ==
          std::vector<std::string>{"a", "b", "", "c", ""}));
    CHECK((owned(split_delimiters("a::b;c", ":;")) == std::vector<std::string>{"a", "b", "c"}));
    CHECK(split_delimiters("", ",").empty());
    CHECK((owned(split_delimiters("nodelims", ",")) == std::vector<std::string>{"nodelims"}));
    CHECK((owned(split_whitespace("  alpha\t beta\n gamma  ")) ==
          std::vector<std::string>{"alpha", "beta", "gamma"}));
    CHECK(split_whitespace("").empty());
}

TEST_CASE(strutil_split_lines) {
    CHECK((owned(split_lines("one\ntwo\r\nthree\rfour")) ==
          std::vector<std::string>{"one", "two", "three", "four"}));
    CHECK((owned(split_lines("a\n\nb\n")) == std::vector<std::string>{"a", "b"}));
    CHECK((owned(split_lines("a\n\nb\n", false)) == std::vector<std::string>{"a", "", "b", ""}));
    CHECK(split_lines("").empty());
    CHECK(split_lines("\n").empty());
    CHECK((owned(split_lines("\n", false)) == std::vector<std::string>{"", ""}));
    CHECK((owned(split_lines("no breaks")) == std::vector<std::string>{"no breaks"}));
}

TEST_CASE(strutil_split_by_string) {
    CHECK((owned(split_by_string("a--b----c", "--")) == std::vector<std::string>{"a", "b", "c"}));
    CHECK((owned(split_by_string("a--b----c", "--", false)) ==
          std::vector<std::string>{"a", "b", "", "c"}));
    CHECK((owned(split_by_string("hello", "x")) == std::vector<std::string>{"hello"}));
    CHECK((owned(split_by_string("hello", "")) == std::vector<std::string>{"hello"}));
    CHECK(split_by_string("", "--").empty());
}

TEST_CASE(strutil_replace_and_count) {
    CHECK(replace_all("hello world", "o", "0") == "hell0 w0rld");
    CHECK(replace_all("aaaa", "aa", "b") == "bb"); // non-overlapping
    CHECK(replace_all("aaa", "aa", "b") == "ba");
    CHECK(replace_all("unchanged", "x", "y") == "unchanged");
    CHECK(replace_all("keep", "", "ins") == "keep"); // empty needle: unchanged
    CHECK(replace_all("FooFOO", "foo", "bar", true) == "barbar");
    CHECK(replace_all("FooFOO", "foo", "bar") == "FooFOO");

    CHECK(count_occurrences("ababab", "ab") == 3u);
    CHECK(count_occurrences("aaaa", "aa") == 2u);
    CHECK(count_occurrences("AbAB", "ab") == 0u);
    CHECK(count_occurrences("AbAB", "ab", true) == 2u);
    CHECK(count_occurrences("abc", "") == 0u);
    CHECK(count_occurrences("", "x") == 0u);
}

TEST_CASE(strutil_case_insensitive_search_and_convert) {
    CHECK(contains_ignore_case("Hello World", "world"));
    CHECK(contains_ignore_case("Hello", ""));
    CHECK(!contains_ignore_case("Hello", "wrld"));
    CHECK(starts_with_ignore_case("Hello", "HE"));
    CHECK(!starts_with_ignore_case("Hello", "lo"));
    CHECK(ends_with_ignore_case("Hello", "LO"));
    CHECK(!ends_with_ignore_case("Hello", "HE"));

    CHECK(to_lower_ascii("AbC\xC3\xA9") == std::string{"abc\xC3\xA9"});
    CHECK(to_upper_ascii("aBc9") == "ABC9");
    CHECK(to_lower_ascii("").empty());
}

} // namespace test_strutil

// ==== natsort (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_natsort {


namespace {

using namespace whale;
using namespace whale::natsort;

} // namespace

TEST_CASE(natsort_numeric_runs_compare_by_value) {
    CHECK(compare_natural_order("file9", "file10") < 0);
    CHECK(compare_natural_order("file10", "file9") > 0);
    CHECK(compare_natural_order("a2b3", "a2b10") < 0);
    // Equal numeric values fall through to the length tie-break.
    CHECK(compare_natural_order("a02b", "a2b") > 0);
    CHECK(compare_natural_order("a2b", "a02b") < 0);
    CHECK(compare_natural_order("10", "9") > 0);
    CHECK(compare_natural_order("x9y", "x10y") < 0);
    CHECK(compare_natural_order("abc", "abc") == 0);
    CHECK(natural_less("item2", "item10"));
    CHECK(!natural_less("item10", "item2"));
}

TEST_CASE(natsort_case_and_underscore_rules) {
    CHECK(compare_natural_order("Alpha", "alpha") == 0);
    CHECK(compare_natural_order("BETA", "alpha") > 0);
    // Underscores are skipped during the walk, but a fully-equal
    // walk still tie-breaks on total length (shorter first).
    CHECK(compare_natural_order("a_b", "ab") > 0);
    CHECK(compare_natural_order("a__b", "ab") > 0);
    CHECK(compare_natural_order("_a", "a") > 0);
    CHECK(compare_natural_order("ab", "a_b") < 0);
    CHECK(compare_natural_order("a_", "a") > 0);      // length tie-break
    CHECK(compare_natural_order("", "") == 0);
    CHECK(compare_natural_order("", "a") < 0);
    CHECK(compare_natural_order("a", "") > 0);
    CHECK(compare_natural_order("abc", "abd") < 0);
    CHECK(compare_natural_order("abc", "abcd") < 0);
}

TEST_CASE(natsort_mixed_and_long_numbers) {
    CHECK(compare_natural_order("v1.2.3", "v1.2.10") < 0);
    CHECK(compare_natural_order("v1.2.3", "v1.2.3") == 0);
    // Runs longer than i64 saturate instead of wrapping.
    CHECK(compare_natural_order("n99999999999999999999999999", "n1") > 0);
    // Both runs saturate to INT64_MAX; equal length then ties at 0.
    CHECK(compare_natural_order("n99999999999999999999999999", "n88888888888888888888888888") == 0);
    CHECK(compare_natural_order("n99999999999999999999999999x", "n99999999999999999999999999y") < 0);
    // Digit run only compares numerically when both sides have digits.
    CHECK(compare_natural_order("a1", "ab") < 0); // '1' < 'b'
    CHECK(compare_natural_order("a9", "ab") < 0);
}

TEST_CASE(natsort_numeric_suffix_variant) {
    CHECK(compare_with_numeric_suffix("file9", "file10") < 0);
    CHECK(compare_with_numeric_suffix("file10", "file9") > 0);
    CHECK(compare_with_numeric_suffix("file", "file0") < 0); // no suffix first
    CHECK(compare_with_numeric_suffix("file0", "file") > 0);
    CHECK(compare_with_numeric_suffix("FILE2", "file2") == 0); // prefix ignores case
    CHECK(compare_with_numeric_suffix("File2", "file10") < 0);
    CHECK(compare_with_numeric_suffix("abc", "abd") < 0);
    CHECK(compare_with_numeric_suffix("a1b2", "a1b10") < 0); // suffix of a1b2 is 2
    CHECK(compare_with_numeric_suffix("a1b", "a1a") > 0);    // no suffix: prefix decides
    // 20+ trailing digits are not treated as a numeric suffix.
    CHECK(compare_with_numeric_suffix("f100000000000000000000", "f2") > 0);
}

TEST_CASE(natsort_sort_natural_orders_a_list) {
    std::vector<std::string> names{"file10", "file2", "File1", "file20", "file3"};
    sort_natural(names);
    const std::vector<std::string> expected{"File1", "file2", "file3", "file10", "file20"};
    CHECK(names == expected);

    std::vector<std::string_view> views{"a10", "a9", "a100", "a2"};
    sort_natural(views);
    CHECK(views[0] == "a2" && views[1] == "a9" && views[2] == "a10" && views[3] == "a100");
    CHECK(!natural_equal("a02", "a2")); // length tie-break after equal runs
    CHECK(!natural_equal("a2", "a3"));
}

} // namespace test_natsort

// ==== asciiset (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_asciiset {


namespace {

using namespace whale;
using namespace whale::asciiset;

constexpr AsciiSet kWhitespace = AsciiSet::whitespace();
static_assert(kWhitespace.contains(' '));
static_assert(kWhitespace.contains('\n'));
static_assert(!kWhitespace.contains('a'));
static_assert(!AsciiSet{}.contains('a'));

constexpr AsciiSet kDigits = AsciiSet::digits();
static_assert(kDigits.contains('7'));
static_assert(kDigits.size() == 10);
static_assert(AsciiSet::whitespace().size() == 6);

} // namespace

TEST_CASE(asciiset_membership_and_factories) {
    CHECK(kDigits.contains('0'));
    CHECK(kDigits.contains('9'));
    CHECK(!kDigits.contains('a'));
    CHECK(!kDigits.contains(200));
    CHECK(AsciiSet::letters().contains('Z'));
    CHECK(AsciiSet::letters().contains('q'));
    CHECK(!AsciiSet::letters().contains('5'));
    CHECK(AsciiSet::alphanumeric().contains('5'));
    CHECK(AsciiSet::alphanumeric().contains('Q'));
    CHECK(AsciiSet::lower_letters().size() == 26);
    CHECK(AsciiSet::upper_letters().size() == 26);

    const AsciiSet from_literal{"aBc"};
    CHECK(from_literal.contains('a'));
    CHECK(from_literal.contains('B'));
    CHECK(!from_literal.contains('b'));
    CHECK(from_literal.size() == 3);

    const AsciiSet from_view = AsciiSet{std::string_view{"xy"}};
    CHECK(from_view.contains('x') && from_view.contains('y'));
    CHECK(AsciiSet{}.empty());
    CHECK(!from_literal.empty());
}

TEST_CASE(asciiset_set_algebra) {
    const AsciiSet ab{"ab"};
    const AsciiSet bc{"bc"};
    CHECK((ab | bc).size() == 3);
    CHECK((ab & bc).contains('b'));
    CHECK(!(ab & bc).contains('a'));
    CHECK((ab + 'z').contains('z'));
    CHECK((ab + 'a').size() == 2);
    CHECK((~AsciiSet{}).contains('a'));
    CHECK((~AsciiSet{}).contains('\0'));
    CHECK(((~AsciiSet{}) & ab) == ab);

    AsciiSet mine{"a"};
    mine |= bc;
    CHECK(mine.size() == 3);
    mine &= bc;
    CHECK(mine.size() == 2 && mine.contains('b') && mine.contains('c'));
    CHECK(ab != bc);
}

TEST_CASE(asciiset_cstring_algorithms) {
    const char* text = "  \tHello, World!";
    CHECK(skip(text, kWhitespace) == text + 3);
    CHECK(*skip(text, kWhitespace) == 'H');

    const char* delimiters = "a.b.c";
    const AsciiSet dot{"."};
    CHECK(*find_first_or_end(delimiters, dot) == '.');
    CHECK(find_first_or_end(delimiters, dot) == delimiters + 1);
    CHECK(*find_last_or_end(delimiters, dot) == '.');
    CHECK(find_last_or_end(delimiters, dot) == delimiters + 3);
    CHECK(*find_first_or_end("abc", dot) == '\0');
    CHECK(*find_last_or_end("abc", dot) == '\0');

    CHECK(has_any(text, AsciiSet::whitespace()));
    CHECK(has_none(text, AsciiSet::digits()));
    CHECK(has_only(" \t\r\n", kWhitespace));
    CHECK(!has_only(" a", kWhitespace));
    CHECK(has_only("", kWhitespace));
}

TEST_CASE(asciiset_string_view_scans) {
    const std::string_view text = "  abc123  ";
    const AsciiSet space{' '};
    CHECK(find_prefix_with(text, space) == "  ");
    CHECK(find_prefix_without(text, space) == "");
    CHECK(trim_prefix_with(text, space) == "abc123  ");
    CHECK(trim_prefix_without(text, space) == "  abc123  ");
    CHECK(find_suffix_with(text, space) == "  ");
    CHECK(trim_suffix_with(text, space) == "  abc123");
    CHECK(find_suffix_without(text, AsciiSet::digits()) == "  ");
    CHECK(trim_suffix_without(text, AsciiSet::digits()) == "  abc123");

    CHECK(has_any(text, kDigits));
    CHECK(has_none(text, AsciiSet{"xyz"}));
    CHECK(has_only(std::string_view{"123"}, kDigits));
    CHECK(!has_only(text, kDigits));

    // Empty input stays empty through every scan.
    CHECK(find_prefix_with("", space).empty());
    CHECK(trim_prefix_with("", space).empty());
    CHECK(find_suffix_with("", space).empty());
    CHECK(trim_suffix_with("", space).empty());
}

} // namespace test_asciiset

// ==== utfconv (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_utfconv {


namespace {

using namespace whale;
using namespace whale::utfconv;

const std::string kReplacementUtf8 = "\xEF\xBF\xBD"; // U+FFFD in UTF-8

} // namespace

TEST_CASE(utfconv_round_trips) {
    const std::string mixed = "Hello, \xC3\xA9\xE2\x82\xAC\xF0\x9F\x98\x80!"; // é € 😀
    const auto utf16 = utf8_to_utf16(mixed);
    REQUIRE(utf16.has_value());
    CHECK(utf16->size() == 12u); // 7 ascii + é + € + surrogate pair + '!'
    CHECK((*utf16)[7] == 0x00E9); // é
    CHECK((*utf16)[8] == 0x20AC); // €
    CHECK((*utf16)[9] == 0xD83D); // high surrogate of U+1F600
    CHECK((*utf16)[10] == 0xDE00);

    const auto back = utf16_to_utf8(*utf16);
    REQUIRE(back.has_value());
    CHECK(*back == mixed);

    CHECK(is_valid_utf8(mixed));
    CHECK(is_valid_utf16(*utf16));
    CHECK(count_utf8_codepoints(mixed) == std::optional<std::size_t>{11});
    CHECK(count_utf16_codepoints(*utf16) == std::optional<std::size_t>{11});

    // Empty inputs are valid everywhere.
    CHECK(utf8_to_utf16("").has_value());
    CHECK(utf16_to_utf8(u"").has_value());
    CHECK(count_utf8_codepoints("") == std::optional<std::size_t>{0});

    // Embedded NUL is a normal code point in view-based APIs.
    const std::string with_nul{"a\0b", 3};
    const auto nul16 = utf8_to_utf16(with_nul);
    REQUIRE(nul16.has_value());
    CHECK(nul16->size() == 3u && (*nul16)[1] == 0);
}

TEST_CASE(utfconv_strict_rejects_invalid) {
    CHECK(!utf8_to_utf16("\x80").has_value());                 // lone continuation
    CHECK(!utf8_to_utf16("\xC0\xAF").has_value());             // overlong '/'
    CHECK(!utf8_to_utf16("\xE0\x80\xAF").has_value());         // overlong 3-byte
    CHECK(!utf8_to_utf16("\xED\xA0\x80").has_value());         // encoded surrogate
    CHECK(!utf8_to_utf16("\xF4\x90\x80\x80").has_value());     // > U+10FFFF
    CHECK(!utf8_to_utf16("\xF5\x80\x80\x80").has_value());     // invalid lead
    CHECK(!utf8_to_utf16("ok\xE2\x82").has_value());           // truncated
    CHECK(!utf8_to_utf16("a\xFF").has_value());
    CHECK(!is_valid_utf8("\xC3\x28"));                          // bad continuation

    CHECK(!utf16_to_utf8(std::u16string{u'\xD800'}).has_value());       // lone high
    CHECK(!utf16_to_utf8(std::u16string{u'a', u'\xDC00'}).has_value()); // lone low
    CHECK(!utf16_to_utf8(std::u16string{u'\xD800', u'a'}).has_value()); // high then BMP
    CHECK(!is_valid_utf16(std::u16string{u'\xDC00'}));
    CHECK(!count_utf16_codepoints(std::u16string{u'\xD800'}).has_value());
}

TEST_CASE(utfconv_replacement_policy) {
    CHECK(utf8_to_utf16_replace("abc") == utf8_to_utf16("abc").value());
    // Lone continuation byte -> one replacement.
    CHECK(utf16_to_utf8(utf8_to_utf16_replace("\x80")) == kReplacementUtf8);
    // Truncated sequence at end -> one replacement for the prefix.
    CHECK(utf16_to_utf8(utf8_to_utf16_replace("\xE2\x82")) == kReplacementUtf8);
    // Bad continuation: one replacement for the lead, then resync.
    CHECK(utf16_to_utf8(utf8_to_utf16_replace("\xC3(")) == kReplacementUtf8 + "(");
    // Encoded surrogate ED A0 80: ED alone, then two lone continuations.
    CHECK(utf16_to_utf8(utf8_to_utf16_replace("\xED\xA0\x80")) ==
          kReplacementUtf8 + kReplacementUtf8 + kReplacementUtf8);
    // Overlong C0 AF: two replacements.
    CHECK(utf16_to_utf8(utf8_to_utf16_replace("\xC0\xAF")) ==
          kReplacementUtf8 + kReplacementUtf8);

    // Lone surrogates in UTF-16 become U+FFFD each.
    CHECK(utf16_to_utf8_replace(std::u16string{u'\xD800', u'a', u'\xDC00'}) ==
          kReplacementUtf8 + "a" + kReplacementUtf8);
    // A valid pair is untouched.
    const std::u16string pair{u'\xD83D', u'\xDE00'};
    CHECK(utf16_to_utf8_replace(pair) == std::string{"\xF0\x9F\x98\x80"});
}

TEST_CASE(utfconv_codepoint_codecs) {
    char bytes[4] = {};
    CHECK(encode_utf8(0x41, bytes) == 1u && bytes[0] == 'A');
    CHECK(encode_utf8(0xE9, bytes) == 2u && static_cast<u8>(bytes[0]) == 0xC3u);
    CHECK(encode_utf8(0x20AC, bytes) == 3u);
    CHECK(encode_utf8(0x1F600, bytes) == 4u);
    CHECK(encode_utf8(0xD800, bytes) == 0u);     // surrogate: invalid
    CHECK(encode_utf8(0x110000, bytes) == 0u);   // beyond range

    u16 units[2] = {};
    CHECK(encode_utf16(0x41, units) == 1u && units[0] == 0x41);
    CHECK(encode_utf16(0x1F600, units) == 2u && units[0] == 0xD83D && units[1] == 0xDE00);
    CHECK(encode_utf16(0xDFFF, units) == 0u);
    CHECK(encode_utf16(0x10FFFF, units) == 2u && units[0] == 0xDBFF && units[1] == 0xDFFF);
}

} // namespace test_utfconv

// ==== codepage (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_codepage {


namespace {

using namespace whale;
using namespace whale::codepage;

const std::string kReplacementUtf8 = "\xEF\xBF\xBD";

} // namespace

TEST_CASE(codepage_latin1_round_trip) {
    // é is U+00E9: Latin-1 byte E9, UTF-8 C3 A9.
    CHECK(latin1_to_utf8("\xE9") == "\xC3\xA9");
    CHECK(latin1_to_utf8("abc") == "abc");
    CHECK(latin1_to_utf8("").empty());
    const auto back = utf8_to_latin1("\xC3\xA9");
    REQUIRE(back.has_value());
    CHECK(*back == "\xE9");
    CHECK(utf8_to_latin1("plain") == std::optional<std::string>{"plain"});

    // Code points above U+00FF cannot encode as Latin-1.
    CHECK(!utf8_to_latin1("\xC4\x80").has_value()); // U+0100
    CHECK(!utf8_to_latin1("\xFF").has_value());     // invalid UTF-8
    CHECK(utf8_to_latin1_replace("\xC4\x80x") == "?x");
}

TEST_CASE(codepage_cp1252_decode) {
    // Euro sign: byte 0x80 <-> U+20AC <-> UTF-8 E2 82 AC.
    const auto euro = cp1252_to_utf8("\x80");
    REQUIRE(euro.has_value());
    CHECK(*euro == "\xE2\x82\xAC");
    // Curly quotes: 0x93/0x94.
    const auto quotes = cp1252_to_utf8("\x93Hi\x94");
    REQUIRE(quotes.has_value());
    CHECK(*quotes == "\xE2\x80\x9CHi\xE2\x80\x9D");
    // A0-FF range coincides with Latin-1.
    CHECK(cp1252_to_utf8("\xE9") == latin1_to_utf8("\xE9"));
    CHECK(cp1252_to_utf8("abc") == std::optional<std::string>{"abc"});

    // Undefined bytes fail strict, become U+FFFD in replace mode.
    CHECK(!cp1252_to_utf8("\x81").has_value());
    CHECK(!cp1252_to_utf8("\x9D").has_value());
    CHECK(cp1252_to_utf8_replace("\x81") == kReplacementUtf8);
    CHECK(cp1252_to_utf8_replace("a\x8D" "b") == "a" + kReplacementUtf8 + "b");
}

TEST_CASE(codepage_cp1252_encode) {
    const auto euro = utf8_to_cp1252("\xE2\x82\xAC"); // U+20AC
    REQUIRE(euro.has_value());
    CHECK(*euro == "\x80");
    const auto quotes = utf8_to_cp1252("\xE2\x80\x9CHi\xE2\x80\x9D");
    REQUIRE(quotes.has_value());
    CHECK(*quotes == "\x93Hi\x94");

    // é encodes as single byte E9.
    const auto e_acute = utf8_to_cp1252("\xC3\xA9");
    REQUIRE(e_acute.has_value());
    CHECK(*e_acute == "\xE9");

    // Unmappable: astral emoji, and C1 controls (no CP1252 slot).
    CHECK(!utf8_to_cp1252("\xF0\x9F\x98\x80").has_value());
    CHECK(!utf8_to_cp1252("\xC2\x85").has_value()); // U+0085
    CHECK(utf8_to_cp1252_replace("\xF0\x9F\x98\x80x") == "?x");
    // Invalid UTF-8 collapses through replacement first, then '?'.
    CHECK(utf8_to_cp1252_replace("\xFF") == "?");
    CHECK(!utf8_to_cp1252("\xFF").has_value());
}

TEST_CASE(codepage_round_trips) {
    const std::string samples[] = {
        "plain ascii",
        "\x93quoted\x94 \x80 price",
        "caf\xE9 \x99" "bo",
    };
    for (const std::string& sample : samples) {
        const auto utf8 = cp1252_to_utf8(sample);
        REQUIRE(utf8.has_value());
        const auto back = utf8_to_cp1252(*utf8);
        REQUIRE(back.has_value());
        CHECK(*back == sample);
    }
    // Latin-1 high bytes round-trip through cp1252 too (E9 above).
    const auto latin = latin1_to_utf8("caf\xE9");
    const auto via_cp = utf8_to_cp1252(latin);
    REQUIRE(via_cp.has_value());
    CHECK(*via_cp == "caf\xE9");
}

} // namespace test_codepage

// ==== cltoken (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_cltoken {


namespace {

using namespace whale;
using namespace whale::cltoken;

std::vector<std::string> must_tokenize(std::string_view text, bool use_escape = true,
                                       char delimiter = '\0') {
    auto tokens = tokenize_all(text, use_escape, delimiter);
    if (!tokens.has_value()) {
        return {"<parse-error>"};
    }
    return std::move(*tokens);
}

} // namespace

TEST_CASE(cltoken_basic_split) {
    CHECK((must_tokenize("alpha beta  gamma") ==
           std::vector<std::string>{"alpha", "beta", "gamma"}));
    CHECK(must_tokenize("").empty());
    CHECK(must_tokenize("   \t ").empty());
    CHECK(must_tokenize("  padded  ") == std::vector<std::string>{"padded"});
    CHECK((must_tokenize("a\tb\nc") == std::vector<std::string>{"a", "b", "c"}));
}

TEST_CASE(cltoken_quoted_tokens) {
    CHECK((must_tokenize("\"foo bar\" baz") == std::vector<std::string>{"foo bar", "baz"}));
    CHECK((must_tokenize("\"\" x") == std::vector<std::string>{"", "x"}));
    CHECK(must_tokenize("\"a\\\"b\"") == std::vector<std::string>{"a\"b"});
    CHECK(must_tokenize("\"a\\\\b\"") == std::vector<std::string>{"a\\b"});
    // With escapes off, a backslash-quote ends the quoted token early.
    CHECK((must_tokenize("\"a\\\"b\"", false) == std::vector<std::string>{"a\\", "b\""}));
    // Unterminated quote is an error, not a partial token.
    CHECK(!tokenize_all("\"never closed").has_value());
    CHECK(!tokenize_all("ok \"never closed").has_value());
}

TEST_CASE(cltoken_embedded_quotes_preserved) {
    // Quotes inside an unquoted token stay verbatim (engine behavior).
    CHECK((must_tokenize("-ARG=\"foo bar baz\" next") ==
           std::vector<std::string>{"-ARG=\"foo bar baz\"", "next"}));
    CHECK((must_tokenize("a\"b c\"d e") == std::vector<std::string>{"a\"b c\"d", "e"}));
    // Escaped quote inside embedded quotes does not close them.
    CHECK((must_tokenize("x\"a\\\"b\"y z") == std::vector<std::string>{"x\"a\\\"b\"y", "z"}));
}

TEST_CASE(cltoken_custom_delimiter) {
    // With a custom delimiter, whitespace is ordinary content.
    CHECK((must_tokenize("a, b,c", true, ',') == std::vector<std::string>{"a", " b", "c"}));
    // Consecutive delimiters collapse (leading delimiters are skipped).
    CHECK((must_tokenize("a::b:", true, ':') == std::vector<std::string>{"a", "b"}));
    CHECK(must_tokenize("a b", true, ',') == std::vector<std::string>{"a b"});
    // Quoted tokens still work with a custom delimiter.
    CHECK((must_tokenize("\"a,b\",c", true, ',') == std::vector<std::string>{"a,b", "c"}));
}

TEST_CASE(cltoken_next_token_streaming) {
    std::string_view rest = "  one \"two words\" three";
    const auto first = next_token(rest);
    REQUIRE(first.has_value());
    CHECK(*first == "one");
    const auto second = next_token(rest);
    REQUIRE(second.has_value());
    CHECK(*second == "two words");
    const auto third = next_token(rest);
    REQUIRE(third.has_value());
    CHECK(*third == "three");
    CHECK(!next_token(rest).has_value());
    CHECK(!next_token(rest).has_value()); // stays exhausted
}

TEST_CASE(cltoken_alnum_and_hex) {
    std::string_view rest = "  abc_123 rest";
    const auto word = alnum_token(rest);
    REQUIRE(word.has_value());
    CHECK(*word == "abc_123");
    CHECK(rest == " rest");
    CHECK(!alnum_token(rest).has_value() == false);
    std::string_view punct = "!bang";
    CHECK(!alnum_token(punct).has_value());
    CHECK(punct == "!bang"); // whitespace-only skip happened (none here)

    CHECK(hex_digit_value('0') == 0);
    CHECK(hex_digit_value('9') == 9);
    CHECK(hex_digit_value('a') == 10);
    CHECK(hex_digit_value('F') == 15);
    CHECK(hex_digit_value('g') == -1);
    CHECK(hex_digit_value('/') == -1);
}

} // namespace test_cltoken

// ==== cmdline (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_cmdline {


namespace {

using namespace whale;
using namespace whale::cmdline;

bool vec_eq(const std::vector<std::string>& actual, std::initializer_list<const char*> expected) {
    if (actual.size() != expected.size()) {
        return false;
    }
    std::size_t i = 0;
    for (const char* want : expected) {
        if (actual[i++] != want) {
            return false;
        }
    }
    return true;
}

} // namespace

TEST_CASE(cmdline_parse_tokens_and_switches) {
    const auto parsed = parse("-Count=3 plain -Verbose file.txt");
    REQUIRE(parsed.has_value());
    CHECK(vec_eq(parsed->switches, {"Count=3", "Verbose"}));
    CHECK(vec_eq(parsed->tokens, {"Count=3", "plain", "Verbose", "file.txt"}));

    const auto empty = parse("");
    REQUIRE(empty.has_value());
    CHECK(empty->tokens.empty());
    CHECK(empty->switches.empty());

    // Only leading-dash tokens longer than one char are switches.
    const auto dash = parse("- a -x");
    REQUIRE(dash.has_value());
    CHECK(vec_eq(dash->switches, {"x"}));
    CHECK(vec_eq(dash->tokens, {"-", "a", "x"}));

    CHECK(!parse("\"unterminated").has_value());
}

TEST_CASE(cmdline_quoted_values_stay_intact) {
    const auto parsed = parse("-Name=\"foo bar\" -Count=3");
    REQUIRE(parsed.has_value());
    CHECK(parsed->get_param("Name") == std::optional<std::string>{"\"foo bar\""});
    CHECK(parsed->get_param("Count") == std::optional<std::string>{"3"});
    CHECK(parsed->has_param("Name"));
    CHECK(parsed->has_param("Count"));
    CHECK(!parsed->has_param("Missing"));
    CHECK(parsed->get_param("Missing") == std::nullopt);
}

TEST_CASE(cmdline_param_lookup_forms) {
    const auto parsed = parse("-Count 42 -Verbose -Name=run -Count=7");
    REQUIRE(parsed.has_value());
    CHECK(parsed->get_param("Count") == std::optional<std::string>{"42"});
    CHECK(parsed->get_param("Verbose") == std::optional<std::string>{"1"});
    CHECK(parsed->get_param("Name") == std::optional<std::string>{"run"});
    CHECK(parsed->count_param("Count") == 2u);
    CHECK(parsed->count_param("Verbose") == 1u);
    CHECK(parsed->count_param("Nope") == 0u);

    // Bare switch at end of line reads as "1".
    const auto tail = parse("-Flag");
    REQUIRE(tail.has_value());
    CHECK(tail->get_param("Flag") == std::optional<std::string>{"1"});

    // Value after '=' may itself contain '='.
    const auto eq = parse("-Expr=a=b=c");
    REQUIRE(eq.has_value());
    CHECK(eq->get_param("Expr") == std::optional<std::string>{"a=b=c"});
}

TEST_CASE(cmdline_build_from_argv) {
    const std::vector<std::string> argv{"prog", "-Count=3", "plain"};
    CHECK(build_from_argv(argv) == "-Count=3 plain");
    CHECK(build_from_argv(argv, "run", "end") == "run -Count=3 plain end");
    CHECK(build_from_argv(std::vector<std::string>{"prog"}).empty());

    // Arguments with spaces get quoted; key=value quotes only the value.
    const std::vector<std::string> spaced{"prog", "hello world", "-Msg=hi there", "tail"};
    CHECK(build_from_argv(spaced) == "\"hello world\" -Msg=\"hi there\" tail");

    // Arguments already containing a quote are left as-is.
    const std::vector<std::string> prequoted{"prog", "a \"b c\" d"};
    CHECK(build_from_argv(prequoted) == "a \"b c\" d");

    // Round trip: built line parses back to the same switches.
    const std::string built = build_from_argv(spaced);
    const auto reparsed = parse(built);
    REQUIRE(reparsed.has_value());
    CHECK(reparsed->get_param("Msg") == std::optional<std::string>{"\"hi there\""});
}

} // namespace test_cmdline

// ==== grammarcli (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_grammarcli {


namespace {

using namespace whale;
using namespace whale::grammarcli;

bool items_eq(const Result& result, std::initializer_list<std::pair<const char*, const char*>> expected) {
    if (!result.ok() || result.items.size() != expected.size()) {
        return false;
    }
    std::size_t i = 0;
    for (const auto& want : expected) {
        if (result.items[i].key != want.first || result.items[i].value != want.second) {
            return false;
        }
        ++i;
    }
    return true;
}

} // namespace

TEST_CASE(grammarcli_key_value_items) {
    CHECK(items_eq(parse_grammar_cli("-Count=3"), {{"Count", "3"}}));
    CHECK(items_eq(parse_grammar_cli("/Name=run"), {{"Name", "run"}}));
    CHECK(items_eq(parse_grammar_cli("--Flag=on"), {{"Flag", "on"}}));
    CHECK(items_eq(parse_grammar_cli("Key=Value"), {{"Key", "Value"}}));
    CHECK(items_eq(parse_grammar_cli("-Name = spaced"), {{"Name", "spaced"}}));
    CHECK(items_eq(parse_grammar_cli("-Empty="), {{"Empty", ""}}));
    // Dotted and underscored identifiers.
    CHECK(items_eq(parse_grammar_cli("-My.Key_1=v"), {{"My.Key_1", "v"}}));
}

TEST_CASE(grammarcli_bare_items_and_flags) {
    CHECK(items_eq(parse_grammar_cli("bare"), {{"bare", ""}}));
    CHECK(items_eq(parse_grammar_cli("-Verbose"), {{"Verbose", ""}}));
    CHECK(items_eq(parse_grammar_cli("123"), {{"", "123"}}));
    CHECK(items_eq(parse_grammar_cli("-5"), {{"", "-5"}}));
    CHECK(items_eq(parse_grammar_cli(""), {}));
    CHECK(items_eq(parse_grammar_cli("   "), {}));
    // Alphabetic words are keys (with empty values); only
    // non-identifier starts become bare values.
    CHECK(items_eq(parse_grammar_cli("cmd -Arg val -Other=2 tail"),
                   {{"cmd", ""}, {"Arg", ""}, {"val", ""}, {"Other", "2"}, {"tail", ""}}));
}

TEST_CASE(grammarcli_quoted_values_and_commands) {
    CHECK(items_eq(parse_grammar_cli("-Msg=\"hello world\""), {{"Msg", "hello world"}}));
    CHECK(items_eq(parse_grammar_cli("\"-Inner=1 -Flag\""), {{"Inner", "1"}, {"Flag", ""}}));
    CHECK(items_eq(parse_grammar_cli("pre \"-A=1\" post"),
                   {{"pre", ""}, {"A", "1"}, {"post", ""}}));
    // Backslash has no special meaning inside grammar values.
    CHECK(items_eq(parse_grammar_cli("-Path=\"a\\b\""), {{"Path", "a\\b"}}));

    const Result disallowed = parse_grammar_cli("\"-Inner=1\"", false);
    CHECK(!disallowed.ok());
    CHECK(disallowed.error == ParseError::DisallowedQuotedCommand);
}

TEST_CASE(grammarcli_errors_carry_offsets) {
    const Result unterminated_value = parse_grammar_cli("-Msg=\"oops");
    CHECK(!unterminated_value.ok());
    CHECK(unterminated_value.error == ParseError::UnbalancedQuote);
    CHECK(unterminated_value.error_offset == 5u); // at the opening quote

    const Result unterminated_cmd = parse_grammar_cli("\"-A=1");
    CHECK(!unterminated_cmd.ok());
    CHECK(unterminated_cmd.error == ParseError::UnbalancedQuote);
    CHECK(unterminated_cmd.error_offset == 0u);

    const Result disallowed = parse_grammar_cli("go \"-A=1\"", false);
    CHECK(disallowed.error == ParseError::DisallowedQuotedCommand);
    CHECK(disallowed.error_offset == 3u);
}

} // namespace test_grammarcli

// ==== textfilter (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_textfilter {


namespace {

using namespace whale;
using namespace whale::textfilter;

bool matches(const char* filter_text, const char* haystack) {
    return matches_filter(filter_text, haystack);
}

} // namespace

TEST_CASE(textfilter_implicit_and) {
    CHECK(matches("", "anything"));
    CHECK(matches("   ", "anything"));
    CHECK(matches("foo bar", "xxfooYYbarzz"));
    CHECK(!matches("foo bar", "xxfooYY"));
    CHECK(matches("FOO", "xxfooxx")); // case-insensitive
    CHECK(matches("foo", "FOOBAR"));
}

TEST_CASE(textfilter_operators) {
    CHECK(matches("foo OR bar", "xxbarxx"));
    CHECK(matches("foo || bar", "xxfoox"));
    CHECK(matches("foo | bar", "xxbar"));
    CHECK(matches("foo && bar", "foobar"));
    CHECK(matches("foo & bar", "foobar"));
    CHECK(matches("foo AND bar", "foobar"));
    CHECK(matches("NOT foo", "bar"));
    CHECK(!matches("NOT foo", "xxfooxx"));
    CHECK(matches("!foo", "bar"));
    CHECK(matches("foo AND NOT bar", "onlyfoo"));
    CHECK(!matches("foo AND NOT bar", "foobar"));
    // Precedence: AND binds tighter than OR.
    CHECK(matches("a OR b AND c", "xxbxxc"));
    CHECK(!matches("a OR b AND c", "xxbxx"));
    // Parentheses override.
    CHECK(matches("(a OR b) AND c", "xxacxx"));
    CHECK(!matches("(a OR b) AND c", "xxaxx"));
    // Operator words need a boundary: "ANDREW" is a term.
    CHECK(matches("ANDREW", "xANDREWx"));
    CHECK(!matches("ANDREW", "xANDx"));
}

TEST_CASE(textfilter_quoted_phrases) {
    CHECK(matches("\"quick brown\"", "the quick brown fox"));
    CHECK(!matches("\"quick brown\"", "quick red brown"));
    CHECK(matches("'single quoted'", "a single quoted b"));
    // Escaped quote inside a phrase.
    CHECK(matches("\"say \\\"hi\\\" now\"", "please say \"hi\" now"));
}

TEST_CASE(textfilter_term_modes) {
    // '+' exact match (whole value, case-insensitive).
    CHECK(matches("+foo", "foo"));
    CHECK(matches("+FOO", "foo"));
    CHECK(!matches("+foo", "xfoox"));
    // Leading ... anchors to the end; trailing ... to the start.
    CHECK(matches("...bar", "xxbar"));
    CHECK(!matches("...bar", "barxx"));
    CHECK(matches("foo...", "foobar"));
    CHECK(!matches("foo...", "xxfoo"));
    // '-' inverts the term.
    CHECK(matches("-foo", "bar"));
    CHECK(!matches("-foo", "xxfooxx"));
    // Combined: -"quoted phrase" and +exact inverted is allowed.
    CHECK(matches("-\"exact phrase\"", "other text"));
    CHECK(!matches("-\"exact phrase\"", "an exact phrase here"));
}

TEST_CASE(textfilter_parse_errors) {
    std::string error;
    CHECK(!Filter::parse("(foo", &error).has_value());
    CHECK(!error.empty());
    CHECK(!Filter::parse("\"unterminated", &error).has_value());
    CHECK(!Filter::parse("foo AND", &error).has_value());
    CHECK(!Filter::parse("foo OR", &error).has_value());
    CHECK(!Filter::parse("NOT", &error).has_value());
    CHECK(!Filter::parse("()", &error).has_value());
    CHECK(!Filter::parse("foo)", &error).has_value());
    // matches_filter is false on parse errors rather than matching all.
    CHECK(!matches("(foo", "foo"));

    const auto good = Filter::parse("alpha beta");
    REQUIRE(good.has_value());
    CHECK(!good->is_empty());
    CHECK(good->matches("xxalphaxxbetaxx"));
    CHECK(Filter::parse("").has_value());
    CHECK(Filter::parse("")->is_empty());
}

TEST_CASE(textfilter_reusable_filter_object) {
    const auto filter = Filter::parse("error -timeout");
    REQUIRE(filter.has_value());
    CHECK(filter->matches("an error occurred"));
    CHECK(!filter->matches("an error timeout"));
    CHECK(!filter->matches("all good"));
}

} // namespace test_textfilter

// ==== wildcard (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_wildcard {


namespace {

using namespace whale;
using namespace whale::wildcard;

bool matches(const char* pattern, const char* text) { return wildcard_match(pattern, text); }

} // namespace

TEST_CASE(wildcard_literals_and_empty) {
    CHECK(matches("", ""));
    CHECK(!matches("", "a"));
    CHECK(!matches("a", ""));
    CHECK(matches("abc", "abc"));
    CHECK(!matches("abc", "abd"));
    CHECK(!matches("abc", "abcd"));
    CHECK(!matches("abcd", "abc"));
}

TEST_CASE(wildcard_star_and_question) {
    CHECK(matches("*", ""));
    CHECK(matches("*", "anything at all"));
    CHECK(matches("*.txt", "notes.txt"));
    CHECK(!matches("*.txt", "notes.png"));
    CHECK(matches("a*c", "abc"));
    CHECK(matches("a*c", "ac"));
    CHECK(!matches("a*c", "ab"));
    CHECK(matches("*a*b*", "xxayybzz"));
    CHECK(!matches("*a*b*", "xxbyya"));
    CHECK(matches("**a**", "banana"));
    CHECK(!matches("?", ""));
    CHECK(matches("?", "x"));
    CHECK(!matches("?", "xy"));
    CHECK(matches("a?c", "abc"));
    CHECK(!matches("a?c", "ac"));
    CHECK(matches("???", "abc"));
}

TEST_CASE(wildcard_character_classes) {
    CHECK(matches("[abc]x", "ax"));
    CHECK(matches("[abc]x", "cx"));
    CHECK(!matches("[abc]x", "dx"));
    CHECK(matches("[a-z]x", "mx"));
    CHECK(!matches("[a-z]x", "Mx"));
    CHECK(matches("[0-9][0-9]", "42"));
    CHECK(!matches("[0-9][0-9]", "4x"));
    // Negation with ! and ^.
    CHECK(matches("[!abc]x", "dx"));
    CHECK(!matches("[!abc]x", "ax"));
    CHECK(matches("[^abc]x", "dx"));
    CHECK(!matches("[^abc]x", "bx"));
    // ']' as first member is literal.
    CHECK(matches("[]]x", "]x"));
    CHECK(!matches("[]]x", "ax"));
    CHECK(matches("[!]]x", "ax"));
    CHECK(!matches("[!]]x", "]x"));
    // '-' literal at the ends, range in the middle.
    CHECK(matches("[a-]x", "-x"));
    CHECK(matches("[a-]x", "ax"));
    CHECK(matches("[-a]x", "-x"));
    CHECK(matches("[a-cx]x", "bx"));
    CHECK(matches("[a-cx]x", "xx"));
    CHECK(!matches("[a-cx]x", "dx"));
}

TEST_CASE(wildcard_escapes_and_unterminated_class) {
    CHECK(matches(R"(a\*b)", "a*b"));
    CHECK(!matches(R"(a\*b)", "ab"));
    CHECK(matches(R"(a\?b)", "a?b"));
    CHECK(!matches(R"(a\?b)", "axb"));
    CHECK(matches(R"(\[abc)", "[abc"));
    CHECK(!matches(R"(\[abc)", "a"));
    // Trailing backslash is a literal backslash.
    CHECK(matches("a\\", "a\\"));
    CHECK(!matches("a\\", "a"));
    // Unterminated class: '[' is literal.
    CHECK(matches("[abc", "[abc"));
    CHECK(!matches("[abc", "a"));
    CHECK(matches("[", "["));
    // Escaped chars inside classes.
    CHECK(matches(R"([\]]x)", "]x"));
    CHECK(matches(R"([\\]x)", "\\x"));
}

TEST_CASE(wildcard_adversarial_patterns_stay_fast) {
    // Classic exponential-blowup pattern shape; memoization keeps it instant.
    const std::string many_a(60, 'a');
    CHECK(!matches("*a*a*a*a*a*a*a*a*b", many_a.c_str()));
    CHECK(matches("*a*a*a*a*a*a*a*a*", many_a.c_str()));
    const std::string long_text(500, 'x');
    CHECK(matches("*", long_text.c_str()));
    CHECK(!matches("*y", long_text.c_str()));
    CHECK(matches("*x*x*x*", long_text.c_str()));
}

TEST_CASE(wildcard_paths) {
    CHECK(matches("*.cpp", "main.cpp"));
    CHECK(matches("src/*.cpp", "src/main.cpp"));
    CHECK(matches("src/*", "src/a/b.cpp")); // '*' crosses separators here
    CHECK(matches("assets/?/icon.png", "assets/a/icon.png"));
    CHECK(!matches("assets/?/icon.png", "assets/ab/icon.png"));
    CHECK(matches("build/[rw]elease/*.o", "build/release/main.o"));
}

} // namespace test_wildcard

// ==== pathname (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_pathname {


namespace {

using namespace whale;
using namespace whale::pathname;

} // namespace

TEST_CASE(pathname_file_name_stem_parent) {
    CHECK(file_name("a/b/c.txt") == "c.txt");
    CHECK(file_name("c.txt") == "c.txt");
    CHECK(file_name("/c.txt") == "c.txt");
    CHECK(file_name("a\\b\\c.txt") == "c.txt");
    CHECK(file_name("").empty());

    CHECK(file_stem("a/b/c.txt") == "c");
    CHECK(file_stem("archive.tar.gz") == "archive.tar");
    CHECK(file_stem(".gitignore") == ".gitignore");
    CHECK(file_stem("noext") == "noext");
    CHECK(file_stem("dir.with.dots/file") == "file");

    CHECK(parent_path("a/b/c.txt") == "a/b");
    CHECK(parent_path("/file.txt") == "/");
    CHECK(parent_path("file.txt").empty());
    CHECK(parent_path("a\\b\\c") == "a\\b");
}

TEST_CASE(pathname_extension_rules) {
    CHECK(extension("a/b.txt") == "txt");
    CHECK(extension("a/b.txt", true) == ".txt");
    CHECK(extension("archive.tar.gz") == "gz");
    CHECK(extension(".hidden").empty());
    CHECK(extension(".hidden.txt") == "txt");
    CHECK(extension("noext").empty());
    CHECK(extension("dir.x/file").empty());
    CHECK(extension("file.").empty());

    CHECK(with_extension("a/b.txt", "md") == "a/b.md");
    CHECK(with_extension("a/b.txt", ".md") == "a/b.md");
    CHECK(with_extension("a/b", "md") == "a/b.md");
    CHECK(with_extension(".hidden", "md") == ".hidden.md");
    CHECK(with_extension("a/b.txt", "") == "a/b");
}

TEST_CASE(pathname_absolute_and_relative) {
    CHECK(is_absolute("/a/b"));
    CHECK(is_absolute("\\a\\b"));
    CHECK(is_absolute("C:\\a\\b"));
    CHECK(is_absolute("C:/a"));
    CHECK(!is_absolute("a/b"));
    CHECK(!is_absolute(""));
    CHECK(is_relative("a/b"));
    CHECK(is_relative("./a"));
    CHECK(!is_relative("/a"));
}

TEST_CASE(pathname_normalize_lexical) {
    CHECK(normalize("") == ".");
    CHECK(normalize(".") == ".");
    CHECK(normalize("/") == "/");
    CHECK(normalize("/a//b/./c/") == "/a/b/c");
    CHECK(normalize("a/b/../c") == "a/c");
    CHECK(normalize("a/../../b") == "../b");
    CHECK(normalize("../a") == "../a");
    CHECK(normalize("/../a") == "/a");
    CHECK(normalize("a\\b\\..\\c") == "a/c");
    CHECK(normalize("./a/./b/") == "a/b");
    CHECK(normalize("a/..") == ".");
    CHECK(normalize("C:\\a\\b") == "C:/a/b");
}

TEST_CASE(pathname_join_rules) {
    CHECK(join("a", "b") == "a/b");
    CHECK(join("a/", "b") == "a/b");
    CHECK(join("/a", "/b") == "/b"); // absolute second wins
    CHECK(join("", "b") == "b");
    CHECK(join("a", "") == "a");
    CHECK(join("a/b", "../c") == "a/c");
    CHECK(join("/a/b", "../../c") == "/c");
    CHECK(join("a", "b/c.txt") == "a/b/c.txt");
}

} // namespace test_pathname

// ==== strbuild (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_strbuild {


namespace {

using namespace whale;
using namespace whale::strbuild;

} // namespace

TEST_CASE(strbuild_append_basics_and_reuse) {
    StringBuilder builder;
    CHECK(builder.empty());
    builder.append("hello").append(' ').append(std::string_view{"world"});
    CHECK(builder.view() == "hello world");
    CHECK(builder.str() == "hello world");
    CHECK(builder.size() == 11u);
    builder.append_repeat('-', 3);
    CHECK(builder.view() == "hello world---");
    builder.append_line("next");
    CHECK(builder.view() == "hello world---next\n");

    const std::size_t capacity_before = builder.capacity();
    builder.clear();
    CHECK(builder.empty());
    CHECK(builder.capacity() >= capacity_before); // capacity retained
    builder.append("again");
    CHECK(builder.view() == "again");

    StringBuilder sized(128);
    CHECK(sized.capacity() >= 128u);
}

TEST_CASE(strbuild_append_numbers) {
    StringBuilder builder;
    builder.append_int(-42);
    CHECK(builder.view() == "-42");
    builder.clear();
    builder.append_int(std::numeric_limits<i64>::min());
    CHECK(builder.view() == "-9223372036854775808");
    builder.clear();
    builder.append_uint(18446744073709551615ull);
    CHECK(builder.view() == "18446744073709551615");
    builder.clear();
    builder.append_hex(0xDEADBEEFull, false, 4);
    CHECK(builder.view() == "deadbeef");
    builder.clear();
    builder.append_hex(0xFFull, true, 4);
    CHECK(builder.view() == "00FF");
    builder.clear();
    builder.append_double(1.5);
    CHECK(builder.view() == "1.5");
    builder.clear();
    builder.append_double(0.1);
    CHECK(builder.view() == "0.1");
}

TEST_CASE(strbuild_format_conversions) {
    StringBuilder builder;
    builder.append_format("%s=%d", "fps", 60);
    CHECK(builder.view() == "fps=60");
    builder.clear();
    builder.append_format("%u|%x|%X", 255u, 255, 255);
    CHECK(builder.view() == "255|ff|FF");
    builder.clear();
    builder.append_format("100%%");
    CHECK(builder.view() == "100%");
    builder.clear();
    builder.append_format("%c%c%c", 'a', 'b', 'c');
    CHECK(builder.view() == "abc");
    builder.clear();
    builder.append_format("%f", 1.5);
    CHECK(builder.view() == "1.500000");
    builder.clear();
    builder.append_format("%.2f", 3.14159);
    CHECK(builder.view() == "3.14");
    builder.clear();
    builder.append_format("%e", 12345.0);
    CHECK(builder.view() == "1.234500e+04");
}

TEST_CASE(strbuild_format_width_and_alignment) {
    StringBuilder builder;
    builder.append_format("[%5d]", 42);
    CHECK(builder.view() == "[   42]");
    builder.clear();
    builder.append_format("[%-5d]", 42);
    CHECK(builder.view() == "[42   ]");
    builder.clear();
    builder.append_format("%05d", -42);
    CHECK(builder.view() == "-0042");
    builder.clear();
    builder.append_format("%08x", 0xABCu);
    CHECK(builder.view() == "00000abc");
    builder.clear();
    builder.append_format("[%6s]", "hi");
    CHECK(builder.view() == "[    hi]");
    builder.clear();
    builder.append_format("[%-6s]", "hi");
    CHECK(builder.view() == "[hi    ]");
    builder.clear();
    builder.append_format("%.3s", "abcdef");
    CHECK(builder.view() == "abc");
}

TEST_CASE(strbuild_format_edge_cases) {
    StringBuilder builder;
    // Unsupported conversions pass through and consume no argument.
    builder.append_format("%q %d", 7);
    CHECK(builder.view() == "%q 7");
    builder.clear();
    // Missing argument renders the specifier literally.
    builder.append_format("%d and %d", 1);
    CHECK(builder.view() == "1 and %d");
    builder.clear();
    // Trailing lone percent.
    builder.append_format("trail%");
    CHECK(builder.view() == "trail%");
    builder.clear();
    // %s from string and string_view arguments.
    const std::string owned = "owned";
    builder.append_format("%s/%s", owned, std::string_view{"view"});
    CHECK(builder.view() == "owned/view");
}

TEST_CASE(strbuild_join_helper) {
    const std::vector<std::string_view> parts{"a", "bb", "ccc"};
    CHECK(join(", ", parts) == "a, bb, ccc");
    CHECK(join("-", std::span<const std::string_view>{}) == "");
    const std::vector<std::string> owned{"x", "y"};
    CHECK(join("/", owned) == "x/y");
    CHECK(join("", parts) == "abbccc");
}

} // namespace test_strbuild

// ==== ini (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_ini {


namespace {

using namespace whale;
using namespace whale::ini;

Document must_parse(std::string_view text) {
    Error error;
    std::optional<Document> doc = parse(text, &error);
    CHECK(doc.has_value());
    if (!doc.has_value()) {
        CHECK(error.ok());
        return Document{};
    }
    return *doc;
}

} // namespace

TEST_CASE(ini_sections_and_values) {
    const Document doc = must_parse(
        "; top comment\n"
        "title = Whale\n"
        "debug = true\n"
        "\n"
        "# graphics section\n"
        "[graphics]\n"
        "width = 1920\n"
        "height=1080\n"
        "fullscreen = yes ; inline note\n"
        "[audio]\n"
        "volume = 0.8\n");
    REQUIRE(doc.get("", "title").has_value());
    CHECK(doc.get("", "title").value() == "Whale");
    CHECK(doc.get("", "debug").value() == "true");
    CHECK(doc.get("graphics", "width").value() == "1920");
    CHECK(doc.get("graphics", "height").value() == "1080");
    CHECK(doc.get("graphics", "fullscreen").value() == "yes");
    CHECK(doc.get("audio", "volume").value() == "0.8");
    CHECK(!doc.get("audio", "width").has_value());
    CHECK(!doc.get("video", "width").has_value());
    CHECK(doc.find_section("graphics") != nullptr);
    CHECK(doc.find_section("nope") == nullptr);
}

TEST_CASE(ini_trimming_crlf_and_equals_in_values) {
    const Document doc = must_parse("  key  =  value with spaces  \r\npath = C:\\a=b\\c\r\n");
    CHECK(doc.get("", "key").value() == "value with spaces");
    CHECK(doc.get("", "path").value() == "C:\\a=b\\c");
    // Semicolons inside a value without preceding whitespace stay.
    const Document semi = must_parse("expr = a;b\n");
    CHECK(semi.get("", "expr").value() == "a;b");
}

TEST_CASE(ini_duplicate_keys_and_sections_merge) {
    const Document doc = must_parse("[s]\na=1\n[t]\nb=2\n[s]\na=3\nc=4\n");
    CHECK(doc.sections.size() == 2);
    CHECK(doc.get("s", "a").value() == "3"); // last wins
    CHECK(doc.get("s", "c").value() == "4");
    const Section* section = doc.find_section("s");
    REQUIRE(section != nullptr);
    CHECK(section->entries.size() == 2);
    CHECK(section->entries[0].first == "a"); // first position kept
    CHECK(section->find("c") != nullptr);
    CHECK(section->find("missing") == nullptr);
}

TEST_CASE(ini_errors_carry_line_numbers) {
    const struct {
        const char* text;
        ErrorCode code;
        u32 line;
    } cases[] = {
        {"[unterminated\n", ErrorCode::BadSectionHeader, 1},
        {"[]\n", ErrorCode::EmptySectionName, 1},
        {"[  ]\n", ErrorCode::EmptySectionName, 1},
        {"good=1\nnot an entry\n", ErrorCode::MissingEquals, 2},
        {"=orphan\n", ErrorCode::EmptyKey, 1},
        {"a=1\n\n[s]\nbroken line\n", ErrorCode::MissingEquals, 4},
    };
    for (const auto& test_case : cases) {
        Error error;
        const std::optional<Document> parsed = parse(test_case.text, &error);
        CHECK(!parsed.has_value());
        CHECK(error.code == test_case.code);
        CHECK(error.line == test_case.line);
    }
}

TEST_CASE(ini_serialize_round_trip) {
    Document doc = must_parse("title=Whale\n[gfx]\nwidth=1920\n");
    doc.set("gfx", "height", "1080");
    doc.set("audio", "volume", "0.5");
    doc.set("", "title", "Whale II"); // replace in place
    const std::string text = serialize(doc);
    const Document again = must_parse(text);
    CHECK(again.get("", "title").value() == "Whale II");
    CHECK(again.get("gfx", "width").value() == "1920");
    CHECK(again.get("gfx", "height").value() == "1080");
    CHECK(again.get("audio", "volume").value() == "0.5");
    CHECK(serialize(again) == text); // stable canonical form

    // Empty document serializes empty; empty text parses to it.
    CHECK(serialize(Document{}).empty());
    CHECK(must_parse("").sections.empty());
    CHECK(must_parse("; only a comment\n# another\n").sections.empty());
}

} // namespace test_ini

// ==== csv (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_csv {


namespace {

using namespace whale;
using namespace whale::csv;

Table must_parse(std::string_view text, char delimiter = ',') {
    Error error;
    std::optional<Table> table = parse(text, delimiter, &error);
    CHECK(table.has_value());
    if (!table.has_value()) {
        CHECK(error.ok());
        return {};
    }
    return *table;
}

} // namespace

TEST_CASE(csv_basic_rows_and_delimiters) {
    const Table table = must_parse("a,b,c\n1,2,3\n");
    REQUIRE(table.size() == 2);
    CHECK(table[0] == Row({"a", "b", "c"}));
    CHECK(table[1] == Row({"1", "2", "3"}));

    // CRLF and lone CR both break rows.
    const Table crlf = must_parse("a,b\r\nc,d\re,f");
    REQUIRE(crlf.size() == 3);
    CHECK(crlf[2] == Row({"e", "f"}));

    // Ragged rows keep their length.
    const Table ragged = must_parse("a,b\nonly\n");
    REQUIRE(ragged.size() == 2);
    CHECK(ragged[1].size() == 1);

    // Empty fields, trailing delimiter, final newline semantics.
    const Table sparse = must_parse("a,,c,\n");
    REQUIRE(sparse.size() == 1);
    CHECK(sparse[0] == Row({"a", "", "c", ""}));
    CHECK(must_parse("").empty());
    const Table one_newline = must_parse("\n");
    REQUIRE(one_newline.size() == 1);
    CHECK(one_newline[0] == Row({""}));
}

TEST_CASE(csv_quoted_fields) {
    const Table table = must_parse("\"a,b\",c\n\"line1\nline2\",\"say \"\"hi\"\"\"\n");
    REQUIRE(table.size() == 2);
    CHECK(table[0] == Row({"a,b", "c"}));
    CHECK(table[1] == Row({"line1\nline2", "say \"hi\""}));
    // Empty quoted field.
    const Table empty = must_parse("\"\",x\n");
    CHECK(empty[0] == Row({"", "x"}));
    // Custom delimiter with a quoted field.
    const Table semi = must_parse("a;b;\"c;d\"", ';');
    CHECK(semi[0] == Row({"a", "b", "c;d"}));
}

TEST_CASE(csv_strict_errors_carry_offsets) {
    const struct {
        const char* text;
        ErrorCode code;
        usize offset;
    } cases[] = {
        {"\"unterminated", ErrorCode::UnterminatedQuote, 0},
        {"ok,\"bad", ErrorCode::UnterminatedQuote, 3},
        {"a\"b,c", ErrorCode::BareQuote, 1},
        {"\"ok\"x,c", ErrorCode::CharAfterQuote, 4},
        {"\"ok\" ,c", ErrorCode::CharAfterQuote, 4},
    };
    for (const auto& test_case : cases) {
        Error error;
        const std::optional<Table> parsed = parse(test_case.text, ',', &error);
        CHECK(!parsed.has_value());
        CHECK(error.code == test_case.code);
        CHECK(error.offset == test_case.offset);
    }
}

TEST_CASE(csv_serialize_quoting_and_round_trip) {
    const Table table{{"a", "b,c", "say \"hi\"", "multi\nline", ""}, {"plain", "x", "y", "z", "w"}};
    const std::string text = serialize(table);
    CHECK(text == "a,\"b,c\",\"say \"\"hi\"\"\",\"multi\nline\",\nplain,x,y,z,w");
    CHECK(must_parse(text) == table);

    // Simple tables need no quotes and join with LF.
    const Table simple{{"a", "b"}, {"c", "d"}};
    CHECK(serialize(simple) == "a,b\nc,d");
    CHECK(serialize(Table{}) == "");
    CHECK(serialize(Table{Row{}}) == "");
    // Custom delimiter round-trips too.
    const Table semi{{"a", "b;c"}, {"d", "e"}};
    CHECK(must_parse(serialize(semi, ';'), ';') == semi);
}

} // namespace test_csv

// ==== xml (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_xml {


namespace {

using namespace whale;
using namespace whale::xml;

Element must_parse(std::string_view text) {
    Error error;
    std::optional<Element> element = parse_document(text, &error);
    CHECK(element.has_value());
    if (!element.has_value()) {
        CHECK(error.ok());
        return Element{};
    }
    return *element;
}

} // namespace

TEST_CASE(xml_basic_tree_and_accessors) {
    const Element root = must_parse(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
        "<root name=\"whale\" count='3'>\n"
        "  <child id=\"1\">hello</child>\n"
        "  <child id=\"2\"/>\n"
        "  <empty></empty>\n"
        "</root>");
    CHECK(root.name == "root");
    REQUIRE(root.attribute("name") != nullptr);
    CHECK(*root.attribute("name") == "whale");
    CHECK(*root.attribute("count") == "3"); // single quotes parse too
    CHECK(root.attribute("missing") == nullptr);
    CHECK(root.children.size() == 3);
    const Element* first = root.find_child("child");
    REQUIRE(first != nullptr);
    CHECK(first->text == "hello");
    CHECK(*first->attribute("id") == "1");
    const auto children = root.children_named("child");
    CHECK(children.size() == 2);
    CHECK(children[1]->children.empty());
    const Element* empty = root.find_child("empty");
    REQUIRE(empty != nullptr);
    CHECK(empty->text.empty());
}

TEST_CASE(xml_entities_cdata_and_comments) {
    const Element root = must_parse(
        "<r a=\"x &amp; y\">1 &lt; 2 &amp;&amp; &#65;&#x42;<!-- gone -->"
        "<![CDATA[<raw>&amp;]]><c/></r>");
    CHECK(*root.attribute("a") == "x & y");
    CHECK(root.text == "1 < 2 && AB<raw>&amp;");
    CHECK(root.children.size() == 1);
    CHECK(root.find_child("c") != nullptr);
    // Numeric reference to a non-ASCII code point.
    const Element accented = must_parse("<r>caf&#233; &#x1F600;</r>");
    CHECK(accented.text == std::string("caf\xC3\xA9 \xF0\x9F\x98\x80"));
}

TEST_CASE(xml_duplicate_attributes_last_wins) {
    const Element root = must_parse("<r a=\"1\" a=\"2\"/>");
    REQUIRE(root.attribute("a") != nullptr);
    CHECK(*root.attribute("a") == "2");
    CHECK(root.attributes.size() == 1);
}

TEST_CASE(xml_serialize_round_trip) {
    const Element root = must_parse(
        "<root a=\"1 &amp; 2\"><child>text &lt;x&gt;</child><empty/><n x=\"y\">tail</n></root>");
    const std::string text = serialize(root);
    const Element again = must_parse(text);
    CHECK(again == root);
    // Escaping on output.
    Element manual;
    manual.name = "t";
    manual.attributes.emplace_back("q", "\"quoted\" & <raw>");
    manual.text = "a<b>&c";
    const std::string written = serialize(manual);
    CHECK(written.find("&quot;") != std::string::npos);
    CHECK(written.find("&lt;raw>") != std::string::npos);
    CHECK(must_parse(written) == manual);
    // Empty element self-closes.
    Element empty;
    empty.name = "br";
    CHECK(serialize(empty) == "<br/>");
}

TEST_CASE(xml_rejects_malformed_documents) {
    const struct {
        const char* text;
        ErrorCode code;
    } cases[] = {
        {"", ErrorCode::UnexpectedEnd},
        {"plain text", ErrorCode::UnexpectedChar},
        {"<1bad/>", ErrorCode::InvalidName},
        {"<root>", ErrorCode::UnexpectedEnd},
        {"<root></other>", ErrorCode::MismatchedTag},
        {"<root><a></root>", ErrorCode::MismatchedTag},
        {"<root>&bogus;</root>", ErrorCode::InvalidEntity},
        {"<root>&#xD800;</root>", ErrorCode::InvalidEntity},
        {"<root>&#0;</root>", ErrorCode::InvalidEntity},
        {"<root a=unquoted/>", ErrorCode::BadAttribute},
        {"<root a=\"unterminated>", ErrorCode::UnexpectedEnd},
        {"<a/><b/>", ErrorCode::TrailingData},
        {"<a/>tail", ErrorCode::TrailingData},
        {"<a><![CDATA[never closed</a>", ErrorCode::UnexpectedEnd},
    };
    for (const auto& test_case : cases) {
        Error error;
        const std::optional<Element> parsed = parse_document(test_case.text, &error);
        CHECK(!parsed.has_value());
        CHECK(error.code == test_case.code);
    }
    // DOCTYPE internal subset is unsupported, plain DOCTYPE is skipped.
    {
        Error error;
        CHECK(!parse_document("<!DOCTYPE r [ <!ENTITY x \"y\"> ]><r/>", &error).has_value());
        CHECK(error.code == ErrorCode::UnsupportedMarkup);
    }
    CHECK(parse_document("<!DOCTYPE r><r/>").has_value());
    // Depth cap.
    std::string deep;
    for (int i = 0; i < 300; ++i) {
        deep += "<n>";
    }
    Error error;
    CHECK(!parse_document(deep, &error).has_value());
    CHECK(error.code == ErrorCode::TooDeep);
}

} // namespace test_xml

// ==== args (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_args {


namespace {

using namespace whale;
using namespace whale::args;

std::array<FlagSpec, 4> spec{{
    {"verbose", 'v', false},
    {"output", 'o', true},
    {"count", 'c', true},
    {"dry-run", 'n', false},
}};

Result parse(std::vector<std::string> argv) { return parse_args(argv, spec); }

} // namespace

TEST_CASE(args_long_flags_and_values) {
    const Result result = parse({"--output", "out.bin", "--count=3", "--verbose", "input.txt"});
    REQUIRE(result.ok());
    CHECK(result.value("output") == "out.bin");
    CHECK(result.value("count") == "3");
    CHECK(result.has("verbose"));
    CHECK(result.value("verbose").empty());
    REQUIRE(result.positional.size() == 1);
    CHECK(result.positional[0] == "input.txt");
    CHECK(!result.has("dry-run"));
    CHECK(result.value_opt("dry-run") == std::nullopt);
}

TEST_CASE(args_short_flags_combined_and_attached) {
    const Result combined = parse({"-vn"});
    REQUIRE(combined.ok());
    CHECK(combined.has("verbose"));
    CHECK(combined.has("dry-run"));

    const Result separate = parse({"-o", "file.bin"});
    CHECK(separate.value("output") == "file.bin");

    const Result attached = parse({"-ofile.bin"});
    CHECK(attached.value("output") == "file.bin");

    const Result equals = parse({"-o=file.bin"});
    CHECK(equals.value("output") == "file.bin");

    // Bool shorts before a value short in one token.
    const Result mixed = parse({"-vo", "file.bin"});
    REQUIRE(mixed.ok());
    CHECK(mixed.has("verbose"));
    CHECK(mixed.value("output") == "file.bin");
}

TEST_CASE(args_positional_and_terminator) {
    const Result dashed = parse({"-", "--verbose"});
    REQUIRE(dashed.ok());
    REQUIRE(dashed.positional.size() == 1);
    CHECK(dashed.positional[0] == "-");
    CHECK(dashed.has("verbose"));

    const Result after_terminator = parse({"--", "--verbose", "-o", "x"});
    REQUIRE(after_terminator.ok());
    CHECK(!after_terminator.has("verbose"));
    CHECK(after_terminator.positional.size() == 3);
    CHECK(after_terminator.positional[0] == "--verbose");

    const Result empty = parse({});
    CHECK(empty.ok());
    CHECK(empty.positional.empty());
}

TEST_CASE(args_repeated_value_last_wins) {
    const Result result = parse({"--output=a", "--output=b", "-oa"});
    REQUIRE(result.ok());
    CHECK(result.value("output") == "a");
}

TEST_CASE(args_errors_are_reported) {
    const Result unknown_long = parse({"--nope"});
    CHECK(!unknown_long.ok());
    CHECK(unknown_long.error.find("--nope") != std::string::npos);

    const Result unknown_short = parse({"-z"});
    CHECK(!unknown_short.ok());
    CHECK(unknown_short.error.find("-z") != std::string::npos);

    const Result missing_long = parse({"--output"});
    CHECK(!missing_long.ok());
    CHECK(missing_long.error.find("output") != std::string::npos);

    const Result missing_short = parse({"-o"});
    CHECK(!missing_short.ok());

    const Result bool_with_value = parse({"--verbose=yes"});
    CHECK(!bool_with_value.ok());
}

TEST_CASE(args_values_that_look_like_flags) {
    // A value slot consumes the next token even if it starts with '-'.
    const Result result = parse({"--output", "--verbose"});
    REQUIRE(result.ok());
    CHECK(result.value("output") == "--verbose");
    CHECK(!result.has("verbose"));

    // Inline empty value is allowed.
    const Result empty_value = parse({"--output="});
    REQUIRE(empty_value.ok());
    CHECK(empty_value.has("output"));
    CHECK(empty_value.value("output").empty());
}

} // namespace test_args

// ==== exprcalc (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_exprcalc {


namespace {

using namespace whale;
using namespace whale::exprcalc;

bool near_value(const EvalResult& result, f64 expected, f64 epsilon = 1e-9) {
    return result.ok && std::abs(result.value - expected) <= epsilon;
}

} // namespace

TEST_CASE(exprcalc_arithmetic_precedence) {
    CHECK(near_value(evaluate("1 + 2 * 3"), 7.0));
    CHECK(near_value(evaluate("(1 + 2) * 3"), 9.0));
    CHECK(near_value(evaluate("10 / 4"), 2.5));
    CHECK(near_value(evaluate("10 % 3"), 1.0));
    CHECK(near_value(evaluate("2 ^ 3 ^ 2"), 512.0)); // right-associative
    CHECK(near_value(evaluate("-2^2"), -4.0));
    CHECK(near_value(evaluate("--5"), 5.0));
    CHECK(near_value(evaluate("1 + -2"), -1.0));
    CHECK(near_value(evaluate(".5 + .25"), 0.75));
    CHECK(near_value(evaluate("1.5e3"), 1500.0));
    CHECK(near_value(evaluate("2E-2"), 0.02, 1e-12));
    CHECK(near_value(evaluate("  42  "), 42.0));
}

TEST_CASE(exprcalc_variables_and_constants) {
    const std::array<Variable, 2> vars{Variable{"x", 3.0}, Variable{"speed.max", 100.0}};
    CHECK(near_value(evaluate("x * 2 + 1", vars), 7.0));
    CHECK(near_value(evaluate("speed.max / 4", vars), 25.0));
    CHECK(near_value(evaluate("pi"), 3.141592653589793, 1e-12));
    CHECK(near_value(evaluate("tau"), 6.283185307179586, 1e-12));
    CHECK(near_value(evaluate("e"), 2.718281828459045, 1e-12));
    // Variables shadow the constants.
    const std::array<Variable, 1> shadow{Variable{"pi", 3.0}};
    CHECK(near_value(evaluate("pi", shadow), 3.0));
    const auto missing = evaluate("nope + 1", vars);
    CHECK(!missing.ok);
    CHECK(missing.error.find("undefined") != std::string::npos);
}

TEST_CASE(exprcalc_functions) {
    CHECK(near_value(evaluate("abs(-3)"), 3.0));
    CHECK(near_value(evaluate("min(2, 5)"), 2.0));
    CHECK(near_value(evaluate("max(2, 5)"), 5.0));
    CHECK(near_value(evaluate("clamp(150, 0, 100)"), 100.0));
    CHECK(near_value(evaluate("clamp(-5, 0, 100)"), 0.0));
    CHECK(near_value(evaluate("sqrt(16)"), 4.0));
    CHECK(near_value(evaluate("pow(2, 10)"), 1024.0));
    CHECK(near_value(evaluate("floor(2.7)"), 2.0));
    CHECK(near_value(evaluate("ceil(2.1)"), 3.0));
    CHECK(near_value(evaluate("round(2.5)"), 3.0));
    CHECK(near_value(evaluate("sin(0)"), 0.0));
    CHECK(near_value(evaluate("cos(0)"), 1.0));
    CHECK(near_value(evaluate("exp(1)"), 2.718281828459045, 1e-12));
    CHECK(near_value(evaluate("ln(e)"), 1.0, 1e-12));
    CHECK(near_value(evaluate("log10(1000)"), 3.0, 1e-12));
    CHECK(near_value(evaluate("lerp(0, 10, 0.25)"), 2.5));
    CHECK(near_value(evaluate("min(max(1, 2), sqrt(81))"), 2.0));
    // Nested calls and expressions as arguments.
    CHECK(near_value(evaluate("pow(abs(-2), 1 + 2)"), 8.0));
}

TEST_CASE(exprcalc_errors_report_offsets) {
    const auto div_zero = evaluate("1 / 0");
    CHECK(!div_zero.ok);
    CHECK(div_zero.error_offset == 2u);
    CHECK(!evaluate("1 % 0").ok);
    CHECK(!evaluate("sqrt(-1)").ok);
    CHECK(!evaluate("ln(0)").ok);
    CHECK(!evaluate("log10(-5)").ok);
    CHECK(!evaluate("pow(10, 400)").ok); // overflow to infinity is an error

    CHECK(!evaluate("").ok);
    CHECK(!evaluate("1 +").ok);
    CHECK(!evaluate("(1 + 2").ok);
    CHECK(!evaluate("1 2").ok);        // trailing input
    CHECK(!evaluate("unknownfn(1)").ok);
    CHECK(!evaluate("min(1)").ok);     // arity
    CHECK(!evaluate("min(1, 2, 3)").ok);
    CHECK(!evaluate("* 3").ok);
    CHECK(!evaluate("1e").ok);         // malformed exponent
    CHECK(!evaluate("2 $ 3").ok);

    // Offsets point at the failure site for a few cases.
    CHECK(evaluate("1 + * 2").error_offset == 4u);
    CHECK(evaluate("x + y").error_offset == 0u); // first undefined variable
}

} // namespace test_exprcalc

// ==== fnv (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_fnv {


namespace {

using namespace whale;
using namespace whale::fnv;

// Canonical FNV reference vectors.
static_assert(fnv1a32("") == 0x811C9DC5u);
static_assert(fnv1a32("a") == 0xE40C292Cu);
static_assert(fnv1a32("foobar") == 0xBF9CF968u);
static_assert(fnv1a64("") == 0xCBF29CE484222325ull);
static_assert(fnv1a64("a") == 0xAF63DC4C8601EC8Cull);
static_assert(fnv1a64("foobar") == 0x85944171F73967E8ull);

} // namespace

TEST_CASE(fnv_reference_vectors_1a) {
    CHECK(fnv1a32(std::string_view{}) == kOffset32);
    CHECK(fnv1a64(std::string_view{}) == kOffset64);
    CHECK(fnv1a32("foobar") == 0xBF9CF968u);
    CHECK(fnv1a64("foobar") == 0x85944171F73967E8ull);

    const std::array<u8, 3> bytes{0x61, 0x62, 0x63}; // "abc"
    CHECK(fnv1a32(bytes) == fnv1a32("abc"));
    CHECK(fnv1a64(bytes) == fnv1a64("abc"));
    CHECK(fnv1a64(bytes.data(), bytes.size()) == fnv1a64("abc"));
    // Different inputs, different digests (sanity, not a proof).
    CHECK(fnv1a64("abc") != fnv1a64("abd"));
    CHECK(fnv1a32("abc") != fnv1a32("abcd"));
}

TEST_CASE(fnv1_differs_from_1a) {
    CHECK(fnv132(std::string_view{}) == kOffset32);
    CHECK(fnv164(std::string_view{}) == kOffset64);
    CHECK(fnv132("foobar") != fnv1a32("foobar"));
    CHECK(fnv164("foobar") != fnv1a64("foobar"));
    // FNV-1 of "a" (32-bit): (offset * prime) ^ 'a'.
    CHECK(fnv132("a") == ((kOffset32 * kPrime32) ^ 0x61u));
}

TEST_CASE(fnv_incremental_matches_one_shot) {
    Hasher64 hasher;
    hasher.update(std::string_view{"foo"});
    hasher.update(std::string_view{"bar"});
    CHECK(hasher.digest() == fnv1a64("foobar"));

    Hasher32 hasher32;
    const std::array<u8, 6> bytes{'f', 'o', 'o', 'b', 'a', 'r'};
    for (const u8 byte : bytes) {
        hasher32.update_byte(byte);
    }
    CHECK(hasher32.digest() == fnv1a32("foobar"));

    // Seeded continuation equals one-shot with the same seed.
    const u64 seed = fnv1a64("foo");
    CHECK(fnv1a64("bar", seed) == fnv1a64("foobar"));
    Hasher64 seeded(seed);
    seeded.update("bar");
    CHECK(seeded.finish() == fnv1a64("foobar"));

    // Reset returns to the basis.
    hasher.reset();
    CHECK(hasher.digest() == kOffset64);
    hasher32.reset(123u);
    CHECK(hasher32.digest() == 123u);
}

TEST_CASE(fnv_append_integers) {
    Hasher64 hasher;
    hasher.append_u32(0xDEADBEEFu);
    hasher.append_u64(0x0123456789ABCDEFull);
    const std::array<u8, 12> expected{0xEF, 0xBE, 0xAD, 0xDE, 0xEF, 0xCD, 0xAB, 0x89, 0x67, 0x45,
                                      0x23, 0x01};
    CHECK(hasher.digest() == fnv1a64(expected));

    Hasher32 small;
    small.append_u32(1u);
    const std::array<u8, 4> one_le{1, 0, 0, 0};
    CHECK(small.digest() == fnv1a32(one_le));
}

} // namespace test_fnv

// ==== sha1 (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_sha1 {


namespace {

using namespace whale;
using namespace whale::sha1;

} // namespace

TEST_CASE(sha1_standard_vectors) {
    CHECK(sha1_hex("") == "da39a3ee5e6b4b0d3255bfef95601890afd80709");
    CHECK(sha1_hex("abc") == "a9993e364706816aba3e25717850c26c9cd0d89d");
    CHECK(sha1_hex("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq") ==
          "84983e441c3bd26ebaae4aa1f95129e5e54670f1");
    CHECK(sha1_hex("The quick brown fox jumps over the lazy dog") ==
          "2fd4e1c67a2d28fced849ee1bb76e7391b93eb12");
    const std::string million_a(1000000, 'a');
    CHECK(sha1_hex(million_a) == "34aa973cd4c4daa4f61eeb2bdbad27316534016f");

    const Digest digest = compute_digest("abc");
    CHECK(digest.size() == 20u);
    CHECK(digest[0] == 0xA9u);
    CHECK(to_hex(digest).size() == 40u);
}

TEST_CASE(sha1_incremental_matches_one_shot) {
    const std::string message = "SHA-1 incremental update path";
    Sha1 hasher;
    for (std::size_t i = 0; i < message.size(); i += 7) {
        hasher.update(std::string_view{message}.substr(i, 7));
    }
    CHECK(hasher.finish() == compute_digest(message));

    const std::string_view short_text = "boundary-test";
    for (std::size_t split = 0; split <= short_text.size(); ++split) {
        Sha1 h;
        h.update(short_text.substr(0, split));
        h.update(short_text.substr(split));
        CHECK(h.finish() == compute_digest(short_text));
    }

    // finish() resets for reuse.
    Sha1 reused;
    reused.update("abc");
    const Digest first = reused.finish();
    reused.update("abc");
    CHECK(reused.finish() == first);
    CHECK(first == compute_digest("abc"));
}

TEST_CASE(sha1_padding_boundaries_consistent) {
    Digest previous;
    bool have_previous = false;
    for (const std::size_t len : {54u, 55u, 56u, 57u, 63u, 64u, 65u, 119u, 120u, 128u}) {
        const std::string text(len, 'y');
        Sha1 h;
        h.update(text.substr(0, len / 2));
        h.update(text.substr(len / 2));
        const Digest digest = h.finish();
        CHECK(digest == compute_digest(text));
        if (have_previous) {
            CHECK(digest != previous);
        }
        previous = digest;
        have_previous = true;
    }
}

} // namespace test_sha1

// ==== sha256 (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_sha256 {


namespace {

using namespace whale;
using namespace whale::sha256;

std::string repeated(char c, std::size_t count) { return std::string(count, c); }

} // namespace

TEST_CASE(sha256_standard_vectors) {
    CHECK(sha256_hex("") == "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
    CHECK(sha256_hex("abc") ==
          "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
    CHECK(sha256_hex("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq") ==
          "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
    const std::string million_a = repeated('a', 1000000);
    CHECK(sha256_hex(million_a) ==
          "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0");

    const Digest digest = compute_digest("abc");
    CHECK(digest[0] == 0xBAu);
    CHECK(digest[31] == 0xADu);
    CHECK(to_hex(digest).size() == 64u);
}

TEST_CASE(sha256_incremental_matches_one_shot) {
    const std::string message = "The quick brown fox jumps over the lazy dog";
    Sha256 hasher;
    for (const char c : message) {
        const u8 byte = static_cast<u8>(c);
        hasher.update(&byte, 1);
    }
    CHECK(hasher.finish() == compute_digest(message));

    // Split at every possible boundary for a short input.
    const std::string_view short_text = "boundary-test";
    for (std::size_t split = 0; split <= short_text.size(); ++split) {
        Sha256 h;
        h.update(short_text.substr(0, split));
        h.update(short_text.substr(split));
        CHECK(h.finish() == compute_digest(short_text));
    }

    // finish() resets the hasher for reuse.
    Sha256 reused;
    reused.update("abc");
    const Digest first = reused.finish();
    reused.update("abc");
    CHECK(reused.finish() == first);
    CHECK(first == compute_digest("abc"));
}

TEST_CASE(sha256_padding_boundaries_consistent) {
    // Lengths around the 55/56/64 padding edges: incremental and
    // one-shot must agree, and distinct lengths digest differently.
    Digest previous;
    bool have_previous = false;
    for (const std::size_t len : {54u, 55u, 56u, 57u, 63u, 64u, 65u, 119u, 120u, 128u}) {
        const std::string text = repeated('x', len);
        Sha256 h;
        h.update(text.substr(0, len / 2));
        h.update(text.substr(len / 2));
        const Digest digest = h.finish();
        CHECK(digest == compute_digest(text));
        if (have_previous) {
            CHECK(digest != previous);
        }
        previous = digest;
        have_previous = true;
    }
}

} // namespace test_sha256

// ==== md5 (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_md5 {


namespace {

using namespace whale;
using namespace whale::md5;

} // namespace

TEST_CASE(md5_rfc1321_vectors) {
    // The RFC 1321 test suite.
    CHECK(md5_hex("") == "d41d8cd98f00b204e9800998ecf8427e");
    CHECK(md5_hex("a") == "0cc175b9c0f1b6a831c399e269772661");
    CHECK(md5_hex("abc") == "900150983cd24fb0d6963f7d28e17f72");
    CHECK(md5_hex("message digest") == "f96b697d7cb7938d525a2f31aaf161d0");
    CHECK(md5_hex("abcdefghijklmnopqrstuvwxyz") == "c3fcd3d76192e4007dfb496cca67e13b");
    CHECK(md5_hex("ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789") ==
          "d174ab98d277d9f5a5611c2c9f419d9f");
    CHECK(md5_hex("12345678901234567890123456789012345678901234567890123456789012345678901234567890") ==
          "57edf4a22be3c955ac49da2e2107b67a");

    const Digest digest = compute_digest("abc");
    CHECK(digest.size() == 16u);
    CHECK(digest[0] == 0x90u);
    CHECK(to_hex(digest).size() == 32u);
}

TEST_CASE(md5_incremental_matches_one_shot) {
    const std::string message = "MD5 incremental update path";
    Md5 hasher;
    for (std::size_t i = 0; i < message.size(); i += 5) {
        hasher.update(std::string_view{message}.substr(i, 5));
    }
    CHECK(hasher.finish() == compute_digest(message));

    const std::string_view short_text = "boundary-test";
    for (std::size_t split = 0; split <= short_text.size(); ++split) {
        Md5 h;
        h.update(short_text.substr(0, split));
        h.update(short_text.substr(split));
        CHECK(h.finish() == compute_digest(short_text));
    }

    // finish() resets for reuse.
    Md5 reused;
    reused.update("abc");
    const Digest first = reused.finish();
    reused.update("abc");
    CHECK(reused.finish() == first);
    CHECK(first == compute_digest("abc"));
}

TEST_CASE(md5_padding_boundaries_consistent) {
    Digest previous;
    bool have_previous = false;
    for (const std::size_t len : {54u, 55u, 56u, 57u, 63u, 64u, 65u, 119u, 120u, 128u}) {
        const std::string text(len, 'q');
        Md5 h;
        h.update(text.substr(0, len / 2));
        h.update(text.substr(len / 2));
        const Digest digest = h.finish();
        CHECK(digest == compute_digest(text));
        if (have_previous) {
            CHECK(digest != previous);
        }
        previous = digest;
        have_previous = true;
    }
}

} // namespace test_md5

// ==== seal (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_seal {


namespace {

using namespace whale;
using namespace whale::seal;

std::vector<u8> bytes_of(std::string_view text) {
    return std::vector<u8>(text.begin(), text.end());
}

} // namespace

TEST_CASE(seal_crc32_known_vectors) {
    CHECK(crc32({}) == 0u);
    CHECK(crc32(bytes_of("123456789")) == 0xCBF43926u);
    CHECK(crc32(bytes_of("a")) == 0xE8B7BE43u);
    CHECK(crc32(bytes_of("The quick brown fox jumps over the lazy dog")) == 0x414FA339u);
}

TEST_CASE(seal_crc32c_known_vectors) {
    CHECK(crc32c({}) == 0u);
    CHECK(crc32c(bytes_of("123456789")) == 0xE3069283u);
    CHECK(crc32c(bytes_of("a")) == 0xC1D04330u);
}

TEST_CASE(seal_adler32_vectors) {
    CHECK(adler32({}) == 1u);
    CHECK(adler32(bytes_of("123456789")) == 0x091E01DEu);
    CHECK(adler32(bytes_of("a")) == ((98u << 16) | 98u));
}

TEST_CASE(seal_fnv1a64_vectors) {
    CHECK(fnv1a64({}) == 14695981039346656037ull);
    CHECK(fnv1a64(bytes_of("a")) == 0xAF63DC4C8601EC8Cull);
    CHECK(fnv1a64(bytes_of("foobar")) == 0x85944171F73967E8ull);
}

TEST_CASE(seal_incremental_updates_match_one_shot) {
    const std::vector<u8> all = bytes_of("The quick brown fox jumps over the lazy dog");
    const std::span<const u8> head(all.data(), 17);
    const std::span<const u8> tail(all.data() + 17, all.size() - 17);
    CHECK(crc32_update(crc32(head), tail) == crc32(all));
    CHECK(crc32c_update(crc32c(head), tail) == crc32c(all));
    // Byte-at-a-time chaining is stable too.
    u32 chained = 0;
    for (const u8 byte : all) {
        chained = crc32_update(chained, std::span<const u8>(&byte, 1));
    }
    CHECK(chained == crc32(all));
    // Updating with nothing is the identity.
    CHECK(crc32_update(crc32(all), {}) == crc32(all));
    CHECK(crc32c_update(crc32c(all), {}) == crc32c(all));
}

TEST_CASE(seal_different_inputs_differ) {
    CHECK(crc32(bytes_of("payload-a")) != crc32(bytes_of("payload-b")));
    CHECK(crc32c(bytes_of("payload-a")) != crc32(bytes_of("payload-b")));
    CHECK(adler32(bytes_of("payload-a")) != adler32(bytes_of("payload-b")));
    CHECK(fnv1a64(bytes_of("payload-a")) != fnv1a64(bytes_of("payload-b")));
    // CRC32 and CRC32C disagree on the same bytes (different polynomials).
    CHECK(crc32(bytes_of("123456789")) != crc32c(bytes_of("123456789")));
}

} // namespace test_seal

// ==== hashcomb (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_hashcomb {


namespace {

using namespace whale;
using namespace whale::hashcomb;

// MurmurHash3 fmix64 of 0 is 0; of the golden-gamma constant it
// avalanches to a fixed value (pinned here against regressions).
static_assert(murmur_finalize32(0) == 0u);
static_assert(murmur_step32(0, 0) == 0xE6546B64u);
static_assert(murmur_finalize64(0x9E3779B97F4A7C15ull) == 0x9CA066F1A4AB2EEAull);

} // namespace

TEST_CASE(hashcomb_murmur_primitives) {
    // Finalizers avalanche: neighboring inputs diverge widely.
    CHECK(murmur_finalize32(0) == 0u);
    CHECK(murmur_finalize32(1) != murmur_finalize32(2));
    CHECK(murmur_finalize64(0) == 0ull);
    CHECK(murmur_finalize64(1) != murmur_finalize64(2));

    // Step is bijective in the element for a fixed hash.
    const u32 stepped_a = murmur_step32(123, 1);
    const u32 stepped_b = murmur_step32(123, 2);
    CHECK(stepped_a != stepped_b);
    CHECK(murmur_step32(123, 1) == stepped_a); // deterministic
}

TEST_CASE(hashcomb_legacy_combine_stable_and_ordered) {
    // Golden values of the legacy Jenkins-style combine at (0,0)
    // and (1,2) — frozen by the compatibility contract.
    CHECK(hash_combine32(0, 0) == 0xBD49D10Du);
    CHECK(hash_combine32(1, 2) == 0x763E8277u);
    // Non-commutative.
    CHECK(hash_combine32(1, 2) != hash_combine32(2, 1));
    CHECK(hash_combine32(0, 1) != hash_combine32(1, 0));
    // Variadic folds equal the manual pairwise fold.
    CHECK(hash_combine32(10u, 20u, 30u) == hash_combine32(10u, hash_combine32(20u, 30u)));
    CHECK(hash_combine32(10u, 20u) == hash_combine32(10u, 20u));
    // Deterministic across calls.
    CHECK(hash_combine32(42, 4242) == hash_combine32(42, 4242));
}

TEST_CASE(hashcomb_fast_combine) {
    CHECK(combine_fast32(0, 0) == murmur_finalize32(murmur_step32(0, 0)));
    CHECK(combine_fast32(1, 2) != combine_fast32(2, 1));
    CHECK(combine_fast32(7u, 8u, 9u) ==
          murmur_finalize32(murmur_step32(murmur_step32(7u, 8u), 9u)));
    CHECK(combine_fast32(5u) == murmur_finalize32(5u) || combine_fast32(5u) == 5u);

    const u64 c1 = hash_combine64(10, 20);
    const u64 c2 = hash_combine64(20, 10);
    CHECK(c1 != c2);
    CHECK(hash_combine64(10, 20) == c1);
    CHECK(hash64_to_32(0x0123456789ABCDEFull) ==
          static_cast<u32>(murmur_finalize64(0x0123456789ABCDEFull)));
}

TEST_CASE(hashcomb_array_and_bytes) {
    const std::array<u32, 3> words{10u, 20u, 30u};
    CHECK(hash_array32(words) ==
          murmur_finalize32(murmur_step32(murmur_step32(murmur_step32(0u, 10u), 20u), 30u)));
    CHECK(hash_array32(words) == hash_array32(words, 0u));
    const std::array<u32, 3> changed{10u, 20u, 31u};
    CHECK(hash_array32(words) != hash_array32(changed));
    CHECK(hash_array32(std::span<const u32>{}) == murmur_finalize32(0u));

    // Byte-wise hashing matches word-wise for full words.
    const std::array<u8, 8> bytes8{10, 0, 0, 0, 20, 0, 0, 0};
    const std::array<u32, 2> words2{10u, 20u};
    CHECK(hash_bytes32(bytes8) == hash_array32(words2));
    // Partial tail word is folded too.
    const std::array<u8, 5> bytes5{1, 2, 3, 4, 5};
    const std::array<u32, 2> tail_words{0x04030201u, 5u};
    CHECK(hash_bytes32(bytes5) == hash_array32(tail_words));
    CHECK(hash_bytes32(std::span<const u8>{}) == murmur_finalize32(0u));
}

TEST_CASE(hashcomb_pointer_hash_spreads) {
    const int values[4] = {0, 1, 2, 3};
    const u32 hashes[4] = {pointer_hash(&values[0]), pointer_hash(&values[1]),
                           pointer_hash(&values[2]), pointer_hash(&values[3])};
    for (int i = 0; i < 4; ++i) {
        for (int j = i + 1; j < 4; ++j) {
            CHECK(hashes[i] != hashes[j]);
        }
    }
    CHECK(pointer_hash(nullptr) == 0u);
}

} // namespace test_hashcomb

// ==== calendar (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_calendar {


namespace {

using namespace whale;
using namespace whale::calendar;

DateTime must_civil(i32 year, u32 month, u32 day, u32 hour = 0, u32 minute = 0, u32 second = 0,
                    u32 millisecond = 0) {
    std::optional<DateTime> value = DateTime::from_civil(year, month, day, hour, minute, second,
                                                         millisecond);
    CHECK(value.has_value());
    return value.value_or(DateTime{});
}

} // namespace

TEST_CASE(calendar_leap_years_and_month_lengths) {
    CHECK(is_leap_year(2000));
    CHECK(is_leap_year(2024));
    CHECK(!is_leap_year(1900));
    CHECK(!is_leap_year(2023));
    CHECK(!is_leap_year(2100));
    CHECK(days_in_month(2024, 2) == 29);
    CHECK(days_in_month(2023, 2) == 28);
    CHECK(days_in_month(2026, 1) == 31);
    CHECK(days_in_month(2026, 4) == 30);
    CHECK(days_in_month(2026, 12) == 31);
    CHECK(days_in_month(2026, 0) == 0);
    CHECK(days_in_month(2026, 13) == 0);
}

TEST_CASE(calendar_civil_round_trip_fields) {
    const struct {
        i32 year;
        u32 month;
        u32 day;
    } dates[] = {{1, 1, 1},     {1970, 1, 1},  {2000, 2, 29}, {1900, 3, 1},
                 {2024, 2, 29}, {2026, 12, 10}, {9999, 12, 31}, {4, 2, 29}};
    for (const auto& date : dates) {
        const DateTime value = must_civil(date.year, date.month, date.day, 13, 14, 15, 123);
        CHECK(value.year() == date.year);
        CHECK(value.month() == date.month);
        CHECK(value.day() == date.day);
        CHECK(value.hour() == 13);
        CHECK(value.minute() == 14);
        CHECK(value.second() == 15);
        CHECK(value.millisecond() == 123);
    }
    // Invalid civil dates refuse.
    CHECK(!DateTime::from_civil(2023, 2, 29).has_value());
    CHECK(!DateTime::from_civil(2026, 13, 1).has_value());
    CHECK(!DateTime::from_civil(2026, 0, 1).has_value());
    CHECK(!DateTime::from_civil(2026, 4, 31).has_value());
    CHECK(!DateTime::from_civil(2026, 1, 0).has_value());
    CHECK(!DateTime::from_civil(0, 1, 1).has_value());
    CHECK(!DateTime::from_civil(10000, 1, 1).has_value());
    CHECK(!DateTime::from_civil(2026, 1, 1, 24).has_value());
    CHECK(!DateTime::from_civil(2026, 1, 1, 0, 60).has_value());
    CHECK(!DateTime::from_civil(2026, 1, 1, 0, 0, 60).has_value());
    CHECK(!DateTime::from_civil(2026, 1, 1, 0, 0, 0, 1000).has_value());
}

TEST_CASE(calendar_weekday_anchors) {
    // Proleptic Gregorian: 0001-01-01 is a Monday (our epoch definition).
    CHECK(must_civil(1, 1, 1).weekday() == Weekday::Monday);
    CHECK(must_civil(1970, 1, 1).weekday() == Weekday::Thursday);
    CHECK(must_civil(2000, 1, 1).weekday() == Weekday::Saturday);
    CHECK(must_civil(2026, 12, 10).weekday() == Weekday::Thursday);
    // Consecutive days advance by one (mod 7), incl. month boundary.
    const DateTime start = must_civil(2024, 2, 27); // a Tuesday
    CHECK(start.weekday() == Weekday::Tuesday);
    CHECK((start + Duration::from_days(1)).weekday() == Weekday::Wednesday);
    CHECK((start + Duration::from_days(2)).weekday() == Weekday::Thursday); // Feb 29
    CHECK((start + Duration::from_days(3)).weekday() == Weekday::Friday);
}

TEST_CASE(calendar_duration_arithmetic) {
    CHECK(Duration::from_days(1).ticks == 864000000000LL);
    CHECK(Duration::from_hours(2).ticks == 72000000000LL);
    CHECK(Duration::from_seconds(1.5).ticks == 15000000LL);
    CHECK(Duration::from_milliseconds(-5).ticks == -50000LL);
    CHECK_NEAR(Duration::from_seconds(1.5).total_seconds(), 1.5, 1e-12);
    CHECK(Duration::from_days(1).total_milliseconds() == 86400000LL);

    // The classic 30-hour span: Jan 1 noon -> Jan 2 18:00.
    const DateTime a = must_civil(2000, 1, 1, 12);
    const DateTime b = must_civil(2000, 1, 2, 18);
    const Duration span = b - a;
    CHECK(span == Duration::from_hours(30));
    CHECK(a + span == b);
    CHECK(b - span == a);

    // Breakdown of 90061 seconds = 1d 1h 1m 1s.
    const Duration::Breakdown parts = Duration::from_seconds(90061.0).breakdown();
    CHECK(!parts.negative);
    CHECK(parts.days == 1 && parts.hours == 1 && parts.minutes == 1 && parts.seconds == 1);
    const Duration::Breakdown neg = (-Duration::from_seconds(3661.0)).breakdown();
    CHECK(neg.negative && neg.hours == 1 && neg.minutes == 1 && neg.seconds == 1);

    // Saturation instead of overflow.
    CHECK(Duration::from_days(std::numeric_limits<i64>::max()).ticks ==
          std::numeric_limits<i64>::max());
    CHECK(Duration::from_seconds(1e30).ticks == std::numeric_limits<i64>::max());
}

TEST_CASE(calendar_date_arithmetic_boundaries) {
    CHECK((must_civil(2024, 1, 31) + Duration::from_days(1)) == must_civil(2024, 2, 1));
    CHECK((must_civil(2024, 2, 28) + Duration::from_days(1)) == must_civil(2024, 2, 29));
    CHECK((must_civil(2023, 2, 28) + Duration::from_days(1)) == must_civil(2023, 3, 1));
    CHECK((must_civil(2024, 3, 1) - Duration::from_days(1)) == must_civil(2024, 2, 29));
    CHECK((must_civil(2026, 12, 31) + Duration::from_days(1)) == must_civil(2027, 1, 1));
    // Ordering.
    CHECK(must_civil(2026, 1, 1) < must_civil(2026, 1, 2));
    CHECK(must_civil(2026, 1, 1, 0, 0, 1) > must_civil(2026, 1, 1));
}

TEST_CASE(calendar_iso_strings) {
    CHECK(must_civil(2026, 12, 10, 13, 14, 15, 123).to_iso_string() == "2026-12-10T13:14:15.123");
    CHECK(must_civil(1, 1, 1).to_iso_string() == "0001-01-01T00:00:00.000");
    CHECK(must_civil(9999, 12, 31, 23, 59, 59, 999).to_iso_string() == "9999-12-31T23:59:59.999");

    CHECK(parse_iso("2026-12-10T13:14:15.123") == must_civil(2026, 12, 10, 13, 14, 15, 123));
    CHECK(parse_iso("2026-12-10") == must_civil(2026, 12, 10));
    CHECK(parse_iso("2026-12-10T13:14:15") == must_civil(2026, 12, 10, 13, 14, 15));
    // Round trip through text.
    const DateTime value = must_civil(2024, 2, 29, 1, 2, 3, 4);
    CHECK(parse_iso(value.to_iso_string()) == value);

    CHECK(!parse_iso("2026-13-10").has_value());
    CHECK(!parse_iso("2026-12-10 13:14:15").has_value()); // space separator rejected
    CHECK(!parse_iso("2026-12-10T13:14:15.12").has_value());
    CHECK(!parse_iso("2026/12/10").has_value());
    CHECK(!parse_iso("").has_value());
    CHECK(!parse_iso("2026-12-10T25:00:00").has_value());
}

} // namespace test_calendar

// ==== musical (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_musical {


namespace {

using namespace whale;
using namespace whale::musical;

} // namespace

TEST_CASE(musical_defaults_and_validity) {
    const MusicalTime def;
    CHECK(def.bar == 0 && def.tick_in_bar == 0);
    CHECK(def.ticks_per_bar == 3840);
    CHECK(def.ticks_per_beat == 960);
    CHECK(def.is_valid());
    CHECK(MusicalTime{2}.is_valid());
    CHECK((!MusicalTime{0, 0, 0, 960}.is_valid()));
    CHECK((!MusicalTime{0, 0, 3840, 0}.is_valid()));
    CHECK((!MusicalTime{0, 0, 3840, -5}.is_valid()));
}

TEST_CASE(musical_fractional_positions) {
    const MusicalTime half_bar{1, 1920};
    CHECK_NEAR(half_bar.fractional_bar(), 1.5, 1e-12);
    CHECK_NEAR(half_bar.fractional_beat_in_bar(), 2.0, 1e-12);
    CHECK_NEAR((MusicalTime{0, 960}.fractional_beat_in_bar()), 1.0, 1e-12);
    CHECK_NEAR((MusicalTime{0, 0, 0, 0}.fractional_bar()), 0.0, 0.0);
    CHECK(half_bar.total_ticks() == 3840 + 1920);
    const f64 diff = MusicalTime{3, 0} - MusicalTime{1, 1920};
    CHECK_NEAR(diff, 1.5, 1e-12);
}

TEST_CASE(musical_normalization_floor_semantics) {
    const MusicalTime overflow = MusicalTime{1, 5000}.normalized();
    CHECK(overflow.bar == 2);
    CHECK(overflow.tick_in_bar == 1160); // 5000 - 3840
    const MusicalTime negative = MusicalTime{1, -100}.normalized();
    CHECK(negative.bar == 0);
    CHECK(negative.tick_in_bar == 3740);
    const MusicalTime exact = MusicalTime{0, 3840}.normalized();
    CHECK(exact.bar == 1 && exact.tick_in_bar == 0);

    const MusicalTime rebuilt = MusicalTime::from_total_ticks(-1);
    CHECK(rebuilt.bar == -1);
    CHECK(rebuilt.tick_in_bar == 3839);
    CHECK(rebuilt.total_ticks() == -1);
    CHECK((MusicalTime::from_total_ticks(3840) == MusicalTime{1, 0}));
}

TEST_CASE(musical_tempo_conversions) {
    // 120 BPM: one beat (quarter) = 0.5s; one 4/4 bar = 2s.
    CHECK_NEAR((MusicalTime{0, 960}.seconds_at_tempo(120.0)), 0.5, 1e-12);
    CHECK_NEAR((MusicalTime{1, 0}.seconds_at_tempo(120.0)), 2.0, 1e-12);
    CHECK_NEAR((MusicalTime{4, 0}.seconds_at_tempo(60.0)), 16.0, 1e-12);
    CHECK_NEAR((MusicalTime{1, 0}.seconds_at_tempo(0.0)), 0.0, 0.0);
    CHECK_NEAR((MusicalTime{1, 0}.seconds_at_tempo(-120.0)), 0.0, 0.0);
    CHECK_NEAR((MusicalTime{1, 0}.seconds_at_tempo(std::numeric_limits<f64>::quiet_NaN())), 0.0, 0.0);

    const MusicalTime from_sec = MusicalTime::from_seconds(2.0, 120.0);
    CHECK(from_sec.bar == 1 && from_sec.tick_in_bar == 0);
    const MusicalTime mid = MusicalTime::from_seconds(0.75, 120.0);
    CHECK(mid.bar == 0 && mid.tick_in_bar == 1440); // 1.5 beats
    // Round trip at an awkward tempo.
    const MusicalTime original{7, 1234};
    const MusicalTime round_trip =
        MusicalTime::from_seconds(original.seconds_at_tempo(97.5), 97.5);
    CHECK(round_trip == original.normalized());
    CHECK(MusicalTime::from_seconds(-1.0, 120.0) == MusicalTime::from_total_ticks(-1920));
}

TEST_CASE(musical_floors_and_next_beat) {
    const MusicalTime t{3, 2000};
    const MusicalTime bar = t.floored_to_bar();
    CHECK(bar.bar == 3 && bar.tick_in_bar == 0);
    const MusicalTime beat = t.floored_to_beat();
    CHECK(beat.bar == 3 && beat.tick_in_bar == 1920);
    CHECK(!t.is_on_beat());
    CHECK((MusicalTime{0, 1920}.is_on_beat()));
    CHECK((MusicalTime{0, 0}.is_on_beat()));
    const MusicalTime next = MusicalTime{0, 1920}.next_beat();
    CHECK(next.bar == 0 && next.tick_in_bar == 2880);
    // Across the bar line: beat 4 of bar 0 is beat 1 of bar 1.
    const MusicalTime wrapped = MusicalTime{0, 3840 - 1}.next_beat();
    CHECK(wrapped.bar == 1 && wrapped.tick_in_bar == 0);
}

TEST_CASE(musical_arithmetic_and_ordering) {
    const MusicalTime base{1, 1000};
    const MusicalTime plus = base + 3000;
    CHECK(plus.bar == 2 && plus.tick_in_bar == 160);
    const MusicalTime minus = base - 2000;
    CHECK(minus.bar == 0 && minus.tick_in_bar == 2840);
    MusicalTime accum{0, 0};
    accum += 960;
    accum -= 480;
    CHECK(accum.bar == 0 && accum.tick_in_bar == 480);

    CHECK((MusicalTime{1, 0} < MusicalTime{1, 1}));
    CHECK((MusicalTime{0, 99999} < MusicalTime{1, 0})); // lexicographic, unnormalized
    CHECK((MusicalTime{2, 0} > MusicalTime{1, 999}));
    CHECK((MusicalTime{1, 5} == MusicalTime{1, 5, 100, 10})); // meter ignored in ==
    CHECK((MusicalTime{1, 5}.to_string() == "1.5"));
}

} // namespace test_musical

// ==== qtime (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_qtime {


namespace {

using namespace whale;
using namespace whale::qtime;
using namespace whale::frametime;

const FrameRate k60{60, 1};
const FrameRate k24{24, 1};
const FrameRate kNtsc{30000, 1001};

} // namespace

TEST_CASE(qtime_defaults_and_seconds) {
    const QualifiedFrameTime def;
    CHECK(def.time.frame.value == 0);
    CHECK(def.rate == k24);
    CHECK(def.is_valid());
    CHECK_NEAR(def.as_seconds(), 0.0, 0.0);

    const QualifiedFrameTime minute{FrameTime{FrameNumber{3600}, 0.0f}, k60};
    CHECK_NEAR(minute.as_seconds(), 60.0, 1e-9);
    const QualifiedFrameTime half{FrameTime{FrameNumber{90}, 0.5f}, k60};
    CHECK_NEAR(half.as_seconds(), 90.5 / 60.0, 1e-12);
    CHECK((!QualifiedFrameTime{FrameTime{}, FrameRate{0, 0}}.is_valid()));
    CHECK_NEAR((QualifiedFrameTime{FrameTime{FrameNumber{10}, 0.0f}, FrameRate{0, 0}}.as_seconds()),
               0.0, 0.0);
}

TEST_CASE(qtime_cross_rate_conversion) {
    const QualifiedFrameTime at60{FrameTime{FrameNumber{120}, 0.0f}, k60};
    const FrameTime at24 = at60.convert_to(k24);
    CHECK(at24.frame.value == 48);
    CHECK_NEAR(at24.subframe, 0.0f, 0.0f);

    const QualifiedFrameTime requalified = at60.converted_to(k24);
    CHECK(requalified.rate == k24);
    CHECK_NEAR(requalified.as_seconds(), 2.0, 1e-12);

    // NTSC: 30000 frames at 30000/1001 is exactly 1001 seconds.
    const QualifiedFrameTime ntsc{FrameTime{FrameNumber{30000}, 0.0f}, kNtsc};
    CHECK_NEAR(ntsc.as_seconds(), 1001.0, 1e-9);
    CHECK(ntsc.convert_to(FrameRate{30, 1}).frame.value == 30030);

    // Invalid destination rate leaves the time unchanged.
    const QualifiedFrameTime invalid{FrameTime{FrameNumber{5}, 0.25f}, FrameRate{0, 0}};
    CHECK(invalid.convert_to(k60) == invalid.time);
}

TEST_CASE(qtime_snap_to_rate) {
    // 61.4 frames @30 on a 60fps grid snaps back to 61.5 @30.
    const QualifiedFrameTime source{FrameTime::from_decimal(61.4), FrameRate{30, 1}};
    const QualifiedFrameTime snapped = source.snapped_to(k60);
    CHECK((snapped.rate == FrameRate{30, 1}));
    CHECK(snapped.time.frame.value == 61);
    CHECK_NEAR(snapped.time.subframe, 0.5f, 1e-6f);

    // Already on the snap grid: unchanged.
    const QualifiedFrameTime aligned{FrameTime{FrameNumber{62}, 0.0f}, FrameRate{30, 1}};
    CHECK(aligned.snapped_to(FrameRate{15, 1}).time == aligned.time);
}

TEST_CASE(qtime_timecode_bridge) {
    const QualifiedFrameTime q{FrameTime{FrameNumber{219661}, 0.0f}, k60};
    const Timecode tc = q.to_timecode(false);
    CHECK(tc.hours == 1 && tc.minutes == 1 && tc.seconds == 1 && tc.frames == 1);
    CHECK(tc.to_string() == "01:01:01:01");

    const QualifiedFrameTime round_trip = QualifiedFrameTime::from_timecode(tc, k60);
    CHECK(round_trip == q);

    // Auto drop-frame kicks in at NTSC rates: frame 1800 -> 00:01:00;02.
    const QualifiedFrameTime ntsc_q{FrameTime{FrameNumber{1800}, 0.0f}, kNtsc};
    const Timecode auto_tc = ntsc_q.to_timecode();
    CHECK(auto_tc.drop_frame);
    CHECK(auto_tc.to_string() == "00:01:00;02");
    const QualifiedFrameTime ntsc_plain{FrameTime{FrameNumber{1800}, 0.0f}, kNtsc};
    CHECK(!ntsc_plain.to_timecode(false).drop_frame);

    // Subframe survives the bridge.
    const QualifiedFrameTime with_sub{FrameTime{FrameNumber{61}, 0.5f}, k60};
    const Timecode sub_tc = with_sub.to_timecode(false);
    CHECK_NEAR(sub_tc.subframe, 0.5f, 0.0f);
    const QualifiedFrameTime back = QualifiedFrameTime::from_timecode(sub_tc, k60);
    CHECK(back == with_sub);
}

TEST_CASE(qtime_equality_is_pairwise) {
    const QualifiedFrameTime a{FrameTime{FrameNumber{10}, 0.5f}, k60};
    const QualifiedFrameTime same{a.time, k60};
    const QualifiedFrameTime other_rate{a.time, k24};
    CHECK(a == same);
    CHECK(a != other_rate); // same instant count, different rate
    CHECK(a.as_seconds() != other_rate.as_seconds());
}

} // namespace test_qtime

// ==== framevalue (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_framevalue {


namespace {

using namespace whale;
using namespace whale::framevalue;

} // namespace

TEST_CASE(framevalue_stale_after_frame_advances) {
    FrameValue<int> cache;
    CHECK(!cache.has_value());
    CHECK(!cache.is_current(0));
    CHECK(cache.get_if_current(0) == nullptr);

    cache.set(42, 7);
    CHECK(cache.has_value());
    CHECK(cache.frame_set() == 7u);
    CHECK(cache.is_current(7));
    CHECK(!cache.is_current(8));
    CHECK(cache.was_set_this_frame(7));
    const int* hit = cache.get_if_current(7);
    REQUIRE(hit != nullptr);
    CHECK(*hit == 42);
    CHECK(cache.get_if_current(8) == nullptr);

    // Copies preserve the stamp.
    FrameValue<int> copy = cache;
    CHECK(copy.is_current(7));
    CHECK(copy.get_if_current(7) != nullptr);
}

TEST_CASE(framevalue_get_or_compute_runs_once_per_frame) {
    FrameValue<std::string> cache;
    int computations = 0;
    const auto factory = [&computations] {
        ++computations;
        return std::string{"value"};
    };
    const std::string& first = cache.get_or_compute(3, factory);
    CHECK(first == "value");
    CHECK(computations == 1);
    const std::string& again = cache.get_or_compute(3, factory);
    CHECK(&again == &first);
    CHECK(computations == 1); // same frame: no recompute

    const std::string& next_frame = cache.get_or_compute(4, factory);
    CHECK(next_frame == "value");
    CHECK(computations == 2); // frame advanced: recomputed

    cache.reset();
    CHECK(!cache.has_value());
    CHECK(!cache.is_current(4));
    (void)cache.get_or_compute(4, factory);
    CHECK(computations == 3);
}

TEST_CASE(framevalue_constructed_with_value) {
    const FrameValue<int> ready{9, 12};
    CHECK(ready.is_current(12));
    CHECK(ready.get_if_current(12) != nullptr);
    CHECK(*ready.get_if_current(12) == 9);
    CHECK(!ready.is_current(13));
}

} // namespace test_framevalue

// ==== frametime (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_frametime {


namespace {

using namespace whale;
using namespace whale::frametime;

const FrameRate k60{60, 1};
const FrameRate kNtsc{30000, 1001};

bool near_time(const FrameTime& actual, i32 frame, f64 subframe, f64 epsilon) {
    return actual.frame.value == frame && std::abs(actual.as_decimal() - (frame + subframe)) <= epsilon;
}

} // namespace

TEST_CASE(framenumber_arithmetic_saturates) {
    CHECK((FrameNumber{5} + FrameNumber{3}).value == 8);
    CHECK((FrameNumber{5} - FrameNumber{8}).value == -3);
    CHECK((-FrameNumber{5}).value == -5);
    CHECK(FrameNumber{2147483647} + FrameNumber{1} == FrameNumber{2147483647});
    CHECK(FrameNumber{-2147483647 - 1} - FrameNumber{1} == FrameNumber{-2147483647 - 1});
    CHECK(FrameNumber{2} < FrameNumber{3});
    CHECK(FrameNumber{3} >= FrameNumber{3});
}

TEST_CASE(frametime_basics_and_rounding) {
    const FrameTime t{FrameNumber{10}, 0.25f};
    CHECK_NEAR(t.as_decimal(), 10.25, 1e-12);
    CHECK(t.floor_to_frame().value == 10);
    CHECK(t.ceil_to_frame().value == 11);
    CHECK(t.round_to_frame().value == 10);
    CHECK((FrameTime{FrameNumber{10}, 0.5f}.round_to_frame().value == 11));
    CHECK((FrameTime{FrameNumber{10}, 0.5f}.ceil_to_frame().value == 11));
    CHECK((FrameTime{FrameNumber{10}, 0.0f}.ceil_to_frame().value == 10));

    // Negative frames keep a positive subframe.
    const FrameTime neg = FrameTime::from_decimal(-9.75);
    CHECK(neg.frame.value == -10);
    CHECK_NEAR(neg.subframe, 0.25f, 1e-6f);
    CHECK_NEAR(neg.as_decimal(), -9.75, 1e-9);

    // Constructor clamps subframe into [0, 1).
    CHECK((FrameTime{FrameNumber{0}, 5.0f}.subframe < 1.0f));
    CHECK((FrameTime{FrameNumber{0}, -2.0f}.subframe == 0.0f));
}

TEST_CASE(frametime_arithmetic) {
    const FrameTime a{FrameNumber{10}, 0.75f};
    const FrameTime b{FrameNumber{2}, 0.5f};
    CHECK(near_time(a + b, 13, 0.25, 1e-6));  // subframes carry
    CHECK(near_time(a - b, 8, 0.25, 1e-6));   // borrow keeps subframe >= 0
    CHECK(near_time(-a, -11, 0.25, 1e-6));
    CHECK_NEAR((a % FrameTime{FrameNumber{3}, 0.0f}).as_decimal(), 1.75, 1e-9);
    CHECK(near_time(a * 2.0, 21, 0.5, 1e-9));
    CHECK(near_time(a / 2.0, 5, 0.375, 1e-9));
    CHECK(a > b);
    CHECK(a != b);
    CHECK((FrameTime{FrameNumber{10}, 0.75f} == a));
}

TEST_CASE(framerate_conversions) {
    CHECK(k60.is_valid());
    CHECK((!FrameRate{60, 0}.is_valid()));
    CHECK((!FrameRate{0, 1}.is_valid()));
    CHECK_NEAR(k60.as_decimal(), 60.0, 0.0);
    CHECK_NEAR(k60.as_interval(), 1.0 / 60.0, 1e-15);
    CHECK_NEAR(kNtsc.as_decimal(), 30000.0 / 1001.0, 1e-12);
    CHECK_NEAR(kNtsc.as_seconds(FrameTime{FrameNumber{30000}, 0.0f}), 1001.0, 1e-9);
    CHECK_NEAR(k60.as_seconds(FrameTime{FrameNumber{90}, 0.0f}), 1.5, 0.0);

    const FrameTime at = k60.as_frame_time(1.5);
    CHECK(at.frame.value == 90);
    CHECK_NEAR(at.subframe, 0.0f, 0.0f);
    const FrameTime frac = k60.as_frame_time(1.51);
    CHECK(frac.frame.value == 90);
    CHECK_NEAR(frac.subframe, 0.6f, 1e-5f);
    CHECK(k60.as_frame_number(1.59).value == 95);
    CHECK(k60.as_frame_number(-0.01).value == -1); // floor, not trunc

    // Invalid rates convert to zero instead of dividing by zero.
    CHECK_NEAR((FrameRate{0, 0}.as_seconds(FrameTime{FrameNumber{10}, 0.0f})), 0.0, 0.0);
    CHECK((FrameRate{60, 0}.as_frame_time(3.0) == FrameTime{}));
}

TEST_CASE(framerate_transform_snap_reduced_parse) {
    const FrameTime source{FrameNumber{60}, 0.5f};
    const FrameTime converted = transform_time(source, FrameRate{30, 1}, k60);
    CHECK(near_time(converted, 121, 0.0, 1e-9));

    // Snap 61.4 @30fps onto the 60fps grid, back @30fps: 61.5.
    const FrameTime snapped = snap_time(FrameTime::from_decimal(61.4), FrameRate{30, 1}, k60);
    CHECK(near_time(snapped, 61, 0.5, 1e-9));

    CHECK((FrameRate{120, 2}.reduced() == FrameRate{60, 1}));
    CHECK((FrameRate{30000, 1000}.reduced() == FrameRate{30, 1}));
    CHECK(k60.is_multiple_of(FrameRate{30, 1}));
    CHECK((!FrameRate{30, 1}.is_multiple_of(k60)));
    CHECK((FrameRate{30, 1}.is_factor_of(k60)));
    CHECK_NEAR(k60.max_seconds(), 2147483647.0 / 60.0, 1e-6);

    const auto ratio = FrameRate::parse("30000/1001");
    REQUIRE(ratio.has_value());
    CHECK(*ratio == kNtsc);
    const auto decimal = FrameRate::parse("29.97");
    REQUIRE(decimal.has_value());
    CHECK((*decimal == FrameRate{2997, 100}));
    const auto plain = FrameRate::parse("60");
    REQUIRE(plain.has_value());
    CHECK((*plain == FrameRate{60, 1}));
    CHECK(!FrameRate::parse("abc").has_value());
    CHECK(!FrameRate::parse("60/0").has_value());
    CHECK(!FrameRate::parse("").has_value());
    CHECK(kNtsc.to_string() == "30000/1001");
    // Rate arithmetic saturates rather than overflowing i32.
    CHECK((FrameRate{2147483647, 1} * FrameRate{2, 1}).numerator == 2147483647);
    CHECK((FrameRate{60, 1} / FrameRate{0, 1}).denominator == 0);
}

TEST_CASE(timecode_non_drop_round_trips) {
    const Timecode tc = Timecode::from_frame_number(FrameNumber{219661}, k60, false);
    CHECK(tc.hours == 1 && tc.minutes == 1 && tc.seconds == 1 && tc.frames == 1);
    CHECK(!tc.drop_frame);
    CHECK(tc.to_frame_number(k60).value == 219661);
    CHECK(tc.to_string() == "01:01:01:01");
    CHECK(tc.is_valid());

    const Timecode day = Timecode::from_frame_number(FrameNumber{60 * 60 * 24 * 60}, k60, false);
    CHECK(day.hours == 24 && day.minutes == 0 && day.seconds == 0 && day.frames == 0);

    // Negative frame numbers produce consistently negative fields.
    const Timecode neg = Timecode::from_frame_number(FrameNumber{-219661}, k60, false);
    CHECK(neg.hours == -1 && neg.minutes == -1 && neg.seconds == -1 && neg.frames == -1);
    CHECK(neg.to_frame_number(k60).value == -219661);
    CHECK(neg.to_string() == "-01:01:01:01");

    // Subframe rides along from FrameTime.
    const Timecode with_sub =
        Timecode::from_frame_time(FrameTime{FrameNumber{61}, 0.5f}, k60, false);
    CHECK(with_sub.seconds == 1 && with_sub.frames == 1);
    CHECK_NEAR(with_sub.subframe, 0.5f, 0.0f);
}

TEST_CASE(timecode_drop_frame_ntsc) {
    CHECK(Timecode::is_drop_supported(kNtsc));
    CHECK(Timecode::is_drop_supported(FrameRate{60000, 1001}));
    CHECK(!Timecode::is_drop_supported(k60));

    // First dropped minute: true frame 1800 displays as 00:01:00;02
    // (labels ;00 and ;01 of minute 1 do not exist).
    const Timecode minute = Timecode::from_frame_number(FrameNumber{1800}, kNtsc, true);
    CHECK(minute.minutes == 1 && minute.seconds == 0 && minute.frames == 2);
    CHECK(minute.drop_frame);
    CHECK(minute.to_frame_number(kNtsc).value == 1800);
    CHECK(minute.to_string() == "00:01:00;02");

    // Ten true minutes land exactly on 00:10:00;00 (no drop at :10).
    const Timecode ten = Timecode::from_frame_number(FrameNumber{17982}, kNtsc, true);
    CHECK(ten.minutes == 10 && ten.seconds == 0 && ten.frames == 0);
    CHECK(ten.to_frame_number(kNtsc).value == 17982);

    // One true hour displays as 01:00:00;00.
    const Timecode hour = Timecode::from_frame_number(FrameNumber{107892}, kNtsc, true);
    CHECK(hour.hours == 1 && hour.minutes == 0 && hour.seconds == 0 && hour.frames == 0);
    CHECK(hour.to_frame_number(kNtsc).value == 107892);

    // Drop at a non-NTSC rate falls back to non-drop display.
    const Timecode plain = Timecode::from_frame_number(FrameNumber{3661}, k60, true);
    CHECK(!plain.drop_frame);
    CHECK(plain.to_frame_number(k60).value == 3661);
}

TEST_CASE(timecode_parse_and_seconds) {
    const auto parsed = Timecode::parse("01:02:03:04");
    REQUIRE(parsed.has_value());
    CHECK(parsed->hours == 1 && parsed->minutes == 2 && parsed->seconds == 3 && parsed->frames == 4);
    CHECK(!parsed->drop_frame);
    CHECK(parsed->to_string() == "01:02:03:04");

    const auto drop = Timecode::parse("00:01:00;02");
    REQUIRE(drop.has_value());
    CHECK(drop->drop_frame);
    CHECK(drop->to_frame_number(kNtsc).value == 1800);

    const auto dotted = Timecode::parse("00.01.00.02");
    REQUIRE(dotted.has_value());
    CHECK(dotted->drop_frame);

    const auto sub = Timecode::parse("00:00:01:00.5");
    REQUIRE(sub.has_value());
    CHECK_NEAR(sub->subframe, 0.5f, 1e-6f);

    const auto neg = Timecode::parse("-01:00:00:00");
    REQUIRE(neg.has_value());
    CHECK(neg->hours == -1);

    CHECK(!Timecode::parse("01:02:03").has_value());
    CHECK(!Timecode::parse("ab:cd:ef:gh").has_value());
    CHECK(!Timecode::parse("").has_value());
    CHECK(!Timecode::parse("01:02:03:04:05").has_value());

    // Seconds ctor rounds to the nearest frame; rollover wraps 24h.
    const Timecode by_seconds = Timecode::from_seconds(61.0, k60, false, false);
    CHECK(by_seconds.minutes == 1 && by_seconds.seconds == 1);
    const Timecode wrapped = Timecode::from_seconds(90061.0, k60, false, true);
    CHECK(wrapped.hours == 1 && wrapped.minutes == 1 && wrapped.seconds == 1);
    const Timecode unwrapped = Timecode::from_seconds(90061.0, k60, false, false);
    CHECK(unwrapped.hours == 25);
}

} // namespace test_frametime

// ==== permnames (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_permnames {


namespace {

using namespace whale;
using namespace whale::permnames;

bool names_eq(const std::vector<std::string>& actual, std::initializer_list<const char*> expected) {
    if (actual.size() != expected.size()) {
        return false;
    }
    std::size_t i = 0;
    for (const char* want : expected) {
        if (actual[i++] != want) {
            return false;
        }
    }
    return true;
}

} // namespace

TEST_CASE(permnames_empty_passes_everything) {
    const PermissionList list;
    CHECK(list.passes_filter("anything"));
    CHECK(list.passes_filter(""));
    CHECK(!list.has_filtering());
    CHECK(!list.is_deny_all());
    CHECK(list.owner_names().empty());
}

TEST_CASE(permnames_deny_list) {
    PermissionList list;
    CHECK(list.add_deny("pluginA", "Secret"));
    CHECK(!list.add_deny("pluginA", "Secret")); // duplicate: no change
    CHECK(list.add_deny("pluginB", "Secret"));  // new owner: change
    CHECK(list.add_deny("pluginA", "Other"));
    CHECK(!list.passes_filter("Secret"));
    CHECK(!list.passes_filter("Other"));
    CHECK(list.passes_filter("Public"));
    CHECK(list.has_filtering());

    CHECK(!list.remove_deny("pluginA", "Missing"));
    CHECK(list.remove_deny("pluginA", "Secret"));
    CHECK(!list.passes_filter("Secret")); // pluginB still denies it
    CHECK(list.remove_deny("pluginB", "Secret"));
    CHECK(list.passes_filter("Secret"));
}

TEST_CASE(permnames_allow_list_and_deny_all) {
    PermissionList list;
    CHECK(list.add_allow("pluginA", "Public"));
    CHECK(list.passes_filter("Public"));
    CHECK(!list.passes_filter("Secret")); // allowlist active: unlisted fails

    CHECK(list.add_deny_all("pluginB"));
    CHECK(list.is_deny_all());
    CHECK(!list.passes_filter("Public")); // deny-all wins over allow

    PermissionList other;
    CHECK(other.add_deny_all("ownerX"));
    CHECK(other.passes_filter("anything") == false);
}

TEST_CASE(permnames_unregister_owner) {
    PermissionList list;
    list.add_deny("pluginA", "Secret");
    list.add_deny("pluginB", "Secret");
    list.add_allow("pluginA", "Public");
    list.add_deny_all("pluginA");

    CHECK(!list.unregister_owner("nobody"));
    CHECK(list.unregister_owner("pluginA"));
    CHECK(list.passes_filter("Secret") == false); // pluginB still denies
    CHECK(!list.is_deny_all());
    CHECK(list.unregister_owner("pluginB"));
    CHECK(list.passes_filter("Secret"));
    // Allow list emptied with its last owner: everything passes again.
    CHECK(list.passes_filter("AnythingElse"));
    CHECK(!list.has_filtering());
    CHECK(list.owner_names().empty());

    PermissionList multi;
    multi.add_deny("o1", "X");
    multi.add_deny("o2", "Y");
    multi.add_deny("o3", "Z");
    const std::vector<std::string> owners{"o1", "o3", "ghost"};
    CHECK(multi.unregister_owners(owners));
    CHECK(!multi.passes_filter("Y"));
    CHECK(multi.passes_filter("X"));
    CHECK(names_eq(multi.owner_names(), {"o2"}));
}

TEST_CASE(permnames_append_merges) {
    PermissionList base;
    base.add_deny("a", "Secret");
    PermissionList extra;
    extra.add_deny("b", "Secret");
    extra.add_allow("c", "Public");
    extra.add_deny_all("d");

    CHECK(base.append(extra));
    CHECK(!base.append(extra)); // second append changes nothing
    CHECK(!base.passes_filter("Secret"));
    CHECK(base.is_deny_all());
    CHECK(names_eq(base.owner_names(), {"a", "b", "c", "d"}));

    // Owners accumulate per item without duplicates.
    const auto& deny = base.deny_list();
    REQUIRE(deny.contains("Secret"));
    CHECK(deny.at("Secret").size() == 2u);
    CHECK(base.deny_all_owners().size() == 1u);
}

} // namespace test_permnames

// ==== netguid (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_netguid {


namespace {

using namespace whale;
using namespace whale::netguid;

std::vector<u8> packed_bytes(u64 value) {
    u8 buffer[10] = {};
    const std::size_t written = encode_packed_u64(value, buffer);
    return std::vector<u8>{buffer, buffer + written};
}

} // namespace

TEST_CASE(netguid_id_semantics) {
    const NetGuid invalid;
    CHECK(!invalid.is_valid());
    CHECK(!invalid.is_static());
    CHECK(!invalid.is_dynamic());
    CHECK(!invalid.is_default());

    CHECK(NetGuid::get_default().object_id == 1u);
    CHECK(NetGuid::get_default().is_default());
    CHECK(NetGuid::get_default().is_static());
    CHECK(NetGuid::get_default().is_valid());

    const NetGuid dynamic = NetGuid::create_from_index(5, false);
    CHECK(dynamic.object_id == 10u);
    CHECK(dynamic.index() == 5u);
    CHECK(dynamic.is_dynamic());
    CHECK(!dynamic.is_static());

    const NetGuid statik = NetGuid::create_from_index(5, true);
    CHECK(statik.object_id == 11u);
    CHECK(statik.index() == 5u);
    CHECK(statik.is_static());
    CHECK(statik.to_string() == "11");

    // Oversized indices saturate instead of wrapping.
    const NetGuid huge = NetGuid::create_from_index(std::numeric_limits<u64>::max(), true);
    CHECK(huge.object_id == std::numeric_limits<u64>::max());
    CHECK(huge.index() == (std::numeric_limits<u64>::max() >> 1u));

    NetGuid mutable_guid = dynamic;
    mutable_guid.reset();
    CHECK(!mutable_guid.is_valid());
    CHECK(NetGuid{3} < NetGuid{10});
}

TEST_CASE(netguid_packed_encoding_vectors) {
    CHECK(packed_bytes(0) == std::vector<u8>{0x00});
    CHECK(packed_bytes(1) == std::vector<u8>{0x02});
    CHECK(packed_bytes(127) == std::vector<u8>{0xFE});
    CHECK(packed_bytes(128) == (std::vector<u8>{0x01, 0x02}));
    CHECK(packed_bytes(300) == (std::vector<u8>{0x59, 0x04}));
    // UINT64_MAX: nine 0xFF bytes then 0x02.
    const std::vector<u8> max_bytes = packed_bytes(std::numeric_limits<u64>::max());
    REQUIRE(max_bytes.size() == 10u);
    CHECK(max_bytes[0] == 0xFFu);
    CHECK(max_bytes[8] == 0xFFu);
    CHECK(max_bytes[9] == 0x02u);
}

TEST_CASE(netguid_packed_round_trips) {
    const u64 values[] = {0,      1,     2,     63,    64,     127,   128,   255,   300,
                          16383,  16384, 1u << 21, 1ull << 35, 1ull << 56,
                          std::numeric_limits<u64>::max() - 1,
                          std::numeric_limits<u64>::max()};
    for (const u64 value : values) {
        const std::vector<u8> bytes = packed_bytes(value);
        std::span<const u8> rest{bytes};
        const auto decoded = decode_packed_u64(rest);
        REQUIRE(decoded.has_value());
        CHECK(*decoded == value);
        CHECK(rest.empty());
    }
    // Consecutive values decode back-to-back from one buffer.
    std::vector<u8> stream;
    for (const u64 value : {5ull, 500ull, 70000ull}) {
        const std::vector<u8> part = packed_bytes(value);
        stream.insert(stream.end(), part.begin(), part.end());
    }
    std::span<const u8> rest{stream};
    CHECK(decode_packed_u64(rest) == std::optional<u64>{5});
    CHECK(decode_packed_u64(rest) == std::optional<u64>{500});
    CHECK(decode_packed_u64(rest) == std::optional<u64>{70000});
    CHECK(rest.empty());
    CHECK(!decode_packed_u64(rest).has_value());
}

TEST_CASE(netguid_packed_rejects_malformed) {
    // Continuation promised but input ends.
    const std::array<u8, 1> truncated{0x01};
    std::span<const u8> rest{truncated};
    CHECK(!decode_packed_u64(rest).has_value());
    // Eleven continuation bytes.
    const std::array<u8, 11> too_long{0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x02};
    std::span<const u8> rest2{too_long};
    CHECK(!decode_packed_u64(rest2).has_value());
    // Tenth byte carrying payload bits beyond bit 63.
    const std::array<u8, 10> overflow{0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x04};
    std::span<const u8> rest3{overflow};
    CHECK(!decode_packed_u64(rest3).has_value());
    // Empty input.
    std::span<const u8> empty;
    CHECK(!decode_packed_u64(empty).has_value());
}

TEST_CASE(netguid_serialize_deserialize) {
    const NetGuid guid = NetGuid::create_from_index(12345, false);
    std::array<u8, 16> buffer{};
    const auto written = guid.serialize_packed(buffer);
    REQUIRE(written.has_value());
    std::span<const u8> rest{buffer.data(), *written};
    const auto back = NetGuid::deserialize_packed(rest);
    REQUIRE(back.has_value());
    CHECK(*back == guid);
    CHECK(rest.empty());

    // Too-small destination fails without writing past the span.
    std::array<u8, 1> tiny{};
    CHECK(NetGuid::create_from_index(1000, true).serialize_packed(tiny) == std::nullopt);
}

} // namespace test_netguid

// ==== steady (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_steady {


namespace {

using namespace whale;
using namespace whale::steady;

} // namespace

TEST_CASE(steady_debounce_fires_once_after_quiet) {
    Debouncer debouncer(0.5);
    CHECK(!debouncer.pending());
    CHECK(!debouncer.poll(10.0));

    debouncer.trigger(1.0);
    CHECK(debouncer.pending());
    CHECK(!debouncer.poll(1.2));
    CHECK(!debouncer.poll(1.49));
    CHECK(debouncer.poll(1.5));
    CHECK(!debouncer.pending());
    CHECK(!debouncer.poll(3.0)); // exactly once
}

TEST_CASE(steady_debounce_retrigger_postpones) {
    Debouncer debouncer(0.5);
    debouncer.trigger(0.0);
    debouncer.trigger(0.4);
    debouncer.trigger(0.8);
    CHECK(!debouncer.poll(1.2));
    CHECK_NEAR(debouncer.remaining(1.2), 0.1, 1e-12);
    CHECK(debouncer.poll(1.3));
    CHECK_NEAR(debouncer.remaining(1.3), 0.0, 0.0);
}

TEST_CASE(steady_debounce_cancel_and_zero_quiet) {
    Debouncer debouncer(1.0);
    debouncer.trigger(2.0);
    debouncer.cancel();
    CHECK(!debouncer.pending());
    CHECK(!debouncer.poll(100.0));

    Debouncer instant(0.0);
    instant.trigger(5.0);
    CHECK(instant.poll(5.0)); // zero quiet fires immediately at same time

    // Rewound clock never fires early: stamp holds at the later time.
    Debouncer rewound(0.5);
    rewound.trigger(10.0);
    rewound.trigger(1.0);
    CHECK(!rewound.poll(10.4));
    CHECK(rewound.poll(10.5));
}

TEST_CASE(steady_throttle_leading_edge_spacing) {
    Throttle throttle(1.0);
    CHECK(throttle.try_acquire(0.0));
    CHECK(!throttle.try_acquire(0.25));
    CHECK(!throttle.try_acquire(0.99));
    CHECK(throttle.try_acquire(1.0));
    CHECK(!throttle.try_acquire(1.5));
    CHECK(throttle.try_acquire(2.0));
    CHECK_NEAR(throttle.time_until_available(2.5), 0.5, 1e-12);
    CHECK_NEAR(throttle.time_until_available(3.0), 0.0, 0.0);
    CHECK_NEAR(throttle.time_until_available(9.0), 0.0, 0.0);
}

TEST_CASE(steady_throttle_reset_and_zero_interval) {
    Throttle throttle(5.0);
    CHECK(throttle.try_acquire(0.0));
    throttle.reset();
    CHECK(throttle.try_acquire(0.1)); // reset re-arms immediately
    CHECK_NEAR(throttle.time_until_available(0.1), 5.0, 1e-12);

    Throttle free(0.0);
    CHECK(free.try_acquire(1.0));
    CHECK(free.try_acquire(1.0)); // zero interval never blocks
    CHECK(free.try_acquire(1.0));

    // Rewound clock reads as a full interval away.
    Throttle rewound(2.0);
    CHECK(rewound.try_acquire(10.0));
    CHECK_NEAR(rewound.time_until_available(1.0), 2.0, 1e-12);
    CHECK(!rewound.try_acquire(1.0));

    // Non-finite times sanitize to 0 instead of poisoning state.
    Throttle guarded(1.0);
    CHECK(guarded.try_acquire(std::numeric_limits<f64>::quiet_NaN()));
    CHECK(std::isfinite(guarded.time_until_available(std::numeric_limits<f64>::infinity())));
}

} // namespace test_steady

// ==== alignedalloc (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_alignedalloc {


namespace {

using namespace whale;
using namespace whale::alignedalloc;

bool aligned_to(const void* ptr, std::size_t alignment) {
    return reinterpret_cast<std::uintptr_t>(ptr) % alignment == 0;
}

} // namespace

TEST_CASE(alignedalloc_basic_alignment) {
    void* a = aligned_malloc(100, 64);
    REQUIRE(a != nullptr);
    CHECK(aligned_to(a, 64));
    std::memset(a, 0xAB, 100);
    aligned_free(a);

    void* b = aligned_malloc(1000, 4096);
    REQUIRE(b != nullptr);
    CHECK(aligned_to(b, 4096));
    aligned_free(b);

    // Default alignment and non-power-of-two rounding up.
    void* c = aligned_malloc(33);
    REQUIRE(c != nullptr);
    CHECK(aligned_to(c, 16));
    aligned_free(c);
    void* d = aligned_malloc(10, 24); // rounds to 32
    REQUIRE(d != nullptr);
    CHECK(aligned_to(d, 32));
    aligned_free(d);

    aligned_free(nullptr); // no-op

    void* zero = aligned_malloc_zeroed(64, 32);
    REQUIRE(zero != nullptr);
    CHECK(aligned_to(zero, 32));
    bool all_zero = true;
    for (int i = 0; i < 64; ++i) {
        all_zero = all_zero && static_cast<u8*>(zero)[i] == 0;
    }
    CHECK(all_zero);
    aligned_free(zero);
}

TEST_CASE(alignedalloc_quantize_and_zero_size) {
    CHECK(quantize_size(100, 16) == 112u);
    CHECK(quantize_size(96, 16) == 96u);
    CHECK(quantize_size(0, 64) == 0u);
    CHECK(quantize_size(10, 0) == 16u);

    void* z1 = aligned_malloc(0);
    void* z2 = aligned_malloc(0);
    CHECK(z1 != nullptr);
    CHECK(z2 != nullptr);
    CHECK(z1 != z2);
    aligned_free(z1);
    aligned_free(z2);

    // Absurd requests fail cleanly instead of overflowing.
    CHECK(aligned_malloc(std::numeric_limits<std::size_t>::max()) == nullptr);
    CHECK(aligned_malloc(16, std::size_t{1} << 40) == nullptr);
}

TEST_CASE(alignedalloc_realloc_preserves_and_grows) {
    unsigned char* data = static_cast<unsigned char*>(aligned_malloc(16, 32));
    REQUIRE(data != nullptr);
    for (int i = 0; i < 16; ++i) {
        data[i] = static_cast<unsigned char>(i);
    }
    unsigned char* grown =
        static_cast<unsigned char*>(aligned_realloc(data, 4096));
    REQUIRE(grown != nullptr);
    CHECK(aligned_to(grown, 32)); // alignment kept when omitted
    bool preserved = true;
    for (int i = 0; i < 16; ++i) {
        preserved = preserved && grown[i] == i;
    }
    CHECK(preserved);

    unsigned char* shrunk =
        static_cast<unsigned char*>(aligned_realloc(grown, 8, 64));
    REQUIRE(shrunk != nullptr);
    CHECK(aligned_to(shrunk, 64));
    CHECK(shrunk[3] == 3);
    aligned_free(shrunk);

    // Realloc of nullptr behaves like malloc.
    void* fresh = aligned_realloc(nullptr, 24, 16);
    REQUIRE(fresh != nullptr);
    aligned_free(fresh);

    // Failed realloc (huge size) leaves the original block valid.
    void* keep = aligned_malloc(32);
    REQUIRE(keep != nullptr);
    CHECK(aligned_realloc(keep, std::numeric_limits<std::size_t>::max()) == nullptr);
    std::memset(keep, 0xCD, 32); // still usable
    aligned_free(keep);
}

} // namespace test_alignedalloc

// ==== alignedelem (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_alignedelem {


namespace {

using namespace whale;
using namespace whale::alignedelem;

struct Widget {
    int value = 0;
    Widget() = default;
    explicit Widget(int v) : value(v) {}
    int doubled() const { return value * 2; }
};

struct FinalWidget final {
    int value = 0;
};

} // namespace

TEST_CASE(alignedelem_scalar_alignment_and_access) {
    static_assert(alignof(AlignedElement<float, 64>) == 64);
    static_assert(alignof(AlignedElement<int, 16>) == 16);

    std::array<AlignedElement<float, 64>, 4> elements{};
    for (auto& element : elements) {
        CHECK(reinterpret_cast<std::uintptr_t>(&element) % 64 == 0);
    }
    elements[1] = 2.5f;
    CHECK(elements[1].get() == 2.5f);
    const AlignedElement<float, 64>& const_ref = elements[1];
    const float& as_float = const_ref;
    CHECK(as_float == 2.5f);

    std::vector<AlignedElement<double, 32>> vec(3);
    for (const auto& element : vec) {
        CHECK(reinterpret_cast<std::uintptr_t>(&element) % 32 == 0);
    }
    vec[0] = 1.25;
    CHECK(vec[0].get() == 1.25);
}

TEST_CASE(alignedelem_class_inheritance_form) {
    // Non-final class types inherit: the element IS-A Widget.
    AlignedElement<Widget, 32> element{Widget{21}};
    CHECK(reinterpret_cast<std::uintptr_t>(&element) % 32 == 0);
    CHECK(element.doubled() == 42);
    Widget& as_widget = element;
    CHECK(as_widget.value == 21);

    element = Widget{5};
    CHECK(element.value == 5);
    const Widget replacement{9};
    element = replacement;
    CHECK(element.value == 9);
}

TEST_CASE(alignedelem_final_class_uses_composition) {
    AlignedElement<FinalWidget, 16> element;
    element.value.value = 7;
    CHECK(element.get().value == 7);
    element = FinalWidget{11};
    CHECK(element.value.value == 11);
    const FinalWidget& read = element;
    CHECK(read.value == 11);
}

} // namespace test_alignedelem

// ==== memstack (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_memstack {


namespace {

using namespace whale;
using namespace whale::memstack;

struct Widget {
    int value = 0;
    explicit Widget(int v) : value(v) {}
    ~Widget() { ++destroyed_count; }
    static int destroyed_count;
};
int Widget::destroyed_count = 0;

bool aligned_to(const void* ptr, std::size_t alignment) {
    return reinterpret_cast<std::uintptr_t>(ptr) % alignment == 0;
}

} // namespace

TEST_CASE(memstack_basic_allocation_and_alignment) {
    whale::memstack::Arena arena;
    CHECK(arena.empty());
    CHECK(arena.byte_count() == 0u);

    char* first = arena.allocate<char>(1);
    REQUIRE(first != nullptr);
    int* one = arena.allocate<int>(1);
    REQUIRE(one != nullptr);
    CHECK(aligned_to(one, alignof(int)));
    CHECK(reinterpret_cast<char*>(one) > first);

    double* wide = arena.allocate<double>(4);
    REQUIRE(wide != nullptr);
    CHECK(aligned_to(wide, 16)); // >=16 requests get 16 alignment
    CHECK(arena.contains_pointer(wide));
    CHECK(!arena.contains_pointer(nullptr));
    int stack_value = 0;
    CHECK(!arena.contains_pointer(&stack_value));
    CHECK(arena.byte_count() >= 1u + sizeof(int) + 4 * sizeof(double));
    CHECK(!arena.empty());
}

TEST_CASE(memstack_zeroed_and_emplace) {
    whale::memstack::Arena arena;
    u8* bytes = static_cast<u8*>(arena.push_bytes_zeroed(64));
    REQUIRE(bytes != nullptr);
    bool all_zero = true;
    for (int i = 0; i < 64; ++i) {
        all_zero = all_zero && bytes[i] == 0;
    }
    CHECK(all_zero);

    int* zeros = arena.allocate_zeroed<int>(8);
    REQUIRE(zeros != nullptr);
    CHECK(zeros[7] == 0);

    Widget::destroyed_count = 0;
    Widget* widget = arena.emplace<Widget>(42);
    REQUIRE(widget != nullptr);
    CHECK(widget->value == 42);
    arena.destroy(widget);
    CHECK(Widget::destroyed_count == 1);
}

TEST_CASE(memstack_mark_rewind_reuse) {
    whale::memstack::Arena arena(256);
    REQUIRE(arena.allocate<char>(10) != nullptr);
    {
        auto scope_mark = arena.mark();
        char* inside = arena.allocate<char>(32);
        REQUIRE(inside != nullptr);
        const std::size_t used_inside = arena.byte_count();
        CHECK(used_inside > 10u);
        // scope_mark pops on scope exit.
    }
    CHECK(arena.byte_count() == 10u);
    // After rewind the next allocation reuses the freed space.
    const auto snap = arena.snapshot();
    char* before = arena.allocate<char>(24);
    arena.rewind_to(snap);
    char* after = arena.allocate<char>(24);
    CHECK(before == after);
}

TEST_CASE(memstack_nested_marks_and_cross_chunk) {
    whale::memstack::Arena arena(256);
    REQUIRE(arena.allocate<int>(4) != nullptr);
    {
        auto outer = arena.mark();
        REQUIRE(arena.allocate<char>(200) != nullptr); // spills to a new chunk
        {
            auto inner = arena.mark();
            REQUIRE(arena.allocate<char>(500) != nullptr); // dedicated chunk
            CHECK(arena.capacity_bytes() > 256u);
        }
        // Inner pop freed the big chunk; outer scope still usable.
        REQUIRE(arena.allocate<char>(16) != nullptr);
    }
    // Only the first allocation (16 bytes of ints + alignment) remains.
    CHECK(arena.byte_count() <= 64u);
    CHECK(arena.contains_pointer(arena.allocate<char>(1)));
}

TEST_CASE(memstack_clear_and_move) {
    whale::memstack::Arena arena(128);
    REQUIRE(arena.allocate<double>(8) != nullptr);
    auto stale = arena.mark();
    arena.clear();
    CHECK(arena.empty());
    CHECK(arena.byte_count() == 0u);
    // The stale mark pops as a no-op after clear.
    stale.pop();
    CHECK(arena.empty());
    REQUIRE(arena.allocate<char>(4) != nullptr);
    CHECK(!arena.empty());

    whale::memstack::Arena moved(std::move(arena));
    CHECK(arena.empty());
    CHECK(!moved.empty());
    CHECK(moved.contains_pointer(moved.allocate<char>(1)));
}

TEST_CASE(memstack_zero_size_and_huge_alignment) {
    whale::memstack::Arena arena(64);
    void* zero_a = arena.push_bytes(0);
    void* zero_b = arena.push_bytes(0);
    CHECK(zero_a != nullptr);
    CHECK(zero_b != nullptr);
    // Non-power-of-two alignment rounds up to the next power of two.
    void* odd = arena.push_bytes(8, 3);
    REQUIRE(odd != nullptr);
    CHECK(aligned_to(odd, 4));
    void* wide = arena.push_bytes(8, 64);
    REQUIRE(wide != nullptr);
    CHECK(aligned_to(wide, 64));
    // A request larger than the minimum chunk gets its own chunk.
    void* big = arena.push_bytes(100000, 8);
    REQUIRE(big != nullptr);
    CHECK(arena.contains_pointer(big));
}

} // namespace test_memstack

// ==== pool (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_pool {


namespace {

using namespace whale;
using namespace whale::pool;

struct Tracked {
    inline static int alive = 0;
    inline static int constructed = 0;
    inline static int destroyed = 0;

    int value = 0;
    std::string name;

    explicit Tracked(int initial = 0, std::string label = {}) : value(initial), name(std::move(label)) {
        ++alive;
        ++constructed;
    }
    Tracked(const Tracked&) = delete;
    Tracked& operator=(const Tracked&) = delete;
    ~Tracked() {
        --alive;
        ++destroyed;
    }
};

} // namespace

TEST_CASE(pool_acquire_release_round_trip) {
    Tracked::alive = 0;
    Tracked::constructed = 0;
    Tracked::destroyed = 0;
    {
        Pool<Tracked> pool(4);
        CHECK(pool.capacity() == 4);
        CHECK(pool.empty());
        CHECK(!pool.full());

        const auto first = pool.acquire(7, "seven");
        REQUIRE(first.has_value());
        CHECK(first->is_valid());
        CHECK(pool.active_count() == 1);
        CHECK(Tracked::alive == 1);

        Tracked* object = pool.get(*first);
        REQUIRE(object != nullptr);
        CHECK(object->value == 7);
        CHECK(object->name == "seven");
        object->value = 8;
        CHECK(pool.get(*first)->value == 8);

        CHECK(pool.release(*first));
        CHECK(Tracked::alive == 0);
        CHECK(Tracked::destroyed == 1);
        CHECK(pool.get(*first) == nullptr);
        CHECK(!pool.is_active(*first));
        CHECK(!pool.release(*first)); // double release refuses
        CHECK(pool.empty());
    }
    CHECK(Tracked::alive == 0);
    CHECK(Tracked::constructed == Tracked::destroyed);
}

TEST_CASE(pool_exhaustion_and_slot_reuse) {
    Pool<int> pool(2);
    const auto a = pool.acquire(1);
    const auto b = pool.acquire(2);
    REQUIRE(a.has_value() && b.has_value());
    CHECK(pool.full());
    CHECK(!pool.acquire(3).has_value());

    CHECK(pool.release(*a));
    const auto c = pool.acquire(3);
    REQUIRE(c.has_value());
    CHECK(*pool.get(*c) == 3);
    // The recycled slot mints a new handle; the stale one stays dead.
    CHECK(*c != *a);
    CHECK(pool.get(*a) == nullptr);
    CHECK(!pool.release(*a));
    CHECK(*pool.get(*b) == 2);
}

TEST_CASE(pool_stale_and_bogus_handles_are_refused) {
    Pool<int> pool(2);
    CHECK(pool.get(Pool<int>::kInvalidHandle) == nullptr);
    CHECK(!pool.release(Pool<int>::kInvalidHandle));
    CHECK(!pool.is_active(Pool<int>::kInvalidHandle));

    const auto handle = pool.acquire(5);
    REQUIRE(handle.has_value());
    typename Pool<int>::Handle wrong_generation{handle->index, handle->generation + 1};
    CHECK(pool.get(wrong_generation) == nullptr);
    CHECK(!pool.release(wrong_generation));
    typename Pool<int>::Handle out_of_range{9999u, 0u};
    CHECK(pool.get(out_of_range) == nullptr);
    CHECK(!pool.release(out_of_range));
    // The genuine handle is unaffected by the refused attempts.
    CHECK(pool.is_active(*handle));
    CHECK(*pool.get(*handle) == 5);
}

TEST_CASE(pool_clear_retires_everything_and_reuses) {
    Tracked::alive = 0;
    Tracked::constructed = 0;
    Tracked::destroyed = 0;
    Pool<Tracked> pool(3);
    const auto a = pool.acquire(1);
    const auto b = pool.acquire(2);
    REQUIRE(a.has_value() && b.has_value());
    pool.clear();
    CHECK(pool.empty());
    CHECK(Tracked::alive == 0);
    CHECK(Tracked::destroyed == 2);
    CHECK(pool.get(*a) == nullptr);
    CHECK(pool.get(*b) == nullptr);
    // Capacity survives a clear; handles minted after differ from before.
    const auto c = pool.acquire(9);
    REQUIRE(c.has_value());
    CHECK(*c != *a);
    CHECK(*c != *b);
    CHECK(pool.get(*c)->value == 9);
}

TEST_CASE(pool_zero_capacity_and_default_construction) {
    Pool<int> zero(0);
    CHECK(zero.capacity() == 0);
    CHECK(zero.full());
    CHECK(!zero.acquire(1).has_value());

    Pool<std::pair<int, int>> pool(1);
    const auto handle = pool.acquire(3, 4);
    REQUIRE(handle.has_value());
    CHECK(pool.get(*handle)->first == 3);
    CHECK(pool.get(*handle)->second == 4);
}

} // namespace test_pool

// ==== rangealloc (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_rangealloc {


namespace {

using namespace whale;
using namespace whale::rangealloc;

bool aligned_to(const void* ptr, std::size_t alignment) {
    return reinterpret_cast<std::uintptr_t>(ptr) % alignment == 0;
}

} // namespace

TEST_CASE(rangealloc_basic_alloc_free_reuse) {
    RangeAllocator alloc(1024, 16);
    CHECK(alloc.chunk_count() == 0u);
    void* first = alloc.allocate(64);
    REQUIRE(first != nullptr);
    CHECK(alloc.chunk_count() == 1u);
    std::memset(first, 0xAB, 64);
    const std::size_t used_after_first = alloc.used_bytes();
    CHECK(used_after_first > 64u); // includes the 16-byte header

    alloc.free(first);
    CHECK(alloc.used_bytes() == 0u);
    CHECK(alloc.free_bytes() == alloc.capacity_bytes());

    // First-fit reuses the same address for the same size.
    void* again = alloc.allocate(64);
    CHECK(again == first);

    alloc.free(nullptr); // no-op
    unsigned char* bytes = static_cast<unsigned char*>(alloc.allocate_zeroed(32));
    REQUIRE(bytes != nullptr);
    bool all_zero = true;
    for (int i = 0; i < 32; ++i) {
        all_zero = all_zero && bytes[i] == 0;
    }
    CHECK(all_zero);
}

TEST_CASE(rangealloc_alignment) {
    RangeAllocator alloc(4096, 16);
    void* a = alloc.allocate(13, 64);
    REQUIRE(a != nullptr);
    CHECK(aligned_to(a, 64));
    void* b = alloc.allocate(8, 256);
    REQUIRE(b != nullptr);
    CHECK(aligned_to(b, 256));
    // Non-power-of-two alignment rounds up; default is min_alignment.
    void* c = alloc.allocate(8, 3);
    REQUIRE(c != nullptr);
    CHECK(aligned_to(c, 16));
    void* d = alloc.allocate(24);
    REQUIRE(d != nullptr);
    CHECK(aligned_to(d, 16));
    // Over the 4096 cap fails cleanly.
    CHECK(alloc.allocate(8, 8192) == nullptr);
    alloc.free(a);
    alloc.free(b);
    alloc.free(c);
    alloc.free(d);
    CHECK(alloc.used_bytes() == 0u);
}

TEST_CASE(rangealloc_coalescing) {
    RangeAllocator alloc(512, 16);
    void* a = alloc.allocate(100);
    void* b = alloc.allocate(100);
    void* c = alloc.allocate(100);
    REQUIRE(a != nullptr && b != nullptr && c != nullptr);
    alloc.free(b);
    alloc.free(a);
    alloc.free(c);
    // All three ranges coalesced back into one chunk-sized range.
    CHECK(alloc.used_bytes() == 0u);
    void* big = alloc.allocate(400);
    REQUIRE(big != nullptr);
    CHECK(big == a);
}

TEST_CASE(rangealloc_multiple_chunks_and_oversize) {
    RangeAllocator alloc(256, 16);
    void* a = alloc.allocate(200);
    REQUIRE(a != nullptr);
    void* b = alloc.allocate(200); // needs a second chunk
    REQUIRE(b != nullptr);
    CHECK(b != a);
    CHECK(alloc.chunk_count() == 2u);
    CHECK(alloc.capacity_bytes() == 512u);

    // Larger than a chunk: nullptr, no new chunk retained.
    CHECK(alloc.allocate(257) == nullptr);
    CHECK(alloc.allocate(100000) == nullptr);

    alloc.free(a);
    alloc.free(b);
    CHECK(alloc.used_bytes() == 0u);
    CHECK(alloc.free_bytes() == 512u);
}

TEST_CASE(rangealloc_many_sizes_stress) {
    RangeAllocator alloc(1024, 16);
    // Deterministic pseudo-random sizes, freed in reverse order.
    void* ptrs[64] = {};
    u32 state = 12345u;
    for (int i = 0; i < 64; ++i) {
        state = state * 1664525u + 1013904223u;
        const std::size_t size = 16u + ((state >> 16u) % 200u);
        ptrs[i] = alloc.allocate(size);
        CHECK(ptrs[i] != nullptr);
        if (ptrs[i] != nullptr) {
            std::memset(ptrs[i], i, size);
        }
    }
    for (int i = 63; i >= 0; --i) {
        alloc.free(ptrs[i]);
    }
    CHECK(alloc.used_bytes() == 0u);
    // After full coalescing each chunk is whole again (headers of
    // freed ranges are inside the free space).
    const std::size_t expected_free = alloc.capacity_bytes();
    CHECK(alloc.free_bytes() == expected_free);
}

TEST_CASE(rangealloc_clear_and_move) {
    RangeAllocator alloc(512, 16);
    REQUIRE(alloc.allocate(128) != nullptr);
    RangeAllocator moved(std::move(alloc));
    CHECK(alloc.chunk_count() == 0u);
    CHECK(moved.chunk_count() == 1u);
    moved.clear();
    CHECK(moved.chunk_count() == 0u);
    CHECK(moved.capacity_bytes() == 0u);
    // Usable again after clear.
    CHECK(moved.allocate(64) != nullptr);
}

} // namespace test_rangealloc

// ==== scratch (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_scratch {


namespace {

using namespace whale;
using namespace whale::scratch;

namespace fs = std::filesystem;

} // namespace

TEST_CASE(scratch_temp_file_lifecycle) {
    fs::path created_path;
    {
        TempFile file(fs::temp_directory_path(), ".dat");
        REQUIRE(file.valid());
        created_path = file.path();
        CHECK(fs::exists(created_path));
        CHECK(created_path.extension() == ".dat");
        std::ofstream stream(created_path);
        stream << "payload";
        stream.close();
        CHECK(fs::file_size(created_path) == 7);
    }
    CHECK(!fs::exists(created_path));
}

TEST_CASE(scratch_temp_files_are_unique) {
    TempFile first;
    TempFile second;
    REQUIRE(first.valid() && second.valid());
    CHECK(first.path() != second.path());
    std::vector<TempFile> many;
    many.reserve(16);
    for (int i = 0; i < 16; ++i) {
        many.emplace_back();
        CHECK(many.back().valid());
    }
    for (usize i = 0; i < many.size(); ++i) {
        for (usize j = i + 1; j < many.size(); ++j) {
            CHECK(many[i].path() != many[j].path());
        }
    }
}

TEST_CASE(scratch_temp_file_move_and_release) {
    fs::path released_path;
    {
        TempFile file;
        fs::path original = file.path();
        TempFile moved = std::move(file);
        CHECK(!file.valid());
        CHECK(moved.path() == original);
        CHECK(fs::exists(original));
        released_path = moved.release();
        CHECK(!moved.valid());
        CHECK(released_path == original);
    }
    // Released file survives its guard's destruction; clean up manually.
    CHECK(fs::exists(released_path));
    std::error_code ec;
    fs::remove(released_path, ec);
    CHECK(!fs::exists(released_path));
}

TEST_CASE(scratch_temp_dir_tree_cleanup) {
    fs::path dir_path;
    {
        TempDir dir;
        REQUIRE(dir.valid());
        dir_path = dir.path();
        CHECK(fs::is_directory(dir_path));
        std::ofstream(dir_path / "inner.txt") << "x";
        fs::create_directories(dir_path / "nested");
        std::ofstream(dir_path / "nested" / "deep.txt") << "y";
    }
    CHECK(!fs::exists(dir_path));

    // release() keeps the tree.
    fs::path kept;
    {
        TempDir dir;
        kept = dir.release();
        CHECK(!dir.valid());
    }
    CHECK(fs::exists(kept));
    std::error_code ec;
    fs::remove_all(kept, ec);
    CHECK(!fs::exists(kept));

    // Move assignment transfers duty (old target cleaned on assign).
    fs::path first_path;
    {
        TempDir a;
        first_path = a.path();
        TempDir b;
        const fs::path second_path = b.path();
        b = std::move(a);
        CHECK(!fs::exists(second_path)); // overwritten target cleaned up
        CHECK(fs::exists(first_path));
    }
    CHECK(!fs::exists(first_path));
}

} // namespace test_scratch

// ==== expand (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_expand {


namespace {

using namespace whale;
using namespace whale::expand;

std::map<std::string, std::string, std::less<>> sample_vars() {
    return {{"name", "whale"}, {"empty", ""}, {"path", "/tmp/x"}};
}

} // namespace

TEST_CASE(expand_plain_and_braced_forms) {
    const auto vars = sample_vars();
    CHECK(expand_variables("hello $name!", vars) == "hello whale!");
    CHECK(expand_variables("hello ${name}!", vars) == "hello whale!");
    CHECK(expand_variables("${path}/file", vars) == "/tmp/x/file");
    CHECK(expand_variables("no vars here", vars) == "no vars here");
    CHECK(expand_variables("$missing", vars).empty());
    CHECK(expand_variables("${missing}", vars).empty());
    CHECK(expand_variables("${empty}", vars).empty());
    CHECK(expand_variables("$name$name", vars) == "whalewhale");
}

TEST_CASE(expand_defaults_distinguish_unset_from_empty) {
    const auto vars = sample_vars();
    // :- falls back for unset OR empty; - only for unset.
    CHECK(expand_variables("${missing:-def}", vars) == "def");
    CHECK(expand_variables("${empty:-def}", vars) == "def");
    CHECK(expand_variables("${missing-def}", vars) == "def");
    CHECK(expand_variables("${empty-def}", vars).empty());
    CHECK(expand_variables("${name:-def}", vars) == "whale");
    CHECK(expand_variables("${name-def}", vars) == "whale");
    // Default text is literal (can contain spaces and punctuation).
    CHECK(expand_variables("${missing:-a b-c_d/e.txt}", vars) == "a b-c_d/e.txt");
}

TEST_CASE(expand_alternatives) {
    const auto vars = sample_vars();
    CHECK(expand_variables("${name:+yes}", vars) == "yes");
    CHECK(expand_variables("${empty:+yes}", vars).empty());
    CHECK(expand_variables("${missing:+yes}", vars).empty());
    CHECK(expand_variables("${empty+yes}", vars) == "yes"); // set-but-empty counts for +
    CHECK(expand_variables("${missing+yes}", vars).empty());
    CHECK(expand_variables("[${name:+on}]", vars) == "[on]");
}

TEST_CASE(expand_literals_escapes_and_unknowns) {
    const auto vars = sample_vars();
    CHECK(expand_variables("$$name", vars) == "$name");       // escaped dollar
    CHECK(expand_variables("cost: $$5", vars) == "cost: $5");
    CHECK(expand_variables("trailing $", vars) == "trailing $");
    CHECK(expand_variables("$9lives", vars) == "$9lives");    // invalid name start: literal
    CHECK(expand_variables("${unterminated", vars) == "${unterminated");
    CHECK(expand_variables("${name:=fallback}", vars) == "${name:=fallback}"); // unsupported op
    CHECK(expand_variables("${name:?err}", vars) == "${name:?err}");
    CHECK(expand_variables("${}", vars) == "${}");
    CHECK(expand_variables("${1abc}", vars) == "${1abc}");
    // Single pass: substituted text is not rescanned.
    const std::map<std::string, std::string, std::less<>> recursive{{"a", "$b"}, {"b", "X"}};
    CHECK(expand_variables("$a", recursive) == "$b");
    CHECK(expand_variables("${missing:-$name}", vars) == "$name");
}

TEST_CASE(expand_lookup_function_form) {
    const Lookup lookup = [](std::string_view name) -> std::optional<std::string> {
        if (name == "env") {
            return std::string("from-fn");
        }
        return std::nullopt;
    };
    CHECK(expand_variables("${env}/${other:-d}", lookup) == "from-fn/d");
    // Null lookup behaves as all-unset.
    CHECK(expand_variables("${x:-d}", Lookup{} ) == "d");
}

} // namespace test_expand

// ==== measure (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_measure {


namespace {

using namespace whale;
using namespace whale::measure;

} // namespace

TEST_CASE(measure_bytes_binary_units) {
    CHECK(format_bytes(0) == "0 B");
    CHECK(format_bytes(1) == "1 B");
    CHECK(format_bytes(512) == "512 B");
    CHECK(format_bytes(1023) == "1023 B");
    CHECK(format_bytes(1024) == "1 KiB");
    CHECK(format_bytes(1536) == "1.5 KiB");
    CHECK(format_bytes(1048576) == "1 MiB");
    CHECK(format_bytes(1572864) == "1.5 MiB");
    CHECK(format_bytes(1024ull * 1024ull * 1024ull) == "1 GiB");
    CHECK(format_bytes(2560) == "2.5 KiB");
}

TEST_CASE(measure_bytes_decimal_units) {
    CHECK(format_bytes(999, false) == "999 B");
    CHECK(format_bytes(1000, false) == "1 kB");
    CHECK(format_bytes(1500, false) == "1.5 kB");
    CHECK(format_bytes(1000000, false) == "1 MB");
    CHECK(format_bytes(1234567, false) == "1.23 MB");
    // The same count reads differently in the other system.
    CHECK(format_bytes(1024, false) == "1.02 kB");
    CHECK(format_bytes(1000, true) == "1000 B");
}

TEST_CASE(measure_bytes_rounding_and_edges) {
    // Two decimals, trimmed.
    CHECK(format_bytes(1126) == "1.1 KiB");        // 1126/1024 = 1.0996 -> 1.10 -> "1.1"
    CHECK(format_bytes(1024 + 102) == "1.1 KiB");
    CHECK(format_bytes(2048) == "2 KiB");
    CHECK(format_bytes(1073741824ull * 3ull + 512ull * 1024ull * 1024ull) == "3.5 GiB");
    // Largest counts stay in the top unit instead of overflowing.
    CHECK(format_bytes(std::numeric_limits<u64>::max()).find("EiB") != std::string::npos);
}

TEST_CASE(measure_duration_units) {
    CHECK(format_duration_ms(0) == "0 ms");
    CHECK(format_duration_ms(1) == "1 ms");
    CHECK(format_duration_ms(999) == "999 ms");
    CHECK(format_duration_ms(1000) == "1 s");
    CHECK(format_duration_ms(1500) == "1.5 s");
    CHECK(format_duration_ms(59999) == "59.999 s");
    CHECK(format_duration_ms(60000) == "1 min");
    CHECK(format_duration_ms(90000) == "1.5 min");
    CHECK(format_duration_ms(3600000) == "1 h");
    CHECK(format_duration_ms(5400000) == "1.5 h");
    CHECK(format_duration_ms(90061000) == "25.017 h");
}

TEST_CASE(measure_duration_sign_and_trimming) {
    CHECK(format_duration_ms(-1) == "-1 ms");
    CHECK(format_duration_ms(-1500) == "-1.5 s");
    CHECK(format_duration_ms(-60000) == "-1 min");
    // Trailing zeros and the dangling dot are trimmed.
    CHECK(format_duration_ms(2000) == "2 s");
    CHECK(format_duration_ms(120000) == "2 min");
    CHECK(format_duration_ms(1001) == "1.001 s");
    CHECK(format_duration_ms(1010) == "1.01 s");
}

} // namespace test_measure

// ==== version (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_version {


namespace {

using namespace whale;
using namespace whale::version;

Version must_parse(std::string_view text) {
    std::optional<Version> parsed = parse(text);
    CHECK(parsed.has_value());
    return parsed.value_or(Version{});
}

} // namespace

TEST_CASE(version_parse_fields_and_format) {
    const Version plain = must_parse("1.2.3");
    CHECK(plain.major == 1 && plain.minor == 2 && plain.patch == 3);
    CHECK(plain.prerelease.empty());
    CHECK(plain.build.empty());
    CHECK(!plain.is_prerelease());
    CHECK(plain.to_string() == "1.2.3");

    const Version full = must_parse("10.20.30-alpha.1+build.05");
    CHECK(full.major == 10 && full.minor == 20 && full.patch == 30);
    CHECK(full.prerelease == "alpha.1");
    CHECK(full.build == "build.05");
    CHECK(full.is_prerelease());
    CHECK(full.to_string() == "10.20.30-alpha.1+build.05");

    CHECK(must_parse("0.0.0").to_string() == "0.0.0");
    CHECK(must_parse("1.0.0-0").prerelease == "0");
    CHECK(must_parse("1.0.0-x-y-z.-").prerelease == "x-y-z.-");
}

TEST_CASE(version_parse_rejects_malformed) {
    const char* bad[] = {
        "",           "1",       "1.2",        "1.2.3.4",   "01.2.3",   "1.02.3",   "1.2.03",
        "v1.2.3",     "1.2.x",   "1.2.3-",     "1.2.3+",    "1.2.3-alpha..1", "1.2.3-01",
        "1.2.3-al_pha", "1.2.3 ", " 1.2.3",    "1.2.3-",    "-1.2.3",   "1.-1.3",   "99999999999999999999.0.0",
    };
    for (const char* text : bad) {
        CHECK(!parse(text).has_value());
    }
    // Build identifiers may have leading zeros.
    CHECK(parse("1.2.3+001").has_value());
    CHECK(parse("1.2.3-alpha+001").has_value());
}

TEST_CASE(version_precedence_official_chain) {
    // The canonical semver precedence example chain.
    const char* chain[] = {"1.0.0-alpha", "1.0.0-alpha.1", "1.0.0-alpha.beta", "1.0.0-beta",
                           "1.0.0-beta.2", "1.0.0-beta.11", "1.0.0-rc.1", "1.0.0"};
    std::vector<Version> versions;
    for (const char* text : chain) {
        versions.push_back(must_parse(text));
    }
    for (usize i = 1; i < versions.size(); ++i) {
        CHECK(versions[i - 1] < versions[i]);
        CHECK(versions[i] > versions[i - 1]);
        CHECK(compare(versions[i - 1], versions[i]) == -1);
        CHECK(compare(versions[i], versions[i - 1]) == 1);
        CHECK(versions[i - 1] <= versions[i]);
        CHECK(versions[i] >= versions[i - 1]);
    }
    for (const Version& version : versions) {
        CHECK(compare(version, version) == 0);
        CHECK(version <= version && version >= version);
    }
}

TEST_CASE(version_numeric_and_build_rules) {
    // Core comparison is numeric, not lexicographic.
    CHECK(must_parse("2.0.0") < must_parse("10.0.0"));
    CHECK(must_parse("1.10.0") > must_parse("1.9.0"));
    // Numeric prerelease identifiers compare numerically (2 < 11).
    CHECK(must_parse("1.0.0-2") < must_parse("1.0.0-11"));
    // Numeric identifiers rank below alphanumeric ones.
    CHECK(must_parse("1.0.0-1") < must_parse("1.0.0-alpha"));
    // Build metadata never affects precedence.
    CHECK(compare(must_parse("1.2.3+aaa"), must_parse("1.2.3+bbb")) == 0);
    CHECK(compare(must_parse("1.2.3"), must_parse("1.2.3+build")) == 0);
    CHECK(!(must_parse("1.2.3+aaa") < must_parse("1.2.3+bbb")));
    // Equality includes build metadata (structural), precedence does not.
    CHECK(must_parse("1.2.3+aaa") != must_parse("1.2.3+bbb"));
    CHECK(must_parse("1.2.3") == must_parse("1.2.3"));
}

} // namespace test_version

// ==== attrval (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_attrval {


namespace {

using namespace whale;
using namespace whale::attrval;

} // namespace

TEST_CASE(attrval_stored_values) {
    Attribute<int> unset;
    CHECK(!unset.is_set());
    CHECK(!unset.is_bound());
    CHECK(unset.get() == 0); // documented fail-safe default

    Attribute<int> stored{42};
    CHECK(stored.is_set());
    CHECK(!stored.is_bound());
    CHECK(stored.get() == 42);
    CHECK(static_cast<int>(stored) == 42);

    stored.set(7);
    CHECK(stored.get() == 7);
    stored = 9;
    CHECK(stored.get() == 9);

    Attribute<std::string> text{std::string{"hello"}};
    CHECK(text.get() == "hello");

    stored.reset();
    CHECK(!stored.is_set());
    CHECK(stored.get() == 0);
}

TEST_CASE(attrval_bound_getters_run_every_read) {
    int calls = 0;
    Attribute<int> bound = Attribute<int>::from_getter([&calls] {
        ++calls;
        return calls * 10;
    });
    CHECK(bound.is_set());
    CHECK(bound.is_bound());
    CHECK(bound.get() == 10);
    CHECK(bound.get() == 20); // getter runs again, no caching
    CHECK(calls == 2);

    // Rebinding replaces the getter.
    bound.bind([] { return 5; });
    CHECK(bound.get() == 5);
    CHECK(bound.get() == 5);
    CHECK(calls == 2);
}

TEST_CASE(attrval_set_unbinds_getter) {
    int calls = 0;
    Attribute<int> attr = Attribute<int>::from_getter([&calls] {
        ++calls;
        return 100;
    });
    CHECK(attr.get() == 100);
    attr.set(3);
    CHECK(!attr.is_bound());
    CHECK(attr.is_set());
    CHECK(attr.get() == 3);
    CHECK(attr.get() == 3);
    CHECK(calls == 1); // getter no longer runs

    attr = 4;
    CHECK(attr.get() == 4);
    CHECK(calls == 1);
}

TEST_CASE(attrval_copies_carry_state) {
    Attribute<std::string> original{std::string{"copy-me"}};
    Attribute<std::string> copied = original;
    CHECK(copied.get() == "copy-me");
    CHECK(copied.is_set());

    int calls = 0;
    Attribute<int> bound = Attribute<int>::from_getter([&calls] {
        ++calls;
        return 8;
    });
    Attribute<int> bound_copy = bound;
    CHECK(bound_copy.is_bound());
    CHECK(bound_copy.get() == 8);
    CHECK(calls >= 1);
}

} // namespace test_attrval

// ==== crew (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_crew {


namespace {

using namespace whale;
using namespace whale::crew;

} // namespace

TEST_CASE(crew_futures_return_values) {
    Crew crew(3);
    CHECK(crew.worker_count() == 3);
    auto square = crew.submit([] { return 7 * 7; });
    auto text = crew.submit([] { return std::string("crew"); });
    (void)crew.submit([] {}); // void task also fine
    CHECK(square.get() == 49);
    CHECK(text.get() == "crew");
    crew.wait_idle();
    CHECK(crew.pending_count() == 0);
    CHECK(crew.active_count() == 0);
}

TEST_CASE(crew_many_tasks_all_run) {
    Crew crew(4);
    std::atomic<int> counter{0};
    constexpr int kTasks = 200;
    for (int i = 0; i < kTasks; ++i) {
        (void)crew.submit([&counter] { counter.fetch_add(1); });
    }
    crew.wait_idle();
    CHECK(counter.load() == kTasks);
}

TEST_CASE(crew_default_worker_count_is_sane) {
    Crew crew;
    CHECK(crew.worker_count() >= 1);
    CHECK(crew.worker_count() <= 8);
    std::atomic<int> ran{0};
    (void)crew.submit([&ran] { ran.fetch_add(1); });
    crew.wait_idle();
    CHECK(ran.load() == 1);
}

TEST_CASE(crew_destructor_drains_queued_work) {
    std::atomic<int> counter{0};
    {
        Crew crew(2);
        for (int i = 0; i < 30; ++i) {
            (void)crew.submit([&counter] {
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
                counter.fetch_add(1);
            });
        }
    } // destructor drains then joins
    CHECK(counter.load() == 30);
}

TEST_CASE(crew_submit_after_shutdown_breaks_the_future) {
    Crew crew(2);
    crew.shutdown();
    CHECK(crew.is_stopping());
    auto future = crew.submit([] { return 1; });
    bool broke = false;
    try {
        (void)future.get();
    } catch (const std::future_error&) {
        broke = true;
    }
    CHECK(broke);
    // Shutdown is idempotent, including through the destructor.
    crew.shutdown();
}

TEST_CASE(crew_shutdown_now_drops_queued_work) {
    Crew crew(1);
    std::atomic<int> first_ran{0};
    std::atomic<int> second_ran{0};
    auto first = crew.submit([&first_ran] {
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
        first_ran.fetch_add(1);
        return 1;
    });
    auto second = crew.submit([&second_ran] {
        second_ran.fetch_add(1);
        return 2;
    });
    // Give the single worker a moment to pick up the first task.
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    crew.shutdown_now();
    CHECK(first.get() == 1);
    CHECK(first_ran.load() == 1);
    CHECK(second_ran.load() == 0);
    bool broke = false;
    try {
        (void)second.get();
    } catch (const std::future_error&) {
        broke = true;
    }
    CHECK(broke);
}

} // namespace test_crew

// ==== order (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_order {


namespace {

using namespace whale;
using namespace whale::order;

} // namespace

TEST_CASE(order_empty_and_single) {
    Dag dag;
    CHECK(dag.node_count() == 0);
    const auto sorted_empty = dag.sorted();
    REQUIRE(sorted_empty.has_value());
    CHECK(sorted_empty->empty());
    CHECK(!dag.has_cycle());

    const Dag::NodeId only = dag.add_node();
    CHECK(only == 0);
    CHECK(dag.sorted().value() == std::vector<Dag::NodeId>{0});
}

TEST_CASE(order_chain_respects_edges) {
    Dag dag;
    const auto a = dag.add_node();
    const auto b = dag.add_node();
    const auto c = dag.add_node();
    CHECK(dag.add_edge(a, b));
    CHECK(dag.add_edge(b, c));
    const auto sorted = dag.sorted();
    REQUIRE(sorted.has_value());
    CHECK(*sorted == std::vector<Dag::NodeId>({a, b, c}));
}

TEST_CASE(order_diamond_deterministic_smallest_first) {
    // a -> b, a -> c, b -> d, c -> d. Ready-set tie-break by index gives
    // a, b, c, d every time.
    Dag dag;
    const auto a = dag.add_node();
    const auto b = dag.add_node();
    const auto c = dag.add_node();
    const auto d = dag.add_node();
    CHECK(dag.add_edge(a, b));
    CHECK(dag.add_edge(a, c));
    CHECK(dag.add_edge(b, d));
    CHECK(dag.add_edge(c, d));
    const auto sorted = dag.sorted();
    REQUIRE(sorted.has_value());
    CHECK(*sorted == std::vector<Dag::NodeId>({a, b, c, d}));
    CHECK(dag.sorted() == sorted); // stable across calls
}

TEST_CASE(order_disconnected_nodes_come_out_by_index) {
    Dag dag;
    const auto x = dag.add_node();
    const auto y = dag.add_node();
    const auto z = dag.add_node();
    CHECK(dag.add_edge(z, x)); // only constraint: z before x; y free
    const auto sorted = dag.sorted();
    REQUIRE(sorted.has_value());
    // Ready initially {y(1), z(2)} -> y first (smallest), then z, then x.
    CHECK(*sorted == std::vector<Dag::NodeId>({y, z, x}));
}

TEST_CASE(order_cycles_are_reported) {
    Dag dag;
    const auto a = dag.add_node();
    const auto b = dag.add_node();
    const auto c = dag.add_node();
    CHECK(dag.add_edge(a, b));
    CHECK(dag.add_edge(b, c));
    CHECK(dag.add_edge(c, a));
    CHECK(dag.has_cycle());
    CHECK(!dag.sorted().has_value());

    Dag self;
    const auto only = self.add_node();
    CHECK(self.add_edge(only, only));
    CHECK(self.has_cycle());
    CHECK(!self.sorted().has_value());
}

TEST_CASE(order_out_of_range_and_duplicate_edges) {
    Dag dag;
    const auto a = dag.add_node();
    const auto b = dag.add_node();
    CHECK(!dag.add_edge(a, 999));
    CHECK(!dag.add_edge(999, a));
    CHECK(dag.add_edge(a, b));
    CHECK(dag.add_edge(a, b)); // duplicate edges are tolerated by Kahn here
    const auto sorted = dag.sorted();
    // Duplicate edge increments indegree twice and decrements twice: the
    // order is still produced (documented tolerance), not a cycle.
    CHECK(sorted.has_value());
}

} // namespace test_order

// ==== route (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_route {


namespace {

using namespace whale;
using namespace whale::route;

} // namespace

TEST_CASE(route_basic_chain_and_trivial_path) {
    Graph graph;
    const auto a = graph.add_node();
    const auto b = graph.add_node();
    const auto c = graph.add_node();
    CHECK(graph.add_edge(a, b, 1.5));
    CHECK(graph.add_edge(b, c, 2.5));

    const auto result = graph.shortest_path(a, c);
    REQUIRE(result.has_value());
    CHECK_NEAR(result->distance, 4.0, 1e-12);
    CHECK(result->path == std::vector<Graph::NodeId>({a, b, c}));

    const auto self = graph.shortest_path(b, b);
    REQUIRE(self.has_value());
    CHECK_NEAR(self->distance, 0.0, 0.0);
    CHECK(self->path == std::vector<Graph::NodeId>({b}));
}

TEST_CASE(route_prefers_cheaper_detour) {
    Graph graph;
    for (int i = 0; i < 4; ++i) {
        (void)graph.add_node();
    }
    // Direct edge expensive; two-hop cheap.
    CHECK(graph.add_edge(0, 3, 10.0));
    CHECK(graph.add_edge(0, 1, 1.0));
    CHECK(graph.add_edge(1, 3, 1.0));
    CHECK(graph.add_edge(0, 2, 6.0));
    CHECK(graph.add_edge(2, 3, 6.0));
    const auto result = graph.shortest_path(0, 3);
    REQUIRE(result.has_value());
    CHECK_NEAR(result->distance, 2.0, 1e-12);
    CHECK(result->path == std::vector<Graph::NodeId>({0, 1, 3}));
}

TEST_CASE(route_equal_costs_break_toward_smaller_ids) {
    Graph graph;
    for (int i = 0; i < 4; ++i) {
        (void)graph.add_node();
    }
    CHECK(graph.add_edge(0, 1, 1.0));
    CHECK(graph.add_edge(0, 2, 1.0));
    CHECK(graph.add_edge(1, 3, 1.0));
    CHECK(graph.add_edge(2, 3, 1.0));
    const auto result = graph.shortest_path(0, 3);
    REQUIRE(result.has_value());
    CHECK_NEAR(result->distance, 2.0, 1e-12);
    CHECK(result->path == std::vector<Graph::NodeId>({0, 1, 3}));
}

TEST_CASE(route_unreachable_and_invalid_endpoints) {
    Graph graph;
    const auto a = graph.add_node();
    const auto b = graph.add_node();
    const auto c = graph.add_node();
    CHECK(graph.add_edge(a, b, 1.0));
    CHECK(!graph.shortest_path(a, c).has_value());
    CHECK(!graph.shortest_path(c, a).has_value());
    CHECK(!graph.shortest_path(a, 999).has_value());
    CHECK(!graph.shortest_path(999, a).has_value());
    CHECK(graph.edge_count() == 1);
}

TEST_CASE(route_edge_validation_and_zero_weight) {
    Graph graph;
    const auto a = graph.add_node();
    const auto b = graph.add_node();
    CHECK(!graph.add_edge(a, b, -1.0));
    CHECK(!graph.add_edge(a, b, std::numeric_limits<f64>::infinity()));
    CHECK(!graph.add_edge(a, b, std::numeric_limits<f64>::quiet_NaN()));
    CHECK(!graph.add_edge(a, 42, 1.0));
    CHECK(graph.add_edge(a, b, 0.0)); // free edge is allowed
    const auto result = graph.shortest_path(a, b);
    REQUIRE(result.has_value());
    CHECK_NEAR(result->distance, 0.0, 0.0);
    CHECK(result->path == std::vector<Graph::NodeId>({a, b}));
}

TEST_CASE(route_deterministic_repeat_and_larger_graph) {
    Graph graph;
    for (int i = 0; i < 8; ++i) {
        (void)graph.add_node();
    }
    // Layered graph: shortest known by hand is 0->2->5->7 = 1+2+1 = 4.
    CHECK(graph.add_edge(0, 1, 5.0));
    CHECK(graph.add_edge(0, 2, 1.0));
    CHECK(graph.add_edge(1, 3, 1.0));
    CHECK(graph.add_edge(2, 4, 5.0));
    CHECK(graph.add_edge(2, 5, 2.0));
    CHECK(graph.add_edge(4, 6, 1.0));
    CHECK(graph.add_edge(5, 7, 1.0));
    CHECK(graph.add_edge(6, 7, 9.0));
    const auto first = graph.shortest_path(0, 7);
    const auto second = graph.shortest_path(0, 7);
    REQUIRE(first.has_value() && second.has_value());
    CHECK(first->path == second->path);
    CHECK_NEAR(first->distance, 4.0, 1e-12);
    CHECK(first->path == std::vector<Graph::NodeId>({0, 2, 5, 7}));
}

} // namespace test_route

// ==== track (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_track {


namespace {

using namespace whale;
using namespace whale::track;

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

} // namespace

TEST_CASE(track_empty_and_single_point_curves) {
    CHECK_NEAR(eval_curve({}, 0.37f), 0.37, 1e-7);
    const std::array<Point, 1> single{Point{0.3f, 0.8f}};
    CHECK_NEAR(eval_curve(single, 0.0f), 0.8, 1e-7);
    CHECK_NEAR(eval_curve(single, 0.9f), 0.8, 1e-7);
}

TEST_CASE(track_passes_through_control_points) {
    const Point points[] = {{0.0f, 0.0f}, {0.5f, 0.8f}, {1.0f, 0.2f}};
    CHECK_NEAR(eval_curve(points, 0.0f), 0.0, 1e-7);
    CHECK_NEAR(eval_curve(points, 0.5f), 0.8, 1e-7);
    CHECK_NEAR(eval_curve(points, 1.0f), 0.2, 1e-7);
    // Unsorted input evaluates identically.
    const Point shuffled[] = {{1.0f, 0.2f}, {0.0f, 0.0f}, {0.5f, 0.8f}};
    CHECK_NEAR(eval_curve(shuffled, 0.5f), 0.8, 1e-7);
    CHECK_NEAR(eval_curve(shuffled, 0.25f), eval_curve(points, 0.25f), 1e-7);
    // Outside the range clamps to the end values.
    CHECK_NEAR(eval_curve(points, -3.0f), 0.0, 1e-7);
    CHECK_NEAR(eval_curve(points, 7.0f), 0.2, 1e-7);
}

TEST_CASE(track_linear_points_are_identity) {
    const Point points[] = {{0.0f, 0.0f}, {0.25f, 0.25f}, {0.5f, 0.5f}, {0.75f, 0.75f}, {1.0f, 1.0f}};
    for (int i = 0; i <= 10; ++i) {
        const f32 x = static_cast<f32>(i) / 10.0f;
        CHECK_NEAR(eval_curve(points, x), x, 1e-6);
    }
}

TEST_CASE(track_gamma_like_curve_bends) {
    // Points sampled from y = x^2.2: the spline stays near the curve and
    // passes through the authored points.
    const Point points[] = {{0.0f, 0.0f}, {0.25f, 0.047f}, {0.5f, 0.217f}, {0.75f, 0.531f}, {1.0f, 1.0f}};
    for (const Point& point : points) {
        CHECK_NEAR(eval_curve(points, point.x), point.y, 1e-6);
    }
    const f32 mid = eval_curve(points, 0.375f);
    CHECK(mid > 0.05f && mid < 0.25f);
    // Monotone on this sample set.
    f32 previous = eval_curve(points, 0.0f);
    for (int i = 1; i <= 40; ++i) {
        const f32 value = eval_curve(points, static_cast<f32>(i) / 40.0f);
        CHECK(value >= previous - 1e-6f);
        previous = value;
    }
}

TEST_CASE(track_duplicate_x_collapses_to_last) {
    const Point points[] = {{0.0f, 0.0f}, {0.5f, 0.9f}, {0.5f, 0.1f}, {1.0f, 1.0f}};
    CHECK_NEAR(eval_curve(points, 0.5f), 0.1, 1e-7);
}

TEST_CASE(track_image_remap_and_guards) {
    const Point gamma[] = {{0.0f, 0.0f}, {0.5f, 0.25f}, {1.0f, 1.0f}};
    std::vector<Vec3> image{Vec3{0.5f, 0.5f, 0.5f}, Vec3{0.0f, 1.0f, 0.25f}};
    apply_curve_image(image, 2, 1, gamma);
    check_near_vec(image[0], Vec3{0.25f, 0.25f, 0.25f}, 1e-7f);
    check_near_vec(image[1], Vec3{0.0f, 1.0f, eval_curve(gamma, 0.25f)}, 1e-7f);

    // Empty curve is identity; size mismatch untouched.
    std::vector<Vec3> identity{Vec3{0.3f, 0.6f, 0.9f}};
    apply_curve_image(identity, 1, 1, {});
    check_near_vec(identity[0], Vec3{0.3f, 0.6f, 0.9f}, 1e-7f);
    apply_curve_image(identity, 4, 4, gamma);
    check_near_vec(identity[0], Vec3{0.3f, 0.6f, 0.9f}, 1e-7f);
}

} // namespace test_track

// ==== trellis (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_trellis {


namespace {

using namespace whale;
using namespace whale::trellis;

// ---------------------------------------------------------------------------
// Test nodes (built in code, like the reference's own suite). The fixture owns
// every node so the asset arrays hold plain borrowed pointers with no leak.
// ---------------------------------------------------------------------------

struct StepLog {
    Array<std::string> entries;
};

struct StepInstance : NodeInstanceData {
    i32 ticks = 0;
};

struct StepTask : TaskBase {
    StepTask(std::string name_, std::shared_ptr<StepLog> log_sink,
             TaskStatus tick_status_ = TaskStatus::Running,
             TaskStatus enter_status = TaskStatus::Running, bool log_tick = false)
        : name(std::move(name_)), log(std::move(log_sink)), tick_status(tick_status_),
          enter_result(enter_status), log_tick(log_tick) {}

    [[nodiscard]] std::unique_ptr<NodeInstanceData> make_instance_data() const override {
        return std::make_unique<StepInstance>();
    }

    [[nodiscard]] TaskStatus enter(void*, NodeInstanceData& data) const override {
        static_cast<StepInstance&>(data).ticks = 0;
        log->entries.push_back(name + ":enter");
        return enter_result;
    }

    [[nodiscard]] TaskStatus tick(void*, NodeInstanceData& data, f32) const override {
        ++static_cast<StepInstance&>(data).ticks;
        if (log_tick) {
            log->entries.push_back(name + ":tick");
        }
        return tick_status;
    }

    void exit(void*, NodeInstanceData&) const override { log->entries.push_back(name + ":exit"); }

    std::string name;
    std::shared_ptr<StepLog> log;
    TaskStatus tick_status = TaskStatus::Running;
    TaskStatus enter_result = TaskStatus::Running;
    bool log_tick = false;
};

// A stop requested while this task's state is entered must be deferred to the
// end of the phase. The target is a test-owned pointer set right before start.
struct StopOnEnterTask : TaskBase {
    [[nodiscard]] TaskStatus enter(void*, NodeInstanceData&) const override {
        if (stop_target != nullptr) {
            stop_target->request_stop();
        }
        return TaskStatus::Running;
    }

    static TrellisInstance* stop_target;
};

TrellisInstance* StopOnEnterTask::stop_target = nullptr;

// A reflexive mid-phase tick/stop must be refused.
struct ReentrantTickTask : TaskBase {
    [[nodiscard]] TaskStatus tick(void*, NodeInstanceData&, f32) const override {
        if (tick_target != nullptr) {
            tick_target->tick(nullptr, 0.1f); // refused: phase is open
            tick_target->stop(nullptr);      // refused: phase is open
        }
        if (log != nullptr) {
            log->entries.push_back("reentrant:tick");
        }
        return TaskStatus::Running;
    }

    static TrellisInstance* tick_target;
    static std::shared_ptr<StepLog> log;
};

TrellisInstance* ReentrantTickTask::tick_target = nullptr;
std::shared_ptr<StepLog> ReentrantTickTask::log;

struct AlwaysFalse : ConditionBase {
    [[nodiscard]] bool test(const void*) const override { return false; }
};

// A gate the test can flip between ticks of an armed transition.
struct GatedCondition : ConditionBase {
    explicit GatedCondition(bool* gate) : gate(gate) {}

    [[nodiscard]] bool test(const void*) const override { return *gate; }

    bool* gate = nullptr;
};

// An enter-only task: it succeeds on enter but never wants a tick. Under the
// opt-in gate a state holding only tasks like this has zero enabled tickable
// tasks and is terminal on the very tick it is evaluated.
struct EnterOnlyTask : TaskBase {
    EnterOnlyTask(TaskStatus enter_status, std::shared_ptr<StepLog> log, std::string name)
        : enter_status(enter_status), log(std::move(log)), name(std::move(name)) {}

    [[nodiscard]] bool wants_tick() const override { return false; }

    [[nodiscard]] TaskStatus enter(void*, NodeInstanceData&) const override {
        log->entries.push_back(name + ":enter");
        return enter_status;
    }

    [[nodiscard]] TaskStatus tick(void*, NodeInstanceData&, f32) const override {
        return TaskStatus::Running; // never called: wants_tick() is false
    }

    void exit(void*, NodeInstanceData&) const override { log->entries.push_back(name + ":exit"); }

    TaskStatus enter_status;
    std::shared_ptr<StepLog> log;
    std::string name;
};

// Fails during enter; with the gate ON the slot is left unusable (nullptr), so
// All-completion still waits for it while Any-completion can finish.
struct FailEnterTask : TaskBase {
    explicit FailEnterTask(std::shared_ptr<StepLog> log) : log(std::move(log)) {}

    [[nodiscard]] TaskStatus enter(void*, NodeInstanceData&) const override {
        log->entries.push_back("bad:enter");
        return TaskStatus::Failed;
    }

    [[nodiscard]] TaskStatus tick(void*, NodeInstanceData&, f32) const override {
        return TaskStatus::Failed;
    }

    void exit(void*, NodeInstanceData&) const override { log->entries.push_back("bad:exit"); }

    std::shared_ptr<StepLog> log;
};

// Records how many times a completion transition's conditions were consulted.
struct CountingCondition : ConditionBase {
    explicit CountingCondition(std::shared_ptr<i32> calls) : calls(std::move(calls)) {}

    [[nodiscard]] bool test(const void*) const override {
        ++*calls;
        return true;
    }

    std::shared_ptr<i32> calls;
};

// Every gated test owns one of these: counters, observer and gate are reset on
// construction and again on destruction, so cases cannot leak state into the
// 18 legacy Trellis cases (which all run with the gate OFF).
struct CompletionGateGuard {
    explicit CompletionGateGuard(bool enabled) {
        reset_completion_decision_stats();
        set_completion_decision_fix_enabled(enabled);
    }

    ~CompletionGateGuard() {
        set_completion_decision_fix_enabled(false);
        reset_completion_decision_stats();
    }

    CompletionGateGuard(const CompletionGateGuard&) = delete;
    CompletionGateGuard& operator=(const CompletionGateGuard&) = delete;
};

i32 g_completion_observer_calls = 0;
void count_completion_decision() { ++g_completion_observer_calls; }

usize count_entry(const std::shared_ptr<StepLog>& log, const std::string& entry) {
    usize count = 0;
    for (const std::string& value : log->entries) {
        if (value == entry) {
            ++count;
        }
    }
    return count;
}

struct CountingEvaluator : EvaluatorBase {
    explicit CountingEvaluator(std::shared_ptr<StepLog> log) : log(std::move(log)) {}

    struct Instance : NodeInstanceData {
        i32 ticks = 0;
    };

    [[nodiscard]] std::unique_ptr<NodeInstanceData> make_instance_data() const override {
        return std::make_unique<Instance>();
    }

    void tree_start(void*, NodeInstanceData&) const override { log->entries.push_back("eval:start"); }
    void tick(void*, NodeInstanceData& data, f32) const override {
        ++static_cast<Instance&>(data).ticks;
        log->entries.push_back("eval:tick");
    }
    void tree_stop(void*, NodeInstanceData&) const override { log->entries.push_back("eval:stop"); }

    std::shared_ptr<StepLog> log;
};

// Owns the nodes and the asset built on top of them; the root state is always
// added first, so children indices are 1..N.
struct Tree {
    TrellisAsset asset;
    std::vector<std::unique_ptr<TaskBase>> tasks;
    std::vector<std::unique_ptr<EvaluatorBase>> evaluators;
    std::vector<std::unique_ptr<ConditionBase>> conditions;

    StepTask* step(std::string name, std::shared_ptr<StepLog> log,
                   TaskStatus tick_status = TaskStatus::Running,
                   TaskStatus enter_result = TaskStatus::Running, bool log_tick = false) {
        auto owned = std::make_unique<StepTask>(std::move(name), std::move(log), tick_status,
                                                enter_result, log_tick);
        auto* raw = owned.get();
        tasks.push_back(std::move(owned));
        return raw;
    }

    template <typename Task, typename... Args>
    Task* custom(Args&&... args) {
        auto owned = std::make_unique<Task>(std::forward<Args>(args)...);
        auto* raw = owned.get();
        tasks.push_back(std::move(owned));
        return raw;
    }

    template <typename Evaluator, typename... Args>
    Evaluator* evaluator_node(Args&&... args) {
        auto owned = std::make_unique<Evaluator>(std::forward<Args>(args)...);
        auto* raw = owned.get();
        evaluators.push_back(std::move(owned));
        asset.evaluators.push_back(raw);
        return raw;
    }

    template <typename Condition, typename... Args>
    Condition* condition(Args&&... args) {
        auto owned = std::make_unique<Condition>(std::forward<Args>(args)...);
        auto* raw = owned.get();
        conditions.push_back(std::move(owned));
        return raw;
    }

    void add_state(State state) { asset.states.push_back(std::move(state)); }

    [[nodiscard]] bool valid() const { return asset.validate(); }
};

Transition completed_transition(u32 target) {
    Transition transition;
    transition.target_state = target;
    transition.trigger = TransitionTrigger::OnStateCompleted;
    return transition;
}

// Root holds only a non-tickable task that succeeds on enter and an
// OnStateSucceeded transition to state 1. State 1 is deliberately unparented:
// the ancestor walk defaults to root, so the re-plan produces [0, 1] and the
// target can be re-offered on later ticks to test the transition latch.
struct EnterOnlyTree {
    Tree tree;
    std::shared_ptr<StepLog> log = std::make_shared<StepLog>();

    EnterOnlyTree() {
        State root;
        root.tasks.push_back(tree.custom<EnterOnlyTask>(TaskStatus::Succeeded, log, "root"));
        Transition on_succeeded;
        on_succeeded.target_state = 1;
        on_succeeded.trigger = TransitionTrigger::OnStateSucceeded;
        root.transitions.push_back(on_succeeded);
        tree.add_state(std::move(root));

        State target;
        target.tasks.push_back(tree.step("target", log)); // stays Running
        tree.add_state(std::move(target));
    }
};

} // namespace

TEST_CASE(trellis_enter_then_completion_in_one_tick) {
    auto log = std::make_shared<StepLog>();
    Tree tree;
    State root;
    root.tasks.push_back(tree.step("root", log, TaskStatus::Succeeded));
    root.transitions.push_back(completed_transition(1));
    tree.add_state(std::move(root));
    State done;
    done.tasks.push_back(tree.step("done", log));
    tree.add_state(std::move(done));
    CHECK(tree.valid());

    TrellisInstance instance(tree.asset, 1);
    instance.start(nullptr);
    CHECK(log->entries.size() == 1);
    CHECK(log->entries[0] == "root:enter");

    instance.tick(nullptr, 0.1f);
    // root completed, so the completion transition fired in one tick. The
    // target is root's child, so the re-plan keeps the common prefix (root)
    // active and enters done below it: root does NOT exit.
    CHECK(log->entries.size() == 2);
    CHECK(log->entries[1] == "done:enter");
    CHECK(instance.is_running());
    CHECK(instance.active_states().size() == 2);
    CHECK(instance.active_states()[0] == 0);
    CHECK(instance.active_states()[1] == 1);

    // The still-active root task ticks and completes again, but its target is
    // already the active path: the re-plan is a Sustained no-op, so nothing is
    // exited or re-entered (the reference's default change-type rule).
    instance.tick(nullptr, 0.1f);
    CHECK(log->entries.size() == 2);
    CHECK(instance.active_states().size() == 2);

    // Stop tears the tree down leaf-first.
    instance.stop(nullptr);
    CHECK(log->entries.size() == 4);
    CHECK(log->entries[2] == "done:exit");
    CHECK(log->entries[3] == "root:exit");
    CHECK(!instance.is_running());
    CHECK(instance.run_status() == TaskStatus::Stopped);

    // A stopped tree refuses ticks.
    instance.tick(nullptr, 0.1f);
    CHECK(log->entries.size() == 4);
}

TEST_CASE(trellis_completion_transition_highest_priority_wins) {
    auto log = std::make_shared<StepLog>();
    Tree tree;

    // Root's task fails while its child succeeds; both carry completion
    // transitions to different targets at different priorities.
    State root;
    root.tasks.push_back(tree.step("root", log, TaskStatus::Failed));
    root.behavior = SelectionBehavior::TrySelectChildrenInOrder;
    root.children.push_back(1);
    root.children.push_back(2);
    Transition root_low;
    root_low.target_state = kCompleteSucceeded;
    root_low.trigger = TransitionTrigger::OnStateFailed;
    root_low.priority = TransitionPriority::Low;
    root.transitions.push_back(root_low);
    tree.add_state(std::move(root));

    State child;
    child.tasks.push_back(tree.step("child", log, TaskStatus::Succeeded));
    Transition child_high;
    child_high.target_state = 2;
    child_high.trigger = TransitionTrigger::OnStateSucceeded;
    child_high.priority = TransitionPriority::High;
    child.transitions.push_back(child_high);
    tree.add_state(std::move(child));

    State other;
    other.tasks.push_back(tree.step("other", log));
    tree.add_state(std::move(other));
    CHECK(tree.valid());

    TrellisInstance instance(tree.asset, 3);
    instance.start(nullptr);
    CHECK(instance.active_states().size() == 2);
    instance.tick(nullptr, 0.1f);
    // The High completion transition from the child wins over the root's Low
    // one: the tree re-plans to state 2 with the common prefix kept.
    CHECK(instance.is_running());
    CHECK(instance.active_states().size() == 2);
    CHECK(instance.active_states()[0] == 0);
    CHECK(instance.active_states()[1] == 2);
    CHECK(instance.run_status() == TaskStatus::Running);
}

TEST_CASE(trellis_enter_condition_skips_state_during_selection) {
    auto log = std::make_shared<StepLog>();
    Tree tree;

    State root;
    root.tasks.push_back(tree.step("root", log));
    root.behavior = SelectionBehavior::TrySelectChildrenInOrder;
    root.children.push_back(1);
    root.children.push_back(2);
    tree.add_state(std::move(root));

    State blocked;
    blocked.enter_conditions.push_back(tree.condition<AlwaysFalse>());
    blocked.tasks.push_back(tree.step("blocked", log));
    tree.add_state(std::move(blocked));

    State open;
    open.tasks.push_back(tree.step("open", log));
    tree.add_state(std::move(open));
    CHECK(tree.valid());

    TrellisInstance instance(tree.asset, 5);
    instance.start(nullptr);
    CHECK(instance.active_states().size() == 2);
    CHECK(instance.active_states()[1] == 2); // the blocked child was skipped.
    CHECK(log->entries.size() == 2);
    CHECK(log->entries[0] == "root:enter");
    CHECK(log->entries[1] == "open:enter");
}

TEST_CASE(trellis_delayed_transition_fires_after_the_delay) {
    auto log = std::make_shared<StepLog>();
    Tree tree;

    State root;
    root.tasks.push_back(tree.step("root", log));
    Transition delayed;
    delayed.target_state = 1;
    delayed.delay = 0.5f;
    root.transitions.push_back(delayed);
    tree.add_state(std::move(root));

    State next;
    next.tasks.push_back(tree.step("next", log));
    tree.add_state(std::move(next));
    CHECK(tree.valid());

    TrellisInstance instance(tree.asset, 7);
    instance.start(nullptr);
    instance.tick(nullptr, 0.2f); // arms at the end of this tick (0.5 left)
    CHECK(instance.active_states().size() == 1);
    instance.tick(nullptr, 0.2f);
    CHECK(instance.active_states().size() == 1); // 0.2 of 0.5 elapsed
    instance.tick(nullptr, 0.2f);
    CHECK(instance.active_states().size() == 1); // 0.4 of 0.5 elapsed
    instance.tick(nullptr, 0.2f);
    // 0.6 elapsed since the arm: the delayed transition fires.
    CHECK(instance.active_states().size() == 2);
    CHECK(instance.active_states()[1] == 1);
    CHECK(log->entries[log->entries.size() - 1] == "next:enter");
}

TEST_CASE(trellis_delayed_transition_arms_once_and_ignores_re_trigger) {
    bool gate = true;
    auto log = std::make_shared<StepLog>();
    Tree tree;

    State root;
    root.tasks.push_back(tree.step("root", log));
    Transition delayed;
    delayed.target_state = 1;
    delayed.delay = 0.5f;
    delayed.conditions.push_back(tree.condition<GatedCondition>(&gate));
    root.transitions.push_back(delayed);
    tree.add_state(std::move(root));

    State next;
    next.tasks.push_back(tree.step("next", log));
    tree.add_state(std::move(next));
    CHECK(tree.valid());

    TrellisInstance instance(tree.asset, 9);
    instance.start(nullptr);
    instance.tick(nullptr, 0.1f); // conditions pass: the transition arms
    gate = false;
    instance.tick(nullptr, 0.1f); // re-triggering during the delay is ignored
    instance.tick(nullptr, 0.4f); // 0.6 total: the armed transition fires
    CHECK(instance.active_states().size() == 2);
    CHECK(instance.active_states()[1] == 1);
    CHECK(log->entries[log->entries.size() - 1] == "next:enter");
}

TEST_CASE(trellis_any_and_all_completion_controls) {
    auto log_a = std::make_shared<StepLog>();
    Tree any_tree;
    {
        State root;
        root.completion = CompletionControl::Any;
        root.tasks.push_back(any_tree.step("t1", log_a, TaskStatus::Running));
        root.tasks.push_back(any_tree.step("t2", log_a, TaskStatus::Succeeded));
        root.transitions.push_back(completed_transition(kCompleteSucceeded));
        any_tree.add_state(std::move(root));
    }
    CHECK(any_tree.valid());

    TrellisInstance any_instance(any_tree.asset, 11);
    any_instance.start(nullptr);
    any_instance.tick(nullptr, 0.1f);
    // Any: the first non-Running task completes the state.
    CHECK(!any_instance.is_running());
    CHECK(any_instance.run_status() == TaskStatus::Succeeded);

    auto log_b = std::make_shared<StepLog>();
    Tree all_tree;
    {
        State root;
        root.completion = CompletionControl::All;
        root.tasks.push_back(all_tree.step("a1", log_b, TaskStatus::Succeeded));
        root.tasks.push_back(all_tree.step("a2", log_b, TaskStatus::Running));
        root.transitions.push_back(completed_transition(kCompleteSucceeded));
        all_tree.add_state(std::move(root));
    }
    CHECK(all_tree.valid());

    TrellisInstance all_instance(all_tree.asset, 13);
    all_instance.start(nullptr);
    all_instance.tick(nullptr, 0.1f);
    // All: a still-running task keeps the state running.
    CHECK(all_instance.is_running());
    all_instance.tick(nullptr, 0.1f);
    CHECK(all_instance.is_running());
}

TEST_CASE(trellis_failed_task_stops_later_tasks_in_the_state) {
    auto log = std::make_shared<StepLog>();
    Tree tree;

    State root;
    root.tasks.push_back(tree.step("first", log, TaskStatus::Failed, TaskStatus::Running, true));
    root.tasks.push_back(tree.step("second", log, TaskStatus::Running, TaskStatus::Running, true));
    root.transitions.push_back(Transition{});
    root.transitions[0].target_state = kCompleteFailed;
    root.transitions[0].trigger = TransitionTrigger::OnStateFailed;
    tree.add_state(std::move(root));
    CHECK(tree.valid());

    TrellisInstance instance(tree.asset, 15);
    instance.start(nullptr);
    instance.tick(nullptr, 0.1f);
    // Enter order, the first task's tick, then reverse-order exit of the tasks
    // that were entered.
    CHECK(log->entries.size() == 5);
    CHECK(log->entries[0] == "first:enter");
    CHECK(log->entries[1] == "second:enter");
    CHECK(log->entries[2] == "first:tick");
    CHECK(log->entries[3] == "second:exit"); // reverse order, but only entered tasks
    CHECK(log->entries[4] == "first:exit");
    CHECK(instance.run_status() == TaskStatus::Failed);
    CHECK(!instance.is_running());
}

TEST_CASE(trellis_deferred_stop_from_the_start_phase) {
    auto log = std::make_shared<StepLog>();
    Tree tree;
    State root;
    root.tasks.push_back(tree.custom<StopOnEnterTask>());
    root.tasks.push_back(tree.step("after", log));
    tree.add_state(std::move(root));
    CHECK(tree.valid());

    TrellisInstance instance(tree.asset, 17);
    StopOnEnterTask::stop_target = &instance;
    instance.start(nullptr);
    StopOnEnterTask::stop_target = nullptr;

    // The stop requested during the start phase was deferred and applied at the
    // end of it: stopped, not running.
    CHECK(!instance.is_running());
    CHECK(instance.run_status() == TaskStatus::Stopped);
    CHECK(log->entries[0] == "after:enter");
    CHECK(log->entries[log->entries.size() - 1] == "after:exit");
}

TEST_CASE(trellis_seeded_random_selection_is_deterministic) {
    auto log = std::make_shared<StepLog>();
    Tree tree;

    // Root first (index 0), children 1..4.
    State root;
    root.tasks.push_back(tree.step("root", log));
    root.behavior = SelectionBehavior::TrySelectChildrenAtRandom;
    tree.add_state(std::move(root));
    for (u32 index = 0; index < 4; ++index) {
        State child;
        child.tasks.push_back(tree.step("child" + std::to_string(index), log));
        tree.add_state(std::move(child));
    }
    tree.asset.states[0].children.push_back(1);
    tree.asset.states[0].children.push_back(2);
    tree.asset.states[0].children.push_back(3);
    tree.asset.states[0].children.push_back(4);
    CHECK(tree.valid());

    // The same seed replays the same path, run after run.
    u32 first_pick = 0;
    for (u32 run = 0; run < 16; ++run) {
        TrellisInstance instance(tree.asset, 0x1234);
        instance.start(nullptr);
        const u32 picked = instance.active_states()[1];
        if (run == 0) {
            first_pick = picked;
        }
        CHECK(picked == first_pick);
    }
    // Different seeds differ somewhere across a spread.
    bool varied = false;
    for (u32 seed = 1; seed < 24 && !varied; ++seed) {
        TrellisInstance instance(tree.asset, seed);
        instance.start(nullptr);
        if (instance.active_states()[1] != first_pick) {
            varied = true;
        }
    }
    CHECK(varied);
}

TEST_CASE(trellis_event_transitions_consume_on_fire) {
    auto log = std::make_shared<StepLog>();
    Tree tree;

    State root;
    root.tasks.push_back(tree.step("root", log, TaskStatus::Running, TaskStatus::Running, true));
    Transition on_event;
    on_event.target_state = 1;
    on_event.trigger = TransitionTrigger::OnEvent;
    on_event.event_tag = 42;
    root.transitions.push_back(on_event);
    tree.add_state(std::move(root));

    State target;
    target.tasks.push_back(tree.step("target", log));
    tree.add_state(std::move(target));
    CHECK(tree.valid());

    TrellisInstance instance(tree.asset, 19);
    instance.start(nullptr);
    instance.tick(nullptr, 0.1f);
    CHECK(instance.active_states().size() == 1);

    // A different tag is not consumed.
    instance.send_event(7);
    instance.tick(nullptr, 0.1f);
    CHECK(instance.active_states().size() == 1);

    instance.send_event(42);
    instance.tick(nullptr, 0.1f);
    CHECK(instance.active_states().size() == 2);
    CHECK(instance.active_states()[1] == 1);

    // The event was consumed: a further tick without a new event stays put.
    instance.tick(nullptr, 0.1f);
    CHECK(instance.active_states().size() == 2);
}

TEST_CASE(trellis_equal_priority_takes_the_authored_first) {
    auto log = std::make_shared<StepLog>();
    Tree tree;

    State root;
    root.tasks.push_back(tree.step("root", log));
    Transition first;
    first.target_state = 1;
    first.priority = TransitionPriority::High;
    Transition second;
    second.target_state = 2;
    second.priority = TransitionPriority::High;
    Transition low;
    low.target_state = 3;
    low.priority = TransitionPriority::Low;
    root.transitions.push_back(first);
    root.transitions.push_back(second);
    root.transitions.push_back(low);
    tree.add_state(std::move(root));

    for (u32 index = 1; index <= 3; ++index) {
        State child;
        child.tasks.push_back(tree.step("c" + std::to_string(index), log));
        tree.add_state(std::move(child));
    }
    CHECK(tree.valid());

    TrellisInstance instance(tree.asset, 21);
    instance.start(nullptr);
    instance.tick(nullptr, 0.1f);
    // The first authored transition at the top priority wins: the leaf becomes
    // state 1, with the common prefix kept.
    CHECK(instance.active_states().size() == 2);
    CHECK(instance.active_states()[1] == 1);
}

TEST_CASE(trellis_empty_state_completes_succeeded) {
    auto log = std::make_shared<StepLog>();
    Tree tree;

    State root;
    root.tasks.push_back(tree.step("root", log, TaskStatus::Succeeded));
    root.behavior = SelectionBehavior::TrySelectChildrenInOrder;
    root.children.push_back(1);
    root.transitions.push_back(completed_transition(1));
    tree.add_state(std::move(root));

    State empty_state;
    empty_state.transitions.push_back(Transition{});
    empty_state.transitions[0].target_state = kCompleteSucceeded;
    empty_state.transitions[0].trigger = TransitionTrigger::OnStateSucceeded;
    tree.add_state(std::move(empty_state));
    CHECK(tree.valid());

    TrellisInstance instance(tree.asset, 23);
    instance.start(nullptr);
    // The root selects its only child during start, so the empty state is
    // active from the beginning.
    CHECK(instance.active_states().size() == 2);
    CHECK(instance.active_states()[1] == 1);
    instance.tick(nullptr, 0.1f);
    // A state with no tasks completes as Succeeded, and the tree finishes on
    // its completion transition.
    CHECK(!instance.is_running());
    CHECK(instance.run_status() == TaskStatus::Succeeded);
    CHECK(instance.active_states().empty());
}

TEST_CASE(trellis_completion_sentinel_finishes_tree) {
    auto log = std::make_shared<StepLog>();
    Tree tree;

    State root;
    root.tasks.push_back(tree.step("root", log, TaskStatus::Succeeded));
    root.transitions.push_back(completed_transition(kCompleteSucceeded));
    tree.add_state(std::move(root));
    CHECK(tree.valid());

    TrellisInstance instance(tree.asset, 25);
    instance.start(nullptr);
    instance.tick(nullptr, 0.1f);
    CHECK(!instance.is_running());
    CHECK(instance.run_status() == TaskStatus::Succeeded);
    CHECK(instance.active_states().empty());
    // The state was torn down: exit ran.
    CHECK(log->entries[log->entries.size() - 1] == "root:exit");
}

TEST_CASE(trellis_forced_transition_skips_conditions) {
    auto log = std::make_shared<StepLog>();
    Tree tree;

    State root;
    root.tasks.push_back(tree.step("root", log));
    Transition blocked;
    blocked.target_state = 1;
    blocked.conditions.push_back(tree.condition<AlwaysFalse>());
    root.transitions.push_back(blocked);
    tree.add_state(std::move(root));

    State target;
    target.tasks.push_back(tree.step("target", log));
    tree.add_state(std::move(target));
    CHECK(tree.valid());

    TrellisInstance instance(tree.asset, 27);
    instance.start(nullptr);
    instance.tick(nullptr, 0.1f);
    CHECK(instance.active_states().size() == 1); // the condition blocks the transition.

    instance.request_transition(1);
    instance.tick(nullptr, 0.1f);
    // The forced transition ignores it: the leaf becomes state 1.
    CHECK(instance.active_states().size() == 2);
    CHECK(instance.active_states()[1] == 1);

    instance.request_transition(99); // does not exist: logged and ignored.
    instance.tick(nullptr, 0.1f);
    CHECK(instance.active_states().size() == 2);
}

TEST_CASE(trellis_reentrancy_guard) {
    auto log = std::make_shared<StepLog>();
    Tree tree;
    tree.tasks.push_back(std::make_unique<ReentrantTickTask>());
    ReentrantTickTask::log = log;

    State root;
    root.tasks.push_back(tree.tasks.back().get());
    tree.add_state(std::move(root));
    CHECK(tree.valid());

    TrellisInstance instance(tree.asset, 29);
    ReentrantTickTask::tick_target = &instance;
    instance.start(nullptr);
    instance.tick(nullptr, 0.1f);
    ReentrantTickTask::tick_target = nullptr;
    CHECK(log->entries.size() == 1);
    CHECK(log->entries[0] == "reentrant:tick");
    CHECK(instance.is_running());
    CHECK(instance.phase() == RunPhase::Idle); // the phase closed cleanly.
}

TEST_CASE(trellis_two_instances_share_no_mutable_state) {
    auto log = std::make_shared<StepLog>();
    Tree tree;

    State root;
    root.tasks.push_back(tree.step("root", log, TaskStatus::Running, TaskStatus::Running, true));
    root.children.push_back(1);
    root.behavior = SelectionBehavior::TrySelectChildrenInOrder;
    tree.add_state(std::move(root));
    State child;
    child.tasks.push_back(tree.step("child", log, TaskStatus::Running, TaskStatus::Running, true));
    tree.add_state(std::move(child));
    CHECK(tree.valid());

    TrellisInstance first(tree.asset, 31);
    TrellisInstance second(tree.asset, 33);
    first.start(nullptr);
    second.start(nullptr);

    const usize first_before = log->entries.size();
    first.tick(nullptr, 0.1f);
    const usize first_after = log->entries.size();
    CHECK(first_after > first_before); // only the first instance ticked.
    CHECK(log->entries[first_after - 1] == "child:tick");

    // The second instance is independently running and can be stopped cleanly
    // (leaf-first exits).
    CHECK(second.is_running());
    second.stop(nullptr);
    CHECK(log->entries.size() >= 2);
    CHECK(log->entries[log->entries.size() - 2] == "child:exit");
    CHECK(log->entries[log->entries.size() - 1] == "root:exit");
    first.stop(nullptr);
}

TEST_CASE(trellis_evaluators_run_start_to_stop_once) {
    auto log = std::make_shared<StepLog>();
    Tree tree;
    tree.evaluator_node<CountingEvaluator>(log);

    State root;
    root.tasks.push_back(tree.step("root", log, TaskStatus::Succeeded));
    root.transitions.push_back(completed_transition(kCompleteSucceeded));
    tree.add_state(std::move(root));
    CHECK(tree.valid());

    TrellisInstance instance(tree.asset, 35);
    instance.start(nullptr);
    // Evaluators start and run one untimed tick before the first selection.
    CHECK(log->entries[0] == "eval:start");
    CHECK(log->entries[1] == "eval:tick");
    CHECK(log->entries[2] == "root:enter");
    instance.tick(nullptr, 0.1f);
    CHECK(!instance.is_running());
    CHECK(log->entries[log->entries.size() - 1] == "eval:stop");
}

TEST_CASE(trellis_asset_validation_rejects_broken_trees) {
    {
        TrellisAsset empty;
        CHECK(!empty.validate());
    }
    {
        Tree dangling;
        State root;
        root.tasks.push_back(dangling.step("root", std::make_shared<StepLog>()));
        Transition bad;
        bad.target_state = 7; // no such state
        root.transitions.push_back(bad);
        dangling.add_state(std::move(root));
        CHECK(!dangling.valid());
    }
    {
        Tree cycle;
        State a;
        State b;
        a.children.push_back(1);
        b.children.push_back(0);
        a.tasks.push_back(cycle.step("a", std::make_shared<StepLog>()));
        b.tasks.push_back(cycle.step("b", std::make_shared<StepLog>()));
        cycle.add_state(std::move(a));
        cycle.add_state(std::move(b));
        CHECK(!cycle.valid());
    }
    {
        // Root first, then kMaxActiveDepth + 1 children: over the child cap.
        Tree wide;
        State root;
        wide.add_state(std::move(root));
        for (u32 index = 0; index <= kMaxActiveDepth; ++index) {
            State leaf;
            leaf.tasks.push_back(wide.step("leaf", std::make_shared<StepLog>()));
            wide.add_state(std::move(leaf));
        }
        wide.asset.states[0].children.push_back(1);
        for (u32 index = 2; index <= wide.asset.states.size(); ++index) {
            wide.asset.states[0].children.push_back(index);
        }
        wide.asset.states[0].tasks.push_back(wide.step("wide", std::make_shared<StepLog>()));
        CHECK(!wide.valid());
    }
}

// ---------------------------------------------------------------------------
// Opt-in completion-transition decision fixes.
// These six cases extend the existing 18; every legacy case above runs with the
// gate OFF because the guard resets it on entry and exit.
// ---------------------------------------------------------------------------

TEST_CASE(trellis_gate_no_tickable_task_completes_on_same_tick) {
    CompletionGateGuard guard(true);
    g_completion_observer_calls = 0;
    set_completion_decision_observer(&count_completion_decision);

    EnterOnlyTree fixture;
    CHECK(fixture.tree.valid());
    TrellisInstance instance(fixture.tree.asset, 41);
    instance.start(nullptr);
    CHECK(instance.active_states().back() == 0);
    CHECK(instance.is_running());

    instance.tick(nullptr, 0.1f);
    // The state has no enabled tickable task, so it is terminal Succeeded on
    // this tick and OnStateSucceeded is evaluated in the same tick.
    CHECK(instance.active_states().back() == 1);
    CHECK(instance.run_status() == TaskStatus::Running);
    CHECK(completion_decision_stats().terminal_no_task_decisions == 1);
    CHECK(completion_decision_stats().completion_transitions_evaluated == 1);
}

TEST_CASE(trellis_gate_completion_transition_fires_once_across_three_ticks) {
    CompletionGateGuard guard(true);
    g_completion_observer_calls = 0;
    set_completion_decision_observer(&count_completion_decision);

    EnterOnlyTree fixture;
    TrellisInstance instance(fixture.tree.asset, 43);
    instance.start(nullptr);
    instance.tick(nullptr, 0.1f);
    // One enter of the target == one transition fire, and it happened on tick 0.
    usize transition_fire_count = count_entry(fixture.log, "target:enter");
    CHECK(transition_fire_count == 1);
    for (u32 tick = 1; tick < 3; ++tick) {
        instance.tick(nullptr, 0.1f);
        transition_fire_count = count_entry(fixture.log, "target:enter");
        CHECK(transition_fire_count == 1);
        CHECK(instance.run_status() == TaskStatus::Running);
    }
    // The latch holds across later ticks; the observer fires only once.
    CHECK(transition_fire_count == 1);
    CHECK(g_completion_observer_calls == 1);
    CHECK(completion_decision_stats().terminal_no_task_decisions == 3);
    CHECK(completion_decision_stats().completion_transitions_evaluated == 3);
}

TEST_CASE(trellis_gate_all_vs_any_with_failed_enter_task) {
    // Any: the tickable task succeeds, the failed-enter task's slot is null
    // under the gate, and the completion transition fires on this tick.
    {
        CompletionGateGuard guard(true);
        auto log = std::make_shared<StepLog>();
        Tree tree;
        State root;
        root.completion = CompletionControl::Any;
        root.tasks.push_back(tree.step("good", log, TaskStatus::Succeeded));
        root.tasks.push_back(tree.custom<FailEnterTask>(log));
        Transition on_succeeded;
        on_succeeded.target_state = kCompleteSucceeded;
        on_succeeded.trigger = TransitionTrigger::OnStateSucceeded;
        root.transitions.push_back(on_succeeded);
        tree.add_state(std::move(root));
        CHECK(tree.valid());

        TrellisInstance instance(tree.asset, 47);
        instance.start(nullptr);
        instance.tick(nullptr, 0.1f);
        CHECK(instance.run_status() == TaskStatus::Succeeded);
        CHECK(count_entry(log, "bad:exit") == 0); // never started, never exited
        CHECK(completion_decision_stats().completion_transitions_evaluated == 1);
        CHECK(completion_decision_stats().terminal_no_task_decisions == 0);
    }
    // All: the same null slot keeps the state Running; no completion fires.
    {
        CompletionGateGuard guard(true);
        auto log = std::make_shared<StepLog>();
        Tree tree;
        State root;
        root.completion = CompletionControl::All;
        root.tasks.push_back(tree.step("good", log, TaskStatus::Succeeded));
        root.tasks.push_back(tree.custom<FailEnterTask>(log));
        Transition on_succeeded;
        on_succeeded.target_state = kCompleteSucceeded;
        on_succeeded.trigger = TransitionTrigger::OnStateSucceeded;
        root.transitions.push_back(on_succeeded);
        tree.add_state(std::move(root));
        CHECK(tree.valid());

        TrellisInstance instance(tree.asset, 49);
        instance.start(nullptr);
        instance.tick(nullptr, 0.1f);
        CHECK(instance.run_status() == TaskStatus::Running);
        CHECK(instance.active_states().size() == 1);
        CHECK(completion_decision_stats().completion_transitions_evaluated == 0);
        CHECK(completion_decision_stats().terminal_no_task_decisions == 0);
    }
    // Every task failed to enter: no usable slot remains, so the tick is
    // terminal Failed and OnStateFailed fires on this tick.
    {
        CompletionGateGuard guard(true);
        auto log = std::make_shared<StepLog>();
        Tree tree;
        State root;
        root.tasks.push_back(tree.custom<FailEnterTask>(log));
        Transition on_failed;
        on_failed.target_state = kCompleteFailed;
        on_failed.trigger = TransitionTrigger::OnStateFailed;
        root.transitions.push_back(on_failed);
        tree.add_state(std::move(root));
        CHECK(tree.valid());

        TrellisInstance instance(tree.asset, 53);
        instance.start(nullptr);
        instance.tick(nullptr, 0.1f);
        CHECK(instance.run_status() == TaskStatus::Failed);
        CHECK(completion_decision_stats().terminal_no_task_decisions == 1);
        CHECK(completion_decision_stats().completion_transitions_evaluated == 1);
    }
}

TEST_CASE(trellis_gate_completion_scan_stops_at_bottom_frame) {
    struct Outcome {
        TaskStatus status;
        i32 child_tests;
        i32 parent_tests;
    };
    auto drive = [](TransitionPriority child_priority, TransitionPriority parent_priority) -> Outcome {
        CompletionGateGuard guard(true);
        auto log = std::make_shared<StepLog>();
        auto child_tests = std::make_shared<i32>(0);
        auto parent_tests = std::make_shared<i32>(0);
        Tree tree;
        State root;
        root.tasks.push_back(tree.step("root", log, TaskStatus::Succeeded));
        root.behavior = SelectionBehavior::TrySelectChildrenInOrder;
        root.children.push_back(1);
        Transition parent_low;
        parent_low.target_state = kCompleteSucceeded;
        parent_low.trigger = TransitionTrigger::OnStateCompleted;
        parent_low.priority = parent_priority;
        parent_low.conditions.push_back(tree.condition<CountingCondition>(parent_tests));
        root.transitions.push_back(parent_low);
        tree.add_state(std::move(root));

        State child;
        child.tasks.push_back(tree.step("child", log, TaskStatus::Succeeded));
        Transition child_high;
        child_high.target_state = kCompleteFailed;
        child_high.trigger = TransitionTrigger::OnStateSucceeded;
        child_high.priority = child_priority;
        child_high.conditions.push_back(tree.condition<CountingCondition>(child_tests));
        child.transitions.push_back(child_high);
        tree.add_state(std::move(child));
        CHECK(tree.valid());

        TrellisInstance instance(tree.asset, 51);
        instance.start(nullptr);
        CHECK(instance.active_states().size() == 2);
        instance.tick(nullptr, 0.1f);
        // One condition evaluated (the child's) and the parent frame skipped.
        CHECK(completion_decision_stats().completion_transitions_evaluated == 1);
        CHECK(completion_decision_stats().parent_scans_skipped == 1);
        return Outcome{instance.run_status(), *child_tests, *parent_tests};
    };

    const Outcome high_child = drive(TransitionPriority::High, TransitionPriority::Low);
    CHECK(high_child.child_tests == 1);
    CHECK(high_child.parent_tests == 0);
    CHECK(high_child.status == TaskStatus::Failed); // the child transition won

    // The bottom frame wins even when the parent has the higher legacy priority.
    const Outcome low_child = drive(TransitionPriority::Low, TransitionPriority::High);
    CHECK(low_child.child_tests == 1);
    CHECK(low_child.parent_tests == 0);
    CHECK(low_child.status == TaskStatus::Failed);
}

TEST_CASE(trellis_gate_off_parity_and_zero_counters) {
    CompletionGateGuard guard(false);
    g_completion_observer_calls = 0;
    set_completion_decision_observer(&count_completion_decision);

    // The legacy "only disabled tasks" hole is preserved byte-for-byte.
    {
        EnterOnlyTree fixture;
        TrellisInstance instance(fixture.tree.asset, 59);
        instance.start(nullptr);
        for (u32 tick = 0; tick < 3; ++tick) {
            instance.tick(nullptr, 0.1f);
            CHECK(instance.active_states().back() == 0);
            CHECK(instance.is_running());
        }
    }
    // Ordinary completion still fires exactly as before.
    {
        auto log = std::make_shared<StepLog>();
        Tree tree;
        State root;
        root.tasks.push_back(tree.step("root", log, TaskStatus::Succeeded));
        root.transitions.push_back(completed_transition(kCompleteSucceeded));
        tree.add_state(std::move(root));
        CHECK(tree.valid());
        TrellisInstance instance(tree.asset, 61);
        instance.start(nullptr);
        instance.tick(nullptr, 0.1f);
        CHECK(instance.run_status() == TaskStatus::Succeeded);
    }
    const CompletionDecisionStats stats = completion_decision_stats();
    CHECK(stats.completion_transitions_evaluated == 0);
    CHECK(stats.terminal_no_task_decisions == 0);
    CHECK(stats.parent_scans_skipped == 0);
    CHECK(!completion_decision_observer_fired());
    CHECK(g_completion_observer_calls == 0);
}

TEST_CASE(trellis_gate_completion_onto_active_path_is_idempotent) {
    CompletionGateGuard guard(true);
    EnterOnlyTree fixture;
    TrellisInstance instance(fixture.tree.asset, 67);
    instance.start(nullptr);
    instance.tick(nullptr, 0.1f);
    const usize entries_after_fire = fixture.log->entries.size();
    CHECK(entries_after_fire == 2); // root:enter, target:enter
    CHECK(count_entry(fixture.log, "target:enter") == 1);

    // The root still decides Succeeded on later ticks, but re-offering the
    // same target path is a no-op: no duplicate enter or exit entries.
    for (u32 tick = 0; tick < 2; ++tick) {
        instance.tick(nullptr, 0.1f);
        CHECK(fixture.log->entries.size() == entries_after_fire);
        CHECK(instance.active_states().size() == 2);
        CHECK(instance.active_states().back() == 1);
    }
    CHECK(count_entry(fixture.log, "target:enter") == 1);
    CHECK(count_entry(fixture.log, "target:exit") == 0);
    CHECK(instance.run_status() == TaskStatus::Running);
}

} // namespace test_trellis

// ==== keystone (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_keystone {


namespace {

using namespace whale;
using namespace whale::keystone;

// A three-slot definition: slot 0 is plain, slot 1 carries a local tag and a
// local user query, slot 2 carries a different behavior key.
Definition make_definition() {
    Definition definition;
    definition.bounds_extent = Vec3{1.0f, 1.0f, 1.0f};
    definition.tags.push_back("work");

    SlotDefinition plain;
    plain.offset = Vec3{0.0f, 0.0f, 0.0f};
    plain.behavior_keys.push_back("sit");
    definition.slots.push_back(plain);

    SlotDefinition corner;
    corner.offset = Vec3{2.0f, 0.0f, 0.0f};
    corner.tags.push_back("corner");
    corner.user_query.require_all.push_back("skilled");
    corner.behavior_keys.push_back("use_console");
    definition.slots.push_back(corner);

    SlotDefinition shelf;
    shelf.offset = Vec3{-2.0f, 0.0f, 0.0f};
    shelf.behavior_keys.push_back("sit");
    shelf.behavior_keys.push_back("rest");
    definition.slots.push_back(shelf);
    return definition;
}

// The fixture's slot 1 carries a slot-level user query requiring "skilled", so
// a requester that wants the whole fixture to match carries that tag. An empty
// query is permissive everywhere, but a non-empty slot query still runs against
// the request's tags (the reference contract).
SlotQuery default_query() {
    SlotQuery query;
    query.user_tags.push_back("skilled");
    return query;
}

SlotQuery query_requiring(std::string tag) {
    SlotQuery query;
    query.activity_requirements.require_all.push_back(std::move(tag));
    query.user_tags.push_back("skilled");
    return query;
}

SlotHandle first_slot(ObjectId id) {
    return SlotHandle{id, 0};
}

u32 count_free(KeystoneRegistry& registry) {
    return static_cast<u32>(registry.find_all(default_query()).size());
}

} // namespace

TEST_CASE(keystone_register_and_find_returns_every_slot) {
    KeystoneRegistry registry;
    const Definition definition = make_definition();
    const ObjectId first = registry.register_object(definition, Vec3{0.0f, 0.0f, 0.0f});
    const ObjectId second = registry.register_object(definition, Vec3{10.0f, 0.0f, 0.0f});
    CHECK(first != kInvalidObjectId);
    CHECK(second != kInvalidObjectId);
    CHECK(registry.object_count() == 2);

    const Array<SlotHandle> found = registry.find_all(default_query());
    // Every slot of every object, sorted by (object id, slot index).
    CHECK(found.size() == 6);
    CHECK(found[0].object == first);
    CHECK(found[0].slot_index == 0);
    CHECK(found[1].slot_index == 1);
    CHECK(found[2].slot_index == 2);
    CHECK(found[3].object == second);
    CHECK(found[3].slot_index == 0);

    // Slot positions are the object position plus the slot offset.
    const Vec3 corner = registry.slot_position(SlotHandle{first, 1});
    CHECK_NEAR(corner.x, 2.0f, 1e-6f);
    CHECK_NEAR(corner.y, 0.0f, 1e-6f);
    const Vec3 shelf = registry.slot_position(SlotHandle{second, 2});
    CHECK_NEAR(shelf.x, 8.0f, 1e-6f);
}

TEST_CASE(keystone_claim_and_release_changes_availability) {
    KeystoneRegistry registry;
    const ObjectId id = registry.register_object(make_definition(), Vec3{0.0f, 0.0f, 0.0f});
    CHECK(count_free(registry) == 3);

    const SlotHandle handle = first_slot(id);
    const ClaimHandle claim = registry.claim(handle, ClaimPriority::Normal);
    CHECK(claim.is_valid());
    CHECK(count_free(registry) == 2);
    CHECK(registry.slot_state(handle).value() == SlotState::Claimed);

    // A second user is handed a different slot: the next matching slot.
    const Array<SlotHandle> available = registry.find_all(default_query());
    CHECK(available.size() == 2);
    const ClaimHandle second_claim = registry.claim(available[0], ClaimPriority::Normal);
    CHECK(second_claim.is_valid());
    CHECK(second_claim.slot_index != claim.slot_index);

    CHECK(registry.release(claim));
    // One claim is still outstanding, so only two slots stay available.
    CHECK(count_free(registry) == 2);
    CHECK(registry.release(second_claim));
    CHECK(count_free(registry) == 3);
    // Releasing a free slot is a hard error that changes nothing.
    CHECK(!registry.release(claim));
    CHECK(registry.slot_state(handle).value() == SlotState::Free);
}

TEST_CASE(keystone_same_priority_double_claim_fails) {
    KeystoneRegistry registry;
    const ObjectId id = registry.register_object(make_definition(), Vec3{0.0f, 0.0f, 0.0f});
    const SlotHandle handle{id, 0};
    const ClaimHandle first = registry.claim(handle, ClaimPriority::Normal);
    CHECK(first.is_valid());
    const ClaimHandle second = registry.claim(handle, ClaimPriority::Normal);
    CHECK(!second.is_valid());
    CHECK(registry.is_claim_valid(first));
    // None can never preempt, not even an invisible claim.
    CHECK(!registry.claim(handle, ClaimPriority::None).is_valid());
}

TEST_CASE(keystone_override_claim_aborts_the_previous_claim) {
    KeystoneRegistry registry;
    const ObjectId id = registry.register_object(make_definition(), Vec3{0.0f, 0.0f, 0.0f});
    const SlotHandle handle{id, 0};

    const ClaimHandle normal = registry.claim(handle, ClaimPriority::Normal);
    CHECK(normal.is_valid());

    // A lower priority cannot preempt.
    CHECK(!registry.claim(handle, ClaimPriority::Low).is_valid());
    CHECK(registry.is_claim_valid(normal));

    // A strictly higher priority can, and the aborted claim's callback fires
    // with the pre-release state.
    SlotState observed = SlotState::Free;
    bool fired = false;
    CHECK(registry.install_invalidation_callback(normal, [&](const ClaimHandle& handle_arg,
                                                            SlotState previous_state) {
        fired = true;
        observed = previous_state;
        CHECK(handle_arg == normal);
    }));
    const ClaimHandle override_claim = registry.claim(handle, ClaimPriority::High);
    CHECK(override_claim.is_valid());
    CHECK(fired);
    CHECK(observed == SlotState::Claimed);
    CHECK(!registry.is_claim_valid(normal));
    CHECK(registry.is_claim_valid(override_claim));

    // Foreign release fails and changes nothing.
    CHECK(!registry.release(normal));
    CHECK(registry.slot_state(handle).value() == SlotState::Claimed);
    CHECK(registry.release(override_claim));
}

TEST_CASE(keystone_find_claim_priority_gate) {
    KeystoneRegistry registry;
    const ObjectId id = registry.register_object(make_definition(), Vec3{0.0f, 0.0f, 0.0f});
    const SlotHandle handle{id, 0};
    const ClaimHandle claim = registry.claim(handle, ClaimPriority::Normal);
    CHECK(claim.is_valid());

    SlotQuery normal_filter = default_query();
    normal_filter.claim_priority = ClaimPriority::Normal;
    const Array<SlotHandle> normal_found = registry.find_all(normal_filter);
    CHECK(normal_found.size() == 2);
    for (const SlotHandle& entry : normal_found) {
        CHECK(entry != handle);
    }

    // A responder asking with a higher priority sees the claimed slot too.
    SlotQuery high_filter = default_query();
    high_filter.claim_priority = ClaimPriority::High;
    CHECK(registry.find_all(high_filter).size() == 3);
}

TEST_CASE(keystone_occupy_ends_preemption) {
    KeystoneRegistry registry;
    const ObjectId id = registry.register_object(make_definition(), Vec3{0.0f, 0.0f, 0.0f});
    const SlotHandle handle{id, 0};
    const ClaimHandle claim = registry.claim(handle, ClaimPriority::Normal);
    CHECK(claim.is_valid());
    CHECK(registry.occupy(claim));
    CHECK(registry.slot_state(handle).value() == SlotState::Occupied);

    // Even the highest priority cannot take an occupied slot.
    CHECK(!registry.claim(handle, ClaimPriority::High).is_valid());
    // A foreign handle cannot occupy either.
    CHECK(!registry.occupy(ClaimHandle{id, 0, 9999}));

    SlotQuery query = default_query();
    query.claim_priority = ClaimPriority::High;
    CHECK(registry.find_all(query).size() == 2);

    CHECK(registry.release(claim));
    CHECK(registry.slot_state(handle).value() == SlotState::Free);

    // Two independent slots can be occupied at once.
    const ClaimHandle a = registry.claim(SlotHandle{id, 1}, ClaimPriority::Normal);
    const ClaimHandle b = registry.claim(SlotHandle{id, 2}, ClaimPriority::Normal);
    CHECK(registry.occupy(a));
    CHECK(registry.occupy(b));
    CHECK(registry.is_claim_valid(a));
    CHECK(registry.is_claim_valid(b));
    CHECK(registry.release(a));
    CHECK(registry.release(b));
}

TEST_CASE(keystone_teardown_aborts_every_slot_with_state) {
    KeystoneRegistry registry;
    const ObjectId id = registry.register_object(make_definition(), Vec3{0.0f, 0.0f, 0.0f});
    const ClaimHandle claimed = registry.claim(SlotHandle{id, 0}, ClaimPriority::Normal);
    const ClaimHandle occupied = registry.claim(SlotHandle{id, 2}, ClaimPriority::Normal);
    CHECK(registry.occupy(occupied));

    SlotState observed_occupied = SlotState::Free;
    SlotState observed_claimed = SlotState::Free;
    int calls = 0;
    CHECK(registry.install_invalidation_callback(occupied, [&](const ClaimHandle&,
                                                               SlotState previous) {
        ++calls;
        observed_occupied = previous;
    }));
    CHECK(registry.install_invalidation_callback(claimed, [&](const ClaimHandle&,
                                                              SlotState previous) {
        ++calls;
        observed_claimed = previous;
    }));

    CHECK(registry.unregister_object(id));
    CHECK(calls == 2);
    CHECK(observed_occupied == SlotState::Occupied);
    CHECK(observed_claimed == SlotState::Claimed);
    CHECK(!registry.is_object_valid(id));
    CHECK(!registry.is_claim_valid(occupied));
    CHECK(!registry.is_claim_valid(claimed));
    CHECK(!registry.release(occupied));
    CHECK(count_free(registry) == 0);
    CHECK(!registry.unregister_object(id));
}

// A removal resets the caller's handle, so the value that named the entry can no

// spatial-partition Remove that sets the handle to the "no index" sentinel, which is
// what the other structures of that family already did and the NSquared one did not;
// without it a caller holding a removed handle cannot tell it from a live one by
// looking at what it holds.
TEST_CASE(keystone_removal_resets_the_callers_handle) {
    KeystoneRegistry registry;
    ObjectId id = registry.register_object(make_definition(), Vec3{0.0f, 0.0f, 0.0f});
    ObjectId other = registry.register_object(make_definition(), Vec3{8.0f, 0.0f, 0.0f});
    CHECK(id != kInvalidObjectId);
    CHECK(other != kInvalidObjectId);

    // The resetting removal: the object goes, and the caller's variable goes with it.
    CHECK(registry.unregister_object_and_reset(id));
    CHECK(id == kInvalidObjectId);
    CHECK(!registry.is_object_valid(id));
    CHECK(registry.object_count() == 1);

    // Everything the stale value could still be fed to now reads it as the sentinel,
    // and the surviving object is untouched by the reset.
    CHECK(!registry.update_position(id, Vec3{1.0f, 0.0f, 0.0f}));
    CHECK(!registry.set_object_enabled(id, false));
    CHECK(registry.find_slots(id, default_query()).empty());
    CHECK(registry.slot_position(SlotHandle{id, 0}).x == 0.0f);
    CHECK(registry.is_object_valid(other));
    CHECK(registry.find_slots(other, default_query()).size() == 3);
    CHECK(!registry.unregister_object_and_reset(id));

    // A refused reset leaves the caller's value alone: a handle that never named a live
    // object is not the same situation as one that did, and clearing it would destroy
    // state the caller may still be about to register again.
    ObjectId never_registered = 99;
    CHECK(!registry.unregister_object_and_reset(never_registered));
    CHECK(never_registered == 99);

    // The by-value form is unchanged: a caller that passes a variable keeps the value,
    // and the double removal is still a clean no-op.
    ObjectId third = registry.register_object(make_definition(), Vec3{16.0f, 0.0f, 0.0f});
    CHECK(registry.unregister_object(third));
    CHECK(third != kInvalidObjectId);
    CHECK(!registry.unregister_object(third));

    // Ids never repeat inside a registry, so a reset handle stays structurally dead
    // rather than coming back as some later object's identity.
    const ObjectId fourth = registry.register_object(make_definition(), Vec3{24.0f, 0.0f, 0.0f});
    CHECK(fourth != third);
    CHECK(!registry.is_object_valid(third));
    CHECK(registry.unregister_object_and_reset(other));
    CHECK(other == kInvalidObjectId);
    CHECK(registry.object_count() == 1);
}

TEST_CASE(keystone_disable_removes_eligibility_only) {
    KeystoneRegistry registry;
    const ObjectId id = registry.register_object(make_definition(), Vec3{0.0f, 0.0f, 0.0f});
    const SlotHandle handle{id, 0};
    const ClaimHandle claim = registry.claim(handle, ClaimPriority::Normal);
    CHECK(claim.is_valid());

    CHECK(registry.set_object_enabled(id, false));
    CHECK(!registry.is_object_enabled(id));
    CHECK(count_free(registry) == 0);
    // Disabling never cancels an in-flight claim.
    CHECK(registry.is_claim_valid(claim));
    CHECK(registry.is_object_valid(id));
    CHECK(registry.release(claim));

    CHECK(registry.set_object_enabled(id, true));
    CHECK(registry.is_object_enabled(id));
    CHECK(count_free(registry) == 3);
}

TEST_CASE(keystone_enable_reason_bitmask) {
    KeystoneRegistry registry;
    const ObjectId id = registry.register_object(make_definition(), Vec3{0.0f, 0.0f, 0.0f});
    CHECK(registry.set_object_enabled_for_reason(id, EnableReason::Gameplay, false));
    CHECK(registry.set_object_enabled_for_reason(id, EnableReason::Streaming, false));
    CHECK(!registry.is_object_enabled(id));
    CHECK(!registry.is_enabled_for_reason(id, EnableReason::Gameplay));
    CHECK(!registry.is_enabled_for_reason(id, EnableReason::Streaming));
    CHECK(registry.is_enabled_for_reason(id, EnableReason::Debug));

    // A blanket enable must not clear per-reason bits: it only owns its bit, so
    // the object stays disabled by the other reason.
    CHECK(registry.set_object_enabled(id, true));
    CHECK(!registry.is_object_enabled(id));
    CHECK(registry.set_object_enabled_for_reason(id, EnableReason::Streaming, true));
    CHECK(registry.is_object_enabled(id));
    CHECK(count_free(registry) == 3);
}

TEST_CASE(keystone_activity_tag_merge_policies) {
    // Object tag "work" on every slot, plus slot 1's local "corner".
    KeystoneRegistry registry;
    const ObjectId combine_id =
        registry.register_object(make_definition(), Vec3{0.0f, 0.0f, 0.0f});
    CHECK(combine_id != kInvalidObjectId);

    // Default Override: slot 0 and slot 2 have no local tags, so "work"
    // survives; slot 1's local tag replaces it.
    SlotQuery override_query = query_requiring("work");
    CHECK(registry.find_all(override_query).size() == 2);
    CHECK(registry.find_all(query_requiring("corner")).size() == 1);

    // Combine: every slot inherits the object tag.
    Definition combine_definition = make_definition();
    combine_definition.merge_policy = TagMergePolicy::Combine;
    const ObjectId combined = registry.register_object(combine_definition, Vec3{10.0f, 0.0f, 0.0f});
    CHECK(combined != kInvalidObjectId);
    CHECK(registry.find_slots(combined, query_requiring("work")).size() == 3);
    CHECK(registry.find_slots(combined, query_requiring("corner")).size() == 1);

    // Empty requirements are permissive.
    CHECK(registry.find_slots(combined, default_query()).size() == 3);
    // Exclusions filter the same tag space.
    SlotQuery excluded;
    excluded.activity_requirements.exclude_any.push_back("work");
    excluded.user_tags.push_back("skilled");
    CHECK(registry.find_slots(combined, excluded).empty());
    CHECK(registry.find_slots(combine_id, excluded).size() == 1);
}

TEST_CASE(keystone_user_tag_filter_policies) {
    Definition definition = make_definition();
    definition.user_query.require_all.push_back("qualified");
    definition.filter_policy = TagFilterPolicy::Combine;
    KeystoneRegistry registry;
    const ObjectId id = registry.register_object(definition, Vec3{0.0f, 0.0f, 0.0f});
    CHECK(id != kInvalidObjectId);

    // Combine: the object query and the slot query must both pass. Slot 1 also
    // requires "skilled".
    SlotQuery neither;
    neither.user_tags.push_back("visitor");
    CHECK(registry.find_slots(id, neither).size() == 0);

    SlotQuery qualified;
    qualified.user_tags.push_back("qualified");
    CHECK(registry.find_slots(id, qualified).size() == 2);

    SlotQuery qualified_and_skilled;
    qualified_and_skilled.user_tags.push_back("qualified");
    qualified_and_skilled.user_tags.push_back("skilled");
    CHECK(registry.find_slots(id, qualified_and_skilled).size() == 3);

    // NoFilter ignores user-tag queries entirely.
    Definition unfiltered = definition;
    unfiltered.filter_policy = TagFilterPolicy::NoFilter;
    const ObjectId plain_id = registry.register_object(unfiltered, Vec3{10.0f, 0.0f, 0.0f});
    CHECK(registry.find_slots(plain_id, neither).size() == 3);

    // Override: the slot query replaces the object query when non-empty.
    Definition override_definition = definition;
    override_definition.filter_policy = TagFilterPolicy::Override;
    // Slot 1 requires "skilled", slots 0/2 inherit the object "qualified".
    SlotQuery skilled_only;
    skilled_only.user_tags.push_back("skilled");
    const ObjectId override_id =
        registry.register_object(override_definition, Vec3{20.0f, 0.0f, 0.0f});
    CHECK(override_id != kInvalidObjectId);
    CHECK(registry.find_slots(override_id, skilled_only).size() == 1);
}

TEST_CASE(keystone_behavior_key_filter) {
    KeystoneRegistry registry;
    const ObjectId id = registry.register_object(make_definition(), Vec3{0.0f, 0.0f, 0.0f});

    SlotQuery console_query = default_query();
    console_query.behavior_keys.clear();
    console_query.behavior_keys.push_back("use_console");
    CHECK(registry.find_slots(id, console_query).size() == 1);

    SlotQuery rest_query = default_query();
    rest_query.behavior_keys.clear();
    rest_query.behavior_keys.push_back("rest");
    CHECK(registry.find_slots(id, rest_query).size() == 1);

    SlotQuery sit_query = default_query();
    sit_query.behavior_keys.clear();
    sit_query.behavior_keys.push_back("sit");
    CHECK(registry.find_slots(id, sit_query).size() == 2);

    // An empty behavior-key list does not filter.
    CHECK(registry.find_slots(id, default_query()).size() == 3);
}

TEST_CASE(keystone_instance_tags_participate_in_matching) {
    KeystoneRegistry registry;
    const ObjectId id = registry.register_object(make_definition(), Vec3{0.0f, 0.0f, 0.0f});
    // Default Override: slots 0/2 inherit object tags; slot 1 overrides.
    CHECK(registry.find_all(query_requiring("work")).size() == 2);
    CHECK(registry.add_tag(id, "powered"));
    CHECK(registry.find_all(query_requiring("powered")).size() == 2);
    CHECK(registry.remove_tag(id, "powered"));
    CHECK(registry.find_all(query_requiring("powered")).size() == 0);
    CHECK(!registry.add_tag(id, ""));
    CHECK(!registry.add_tag(kInvalidObjectId, "powered"));
}

TEST_CASE(keystone_slot_enable_toggle) {
    KeystoneRegistry registry;
    const ObjectId id = registry.register_object(make_definition(), Vec3{0.0f, 0.0f, 0.0f});
    const SlotHandle handle{id, 0};
    CHECK(registry.set_slot_enabled(handle, false));
    CHECK(count_free(registry) == 2);
    CHECK(!registry.claim(handle, ClaimPriority::High).is_valid());
    CHECK(registry.set_slot_enabled(handle, true) == false);
    CHECK(count_free(registry) == 3);
    CHECK(!registry.set_slot_enabled(SlotHandle{id, 99}, false));
    CHECK(!registry.set_slot_enabled(SlotHandle{kInvalidObjectId, 0}, false));

    Definition disabled_definition = make_definition();
    disabled_definition.slots[0].enabled = false;
    const ObjectId disabled_id =
        registry.register_object(disabled_definition, Vec3{10.0f, 0.0f, 0.0f});
    CHECK(registry.find_slots(disabled_id, default_query()).size() == 2);
}

TEST_CASE(keystone_grid_is_exact_about_the_object_origin) {
    KeystoneRegistry registry;
    const ObjectId id = registry.register_object(make_definition(), Vec3{20.0f, 0.0f, 20.0f});
    CHECK(id != kInvalidObjectId);

    // A box that overlaps the object's grid cell but not its origin excludes it.
    const AABB near_miss = AABB::from_min_max(Vec3{16.0f, -1.0f, 16.0f}, Vec3{19.9f, 1.0f, 19.9f});
    CHECK(registry.find(near_miss, default_query()).empty());

    const AABB hits = AABB::from_min_max(Vec3{19.0f, -1.0f, 19.0f}, Vec3{21.0f, 1.0f, 21.0f});
    CHECK(registry.find(hits, default_query()).size() == 3);

    // An invalid box is refused loudly, not treated as a match-all.
    CHECK(registry.find(AABB{}, default_query()).empty());
}

TEST_CASE(keystone_update_position_reinserts_and_keeps_claims) {
    KeystoneRegistry registry;
    const ObjectId id = registry.register_object(make_definition(), Vec3{0.0f, 0.0f, 0.0f});
    const SlotHandle handle{id, 0};
    const ClaimHandle claim = registry.claim(handle, ClaimPriority::Normal);
    CHECK(claim.is_valid());

    CHECK(registry.update_position(id, Vec3{50.0f, 0.0f, 50.0f}));
    // The old box no longer reports the object.
    const AABB old_box = AABB::from_min_max(Vec3{-1.0f, -1.0f, -1.0f}, Vec3{1.0f, 1.0f, 1.0f});
    CHECK(registry.find(old_box, default_query()).empty());

    const AABB new_box = AABB::from_min_max(Vec3{49.0f, -1.0f, 49.0f}, Vec3{51.0f, 1.0f, 51.0f});
    const Array<SlotHandle> moved = registry.find(new_box, default_query());
    // Two free slots plus the claimed one (a Normal filter sees lower claims,
    // but this one is claimed at Normal, so only the free pair reports).
    CHECK(moved.size() == 2);
    CHECK(registry.is_claim_valid(claim));
    // A position update aborts no claim and moves the slot geometry.
    const Vec3 moved_position = registry.slot_position(handle);
    CHECK_NEAR(moved_position.x, 50.0f, 1e-6f);
    CHECK(!registry.update_position(kInvalidObjectId, Vec3{}));
    CHECK(registry.release(claim));
}

TEST_CASE(keystone_find_is_deterministic_across_registries) {
    KeystoneRegistry first;
    KeystoneRegistry second;
    for (int index = 0; index < 8; ++index) {
        const Vec3 position{static_cast<f32>(index) * 3.0f, 0.0f, 0.0f};
        CHECK(first.register_object(make_definition(), position) != kInvalidObjectId);
        CHECK(second.register_object(make_definition(), position) != kInvalidObjectId);
    }
    SlotQuery query;
    query.activity_requirements.require_all.push_back("work");
    const Array<SlotHandle> first_found = first.find_all(query);
    const Array<SlotHandle> second_found = second.find_all(query);
    CHECK(first_found.size() == second_found.size());
    CHECK(first_found.size() == 16); // eight objects, slots 0 and 2 only.
    bool same = true;
    for (usize index = 0; index < first_found.size() && index < second_found.size(); ++index) {
        if (first_found[index] != second_found[index]) {
            same = false;
        }
    }
    CHECK(same);

    // Ids are monotonic and never reused: a released object's id does not come
    // back, and claim user ids only advance.
    const ObjectId extra = second.register_object(make_definition(), Vec3{});
    CHECK(extra > 8);
    const ClaimHandle user_a = second.claim(SlotHandle{extra, 0}, ClaimPriority::Normal);
    const ClaimHandle user_b = second.claim(SlotHandle{extra, 1}, ClaimPriority::Normal);
    CHECK(user_b.user > user_a.user);
    CHECK(second.release(user_a));
    const ClaimHandle user_c = second.claim(SlotHandle{extra, 2}, ClaimPriority::Normal);
    CHECK(user_c.user > user_b.user);
    CHECK(second.release(user_b));
    CHECK(second.release(user_c));
}

TEST_CASE(keystone_query_output_is_bounded) {
    Definition wide = make_definition();
    // 255 slots per object, twenty objects: 5100 matching slots in total.
    for (u32 index = 0; index < 250; ++index) {
        SlotDefinition slot;
        slot.offset = Vec3{0.0f, 0.0f, static_cast<f32>(index) * 0.1f};
        wide.slots.push_back(slot);
        wide.tags.push_back("tile");
    }
    KeystoneRegistry registry;
    for (u32 object_index = 0; object_index < 20; ++object_index) {
        const Vec3 position{static_cast<f32>(object_index) * 8.0f, 0.0f, 0.0f};
        CHECK(registry.register_object(wide, position) != kInvalidObjectId);
    }
    const Array<SlotHandle> found = registry.find_all(default_query());
    CHECK(found.size() == kMaxQueryResults);
}

TEST_CASE(keystone_register_guards) {
    KeystoneRegistry registry;
    Definition empty_definition;
    CHECK(!empty_definition.is_valid());
    CHECK(registry.register_object(empty_definition, Vec3{}) == kInvalidObjectId);

    Definition oversized;
    for (u32 index = 0; index <= kMaxSlotsPerObject; ++index) {
        SlotDefinition slot;
        slot.offset = Vec3{};
        oversized.slots.push_back(slot);
    }
    CHECK(!oversized.is_valid());
    CHECK(registry.register_object(oversized, Vec3{}) == kInvalidObjectId);

    Definition non_finite = make_definition();
    non_finite.slots[0].offset = Vec3{std::numeric_limits<f32>::infinity(), 0.0f, 0.0f};
    CHECK(!non_finite.is_valid());
    CHECK(registry.register_object(non_finite, Vec3{}) == kInvalidObjectId);

    CHECK(registry.register_object(make_definition(), Vec3{
        std::numeric_limits<f32>::quiet_NaN(), 0.0f, 0.0f}) == kInvalidObjectId);
    CHECK(registry.object_count() == 0);

    // Invalid handles behave like missing data everywhere.
    const SlotHandle ghost{kInvalidObjectId, 0};
    CHECK(registry.slot_state(ghost) == std::nullopt);
    CHECK(!registry.can_be_claimed(ghost, ClaimPriority::High));
    CHECK(!registry.claim(ghost, ClaimPriority::High).is_valid());
    CHECK(!registry.occupy(ClaimHandle{kInvalidObjectId, 0, 1}));
    CHECK(!registry.release(ClaimHandle{kInvalidObjectId, 0, 1}));
    CHECK(!registry.is_claim_valid(ClaimHandle{}));
    CHECK(registry.find_slots(kInvalidObjectId, default_query()).empty());
    CHECK(!registry.set_object_enabled(kInvalidObjectId, false));
    CHECK(!registry.is_object_enabled(kInvalidObjectId));
    CHECK(!registry.is_enabled_for_reason(kInvalidObjectId, EnableReason::Gameplay));
    CHECK(!registry.remove_tag(kInvalidObjectId, "work"));
    CHECK(!registry.install_invalidation_callback(ClaimHandle{}, [](const ClaimHandle&, SlotState) {}));
    CHECK_NEAR(registry.slot_position(ghost).x, 0.0f, 0.0f);
    CHECK(registry.find_all(default_query()).empty());
}

} // namespace test_keystone

// ==== signal (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_signal {


namespace {

using namespace whale;
using namespace whale::signal;

} // namespace

TEST_CASE(signal_emit_calls_in_subscription_order) {
    Signal<int> sig;
    std::vector<int> seen;
    auto first = sig.connect([&](int value) { seen.push_back(value + 1); });
    auto second = sig.connect([&](int value) { seen.push_back(value + 2); });
    auto third = sig.connect([&](int value) { seen.push_back(value + 3); });
    CHECK(sig.size() == 3);
    CHECK(sig.emit(10) == 3);
    REQUIRE(seen.size() == 3);
    CHECK(seen[0] == 11 && seen[1] == 12 && seen[2] == 13);
    (void)first;
    (void)second;
    (void)third;
}

TEST_CASE(signal_token_disconnects_on_destruction) {
    Signal<std::string> sig;
    std::vector<std::string> seen;
    {
        auto token = sig.connect([&](const std::string& value) { seen.push_back(value); });
        CHECK(sig.emit("a") == 1);
        CHECK(token.connected());
    } // token destroyed here: unsubscribed
    CHECK(sig.empty());
    CHECK(sig.emit("b") == 0);
    REQUIRE(seen.size() == 1);
    CHECK(seen[0] == "a");
}

TEST_CASE(signal_explicit_disconnect_and_release) {
    Signal<int> sig;
    int calls = 0;
    auto token = sig.connect([&](int) { ++calls; });
    const u32 released_id = token.release();
    CHECK(!token.connected());
    CHECK(sig.size() == 1); // release detaches the token, slot stays
    CHECK(sig.emit(1) == 1);
    CHECK(calls == 1);
    CHECK(sig.disconnect_id(released_id));
    CHECK(!sig.disconnect_id(released_id)); // idempotent refusal
    CHECK(sig.emit(1) == 0);

    // reset() disconnects through the token.
    auto token2 = sig.connect([&](int) { ++calls; });
    token2.reset();
    CHECK(!token2.connected());
    CHECK(sig.empty());
    token2.reset(); // second reset is a no-op
}

TEST_CASE(signal_move_transfers_ownership) {
    Signal<int> sig;
    int calls = 0;
    auto token = sig.connect([&](int) { ++calls; });
    auto moved = std::move(token);
    CHECK(!token.connected());
    CHECK(moved.connected());
    CHECK(sig.emit(0) == 1);
    CHECK(calls == 1);
    // Destroying the moved-from token does nothing.
    token = Signal<int>::Connection{};
    CHECK(sig.size() == 1);
    moved.reset();
    CHECK(sig.empty());
}

TEST_CASE(signal_snapshot_semantics_during_emit) {
    Signal<int> sig;
    std::vector<int> order;
    Signal<int>::Connection late;
    Signal<int>::Connection victim;
    bool connected_late = false;
    auto first = sig.connect([&](int) {
        order.push_back(1);
        // Disconnect the next slot before its turn.
        victim.reset();
        // Connect a new slot mid-emit (once): waits for the next emit.
        if (!connected_late) {
            connected_late = true;
            late = sig.connect([&](int) { order.push_back(3); });
        }
    });
    victim = sig.connect([&](int) { order.push_back(2); });

    CHECK(sig.emit(0) == 1); // victim skipped, late not yet eligible
    REQUIRE(order.size() == 1);
    CHECK(order[0] == 1);
    order.clear();
    CHECK(sig.emit(0) == 2); // first + late now
    REQUIRE(order.size() == 2);
    CHECK(order[0] == 1 && order[1] == 3);
    (void)first;
}

TEST_CASE(signal_clear_and_empty_callback) {
    Signal<int> sig;
    CHECK(sig.empty());
    CHECK(sig.emit(1) == 0);
    auto empty_token = sig.connect(Signal<int>::Callback{});
    CHECK(!empty_token.connected());
    CHECK(sig.empty());

    auto token = sig.connect([](int) {});
    CHECK(sig.size() == 1);
    sig.clear();
    CHECK(sig.empty());
    CHECK(sig.emit(1) == 0);
    // Token outliving a clear disconnects harmlessly.
    token.reset();
    CHECK(!token.connected());
}

TEST_CASE(signal_multi_arg_and_multiple_signals) {
    Signal<int, std::string> sig;
    std::string captured;
    auto token = sig.connect([&](int number, const std::string& text) {
        captured = text + std::to_string(number);
    });
    CHECK(sig.emit(7, "v") == 1);
    CHECK(captured == "v7");
    (void)token;
}

} // namespace test_signal

// ==== scope (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_scope {


namespace {

using namespace whale;
using namespace whale::scope;

} // namespace

TEST_CASE(scope_guard_runs_at_scope_exit) {
    std::vector<int> order;
    {
        auto guard = make_scope_guard([&] { order.push_back(1); });
        CHECK(guard.active());
        CHECK(order.empty());
    }
    REQUIRE(order.size() == 1);
    CHECK(order[0] == 1);
}

TEST_CASE(scope_guard_runs_on_exception_unwind) {
    int calls = 0;
    bool caught = false;
    try {
        auto guard = make_scope_guard([&] { ++calls; });
        throw std::runtime_error("boom");
    } catch (const std::runtime_error&) {
        caught = true;
    }
    CHECK(caught);
    CHECK(calls == 1);
}

TEST_CASE(scope_guard_dismiss_and_release) {
    int calls = 0;
    {
        auto guard = make_scope_guard([&] { ++calls; });
        CHECK(guard.dismiss());
        CHECK(!guard.active());
        CHECK(!guard.dismiss()); // second dismiss reports already disarmed
    }
    CHECK(calls == 0);
    {
        auto guard = make_scope_guard([&] { ++calls; });
        auto released = guard.release();
        released();
        CHECK(calls == 1);
        CHECK(!guard.active());
    }
    CHECK(calls == 1); // release prevented the destructor run
}

TEST_CASE(scope_guard_move_transfers_once) {
    int calls = 0;
    {
        auto first = make_scope_guard([&] { ++calls; });
        auto second = std::move(first);
        CHECK(!first.active());
        CHECK(second.active());
    }
    CHECK(calls == 1);

    calls = 0;
    {
        // Same callable type on both sides so move-assignment applies.
        std::function<void()> increment = [&] { ++calls; };
        std::function<void()> add_ten = [&] { calls += 10; };
        auto first = make_scope_guard(increment);
        auto second = make_scope_guard(add_ten);
        second = std::move(first); // assignment fires the old guard first
        CHECK(calls == 10);
        CHECK(second.active());
    }
    CHECK(calls == 11);
}

TEST_CASE(scope_guard_nested_order) {
    std::vector<std::string> order;
    {
        auto outer = make_scope_guard([&] { order.emplace_back("outer"); });
        {
            auto inner = make_scope_guard([&] { order.emplace_back("inner"); });
            (void)inner;
        }
        // Inner already fired; outer pending.
        REQUIRE(order.size() == 1);
        CHECK(order[0] == "inner");
        (void)outer;
    }
    REQUIRE(order.size() == 2);
    CHECK(order[1] == "outer");
}

} // namespace test_scope

// ==== notnull (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_notnull {


namespace {

using namespace whale;
using namespace whale::notnull;

struct Widget {
    int value = 0;
    int doubled() const { return value * 2; }
};

} // namespace

TEST_CASE(notnull_access_and_conversion) {
    Widget widget{21};
    NotNull<Widget*> guarded{&widget};
    CHECK(guarded->doubled() == 42);
    CHECK((*guarded).value == 21);
    CHECK(guarded.get() == &widget);

    Widget* raw = guarded; // implicit conversion back to the raw pointer
    CHECK(raw == &widget);

    NotNull<Widget*> same{&widget};
    CHECK(guarded == same);
    Widget other{1};
    NotNull<Widget*> different{&other};
    CHECK(guarded != different);
}

TEST_CASE(notnull_deduction_and_try_from) {
    Widget widget{5};
    NotNull deduced{&widget};
    static_assert(std::is_same_v<decltype(deduced), NotNull<Widget*>>);
    CHECK(deduced->value == 5);

    const auto ok = NotNull<Widget*>::try_from(&widget);
    REQUIRE(ok.has_value());
    CHECK(ok->get() == &widget);

    Widget* null_ptr = nullptr;
    CHECK(!NotNull<Widget*>::try_from(null_ptr).has_value());
    CHECK(!NotNull<Widget*>::try_from(nullptr).has_value());
}

TEST_CASE(notnull_unique_ptr_move) {
    auto owned = std::make_unique<Widget>(Widget{7});
    NotNull<std::unique_ptr<Widget>> guarded{std::move(owned)};
    CHECK(guarded->value == 7);
    CHECK(owned == nullptr); // moved-from source is empty, guard holds it

    NotNull<std::unique_ptr<Widget>> moved{std::move(guarded)};
    CHECK(moved->doubled() == 14);

    const auto empty = NotNull<std::unique_ptr<Widget>>::try_from(nullptr);
    CHECK(!empty.has_value());
}

} // namespace test_notnull

// ==== uid (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_uid {


namespace {

using namespace whale;
using namespace whale::uid;

const Uid kSample{0x0123ABC4u, 0x56DEF789u, 0xABCDEF12u, 0x3456789Au};

} // namespace

TEST_CASE(uid_validity_and_components) {
    const Uid zero;
    CHECK(!zero.is_valid());
    CHECK(kSample.is_valid());
    Uid mutable_id = kSample;
    mutable_id.invalidate();
    CHECK(!mutable_id.is_valid());
    CHECK(mutable_id == zero);

    CHECK(kSample[0] == 0x0123ABC4u);
    CHECK(kSample[1] == 0x56DEF789u);
    CHECK(kSample[2] == 0xABCDEF12u);
    CHECK(kSample[3] == 0x3456789Au);
    CHECK(kSample[4] == kSample[0]);  // index wraps modulo 4
    CHECK(kSample[-1] == kSample[3]); // negative wraps too
    Uid written;
    written[1] = 42u;
    CHECK(written.b == 42u);
    CHECK(written.is_valid());
}

TEST_CASE(uid_ordering_lexicographic) {
    const Uid low{1, 9, 9, 9};
    const Uid mid{2, 0, 0, 0};
    const Uid mid_b{2, 0, 0, 1};
    CHECK(low < mid);
    CHECK(mid < mid_b);
    CHECK(mid_b > low);
    CHECK(low <= low);
    CHECK(low >= low);
    CHECK(!(low < low));
    CHECK(kSample != Uid{});
    CHECK(kSample > Uid{});
}

TEST_CASE(uid_string_formats) {
    CHECK(kSample.to_string(Format::Digits) == "0123ABC456DEF789ABCDEF123456789A");
    CHECK(kSample.to_string(Format::DigitsLower) == "0123abc456def789abcdef123456789a");
    CHECK(kSample.to_string(Format::DigitsWithHyphens) == "0123ABC4-56DE-F789-ABCD-EF123456789A");
    CHECK(kSample.to_string(Format::DigitsWithHyphensLower) ==
          "0123abc4-56de-f789-abcd-ef123456789a");
    CHECK(kSample.to_string(Format::DigitsWithHyphensInBraces) ==
          "{0123ABC4-56DE-F789-ABCD-EF123456789A}");
    CHECK(kSample.to_string(Format::DigitsWithHyphensInParentheses) ==
          "(0123ABC4-56DE-F789-ABCD-EF123456789A)");
    CHECK(kSample.to_string(Format::UniqueObjectGuid) ==
          "0123ABC4-56DEF789-ABCDEF12-3456789A");
    CHECK(kSample.to_string(Format::HexValuesInBraces) ==
          "{0x0123ABC4,0x56DE,0xF789,{0xAB,0xCD,0xEF,0x12,0x34,0x56,0x78,0x9A}}");
    CHECK(Uid{}.to_string(Format::Digits) == "00000000000000000000000000000000");
}

TEST_CASE(uid_parse_round_trips_and_rejects) {
    const Format formats[] = {Format::Digits, Format::DigitsLower, Format::DigitsWithHyphens,
                              Format::DigitsWithHyphensLower, Format::DigitsWithHyphensInBraces,
                              Format::DigitsWithHyphensInParentheses, Format::UniqueObjectGuid};
    for (const Format format : formats) {
        const std::string text = kSample.to_string(format);
        const auto parsed = Uid::parse(text);
        REQUIRE(parsed.has_value());
        CHECK(*parsed == kSample);
    }
    // Mixed case parses too.
    const auto mixed = Uid::parse("0123aBc4-56De-F789-AbCd-Ef123456789a");
    REQUIRE(mixed.has_value());
    CHECK(*mixed == kSample);

    CHECK(!Uid::parse("").has_value());
    CHECK(!Uid::parse("0123").has_value());
    CHECK(!Uid::parse("0123ABC456DEF789ABCDEF123456789Z").has_value()); // non-hex
    CHECK(!Uid::parse("{0123ABC4-56DE-F789-ABCD-EF123456789A").has_value()); // unbalanced
    CHECK(!Uid::parse("0123ABC4_56DE-F789-ABCD-EF123456789A").has_value());  // wrong separator
    CHECK(!Uid::parse("0123ABC45-6DE-F789-ABCD-EF123456789A").has_value());  // hyphen misplaced
    // The zero id parses (and is the invalid value).
    const auto zero = Uid::parse("00000000000000000000000000000000");
    REQUIRE(zero.has_value());
    CHECK(!zero->is_valid());
}

TEST_CASE(uid_bytes_round_trip) {
    const std::array<u8, 16> bytes = kSample.to_bytes();
    CHECK(bytes[0] == 0x01u);
    CHECK(bytes[1] == 0x23u);
    CHECK(bytes[4] == 0x56u);
    CHECK(bytes[15] == 0x9Au);
    const auto back = Uid::from_bytes(bytes);
    REQUIRE(back.has_value());
    CHECK(*back == kSample);
    CHECK(!Uid::from_bytes(std::span<const u8>(bytes).first(15)).has_value());
    CHECK(Uid::from_bytes(bytes).has_value());
}

TEST_CASE(uid_hash_and_generation) {
    CHECK(kSample.hash() == kSample.hash());
    CHECK(Uid{}.hash() != kSample.hash());
    const Uid other{0x0123ABC4u, 0x56DEF789u, 0xABCDEF12u, 0x3456789Bu};
    CHECK(other.hash() != kSample.hash());
    const std::hash<Uid> hasher;
    CHECK(hasher(kSample) == hasher(kSample));

    // Seeded generation is reproducible and never invalid.
    DeterministicRng first(12345);
    DeterministicRng second(12345);
    const Uid a1 = Uid::make_seeded(first);
    const Uid a2 = Uid::make_seeded(second);
    CHECK(a1 == a2);
    CHECK(a1.is_valid());
    const Uid b1 = Uid::make_seeded(first);
    CHECK(b1 != a1);
    CHECK(b1.is_valid());

    // Fresh generation is valid (entropy-backed; values unchecked).
    const Uid fresh = Uid::make_fresh();
    CHECK(fresh.is_valid());
}

} // namespace test_uid

// ==== unionfind (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_unionfind {


namespace {

using namespace whale;
using namespace whale::unionfind;

} // namespace

TEST_CASE(unionfind_initial_state_and_invalid_ids) {
    DisjointSet sets(5);
    CHECK(sets.size() == 5);
    CHECK(sets.set_count() == 5);
    for (u32 i = 0; i < 5; ++i) {
        CHECK(sets.find(i) == i);
        CHECK(sets.find_root(i) == i);
        CHECK(sets.component_size(i) == 1);
        CHECK(!sets.connected(i, i + 1));
    }
    CHECK(sets.connected(2, 2));
    CHECK(sets.find(999) == DisjointSet::kInvalid);
    CHECK(sets.find_root(999) == DisjointSet::kInvalid);
    CHECK(sets.component_size(999) == 0);
    CHECK(!sets.unite(0, 999));
    CHECK(!sets.unite(999, 0));
    CHECK(!sets.connected(0, 999));
}

TEST_CASE(unionfind_unite_transitivity_and_counts) {
    DisjointSet sets(6);
    CHECK(sets.unite(0, 1));
    CHECK(sets.unite(2, 3));
    CHECK(sets.set_count() == 4);
    CHECK(sets.connected(0, 1));
    CHECK(!sets.connected(0, 3));
    CHECK(sets.unite(1, 3)); // bridges the pairs
    CHECK(sets.set_count() == 3);
    CHECK(sets.connected(0, 3));
    CHECK(sets.connected(2, 1));
    CHECK(!sets.unite(0, 2)); // already together
    CHECK(sets.component_size(0) == 4);
    CHECK(sets.component_size(2) == 4);
    CHECK(sets.component_size(4) == 1);
}

TEST_CASE(unionfind_add_node_grows_sets) {
    DisjointSet sets;
    CHECK(sets.size() == 0);
    const auto a = sets.add_node();
    const auto b = sets.add_node();
    CHECK(a == 0 && b == 1);
    CHECK(sets.set_count() == 2);
    CHECK(sets.unite(a, b));
    const auto c = sets.add_node();
    CHECK(c == 2);
    CHECK(!sets.connected(c, a));
    CHECK(sets.component_size(c) == 1);
}

TEST_CASE(unionfind_long_chain_find_consistent) {
    DisjointSet sets(1000);
    for (u32 i = 1; i < 1000; ++i) {
        CHECK(sets.unite(i - 1, i));
    }
    CHECK(sets.set_count() == 1);
    CHECK(sets.component_size(0) == 1000);
    const u32 root = sets.find(999);
    CHECK(root != DisjointSet::kInvalid);
    for (u32 i = 0; i < 1000; i += 99) {
        CHECK(sets.find_root(i) == root);
        CHECK(sets.find(i) == root); // after compression too
    }
}

TEST_CASE(unionfind_groups_compaction_and_min_size) {
    DisjointSet sets(7);
    CHECK(sets.unite(0, 2));
    CHECK(sets.unite(2, 5));
    CHECK(sets.unite(1, 3));
    // Groups by first member: {0,2,5}, {1,3}, {4}, {6}
    const auto groups = sets.groups();
    REQUIRE(groups.size() == 4);
    CHECK(groups[0] == std::vector<DisjointSet::Id>({0, 2, 5}));
    CHECK(groups[1] == std::vector<DisjointSet::Id>({1, 3}));
    CHECK(groups[2] == std::vector<DisjointSet::Id>({4}));
    CHECK(groups[3] == std::vector<DisjointSet::Id>({6}));

    const auto big = sets.groups(2);
    REQUIRE(big.size() == 2);
    CHECK(big[0] == std::vector<DisjointSet::Id>({0, 2, 5}));
    CHECK(big[1] == std::vector<DisjointSet::Id>({1, 3}));

    const auto huge = sets.groups(4);
    CHECK(huge.empty());

    // Empty set -> no groups.
    DisjointSet empty;
    CHECK(empty.groups().empty());
}

} // namespace test_unionfind

// ==== mixer (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_mixer {


namespace {

using namespace whale;
using namespace whale::mixer;

void check_near_vec(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

} // namespace

TEST_CASE(mixer_identity_and_swaps) {
    const Matrix3 identity{1, 0, 0, 0, 1, 0, 0, 0, 1};
    check_near_vec(apply_matrix(Vec3{0.2f, 0.5f, 0.9f}, identity), Vec3{0.2f, 0.5f, 0.9f}, 1e-7f);
    // R<->B swap.
    const Matrix3 swap_rb{0, 0, 1, 0, 1, 0, 1, 0, 0};
    check_near_vec(apply_matrix(Vec3{0.2f, 0.5f, 0.9f}, swap_rb), Vec3{0.9f, 0.5f, 0.2f}, 1e-7f);
    // Zero matrix is black.
    check_near_vec(apply_matrix(Vec3{1, 1, 1}, Matrix3{}), Vec3{0, 0, 0}, 1e-7f);
}

TEST_CASE(mixer_weights_overshoot_and_clamp) {
    // Red channel fed by 2x red + 0.5x green: (1,0,0) -> saturates to 1,
    // (0.4,0.4,0) -> 0.8+0.2 = 1.0 clamped, (0.3,0.2,0) -> 0.7 exact.
    const Matrix3 bleed{2.0f, 0.5f, 0.0f, 0, 1, 0, 0, 0, 1};
    check_near_vec(apply_matrix(Vec3{0.4f, 0.4f, 0.3f}, bleed), Vec3{1.0f, 0.4f, 0.3f}, 1e-7f);
    check_near_vec(apply_matrix(Vec3{0.3f, 0.2f, 0.3f}, bleed), Vec3{0.7f, 0.2f, 0.3f}, 1e-7f);
    // Negative bleed clamps at 0, never wraps.
    const Matrix3 negative{-1.0f, 0, 0, 0, 1, 0, 0, 0, 1};
    check_near_vec(apply_matrix(Vec3{0.5f, 0.5f, 0.5f}, negative), Vec3{0.0f, 0.5f, 0.5f}, 1e-7f);
    // Non-finite entries/channels read as zero.
    Matrix3 with_nan = bleed;
    with_nan[0] = std::numeric_limits<f32>::quiet_NaN();
    check_near_vec(apply_matrix(Vec3{0.5f, 0.5f, 0.5f}, with_nan), Vec3{0.25f, 0.5f, 0.5f},
                   1e-7f);
}

TEST_CASE(mixer_monochrome_weights) {
    const Vec3 luma{0.2126f, 0.7152f, 0.0722f};
    check_near_vec(monochrome(Vec3{1, 0, 0}, luma), Vec3{0.2126f, 0.2126f, 0.2126f}, 1e-7f);
    check_near_vec(monochrome(Vec3{0.3f, 0.6f, 0.9f}, Vec3{1, 0, 0}), Vec3{0.3f, 0.3f, 0.3f},
                   1e-7f);
    // Weights above 1 clamp the grey.
    check_near_vec(monochrome(Vec3{0.8f, 0.8f, 0.8f}, Vec3{2, 0, 0}), Vec3{1, 1, 1}, 1e-7f);
    // Zero weights are black.
    check_near_vec(monochrome(Vec3{1, 1, 1}, Vec3{0, 0, 0}), Vec3{0, 0, 0}, 1e-7f);
}

TEST_CASE(mixer_image_passes_and_guards) {
    const Matrix3 swap_rb{0, 0, 1, 0, 1, 0, 1, 0, 0};
    std::vector<Vec3> image{Vec3{0.1f, 0.2f, 0.3f}, Vec3{0.9f, 0.8f, 0.7f}};
    apply_channel_mixer(image, 2, 1, swap_rb);
    check_near_vec(image[0], Vec3{0.3f, 0.2f, 0.1f}, 1e-7f);
    check_near_vec(image[1], Vec3{0.7f, 0.8f, 0.9f}, 1e-7f);

    std::vector<Vec3> mono{Vec3{1, 0, 0}, Vec3{0, 1, 0}};
    apply_monochrome(mono, 2, 1, Vec3{0.2126f, 0.7152f, 0.0722f});
    check_near_vec(mono[0], Vec3{0.2126f, 0.2126f, 0.2126f}, 1e-7f);
    check_near_vec(mono[1], Vec3{0.7152f, 0.7152f, 0.7152f}, 1e-7f);

    std::vector<Vec3> guarded{Vec3{0.5f, 0.5f, 0.5f}};
    apply_channel_mixer(guarded, 4, 4, swap_rb);
    check_near_vec(guarded[0], Vec3{0.5f, 0.5f, 0.5f}, 1e-7f);
    apply_monochrome(guarded, 4, 4, Vec3{1, 0, 0});
    check_near_vec(guarded[0], Vec3{0.5f, 0.5f, 0.5f}, 1e-7f);
}

} // namespace test_mixer

// ==== vec2ops (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_vec2ops {


namespace {

using namespace whale;
using namespace whale::vec2ops;

const Vec2 kX{1, 0};
const Vec2 kY{0, 1};

void check_near_vec2(const Vec2& actual, const Vec2& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
}

} // namespace

TEST_CASE(vec2ops_nearly_equal_and_manhattan) {
    CHECK(nearly_equal2(Vec2{1, 2}, Vec2{1.05f, 1.95f}, 0.1f));
    CHECK(!nearly_equal2(Vec2{1, 2}, Vec2{1.05f, 2.2f}, 0.1f));
    CHECK(nearly_equal2(Vec2{0, 0}, Vec2{0, 0}, 0.0f));
    CHECK(equal_exact2(Vec2{1, 2}, Vec2{1, 2}));
    CHECK(!equal_exact2(Vec2{1, 2}, Vec2{1, 2.5f}));
    CHECK_NEAR(manhattan_distance2(Vec2{0, 0}, Vec2{3, -4}), 7.0, 1e-12);
    CHECK_NEAR(chebyshev_distance2(Vec2{0, 0}, Vec2{3, -4}), 4.0f, 1e-6f);
    CHECK_NEAR(manhattan_distance2(Vec2{1, 1}, Vec2{1, 1}), 0.0, 0.0);
}

TEST_CASE(vec2ops_dot_cross_lengths) {
    CHECK_NEAR(dot2(kX, kY), 0.0, 1e-12);
    CHECK_NEAR(dot2(Vec2{3, 4}, Vec2{1, 2}), 11.0, 1e-12);
    CHECK_NEAR(cross2(kX, kY), 1.0, 1e-12);
    CHECK_NEAR(cross2(kY, kX), -1.0, 1e-12);
    CHECK_NEAR(cross2(Vec2{1, 2}, Vec2{3, 4}), -2.0, 1e-12);
    CHECK_NEAR(length_squared2(Vec2{3, 4}), 25.0, 1e-12);
    CHECK_NEAR(length2(Vec2{3, 4}), 5.0f, 1e-6f);
    CHECK_NEAR(distance_squared2(Vec2{0, 0}, Vec2{3, 4}), 25.0, 1e-12);
    CHECK_NEAR(distance2(Vec2{1, 1}, Vec2{4, 5}), 5.0f, 1e-6f);
    CHECK(is_finite2(kX));
    CHECK(!is_finite2(Vec2{std::numeric_limits<f32>::infinity(), 0}));
    CHECK(is_nearly_zero2(Vec2{0, 0}));
    CHECK(!is_nearly_zero2(Vec2{0.01f, 0}));
    CHECK(is_unit2(kX));
    CHECK(!is_unit2(Vec2{2, 0}));
}

TEST_CASE(vec2ops_angles_and_headings) {
    const f32 pi = 3.14159265358979323846f;
    CHECK_NEAR(angle_between(kX, kY), 0.5f * pi, 1e-5f);
    CHECK_NEAR(angle_between(kX, Vec2{-1, 0}), pi, 1e-5f);
    CHECK_NEAR(angle_between(kX, kX), 0.0f, 1e-6f);
    CHECK_NEAR(signed_angle_between(kX, kY), 0.5f * pi, 1e-5f);
    CHECK_NEAR(signed_angle_between(kY, kX), -0.5f * pi, 1e-5f);
    CHECK_NEAR(angle_between(Vec2{0, 0}, kY), 0.0f, 0.0f);

    CHECK_NEAR(heading_degrees(kX), 0.0f, 1e-5f);
    CHECK_NEAR(heading_degrees(kY), 90.0f, 1e-4f);
    CHECK_NEAR(heading_degrees(Vec2{-1, 0}), 180.0f, 1e-4f);
    CHECK_NEAR(heading_degrees(Vec2{0, -1}), -90.0f, 1e-4f);
    CHECK_NEAR(heading_degrees(Vec2{0, 0}), 0.0f, 0.0f);
    CHECK_NEAR(heading_degrees(Vec2{1, 1}), 45.0f, 1e-4f);

    check_near_vec2(from_heading_degrees(90.0f), Vec2{0, 1}, 1e-6f);
    check_near_vec2(from_heading_degrees(180.0f, 2.0f), Vec2{-2, 0}, 1e-5f);
    const Vec2 original{0.3f, -0.7f};
    check_near_vec2(from_heading_degrees(heading_degrees(original), length2(original)), original,
                    1e-5f);
}

TEST_CASE(vec2ops_rotation_and_perpendicular) {
    check_near_vec2(rotated_degrees(kX, 90.0f), Vec2{0, 1}, 1e-6f);
    check_near_vec2(rotated_degrees(Vec2{2, 0}, 180.0f), Vec2{-2, 0}, 1e-5f);
    check_near_vec2(rotated_degrees(Vec2{1, 1}, -90.0f), Vec2{1, -1}, 1e-5f);
    const f32 pi = 3.14159265358979323846f;
    check_near_vec2(rotated_radians(kX, 0.5f * pi), Vec2{0, 1}, 1e-6f);
    check_near_vec2(rotated_degrees(Vec2{3, 4}, 0.0f), Vec2{3, 4}, 1e-6f);
    // Rotation preserves length.
    CHECK_NEAR(length2(rotated_degrees(Vec2{3, 4}, 37.0f)), 5.0f, 1e-4f);

    check_near_vec2(perpendicular_ccw(kX), Vec2{0, 1}, 0.0f);
    check_near_vec2(perpendicular_ccw(Vec2{2, 3}), Vec2{-3, 2}, 0.0f);
    check_near_vec2(perpendicular_cw(Vec2{2, 3}), Vec2{3, -2}, 0.0f);
    CHECK_NEAR(dot2(Vec2{2, 3}, perpendicular_ccw(Vec2{2, 3})), 0.0, 1e-12);
}

TEST_CASE(vec2ops_normalized_projection_reflect) {
    check_near_vec2(normalized2(Vec2{3, 4}), Vec2{0.6f, 0.8f}, 1e-6f);
    check_near_vec2(normalized2(Vec2{0, 0}), Vec2{0, 0}, 0.0f);
    check_near_vec2(normalized2(Vec2{0.001f, 0}, 0.01f), Vec2{0, 0}, 0.0f);
    CHECK(is_unit2(normalized2(Vec2{3, 4})));

    // Project (2,3) onto X: keeps x, drops y; rejection is the rest.
    check_near_vec2(project_onto(Vec2{2, 3}, kX), Vec2{2, 0}, 1e-6f);
    check_near_vec2(rejection_from(Vec2{2, 3}, kX), Vec2{0, 3}, 1e-6f);
    check_near_vec2(project_onto(Vec2{1, 1}, Vec2{1, 1}), Vec2{1, 1}, 1e-6f);
    check_near_vec2(project_onto(Vec2{1, 1}, Vec2{0, 0}), Vec2{0, 0}, 0.0f);
    // Projection + rejection recompose the input.
    const Vec2 v{1.7f, -0.4f};
    const Vec2 onto{0.3f, 0.9f};
    const Vec2 sum = project_onto(v, onto) + rejection_from(v, onto);
    check_near_vec2(sum, v, 1e-5f);
    CHECK_NEAR(dot2(rejection_from(v, onto), onto), 0.0, 1e-5);

    // Reflect (1,-1) across floor normal +Y -> (1,1); normal need not
    // be unit; degenerate normal returns input.
    check_near_vec2(reflect2(Vec2{1, -1}, kY), Vec2{1, 1}, 1e-6f);
    check_near_vec2(reflect2(Vec2{1, -1}, Vec2{0, 5}), Vec2{1, 1}, 1e-6f);
    check_near_vec2(reflect2(Vec2{1, 2}, Vec2{0, 0}), Vec2{1, 2}, 0.0f);
}

TEST_CASE(vec2ops_componentwise_and_lerp) {
    check_near_vec2(component_min2(Vec2{1, 9}, Vec2{5, 2}), Vec2{1, 2}, 0.0f);
    check_near_vec2(component_max2(Vec2{1, 9}, Vec2{5, 2}), Vec2{5, 9}, 0.0f);
    check_near_vec2(component_abs2(Vec2{-3, 4}), Vec2{3, 4}, 0.0f);
    check_near_vec2(component_clamped2(Vec2{-5, 99}, Vec2{0, 0}, Vec2{10, 10}), Vec2{0, 10},
                    0.0f);
    const Vec2 with_nan{std::numeric_limits<f32>::quiet_NaN(), 3};
    check_near_vec2(component_min2(with_nan, Vec2{1, 5}), Vec2{1, 3}, 0.0f);
    check_near_vec2(component_max2(with_nan, Vec2{1, 5}), Vec2{1, 5}, 0.0f);

    check_near_vec2(lerp2(Vec2{0, 0}, Vec2{10, 20}, 0.25f), Vec2{2.5f, 5}, 1e-6f);
    check_near_vec2(lerp2(Vec2{0, 0}, Vec2{10, 20}, 9.0f), Vec2{10, 20}, 0.0f);
}

} // namespace test_vec2ops

// ==== vec3ops (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_vec3ops {


namespace {

using namespace whale;
using namespace whale::vec3ops;

constexpr f32 kPi = 3.14159265358979323846f;

void check_near_vec3(const Vec3& actual, const Vec3& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
}

} // namespace

TEST_CASE(vec3ops_nearly_equal_per_component) {
    CHECK(nearly_equal(Vec3{1, 2, 3}, Vec3{1.05f, 1.95f, 3.0f}, 0.1f));
    CHECK(!nearly_equal(Vec3{1, 2, 3}, Vec3{1.05f, 2.2f, 3.0f}, 0.1f)); // one axis out
    CHECK(nearly_equal(Vec3{0, 0, 0}, Vec3{0, 0, 0}, 0.0f));
    CHECK(equal_exact(Vec3{1, 2, 3}, Vec3{1, 2, 3}));
    CHECK(!equal_exact(Vec3{1, 2, 3}, Vec3{1, 2, 3.5f}));

    CHECK(all_components_equal(Vec3{5, 5, 5}, 0.0f));
    CHECK(all_components_equal(Vec3{5.0f, 5.05f, 4.97f}, 0.1f));
    CHECK(!all_components_equal(Vec3{5.0f, 5.05f, 6.0f}, 0.1f));
}

TEST_CASE(vec3ops_componentwise_ops) {
    check_near_vec3(component_min(Vec3{1, 9, -3}, Vec3{5, 2, 0}), Vec3{1, 2, -3}, 0.0f);
    check_near_vec3(component_max(Vec3{1, 9, -3}, Vec3{5, 2, 0}), Vec3{5, 9, 0}, 0.0f);
    check_near_vec3(component_abs(Vec3{-1, 2, -3}), Vec3{1, 2, 3}, 0.0f);
    check_near_vec3(component_clamped(Vec3{-5, 0.5f, 99}, Vec3{0, 0, 0}, Vec3{1, 1, 1}),
                    Vec3{0, 0.5f, 1}, 0.0f);
    const Vec3 with_nan{std::numeric_limits<f32>::quiet_NaN(), 2, 3};
    check_near_vec3(component_min(with_nan, Vec3{1, 1, 1}), Vec3{1, 1, 1}, 0.0f);
    check_near_vec3(component_max(with_nan, Vec3{1, 1, 1}), Vec3{1, 2, 3}, 0.0f);
}

TEST_CASE(vec3ops_manhattan_and_chebyshev) {
    CHECK_NEAR(manhattan_distance(Vec3{0, 0, 0}, Vec3{1, -2, 3}), 6.0, 1e-12);
    CHECK_NEAR(chebyshev_distance(Vec3{0, 0, 0}, Vec3{1, -2, 3}), 3.0f, 1e-6f);
    CHECK_NEAR(manhattan_distance(Vec3{1, 2, 3}, Vec3{1, 2, 3}), 0.0, 0.0);
    CHECK_NEAR(chebyshev_distance(Vec3{1, 2, 3}, Vec3{1, 2, 3}), 0.0f, 0.0f);
    CHECK_NEAR(manhattan_distance(Vec3{-1, -1, -1}, Vec3{1, 1, 1}), 6.0, 1e-12);
}

TEST_CASE(vec3ops_reflect_project_reject) {
    // (1,-1,0) off floor +Y -> (1,1,0); non-unit normal normalizes.
    check_near_vec3(reflect(Vec3{1, -1, 0}, Vec3{0, 1, 0}), Vec3{1, 1, 0}, 1e-6f);
    check_near_vec3(reflect(Vec3{1, -1, 0}, Vec3{0, 5, 0}), Vec3{1, 1, 0}, 1e-6f);
    check_near_vec3(reflect(Vec3{1, 2, 3}, Vec3{0, 0, 0}), Vec3{1, 2, 3}, 0.0f);

    check_near_vec3(project_onto(Vec3{2, 3, 4}, Vec3{1, 0, 0}), Vec3{2, 0, 0}, 1e-6f);
    check_near_vec3(rejection_from(Vec3{2, 3, 4}, Vec3{1, 0, 0}), Vec3{0, 3, 4}, 1e-6f);
    check_near_vec3(project_onto(Vec3{1, 2, 3}, Vec3{0, 0, 0}), Vec3{0, 0, 0}, 0.0f);
    // Projection + rejection recompose; rejection is perpendicular.
    const Vec3 v{1.7f, -0.4f, 2.2f};
    const Vec3 onto{0.3f, 0.9f, -0.1f};
    check_near_vec3(project_onto(v, onto) + rejection_from(v, onto), v, 1e-5f);
    const Vec3 rej = rejection_from(v, onto);
    const f64 d = static_cast<f64>(rej.x) * onto.x + static_cast<f64>(rej.y) * onto.y +
                  static_cast<f64>(rej.z) * onto.z;
    CHECK_NEAR(d, 0.0, 1e-5);
}

TEST_CASE(vec3ops_angles) {
    CHECK_NEAR(angle_between(Vec3::unit_x(), Vec3::unit_y()), 0.5f * kPi, 1e-5f);
    CHECK_NEAR(angle_between(Vec3::unit_x(), Vec3{-1, 0, 0}), kPi, 1e-5f);
    CHECK_NEAR(angle_between(Vec3::unit_x(), Vec3::unit_x()), 0.0f, 1e-6f);
    CHECK_NEAR(angle_between(Vec3{0, 0, 0}, Vec3::unit_x()), 0.0f, 0.0f);

    // X -> Y around +Z is +90 degrees; around -Z it is -90.
    CHECK_NEAR(signed_angle_around_axis(Vec3::unit_x(), Vec3::unit_y(), Vec3::unit_z()),
               0.5f * kPi, 1e-5f);
    CHECK_NEAR(signed_angle_around_axis(Vec3::unit_x(), Vec3::unit_y(), Vec3{0, 0, -1}),
               -0.5f * kPi, 1e-5f);
    CHECK_NEAR(signed_angle_around_axis(Vec3::unit_y(), Vec3::unit_x(), Vec3::unit_z()),
               -0.5f * kPi, 1e-5f);
    CHECK_NEAR(signed_angle_around_axis(Vec3::unit_x(), Vec3{-1, 0, 0}, Vec3::unit_z()), kPi,
               1e-5f);
}

TEST_CASE(vec3ops_lerp) {
    check_near_vec3(lerp_vec3(Vec3{0, 0, 0}, Vec3{10, 20, 30}, 0.25f), Vec3{2.5f, 5, 7.5f}, 1e-6f);
    check_near_vec3(lerp_vec3(Vec3{0, 0, 0}, Vec3{10, 20, 30}, 5.0f), Vec3{10, 20, 30}, 0.0f);
    check_near_vec3(lerp_vec3(Vec3{0, 0, 0}, Vec3{10, 20, 30}, -1.0f), Vec3{0, 0, 0}, 0.0f);
}

} // namespace test_vec3ops

// ==== vec4ops (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_vec4ops {


namespace {

using namespace whale;
using namespace whale::vec4ops;

const Vec4 kA{1, 2, 2, 4};
const Vec4 kB{1, 0, 0, 1};

void check_near_vec4(const Vec4& actual, const Vec4& expected, f32 epsilon) {
    CHECK_NEAR(actual.x, expected.x, epsilon);
    CHECK_NEAR(actual.y, expected.y, epsilon);
    CHECK_NEAR(actual.z, expected.z, epsilon);
    CHECK_NEAR(actual.w, expected.w, epsilon);
}

} // namespace

TEST_CASE(vec4ops_nearly_equal_and_manhattan) {
    CHECK(nearly_equal4(Vec4{1, 2, 3, 4}, Vec4{1.05f, 1.95f, 3.0f, 4.0f}, 0.1f));
    CHECK(!nearly_equal4(Vec4{1, 2, 3, 4}, Vec4{1, 2, 3, 4.2f}, 0.1f));
    CHECK(equal_exact4(Vec4{1, 2, 3, 4}, Vec4{1, 2, 3, 4}));
    CHECK(!equal_exact4(Vec4{1, 2, 3, 4}, Vec4{1, 2, 3, 5}));
    CHECK_NEAR(manhattan_distance4(Vec4{0, 0, 0, 0}, Vec4{1, -2, 3, -4}), 10.0, 1e-12);
    CHECK_NEAR(chebyshev_distance4(Vec4{0, 0, 0, 0}, Vec4{1, -2, 3, -4}), 4.0f, 1e-6f);
}

TEST_CASE(vec4ops_dot_flavours) {
    CHECK_NEAR(dot4(kA, kB), 5.0, 1e-12); // 1 + 0 + 0 + 4
    CHECK_NEAR(dot3(kA, kB), 1.0, 1e-12); // w excluded
    const Vec3 as_vec3{2, 0, 0};
    CHECK_NEAR(dot3(kA, as_vec3), 2.0, 1e-12);
    CHECK_NEAR(dot3(as_vec3, kA), 2.0, 1e-12);
    // Non-finite components read as 0 in measures.
    const Vec4 with_nan{std::numeric_limits<f32>::quiet_NaN(), 1, 0, 0};
    CHECK_NEAR(dot4(with_nan, kA), 2.0, 1e-12);
}

TEST_CASE(vec4ops_cross3_and_lengths) {
    const Vec4 crossed = cross3(Vec4{1, 0, 0, 7}, Vec4{0, 1, 0, 9});
    check_near_vec4(crossed, Vec4{0, 0, 1, 0}, 0.0f);
    const Vec4 crossed_back = cross3(Vec4{0, 1, 0, 0}, Vec4{1, 0, 0, 0});
    check_near_vec4(crossed_back, Vec4{0, 0, -1, 0}, 0.0f);

    CHECK_NEAR(length_squared4(kA), 25.0, 1e-9); // 1+4+4+16
    CHECK_NEAR(length_squared3(kA), 9.0, 1e-9);
    CHECK_NEAR(length4(kA), 5.0f, 1e-5f);
    CHECK_NEAR(length3(kA), 3.0f, 1e-5f);
    CHECK_NEAR(length4(Vec4::zero()), 0.0f, 0.0f);

    CHECK(is_finite(kA));
    CHECK(!is_finite(Vec4{std::numeric_limits<f32>::infinity(), 0, 0, 0}));
    CHECK(!is_finite(Vec4{0, 0, std::numeric_limits<f32>::quiet_NaN(), 0}));
}

TEST_CASE(vec4ops_nearly_zero_and_unit) {
    CHECK(is_nearly_zero(Vec4{0, 0, 0, 0}));
    CHECK(is_nearly_zero(Vec4{1e-5f, 0, 0, 0}));
    CHECK(!is_nearly_zero(Vec4{0, 0, 0, 0.01f}));
    CHECK(is_nearly_zero3(Vec4{0, 0, 0, 42.0f})); // w ignored
    CHECK(!is_nearly_zero3(Vec4{0, 0.01f, 0, 0}));
    CHECK(is_unit3(Vec4{1, 0, 0, 99.0f})); // w ignored
    CHECK(!is_unit3(Vec4{2, 0, 0, 0}));
    CHECK(is_unit3(normalized3(kA)));
}

TEST_CASE(vec4ops_normalized_both_senses) {
    const Vec4 n4 = normalized4(kA);
    check_near_vec4(n4, Vec4{0.2f, 0.4f, 0.4f, 0.8f}, 1e-6f);
    CHECK_NEAR(length4(n4), 1.0f, 1e-5f);

    // normalized3 keeps w (tangent handedness survives).
    const Vec4 n3 = normalized3(kA);
    check_near_vec4(n3, Vec4{1.0f / 3, 2.0f / 3, 2.0f / 3, 4.0f}, 1e-6f);
    CHECK_NEAR(length3(n3), 1.0f, 1e-5f);

    // Too short: 4D sense zeroes everything, 3D sense zeroes xyz only.
    check_near_vec4(normalized4(Vec4{1e-9f, 0, 0, 0}), Vec4::zero(), 0.0f);
    const Vec4 short3 = normalized3(Vec4{0, 0, 0, -1});
    check_near_vec4(short3, Vec4{0, 0, 0, -1}, 0.0f);
    // Explicit tolerance is honoured.
    check_near_vec4(normalized4(Vec4{0.5f, 0, 0, 0}, 1.0f), Vec4::zero(), 0.0f);
}

TEST_CASE(vec4ops_componentwise_ops) {
    const Vec4 other{3, 1, 5, 9};
    check_near_vec4(component_min(kA, other), Vec4{1, 1, 2, 4}, 0.0f);
    check_near_vec4(component_max(kA, other), Vec4{3, 2, 5, 9}, 0.0f);
    check_near_vec4(component_abs(Vec4{-1, 2, -3, -4}), Vec4{1, 2, 3, 4}, 0.0f);
    check_near_vec4(component_clamped(Vec4{-5, 0.5f, 99, 1}, Vec4{0, 0, 0, 0}, Vec4{1, 1, 1, 1}),
                    Vec4{0, 0.5f, 1, 1}, 0.0f);
    // NaN never wins a min/max.
    const Vec4 with_nan{std::numeric_limits<f32>::quiet_NaN(), 2, 2, 4};
    check_near_vec4(component_min(with_nan, kA), Vec4{1, 2, 2, 4}, 0.0f);
    check_near_vec4(component_max(with_nan, kA), Vec4{1, 2, 2, 4}, 0.0f);
    CHECK(component_min(with_nan, kA).x == 1.0f);
}

TEST_CASE(vec4ops_reflect_lerp_distance) {
    // Incoming (1,-1,0) reflecting off floor normal +Y gives (1,1,0).
    const Vec4 reflected = reflect3(Vec4{1, -1, 0, 3}, Vec3{0, 1, 0});
    check_near_vec4(reflected, Vec4{1, 1, 0, 3}, 1e-6f);
    // Non-unit normal is normalized internally.
    check_near_vec4(reflect3(Vec4{1, -1, 0, 0}, Vec3{0, 5, 0}), Vec4{1, 1, 0, 0}, 1e-6f);
    // Degenerate normal returns the vector unchanged.
    check_near_vec4(reflect3(kA, Vec3{0, 0, 0}), kA, 0.0f);

    check_near_vec4(lerp4(Vec4::zero(), kA, 0.5f), Vec4{0.5f, 1, 1, 2}, 0.0f);
    check_near_vec4(lerp4(Vec4::zero(), kA, 2.0f), kA, 0.0f); // t clamps
    CHECK_NEAR(distance4(Vec4::zero(), kA), 5.0f, 1e-5f);
    CHECK_NEAR(distance4(kA, kA), 0.0f, 0.0f);
}

TEST_CASE(vec4ops_perspective_divide_components_permute) {
    const Vec3 divided = perspective_divide(Vec4{2, 4, 6, 2});
    CHECK_NEAR(divided.x, 1.0f, 0.0f);
    CHECK_NEAR(divided.y, 2.0f, 0.0f);
    CHECK_NEAR(divided.z, 3.0f, 0.0f);
    // w == 0 leaves xyz unchanged.
    const Vec3 undivided = perspective_divide(Vec4{2, 4, 6, 0});
    CHECK_NEAR(undivided.x, 2.0f, 0.0f);
    CHECK_NEAR(undivided.z, 6.0f, 0.0f);

    CHECK(component(kA, 0) == 1.0f);
    CHECK(component(kA, 3) == 4.0f);
    CHECK(component(kA, 4) == 1.0f);  // wraps
    CHECK(component(kA, -1) == 4.0f); // wraps
    check_near_vec4(with_component(kA, 2, 9.0f), Vec4{1, 2, 9, 4}, 0.0f);
    check_near_vec4(with_component(kA, 4, 9.0f), Vec4{9, 2, 2, 4}, 0.0f);

    // Reverse the vector, swap pairs, identity permutation.
    check_near_vec4(permute(kA, 3, 2, 1, 0), Vec4{4, 2, 2, 1}, 0.0f);
    check_near_vec4(permute(kA, 0, 1, 2, 3), kA, 0.0f);
    check_near_vec4(permute(kA, 3, 3, 3, 3), Vec4{4, 4, 4, 4}, 0.0f);
}

} // namespace test_vec4ops

// ==== ivec (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_ivec {


namespace {

using namespace whale;
using namespace whale::ivec;

const IVec2 kA{1, 2};
const IVec2 kB{3, 4};

} // namespace

TEST_CASE(ivec_arithmetic_and_equality) {
    CHECK(((kA + kB) == IVec2{4, 6}));
    const IVec2 diff = IVec2{5, 5} - IVec2{2, 8};
    CHECK((diff == IVec2{3, -3}));
    const IVec2 negated = -IVec2{3, -4};
    CHECK((negated == IVec2{-3, 4}));
    const IVec2 scaled = IVec2{2, -3} * 3;
    CHECK((scaled == IVec2{6, -9}));
    CHECK(kA != kB);

    IVec3 value{1, 2, 3};
    value += IVec3{10, 20, 30};
    CHECK((value == IVec3{11, 22, 33}));
    value -= IVec3{1, 2, 3};
    CHECK((value == IVec3{10, 20, 30}));
    const IVec3 flipped = IVec3{1, -2, 3} * -2;
    CHECK((flipped == IVec3{-2, 4, -6}));
}

TEST_CASE(ivec_dot_and_length_no_overflow) {
    const IVec2 big{100000, 100000};
    // 100000^2 * 2 = 2e10 overflows i32 but fits the i64 accumulation.
    CHECK(big.dot(big) == 20000000000LL);
    const IVec3 big3{100000, 0, 0};
    CHECK(big3.length_squared() == 10000000000LL);
    const IVec2 small{3, 4};
    CHECK(small.length_squared() == 25);
    const IVec3 a{3, 4, 0};
    const IVec3 b{1, 2, 3};
    CHECK(a.dot(b) == 11);
}

TEST_CASE(ivec_cross_product_and_saturation) {
    const IVec3 x_unit{1, 0, 0};
    const IVec3 y_unit{0, 1, 0};
    const IVec3 z_unit{0, 0, 1};
    CHECK(x_unit.cross(y_unit) == z_unit);
    CHECK((y_unit.cross(x_unit) == IVec3{0, 0, -1}));
    const IVec3 lhs{2, 3, 4};
    const IVec3 rhs{5, 6, 7};
    CHECK((lhs.cross(rhs) == IVec3{-3, 6, -3}));
    // Huge products clamp into i32 range instead of overflowing.
    const IVec3 huge = IVec3{100000, 0, 0}.cross(IVec3{0, 100000, 0});
    CHECK(huge.z == std::numeric_limits<i32>::max());
    const IVec3 huge_neg = IVec3{0, 100000, 0}.cross(IVec3{100000, 0, 0});
    CHECK(huge_neg.z == std::numeric_limits<i32>::min());
}

TEST_CASE(ivec_component_ops_and_conversion) {
    const IVec3 a{1, 9, -3};
    const IVec3 b{5, 2, 0};
    CHECK((a.component_min(b) == IVec3{1, 2, -3}));
    CHECK((a.component_max(b) == IVec3{5, 9, 0}));
    const IVec2 clamped = IVec2{-5, 99}.clamped(IVec2{0, 0}, IVec2{10, 10});
    CHECK((clamped == IVec2{0, 10}));
    const Vec3 converted = IVec3{1, -2, 3}.to_vec3();
    CHECK_NEAR(converted.x, 1.0f, 0.0f);
    CHECK_NEAR(converted.y, -2.0f, 0.0f);
    CHECK_NEAR(converted.z, 3.0f, 0.0f);
    const Vec2 converted2 = IVec2{7, -8}.to_vec2();
    CHECK_NEAR(converted2.x, 7.0f, 0.0f);
    CHECK_NEAR(converted2.y, -8.0f, 0.0f);
}

} // namespace test_ivec

// ==== twovec (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_twovec {


namespace {

using namespace whale;
using namespace whale::twovec;

bool vec_eq(const Vec3& a, const Vec3& b) { return a.x == b.x && a.y == b.y && a.z == b.z; }

} // namespace

TEST_CASE(twovec_default_zero_and_fields) {
    const TwoVectors pair;
    CHECK(vec_eq(pair.v1, Vec3{0.0f, 0.0f, 0.0f}));
    CHECK(vec_eq(pair.v2, Vec3{0.0f, 0.0f, 0.0f}));
    const TwoVectors built{Vec3{1.0f, 2.0f, 3.0f}, Vec3{4.0f, 5.0f, 6.0f}};
    CHECK(built.v1.y == 2.0f);
    CHECK(built.v2.z == 6.0f);
}

TEST_CASE(twovec_componentwise_arithmetic) {
    const TwoVectors a{Vec3{1.0f, 2.0f, 3.0f}, Vec3{10.0f, 20.0f, 30.0f}};
    const TwoVectors b{Vec3{4.0f, 5.0f, 6.0f}, Vec3{40.0f, 50.0f, 60.0f}};
    CHECK(vec_eq((a + b).v1, Vec3{5.0f, 7.0f, 9.0f}));
    CHECK(vec_eq((a + b).v2, Vec3{50.0f, 70.0f, 90.0f}));
    CHECK(vec_eq((b - a).v1, Vec3{3.0f, 3.0f, 3.0f}));
    CHECK(vec_eq((a * b).v1, Vec3{4.0f, 10.0f, 18.0f}));
    CHECK(vec_eq((b / a).v2, Vec3{4.0f, 2.5f, 2.0f}));
    CHECK(vec_eq((-a).v2, Vec3{-10.0f, -20.0f, -30.0f}));
}

TEST_CASE(twovec_scalar_arithmetic_both_sides) {
    const TwoVectors a{Vec3{1.0f, 2.0f, 3.0f}, Vec3{4.0f, 5.0f, 6.0f}};
    CHECK(vec_eq((a * 2.0f).v2, Vec3{8.0f, 10.0f, 12.0f}));
    CHECK(vec_eq((2.0f * a).v1, Vec3{2.0f, 4.0f, 6.0f}));
    CHECK(vec_eq((a / 2.0f).v1, Vec3{0.5f, 1.0f, 1.5f}));
}

TEST_CASE(twovec_compound_assignment) {
    TwoVectors a{Vec3{1.0f, 2.0f, 3.0f}, Vec3{10.0f, 20.0f, 30.0f}};
    const TwoVectors b{Vec3{1.0f, 1.0f, 1.0f}, Vec3{2.0f, 2.0f, 2.0f}};
    a += b;
    CHECK(vec_eq(a.v1, Vec3{2.0f, 3.0f, 4.0f}));
    a -= b;
    CHECK(vec_eq(a.v2, Vec3{10.0f, 20.0f, 30.0f}));
    a *= 2.0f;
    CHECK(vec_eq(a.v1, Vec3{2.0f, 4.0f, 6.0f}));
    a /= 2.0f;
    CHECK(vec_eq(a.v1, Vec3{1.0f, 2.0f, 3.0f}));
    a *= TwoVectors{Vec3{2.0f, 2.0f, 2.0f}, Vec3{1.0f, 1.0f, 1.0f}};
    CHECK(vec_eq(a.v1, Vec3{2.0f, 4.0f, 6.0f}));
    CHECK(vec_eq(a.v2, Vec3{10.0f, 20.0f, 30.0f}));
}

TEST_CASE(twovec_equality_and_tolerance) {
    const TwoVectors a{Vec3{1.0f, 2.0f, 3.0f}, Vec3{4.0f, 5.0f, 6.0f}};
    const TwoVectors same{Vec3{1.0f, 2.0f, 3.0f}, Vec3{4.0f, 5.0f, 6.0f}};
    const TwoVectors off{Vec3{1.0f, 2.0f, 3.5f}, Vec3{4.0f, 5.0f, 6.0f}};
    CHECK(a == same);
    CHECK(!(a != same));
    CHECK(a != off);
    CHECK(a.equals(a));
    CHECK(a.equals(off, 0.5f)); // boundary: difference == tolerance passes
    CHECK(!a.equals(off, 0.25f));
    CHECK(!a.equals(off));
}

TEST_CASE(twovec_interleaved_indexing) {
    TwoVectors pair{Vec3{1.0f, 2.0f, 3.0f}, Vec3{4.0f, 5.0f, 6.0f}};
    CHECK(pair[0] == 1.0f); // v1.x
    CHECK(pair[1] == 4.0f); // v2.x
    CHECK(pair[2] == 2.0f); // v1.y
    CHECK(pair[3] == 5.0f); // v2.y
    CHECK(pair[4] == 3.0f); // v1.z
    CHECK(pair[5] == 6.0f); // v2.z

    pair[1] = 40.0f;
    pair[4] = 30.0f;
    CHECK(pair.v2.x == 40.0f);
    CHECK(pair.v1.z == 30.0f);

    CHECK(pair.component_at(6) == nullptr);
    CHECK(pair.component_at(-1) == nullptr);
    const TwoVectors& frozen = pair;
    CHECK(frozen.component_at(2) != nullptr && *frozen.component_at(2) == 2.0f);
    CHECK(frozen.component_at(7) == nullptr);
}

TEST_CASE(twovec_min_max_over_all_components) {
    const TwoVectors pair{Vec3{-5.0f, 2.0f, 3.0f}, Vec3{4.0f, -9.0f, 6.0f}};
    CHECK(pair.get_max() == 6.0f);
    CHECK(pair.get_min() == -9.0f);
    const TwoVectors flat;
    CHECK(flat.get_max() == 0.0f);
    CHECK(flat.get_min() == 0.0f);
}

TEST_CASE(twovec_to_string_format) {
    const TwoVectors pair{Vec3{1.0f, 2.5f, -3.0f}, Vec3{0.0f, 0.5f, 2.0f}};
    CHECK(pair.to_string() == "V1=(X=1 Y=2.5 Z=-3) V2=(X=0 Y=0.5 Z=2)");
}

} // namespace test_twovec

// ==== scatter_lfsr (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_scatter_lfsr {


namespace {

using namespace whale;
using namespace whale::lfsr;

bool is_permutation_of_range(std::vector<u32> values, u32 lo, u32 hi_inclusive) {
    std::sort(values.begin(), values.end());
    if (values.size() != static_cast<usize>(hi_inclusive - lo + 1)) {
        return false;
    }
    for (std::size_t i = 0; i < values.size(); ++i) {
        if (values[i] != lo + static_cast<u32>(i)) {
            return false;
        }
    }
    return true;
}

} // namespace

TEST_CASE(lfsr_golden_sequences_match_engine_scheme) {
    LinearFeedbackShiftRegister lfsr;
    const u32 expected4[] = {1, 3, 8, 2, 5, 12, 9, 4, 10, 6, 14, 13, 11, 7, 0};
    for (const u32 want : expected4) {
        CHECK(lfsr.next_value(4) == want);
    }
    CHECK(lfsr.next_value(4) == 1u); // second cycle repeats

    LinearFeedbackShiftRegister small;
    const u32 expected3[] = {1, 4, 2, 6, 5, 3, 0};
    for (const u32 want : expected3) {
        CHECK(small.next_value(3) == want);
    }
    CHECK(small.next_value(3) == 1u);
}

TEST_CASE(lfsr_eleven_bits_uses_corrected_taps) {
    LinearFeedbackShiftRegister lfsr;
    const u32 expected11[] = {1, 4, 9, 20, 41, 84, 169, 340};
    for (const u32 want : expected11) {
        CHECK(lfsr.next_value(11) == want);
    }
    CHECK(LinearFeedbackShiftRegister::period_for(11) == 2047u);
}

TEST_CASE(lfsr_full_period_permutation_every_width) {
    for (u32 bits = 2; bits <= 12; ++bits) {
        LinearFeedbackShiftRegister lfsr;
        const u32 period = LinearFeedbackShiftRegister::period_for(bits);
        std::vector<u32> values;
        values.reserve(period);
        for (u32 i = 0; i < period; ++i) {
            values.push_back(lfsr.next_value(bits));
        }
        // Permutation of [0, period - 1] == [0, 2^bits - 2].
        CHECK(is_permutation_of_range(values, 0, period - 1));
        CHECK(lfsr.state() == 1u); // back to the start state
    }
}

TEST_CASE(lfsr_with_last_covers_full_range) {
    for (u32 bits = 2; bits <= 12; ++bits) {
        LinearFeedbackShiftRegister lfsr;
        const u32 total = 1u << bits;
        std::vector<u32> values;
        values.reserve(total);
        for (u32 i = 0; i < total; ++i) {
            values.push_back(lfsr.next_value_with_last(bits));
        }
        CHECK(is_permutation_of_range(values, 0, total - 1));

        // The 2^bits - 1 sentinel value appears exactly once,
        // right after the closing 0 -> the cycle then repeats.
        const auto sentinel_pos = std::find(values.begin(), values.end(), total - 1);
        REQUIRE(sentinel_pos != values.end());
        CHECK(lfsr.next_value_with_last(bits) == values.front());
    }
}

TEST_CASE(lfsr_with_last_golden_tail_n4) {
    LinearFeedbackShiftRegister lfsr;
    u32 last_few[3] = {0, 0, 0};
    for (int i = 0; i < 16; ++i) {
        const u32 value = lfsr.next_value_with_last(4);
        last_few[0] = last_few[1];
        last_few[1] = last_few[2];
        last_few[2] = value;
    }
    CHECK(last_few[0] == 7u);
    CHECK(last_few[1] == 0u);
    CHECK(last_few[2] == 15u); // the inserted last value
    CHECK(lfsr.next_value_with_last(4) == 1u);
}

TEST_CASE(lfsr_invalid_widths_do_not_advance) {
    LinearFeedbackShiftRegister lfsr;
    CHECK(lfsr.next_value(4) == 1u);
    const u32 state_before = lfsr.state();
    CHECK(lfsr.next_value(0) == 0u);
    CHECK(lfsr.next_value(1) == 0u);
    CHECK(lfsr.next_value(13) == 0u);
    CHECK(lfsr.next_value_with_last(999) == 0u);
    CHECK(lfsr.state() == state_before);
    CHECK(!LinearFeedbackShiftRegister::is_valid_bits(1));
    CHECK(!LinearFeedbackShiftRegister::is_valid_bits(13));
    CHECK(LinearFeedbackShiftRegister::period_for(1) == 0u);
    CHECK(LinearFeedbackShiftRegister::period_for(13) == 0u);
}

TEST_CASE(lfsr_reset_restarts_sequence) {
    LinearFeedbackShiftRegister lfsr;
    (void)lfsr.next_value(5);
    (void)lfsr.next_value(5);
    lfsr.reset();
    CHECK(lfsr.state() == 1u);
    LinearFeedbackShiftRegister fresh;
    for (int i = 0; i < 10; ++i) {
        CHECK(lfsr.next_value(5) == fresh.next_value(5));
    }
}

} // namespace test_scatter_lfsr

// ==== statfloat_movingwindow (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_statfloat_movingwindow {


namespace {

using namespace whale;
using namespace whale::statfloat;

bool near(f64 a, f64 b, f64 tol = 1e-12) { return std::abs(a - b) <= tol; }

} // namespace

TEST_CASE(movingwindow_empty_average_is_zero) {
    const MovingWindowAverageFast<f64, 4> window;
    CHECK(window.get_average() == 0.0);
    CHECK(window.get_total() == 0.0);
    CHECK(window.get_count() == 0);
    CHECK(window.empty());
    CHECK(!window.is_full());
    CHECK((MovingWindowAverageFast<f64, 4>::capacity == 4));
}

TEST_CASE(movingwindow_fill_phase_averages_over_seen) {
    MovingWindowAverageFast<f64, 4> window;
    window.push_value(2.0);
    CHECK(window.get_average() == 2.0);
    window.push_value(4.0);
    CHECK(window.get_average() == 3.0);
    window.push_value(6.0);
    CHECK(window.get_average() == 4.0);
    window.push_value(8.0);
    CHECK(window.get_average() == 5.0);
    CHECK(window.is_full());
    CHECK(window.get_count() == 4);
    CHECK(window.get_total() == 20.0);
}

TEST_CASE(movingwindow_eviction_is_fifo) {
    MovingWindowAverageFast<f64, 4> window;
    window.push_value(2.0);
    window.push_value(4.0);
    window.push_value(6.0);
    window.push_value(8.0);
    window.push_value(10.0); // evicts 2
    CHECK(window.get_average() == 7.0);
    window.push_value(12.0); // evicts 4
    CHECK(window.get_average() == 9.0);
    CHECK(window.get_total() == 36.0);
    CHECK(window.get_count() == 4);
}

TEST_CASE(movingwindow_matches_naive_window_oracle) {
    MovingWindowAverageFast<f64, 7> window;
    std::deque<f64> oracle;
    // Deterministic pseudo-random stream.
    unsigned state = 12345u;
    for (int i = 0; i < 500; ++i) {
        state = state * 1664525u + 1013904223u;
        const f64 value = static_cast<f64>((state >> 8) % 1000u) / 16.0;
        window.push_value(value);
        oracle.push_back(value);
        if (oracle.size() > 7) {
            oracle.pop_front();
        }
        f64 sum = 0.0;
        for (const f64 held : oracle) {
            sum += held;
        }
        CHECK(near(window.get_average(), sum / static_cast<f64>(oracle.size()), 1e-9));
        CHECK(window.get_count() == static_cast<int>(oracle.size()));
    }
}

TEST_CASE(movingwindow_size_one_tracks_latest) {
    MovingWindowAverageFast<f64, 1> window;
    window.push_value(3.5);
    CHECK(window.get_average() == 3.5);
    window.push_value(-2.0);
    CHECK(window.get_average() == -2.0);
    CHECK(window.is_full());
}

TEST_CASE(movingwindow_int_truncates_like_engine) {
    MovingWindowAverageFast<int, 3> window;
    window.push_value(1);
    window.push_value(2);
    CHECK(window.get_average() == 1); // 3/2 in int
    window.push_value(3);
    CHECK(window.get_average() == 2);
    window.push_value(4); // evicts 1 -> (2+3+4)/3
    CHECK(window.get_average() == 3);
}

TEST_CASE(movingwindow_reset_restarts) {
    MovingWindowAverageFast<f64, 2> window;
    window.push_value(10.0);
    window.push_value(20.0);
    window.reset();
    CHECK(window.empty());
    CHECK(window.get_average() == 0.0);
    window.push_value(4.0);
    CHECK(window.get_average() == 4.0);
    CHECK(window.get_count() == 1);
}

TEST_CASE(movingwindow_runtime_sized_twin) {
    MovingWindowAverage<f64> window{3};
    CHECK(window.capacity() == 3u);
    window.push_value(3.0);
    window.push_value(6.0);
    CHECK(window.get_average() == 4.5);
    window.push_value(9.0);
    CHECK(window.is_full());
    window.push_value(12.0);
    CHECK(window.get_average() == 9.0);

    window.resize_window(2);
    CHECK(window.empty());
    CHECK(window.capacity() == 2u);
    window.push_value(1.0);
    window.push_value(3.0);
    CHECK(window.get_average() == 2.0);
}

TEST_CASE(movingwindow_zero_size_runtime_is_frozen) {
    MovingWindowAverage<f64> window{0};
    window.push_value(42.0);
    CHECK(window.get_average() == 0.0);
    CHECK(window.empty());
    CHECK(!window.is_full());
}

} // namespace test_statfloat_movingwindow

// ==== measure_unitconv (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_measure_unitconv {


namespace {

using namespace whale;
using namespace whale::measure;

bool near(f64 a, f64 b, f64 tol = 1e-9) { return std::abs(a - b) <= tol; }

} // namespace

TEST_CASE(unitconv_distance_conversions) {
    CHECK(near(convert(1000.0, Unit::Millimeters, Unit::Meters), 1.0));
    CHECK(near(convert(1.0, Unit::Kilometers, Unit::Meters), 1000.0));
    CHECK(near(convert(1.0, Unit::Inches, Unit::Centimeters), 2.54, 1e-6));
    CHECK(near(convert(12.0, Unit::Inches, Unit::Feet), 1.0, 1e-6));
    CHECK(near(convert(1.0, Unit::Miles, Unit::Feet), 5280.0, 1e-3));
    CHECK(near(convert(2.0, Unit::Lightyears, Unit::Kilometers), 2.0 * 9.4605284e12, 1.0));
    CHECK(near(convert(1.0, Unit::Micrometers, Unit::Millimeters), 0.001));
}

TEST_CASE(unitconv_angle_and_speed) {
    CHECK(near(convert(3.141592653589793, Unit::Radians, Unit::Degrees), 180.0, 1e-9));
    CHECK(near(convert(180.0, Unit::Degrees, Unit::Radians), 3.141592653589793, 1e-12));
    CHECK(near(convert(100.0, Unit::KilometersPerHour, Unit::MetersPerSecond), 100.0 / 3.6, 1e-9));
    CHECK(near(convert(60.0, Unit::MilesPerHour, Unit::KilometersPerHour), 96.5606, 1e-3));
    CHECK(near(convert(1.0, Unit::RadiansPerSecond, Unit::DegreesPerSecond), 57.29577951308232, 1e-9));
    CHECK(near(convert(980.665, Unit::CentimetersPerSecondSquared, Unit::MetersPerSecondSquared),
               9.80665, 1e-9));
}

TEST_CASE(unitconv_temperature_affine) {
    CHECK(near(convert(0.0, Unit::Celsius, Unit::Kelvin), 273.15));
    CHECK(near(convert(273.15, Unit::Kelvin, Unit::Celsius), 0.0));
    CHECK(near(convert(32.0, Unit::Farenheit, Unit::Celsius), 0.0, 1e-9));
    CHECK(near(convert(212.0, Unit::Farenheit, Unit::Celsius), 100.0, 1e-9));
    CHECK(near(convert(100.0, Unit::Celsius, Unit::Farenheit), 212.0, 1e-9));
    CHECK(near(convert(-40.0, Unit::Celsius, Unit::Farenheit), -40.0, 1e-9));
    CHECK(near(convert(0.0, Unit::Kelvin, Unit::Farenheit), -459.67, 1e-9));
}

TEST_CASE(unitconv_mass_force_density) {
    CHECK(near(convert(1000.0, Unit::Grams, Unit::Kilograms), 1.0));
    CHECK(near(convert(1.0, Unit::MetricTons, Unit::Kilograms), 1000.0));
    CHECK(near(convert(16.0, Unit::Ounces, Unit::Pounds), 1.0, 1e-9));
    CHECK(near(convert(1.0, Unit::Pounds, Unit::Grams), 453.592, 1e-6));
    CHECK(near(convert(1.0, Unit::PoundsForce, Unit::Newtons), 4.44822162, 1e-9));
    CHECK(near(convert(1.0, Unit::KilogramsForce, Unit::Newtons), 9.80665, 1e-9));
    CHECK(near(convert(1000.0, Unit::KilogramsPerCubicMeter, Unit::GramsPerCubicCentimeter), 1.0));
    CHECK(near(convert(1.0, Unit::NewtonMeters, Unit::KilogramCentimetersSquaredPerSecondSquared),
               10000.0, 1e-6));
}

TEST_CASE(unitconv_time_frequency_data) {
    CHECK(near(convert(3600.0, Unit::Seconds, Unit::Hours), 1.0));
    CHECK(near(convert(1.0, Unit::Days, Unit::Hours), 24.0));
    CHECK(near(convert(1.0, Unit::Years, Unit::Days), 365.242, 1e-9));
    CHECK(near(convert(1.0, Unit::Months, Unit::Days), 365.242 / 12.0, 1e-9));
    CHECK(near(convert(1.0, Unit::Nanoseconds, Unit::Seconds), 1e-9, 1e-18));
    CHECK(near(convert(60.0, Unit::Minutes, Unit::Seconds), 3600.0));
    CHECK(near(convert(1000.0, Unit::Hertz, Unit::Kilohertz), 1.0));
    CHECK(near(convert(60.0, Unit::RevolutionsPerMinute, Unit::Hertz), 1.0, 1e-9));
    CHECK(near(convert(1.0, Unit::Gigabytes, Unit::Megabytes), 1024.0));
    CHECK(near(convert(1024.0, Unit::Bytes, Unit::Kilobytes), 1.0));
    CHECK(near(convert(50.0, Unit::Percentage, Unit::Multiplier), 0.5));
    CHECK(near(convert(1.0, Unit::MegaPascals, Unit::Pascals), 1000000.0));
    CHECK(near(convert(1.0, Unit::SquareKilometers, Unit::SquareMeters), 1000000.0));
}

TEST_CASE(unitconv_incompatible_passes_through) {
    // Engine parity: convert() returns the value unchanged.
    CHECK(convert(42.0, Unit::Meters, Unit::Kilograms) == 42.0);
    CHECK(convert(42.0, Unit::Meters, Unit::Unspecified) == 42.0);
    CHECK(convert(42.0, Unit::Unspecified, Unit::Meters) == 42.0);
    CHECK(convert(42.0, Unit::Meters, Unit::Meters) == 42.0);
    // Whale strict variant reports incompatible pairs.
    CHECK(!try_convert(42.0, Unit::Meters, Unit::Kilograms).has_value());
    CHECK(try_convert(42.0, Unit::Meters, Unit::Unspecified).value_or(-1.0) == 42.0);
    CHECK(are_units_compatible(Unit::Meters, Unit::Feet));
    CHECK(are_units_compatible(Unit::Unspecified, Unit::Feet));
    CHECK(!are_units_compatible(Unit::Meters, Unit::Seconds));
    CHECK(is_unit_of_type(Unit::Meters, UnitType::Distance));
    CHECK(!is_unit_of_type(Unit::Unspecified, UnitType::Distance));
    CHECK(unit_type_of(Unit::Unspecified) == UnitType::NumberOf);
    CHECK(unit_type_of(Unit::CandelaPerMeter2) == UnitType::Luminance);
    CHECK(unit_type_of(Unit::KilogramMeters) == UnitType::PositionalImpulse);
    CHECK(unit_type_of(Unit::NewtonSeconds) == UnitType::Impulse);
}

TEST_CASE(unitconv_names_abbreviations_and_parse) {
    CHECK(unit_name(Unit::Meters) == "Meters");
    CHECK(unit_name(Unit::KilometersPerHour) == "KilometersPerHour");
    CHECK(unit_name(Unit::Unspecified) == "Unspecified");
    CHECK(display_string(Unit::Meters) == "m");
    CHECK(display_string(Unit::KilometersPerHour) == "km/h");
    CHECK(display_string(Unit::Unspecified).empty());

    CHECK(unit_from_string("meters").value_or(Unit::Unspecified) == Unit::Meters);
    CHECK(unit_from_string("KM/H").value_or(Unit::Unspecified) == Unit::KilometersPerHour);
    CHECK(unit_from_string("m").value_or(Unit::Unspecified) == Unit::Meters);
    CHECK(unit_from_string("Radians").value_or(Unit::Unspecified) == Unit::Radians);
    CHECK(!unit_from_string("furlongs").has_value());
    CHECK(!unit_from_string("").has_value());
}

TEST_CASE(unitconv_unit_value_wrapper) {
    const UnitValue length{1.0, Unit::Kilometers};
    const auto meters = length.convert_to(Unit::Meters);
    REQUIRE(meters.has_value());
    CHECK(meters->value == 1000.0);
    CHECK(meters->unit == Unit::Meters);
    CHECK(!length.convert_to(Unit::Seconds).has_value());

    CHECK((UnitValue{1000.0, Unit::Meters} == UnitValue{1.0, Unit::Kilometers}));
    CHECK((UnitValue{1.0, Unit::Meters} != UnitValue{1000.0, Unit::Kilometers}));
    // Unspecified compares raw values.
    CHECK((UnitValue{2.0, Unit::Unspecified} == UnitValue{2.0, Unit::Meters}));
    // Incompatible specified units are never equal.
    CHECK((UnitValue{2.0, Unit::Meters} != UnitValue{2.0, Unit::Seconds}));
}

TEST_CASE(unitconv_identity_types_pass_through) {
    // Types without unification cases in the engine convert to
    // the numeric value unchanged even between distinct units.
    CHECK(convert(12.0, Unit::CandelaPerMeter2, Unit::Nit) == 12.0);
    CHECK(convert(12.0, Unit::Decibels, Unit::Decibels) == 12.0);
    CHECK(try_convert(12.0, Unit::CandelaPerMeter2, Unit::Nit).value_or(-1.0) == 12.0);
}

} // namespace test_measure_unitconv

// ==== aes (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_aes {


namespace {

using namespace whale;
using namespace whale::aes;

std::vector<u8> from_hex(std::string_view hex) {
    std::vector<u8> out;
    out.reserve(hex.size() / 2);
    const auto digit = [](char c) -> u32 {
        if (c >= '0' && c <= '9') {
            return static_cast<u32>(c - '0');
        }
        if (c >= 'a' && c <= 'f') {
            return static_cast<u32>(c - 'a' + 10);
        }
        return static_cast<u32>(c - 'A' + 10);
    };
    for (std::size_t i = 0; i + 1 < hex.size(); i += 2) {
        out.push_back(static_cast<u8>((digit(hex[i]) << 4) | digit(hex[i + 1])));
    }
    return out;
}

Key key_from_hex(std::string_view hex) {
    Key key;
    const std::vector<u8> bytes = from_hex(hex);
    for (std::size_t i = 0; i < bytes.size() && i < key.bytes.size(); ++i) {
        key.bytes[i] = bytes[i];
    }
    return key;
}

std::array<u8, kBlockSize> block_from_hex(std::string_view hex) {
    std::array<u8, kBlockSize> block{};
    const std::vector<u8> bytes = from_hex(hex);
    for (std::size_t i = 0; i < bytes.size() && i < block.size(); ++i) {
        block[i] = bytes[i];
    }
    return block;
}

std::vector<u8> first_bytes(const std::vector<u8>& bytes, std::size_t count) {
    return std::vector<u8>(bytes.begin(), bytes.begin() + static_cast<std::ptrdiff_t>(count));
}

} // namespace

TEST_CASE(aes_block_fips197_vector) {
    // FIPS-197 Appendix B AES-256 example.
    Key key;
    for (u32 i = 0; i < kKeySize; ++i) {
        key.bytes[i] = static_cast<u8>(i);
    }
    const auto input = block_from_hex("00112233445566778899aabbccddeeff");
    const auto expected = block_from_hex("8ea2b7ca516745bfeafc49904b496089");

    std::array<u8, kBlockSize> output{};
    CHECK(encrypt_block(key, input, output));
    CHECK(output == expected);

    std::array<u8, kBlockSize> restored{};
    CHECK(decrypt_block(key, expected, restored));
    CHECK(restored == input);
}

TEST_CASE(aes_block_zero_key_vector) {
    const Key key{};
    const std::array<u8, kBlockSize> zero{};
    const auto expected = block_from_hex("dc95c078a2408989ad48a21492842087");

    std::array<u8, kBlockSize> output{};
    CHECK(encrypt_block(key, zero, output));
    CHECK(output == expected);
}

TEST_CASE(aes_key_helpers) {
    Key key = key_from_hex("000102030405060708090a0b0c0d0e0f101112131415161718191a1b1c1d1e1f");
    CHECK(key.valid());
    CHECK(key.bytes[0] == 0u);
    CHECK(key.bytes[31] == 31u);

    const Key zero{};
    CHECK(!zero.valid());

    Key copy = key;
    CHECK(copy == key);
    copy.reset();
    CHECK(!copy.valid());

    const std::vector<u8> raw = from_hex("ffeeddccbbaa9988776655443322110000112233445566778899aabbccddeeff");
    Key parsed;
    CHECK(key_from_bytes(raw.data(), raw.size(), parsed));
    CHECK(parsed.bytes[0] == 0xFFu);
    CHECK(parsed.bytes[31] == 0xFFu);

    Key untouched = key;
    CHECK(!key_from_bytes(raw.data(), 31, untouched));
    CHECK(untouched == key);
    CHECK(!key_from_bytes(nullptr, kKeySize, untouched));
}

TEST_CASE(aes_ecb_blocks_and_roundtrip) {
    const Key key = key_from_hex("603deb1015ca71be2b73aef0857d77811f352c073b6108d72d9810a30914dff4");
    std::vector<u8> data = from_hex(
        "6bc1bee22e409f96e93d7e117393172a"
        "ae2d8a571e03ac9c9eb76fac45af8e51"
        "30c81c46a35ce411e5fbc1191a0a52ef");
    const std::vector<u8> original = data;
    CHECK(encrypt_ecb(data.data(), data.size(), key));
    CHECK(!(data == original));
    CHECK(decrypt_ecb(data.data(), data.size(), key));
    CHECK(data == original);

    // Span form agrees with the pointer form on empty input.
    CHECK(encrypt_ecb(std::span<u8>{}, key));
}

TEST_CASE(aes_ecb_failsafe) {
    const Key key = key_from_hex("603deb1015ca71be2b73aef0857d77811f352c073b6108d72d9810a30914dff4");
    std::vector<u8> data = from_hex("00112233445566778899aabbccddeeff00");
    const std::vector<u8> original = data;
    CHECK(!encrypt_ecb(data.data(), data.size(), key));
    CHECK(data == original);
    CHECK(!decrypt_ecb(data.data(), 17, key));
    CHECK(data == original);

    const Key zero{};
    std::vector<u8> block = from_hex("00112233445566778899aabbccddeeff");
    const std::vector<u8> block_before = block;
    CHECK(!encrypt_ecb(block.data(), block.size(), zero));
    CHECK(!decrypt_ecb(block.data(), block.size(), zero));
    CHECK(block == block_before);
}

TEST_CASE(aes_ctr_sp800_38a_vectors) {
    // SP 800-38A F.5.5 CTR-AES256 (counter carries ff00/ff01/ff02).
    const Key key = key_from_hex("603deb1015ca71be2b73aef0857d77811f352c073b6108d72d9810a30914dff4");
    const std::array<u8, kCtrIvSize> iv = block_from_hex("f0f1f2f3f4f5f6f7f8f9fafbfcfdfeff");
    const std::vector<u8> plaintext = from_hex(
        "6bc1bee22e409f96e93d7e117393172a"
        "ae2d8a571e03ac9c9eb76fac45af8e51"
        "30c81c46a35ce411e5fbc1191a0a52ef"
        "f69f2445df4f9b17ad2b417be66c3710");
    const std::vector<u8> expected = from_hex(
        "601ec313775789a5b7a7f504bbf3d228"
        "f443e3ca4d62b59aca84e990cacaf5c52b"
        "0930daa23de94ce87017ba2d84988ddfc9c5"
        "8db67aada613c2dd08457941a6");

    std::vector<u8> data = plaintext;
    CHECK(ctr_crypt(data.data(), data.size(), key, iv));
    CHECK(data == expected);
    // CTR is symmetric: applying it again restores the plaintext.
    CHECK(ctr_crypt(data.data(), data.size(), key, iv));
    CHECK(data == plaintext);

    // Partial final block XORs a prefix of the keystream block.
    std::vector<u8> partial = first_bytes(plaintext, 20);
    CHECK(ctr_crypt(partial.data(), partial.size(), key, iv));
    CHECK(partial == first_bytes(expected, 20));
}

TEST_CASE(aes_gcm_empty_plaintext_vector) {
    const Key key{};
    const std::array<u8, kGcmIvSize> iv{};
    const std::vector<u8> expected_tag = from_hex("530f8afbc74536b9a963b4f1c4cb738b");

    std::array<u8, kGcmTagSize> tag{};
    CHECK(gcm_encrypt(nullptr, 0, key, iv.data(), iv.size(), tag.data(), tag.size()));
    CHECK((std::vector<u8>(tag.begin(), tag.end()) == expected_tag));

    CHECK(gcm_decrypt(nullptr, 0, key, iv.data(), iv.size(), tag.data(), tag.size()));
    std::array<u8, kGcmTagSize> wrong = tag;
    wrong[0] = static_cast<u8>(wrong[0] ^ 0xFFu);
    CHECK(!gcm_decrypt(nullptr, 0, key, iv.data(), iv.size(), wrong.data(), wrong.size()));
}

TEST_CASE(aes_gcm_with_aad_vector) {
    const Key key =
        key_from_hex("feffe9928665731c6d6a8f9467308308feffe9928665731c6d6a8f9467308308");
    const std::array<u8, kGcmIvSize> iv = [] {
        std::array<u8, kGcmIvSize> value{};
        const std::vector<u8> bytes = from_hex("cafebabefacedbaddecaf888");
        for (std::size_t i = 0; i < bytes.size(); ++i) {
            value[i] = bytes[i];
        }
        return value;
    }();
    const std::vector<u8> plaintext = from_hex(
        "d9313225f88406e5a55909c5aff5269a86a7a9531534f7da2e4c303"
        "d8a318a721c3c0c95956809532fcf0e2449a6b525b16aedf5aa0de657ba637b39");
    const std::vector<u8> aad = from_hex("feedfacedeadbeeffeedfacedeadbeefabaddad2");
    const std::vector<u8> expected_cipher = from_hex(
        "522dc1f099567d07f47f37a32a84427d643a8cdcbfe5c0c97598a2bd2555d1aa8cb08e4"
        "8590dbb3da7b08b1056828838c5f61e6393ba7a0abcc9f662");
    const std::vector<u8> expected_tag = from_hex("76fc6ece0f4e1768cddf8853bb2d551b");

    std::vector<u8> data = plaintext;
    std::array<u8, kGcmTagSize> tag{};
    CHECK(gcm_encrypt(data.data(), data.size(), key, iv.data(), iv.size(), tag.data(), tag.size(),
                      aad.data(), aad.size()));
    CHECK(data == expected_cipher);
    CHECK((std::vector<u8>(tag.begin(), tag.end()) == expected_tag));

    CHECK(gcm_decrypt(data.data(), data.size(), key, iv.data(), iv.size(), tag.data(), tag.size(),
                      aad.data(), aad.size()));
    CHECK(data == plaintext);

    // Truncated 8-byte tag: first bytes verify, anything else fails.
    std::vector<u8> truncated = expected_cipher;
    CHECK(gcm_decrypt(truncated.data(), truncated.size(), key, iv.data(), iv.size(),
                      expected_tag.data(), 8, aad.data(), aad.size()));
    CHECK(truncated == plaintext);
}

TEST_CASE(aes_gcm_arbitrary_iv_vectors) {
    Key key;
    for (u32 i = 0; i < kKeySize; ++i) {
        key.bytes[i] = static_cast<u8>(i);
    }

    // 16-byte IV derives J0 through GHASH.
    const std::vector<u8> iv16 = from_hex("000102030405060708090a0b0c0d0e0f");
    std::vector<u8> data = from_hex("00112233445566778899aabbccddeeff");
    std::array<u8, kGcmTagSize> tag{};
    CHECK(gcm_encrypt(data.data(), data.size(), key, iv16.data(), iv16.size(), tag.data(),
                      tag.size()));
    CHECK(data == from_hex("677d82457db12c5f156671929979c24c"));
    CHECK((std::vector<u8>(tag.begin(), tag.end()) == from_hex("8bce5445f352725d1a3583dc109fcb87")));

    // 8-byte IV, 20-byte plaintext.
    const std::vector<u8> iv8 = from_hex("cafebabefacedbad");
    std::vector<u8> data8(20);
    for (u32 i = 0; i < 20; ++i) {
        data8[i] = static_cast<u8>(i);
    }
    std::array<u8, kGcmTagSize> tag8{};
    CHECK(gcm_encrypt(data8.data(), data8.size(), key, iv8.data(), iv8.size(), tag8.data(),
                      tag8.size()));
    CHECK(data8 == from_hex("7e77a390e08a0a30518c30a7161150f285104ed3"));
    CHECK((std::vector<u8>(tag8.begin(), tag8.end()) == from_hex("c5691c9c33159bb1339995da74c744d7")));
    CHECK(gcm_decrypt(data8.data(), data8.size(), key, iv8.data(), iv8.size(), tag8.data(),
                      tag8.size()));
    std::vector<u8> restored(20);
    for (u32 i = 0; i < 20; ++i) {
        restored[i] = static_cast<u8>(i);
    }
    CHECK(data8 == restored);
}

TEST_CASE(aes_gcm_tamper_leaves_data_untouched) {
    const Key key = key_from_hex("603deb1015ca71be2b73aef0857d77811f352c073b6108d72d9810a30914dff4");
    const std::array<u8, kGcmIvSize> iv = [] {
        std::array<u8, kGcmIvSize> value{};
        const std::vector<u8> bytes = from_hex("000102030405060708090a0b");
        for (std::size_t i = 0; i < bytes.size(); ++i) {
            value[i] = bytes[i];
        }
        return value;
    }();
    const std::vector<u8> aad = from_hex("feedfacedeadbeeffeedfacedeadbeefabaddad2");
    std::vector<u8> data = from_hex("6bc1bee22e409f96e93d7e117393172aae2d8a571e03ac9c9eb76fac45af8e51");
    std::array<u8, kGcmTagSize> tag{};
    CHECK(gcm_encrypt(data.data(), data.size(), key, iv.data(), iv.size(), tag.data(), tag.size(),
                      aad.data(), aad.size()));
    const std::vector<u8> ciphertext = data;

    std::vector<u8> tampered = ciphertext;
    tampered[3] = static_cast<u8>(tampered[3] ^ 0x01u);
    CHECK(!gcm_decrypt(tampered.data(), tampered.size(), key, iv.data(), iv.size(), tag.data(),
                       tag.size(), aad.data(), aad.size()));
    CHECK(tampered == [&ciphertext] {
        std::vector<u8> copy = ciphertext;
        copy[3] = static_cast<u8>(copy[3] ^ 0x01u);
        return copy;
    }());

    std::vector<u8> bad_aad = aad;
    bad_aad[0] = static_cast<u8>(bad_aad[0] ^ 0x01u);
    std::vector<u8> attempt = ciphertext;
    CHECK(!gcm_decrypt(attempt.data(), attempt.size(), key, iv.data(), iv.size(), tag.data(),
                       tag.size(), bad_aad.data(), bad_aad.size()));
    CHECK(attempt == ciphertext);

    // Empty tags are refused outright, on both paths, buffers untouched.
    std::vector<u8> attempt2 = ciphertext;
    CHECK(!gcm_decrypt(attempt2.data(), attempt2.size(), key, iv.data(), iv.size(), tag.data(), 0,
                       aad.data(), aad.size()));
    CHECK(attempt2 == ciphertext);
    std::vector<u8> plaintext = from_hex("6bc1bee22e409f96e93d7e117393172a");
    const std::vector<u8> plaintext_before = plaintext;
    CHECK(!gcm_encrypt(plaintext.data(), plaintext.size(), key, iv.data(), iv.size(), tag.data(),
                       0, aad.data(), aad.size()));
    CHECK(plaintext == plaintext_before);
}

TEST_CASE(aes_gcm_fixed_iv_roundtrip) {
    const Key key = key_from_hex("603deb1015ca71be2b73aef0857d77811f352c073b6108d72d9810a30914dff4");
    const std::array<u8, kGcmIvSize> iv = [] {
        std::array<u8, kGcmIvSize> value{};
        const std::vector<u8> bytes = from_hex("cafebabefacedbaddecaf888");
        for (std::size_t i = 0; i < bytes.size(); ++i) {
            value[i] = bytes[i];
        }
        return value;
    }();
    std::vector<u8> data = from_hex("6bc1bee22e409f96e93d7e117393172aae2d8a571e03ac9c9eb76fac45af8e51");
    const std::vector<u8> plaintext = data;
    std::array<u8, kGcmTagSize> tag{};
    CHECK(gcm_encrypt_fixed_iv(data.data(), data.size(), key, iv, tag.data(), tag.size()));
    CHECK(gcm_decrypt_fixed_iv(data.data(), data.size(), key, iv, tag.data(), tag.size()));
    CHECK(data == plaintext);
}

} // namespace test_aes

// ==== doublefloat (merged into tests/unit/core/test_core_features.cpp) ====
namespace test_doublefloat {


namespace {

using namespace whale;
using namespace whale::doublefloat;

bool near64(f64 a, f64 b, f64 tol = 1e-12) { return std::abs(a - b) <= tol; }

bool vec_eq(const Vec3& a, const Vec3& b) { return a.x == b.x && a.y == b.y && a.z == b.z; }

bool near3(const Vec3& a, const Vec3& b, f32 tol = 1e-4f) {
    return std::abs(a.x - b.x) <= tol && std::abs(a.y - b.y) <= tol &&
           std::abs(a.z - b.z) <= tol;
}

} // namespace

TEST_CASE(doublefloat_scalar_split_roundtrip) {
    const DfScalar plain = DfScalar::from_f64(2.5);
    CHECK(plain.high == 2.5f);
    CHECK(plain.low == 0.0f);
    CHECK(plain.to_f64() == 2.5);

    // 1 + 2^-30 is not representable in fp32; the low term carries it.
    const f64 precise = 1.0 + 0x1p-30;
    const DfScalar split = DfScalar::from_f64(precise);
    CHECK(split.high == 1.0f);
    CHECK(split.low > 0.0f);
    CHECK(near64(split.to_f64(), precise, 1e-18));

    const DfScalar manual{1.5f, 0.25f};
    CHECK(manual.to_f64() == 1.75);

    const DfScalar negative = DfScalar::from_f64(-123456.75);
    CHECK(negative.high == -123456.75f);
    CHECK(near64(negative.to_f64(), -123456.75, 1e-9));
}

TEST_CASE(doublefloat_vec3_split_and_accessors) {
    const DfVec3 value = DfVec3::from_f64({1.0 + 0x1p-30, -2.0, 3.25});
    CHECK(value.x().high == 1.0f);
    CHECK(value.x().low > 0.0f);
    CHECK(value.y().to_f64() == -2.0);
    CHECK(value.z().high == 3.25f);
    const std::array<f64, 3> roundtrip = value.to_f64();
    CHECK(near64(roundtrip[0], 1.0 + 0x1p-30, 1e-18));
    CHECK(roundtrip[1] == -2.0);
    CHECK(roundtrip[2] == 3.25);

    const DfVec3 manual{Vec3{1.0f, 2.0f, 3.0f}, Vec3{0.5f, 0.25f, 0.125f}};
    CHECK(manual.z().to_f64() == 3.125);
}

TEST_CASE(doublefloat_vec2_vec4_accessors) {
    const DfVec2 v2 = DfVec2::from_f64({0.5, -0.25});
    CHECK(v2.x().to_f64() == 0.5);
    CHECK(v2.y().to_f64() == -0.25);

    const DfVec4 v4 = DfVec4::from_f64({1.0, 2.0, 3.0, 4.0});
    CHECK(v4.w().to_f64() == 4.0);
    CHECK(v4.high.w == 4.0f);
    const std::array<f64, 4> all = v4.to_f64();
    CHECK(all[0] == 1.0 && all[3] == 4.0);
}

TEST_CASE(doublefloat_precision_predicate) {
    CHECK(matrix_origin_within_precision(Mat4::identity()));
    Mat4 far = Mat4::translation(Vec3{3000000.0f, 0.0f, 0.0f});
    CHECK(!matrix_origin_within_precision(far));
    Mat4 edge = Mat4::translation(Vec3{kMaxSafeOrigin, -kMaxSafeOrigin, 0.0f});
    CHECK(matrix_origin_within_precision(edge));
    CHECK(kMaxSafeOrigin == 2097151.0f);
}

TEST_CASE(doublefloat_to_relative_world_identity_origin) {
    const Mat4 to_world = Mat4::translation(Vec3{10.0f, 20.0f, 30.0f});
    const DfMatrix relative = DfMatrix::make_to_relative_world(Vec3{0.0f, 0.0f, 0.0f}, to_world);
    CHECK(near3(relative.transform_point(Vec3{1.0f, 1.0f, 1.0f}), Vec3{11.0f, 21.0f, 31.0f}));
}

TEST_CASE(doublefloat_to_relative_world_with_origin) {
    const Vec3 origin{100.0f, 200.0f, 300.0f};
    const Mat4 to_world = Mat4::translation(Vec3{10.0f, 20.0f, 30.0f});
    const DfMatrix relative = DfMatrix::make_to_relative_world(origin, to_world);
    // (point - origin) through the matrix, then + origin:
    // translation-only matrix gives point + (10,20,30) overall.
    CHECK(near3(relative.transform_point(Vec3{1.0f, 2.0f, 3.0f}), Vec3{11.0f, 22.0f, 33.0f}));
    CHECK(vec_eq(relative.post_translation, origin));
}

TEST_CASE(doublefloat_clamped_relative_world) {
    const Vec3 origin{0.0f, 0.0f, 0.0f};
    const Mat4 to_world = Mat4::translation(Vec3{5000000.0f, -5000000.0f, 3.0f});
    const DfMatrix clamped = DfMatrix::make_clamped_to_relative_world(origin, to_world);
    CHECK(vec_eq(DfMatrix::to_world_origin(clamped.m),
                 Vec3{kMaxSafeOrigin, -kMaxSafeOrigin, 3.0f}));
    // Within range the clamp is a no-op on the origin column.
    const Mat4 near_world = Mat4::translation(Vec3{100.0f, 200.0f, 300.0f});
    const DfMatrix untouched =
        DfMatrix::make_clamped_to_relative_world(Vec3{50.0f, 50.0f, 50.0f}, near_world);
    CHECK(vec_eq(DfMatrix::to_world_origin(untouched.m), Vec3{50.0f, 150.0f, 250.0f}));
}

TEST_CASE(doublefloat_inverse_relative_world) {
    const Vec3 origin{1000.0f, 2000.0f, 3000.0f};
    const Mat4 from_world = Mat4::identity();
    const DfInverseMatrix inverse = DfInverseMatrix::make_from_relative_world(origin, from_world);
    CHECK(vec_eq(inverse.pre_translation, origin));
    // (p - origin) through translation(+origin) * I == p.
    CHECK(near3(inverse.transform_point(Vec3{5.0f, 6.0f, 7.0f}), Vec3{5.0f, 6.0f, 7.0f}));

    const Mat4 scaled = Mat4::scale(Vec3{2.0f, 2.0f, 2.0f});
    const DfInverseMatrix scaled_inverse =
        DfInverseMatrix::make_from_relative_world(Vec3{10.0f, 0.0f, 0.0f}, scaled);
    // p - (10,0,0) = (1,0,0); T(10,0,0)*S * (1,0,0) = S*(1,0,0) + (10,0,0) = (12,0,0).
    CHECK(near3(scaled_inverse.transform_point(Vec3{11.0f, 0.0f, 0.0f}), Vec3{12.0f, 0.0f, 0.0f}));
}

} // namespace test_doublefloat
