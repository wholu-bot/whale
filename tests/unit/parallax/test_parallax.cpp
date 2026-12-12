#include "whale/parallax/Parallax.h"
#include "test_framework.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace {

using namespace whale;
using namespace whale::parallax;

// Tolerances come from a fixed-seed probe of the same constructions (float
// module formulas against double oracles written from the geometry: slab
// exits, generic quadratics, clamp-plus-L1 distances):
//   * box exit parameter vs the slab oracle: max 1.86e-6 over 20000 random
//     rotations and interior points; the local hit's largest |component|
//     sits on 1 to 1.65e-6;
//   * sphere hit radius: max 1.55e-5 over the probe's geometries (radii to
//     4.5, points to ~13 units out, where the discriminant cancels); the
//     parameter vs the generic quadratic: max 6.32e-5;
//   * ellipsoid local hit length vs 1: max 2.61e-6; parameter vs the
//     quadratic oracle: max 1.72e-6;
//   * diffuse variant inside the box: the raw exit peaked at 5.142 over
//     random rotations with per-axis direction scales in [0.5, 2.5], and the
//     result matched `world_position + 1000 * normal - (capture + offset)`
//     exactly (0.0) in float;
//   * box falloff vs the clamp-plus-L1 oracle: max 9.91e-8;
//   * parallel-axis box rays: parameter vs the slab oracle ignoring the
//     zero axis: max 6.15e-7.
// Bounds below carry several times that headroom for libm variation.

struct Lcg {
    u32 state;
    explicit Lcg(u32 seed) : state(seed == 0u ? 1u : seed) {}
    // Uniform in [0, 1).
    f32 unit() {
        state = state * 1664525u + 1013904223u;
        return static_cast<f32>(state >> 8) / static_cast<f32>(1u << 24);
    }
    f32 range(f32 lo, f32 hi) { return lo + unit() * (hi - lo); }
};

bool near(f32 actual, f32 expected, f32 tol) {
    return std::isfinite(actual) && std::fabs(static_cast<double>(actual) - static_cast<double>(expected)) <=
               static_cast<double>(tol);
}

bool vec_exact(const Vec3& a, const Vec3& b) { return a.x == b.x && a.y == b.y && a.z == b.z; }

bool vec_near(const Vec3& a, const Vec3& b, f32 tol) {
    return near(a.x, b.x, tol) && near(a.y, b.y, tol) && near(a.z, b.z, tol);
}

Vec3 random_direction(Lcg& rng) {
    Vec3 v;
    do {
        v = Vec3{rng.range(-1.0f, 1.0f), rng.range(-1.0f, 1.0f), rng.range(-1.0f, 1.0f)};
    } while (length_squared(v) < 0.05f || length_squared(v) > 1.0f);
    return normalize(v);
}

Vec3 random_point(Lcg& rng, f32 extent) {
    return Vec3{rng.range(-extent, extent), rng.range(-extent, extent), rng.range(-extent, extent)};
}

// A rotation as three orthonormal rows, built by Gram-Schmidt from a random
// direction so the rows are an orthonormal basis (determinant +1).
Mat3 random_rotation(Lcg& rng) {
    const Vec3 a = random_direction(rng);
    Vec3 b{-a.y, a.x, 0.0f};
    if (length_squared(b) < 0.01f) {
        b = Vec3{-a.z, 0.0f, a.x};
    }
    b = normalize(b);
    const Vec3 c = cross(a, b);
    return Mat3{a, b, c};
}

void scale_rows(Mat3& m, const f32 scales[3]) {
    m.row_x = m.row_x * scales[0];
    m.row_y = m.row_y * scales[1];
    m.row_z = m.row_z * scales[2];
}

// Double oracle helpers, written from the geometry rather than the module's
// formulas.
struct D3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

D3 to_double(const Vec3& v) { return D3{v.x, v.y, v.z}; }

D3 apply_double(const Mat3& m, const Vec3& v) {
    const D3 d = to_double(v);
    return D3{m.row_x.x * d.x + m.row_x.y * d.y + m.row_x.z * d.z,
              m.row_y.x * d.x + m.row_y.y * d.y + m.row_y.z * d.z,
              m.row_z.x * d.x + m.row_z.y * d.y + m.row_z.z * d.z};
}

double component(const D3& v, int axis) { return axis == 0 ? v.x : (axis == 1 ? v.y : v.z); }

// Slab exit parameter from inside the unit box: per axis the furthest plane
// crossing, minimised over axes. A zero direction component contributes
// +infinity on its axis (the ray never exits through that pair of faces).
double slab_exit(const D3& pos, const D3& dir) {
    double exit_t = std::numeric_limits<double>::infinity();
    for (int axis = 0; axis < 3; ++axis) {
        const double d = component(dir, axis);
        if (d == 0.0) {
            continue;
        }
        const double p = component(pos, axis);
        const double t1 = (-1.0 - p) / d;
        const double t2 = (1.0 - p) / d;
        exit_t = std::min(exit_t, std::max(t1, t2));
    }
    return exit_t;
}

double dot_double(const D3& a, const D3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

} // namespace

TEST_CASE(parallax_box_exit_matches_slab_oracle) {
    Lcg rng(0x5eed0001u);
    double max_t_err = 0.0;
    double max_face_err = 0.0;
    for (int i = 0; i < 6000; ++i) {
        const Mat3 m = random_rotation(rng);
        const Vec3 dir = random_direction(rng);
        const Vec3 local_pos = random_point(rng, 0.95f);
        const Vec3 world_pos = random_point(rng, 10.0f);
        const Vec3 capture_pos = random_point(rng, 5.0f);
        const Vec3 offset = random_point(rng, 1.0f);

        const Vec3 result = box_capture_lookup(dir, world_pos, capture_pos, m, local_pos, offset);

        // Independent oracle: slab exit in local space, in double.
        const D3 local_dir = apply_double(m, dir);
        const double t_oracle = slab_exit(to_double(local_pos), local_dir);
        CHECK(std::isfinite(t_oracle) && t_oracle > 0.0);

        // Recover the parameter the module applied to the world ray (dir is unit).
        const Vec3 hit = result + capture_pos + offset;
        const f32 t = dot(hit - world_pos, dir);
        max_t_err = std::max(max_t_err, std::fabs(static_cast<double>(t) - t_oracle));
        CHECK_NEAR(t, t_oracle, 2.0e-5);

        // The local hit lies on the unit-box surface: largest |component| is 1,
        // the others within the box.
        const double lh[3] = {static_cast<double>(local_pos.x) + t * local_dir.x,
                              static_cast<double>(local_pos.y) + t * local_dir.y,
                              static_cast<double>(local_pos.z) + t * local_dir.z};
        const double face = std::max({std::fabs(lh[0]), std::fabs(lh[1]), std::fabs(lh[2])});
        max_face_err = std::max(max_face_err, std::fabs(face - 1.0));
        CHECK_NEAR(face, 1.0, 2.0e-5);
        for (double c : lh) {
            CHECK(std::fabs(c) <= 1.0 + 2.0e-5);
        }

        // The lookup is the hit point relative to capture centre plus offset.
        const Vec3 expected_hit = world_pos + dir * static_cast<f32>(t_oracle);
        CHECK(vec_near(result, expected_hit - (capture_pos + offset), 2.0e-4f));
    }
    CHECK(max_t_err <= 2.0e-5);
    CHECK(max_face_err <= 2.0e-5);
}

TEST_CASE(parallax_box_parameter_transfer_is_unrescaled) {
    // A consistent pair -- local position and local direction from the same
    // world-to-local transform, here the non-uniform diag(1/10, 1, 1) for a
    // box of half-extents (10, 1, 1) -- lands the world hit on the world box:
    // from (5,0,0) along normalize(1,1,0) the exit is the y face at (6,1,0).
    const f32 inv_sqrt2 = 0.70710678f;
    const Vec3 dir{inv_sqrt2, inv_sqrt2, 0.0f};
    const Vec3 world_pos{5.0f, 0.0f, 0.0f};
    const Vec3 zero{};

    const Mat3 consistent{Vec3{0.1f, 0.0f, 0.0f}, Vec3{0.0f, 1.0f, 0.0f}, Vec3{0.0f, 0.0f, 1.0f}};
    const Vec3 result = box_capture_lookup(dir, world_pos, zero, consistent, Vec3{0.5f, 0.0f, 0.0f}, zero);
    CHECK(vec_near(result, Vec3{6.0f, 1.0f, 0.0f}, 1.0e-5f));

    // The same local position with a rotation-only (identity) direction
    // transform: the local exit parameter (0.7071...) is applied to the world
    // ray verbatim, landing strictly inside the box at (5.5, 0.5, 0). The
    // module does not rescale the parameter through the extents; this
    // mismatched pairing's result is pinned as-is.
    const Vec3 mismatched =
        box_capture_lookup(dir, world_pos, zero, Mat3::identity(), Vec3{0.5f, 0.0f, 0.0f}, zero);
    CHECK(vec_near(mismatched, Vec3{5.5f, 0.5f, 0.0f}, 1.0e-5f));

    // The uniform case of the same mismatch: identity direction transform,
    // centred local position, ray along +x. The local exit is 1 and the
    // world hit is (1,0,0), not the (3,0,0) a half-extent of 3 would give;
    // with the consistent diag(1/3) transform the same ray exits at (3,0,0).
    const Vec3 uniform_mismatch =
        box_capture_lookup(Vec3::unit_x(), zero, zero, Mat3::identity(), zero, zero);
    CHECK(vec_exact(uniform_mismatch, Vec3{1.0f, 0.0f, 0.0f}));
    const Mat3 uniform_consistent{Vec3{1.0f / 3.0f, 0.0f, 0.0f}, Vec3{0.0f, 1.0f / 3.0f, 0.0f},
                                  Vec3{0.0f, 0.0f, 1.0f / 3.0f}};
    const Vec3 uniform_hit = box_capture_lookup(Vec3::unit_x(), zero, zero, uniform_consistent, zero, zero);
    CHECK(vec_near(uniform_hit, Vec3{3.0f, 0.0f, 0.0f}, 1.0e-5f));

    // Offset and capture centre both come off the hit.
    const Vec3 offset{1.0f, 2.0f, 3.0f};
    const Vec3 shifted = box_capture_lookup(Vec3::unit_x(), Vec3{0.0f, 0.0f, 0.0f},
                                            Vec3{10.0f, 10.0f, 10.0f}, Mat3::identity(), zero, offset);
    CHECK(vec_exact(shifted, Vec3{1.0f - 11.0f, 0.0f - 12.0f, 0.0f - 13.0f}));
}

TEST_CASE(parallax_box_parallel_axis_exit_is_unbounded) {
    Lcg rng(0x5eed0002u);
    double max_t_err = 0.0;
    for (int i = 0; i < 4000; ++i) {
        Vec3 dir = random_direction(rng);
        const int axis = i % 3;
        if (axis == 0) {
            dir.x = 0.0f;
        } else if (axis == 1) {
            dir.y = 0.0f;
        } else {
            dir.z = 0.0f;
        }
        dir = normalize(dir);
        const Vec3 local_pos = random_point(rng, 0.9f);
        const Vec3 world_pos = random_point(rng, 5.0f);
        const Vec3 capture_pos = random_point(rng, 3.0f);
        const Vec3 offset = random_point(rng, 1.0f);

        const Vec3 result =
            box_capture_lookup(dir, world_pos, capture_pos, Mat3::identity(), local_pos, offset);
        CHECK(std::isfinite(result.x) && std::isfinite(result.y) && std::isfinite(result.z));

        const double t_oracle = slab_exit(to_double(local_pos), to_double(dir));
        const f32 t = dot(result + capture_pos + offset - world_pos, dir);
        max_t_err = std::max(max_t_err, std::fabs(static_cast<double>(t) - t_oracle));
        CHECK_NEAR(t, t_oracle, 1.0e-5);
    }
    CHECK(max_t_err <= 1.0e-5);

    // Anchor: along +y from local (0.3,-0.5,0.25) the exit is the +y face at
    // t = 1.5, whatever the other coordinates are.
    const Vec3 anchor = box_capture_lookup(Vec3::unit_y(), Vec3{1.0f, 2.0f, 3.0f}, Vec3{},
                                           Mat3::identity(), Vec3{0.3f, -0.5f, 0.25f}, Vec3{});
    CHECK(vec_near(anchor, Vec3{1.0f, 3.5f, 3.0f}, 1.0e-6f));

    // A wholly zero local direction has no exit: the direction is returned
    // unchanged (a zero transform does the same for any direction), as does
    // the diffuse form for its normal.
    CHECK(vec_exact(box_capture_lookup(Vec3{}, Vec3{1.0f, 2.0f, 3.0f}, Vec3{}, Mat3::identity(),
                                       Vec3{}, Vec3{}),
                    Vec3{}));
    const Mat3 zero_transform{Vec3{}, Vec3{}, Vec3{}};
    CHECK(vec_exact(box_capture_lookup(Vec3::unit_x(), Vec3{1.0f, 2.0f, 3.0f}, Vec3{}, zero_transform,
                                       Vec3{}, Vec3{}),
                    Vec3::unit_x()));
    CHECK(vec_exact(box_capture_lookup_diffuse(Vec3::unit_z(), Vec3{1.0f, 2.0f, 3.0f}, Vec3{},
                                               zero_transform, Vec3{}, Vec3{}),
                    Vec3::unit_z()));
}

TEST_CASE(parallax_sphere_hit_on_radius_and_miss_returns_direction) {
    Lcg rng(0x5eed0003u);
    int hits = 0;
    int misses = 0;
    for (int i = 0; i < 8000; ++i) {
        const Vec3 dir = random_direction(rng);
        const Vec3 capture_pos = random_point(rng, 5.0f);
        const f32 radius = rng.range(0.5f, 3.0f);
        const Vec3 world_pos = capture_pos + random_point(rng, 3.0f * radius);
        const Vec3 offset = random_point(rng, 1.0f);

        const Vec3 result = sphere_capture_lookup(dir, world_pos, capture_pos, radius, offset);

        // Independent oracle: the generic quadratic against the sphere, in double.
        const D3 oc = to_double(world_pos - capture_pos);
        const D3 d = to_double(dir);
        const double a = dot_double(d, d);
        const double b = 2.0 * dot_double(oc, d);
        const double c = dot_double(oc, oc) - static_cast<double>(radius) * radius;
        const double disc = b * b - 4.0 * a * c;

        if (disc < 0.0) {
            ++misses;
            CHECK(vec_exact(result, dir));
            continue;
        }
        ++hits;
        const double t_oracle = (-b + std::sqrt(disc)) / (2.0 * a);
        const Vec3 hit = result + capture_pos + offset;
        const f32 t = dot(hit - world_pos, dir);
        CHECK_NEAR(t, t_oracle, 5.0e-4);
        const double r = std::sqrt(static_cast<double>(length_squared(hit - capture_pos)));
        CHECK_NEAR(r, static_cast<double>(radius), 2.0e-4);
    }
    CHECK(hits > 100);
    CHECK(misses > 100);

    // Anchors: from the centre along +x the hit is the surface point; with an
    // offset the result comes off centre plus offset.
    const Vec3 centre_hit = sphere_capture_lookup(Vec3::unit_x(), Vec3{}, Vec3{}, 2.0f, Vec3{});
    CHECK(vec_exact(centre_hit, Vec3{2.0f, 0.0f, 0.0f}));
    const Vec3 offset_hit =
        sphere_capture_lookup(Vec3::unit_x(), Vec3{}, Vec3{}, 2.0f, Vec3{0.5f, 0.0f, 0.0f});
    CHECK(vec_exact(offset_hit, Vec3{1.5f, 0.0f, 0.0f}));
    // A ray aimed away misses and returns the direction unchanged.
    const Vec3 miss = sphere_capture_lookup(Vec3::unit_x(), Vec3{5.0f, 0.0f, 0.0f}, Vec3{}, 1.0f, Vec3{});
    CHECK(vec_exact(miss, Vec3::unit_x()));
    // The far root is used as given even when it lies behind the shading
    // point (the line through the sphere exits its far side behind): from
    // (2r,0,0) along +x with r = 1 the far root is at t = -1, the near
    // surface point (1,0,0) relative to the centre. No forward-hit guard.
    const Vec3 behind = sphere_capture_lookup(Vec3::unit_x(), Vec3{2.0f, 0.0f, 0.0f}, Vec3{}, 1.0f, Vec3{});
    CHECK(vec_near(behind, Vec3{1.0f, 0.0f, 0.0f}, 1.0e-6f));
}

TEST_CASE(parallax_ellipsoid_hit_satisfies_unit_sphere) {
    Lcg rng(0x5eed0004u);
    double max_unit_err = 0.0;
    double max_t_err = 0.0;
    for (int i = 0; i < 6000; ++i) {
        Mat3 m = random_rotation(rng);
        const f32 scales[3] = {rng.range(0.5f, 2.0f), rng.range(0.5f, 2.0f), rng.range(0.5f, 2.0f)};
        scale_rows(m, scales);
        const Vec3 dir = random_direction(rng);
        Vec3 local_pos;
        do {
            local_pos = random_point(rng, 0.9f);
        } while (length_squared(local_pos) > 0.81f);
        const Vec3 world_pos = random_point(rng, 10.0f);
        const Vec3 capture_pos = random_point(rng, 5.0f);
        const Vec3 offset = random_point(rng, 1.0f);

        const Vec3 result = ellipsoid_capture_lookup(dir, world_pos, capture_pos, m, local_pos, offset);

        // Independent oracle: the generic quadratic against the unit sphere
        // in local space, in double.
        const D3 local_dir = apply_double(m, dir);
        const D3 lp = to_double(local_pos);
        const double a = dot_double(local_dir, local_dir);
        const double b = dot_double(lp, local_dir);
        const double c = dot_double(lp, lp) - 1.0;
        const double disc = b * b - a * c;
        CHECK(disc >= 0.0);
        const double t_oracle = (std::sqrt(disc) - b) / a;

        const Vec3 hit = result + capture_pos + offset;
        const f32 t = dot(hit - world_pos, dir);
        max_t_err = std::max(max_t_err, std::fabs(static_cast<double>(t) - t_oracle));
        CHECK_NEAR(t, t_oracle, 2.0e-5);

        // The local hit satisfies the unit-sphere equation.
        const D3 lh{lp.x + t * local_dir.x, lp.y + t * local_dir.y, lp.z + t * local_dir.z};
        const double len = std::sqrt(dot_double(lh, lh));
        max_unit_err = std::max(max_unit_err, std::fabs(len - 1.0));
        CHECK_NEAR(len, 1.0, 2.0e-5);
    }
    CHECK(max_unit_err <= 2.0e-5);
    CHECK(max_t_err <= 2.0e-5);

    // Anchors: identity transform, from the centre along +x the hit is (1,0,0);
    // a ray whose line misses the unit sphere returns the direction unchanged.
    const Vec3 centre_hit =
        ellipsoid_capture_lookup(Vec3::unit_x(), Vec3{}, Vec3{}, Mat3::identity(), Vec3{}, Vec3{});
    CHECK(vec_near(centre_hit, Vec3{1.0f, 0.0f, 0.0f}, 1.0e-6f));
    const Vec3 miss = ellipsoid_capture_lookup(Vec3::unit_y(), Vec3{9.0f, 9.0f, 9.0f}, Vec3{},
                                               Mat3::identity(), Vec3{2.0f, 0.5f, 0.0f}, Vec3{});
    CHECK(vec_exact(miss, Vec3::unit_y()));
    // As for the sphere, a far root behind the shading point is used as given:
    // from local (2,0,0) along +x the far root is t = -1, hit (1,0,0).
    const Vec3 behind = ellipsoid_capture_lookup(Vec3::unit_x(), Vec3{5.0f, 0.0f, 0.0f}, Vec3{},
                                                 Mat3::identity(), Vec3{2.0f, 0.0f, 0.0f}, Vec3{});
    CHECK(vec_near(behind, Vec3{4.0f, 0.0f, 0.0f}, 1.0e-6f));
}

TEST_CASE(parallax_diffuse_floor_dominates_inside_the_box) {
    Lcg rng(0x5eed0005u);
    double max_raw_t = 0.0;
    for (int i = 0; i < 6000; ++i) {
        Mat3 m = random_rotation(rng);
        const f32 scales[3] = {rng.range(0.5f, 2.5f), rng.range(0.5f, 2.5f), rng.range(0.5f, 2.5f)};
        Mat3 scaled = m;
        scale_rows(scaled, scales);
        const Vec3 normal = random_direction(rng);
        const Vec3 local_pos = random_point(rng, 0.99f);
        const Vec3 world_pos = random_point(rng, 10.0f);
        const Vec3 capture_pos = random_point(rng, 5.0f);
        const Vec3 offset = random_point(rng, 1.0f);

        // The raw (unfloored) exit stays far below the floor: the inequality
        // the floor rests on, checked against the slab oracle.
        const D3 local_dir = apply_double(scaled, normal);
        const double raw_t = slab_exit(to_double(local_pos), local_dir);
        max_raw_t = std::max(max_raw_t, raw_t);
        CHECK(raw_t < static_cast<double>(k_diffuse_min_parameter));

        const Vec3 result =
            box_capture_lookup_diffuse(normal, world_pos, capture_pos, scaled, local_pos, offset);
        const Vec3 expected = world_pos + normal * k_diffuse_min_parameter - (capture_pos + offset);
        CHECK(vec_near(result, expected, 1.0e-3f));

        // Shape independence, exact: a differently shaped transform (here the
        // identity against the scaled rotation) floors at the same parameter
        // and performs the same world arithmetic, so the results are identical
        // bit for bit -- the box shape never reaches the output.
        const Vec3 other =
            box_capture_lookup_diffuse(normal, world_pos, capture_pos, Mat3::identity(), local_pos, offset);
        CHECK(vec_exact(result, other));
    }
    CHECK(max_raw_t < static_cast<double>(k_diffuse_min_parameter));

    // Anchor: normal +z from (1,2,3), capture (10,0,0), offset (0.5,0,0).
    const Vec3 anchor = box_capture_lookup_diffuse(Vec3::unit_z(), Vec3{1.0f, 2.0f, 3.0f},
                                                   Vec3{10.0f, 0.0f, 0.0f}, Mat3::identity(),
                                                   Vec3{0.25f, -0.5f, 0.0f}, Vec3{0.5f, 0.0f, 0.0f});
    CHECK(vec_near(anchor, Vec3{-9.5f, 2.0f, 1003.0f}, 1.0e-3f));

    // The floor is a floor, not an assignment: a transform that shrinks the
    // local direction to 5e-4 produces a raw exit of 2000 along +x from the
    // centre, above the floor, and that raw exit is what is applied.
    const Mat3 tiny{Vec3{0.0005f, 0.0f, 0.0f}, Vec3{0.0f, 0.0005f, 0.0f}, Vec3{0.0f, 0.0f, 0.0005f}};
    const Vec3 above = box_capture_lookup_diffuse(Vec3::unit_x(), Vec3{}, Vec3{}, tiny, Vec3{}, Vec3{});
    CHECK(vec_near(above, Vec3{2000.0f, 0.0f, 0.0f}, 1.0e-2f));
}

TEST_CASE(parallax_manhattan_distance_to_box) {
    const Vec3 mins{-1.0f, -1.0f, -1.0f};
    const Vec3 maxs{1.0f, 1.0f, 1.0f};
    // Inside and on a face: zero.
    CHECK_NEAR(manhattan_distance_to_box(mins, maxs, Vec3{}), 0.0, 1.0e-9);
    CHECK_NEAR(manhattan_distance_to_box(mins, maxs, Vec3{1.0f, 0.5f, -1.0f}), 0.0, 1.0e-9);
    // One axis out: the excess. Two axes out at a corner: the sum of the
    // excesses (3 here), where the Euclidean distance to the closest point
    // would be sqrt(1^2 + 2^2) ~= 2.236 -- the Manhattan measure is the
    // larger, deliberately.
    CHECK_NEAR(manhattan_distance_to_box(mins, maxs, Vec3{2.0f, 0.0f, 0.0f}), 1.0, 1.0e-9);
    CHECK_NEAR(manhattan_distance_to_box(mins, maxs, Vec3{2.0f, 3.0f, 0.0f}), 3.0, 1.0e-9);
    CHECK_NEAR(manhattan_distance_to_box(mins, maxs, Vec3{-1.5f, 0.0f, 2.5f}), 2.0, 1.0e-9);

    // Against the clamp-plus-L1 oracle over random boxes and points.
    Lcg rng(0x5eed0006u);
    for (int i = 0; i < 4000; ++i) {
        const Vec3 half{rng.range(0.25f, 4.0f), rng.range(0.25f, 4.0f), rng.range(0.25f, 4.0f)};
        const Vec3 centre = random_point(rng, 3.0f);
        const Vec3 lo{centre.x - half.x, centre.y - half.y, centre.z - half.z};
        const Vec3 hi{centre.x + half.x, centre.y + half.y, centre.z + half.z};
        const Vec3 point = random_point(rng, 8.0f);
        const double clamped[3] = {std::clamp(static_cast<double>(point.x), static_cast<double>(lo.x),
                                              static_cast<double>(hi.x)),
                                   std::clamp(static_cast<double>(point.y), static_cast<double>(lo.y),
                                              static_cast<double>(hi.y)),
                                   std::clamp(static_cast<double>(point.z), static_cast<double>(lo.z),
                                              static_cast<double>(hi.z))};
        const double original[3] = {point.x, point.y, point.z};
        const double oracle = std::fabs(original[0] - clamped[0]) + std::fabs(original[1] - clamped[1]) +
                              std::fabs(original[2] - clamped[2]);
        // Distances run to ~24 here, so float rounding of the excesses is
        // ~2e-6 absolute; 1e-5 keeps several times that headroom while staying
        // far below the Manhattan/Euclidean gap at corners.
        CHECK_NEAR(manhattan_distance_to_box(lo, hi, point), oracle, 1.0e-5);
    }
}

TEST_CASE(parallax_box_falloff_matches_clamp_l1_oracle) {
    Lcg rng(0x5eed0007u);
    double max_err = 0.0;
    for (int i = 0; i < 6000; ++i) {
        const Vec3 extents{rng.range(1.0f, 6.0f), rng.range(1.0f, 6.0f), rng.range(1.0f, 6.0f)};
        const f32 transition = rng.unit() * 1.5f;
        const f32 normal_adjust = rng.range(-0.5f, 0.5f) * transition;
        const f32 shrink = 0.5f * (transition + normal_adjust);
        const Vec3 shrunk{extents.x - shrink, extents.y - shrink, extents.z - shrink};
        if (shrunk.x <= 0.0f || shrunk.y <= 0.0f || shrunk.z <= 0.0f) {
            continue;
        }
        const Vec3 local_pos = random_point(rng, 8.0f);
        const f32 got = box_capture_falloff(local_pos, extents, transition, normal_adjust);

        // Independent oracle: clamp into the shrunk box, L1 distance, smoothstep.
        const double clamped[3] = {std::clamp(static_cast<double>(local_pos.x),
                                              -static_cast<double>(shrunk.x), static_cast<double>(shrunk.x)),
                                   std::clamp(static_cast<double>(local_pos.y),
                                              -static_cast<double>(shrunk.y), static_cast<double>(shrunk.y)),
                                   std::clamp(static_cast<double>(local_pos.z),
                                              -static_cast<double>(shrunk.z), static_cast<double>(shrunk.z))};
        const double original[3] = {local_pos.x, local_pos.y, local_pos.z};
        const double distance = std::fabs(original[0] - clamped[0]) + std::fabs(original[1] - clamped[1]) +
                                std::fabs(original[2] - clamped[2]);
        const double edge = std::max(0.7 * static_cast<double>(transition), 0.0001);
        const double t = std::clamp(distance / edge, 0.0, 1.0);
        const double expected = 1.0 - t * t * (3.0 - 2.0 * t);
        max_err = std::max(max_err, std::fabs(static_cast<double>(got) - expected));
        CHECK_NEAR(got, expected, 1.0e-6);
        CHECK(got >= 0.0f && got <= 1.0f);
    }
    CHECK(max_err <= 1.0e-6);

    // Anchors: inside the shrunk box is full weight; a corner point whose
    // Manhattan excess (0.35 + 0.35 = 0.7) reaches the edge (0.7) is fully
    // faded, where an Euclidean measure (0.495) would still contribute.
    CHECK_NEAR(box_capture_falloff(Vec3{}, Vec3{2.5f, 2.5f, 2.5f}, 1.0f, 0.0f), 1.0, 1.0e-9);
    CHECK_NEAR(box_capture_falloff(Vec3{2.35f, 2.35f, 0.0f}, Vec3{2.5f, 2.5f, 2.5f}, 1.0f, 0.0f), 0.0, 1.0e-6);
    // Zero transition: the edge floor 1e-4 drives the fade; half an edge out
    // (5e-5 past the face, unshrunk) is the smoothstep midpoint. The tiny
    // edge amplifies the float representation of the excess (~5e-8) by
    // ~1.5/1e-4, a measured 7.7e-4 deviation, hence the looser bound.
    CHECK_NEAR(box_capture_falloff(Vec3{1.00005f, 0.0f, 0.0f}, Vec3{1.0f, 1.0f, 1.0f}, 0.0f, 0.0f), 0.5, 2.0e-3);
    // Non-finite input contributes nothing.
    const f32 nan = std::numeric_limits<f32>::quiet_NaN();
    CHECK_NEAR(box_capture_falloff(Vec3{nan, 0.0f, 0.0f}, Vec3{1.0f, 1.0f, 1.0f}, 1.0f, 0.0f), 0.0, 1.0e-9);
}

TEST_CASE(parallax_sphere_falloff_milestones) {
    // saturate(2.5*d - 1.5) through the smoothstep: full weight at and below
    // 0.6, zero at and above 1, half at 0.8, symmetric about 0.8.
    CHECK_NEAR(sphere_capture_falloff(-1.0f), 1.0, 1.0e-9);
    CHECK_NEAR(sphere_capture_falloff(0.0f), 1.0, 1.0e-9);
    CHECK_NEAR(sphere_capture_falloff(0.6f), 1.0, 1.0e-6);
    CHECK_NEAR(sphere_capture_falloff(0.8f), 0.5, 1.0e-6);
    CHECK_NEAR(sphere_capture_falloff(1.0f), 0.0, 1.0e-6);
    CHECK_NEAR(sphere_capture_falloff(2.0f), 0.0, 1.0e-9);
    CHECK_NEAR(sphere_capture_falloff(0.61f), 0.99815625, 1.0e-6);
    CHECK_NEAR(sphere_capture_falloff(0.99f), 0.00184375, 1.0e-6);
    for (f32 d = 0.6f; d < 1.0f; d += 0.05f) {
        CHECK_NEAR(sphere_capture_falloff(d) + sphere_capture_falloff(1.6f - d), 1.0, 1.0e-6);
        CHECK(sphere_capture_falloff(d) >= sphere_capture_falloff(d + 0.05f));
    }
    // Non-finite input contributes nothing.
    const f32 nan = std::numeric_limits<f32>::quiet_NaN();
    CHECK_NEAR(sphere_capture_falloff(nan), 0.0, 1.0e-9);
}
