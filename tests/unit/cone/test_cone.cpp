#include "whale/cone/Cone.h"
#include "test_framework.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace {

using namespace whale;
using namespace whale::cone;

// Tolerances come from the probe grids quoted in each case (dense
// classification and certified margins), not from the module's formulas:
// the sphere oracle is the meridian-plane closest distance computed in
// double from the same float inputs, and comparisons skip a 1e-4
// relative band around the boundary where either side's rounding could
// legitimately disagree. The box case certifies disjointness with the
// violation's 1-Lipschitz bound (see cone_aabb_random_matches_dense_sampling).

constexpr double kPiD = 3.14159265358979323846;

struct Lcg {
    u32 state;
    explicit Lcg(u32 seed) : state(seed == 0u ? 1u : seed) {}
    f32 unit() {
        state = state * 1664525u + 1013904223u;
        return static_cast<f32>(state >> 8) / static_cast<f32>(1u << 24);
    }
    double range(double lo, double hi) { return lo + (hi - lo) * static_cast<double>(unit()); }
};

struct D3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    D3 operator+(const D3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    D3 operator-(const D3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    D3 operator*(double s) const { return {x * s, y * s, z * s}; }
};

double dot3(const D3& a, const D3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
double len3(const D3& a) { return std::sqrt(dot3(a, a)); }
D3 norm3(const D3& a) {
    const double l = len3(a);
    return l > 0.0 ? a * (1.0 / l) : D3{};
}
D3 to_d(Vec3 v) { return {static_cast<double>(v.x), static_cast<double>(v.y), static_cast<double>(v.z)}; }
Vec3 to_f(const D3& v) { return {static_cast<f32>(v.x), static_cast<f32>(v.y), static_cast<f32>(v.z)}; }

D3 random_direction(Lcg& rng) {
    for (;;) {
        const D3 v{rng.range(-1.0, 1.0), rng.range(-1.0, 1.0), rng.range(-1.0, 1.0)};
        if (len3(v) > 0.2) {
            return norm3(v);
        }
    }
}

// Independent oracle: point in the infinite cone, by the angle test.
bool oracle_point_in_cone(const D3& p, const D3& apex, const D3& axis, double theta) {
    const D3 d = p - apex;
    const double z = dot3(d, axis);
    if (z < 0.0) {
        return false;
    }
    const double rho = std::sqrt(std::max(dot3(d, d) - z * z, 0.0));
    return rho <= z * std::tan(theta) * (1.0 + 1.0e-12) + 1.0e-12;
}

// Independent oracle: distance from a centre to the cone volume, in the
// meridian half-plane (axial z, radial rho >= 0): zero inside the wedge,
// otherwise the distance to its boundary ray (or the apex).
double oracle_cone_distance(const D3& c, const D3& apex, const D3& axis, double theta) {
    const D3 d = c - apex;
    const double z0 = dot3(d, axis);
    const double rho0 = std::sqrt(std::max(dot3(d, d) - z0 * z0, 0.0));
    if (z0 >= 0.0 && rho0 <= z0 * std::tan(theta)) {
        return 0.0;
    }
    const double ct = std::cos(theta);
    const double st = std::sin(theta);
    const double t = std::max(z0 * ct + rho0 * st, 0.0);
    const double dz = z0 - t * ct;
    const double dr = rho0 - t * st;
    return std::sqrt(dz * dz + dr * dr);
}

// Signed violation of the curved cone (cone inside the reach sphere):
// at most 0 exactly inside. Each term is 1-Lipschitz in the point, so
// the maximum is too -- the box case leans on that.
double oracle_violation(const D3& p, const D3& apex, const D3& axis, double theta, double reach) {
    const D3 d = p - apex;
    const double z = dot3(d, axis);
    const double rho = std::sqrt(std::max(dot3(d, d) - z * z, 0.0));
    const double lateral = rho * std::cos(theta) - z * std::sin(theta);
    return std::max({lateral, -z, len3(d) - reach});
}

Cone cone_at_origin_z(f32 cos_half) {
    Cone cone;
    cone.apex = {0.0f, 0.0f, 0.0f};
    cone.axis = {0.0f, 0.0f, 1.0f};
    cone.cos_half_angle = cos_half;
    return cone;
}

} // namespace

TEST_CASE(cone_sphere_anchors_and_extremes) {
    const f32 cos30 = static_cast<f32>(std::cos(kPiD / 6.0));
    const Cone cone = cone_at_origin_z(cos30);

    // Centre on the axis inside the cone, and a point of the axis ray.
    CHECK(sphere_intersects_cone(cone, {0.0f, 0.0f, 5.0f}, 0.5f));
    CHECK(sphere_intersects_cone(cone, {0.0f, 0.0f, 2.0f}, 0.0f));
    // A point on the lateral surface: (sin30, 0, cos30) * 2.
    CHECK(sphere_intersects_cone(cone, {1.0f, 0.0f, 1.7320508f}, 0.0f));
    // Just outside the lateral surface: missed by a point, reached by a
    // sphere of radius comfortably larger than the gap.
    CHECK(!sphere_intersects_cone(cone, {1.10f, 0.0f, 1.7320508f}, 0.0f));
    CHECK(sphere_intersects_cone(cone, {1.10f, 0.0f, 1.7320508f}, 0.2f));

    // Behind the apex on the axis: the closest cone point is the apex.
    CHECK(!sphere_intersects_cone(cone, {0.0f, 0.0f, -5.0f}, 4.9f));
    CHECK(sphere_intersects_cone(cone, {0.0f, 0.0f, -5.0f}, 5.0f));
    CHECK(!sphere_intersects_cone(cone, {0.0f, 0.0f, -5.0f}, 0.5f));
    // Behind the apex but reaching it, and centred on the apex.
    CHECK(sphere_intersects_cone(cone, {0.0f, 0.0f, -0.4f}, 0.5f));
    CHECK(sphere_intersects_cone(cone, {0.0f, 0.0f, 0.0f}, 1.0f));
    // The degenerate point sphere at the apex is in the cone.
    CHECK(sphere_intersects_cone(cone, {0.0f, 0.0f, 0.0f}, 0.0f));
    CHECK(!sphere_intersects_cone(cone, {0.0f, 0.0f, -2.0f}, 0.0f));

    // A non-unit axis reads the same as its unit form.
    Cone scaled = cone;
    scaled.axis = {0.0f, 0.0f, 7.0f};
    CHECK(sphere_intersects_cone(scaled, {0.0f, 0.0f, 5.0f}, 0.0f));
    CHECK(!sphere_intersects_cone(scaled, {0.0f, 0.0f, -5.0f}, 0.0f));

    // Guards: a zero axis is an empty cone; a negative radius reads as a
    // point; a non-finite centre component reads as 0 (here: the apex).
    Cone no_axis = cone;
    no_axis.axis = {0.0f, 0.0f, 0.0f};
    CHECK(!sphere_intersects_cone(no_axis, {0.0f, 0.0f, 5.0f}, 10.0f));
    CHECK(sphere_intersects_cone(cone, {0.0f, 0.0f, 5.0f}, -1.0f));
    CHECK(!sphere_intersects_cone(cone, {5.0f, 0.0f, 5.0f}, -1.0f));
    const f32 nan = std::numeric_limits<f32>::quiet_NaN();
    CHECK(sphere_intersects_cone(cone, {nan, nan, nan}, 0.0f));
}

TEST_CASE(cone_sphere_random_matches_meridian_oracle) {
    Lcg rng(12345u);
    long mismatches = 0;
    long compared = 0;
    for (int i = 0; i < 120000; ++i) {
        const D3 apex{rng.range(-2.0, 2.0), rng.range(-2.0, 2.0), rng.range(-2.0, 2.0)};
        const D3 axis = random_direction(rng);
        const double theta = rng.range(0.5, 89.5) * kPiD / 180.0;
        const D3 centre{apex.x + rng.range(-6.0, 6.0), apex.y + rng.range(-6.0, 6.0),
                        apex.z + rng.range(-6.0, 6.0)};
        const double radius = rng.range(0.0, 4.0);

        Cone cone;
        cone.apex = to_f(apex);
        cone.axis = to_f(axis);
        cone.cos_half_angle = static_cast<f32>(std::cos(theta));

        // The oracle reads the same float-rounded inputs, in double.
        const D3 apex_f = to_d(cone.apex);
        const D3 axis_f = norm3(to_d(cone.axis));
        const D3 centre_f = to_d(to_f(centre));
        const double radius_f = static_cast<double>(static_cast<f32>(radius));
        const double theta_f =
            std::acos(std::clamp(static_cast<double>(cone.cos_half_angle), 0.0, 1.0));
        const double distance = oracle_cone_distance(centre_f, apex_f, axis_f, theta_f);
        if (std::fabs(distance - radius_f) <= 1.0e-4 * (1.0 + radius_f)) {
            continue;
        }
        ++compared;
        if (sphere_intersects_cone(cone, to_f(centre), static_cast<f32>(radius)) !=
            (distance <= radius_f)) {
            ++mismatches;
        }
    }
    CHECK(compared > 100000);
    CHECK(mismatches == 0);
}

TEST_CASE(cone_ray_anchors) {
    const Cone cone = cone_at_origin_z(static_cast<f32>(std::cos(kPiD / 6.0)));
    const double tan30 = std::tan(kPiD / 6.0);

    // Sideways through the cone at height 5: entry and exit where the
    // lateral surface crosses z = 5, at x = +/- 5 tan30.
    const RayInterval through = ray_cone_interval(cone, {-5.0f, 0.0f, 5.0f}, {1.0f, 0.0f, 0.0f});
    CHECK(through.hit);
    CHECK_NEAR(through.lo, 5.0 - 5.0 * tan30, 1.0e-4);
    CHECK_NEAR(through.hi, 5.0 + 5.0 * tan30, 1.0e-4);

    // The same ray with a doubled direction halves the parameters.
    const RayInterval doubled = ray_cone_interval(cone, {-5.0f, 0.0f, 5.0f}, {2.0f, 0.0f, 0.0f});
    CHECK(doubled.hit);
    CHECK_NEAR(doubled.lo, through.lo * 0.5, 1.0e-4);
    CHECK_NEAR(doubled.hi, through.hi * 0.5, 1.0e-4);

    // From the axis inside, sideways: clamped at the origin, exits at
    // the lateral surface.
    const RayInterval inside = ray_cone_interval(cone, {0.0f, 0.0f, 5.0f}, {1.0f, 0.0f, 0.0f});
    CHECK(inside.hit);
    CHECK_NEAR(inside.lo, 0.0, 1.0e-6);
    CHECK_NEAR(inside.hi, 5.0 * tan30, 1.0e-4);

    // Parallel to the axis outside the cone at height 0: enters where
    // the widening cone reaches x = 10, then never leaves.
    const RayInterval parallel = ray_cone_interval(cone, {10.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f});
    CHECK(parallel.hit);
    CHECK_NEAR(parallel.lo, 10.0 / tan30, 1.0e-3);
    CHECK(std::isinf(parallel.hi) && parallel.hi > 0.0f);

    // Parallel to the axis just inside it: inside from the start, forever.
    const RayInterval parallel_in =
        ray_cone_interval(cone, {0.1f, 0.0f, 5.0f}, {0.0f, 0.0f, 1.0f});
    CHECK(parallel_in.hit);
    CHECK_NEAR(parallel_in.lo, 0.0, 1.0e-6);
    CHECK(std::isinf(parallel_in.hi));

    // Sideways behind the apex, and a ray that only ever sees the back.
    CHECK(!ray_cone_interval(cone, {0.0f, 0.0f, -5.0f}, {1.0f, 0.0f, 0.0f}).hit);
    CHECK(!ray_cone_interval(cone, {-5.0f, 0.0f, -5.0f}, {0.0f, 0.0f, -1.0f}).hit);
}

TEST_CASE(cone_ray_degenerates) {
    const Cone cone = cone_at_origin_z(static_cast<f32>(std::cos(kPiD / 6.0)));

    // Along the axis itself, in every direction from every side. These
    // are the measure-zero rays a quadratic-only classification loses:
    // the ray meets the cone surface only at the apex, or never.
    const RayInterval from_behind = ray_cone_interval(cone, {0.0f, 0.0f, -5.0f}, {0.0f, 0.0f, 1.0f});
    CHECK(from_behind.hit);
    CHECK_NEAR(from_behind.lo, 5.0, 1.0e-5);
    CHECK(std::isinf(from_behind.hi));

    const RayInterval inside_away = ray_cone_interval(cone, {0.0f, 0.0f, 5.0f}, {0.0f, 0.0f, 1.0f});
    CHECK(inside_away.hit);
    CHECK_NEAR(inside_away.lo, 0.0, 1.0e-6);
    CHECK(std::isinf(inside_away.hi));

    const RayInterval inside_toward =
        ray_cone_interval(cone, {0.0f, 0.0f, 5.0f}, {0.0f, 0.0f, -1.0f});
    CHECK(inside_toward.hit);
    CHECK_NEAR(inside_toward.lo, 0.0, 1.0e-6);
    CHECK_NEAR(inside_toward.hi, 5.0, 1.0e-5);

    // Origin at the apex: along the axis the whole ray is inside;
    // sideways only the apex point itself is.
    const RayInterval apex_axis = ray_cone_interval(cone, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f});
    CHECK(apex_axis.hit);
    CHECK(std::isinf(apex_axis.hi));
    const RayInterval apex_side = ray_cone_interval(cone, {0.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f});
    CHECK(apex_side.hit);
    CHECK_NEAR(apex_side.lo, 0.0, 1.0e-6);
    CHECK_NEAR(apex_side.hi, 0.0, 1.0e-6);

    // Straight at the apex along a radial: a single point of contact.
    const RayInterval radial = ray_cone_interval(cone, {5.0f, 0.0f, 0.0f}, {-1.0f, 0.0f, 0.0f});
    CHECK(radial.hit);
    CHECK_NEAR(radial.lo, 5.0, 1.0e-4);
    CHECK_NEAR(radial.hi, 5.0, 1.0e-4);

    // A zero direction is a point ray.
    const RayInterval point_in = ray_cone_interval(cone, {0.0f, 0.0f, 5.0f}, {0.0f, 0.0f, 0.0f});
    CHECK(point_in.hit);
    CHECK_NEAR(point_in.lo, 0.0, 1.0e-6);
    CHECK_NEAR(point_in.hi, 0.0, 1.0e-6);
    CHECK(!ray_cone_interval(cone, {5.0f, 0.0f, 5.0f}, {0.0f, 0.0f, 0.0f}).hit);

    // Guards: a zero axis misses everything; non-finite direction
    // components read as 0, leaving a point ray at the cleaned origin.
    Cone no_axis = cone;
    no_axis.axis = {0.0f, 0.0f, 0.0f};
    CHECK(!ray_cone_interval(no_axis, {0.0f, 0.0f, -5.0f}, {0.0f, 0.0f, 1.0f}).hit);
    const f32 nan = std::numeric_limits<f32>::quiet_NaN();
    const RayInterval nan_dir = ray_cone_interval(cone, {0.0f, 0.0f, 5.0f}, {nan, nan, nan});
    CHECK(nan_dir.hit);
    CHECK_NEAR(nan_dir.hi, 0.0, 1.0e-6);
}

TEST_CASE(cone_ray_random_matches_dense_sampling) {
    Lcg rng(777u);
    long mismatches = 0;
    long rays = 0;
    for (int i = 0; i < 600; ++i) {
        const D3 apex{rng.range(-2.0, 2.0), rng.range(-2.0, 2.0), rng.range(-2.0, 2.0)};
        const D3 axis = random_direction(rng);
        const double theta = rng.range(0.5, 89.5) * kPiD / 180.0;
        const D3 origin{apex.x + rng.range(-6.0, 6.0), apex.y + rng.range(-6.0, 6.0),
                        apex.z + rng.range(-6.0, 6.0)};
        const D3 direction = random_direction(rng);

        Cone cone;
        cone.apex = to_f(apex);
        cone.axis = to_f(axis);
        cone.cos_half_angle = static_cast<f32>(std::cos(theta));
        const RayInterval interval =
            ray_cone_interval(cone, to_f(origin), to_f(direction));
        ++rays;

        const D3 apex_f = to_d(cone.apex);
        const D3 axis_f = norm3(to_d(cone.axis));
        const D3 origin_f = to_d(to_f(origin));
        const D3 direction_f = to_d(to_f(direction));
        const double theta_f =
            std::acos(std::clamp(static_cast<double>(cone.cos_half_angle), 0.0, 1.0));
        for (double t = 0.0; t <= 30.0; t += 0.01) {
            if (interval.hit &&
                (std::fabs(t - static_cast<double>(interval.lo)) < 0.02 ||
                 (std::isfinite(interval.hi) &&
                  std::fabs(t - static_cast<double>(interval.hi)) < 0.02))) {
                continue;
            }
            const bool predicted =
                interval.hit && t >= static_cast<double>(interval.lo) &&
                t <= static_cast<double>(interval.hi);
            const bool actual =
                oracle_point_in_cone(origin_f + direction_f * t, apex_f, axis_f, theta_f);
            if (predicted != actual) {
                ++mismatches;
                break;
            }
        }
    }
    CHECK(rays == 600);
    CHECK(mismatches == 0);
}

TEST_CASE(cone_aabb_anchors) {
    const Cone cone = cone_at_origin_z(static_cast<f32>(std::cos(kPiD / 6.0)));

    AABB on_axis;
    on_axis.min = {-0.5f, -0.5f, 2.0f};
    on_axis.max = {0.5f, 0.5f, 3.0f};
    CHECK(aabb_intersects_curved_cone(cone, 10.0f, on_axis));

    AABB behind;
    behind.min = {-0.5f, -0.5f, -3.0f};
    behind.max = {0.5f, 0.5f, -2.0f};
    CHECK(!aabb_intersects_curved_cone(cone, 10.0f, behind));

    // A box around the apex meets the cone at the apex itself.
    AABB around_apex;
    around_apex.min = {-1.0f, -1.0f, -1.0f};
    around_apex.max = {1.0f, 1.0f, 1.0f};
    CHECK(aabb_intersects_curved_cone(cone, 10.0f, around_apex));
    CHECK(aabb_intersects_curved_cone(cone, 0.0f, around_apex));

    // Reach zero is the apex alone: a box the axis passes through but
    // the apex is outside of meets nothing.
    AABB axis_only;
    axis_only.min = {-0.5f, -0.5f, 2.0f};
    axis_only.max = {0.5f, 0.5f, 3.0f};
    CHECK(!aabb_intersects_curved_cone(cone, 0.0f, axis_only));

    // The reach cuts the cone: a box past the reach sphere on the axis
    // is missed at reach 5 and met at reach 12.
    AABB far_on_axis;
    far_on_axis.min = {-0.5f, -0.5f, 9.0f};
    far_on_axis.max = {0.5f, 0.5f, 10.0f};
    CHECK(!aabb_intersects_curved_cone(cone, 5.0f, far_on_axis));
    CHECK(aabb_intersects_curved_cone(cone, 12.0f, far_on_axis));

    // A hemisphere cone (cosine 0): the curved cone is the upper
    // half-ball. A box the ball reaches but only behind the apex plane
    // is missed; the same box lifted across the plane is met.
    Cone hemisphere = cone;
    hemisphere.cos_half_angle = 0.0f;
    AABB ball_behind;
    ball_behind.min = {1.5f, -0.5f, -2.5f};
    ball_behind.max = {2.5f, 0.5f, -0.5f};
    CHECK(!aabb_intersects_curved_cone(hemisphere, 2.0f, ball_behind));
    AABB ball_across;
    ball_across.min = {1.5f, -0.5f, -0.5f};
    ball_across.max = {2.5f, 0.5f, 0.5f};
    CHECK(aabb_intersects_curved_cone(hemisphere, 2.0f, ball_across));

    // Guards: an invalid box and a degenerate cone meet nothing, and a
    // negative reach reads as zero (the apex alone).
    const AABB empty_box;
    CHECK(!aabb_intersects_curved_cone(cone, 10.0f, empty_box));
    Cone no_axis = cone;
    no_axis.axis = {0.0f, 0.0f, 0.0f};
    CHECK(!aabb_intersects_curved_cone(no_axis, 10.0f, on_axis));
    CHECK(!aabb_intersects_curved_cone(cone, -3.0f, axis_only));
    CHECK(aabb_intersects_curved_cone(cone, -3.0f, around_apex));
}

TEST_CASE(cone_aabb_face_poke_through_anchor) {
    // A cone whose volume clips the middle of one box face: the apex is
    // outside, the axis passes beside the box, no corner or edge of the
    // box is inside the cone, and the reach sphere is far from binding
    // at the crossing -- only the lateral surface cutting the face
    // decides this one. (Found by dense sampling; the numbers are the
    // float-rounded case.)
    Cone cone;
    cone.apex = {0.62260431f, -1.28432816f, 1.30766314f};
    cone.axis = {0.52983346f, 0.82409528f, -0.20035838f};
    cone.cos_half_angle =
        static_cast<f32>(std::cos(17.899196322178181 * kPiD / 180.0));
    AABB box;
    box.min = {-0.33246605f, 0.92651938f, 1.78211375f};
    box.max = {3.99517190f, 7.22993671f, 3.91890239f};
    CHECK(aabb_intersects_curved_cone(cone, 5.30643830f, box));

    // The same box with the reach cut short of the crossing is missed:
    // the face point nearest the apex lies about 4.45 from it.
    CHECK(!aabb_intersects_curved_cone(cone, 4.0f, box));
}

TEST_CASE(cone_aabb_random_matches_dense_sampling) {
    Lcg rng(20240607u);
    const int grid = 17;
    long false_negatives = 0;
    long certified_disjoint = 0;
    long sample_hits = 0;
    long ambiguous = 0;
    for (int i = 0; i < 2500; ++i) {
        const D3 apex{rng.range(-2.0, 2.0), rng.range(-2.0, 2.0), rng.range(-2.0, 2.0)};
        const D3 axis = random_direction(rng);
        const double theta = rng.range(2.0, 87.0) * kPiD / 180.0;
        const double reach = rng.range(0.5, 8.0);
        const D3 centre{apex.x + rng.range(-7.0, 7.0), apex.y + rng.range(-7.0, 7.0),
                        apex.z + rng.range(-7.0, 7.0)};
        const D3 extents{rng.range(0.2, 3.2), rng.range(0.2, 3.2), rng.range(0.2, 3.2)};

        Cone cone;
        cone.apex = to_f(apex);
        cone.axis = to_f(axis);
        cone.cos_half_angle = static_cast<f32>(std::cos(theta));
        AABB box;
        box.min = to_f({centre.x - extents.x, centre.y - extents.y, centre.z - extents.z});
        box.max = to_f({centre.x + extents.x, centre.y + extents.y, centre.z + extents.z});
        const bool ours =
            aabb_intersects_curved_cone(cone, static_cast<f32>(reach), box);

        // Dense grid over the float-rounded box: a sampled point inside
        // the curved cone settles the answer one way (a hit the module
        // must report); the grid minimum violation minus the covering
        // radius (every box point is within it of a grid point, and the
        // violation is 1-Lipschitz) settles it the other way.
        const D3 apex_f = to_d(cone.apex);
        const D3 axis_f = norm3(to_d(cone.axis));
        const D3 lo_f = to_d(box.min);
        const D3 hi_f = to_d(box.max);
        const double theta_f =
            std::acos(std::clamp(static_cast<double>(cone.cos_half_angle), 0.0, 1.0));
        const double reach_f = static_cast<double>(static_cast<f32>(reach));
        double min_violation = std::numeric_limits<double>::infinity();
        bool sample_hit = false;
        for (int ix = 0; ix < grid; ++ix) {
            for (int iy = 0; iy < grid; ++iy) {
                for (int iz = 0; iz < grid; ++iz) {
                    const D3 p{lo_f.x + (hi_f.x - lo_f.x) * ix / (grid - 1),
                               lo_f.y + (hi_f.y - lo_f.y) * iy / (grid - 1),
                               lo_f.z + (hi_f.z - lo_f.z) * iz / (grid - 1)};
                    const double v = oracle_violation(p, apex_f, axis_f, theta_f, reach_f);
                    min_violation = std::min(min_violation, v);
                    if (v <= 0.0) {
                        sample_hit = true;
                    }
                }
            }
        }
        const double spacing_x = (hi_f.x - lo_f.x) / (grid - 1);
        const double spacing_y = (hi_f.y - lo_f.y) / (grid - 1);
        const double spacing_z = (hi_f.z - lo_f.z) / (grid - 1);
        const double covering =
            0.5 * std::sqrt(spacing_x * spacing_x + spacing_y * spacing_y + spacing_z * spacing_z);
        if (sample_hit) {
            ++sample_hits;
            if (!ours) {
                ++false_negatives;
            }
        } else if (min_violation - covering > 0.0) {
            ++certified_disjoint;
            CHECK(!ours);
        } else {
            ++ambiguous;
        }
    }
    CHECK(false_negatives == 0);
    CHECK(sample_hits > 200);
    CHECK(certified_disjoint > 1000);
    // The undecided remainder is thin slivers the grid cannot settle;
    // it stays a small minority on this seed.
    CHECK(ambiguous < 250);
}
