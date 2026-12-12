#include "whale/cowl/Cowl.h"
#include "test_framework.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace {

using namespace whale;
using namespace whale::cowl;

constexpr f64 kPi = 3.14159265358979323846;

struct Lcg {
    u32 state;
    explicit Lcg(u32 seed) : state(seed) {}
    // Uniform in [0, 1).
    f32 uni() {
        state = state * 1664525u + 1013904223u;
        return static_cast<f32>(state >> 8) / static_cast<f32>(1u << 24);
    }
    // Uniform in [lo, hi).
    f32 range(f32 lo, f32 hi) { return lo + (hi - lo) * uni(); }
};

f32 degrees(f64 value) { return static_cast<f32>(value * kPi / 180.0); }

// The ray-circle crossing in double, solved from the geometry: the ray's xy
// against the circle of the barrel radius, read out as a height along the
// axis. `forward` picks the first crossing the ray reaches; the other
// selection (the lower of the two forward crossings' heights) is what the
// implementation computes, and the two agree whenever the direction has a
// forward component, which is the intended use.
double oracle_cylinder_height(Vec2 origin, Vec3 direction, double radius, double length,
                              bool forward) {
    const double a = static_cast<double>(direction.x) * direction.x +
                     static_cast<double>(direction.y) * direction.y;
    if (a == 0.0) {
        return length - 1.0e20;
    }
    const double b = 2.0 * (static_cast<double>(direction.x) * origin.x +
                            static_cast<double>(direction.y) * origin.y);
    const double c = static_cast<double>(origin.x) * origin.x +
                     static_cast<double>(origin.y) * origin.y - radius * radius;
    const double determinant = b * b - 4.0 * a * c;
    if (determinant < 0.0) {
        return length - 1.0e20;
    }
    const double root = std::sqrt(determinant);
    const double t1 = (-b + root) / (2.0 * a);
    const double t2 = (-b - root) / (2.0 * a);
    if (!forward) {
        const double h1 = t1 > 0.0 ? t1 * direction.z : 1.0e20;
        const double h2 = t2 > 0.0 ? t2 * direction.z : 1.0e20;
        return length - std::min(h1, h2);
    }
    double best = 0.0;
    bool have = false;
    for (const double t : {t1, t2}) {
        if (t > 0.0 && (!have || t < best)) {
            best = t;
            have = true;
        }
    }
    return have ? length - best * direction.z : length - 1.0e20;
}

// The flag plane in double: visibility of a ray computed straight from the
// plane equation and the rim-to-edge window along z.
double oracle_flag_visibility(Vec3 origin, Vec3 direction, double radius, double length,
                              const MatteBoxFlag& flag) {
    if (flag.plane_length <= 0.0f) {
        return 1.0;
    }
    const double sin_p = std::sin(static_cast<double>(flag.pitch));
    const double cos_p = std::cos(static_cast<double>(flag.pitch));
    const double sin_r = std::sin(static_cast<double>(flag.roll));
    const double cos_r = std::cos(static_cast<double>(flag.roll));
    const double nx = cos_r * sin_p;
    const double ny = sin_r * sin_p;
    const double nz = cos_p;
    const double plane_distance = sin_p * radius + cos_p * length;
    const double hit_angle = nx * direction.x + ny * direction.y + nz * direction.z;
    if (hit_angle == 0.0) {
        return 1.0;
    }
    const double hit = (-(nx * origin.x + ny * origin.y + nz * origin.z) + plane_distance) /
                       hit_angle;
    if (hit <= 0.0) {
        return 1.0;
    }
    const double hit_z = origin.z + hit * direction.z;
    const bool occluded = length < hit_z && hit_z < length + sin_p * flag.plane_length;
    return occluded ? 0.0 : 1.0;
}

// Area shared by two discs as a fraction of the first one's area.
double overlap_fraction(double r_first, double r_second, double centre_distance) {
    if (centre_distance >= r_first + r_second) {
        return 0.0;
    }
    if (centre_distance <= std::fabs(r_first - r_second)) {
        const double small = std::min(r_first, r_second);
        return small * small / (r_first * r_first);
    }
    const double d = centre_distance;
    const double a1 = r_first * r_first * std::acos(std::clamp(
        (d * d + r_first * r_first - r_second * r_second) / (2.0 * d * r_first), -1.0, 1.0));
    const double a2 = r_second * r_second * std::acos(std::clamp(
        (d * d + r_second * r_second - r_first * r_first) / (2.0 * d * r_second), -1.0, 1.0));
    const double a3 =
        0.5 * std::sqrt(std::max(0.0, (-d + r_first + r_second) * (d + r_first - r_second) *
                                          (d - r_first + r_second) * (d + r_first + r_second)));
    return (a1 + a2 - a3) / (kPi * r_first * r_first);
}

// Fraction of a disc lying on the visible side of a line, the centre sitting
// a signed distance `h` from the line (positive on the visible side).
double segment_fraction(double radius, double h) {
    if (h >= radius) {
        return 1.0;
    }
    if (h <= -radius) {
        return 0.0;
    }
    const double d = -h;
    const double area = radius * radius * std::acos(d / radius) - d * std::sqrt(radius * radius - d * d);
    return area / (kPi * radius * radius);
}

// ---- The scenario both comparison tests are measured on.
// A short wide tube (40 mm radius, 100 mm long) on a full-frame sensor, a
// 50 mm-class aperture, focus 10 m, a bokeh of 12 px whose centre sits at
// clip (0.6, -0.4), and a flag pitched 70 degrees on the azimuth the centre
// faces, so the flag genuinely cuts the projected disc.

const Barrel kBarrel{0.04f, 0.10f, {0.036f, 0.024f}, 0.05f, 0.05f};
const Vec2 kClip{0.6f, -0.4f};
constexpr f32 kFocus = 10.0f;
constexpr f32 kCocInfinity = 20.0f;
constexpr f32 kCoc = 12.0f;

MatteBoxFlag scenario_flag() {
    return MatteBoxFlag{degrees(70.0), degrees(155.0), 0.06f};
}

// The object point behind the scenario bokeh: the sample depth from the CoC,
// along the chief ray to the clip position. Computed here from the thin-lens
// relations, in float, once per test.
Vec3 scenario_object_point() {
    const double depth = static_cast<double>(kFocus) /
                         (1.0 - static_cast<double>(kCoc) / static_cast<double>(kCocInfinity));
    const Vec3 raw{-kClip.x * kBarrel.sensor_size.x * 0.5f, -kClip.y * kBarrel.sensor_size.y * 0.5f,
                   kBarrel.lens_image_distance};
    const f32 len = std::sqrt(dot(raw, raw));
    const Vec3 direction = raw * (1.0f / len);
    return direction * static_cast<f32>(depth);
}

Vec3 scenario_object_direction() {
    const Vec3 raw{-kClip.x * kBarrel.sensor_size.x * 0.5f, -kClip.y * kBarrel.sensor_size.y * 0.5f,
                   kBarrel.lens_image_distance};
    const f32 len = std::sqrt(dot(raw, raw));
    return raw * (1.0f / len);
}

// A disc sample rides the ray from the aperture point that maps to it through
// the lens inversion: opposite the pixel offset, at the aperture radius when
// the offset is at the disc's rim.
Vec2 aperture_point_for(Vec2 pixel_offset) {
    const f32 scale = (0.5f * kBarrel.aperture) / std::fabs(kCoc);
    return {-pixel_offset.x * scale, -pixel_offset.y * scale};
}

f32 direct_barrel_visibility(Vec2 pixel_offset, const Vec3& object_point) {
    const Vec2 aperture = aperture_point_for(pixel_offset);
    const Vec3 direction{object_point.x - aperture.x, object_point.y - aperture.y, object_point.z};
    const f32 height = cylinder_hit_height(aperture, direction, kBarrel.radius, kBarrel.length);
    return height < 0.0f ? 1.0f : 0.0f;
}

f32 direct_flag_visibility(Vec2 pixel_offset, const Vec3& object_point, const MatteBoxFlag& flag) {
    const Vec2 aperture = aperture_point_for(pixel_offset);
    const Vec3 origin{aperture.x, aperture.y, 0.0f};
    const Vec3 direction{object_point.x - aperture.x, object_point.y - aperture.y, object_point.z};
    return matte_box_flag_visibility(origin, direction, kBarrel.radius, kBarrel.length, flag);
}

double signed_flag_distance(Vec2 sample, const ProjectedMatteBoxFlag& flag) {
    const double dx = static_cast<double>(sample.x - flag.barrel_point.x);
    const double dy = static_cast<double>(sample.y - flag.barrel_point.y);
    const double edge_length =
        std::sqrt(static_cast<double>(flag.edge_direction.x) * flag.edge_direction.x +
                  static_cast<double>(flag.edge_direction.y) * flag.edge_direction.y);
    if (edge_length == 0.0) {
        return 0.0;
    }
    return (dx * flag.edge_direction.y - dy * flag.edge_direction.x) / edge_length;
}

} // namespace

TEST_CASE(cowl_cylinder_hit_height_matches_quadratic_oracle) {
    const f32 radius = 0.04f;
    const f32 length = 0.10f;

    // Radial rays from the centre: the crossing height is radius over the
    // sideways slope, whatever the direction's length.
    const Vec2 centre{0.0f, 0.0f};
    const Vec3 radial{0.6f, 0.0f, 0.8f};
    const double radial_expected = length - (static_cast<double>(radius) / 0.6) * 0.8;
    CHECK_NEAR(cylinder_hit_height(centre, radial, radius, length), radial_expected, 1.0e-6);
    const f32 radial_len = std::sqrt(dot(radial, radial));
    const Vec3 radial_unit = radial * (1.0f / radial_len);
    CHECK_NEAR(cylinder_hit_height(centre, radial_unit, radius, length), radial_expected, 1.0e-6);

    // Hand-picked rays against the double oracle (first forward crossing).
    struct RayCase {
        Vec2 origin;
        Vec3 direction;
    };
    const RayCase cases[] = {
        {Vec2{0.01f, -0.015f}, Vec3{0.3f, 0.4f, 1.0f}},
        {Vec2{-0.02f, 0.01f}, Vec3{0.9f, -0.2f, 0.35f}},
        {Vec2{0.01f, 0.0f}, Vec3{1.0f, 0.0f, 0.0f}}, // in the aperture plane: height is the length
        {Vec2{0.01f, 0.0f}, Vec3{0.5f, 0.2f, -1.0f}}, // backwards from inside: still one forward crossing
        {Vec2{-0.03f, 0.02f}, Vec3{-0.4f, 0.7f, 0.9f}},
    };
    for (const RayCase& c : cases) {
        const double expected =
            oracle_cylinder_height(c.origin, c.direction, radius, length, true);
        CHECK_NEAR(cylinder_hit_height(c.origin, c.direction, radius, length), expected, 1.0e-5);
    }

    // No crossing reads as the sentinel: along the axis inside and out, away
    // from the tube, and tangent to it.
    const Vec2 inside{0.02f, 0.0f};
    const Vec2 outside{0.06f, 0.0f};
    const Vec2 tangent{0.0f, 0.04f};
    const Vec3 axial{0.0f, 0.0f, 1.0f};
    const Vec3 outward{1.0f, 0.0f, 0.2f};
    const Vec3 grazing{1.0f, 0.0f, 0.5f};
    const f32 sentinels[] = {cylinder_hit_height(centre, axial, radius, length),
                             cylinder_hit_height(inside, axial, radius, length),
                             cylinder_hit_height(outside, axial, radius, length),
                             cylinder_hit_height(outside, outward, radius, length),
                             cylinder_hit_height(tangent, grazing, radius, length)};
    for (const f32 hit : sentinels) {
        CHECK(std::isfinite(hit));
        CHECK(hit < -1.0e19f);
    }

    // A backwards ray from outside the tube enters and leaves through two
    // forward crossings; the implementation reports the lower forward
    // crossing's height, which is the far side here, not the entry. Pinned
    // as-is: backwards rays are outside the intended use (the direction
    // points at the scene), but the selection rule is part of the answer.
    const Vec2 behind{0.08f, 0.0f};
    const Vec3 backwards{-1.0f, 0.0f, -0.5f};
    const double far_height =
        oracle_cylinder_height(behind, backwards, radius, length, false);
    const double near_height =
        oracle_cylinder_height(behind, backwards, radius, length, true);
    CHECK_NEAR(cylinder_hit_height(behind, backwards, radius, length), far_height, 1.0e-5);
    CHECK(std::fabs(far_height - near_height) > 0.01);

    // Deterministic fuzz over forward rays: value against the oracle, or
    // both agreeing there is no crossing.
    Lcg rng(777u);
    for (u32 i = 0; i < 2000; ++i) {
        const Vec2 origin{rng.range(-0.09f, 0.09f), rng.range(-0.09f, 0.09f)};
        const Vec3 direction{rng.range(-1.0f, 1.0f), rng.range(-1.0f, 1.0f),
                             rng.range(0.25f, 1.5f)};
        const double expected =
            oracle_cylinder_height(origin, direction, radius, length, true);
        const f32 actual = cylinder_hit_height(origin, direction, radius, length);
        if (expected < -1.0e19) {
            CHECK(std::isfinite(actual));
            CHECK(actual < -1.0e19f);
        } else {
            CHECK_NEAR(actual, expected, 2.0e-4 * (1.0 + std::fabs(expected)));
        }
    }
}

TEST_CASE(cowl_projected_barrel_factor_sign_and_anchors) {
    const BarrelProjection projection =
        project_barrel(kBarrel, kClip, kCoc, kFocus, kCocInfinity);

    // The anchors from the definitions, in double: sample depth 25, radius
    // at the rim just under the aperture radius, centre mirrored twice over.
    const double depth = 10.0 / (1.0 - 12.0 / 20.0);
    const double radius_at_rim = 0.5 * 0.05 * (1.0 - 0.04 / depth);
    const double factor = -radius_at_rim / 12.0;
    const double centre_x = -(0.6 * 0.018) * (0.10 / 0.05);
    const double centre_y = -(-0.4 * 0.012) * (0.10 / 0.05);
    CHECK_NEAR(projection.factor, factor, 1.0e-7);
    CHECK_NEAR(projection.centre_at_barrel_end.x, centre_x, 1.0e-7);
    CHECK_NEAR(projection.centre_at_barrel_end.y, centre_y, 1.0e-7);

    // The factor's sign does not depend on which side of focus the disc is
    // on -- foreground (negative CoC) and background project alike, only the
    // depth behind the radius at the rim changes.
    const f32 cocs[] = {-20.0f, -12.0f, -1.0f, 1.0f, 12.0f, 20.0f};
    for (const f32 coc : cocs) {
        const BarrelProjection p = project_barrel(kBarrel, kClip, coc, kFocus, kCocInfinity);
        CHECK(p.factor < 0.0f);
        CHECK(std::isfinite(p.factor));
    }
    const BarrelProjection foreground =
        project_barrel(kBarrel, kClip, -12.0f, kFocus, kCocInfinity);
    CHECK(foreground.factor < 0.0f);
    CHECK(std::fabs(foreground.factor) < std::fabs(projection.factor));

    // At the infinity radius the depth is infinite and the rim radius is the
    // aperture radius itself; past it the algebra runs on (negative depth,
    // slightly larger radius), still finite and still negative.
    const BarrelProjection at_infinity =
        project_barrel(kBarrel, kClip, 20.0f, kFocus, kCocInfinity);
    CHECK_NEAR(at_infinity.factor, -(0.5 * 0.05) / 20.0, 1.0e-7);
    const BarrelProjection past_infinity =
        project_barrel(kBarrel, kClip, 25.0f, kFocus, kCocInfinity);
    const double past_depth = 10.0 / (1.0 - 25.0 / 20.0);
    const double past_factor = -(0.5 * 0.05 * (1.0 - 0.04 / past_depth)) / 25.0;
    CHECK_NEAR(past_infinity.factor, past_factor, 1.0e-7);

    // Sample positions: a positive pixel offset lands negative at the rim
    // (the inversion the sign carries), and the visibility follows.
    const Vec2 pix_east{12.0f, 0.0f};
    const Vec2 pix_west{-12.0f, 0.0f};
    const Vec2 pix_north{0.0f, 12.0f};
    const Vec2 pix_south{0.0f, -12.0f};
    const Vec2 pix_centre{0.0f, 0.0f};
    const double expected_east_x = centre_x + 12.0 * factor;
    const Vec2 east = barrel_end_position(pix_east, projection);
    CHECK_NEAR(east.x, expected_east_x, 1.0e-7);
    CHECK_NEAR(east.y, centre_y, 1.0e-7);
    CHECK(east.x < projection.centre_at_barrel_end.x);
    CHECK(barrel_visibility(pix_east, projection, kBarrel.radius) == 0.0f);
    CHECK(barrel_visibility(pix_west, projection, kBarrel.radius) == 1.0f);
    CHECK(barrel_visibility(pix_north, projection, kBarrel.radius) == 1.0f);
    CHECK(barrel_visibility(pix_south, projection, kBarrel.radius) == 0.0f);
    CHECK(barrel_visibility(pix_centre, projection, kBarrel.radius) == 1.0f);

    // Exactly on the rim counts as taken: a centre on the radius with a zero
    // offset sits on the circle, not inside it.
    BarrelProjection on_rim{{kBarrel.radius, 0.0f}, 0.0f};
    CHECK(barrel_visibility(pix_centre, on_rim, kBarrel.radius) == 0.0f);
    on_rim.centre_at_barrel_end.x = kBarrel.radius * 0.999f;
    CHECK(barrel_visibility(pix_centre, on_rim, kBarrel.radius) == 1.0f);
}

TEST_CASE(cowl_coc_zero_guard_stays_finite) {
    // A disc of no size has no factor: every offset maps onto the centre,
    // whose own visibility every sample then shares.
    const BarrelProjection point = project_barrel(kBarrel, kClip, 0.0f, kFocus, kCocInfinity);
    CHECK(point.factor == 0.0f);
    CHECK(std::isfinite(point.centre_at_barrel_end.x));
    CHECK(std::isfinite(point.centre_at_barrel_end.y));
    const Vec2 far_a{100.0f, 50.0f};
    const Vec2 far_b{-100.0f, -50.0f};
    CHECK(barrel_visibility(far_a, point, kBarrel.radius) ==
          barrel_visibility(far_b, point, kBarrel.radius));
    const double centre_x = -(0.6 * 0.018) * (0.10 / 0.05);
    const double centre_y = -(-0.4 * 0.012) * (0.10 / 0.05);
    const double centre_inside =
        (centre_x * centre_x + centre_y * centre_y <
         static_cast<double>(kBarrel.radius) * kBarrel.radius)
            ? 1.0
            : 0.0;
    CHECK(barrel_visibility(far_a, point, kBarrel.radius) == static_cast<f32>(centre_inside));

    // Below the point threshold the same guard applies; just above it the
    // factor is the plain ratio, large and negative.
    const BarrelProjection whisper =
        project_barrel(kBarrel, kClip, 1.0e-9f, kFocus, kCocInfinity);
    CHECK(whisper.factor == 0.0f);
    const BarrelProjection small = project_barrel(kBarrel, kClip, 1.0e-3f, kFocus, kCocInfinity);
    const double small_depth = 10.0 / (1.0 - 0.001 / 20.0);
    const double small_factor = -(0.5 * 0.05 * (1.0 - 0.04 / small_depth)) / 0.001;
    CHECK(std::isfinite(small.factor));
    CHECK_NEAR(small.factor, small_factor, 1.0e-3);

    // A zero image distance puts the centre at the axis instead of dividing
    // by it; a zero focus keeps the aperture radius (the depth is zero, and
    // the infinity limit stands in).
    Barrel no_image = kBarrel;
    no_image.lens_image_distance = 0.0f;
    const BarrelProjection no_distance =
        project_barrel(no_image, kClip, kCoc, kFocus, kCocInfinity);
    CHECK(no_distance.centre_at_barrel_end.x == 0.0f);
    CHECK(no_distance.centre_at_barrel_end.y == 0.0f);
    const BarrelProjection no_focus = project_barrel(kBarrel, kClip, kCoc, 0.0f, kCocInfinity);
    CHECK(std::isfinite(no_focus.factor));
    CHECK_NEAR(no_focus.factor, -(0.5 * 0.05) / 12.0, 1.0e-7);
}

TEST_CASE(cowl_matte_direct_matches_plane_oracle) {
    const MatteBoxFlag flag{degrees(70.0), degrees(35.0), 0.06f};
    const Vec3 origin{0.0f, 0.0f, 0.0f};

    // Rays through points on the panel plane itself, at heights below the
    // rim, inside the flag's reach and past its far edge. The radial distance
    // of a plane point at height z follows from the plane equation.
    const double pitch = static_cast<double>(flag.pitch);
    const double roll = static_cast<double>(flag.roll);
    const double cot_pitch = std::cos(pitch) / std::sin(pitch);
    const double zs[] = {0.08, 0.13, 0.18};
    const double expected_zs[] = {1.0, 0.0, 1.0};
    for (u32 i = 0; i < 3; ++i) {
        const double radial =
            static_cast<double>(kBarrel.radius) -
            (zs[i] - static_cast<double>(kBarrel.length)) * cot_pitch;
        const Vec3 point{static_cast<f32>(std::cos(roll) * radial),
                         static_cast<f32>(std::sin(roll) * radial), static_cast<f32>(zs[i])};
        CHECK(matte_box_flag_visibility(origin, point, kBarrel.radius, kBarrel.length, flag) ==
              static_cast<f32>(expected_zs[i]));
        CHECK_NEAR(oracle_flag_visibility(origin, point, kBarrel.radius, kBarrel.length, flag),
                   expected_zs[i], 1.0e-12);
    }

    // A spread of rays against the double plane oracle.
    const Vec3 rays[] = {
        Vec3{0.0f, 0.0f, 1.0f},       // axial: meets the plane past the far edge
        Vec3{-0.5f, -0.3f, 1.0f},     // meets the plane backwards: passes
        Vec3{0.45f, 0.26f, 0.55f},    // meets it below the rim: passes
        Vec3{-0.26f, 0.45f, 0.34f},   // through the panel: taken
    };
    for (const Vec3& direction : rays) {
        const double expected =
            oracle_flag_visibility(origin, direction, kBarrel.radius, kBarrel.length, flag);
        CHECK(matte_box_flag_visibility(origin, direction, kBarrel.radius, kBarrel.length,
                                        flag) == static_cast<f32>(expected));
    }

    // A direction across the panel (no component along its normal) passes.
    const Vec3 across{-static_cast<f32>(std::sin(roll)), static_cast<f32>(std::cos(roll)), 0.0f};
    CHECK(matte_box_flag_visibility(origin, across, kBarrel.radius, kBarrel.length, flag) == 1.0f);

    // No flag, no occlusion: zero and negative lengths pass everything, and a
    // flat flag (pitch zero, an empty window) passes axial rays.
    const Vec3 through{0.45f, 0.26f, 0.55f};
    MatteBoxFlag no_length = flag;
    no_length.plane_length = 0.0f;
    CHECK(matte_box_flag_visibility(origin, through, kBarrel.radius, kBarrel.length,
                                    no_length) == 1.0f);
    MatteBoxFlag negative_length = flag;
    negative_length.plane_length = -0.06f;
    CHECK(matte_box_flag_visibility(origin, through, kBarrel.radius, kBarrel.length,
                                    negative_length) == 1.0f);
    const MatteBoxFlag flat{0.0f, degrees(35.0), 0.06f};
    const Vec3 axial{0.0f, 0.0f, 1.0f};
    CHECK(matte_box_flag_visibility(origin, axial, kBarrel.radius, kBarrel.length, flat) == 1.0f);
}

TEST_CASE(cowl_projected_matte_flag_anchors) {
    const MatteBoxFlag flag = scenario_flag();
    const Vec3 direction = scenario_object_direction();
    const ProjectedMatteBoxFlag projected =
        project_matte_box_flag(direction, kBarrel.radius, kBarrel.length, flag);

    // The far corner walked back to the rim plane along the object direction,
    // and the edge across the normal, computed in double from the same
    // definitions.
    const double pitch = static_cast<double>(flag.pitch);
    const double roll = static_cast<double>(flag.roll);
    const double sin_p = std::sin(pitch);
    const double cos_p = std::cos(pitch);
    const double flag_x = std::cos(roll) * (static_cast<double>(kBarrel.radius) -
                                            cos_p * static_cast<double>(flag.plane_length));
    const double flag_y = std::sin(roll) * (static_cast<double>(kBarrel.radius) -
                                            cos_p * static_cast<double>(flag.plane_length));
    const double step = static_cast<double>(flag.plane_length) * sin_p / direction.z;
    const double expected_bx = flag_x - static_cast<double>(direction.x) * step;
    const double expected_by = flag_y - static_cast<double>(direction.y) * step;
    CHECK_NEAR(projected.barrel_point.x, expected_bx, 1.0e-6);
    CHECK_NEAR(projected.barrel_point.y, expected_by, 1.0e-6);
    CHECK_NEAR(projected.edge_direction.x, std::sin(roll) * sin_p, 1.0e-6);
    CHECK_NEAR(projected.edge_direction.y, -std::cos(roll) * sin_p, 1.0e-6);

    // The walk lands on the rim plane: the corner's height minus its axial
    // travel is the barrel length, by construction of the step.
    const double flag_z = static_cast<double>(kBarrel.length) +
                          static_cast<double>(flag.plane_length) * sin_p;
    CHECK_NEAR(flag_z - static_cast<double>(direction.z) * step,
               static_cast<double>(kBarrel.length), 1.0e-9);

    // Side of the line: the hinge side is taken, the far side seen, and the
    // line itself taken. The visible-side direction is the edge turned so
    // its cross with the edge is positive.
    const Vec2 on_line = projected.barrel_point;
    const Vec2 visible_side{projected.barrel_point.x + projected.edge_direction.y * 0.01f,
                            projected.barrel_point.y - projected.edge_direction.x * 0.01f};
    const Vec2 hinge_side{projected.barrel_point.x - projected.edge_direction.y * 0.01f,
                          projected.barrel_point.y + projected.edge_direction.x * 0.01f};
    CHECK(projected_matte_box_flag_visibility(on_line, projected) == 0.0f);
    CHECK(projected_matte_box_flag_visibility(visible_side, projected) == 1.0f);
    CHECK(projected_matte_box_flag_visibility(hinge_side, projected) == 0.0f);

    // A sideways object direction never reaches the rim plane; the flag's own
    // corner stands in instead of a division by zero.
    const Vec3 sideways{0.1f, 0.2f, 0.0f};
    const ProjectedMatteBoxFlag flat_projection =
        project_matte_box_flag(sideways, kBarrel.radius, kBarrel.length, flag);
    CHECK(std::isfinite(flat_projection.barrel_point.x));
    CHECK_NEAR(flat_projection.barrel_point.x, flag_x, 1.0e-6);
    CHECK_NEAR(flat_projection.barrel_point.y, flag_y, 1.0e-6);
}

TEST_CASE(cowl_direct_vs_projected_agree_within_measured_band) {
    // Tolerances are set from a finer offline grid on this same scenario
    // (801 x 801 over the disc): the barrel paths disagreed on 0.12% of the
    // disc in a band 5.1e-05 m wide at the rim, the flag paths on 0.18% of
    // the barrel-visible samples within 8.5e-05 m of the edge line. The
    // bounds below carry roughly an eightfold margin over those numbers.
    const BarrelProjection projection =
        project_barrel(kBarrel, kClip, kCoc, kFocus, kCocInfinity);
    const MatteBoxFlag flag = scenario_flag();
    const Vec3 object_point = scenario_object_point();
    const ProjectedMatteBoxFlag projected_flag =
        project_matte_box_flag(scenario_object_direction(), kBarrel.radius, kBarrel.length, flag);

    constexpr int kGrid = 401;
    u32 total = 0;
    u32 barrel_disagreements = 0;
    u32 both_barrel_visible = 0;
    u32 flag_disagreements = 0;
    u32 combined_disagreements = 0;
    double max_barrel_margin = 0.0;
    double max_flag_distance = 0.0;

    for (int i = 0; i < kGrid; ++i) {
        for (int j = 0; j < kGrid; ++j) {
            const f32 px = -kCoc + 2.0f * kCoc * static_cast<f32>(i) / static_cast<f32>(kGrid - 1);
            const f32 py = -kCoc + 2.0f * kCoc * static_cast<f32>(j) / static_cast<f32>(kGrid - 1);
            if (px * px + py * py > kCoc * kCoc) {
                continue;
            }
            ++total;
            const Vec2 pixel{px, py};
            const f32 direct_barrel = direct_barrel_visibility(pixel, object_point);
            const f32 projected_barrel = barrel_visibility(pixel, projection, kBarrel.radius);
            const Vec2 sample = barrel_end_position(pixel, projection);
            const f32 direct_flag = direct_flag_visibility(pixel, object_point, flag);
            const f32 projected_flag_vis =
                projected_matte_box_flag_visibility(sample, projected_flag);

            if (direct_barrel != projected_barrel) {
                ++barrel_disagreements;
                const double margin =
                    std::sqrt(static_cast<double>(sample.x) * sample.x +
                              static_cast<double>(sample.y) * sample.y) -
                    static_cast<double>(kBarrel.radius);
                max_barrel_margin = std::max(max_barrel_margin, std::fabs(margin));
            }
            if (direct_barrel > 0.5f && projected_barrel > 0.5f) {
                ++both_barrel_visible;
                if (direct_flag != projected_flag_vis) {
                    ++flag_disagreements;
                    max_flag_distance =
                        std::max(max_flag_distance, std::fabs(signed_flag_distance(sample, projected_flag)));
                }
            }
            if (direct_barrel * direct_flag != projected_barrel * projected_flag_vis) {
                ++combined_disagreements;
            }
        }
    }

    CHECK(total > 0u);
    CHECK(static_cast<double>(barrel_disagreements) / static_cast<double>(total) < 0.01);
    CHECK(max_barrel_margin < 4.0e-4);
    CHECK(both_barrel_visible > 0u);
    CHECK(static_cast<double>(flag_disagreements) / static_cast<double>(both_barrel_visible) < 0.01);
    CHECK(max_flag_distance < 4.0e-4);
    CHECK(static_cast<double>(combined_disagreements) / static_cast<double>(total) < 0.01);
}

TEST_CASE(cowl_clipped_area_matches_closed_forms) {
    // Monte Carlo over the disc, fixed seed, against the two closed forms.
    // On the finer offline run (200k samples, same generator) the projected
    // barrel survival sat 1.3e-03 from the overlap area and the direct one
    // 2.3e-03 from it, the projected flag survival 6.3e-04 from its circular
    // segment, and the combined direct/projected survivals 1.4e-03 apart.
    // At this run's 60k samples the sampling noise alone is about 1.5e-03
    // for the barrel and 1.2e-03 for the flag; the bounds carry several
    // sigma of margin plus the measured approximation gap.
    const BarrelProjection projection =
        project_barrel(kBarrel, kClip, kCoc, kFocus, kCocInfinity);
    const MatteBoxFlag flag = scenario_flag();
    const Vec3 object_point = scenario_object_point();
    const ProjectedMatteBoxFlag projected_flag =
        project_matte_box_flag(scenario_object_direction(), kBarrel.radius, kBarrel.length, flag);

    constexpr u32 kSamples = 60000u;
    Lcg rng(12345u);
    u32 accepted = 0;
    u32 direct_barrel = 0;
    u32 projected_barrel = 0;
    u32 direct_combined = 0;
    u32 projected_combined = 0;
    u32 projected_flag_only = 0;
    while (accepted < kSamples) {
        const f32 px = rng.range(-kCoc, kCoc);
        const f32 py = rng.range(-kCoc, kCoc);
        if (px * px + py * py > kCoc * kCoc) {
            continue;
        }
        ++accepted;
        const Vec2 pixel{px, py};
        const f32 d_barrel = direct_barrel_visibility(pixel, object_point);
        const f32 p_barrel = barrel_visibility(pixel, projection, kBarrel.radius);
        const Vec2 sample = barrel_end_position(pixel, projection);
        const f32 d_flag = direct_flag_visibility(pixel, object_point, flag);
        const f32 p_flag = projected_matte_box_flag_visibility(sample, projected_flag);
        direct_barrel += d_barrel > 0.5f ? 1u : 0u;
        projected_barrel += p_barrel > 0.5f ? 1u : 0u;
        direct_combined += (d_barrel > 0.5f && d_flag > 0.5f) ? 1u : 0u;
        projected_combined += (p_barrel > 0.5f && p_flag > 0.5f) ? 1u : 0u;
        projected_flag_only += p_flag > 0.5f ? 1u : 0u;
    }

    // Barrel: the projected disc at the rim against the tube opening.
    const double depth = static_cast<double>(kFocus) /
                         (1.0 - static_cast<double>(kCoc) / static_cast<double>(kCocInfinity));
    const double rim_radius =
        0.5 * static_cast<double>(kBarrel.aperture) *
        (1.0 - static_cast<double>(kBarrel.radius) / depth);
    const double centre_x = -(0.6 * 0.018) * (0.10 / 0.05);
    const double centre_y = -(-0.4 * 0.012) * (0.10 / 0.05);
    const double centre_distance = std::sqrt(centre_x * centre_x + centre_y * centre_y);
    const double overlap =
        overlap_fraction(rim_radius, static_cast<double>(kBarrel.radius), centre_distance);

    // Flag: the same rim disc cut by the projected edge line. The signed
    // distance of the disc centre from the line uses the projected barrel
    // point and edge straight from the projection under test, while the
    // segment area itself is the closed form.
    const double flag_h = signed_flag_distance(projection.centre_at_barrel_end, projected_flag);
    const double segment = segment_fraction(rim_radius, flag_h);

    const double n = static_cast<double>(kSamples);
    CHECK_NEAR(static_cast<double>(projected_barrel) / n, overlap, 0.008);
    CHECK_NEAR(static_cast<double>(direct_barrel) / n, overlap, 0.012);
    CHECK_NEAR(static_cast<double>(projected_flag_only) / n, segment, 0.008);
    CHECK_NEAR(static_cast<double>(direct_combined) / n,
               static_cast<double>(projected_combined) / n, 0.01);
}

TEST_CASE(cowl_degenerate_inputs_stay_finite) {
    const f32 nan = std::numeric_limits<f32>::quiet_NaN();
    const f32 inf = std::numeric_limits<f32>::infinity();
    const Vec2 centre{0.0f, 0.0f};
    const Vec3 radial{0.6f, 0.0f, 0.8f};

    // Non-finite geometry reads as nothing there: the height is the sentinel
    // at a zero length, and every projection stays finite.
    const f32 height = cylinder_hit_height(centre, radial, nan, inf);
    CHECK(std::isfinite(height));
    CHECK(height < -1.0e19f);

    Barrel bad_barrel = kBarrel;
    bad_barrel.radius = nan;
    bad_barrel.length = inf;
    bad_barrel.sensor_size = {nan, -1.0f};
    bad_barrel.aperture = inf;
    bad_barrel.lens_image_distance = nan;
    const Vec2 bad_clip{nan, inf};
    const BarrelProjection bad_projection =
        project_barrel(bad_barrel, bad_clip, nan, inf, nan);
    CHECK(std::isfinite(bad_projection.factor));
    CHECK(std::isfinite(bad_projection.centre_at_barrel_end.x));
    CHECK(std::isfinite(bad_projection.centre_at_barrel_end.y));

    const BarrelProjection projection =
        project_barrel(kBarrel, kClip, kCoc, kFocus, kCocInfinity);
    const Vec2 bad_pixel{nan, inf};
    const Vec2 bad_sample = barrel_end_position(bad_pixel, projection);
    CHECK(std::isfinite(bad_sample.x));
    CHECK(std::isfinite(bad_sample.y));
    const f32 bad_visibility = barrel_visibility(bad_pixel, projection, kBarrel.radius);
    CHECK(bad_visibility == 0.0f || bad_visibility == 1.0f);

    const MatteBoxFlag bad_flag{nan, inf, nan};
    const Vec3 origin3{0.0f, 0.0f, 0.0f};
    CHECK(matte_box_flag_visibility(origin3, radial, kBarrel.radius, kBarrel.length,
                                    bad_flag) == 1.0f);
    const ProjectedMatteBoxFlag bad_projected =
        project_matte_box_flag(Vec3{nan, inf, nan}, kBarrel.radius, kBarrel.length, bad_flag);
    CHECK(std::isfinite(bad_projected.barrel_point.x));
    CHECK(std::isfinite(bad_projected.barrel_point.y));
    CHECK(std::isfinite(bad_projected.edge_direction.x));
    CHECK(std::isfinite(bad_projected.edge_direction.y));
    const f32 bad_flag_visibility =
        projected_matte_box_flag_visibility(bad_pixel, bad_projected);
    CHECK(bad_flag_visibility == 0.0f || bad_flag_visibility == 1.0f);

    // Negative lengths read as zero: a tube of no radius and no length is
    // never crossed, a sensor of negative size projects its centre to the
    // axis, and no opening at all takes every sample.
    CHECK(cylinder_hit_height(centre, radial, -0.04f, -0.10f) < -1.0e19f);
    Barrel negative_sensor = kBarrel;
    negative_sensor.sensor_size = {-0.036f, -0.024f};
    const BarrelProjection axis_projection =
        project_barrel(negative_sensor, kClip, kCoc, kFocus, kCocInfinity);
    CHECK(axis_projection.centre_at_barrel_end.x == 0.0f);
    CHECK(axis_projection.centre_at_barrel_end.y == 0.0f);
    CHECK(barrel_visibility(centre, projection, -1.0f) == 0.0f);

    // Zero directions: the cylinder is never crossed along the axis, and a
    // ray with no direction meets no panel.
    const Vec3 still{0.0f, 0.0f, 0.0f};
    CHECK(cylinder_hit_height(centre, still, kBarrel.radius, kBarrel.length) < -1.0e19f);
    CHECK(matte_box_flag_visibility(origin3, still, kBarrel.radius, kBarrel.length,
                                    scenario_flag()) == 1.0f);

    // A flat flag projects to a zero edge; the strict side test then reads
    // every sample as taken. Callers skip the projected test for such a flag
    // -- the direct test above is the one that passes everything.
    const MatteBoxFlag flat{0.0f, 0.7f, 0.06f};
    const ProjectedMatteBoxFlag flat_projected =
        project_matte_box_flag(scenario_object_direction(), kBarrel.radius, kBarrel.length, flat);
    CHECK(flat_projected.edge_direction.x == 0.0f);
    CHECK(flat_projected.edge_direction.y == 0.0f);
    CHECK(projected_matte_box_flag_visibility(centre, flat_projected) == 0.0f);
}
