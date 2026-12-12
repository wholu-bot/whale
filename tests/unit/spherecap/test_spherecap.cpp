#include "whale/spherecap/SphereCap.h"
#include "test_framework.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace {

using namespace whale;
using namespace whale::spherecap;

// Tolerances were set from an independent double-precision probe of the
// same constructions: a brute-force maximisation of NoH over the cap
// (grid plus pattern refinement) on the geometry grid used below
// (NoV in {0.05, 0.3, 0.55, 0.8, 1}, NoL in {-0.3, 0, 0.25, 0.6, 0.9},
// azimuth cosines in {-1, -0.4, 0.3, 1}, sin_alpha in {0.05, 0.2, 0.45,
// 0.75, 1}; 500 cases). Measured there: neither construction exceeds the
// brute-force maximum (worst signed error +1.3e-8, the brute force's own
// miss); the plain form's worst under-read is 0.0108 for NoV >= 0.8 and
// 0.0733 for NoV >= 0.55, the refined form's 7.9e-6 and 0.0152; the plain
// form is monotone in sin_alpha with no step down on a 1/40 sweep and
// never below the point value; the refined form at grazing views
// under-reads by up to 0.95, drops below the point value, and loses
// monotonicity (pinned as a measured flaw below). Bounds here carry
// float headroom over those numbers.

constexpr double kPiD = 3.14159265358979323846;

struct Vec3d {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

Vec3d add(const Vec3d& a, const Vec3d& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
Vec3d scale(const Vec3d& a, double s) { return {a.x * s, a.y * s, a.z * s}; }
double dot3(const Vec3d& a, const Vec3d& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vec3d cross3(const Vec3d& a, const Vec3d& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
double length3(const Vec3d& a) { return std::sqrt(dot3(a, a)); }
double saturate_d(double value) { return std::clamp(value, 0.0, 1.0); }

// The direction geometry behind a cosine triple: N at the pole, V in the
// xz-plane at polar cosine `no_v`, L at polar cosine `no_l` and azimuth
// cosine `cos_phi` about N.
struct Geometry {
    Vec3d n;
    Vec3d v;
    Vec3d l;
    double vo_l = 0.0;
};

Geometry dirs(double no_v, double no_l, double cos_phi) {
    const double sin_v = std::sqrt(std::max(0.0, 1.0 - no_v * no_v));
    const double sin_l = std::sqrt(std::max(0.0, 1.0 - no_l * no_l));
    const double sin_phi = std::sqrt(std::max(0.0, 1.0 - cos_phi * cos_phi));
    Geometry geometry;
    geometry.n = {0.0, 0.0, 1.0};
    geometry.v = {sin_v, 0.0, no_v};
    geometry.l = {sin_l * cos_phi, sin_l * sin_phi, no_l};
    geometry.vo_l = dot3(geometry.v, geometry.l);
    return geometry;
}

// Independent brute-force maximum of the saturated NoH over the cap of
// angular radius asin(sin_alpha) about the centre direction: a
// 73 x 180 grid over (polar angle, azimuth) in the cap, then pattern
// refinement. This shares no code with the module's closed form.
double brute_max_no_h(double no_v, double no_l, double cos_phi, double sin_alpha) {
    const Geometry geometry = dirs(no_v, no_l, cos_phi);
    const double alpha = std::asin(std::clamp(sin_alpha, 0.0, 1.0));
    const Vec3d helper = std::fabs(geometry.l.x) < 0.9 ? Vec3d{1.0, 0.0, 0.0} : Vec3d{0.0, 1.0, 0.0};
    Vec3d e1 = add(helper, scale(geometry.l, -dot3(helper, geometry.l)));
    e1 = scale(e1, 1.0 / length3(e1));
    const Vec3d e2 = cross3(geometry.l, e1);

    const auto value_at = [&](double theta, double phi) {
        const Vec3d offset = add(scale(e1, std::cos(phi)), scale(e2, std::sin(phi)));
        const Vec3d direction = add(scale(geometry.l, std::cos(theta)), scale(offset, std::sin(theta)));
        const Vec3d half = add(geometry.v, direction);
        const double length = length3(half);
        if (!(length > 1.0e-12)) {
            return -1.0e9;
        }
        return dot3(geometry.n, scale(half, 1.0 / length));
    };

    constexpr int kThetaSteps = 73;
    constexpr int kPhiSteps = 180;
    double best = -1.0e9;
    double best_theta = 0.0;
    double best_phi = 0.0;
    for (int it = 0; it < kThetaSteps; ++it) {
        const double theta = alpha * static_cast<double>(it) / static_cast<double>(kThetaSteps - 1);
        for (int ip = 0; ip < kPhiSteps; ++ip) {
            const double phi = 2.0 * kPiD * static_cast<double>(ip) / static_cast<double>(kPhiSteps);
            const double value = value_at(theta, phi);
            if (value > best) {
                best = value;
                best_theta = theta;
                best_phi = phi;
            }
        }
    }

    double step_theta = alpha > 0.0 ? alpha / 20.0 : 0.1;
    double step_phi = 2.0 * kPiD / 50.0;
    for (int iteration = 0; iteration < 300; ++iteration) {
        bool improved = false;
        const std::array<std::array<double, 2>, 8> moves{{
            {step_theta, 0.0}, {-step_theta, 0.0}, {0.0, step_phi}, {0.0, -step_phi},
            {step_theta, step_phi}, {step_theta, -step_phi}, {-step_theta, step_phi}, {-step_theta, -step_phi},
        }};
        for (const auto& move : moves) {
            const double theta = std::clamp(best_theta + move[0], 0.0, alpha);
            double phi = std::fmod(best_phi + move[1], 2.0 * kPiD);
            if (phi < 0.0) {
                phi += 2.0 * kPiD;
            }
            const double value = value_at(theta, phi);
            if (value > best + 1.0e-15) {
                best = value;
                best_theta = theta;
                best_phi = phi;
                improved = true;
            }
        }
        if (!improved) {
            step_theta *= 0.5;
            step_phi *= 0.5;
            if (step_theta < 1.0e-12 && step_phi < 1.0e-12) {
                break;
            }
        }
    }
    return saturate_d(best);
}

double point_no_h_d(double no_v, double no_l, double vo_l) {
    if (!(vo_l > -1.0)) {
        return 0.0;
    }
    return saturate_d((no_l + no_v) / std::sqrt(2.0 + 2.0 * vo_l));
}

bool frame_finite(const Frame& frame) {
    return std::isfinite(frame.no_l) && std::isfinite(frame.no_v) && std::isfinite(frame.vo_l) &&
           std::isfinite(frame.no_h) && std::isfinite(frame.vo_h);
}

bool frame_in_ranges(const Frame& frame) {
    return frame_finite(frame) && frame.no_h >= 0.0f && frame.no_h <= 1.0f && frame.vo_h >= 0.0f &&
           frame.vo_h <= 1.0f && frame.no_l >= -1.0f && frame.no_l <= 1.0f && frame.vo_l >= -1.0f &&
           frame.vo_l <= 1.0f;
}

constexpr std::array<double, 5> kNoVs{0.05, 0.3, 0.55, 0.8, 1.0};
constexpr std::array<double, 5> kNoLs{-0.3, 0.0, 0.25, 0.6, 0.9};
constexpr std::array<double, 4> kCosPhis{-1.0, -0.4, 0.3, 1.0};
constexpr std::array<double, 5> kSinAlphas{0.05, 0.2, 0.45, 0.75, 1.0};

} // namespace

TEST_CASE(spherecap_zero_sine_is_point_frame) {
    for (const double no_v : kNoVs) {
        for (const double no_l : kNoLs) {
            for (const double cos_phi : kCosPhis) {
                const double vo_l = dirs(no_v, no_l, cos_phi).vo_l;
                const Frame frame = sphere_cap_frame(static_cast<f32>(no_v), static_cast<f32>(no_l),
                                                     static_cast<f32>(vo_l), 0.0f, true);
                CHECK_NEAR(frame.no_v, no_v, 1.0e-6);
                CHECK_NEAR(frame.no_l, no_l, 1.0e-6);
                CHECK_NEAR(frame.vo_l, vo_l, 1.0e-6);
                // The oracle reads the f32-rounded inputs the module
                // actually received: near VoL = -1 the point formula
                // amplifies the rounding of vo_l alone past 1e-6.
                const double no_v_f = static_cast<double>(static_cast<f32>(no_v));
                const double no_l_f = static_cast<double>(static_cast<f32>(no_l));
                const double vo_l_f = static_cast<double>(static_cast<f32>(vo_l));
                CHECK_NEAR(frame.no_h, point_no_h_d(no_v_f, no_l_f, vo_l_f), 1.0e-5);
                const double inv = vo_l_f > -1.0 ? 1.0 / std::sqrt(2.0 + 2.0 * vo_l_f) : 0.0;
                CHECK_NEAR(frame.vo_h, saturate_d(inv + inv * vo_l_f), 1.0e-5);
                // A negative or non-finite sine is the point light too.
                CHECK_NEAR(sphere_max_no_h(static_cast<f32>(no_v), static_cast<f32>(no_l),
                                           static_cast<f32>(vo_l), -0.5f, false),
                           frame.no_h, 1.0e-7);
                CHECK_NEAR(sphere_max_no_h(static_cast<f32>(no_v), static_cast<f32>(no_l),
                                           static_cast<f32>(vo_l),
                                           std::numeric_limits<f32>::quiet_NaN(), true),
                           frame.no_h, 1.0e-7);
            }
        }
    }
}

TEST_CASE(spherecap_reachable_reflection_is_unit_no_h) {
    // Centre direction at the perfect-reflection direction itself: RoL = 1,
    // reachable for every positive sine. NoL then equals NoV and VoL is
    // 2*NoV^2 - 1; the frame keeps those centre cosines and sets NoH = 1,
    // VoH = |NoV|.
    for (const f32 no_v : {0.2f, 0.5f, 0.9f}) {
        const f32 no_l = no_v;
        const f32 vo_l = 2.0f * no_v * no_v - 1.0f;
        for (const f32 sin_alpha : {0.1f, 0.5f, 1.0f}) {
            for (const bool newton : {false, true}) {
                const Frame frame = sphere_cap_frame(no_v, no_l, vo_l, sin_alpha, newton);
                CHECK_NEAR(frame.no_h, 1.0, 1.0e-7);
                CHECK_NEAR(frame.vo_h, std::fabs(no_v), 1.0e-7);
                CHECK_NEAR(frame.no_l, no_l, 1.0e-7);
                CHECK_NEAR(frame.vo_l, vo_l, 1.0e-7);
            }
        }
    }
    // Partial reach: RoL = 0.96 against cos(alpha) = 0.866 at sin = 0.5.
    const double vo_l = dirs(0.8, 0.6, -1.0).vo_l;
    const Frame frame = sphere_cap_frame(0.8f, 0.6f, static_cast<f32>(vo_l), 0.5f, false);
    CHECK_NEAR(frame.no_h, 1.0, 1.0e-7);
    CHECK_NEAR(frame.vo_h, 0.8, 1.0e-6);
}

TEST_CASE(spherecap_never_exceeds_brute_force_max) {
    double max_over_plain = -1.0;
    double max_over_newton = -1.0;
    for (const double no_v : kNoVs) {
        for (const double no_l : kNoLs) {
            for (const double cos_phi : kCosPhis) {
                const double vo_l = dirs(no_v, no_l, cos_phi).vo_l;
                for (const double sin_alpha : kSinAlphas) {
                    const double brute = brute_max_no_h(no_v, no_l, cos_phi, sin_alpha);
                    const double plain = sphere_max_no_h(static_cast<f32>(no_v), static_cast<f32>(no_l),
                                                         static_cast<f32>(vo_l),
                                                         static_cast<f32>(sin_alpha), false);
                    const double newton = sphere_max_no_h(static_cast<f32>(no_v), static_cast<f32>(no_l),
                                                          static_cast<f32>(vo_l),
                                                          static_cast<f32>(sin_alpha), true);
                    max_over_plain = std::max(max_over_plain, plain - brute);
                    max_over_newton = std::max(max_over_newton, newton - brute);
                }
            }
        }
    }
    // Both constructions evaluate a direction inside the cap, so neither
    // can exceed the true maximum; the bound is float headroom over the
    // measured +1.3e-8 (the brute force's own miss at a sharp peak).
    CHECK(max_over_plain <= 5.0e-4);
    CHECK(max_over_newton <= 5.0e-4);
}

TEST_CASE(spherecap_accuracy_bands_from_probe) {
    double max_err_plain_high = 0.0;
    double max_err_newton_high = 0.0;
    double max_err_newton_mid = 0.0;
    for (const double no_v : kNoVs) {
        for (const double no_l : kNoLs) {
            for (const double cos_phi : kCosPhis) {
                const double vo_l = dirs(no_v, no_l, cos_phi).vo_l;
                for (const double sin_alpha : kSinAlphas) {
                    // Skip the antipodal-reflection degenerate (|RoL| near
                    // 1): the closed form is undefined there and the module
                    // returns the point frame by guard, pinned separately.
                    const double ro_l = 2.0 * no_l * no_v - vo_l;
                    if (std::sqrt(std::max(0.0, 1.0 - ro_l * ro_l)) <= 1.0e-3) {
                        continue;
                    }
                    const double brute = brute_max_no_h(no_v, no_l, cos_phi, sin_alpha);
                    const double plain = sphere_max_no_h(static_cast<f32>(no_v), static_cast<f32>(no_l),
                                                         static_cast<f32>(vo_l),
                                                         static_cast<f32>(sin_alpha), false);
                    const double newton = sphere_max_no_h(static_cast<f32>(no_v), static_cast<f32>(no_l),
                                                          static_cast<f32>(vo_l),
                                                          static_cast<f32>(sin_alpha), true);
                    if (no_v >= 0.8) {
                        max_err_plain_high = std::max(max_err_plain_high, std::fabs(plain - brute));
                        max_err_newton_high = std::max(max_err_newton_high, std::fabs(newton - brute));
                    }
                    if (no_v >= 0.55) {
                        max_err_newton_mid = std::max(max_err_newton_mid, std::fabs(newton - brute));
                    }
                }
            }
        }
    }
    // Probe-measured in double: 0.0108, 7.9e-6 and 0.0152 respectively;
    // the bounds carry float and grid headroom, not a claim of exactness.
    CHECK(max_err_plain_high <= 0.015);
    CHECK(max_err_newton_high <= 5.0e-5);
    CHECK(max_err_newton_mid <= 0.02);
}

TEST_CASE(spherecap_plain_monotone_and_never_below_point) {
    double worst_drop = 0.0;
    double worst_below_point = 0.0;
    for (const double no_v : kNoVs) {
        for (const double no_l : kNoLs) {
            for (const double cos_phi : kCosPhis) {
                const double vo_l = dirs(no_v, no_l, cos_phi).vo_l;
                const double point = sphere_max_no_h(static_cast<f32>(no_v), static_cast<f32>(no_l),
                                                     static_cast<f32>(vo_l), 0.0f, false);
                double previous = point;
                for (int step = 1; step <= 40; ++step) {
                    const f32 sin_alpha = static_cast<f32>(step) / 40.0f;
                    const double value = sphere_max_no_h(static_cast<f32>(no_v), static_cast<f32>(no_l),
                                                         static_cast<f32>(vo_l), sin_alpha, false);
                    worst_drop = std::max(worst_drop, previous - value);
                    worst_below_point = std::max(worst_below_point, point - value);
                    previous = value;
                }
            }
        }
    }
    // Measured in double on this grid: no step down and never below the
    // point value (the plain direction only rotates towards reflection).
    CHECK(worst_drop <= 1.0e-6);
    CHECK(worst_below_point <= 1.0e-6);
}

TEST_CASE(spherecap_small_touching_and_inside_limits) {
    // Radius to zero: the clamped value leaves the point value linearly in
    // sin_alpha (measured slopes 0.41..0.52 on these geometries), so at
    // sin_alpha = 1e-3 the move is under 1e-3 and never below the point.
    const std::array<std::array<double, 3>, 3> small_cases{{
        {0.5, 0.4, 0.0},
        {0.2, 0.8, -0.5},
        {0.9, 0.1, 1.0},
    }};
    for (const auto& geometry : small_cases) {
        const double vo_l = dirs(geometry[0], geometry[1], geometry[2]).vo_l;
        const double point = sphere_max_no_h(static_cast<f32>(geometry[0]), static_cast<f32>(geometry[1]),
                                             static_cast<f32>(vo_l), 0.0f, false);
        for (const bool newton : {false, true}) {
            const double value = sphere_max_no_h(static_cast<f32>(geometry[0]),
                                                 static_cast<f32>(geometry[1]), static_cast<f32>(vo_l),
                                                 1.0e-3f, newton);
            CHECK(std::fabs(value - point) <= 1.0e-3);
        }
        const double plain_small = sphere_max_no_h(static_cast<f32>(geometry[0]),
                                                   static_cast<f32>(geometry[1]), static_cast<f32>(vo_l),
                                                   1.0e-3f, false);
        CHECK(plain_small >= point - 1.0e-7);
    }

    // Touching (sin_alpha = 1, the hemisphere cap): a coplanar case the
    // plain rotation solves exactly (probe: module and brute agree to
    // 1e-9 in double at 0.742681267).
    const double touch_brute = brute_max_no_h(0.3, -0.2, 1.0, 1.0);
    const double touch_vo_l = dirs(0.3, -0.2, 1.0).vo_l;
    for (const bool newton : {false, true}) {
        const double value = sphere_max_no_h(0.3f, -0.2f, static_cast<f32>(touch_vo_l), 1.0f, newton);
        CHECK_NEAR(value, touch_brute, 2.0e-4);
    }

    // Inside the source sphere the sine saturates: any sin_alpha above one
    // reads exactly as the touching hemisphere, not as the whole sphere
    // (whose maximum would be 1; the hemisphere value here is ~0.74).
    for (const bool newton : {false, true}) {
        const Frame touching = sphere_cap_frame(0.3f, -0.2f, static_cast<f32>(touch_vo_l), 1.0f, newton);
        const Frame inside = sphere_cap_frame(0.3f, -0.2f, static_cast<f32>(touch_vo_l), 2.0f, newton);
        const Frame deep = sphere_cap_frame(0.3f, -0.2f, static_cast<f32>(touch_vo_l), 100.0f, newton);
        CHECK_NEAR(inside.no_h, touching.no_h, 1.0e-7);
        CHECK_NEAR(deep.no_h, touching.no_h, 1.0e-7);
        CHECK(inside.no_h < 0.99f);
        CHECK(frame_in_ranges(inside));
    }
}

TEST_CASE(spherecap_newton_grazing_flaw_is_measured) {
    // The refined step's measured flaw at a grazing view (probe, double):
    // NoV = 0.05, NoL = 0.25, azimuth cosine 0.3, sin_alpha = 1 -- the true
    // cap maximum is 0.947, the plain direction reads 0.542, and the
    // refined value collapses to 0. This pins the documented envelope;
    // improving the step should change this case consciously.
    const double vo_l = dirs(0.05, 0.25, 0.3).vo_l;
    const double brute = brute_max_no_h(0.05, 0.25, 0.3, 1.0);
    CHECK(brute > 0.94);
    const double plain = sphere_max_no_h(0.05f, 0.25f, static_cast<f32>(vo_l), 1.0f, false);
    const double newton = sphere_max_no_h(0.05f, 0.25f, static_cast<f32>(vo_l), 1.0f, true);
    CHECK(plain > 0.4);
    CHECK(plain < 0.65);
    CHECK(newton < 0.01);
    CHECK(newton < brute - 0.9);

    // The same flaw breaks monotonicity in sin_alpha at this view: a sweep
    // in steps of 1/40 drops by more than 0.015 in a single step (probe
    // maximum drop 0.033 on the NoV = 0.05 row), while the plain form has
    // no step down on the same sweep.
    const double graze_vo_l = dirs(0.05, 0.25, -0.4).vo_l;
    double max_newton_drop = 0.0;
    double previous_newton = sphere_max_no_h(0.05f, 0.25f, static_cast<f32>(graze_vo_l), 0.0f, true);
    double previous_plain = sphere_max_no_h(0.05f, 0.25f, static_cast<f32>(graze_vo_l), 0.0f, false);
    double max_plain_drop = 0.0;
    for (int step = 1; step <= 40; ++step) {
        const f32 sin_alpha = static_cast<f32>(step) / 40.0f;
        const double newton_value =
            sphere_max_no_h(0.05f, 0.25f, static_cast<f32>(graze_vo_l), sin_alpha, true);
        const double plain_value =
            sphere_max_no_h(0.05f, 0.25f, static_cast<f32>(graze_vo_l), sin_alpha, false);
        max_newton_drop = std::max(max_newton_drop, previous_newton - newton_value);
        max_plain_drop = std::max(max_plain_drop, previous_plain - plain_value);
        previous_newton = newton_value;
        previous_plain = plain_value;
    }
    CHECK(max_newton_drop > 0.015);
    CHECK(max_plain_drop <= 1.0e-6);
}

TEST_CASE(spherecap_degenerate_and_extremes_finite) {
    // Reflection antipodal to the centre direction (RoL = -1 exactly:
    // NoV = 0.5, NoL = -0.5, VoL = 0.5): the rotation direction vanishes,
    // so the module returns the point frame by guard at every sine. (The
    // true cap maxima there are 0.05 / 0.26 / 0.71 at sin 0.1 / 0.5 / 1 in
    // the probe; the guard trades that corner for finiteness.)
    const Frame point = point_frame(0.5f, -0.5f, 0.5f);
    for (const f32 sin_alpha : {0.1f, 0.5f, 1.0f}) {
        for (const bool newton : {false, true}) {
            const Frame frame = sphere_cap_frame(0.5f, -0.5f, 0.5f, sin_alpha, newton);
            CHECK(frame_in_ranges(frame));
            CHECK_NEAR(frame.no_h, point.no_h, 1.0e-7);
            CHECK_NEAR(frame.no_l, point.no_l, 1.0e-7);
            CHECK_NEAR(frame.vo_l, point.vo_l, 1.0e-7);
        }
    }

    // Non-finite cosines clean to zero and stay finite and in range.
    const f32 nan = std::numeric_limits<f32>::quiet_NaN();
    const f32 inf = std::numeric_limits<f32>::infinity();
    for (const bool newton : {false, true}) {
        CHECK(frame_in_ranges(sphere_cap_frame(nan, nan, nan, 0.5f, newton)));
        CHECK(frame_in_ranges(sphere_cap_frame(inf, -inf, inf, inf, newton)));
    }

    // Out-of-range cosines clamp onto their in-range counterparts exactly.
    for (const bool newton : {false, true}) {
        const Frame clamped = sphere_cap_frame(2.0f, -2.0f, 5.0f, 0.3f, newton);
        const Frame saturated = sphere_cap_frame(1.0f, -1.0f, 1.0f, 0.3f, newton);
        CHECK_NEAR(clamped.no_h, saturated.no_h, 1.0e-7);
        CHECK_NEAR(clamped.no_l, saturated.no_l, 1.0e-7);
        CHECK_NEAR(clamped.vo_l, saturated.vo_l, 1.0e-7);
    }

    // View opposite light: the half-vector is undefined and reads zero at
    // the point limit; every sine stays finite and in range.
    const Frame opposed = sphere_cap_frame(0.0f, 0.0f, -1.0f, 0.0f, false);
    CHECK_NEAR(opposed.no_h, 0.0, 1.0e-7);
    CHECK_NEAR(opposed.vo_h, 0.0, 1.0e-7);
    CHECK(frame_in_ranges(sphere_cap_frame(0.0f, 0.0f, -1.0f, 0.5f, true)));

    // Every frame on the probe grid, both constructions, is finite and in
    // range -- the range guard the module promises on cleaned inputs.
    for (const double no_v : kNoVs) {
        for (const double no_l : kNoLs) {
            for (const double cos_phi : kCosPhis) {
                const double vo_l = dirs(no_v, no_l, cos_phi).vo_l;
                for (const double sin_alpha : kSinAlphas) {
                    for (const bool newton : {false, true}) {
                        const Frame frame = sphere_cap_frame(static_cast<f32>(no_v), static_cast<f32>(no_l),
                                                             static_cast<f32>(vo_l),
                                                             static_cast<f32>(sin_alpha), newton);
                        CHECK(frame_in_ranges(frame));
                    }
                }
            }
        }
    }
}
