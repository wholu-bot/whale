#include "whale/rebound/Rebound.h"
#include "test_framework.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace {

using namespace whale;
using namespace whale::rebound;

constexpr f64 kPiD = 3.14159265358979323846;

// Independent oracles, written in double precision straight from the defining
// forms, so the implementation is checked against the definitions and against
// hand-computed anchors -- never against a copy of itself.
f64 oracle_bounce0(f64 ao) {
    // The quotient form, before it is folded to (1 - ao)^(3/4) / 2.
    return ao * (1.0 + (1.0 - ao) / (2.0 * std::sqrt(std::sqrt(1.0 - ao))));
}

f64 oracle_bounce1(f64 ao) {
    return 27.576937094210385 * ao * std::pow(1.0 - ao, 1.5) *
           std::exp(-3.3364392003423804 * std::sqrt(std::sqrt(ao)));
}

f64 oracle_distant(f64 diffuse, f64 ao) {
    const f64 f0 = ao >= 1.0 ? 1.0 : oracle_bounce0(ao);
    const f64 f1 = oracle_bounce1(ao);
    const f64 tau = 1.0 - f1 / std::max(1.0 - f0, 1.0e-5);
    return f0 + diffuse / std::max(1.0 - diffuse * tau, 1.0e-5) * f1;
}

f64 oracle_cone(f64 first, f64 second, f64 separation) {
    const f64 difference = std::fabs(first - second);
    const f64 run = first + second - difference;
    const f64 x = 1.0 - std::clamp((separation - difference) / run, 0.0, 1.0);
    return x * x * (3.0 - 2.0 * x);
}

// Rotates a vector about the Y axis by `angle`, for the invariance checks.
Vec3 rotate_y(const Vec3& value, f64 angle) {
    const f64 c = std::cos(angle);
    const f64 s = std::sin(angle);
    return Vec3{static_cast<f32>(value.x * c + value.z * s), value.y,
                static_cast<f32>(-value.x * s + value.z * c)};
}

bool in_unit_range(f32 value) { return std::isfinite(value) && value >= 0.0f && value <= 1.0f; }

} // namespace

TEST_CASE(rebound_bounce_rescale_anchors_and_sweep) {
    // Endpoints: nothing arrives at full occlusion, nothing needs returning
    // at none.
    CHECK_NEAR(bounce0_rescale(0.0f), 0.0, 1.0e-9);
    CHECK_NEAR(bounce0_rescale(1.0f), 1.0, 1.0e-9);
    CHECK_NEAR(bounce1_rescale(0.0f), 0.0, 1.0e-9);
    CHECK_NEAR(bounce1_rescale(1.0f), 0.0, 1.0e-9);

    // Hand-computed values of the two curves.
    CHECK_NEAR(bounce0_rescale(0.1f), 0.146201054, 1.0e-6);
    CHECK_NEAR(bounce0_rescale(0.25f), 0.350740931, 1.0e-6);
    CHECK_NEAR(bounce0_rescale(0.5f), 0.648650889, 1.0e-6);
    CHECK_NEAR(bounce0_rescale(0.75f), 0.882582521, 1.0e-6);
    CHECK_NEAR(bounce0_rescale(0.9f), 0.980022573, 1.0e-6);
    CHECK_NEAR(bounce1_rescale(0.1f), 0.360644094, 1.0e-6);
    CHECK_NEAR(bounce1_rescale(0.25f), 0.423138199, 1.0e-6);
    CHECK_NEAR(bounce1_rescale(0.5f), 0.294791219, 1.0e-6);
    CHECK_NEAR(bounce1_rescale(0.75f), 0.115897357, 1.0e-6);
    CHECK_NEAR(bounce1_rescale(0.9f), 0.030441069, 1.0e-6);

    // The first curve overshoots just below full visibility and comes back:
    // above one near ao = 0.99, at its peak of about 1.00614 near 0.983, and
    // exactly one at the endpoint.
    CHECK(bounce0_rescale(0.99f) > 1.0f);
    CHECK_NEAR(bounce0_rescale(0.99f), 1.005653274, 1.0e-6);
    CHECK_NEAR(bounce0_rescale(0.98316f), 1.006140039, 2.0e-6);

    // Sweep: the first curve never dips below zero and stays inside its
    // overshoot bound; the second is a single hump, zero at both ends and
    // highest somewhere in the low-middle of the range.
    f32 peak0 = 0.0f;
    f32 peak1 = 0.0f;
    f32 peak1_at = 0.0f;
    for (i32 i = 0; i <= 2000; ++i) {
        const f32 ao = static_cast<f32>(i) / 2000.0f;
        const f32 b0 = bounce0_rescale(ao);
        const f32 b1 = bounce1_rescale(ao);
        CHECK(std::isfinite(b0));
        CHECK(std::isfinite(b1));
        CHECK(b0 >= 0.0f);
        CHECK(b0 <= 1.0062f);
        CHECK(b1 >= 0.0f);
        peak0 = std::max(peak0, b0);
        if (b1 > peak1) {
            peak1 = b1;
            peak1_at = ao;
        }
    }
    CHECK(peak0 > 1.006f);
    CHECK(peak1 > 0.425f);
    CHECK(peak1 < 0.4255f);
    CHECK(peak1_at > 0.15f);
    CHECK(peak1_at < 0.30f);
    // The hump is single: readings fall away on either side of the peak.
    CHECK(bounce1_rescale(0.22f) > bounce1_rescale(0.05f));
    CHECK(bounce1_rescale(0.22f) > bounce1_rescale(0.6f));
}

TEST_CASE(rebound_bounce_rescale_matches_defining_forms) {
    // Against the quotient form of the first curve and the defining product
    // of the second, in double precision, across the open interval.
    for (i32 i = 1; i < 500; ++i) {
        const f64 ao = static_cast<f64>(i) / 500.0;
        const f32 input = static_cast<f32>(ao);
        CHECK_NEAR(bounce0_rescale(input), oracle_bounce0(ao), 2.0e-6);
        CHECK_NEAR(bounce1_rescale(input), oracle_bounce1(ao), 2.0e-6);
    }
    // Out of range clamps to the endpoints, and non-finite reads as zero.
    CHECK_NEAR(bounce0_rescale(-0.5f), bounce0_rescale(0.0f), 1.0e-9);
    CHECK_NEAR(bounce0_rescale(2.0f), 1.0, 1.0e-9);
    CHECK_NEAR(bounce1_rescale(-0.5f), 0.0, 1.0e-9);
    CHECK_NEAR(bounce1_rescale(2.0f), 0.0, 1.0e-9);
    const f32 nan = std::numeric_limits<f32>::quiet_NaN();
    const f32 inf = std::numeric_limits<f32>::infinity();
    CHECK_NEAR(bounce0_rescale(nan), 0.0, 1.0e-9);
    CHECK_NEAR(bounce1_rescale(nan), 0.0, 1.0e-9);
    CHECK_NEAR(bounce0_rescale(inf), 0.0, 1.0e-9);
}

TEST_CASE(rebound_distant_rescale_anchors) {
    // Full occlusion returns nothing on any channel, and full visibility
    // returns one on any channel -- the two anchors of the rescale.
    for (f32 d : {0.0f, 0.2f, 0.5f, 0.8f, 1.0f}) {
        const Vec3 occluded = distant_illumination_rescale(Vec3{d, d, d}, 0.0f);
        CHECK_NEAR(occluded.x, 0.0, 1.0e-9);
        CHECK_NEAR(occluded.y, 0.0, 1.0e-9);
        CHECK_NEAR(occluded.z, 0.0, 1.0e-9);
        const Vec3 open = distant_illumination_rescale(Vec3{d, d, d}, 1.0f);
        CHECK_NEAR(open.x, 1.0, 1.0e-9);
        CHECK_NEAR(open.y, 1.0, 1.0e-9);
        CHECK_NEAR(open.z, 1.0, 1.0e-9);
    }

    // A black surface keeps exactly the first share; a white one is handed
    // everything back at every occlusion away from the overshoot band.
    const f32 aos[] = {0.1f, 0.25f, 0.5f, 0.75f, 0.9f};
    for (f32 ao : aos) {
        const Vec3 black = distant_illumination_rescale(Vec3{0.0f, 0.0f, 0.0f}, ao);
        CHECK_NEAR(black.x, bounce0_rescale(ao), 1.0e-6);
        CHECK_NEAR(black.y, bounce0_rescale(ao), 1.0e-6);
        CHECK_NEAR(black.z, bounce0_rescale(ao), 1.0e-6);
        const Vec3 white = distant_illumination_rescale(Vec3{1.0f, 1.0f, 1.0f}, ao);
        CHECK_NEAR(white.x, 1.0, 1.0e-6);
        CHECK_NEAR(white.y, 1.0, 1.0e-6);
        CHECK_NEAR(white.z, 1.0, 1.0e-6);
    }

    // Hand-computed interior values, rising with the albedo as the bounce
    // share is let back in.
    CHECK_NEAR(distant_illumination_rescale(Vec3{0.5f, 0.5f, 0.5f}, 0.5f).x, 0.808948317, 1.0e-6);
    CHECK_NEAR(distant_illumination_rescale(Vec3{0.2f, 0.2f, 0.2f}, 0.5f).x, 0.709570419, 1.0e-6);
    CHECK_NEAR(distant_illumination_rescale(Vec3{0.8f, 0.8f, 0.8f}, 0.5f).x, 0.919343307, 1.0e-6);
    CHECK_NEAR(distant_illumination_rescale(Vec3{0.2f, 0.2f, 0.2f}, 0.25f).x, 0.441704654, 1.0e-6);
    CHECK_NEAR(distant_illumination_rescale(Vec3{0.8f, 0.8f, 0.8f}, 0.1f).x, 0.682555098, 1.0e-6);

    // Inside the first curve's overshoot band the white anchor rides over one
    // with it, by a few thousandths.
    CHECK_NEAR(distant_illumination_rescale(Vec3{1.0f, 1.0f, 1.0f}, 0.99f).x, 1.005663274, 1.0e-6);

    // Channels are independent: each albedo component takes its own rescale.
    const Vec3 mixed = distant_illumination_rescale(Vec3{1.0f, 0.5f, 0.0f}, 0.5f);
    CHECK_NEAR(mixed.x, 1.0, 1.0e-6);
    CHECK_NEAR(mixed.y, 0.808948317, 1.0e-6);
    CHECK_NEAR(mixed.z, 0.648650889, 1.0e-6);
}

TEST_CASE(rebound_distant_rescale_invariants_sweep) {
    // Against the defining form in double precision, and the bounds the
    // rescale keeps over the whole physical square.
    for (i32 i = 0; i <= 40; ++i) {
        const f64 ao = static_cast<f64>(i) / 40.0;
        f32 previous = -1.0f;
        for (i32 j = 0; j <= 20; ++j) {
            const f64 d = static_cast<f64>(j) / 20.0;
            const f32 got = distant_illumination_rescale(
                                Vec3{static_cast<f32>(d), static_cast<f32>(d), static_cast<f32>(d)},
                                static_cast<f32>(ao))
                                .x;
            CHECK_NEAR(got, oracle_distant(d, ao), 2.0e-6);
            CHECK(std::isfinite(got));
            CHECK(got >= 0.0f);
            CHECK(got <= 1.0062f);
            // More albedo keeps more of the returning share, monotonically,
            // outside the overshoot band where the first share bends back.
            if (ao < 0.9) {
                CHECK(got >= previous - 1.0e-7f);
            }
            previous = got;
        }
    }
    // A non-finite albedo component reads as zero: that channel is the black
    // anchor, the others are untouched.
    const f32 nan = std::numeric_limits<f32>::quiet_NaN();
    const Vec3 got = distant_illumination_rescale(Vec3{nan, 0.5f, 1.0f}, 0.5f);
    CHECK_NEAR(got.x, bounce0_rescale(0.5f), 1.0e-6);
    CHECK_NEAR(got.y, 0.808948317, 1.0e-6);
    CHECK_NEAR(got.z, 1.0, 1.0e-6);
}

TEST_CASE(rebound_cone_cone_anchors) {
    const f32 pi = static_cast<f32>(kPiD);

    // Coaxial cones always overlap fully, whatever their widths.
    CHECK_NEAR(cone_cone_intersection(0.5f, 0.5f, 0.0f), 1.0, 1.0e-9);
    CHECK_NEAR(cone_cone_intersection(1.0f, 0.5f, 0.0f), 1.0, 1.0e-9);
    CHECK_NEAR(cone_cone_intersection(pi, pi, 0.0f), 1.0, 1.0e-9);

    // Nested: the narrower cone's axis inside the wider one. The boundary is
    // separation at the difference of the half-angles.
    CHECK_NEAR(cone_cone_intersection(2.0f, 1.0f, 0.5f), 1.0, 1.0e-9);
    CHECK_NEAR(cone_cone_intersection(2.0f, 1.0f, 1.0f), 1.0, 1.0e-9);
    CHECK_NEAR(cone_cone_intersection(0.2f, 1.0f, 0.8f), 1.0, 1.0e-9);

    // Disjoint: separation at the sum of the half-angles and beyond.
    CHECK_NEAR(cone_cone_intersection(2.0f, 1.0f, 3.0f), 0.0, 1.0e-9);
    CHECK_NEAR(cone_cone_intersection(2.0f, 1.0f, 4.0f), 0.0, 1.0e-9);
    CHECK_NEAR(cone_cone_intersection(0.5f, 0.5f, 1.0f), 0.0, 1.0e-9);
    CHECK_NEAR(cone_cone_intersection(0.5f, 0.5f, 1.5f), 0.0, 1.0e-9);

    // Midpoints of the crossing answer one half, by the smoothstep's symmetry.
    CHECK_NEAR(cone_cone_intersection(0.5f, 0.5f, 0.5f), 0.5, 1.0e-9);
    CHECK_NEAR(cone_cone_intersection(2.0f, 1.0f, 2.0f), 0.5, 1.0e-9);
    CHECK_NEAR(cone_cone_intersection(0.2f, 1.0f, 1.0f), 0.5, 1.0e-9);
    CHECK_NEAR(cone_cone_intersection(pi, pi, pi), 0.5, 1.0e-6);

    // A quarter of the way across an equal pair: x = 3/4 in the smoothstep,
    // (9/16) * (3/2) = 27/32.
    CHECK_NEAR(cone_cone_intersection(0.5f, 0.5f, 0.25f), 0.84375, 1.0e-9);

    // A zero-width cone is a ray: inside the other cone it meets, outside not,
    // and two rays meet only coaxially.
    CHECK_NEAR(cone_cone_intersection(0.0f, 0.5f, 0.0f), 1.0, 1.0e-9);
    CHECK_NEAR(cone_cone_intersection(0.0f, 0.5f, 0.5f), 1.0, 1.0e-9);
    CHECK_NEAR(cone_cone_intersection(0.0f, 0.5f, 0.6f), 0.0, 1.0e-9);
    CHECK_NEAR(cone_cone_intersection(0.0f, 0.0f, 0.0f), 1.0, 1.0e-9);
    CHECK_NEAR(cone_cone_intersection(0.0f, 0.0f, 0.1f), 0.0, 1.0e-9);

    // Angles are magnitudes: a negative width or separation reads as zero.
    CHECK_NEAR(cone_cone_intersection(-1.0f, 0.5f, 0.0f), 1.0, 1.0e-9);
    CHECK_NEAR(cone_cone_intersection(0.5f, 0.5f, -2.0f), 1.0, 1.0e-9);
}

TEST_CASE(rebound_cone_cone_sweep_and_oracle) {
    const f32 widths[] = {0.05f, 0.2f, 0.5f, 1.0f, 1.7f, 3.0f};
    for (f32 a : widths) {
        for (f32 b : widths) {
            f32 previous = 2.0f;
            for (i32 i = 0; i <= 60; ++i) {
                const f32 separation = static_cast<f32>(i) / 60.0f * (a + b) * 1.25f;
                const f32 got = cone_cone_intersection(a, b, separation);
                CHECK(std::isfinite(got));
                CHECK(got >= 0.0f);
                CHECK(got <= 1.0f);
                // Non-increasing as the axes pull apart, and symmetric in the
                // two widths.
                CHECK(got <= previous + 1.0e-7f);
                previous = got;
                CHECK_NEAR(got, cone_cone_intersection(b, a, separation), 1.0e-7);
                CHECK_NEAR(got, oracle_cone(a, b, separation), 2.0e-6);
            }
            // Past the sum the cones are gone.
            CHECK_NEAR(cone_cone_intersection(a, b, a + b), 0.0, 1.0e-7);
        }
    }
}

TEST_CASE(rebound_specular_occlusion_anchors) {
    const Vec3 normal{0.0f, 0.0f, 1.0f};
    const Vec3 view{0.0f, 0.0f, 1.0f}; // reflection is +Z itself

    // Reflection aligned with the bent direction: the whole reflection cone
    // sits inside the unoccluded one.
    CHECK_NEAR(specular_occlusion(normal, 0.5f, 1.0f, view, Vec3{0.0f, 0.0f, 1.0f}), 1.0, 1.0e-6);
    CHECK_NEAR(specular_occlusion(normal, 0.5f, 0.5f, view, Vec3{0.0f, 0.0f, 0.5f}), 1.0, 1.0e-6);
    CHECK_NEAR(specular_occlusion(normal, 1.0f, 0.25f, view, Vec3{0.0f, 0.0f, 0.25f}), 1.0, 1.0e-6);

    // Bent sideways at half occlusion: both cones are pi/2 wide and their axes
    // are pi/2 apart, the midpoint of the crossing -- one half.
    CHECK_NEAR(specular_occlusion(normal, 0.5f, 0.5f, view, Vec3{0.5f, 0.0f, 0.0f}), 0.5, 1.0e-6);

    // Bent opposite the reflection: the cones, pi/2 and pi/2, are pi apart --
    // exactly disjoint.
    CHECK_NEAR(specular_occlusion(normal, 0.5f, 0.5f, view, Vec3{0.0f, 0.0f, -0.5f}), 0.0, 1.0e-6);

    // The direction matters at fixed everything else: aligned, sideways and
    // opposite give three different answers at the same roughness and ao.
    const f32 aligned = specular_occlusion(normal, 0.5f, 0.5f, view, Vec3{0.0f, 0.0f, 0.5f});
    const f32 sideways = specular_occlusion(normal, 0.5f, 0.5f, view, Vec3{0.5f, 0.0f, 0.0f});
    const f32 opposite = specular_occlusion(normal, 0.5f, 0.5f, view, Vec3{0.0f, 0.0f, -0.5f});
    CHECK(aligned > sideways);
    CHECK(sideways > opposite);

    // Roughness under the floor reads as the floor.
    CHECK_NEAR(specular_occlusion(normal, 0.0f, 1.0f, view, Vec3{0.0f, 0.0f, 1.0f}),
               specular_occlusion(normal, 0.1f, 1.0f, view, Vec3{0.0f, 0.0f, 1.0f}), 1.0e-9);
    CHECK_NEAR(specular_occlusion(normal, -1.0f, 0.5f, view, Vec3{0.5f, 0.0f, 0.0f}),
               specular_occlusion(normal, 0.1f, 0.5f, view, Vec3{0.5f, 0.0f, 0.0f}), 1.0e-9);

    // The deep-occlusion fade: aligned reflection, but the answer is scaled by
    // clamp((ao*pi - 0.1) / 0.2). At ao = 0.05 that is (0.05*pi - 0.1)/0.2.
    CHECK_NEAR(specular_occlusion(normal, 0.5f, 0.05f, view, Vec3{0.0f, 0.0f, 0.05f}), 0.285398163,
               1.0e-6);
    // At ao = 0 the fade is shut regardless of direction.
    CHECK_NEAR(specular_occlusion(normal, 0.5f, 0.0f, view, Vec3{0.0f, 0.0f, 1.0f}), 0.0, 1.0e-9);
    CHECK_NEAR(specular_occlusion(normal, 0.5f, 0.0f, view, Vec3{0.0f, 0.0f, 0.0f}), 0.0, 1.0e-9);
    // Past the fade's top the aligned answer is whole again.
    CHECK_NEAR(specular_occlusion(normal, 0.5f, 0.2f, view, Vec3{0.0f, 0.0f, 0.2f}), 1.0, 1.0e-6);

    // A tilted view, by hand: view 60 degrees from the normal reflects to a
    // vector 60 degrees from +Z on the other side. Bent along +Z at half
    // occlusion with roughness 0.5, both cones are pi/2 wide and the axes are
    // pi/3 apart, so the overlap is the smoothstep at x = 2/3: 20/27.
    const Vec3 tilted{static_cast<f32>(std::sin(kPiD / 3.0)), 0.0f,
                      static_cast<f32>(std::cos(kPiD / 3.0))};
    CHECK_NEAR(specular_occlusion(normal, 0.5f, 0.5f, tilted, Vec3{0.0f, 0.0f, 0.5f}), 20.0 / 27.0,
               1.0e-6);
    // Bent along the reflection itself (scaled by ao), the answer is whole.
    const Vec3 reflection_aligned{-0.5f * tilted.x, 0.0f, 0.5f * tilted.z};
    CHECK_NEAR(specular_occlusion(normal, 0.5f, 0.5f, tilted, reflection_aligned), 1.0, 1.0e-6);
}

TEST_CASE(rebound_specular_occlusion_geometry) {
    const Vec3 normal{0.0f, 0.0f, 1.0f};
    const Vec3 view{0.6f, 0.0f, 0.8f};
    const Vec3 bent{0.3f, 0.1f, 0.4f}; // length ~0.51, the ao it is paired with below
    const f32 base = specular_occlusion(normal, 0.4f, 0.51f, view, bent);
    CHECK(in_unit_range(base));

    // Rotating the normal, the view and the bent vector together cannot change
    // the answer.
    for (f64 angle : {0.3, 1.1, -2.0, 3.0}) {
        const f32 rotated =
            specular_occlusion(rotate_y(normal, angle), 0.4f, 0.51f, rotate_y(view, angle),
                               rotate_y(bent, angle));
        CHECK_NEAR(rotated, base, 1.0e-5);
    }

    // Non-unit normal and view are normalized, not trusted.
    const f32 scaled =
        specular_occlusion(normal * 3.0f, 0.4f, 0.51f, view * 0.25f, bent);
    CHECK_NEAR(scaled, base, 1.0e-5);

    // Widening the reflection cone is not monotone in general -- a narrow cone
    // whose axis sits inside the unoccluded cone already answers whole, and
    // widening it until it pokes out loses ground before it engulfs. The
    // sideways geometry pins the behaviour instead: there both the half-width
    // (at ao = 0.5) and the separation are pi/2, so once the reflection cone is
    // the wider of the two the crossing fraction is a0 / (2 * a1) exactly.
    const struct {
        f32 roughness;
        f32 expected;
    } widening[] = {{0.5f, 0.5f}, {0.75f, 0.84375f}, {1.0f, 1.0f}};
    for (const auto& c : widening) {
        CHECK_NEAR(specular_occlusion(Vec3{0.0f, 0.0f, 1.0f}, c.roughness, 0.5f,
                                      Vec3{0.0f, 0.0f, 1.0f}, Vec3{0.5f, 0.0f, 0.0f}),
                   c.expected, 1.0e-6);
    }
    f32 previous = -1.0f;

    // Rising occlusion at fixed bent direction widens the unoccluded cone and
    // lifts the fade, so the answer does not fall.
    const Vec3 direction = normalize(bent);
    previous = -1.0f;
    for (f32 ao : {0.1f, 0.3f, 0.5f, 0.7f, 0.9f, 1.0f}) {
        const f32 got = specular_occlusion(normal, 0.4f, ao, view, direction * ao);
        CHECK(in_unit_range(got));
        CHECK(got >= previous - 1.0e-7f);
        previous = got;
    }
}

TEST_CASE(rebound_degenerate_inputs_stay_finite_and_bounded) {
    const f32 nan = std::numeric_limits<f32>::quiet_NaN();
    const f32 inf = std::numeric_limits<f32>::infinity();
    const Vec3 normal{0.0f, 0.0f, 1.0f};
    const Vec3 view{0.0f, 0.0f, 1.0f};

    // Degenerate tangents: a zero normal or view reads as +Z, so the aligned
    // configuration survives them.
    CHECK_NEAR(specular_occlusion(Vec3{}, 0.5f, 1.0f, Vec3{}, Vec3{0.0f, 0.0f, 1.0f}), 1.0, 1.0e-6);
    // A zero bent vector reads as perpendicular to the reflection (cosine 0).
    // At full occlusion the reflection cone is nested in the unoccluded one at
    // that angle, so the answer is whole.
    CHECK_NEAR(specular_occlusion(normal, 0.5f, 1.0f, view, Vec3{}), 1.0, 1.0e-6);

    // Non-finite inputs anywhere stay finite and inside [0, 1]; a non-finite
    // occlusion reads as zero and shuts the fade.
    CHECK_NEAR(specular_occlusion(Vec3{nan, 0.0f, 1.0f}, nan, nan, Vec3{inf, 0.0f, 0.0f},
                                  Vec3{nan, nan, nan}),
               0.0, 1.0e-9);
    const f32 cases[][2] = {{nan, 0.5f}, {0.5f, inf}, {inf, inf}, {-1.0f, 2.0f}, {1.0e30f, 0.5f}};
    for (const auto& c : cases) {
        const f32 got = specular_occlusion(normal, c[0], c[1], view, Vec3{0.0f, 0.0f, 0.5f});
        CHECK(in_unit_range(got));
    }
    CHECK(in_unit_range(specular_occlusion(normal, 0.5f, 0.5f, view, Vec3{1.0e38f, 0.0f, 0.0f})));
    CHECK(in_unit_range(cone_cone_intersection(nan, inf, nan)));
    CHECK(in_unit_range(cone_cone_intersection(1.0e38f, 1.0e38f, 1.0e38f)));

    const Vec3 far = distant_illumination_rescale(Vec3{1.0e38f, -1.0e38f, nan}, 0.5f);
    CHECK(std::isfinite(far.x));
    CHECK(std::isfinite(far.y));
    CHECK(std::isfinite(far.z));
}
