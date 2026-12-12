#include "whale/tap/Tap.h"
#include "whale/span/Span.h"
#include "test_framework.h"

#include <cmath>
#include <limits>

namespace {

using namespace whale;
using namespace whale::tap;

constexpr f32 kPi = 3.14159265358979323846f;

// The three fitted scalings, written out independently of the implementation so
// the tests assert the spec rather than the code.
f64 expected_scaling(f64 albedo, Scaling scaling) {
    switch (scaling) {
    case Scaling::DiffuseSurface:
        return 1.9 - albedo + 3.5 * std::pow(albedo - 0.8, 2.0);
    case Scaling::SearchLight:
        return 3.5 + 100.0 * std::pow(albedo - 0.33, 4.0);
    case Scaling::Perpendicular:
    default:
        return 1.85 - albedo + 7.0 * std::pow(std::fabs(albedo - 0.8), 3.0);
    }
}

// The dipole at a fixed point, evaluated from its closed form rather than from
// the module's own arithmetic.
f64 expected_falloff(f64 radius_mm, f64 albedo, f64 scaling, f64 mean_free_path_mm) {
    const f64 d = 1.0 / scaling;
    const f64 r = radius_mm / mean_free_path_mm;
    const f64 exponent = -r / d;
    return albedo * (std::exp(exponent) + std::exp(exponent / 3.0)) / (d * mean_free_path_mm) *
           (1.0 / (8.0 * kPi));
}

Profile skin_profile() {
    Profile profile;
    profile.surface_albedo = Vec3{0.8f, 0.5f, 0.3f};
    profile.diffuse_mean_free_path_mm = Vec3{2.0f, 2.0f, 2.0f};
    profile.scatter_radius_mm = 10.0f;
    return profile;
}

f32 channel_sum(const TapTable& table, u32 channel) {
    f32 total = 0.0f;
    for (const Tap& tap : table.taps) {
        total += channel == 0 ? tap.weight.x : (channel == 1 ? tap.weight.y : tap.weight.z);
    }
    return total;
}

f32 channel_weight(const Tap& tap, u32 channel) {
    return channel == 0 ? tap.weight.x : (channel == 1 ? tap.weight.y : tap.weight.z);
}

} // namespace

TEST_CASE(tap_scaling_factors_match_the_fitted_curves) {
    // How much further light travels than the mean free path says is an empirical
    // fit, and the three fits disagree by tens of percent. The choice is part of
    // the profile, so each curve is pinned at several albedos.
    for (const Scaling scaling : {Scaling::Perpendicular, Scaling::DiffuseSurface,
                                 Scaling::SearchLight}) {
        for (const f64 albedo : {0.0, 0.33, 0.5, 0.8, 1.0}) {
            const f32 value = scaling_factor(static_cast<f32>(albedo), scaling);
            CHECK_NEAR(value, static_cast<f32>(expected_scaling(albedo, scaling)), 1.0e-5);
            CHECK(value > 0.0f);
        }
    }
    // The three are genuinely three answers, not one curve renamed.
    CHECK(scaling_factor(0.5f, Scaling::SearchLight) !=
          scaling_factor(0.5f, Scaling::Perpendicular));
    CHECK(scaling_factor(0.5f, Scaling::DiffuseSurface) !=
          scaling_factor(0.5f, Scaling::Perpendicular));
    // The spectral fit is a quartic centred on the albedo it was fitted against,
    // so that albedo is its minimum and it *rises* away from it on both sides --
    // it does not fall away.
    CHECK(scaling_factor(0.33f, Scaling::SearchLight) <
          scaling_factor(0.5f, Scaling::SearchLight));
    CHECK(scaling_factor(0.0f, Scaling::SearchLight) >
          scaling_factor(0.33f, Scaling::SearchLight));
    CHECK(scaling_factor(0.5f, Scaling::SearchLight) <
          scaling_factor(0.9f, Scaling::SearchLight));
    CHECK(scaling_factor(0.9f, Scaling::SearchLight) <
          scaling_factor(0.99f, Scaling::SearchLight));
}

TEST_CASE(tap_falloff_is_a_sharp_centre_with_a_tail) {
    // The response is what makes a lit ear red at its rim: nearly all the light
    // comes back near where it entered, and a long tail carries the rest.
    const f32 albedo = 0.6f;
    const f32 path = 2.0f;
    const f32 scaling = scaling_factor(albedo, Scaling::SearchLight);
    // The closed form at the origin is a product of the fit and the path, so it
    // is checkable without the module's arithmetic.
    CHECK_NEAR(falloff(0.0f, albedo, scaling, path),
               static_cast<f32>(expected_falloff(0.0, albedo, scaling, path)), 1.0e-7);
    // Monotone down, and effectively gone long before a centimetre.
    f32 previous = falloff(0.0f, albedo, scaling, path);
    for (f32 radius = 0.25f; radius <= 8.0f; radius += 0.25f) {
        const f32 value = falloff(radius, albedo, scaling, path);
        CHECK(value < previous);
        CHECK(value >= 0.0f);
        previous = value;
    }
    CHECK(falloff(50.0f, albedo, scaling, path) < 1.0e-6f);
    // A channel that absorbs everything returns nothing at any radius, rather
    // than dividing by zero.
    CHECK_NEAR(falloff(0.0f, albedo, scaling, 0.0f), 0.0f, 1e-9f);
    CHECK_NEAR(falloff(3.0f, albedo, scaling, 0.0f), 0.0f, 1e-9f);
    // Each channel has its own path, which is why one radius gives three
    // different answers rather than one answer three times.
    const Vec3 together = falloff(1.0f, Vec3{0.6f, 0.6f, 0.6f},
                                 Vec3{scaling, scaling, scaling},
                                 Vec3{1.0f, 2.0f, 4.0f});
    CHECK(together.x != together.y);
    CHECK(together.y != together.z);
    // Neither a pinhole nor a fog: a *short* path loses the radius to the
    // exponential, and a *long* one spreads the same energy thin over more area,
    // so the falloff at a fixed radius peaks at a finite path in between. This is
    // the reason a skin profile has a diffusion length at all.
    CHECK(falloff(1.0f, albedo, scaling, 2.0f) > falloff(1.0f, albedo, scaling, 1.0f));
    CHECK(falloff(1.0f, albedo, scaling, 2.0f) > falloff(1.0f, albedo, scaling, 4.0f));
    // Non-finite inputs stay finite. A texture fetch is no guarantee that what
    // came back is a number, and a non-finite albedo would poison every tap of
    // a table built from it.
    CHECK(std::isfinite(falloff(std::numeric_limits<f32>::quiet_NaN(), albedo, scaling, path)));
    CHECK(std::isfinite(falloff(1.0f, std::numeric_limits<f32>::quiet_NaN(), scaling, path)));
    CHECK(std::isfinite(falloff(1.0f, albedo, std::numeric_limits<f32>::quiet_NaN(), path)));
}

TEST_CASE(tap_response_is_the_survivors_of_a_thickness) {
    // What survives a thickness is not the falloff at that thickness: it is
    // everything from that radius outwards, which starts at the full albedo and
    // falls away.
    const f32 albedo = 0.6f;
    const f32 path = 2.0f;
    const f32 scaling = scaling_factor(albedo, Scaling::Perpendicular);
    CHECK_NEAR(response(0.0f, albedo, scaling, path), albedo, 1.0e-6f);
    f32 previous = albedo;
    for (f32 radius = 0.5f; radius <= 8.0f; radius += 0.5f) {
        const f32 value = response(radius, albedo, scaling, path);
        CHECK(value < previous);
        CHECK(value >= 0.0f);
        previous = value;
    }
    // A slab thick enough carries nothing back.
    CHECK(response(1.0e6f, albedo, scaling, path) < 1.0e-6f);
    // An opaque channel transmits nothing at any thickness.
    CHECK_NEAR(response(0.5f, albedo, scaling, 0.0f), 0.0f, 1e-9f);
    // A longer path keeps more of the light alive at a given thickness.
    CHECK(response(4.0f, albedo, scaling, 8.0f) > response(4.0f, albedo, scaling, 2.0f));
}

TEST_CASE(tap_radius_draw_inverts_the_cumulative_sum) {
    // The whole point of drawing rather than scaling a uniform: the distance the
    // draw returns must be the distance whose accumulated energy is exactly the
    // uniform that was handed in. This is the strongest property the module has,
    // and it is checked against the profile's own cumulative sum rather than
    // against any constant.
    const f32 path = 3.0f;
    for (const f32 uniform : {0.001f, 0.05f, 0.25f, 0.5f, 0.75f, 0.95f, 0.9999f, 0.99999f}) {
        const f32 radius = radius_from_uniform(path, uniform);
        const f32 accumulated = span::diffusion_cdf(path, radius);
        CHECK_NEAR(accumulated, uniform, 1.0e-4f);
        CHECK(radius >= 0.0f);
        CHECK(std::isfinite(radius));
    }
    // The draw is monotone: a larger uniform must not come back closer.
    f32 previous = -1.0f;
    for (f32 uniform = 0.0f; uniform <= 1.0f; uniform += 0.02f) {
        const f32 radius = radius_from_uniform(path, uniform);
        CHECK(radius >= previous - 1.0e-6f);
        previous = radius;
    }
    // The ends: nothing at zero, and the clamp keeps the far end finite instead
    // of running off to infinity.
    CHECK_NEAR(radius_from_uniform(path, 0.0f), 0.0f, 1e-6f);
    const f32 far = radius_from_uniform(path, 1.0f);
    CHECK(std::isfinite(far));
    // A path six times longer draws proportionally further.
    CHECK_NEAR(radius_from_uniform(6.0f, 0.5f), 2.0f * radius_from_uniform(3.0f, 0.5f), 1.0e-4f);
    // The profile-level draw applies the albedo scaling for the caller.
    const Profile profile = skin_profile();
    const f32 scaled = profile.diffuse_mean_free_path_mm.x /
                       scaling_factor(profile.surface_albedo.x, Scaling::SearchLight);
    CHECK_NEAR(radius_from_uniform(profile, 0u, Scaling::SearchLight, 0.5f),
               radius_from_uniform(scaled, 0.5f), 1.0e-4f);
    // A zero path draws nothing, and a non-finite uniform stays finite.
    CHECK_NEAR(radius_from_uniform(0.0f, 0.5f), 0.0f, 1e-6f);
    CHECK(std::isfinite(radius_from_uniform(
        path, std::numeric_limits<f32>::quiet_NaN())));
}

TEST_CASE(tap_table_is_square_spaced_and_half_normalized) {
    // The table has to be organised so the tap budget goes where the energy is.
    const Profile profile = skin_profile();
    const TapTable table = build_tap_table(profile, 9, Scaling::SearchLight);
    CHECK(table.taps.size() == 9u);
    // The origin tap is exactly at the origin: a filter symmetric about the
    // wrong point is a filter that is not symmetric.
    CHECK_NEAR(table.taps[0].offset_mm, 0.0f, 1.0e-9f);
    // Spacing grows outwards, because the taps sit at the square of the distance.
    f32 previous = -1.0f;
    for (const Tap& tap : table.taps) {
        CHECK(tap.offset_mm > previous);
        previous = tap.offset_mm;
    }
    // The gaps widen: each step is further than the last.
    for (u32 i = 2; i + 1 < table.taps.size(); ++i) {
        const f32 step_a = table.taps[i].offset_mm - table.taps[i - 1].offset_mm;
        const f32 step_b = table.taps[i - 1].offset_mm - table.taps[i - 2].offset_mm;
        CHECK(step_a > step_b);
    }
    // Weights are positive and the centre carries most of the energy.
    for (const Tap& tap : table.taps) {
        CHECK(tap.weight.x >= 0.0f);
        CHECK(tap.weight.y >= 0.0f);
        CHECK(tap.weight.z >= 0.0f);
        CHECK(std::isfinite(tap.weight.x));
    }
    CHECK(table.taps[0].weight.x > table.taps[table.taps.size() - 1].weight.x);
    // The stored half plus the mirrored half is a normalised filter, exactly:
    // twice the stored sum, less the centre that both sides carry, is one. This
    // is the invariant that tells a consumer how to scale what it accumulated.
    for (u32 channel = 0; channel < 3u; ++channel) {
        const f32 sum = channel_sum(table, channel);
        const f32 centre = channel_weight(table.taps[0], channel);
        CHECK_NEAR(2.0f * sum - centre, 1.0f, 1.0e-5f);
    }
}

TEST_CASE(tap_table_approaches_half_normalization_as_it_refines) {
    // The stored half is one half plus the centre's own half share, so it only
    // approaches one half as the taps crowd in. The reference's own pass divides
    // by what it accumulated precisely because it cannot assume unity, and this
    // is why.
    const Profile profile = skin_profile();
    f32 previous = 2.0f;
    for (const u32 taps : {3u, 5u, 9u, 16u, 32u}) {
        const TapTable table = build_tap_table(profile, taps, Scaling::SearchLight);
        const f32 sum = channel_sum(table, 0);
        // Always more than one half, never the whole thing, and shrinking.
        CHECK(sum > 0.5f);
        CHECK(sum <= 1.0f);
        CHECK(sum < previous);
        previous = sum;
    }
    // The far end of the table sits at twice the span, because the stored
    // position is the step rather than the integration distance.
    const TapTable wide = build_tap_table(profile, 9, Scaling::SearchLight);
    CHECK_NEAR(wide.taps[wide.taps.size() - 1].offset_mm, 2.0f * table_span(9u), 1.0e-5f);
    // A wider working set spans wider, which is what buys the far end its
    // density.
    CHECK(table_span(32u) > table_span(5u));
    CHECK_NEAR(table_span(5u), 2.0f, 1e-6f);
    CHECK_NEAR(table_span(32u), 3.0f, 1e-6f);
}

TEST_CASE(tap_table_concentrates_energy_where_the_profile_puts_it) {
    // A skin whose diffusion length is short against the physical span its taps
    // cover returns essentially all of its light through the first two taps; one
    // whose length is long pushes it into the tail. The table follows the profile
    // rather than the authoring radius.
    Profile near = skin_profile();
    near.diffuse_mean_free_path_mm = Vec3{0.2f, 0.2f, 0.2f};
    const TapTable near_table = build_tap_table(near, 9, Scaling::SearchLight);
    CHECK(near_table.taps[0].weight.x > 0.9f);
    CHECK(near_table.taps[1].weight.x < 0.05f);
    // Two taps out is already a hundred mean free paths away, so it is dead
    // rather than merely small.
    CHECK(near_table.taps[2].weight.x < 1.0e-6f);

    Profile far = skin_profile();
    far.diffuse_mean_free_path_mm = Vec3{40.0f, 40.0f, 40.0f};
    const TapTable far_table = build_tap_table(far, 9, Scaling::SearchLight);
    // With the energy in the tail, the centre tap is a small share of it and the
    // outer taps start to matter.
    CHECK(far_table.taps[0].weight.x < near_table.taps[0].weight.x);
    CHECK(far_table.taps[1].weight.x > near_table.taps[1].weight.x);

    // The physical span is what the taps see, not the authoring radius alone: a
    // profile spread over a tenth of the distance is concentrated on its centre
    // taps, and one spread over forty mean free paths is not.
    Profile tight = skin_profile();
    tight.diffuse_mean_free_path_mm = Vec3{2.0f, 2.0f, 2.0f};
    tight.scatter_radius_mm = 1.0f;
    const TapTable tight_table = build_tap_table(tight, 9, Scaling::SearchLight);
    CHECK(tight_table.taps[0].weight.x < near_table.taps[0].weight.x);
    CHECK(tight_table.taps[tight_table.taps.size() - 1].weight.x > 1.0e-6f);
    // The offsets are scaled by the radius, not by the profile, so they do not
    // move; only the weights do.
    CHECK_NEAR(tight_table.taps[3].offset_mm, near_table.taps[3].offset_mm, 1.0e-6f);
}

TEST_CASE(tap_table_is_deterministic_and_degenerate_safe) {
    // The same profile and tap count always lays out the same table, because a
    // table that jittered would shimmer.
    const Profile profile = skin_profile();
    const TapTable first = build_tap_table(profile, 9, Scaling::SearchLight);
    for (u32 i = 0; i < 4u; ++i) {
        const TapTable again = build_tap_table(profile, 9, Scaling::SearchLight);
        CHECK(again.taps.size() == first.taps.size());
        for (u32 t = 0; t < again.taps.size(); ++t) {
            CHECK_NEAR(again.taps[t].offset_mm, first.taps[t].offset_mm, 0.0f);
            CHECK_NEAR(again.taps[t].weight.x, first.taps[t].weight.x, 0.0f);
        }
    }
    // A request past the working-set cap is clamped, not laid out and not a
    // crash.
    const TapTable clamped = build_tap_table(profile, 64, Scaling::SearchLight);
    CHECK(clamped.taps.size() == kMaxTableTaps / 2u);
    const u32 expected_taps = kMaxTableTaps / 2u;
    CHECK(clamped.taps.size() == expected_taps);
    // A tiny request still produces a table: a centre tap with nothing on either
    // side carries no energy, which is the honest answer rather than a
    // division by zero.
    const TapTable single = build_tap_table(profile, 1, Scaling::SearchLight);
    CHECK(single.taps.size() == 1u);
    CHECK_NEAR(single.taps[0].offset_mm, 0.0f, 1.0e-9f);
    CHECK_NEAR(single.taps[0].weight.x, 0.0f, 1.0e-9f);
    // A profile with no energy anywhere yields a zero table rather than NaNs.
    Profile dead = skin_profile();
    dead.diffuse_mean_free_path_mm = Vec3{0.0f, 0.0f, 0.0f};
    const TapTable dead_table = build_tap_table(dead, 9, Scaling::SearchLight);
    CHECK(dead_table.taps.size() == 9u);
    for (const Tap& tap : dead_table.taps) {
        CHECK(tap.weight.x == 0.0f);
        CHECK(std::isfinite(tap.weight.y));
    }
    // Non-finite inputs stay finite everywhere.
    Profile broken = skin_profile();
    broken.surface_albedo = Vec3{std::numeric_limits<f32>::quiet_NaN(), 0.5f, 0.5f};
    const TapTable broken_table = build_tap_table(broken, 9, Scaling::SearchLight);
    CHECK(broken_table.taps.size() == 9u);
    for (const Tap& tap : broken_table.taps) {
        CHECK(std::isfinite(tap.weight.x));
        CHECK(std::isfinite(tap.offset_mm));
    }
    Profile negative = skin_profile();
    negative.scatter_radius_mm = -5.0f;
    const TapTable negative_table = build_tap_table(negative, 9, Scaling::SearchLight);
    for (const Tap& tap : negative_table.taps) {
        CHECK(std::isfinite(tap.weight.x));
    }
}

TEST_CASE(tap_binned_table_integrates_from_the_origin) {
    // The bins are contiguous, so the weights telescope: every tap's inner edge is
    // the previous tap's outer edge, and the total is the sum at the outer edge
    // normalised by the peak. That makes the table's energy a number that can be
    // checked against the profile without trusting the layout -- and it makes the
    // centre tap, which integrates from the origin rather than from an edge below
    // it, the one place a dropped special case would silently zero the brightest
    // sample in the filter.
    const Profile profile = skin_profile();
    for (const u32 taps : {2u, 5u, 9u, 16u, 32u}) {
        const TapTable table = build_binned_table(profile, taps, Scaling::SearchLight);
        CHECK(table.taps.size() == taps);
        // The centre tap carries energy -- it is the brightest thing in the table.
        CHECK(table.taps[0].weight.x > 0.0f);
        CHECK(table.taps[0].weight.x <= 1.0f);
        // And the whole weighs out to one, so the filter returns what it is given.
        f32 sum_x = 0.0f, sum_y = 0.0f, sum_z = 0.0f;
        for (const Tap& tap : table.taps) {
            sum_x += tap.weight.x;
            sum_y += tap.weight.y;
            sum_z += tap.weight.z;
        }
        // The peak is evaluated at the outer radius while the bins telescope to the
        // squared edge, so the total sits a fraction of a percent above one rather
        // than exactly on it. That excess is the layout's, not a defect.
        CHECK_NEAR(sum_x, 1.0f, 2.0e-3f);
        CHECK_NEAR(sum_y, 1.0f, 2.0e-3f);
        CHECK_NEAR(sum_z, 1.0f, 2.0e-3f);
        // Every weight is a real probability.
        for (const Tap& tap : table.taps) {
            CHECK(tap.weight.x >= 0.0f);
            CHECK(tap.weight.x <= 1.0f);
            CHECK(std::isfinite(tap.weight.x));
        }
    }
}

TEST_CASE(tap_binned_offsets_square_with_the_bin_and_scale_with_the_radius) {
    // A tap's position is its bin's inner radius in the squared coordinate,
    // doubled, so the spacing widens outwards and the whole table scales with the
    // authoring radius. A radius below one millimetre is floored, because a radius
    // of zero would put every bin edge on the origin and leave one bin.
    const Profile profile = skin_profile();
    const TapTable table = build_binned_table(profile, 9, Scaling::SearchLight);
    CHECK_NEAR(table.taps[0].offset_mm, 0.0f, 1.0e-9f);
    f32 previous_gap = 0.0f;
    for (u32 i = 2; i < table.taps.size(); ++i) {
        const f32 gap = table.taps[i].offset_mm - table.taps[i - 1].offset_mm;
        CHECK(gap > previous_gap);
        previous_gap = gap;
    }
    // The squared coordinate means the gap grows quadratically, so the last gap is
    // far more than twice the first.
    CHECK(table.taps[8].offset_mm - table.taps[7].offset_mm >
          2.0f * (table.taps[1].offset_mm - table.taps[0].offset_mm));
    // Twice the authoring radius moves the whole table out by exactly twice.
    Profile wide = profile;
    wide.scatter_radius_mm = 20.0f;
    const TapTable wide_table = build_binned_table(wide, 9, Scaling::SearchLight);
    for (u32 i = 0; i < table.taps.size(); ++i) {
        CHECK_NEAR(wide_table.taps[i].offset_mm, 2.0f * table.taps[i].offset_mm, 1.0e-4f);
    }
    // ...and the weights follow it, because the radius scales the distance the
    // profile is evaluated at rather than just the labels on the bins. The same
    // fixed bins now cover twice the ground, so they catch more of the profile's
    // mass up front: the first two taps gain and the tail taps lose.
    CHECK(wide_table.taps[0].weight.x > table.taps[0].weight.x);
    CHECK(wide_table.taps[2].weight.x < table.taps[2].weight.x);
    CHECK(wide_table.taps[3].weight.x < table.taps[3].weight.x);
    // A radius below one millimetre is floored rather than collapsing the table.
    Profile tiny = profile;
    tiny.scatter_radius_mm = 0.05f;
    const TapTable tiny_table = build_binned_table(tiny, 9, Scaling::SearchLight);
    CHECK_NEAR(tiny_table.taps[8].offset_mm, 4.0f, 1.0e-4f);
    CHECK_NEAR(tiny_table.taps[1].offset_mm, 0.0625f, 1.0e-4f);
}

TEST_CASE(tap_binned_table_concentrates_with_the_profile) {
    // A profile too short to reach the outer bins leaves the far taps empty and
    // puts its energy on the first two, which is the honest answer rather than a
    // table of zeros. A profile with no length at all puts everything on the
    // centre tap -- the origin -- and nothing anywhere else.
    Profile near = skin_profile();
    near.diffuse_mean_free_path_mm = Vec3{0.2f, 0.2f, 0.2f};
    const TapTable near_table = build_binned_table(near, 9, Scaling::SearchLight);
    CHECK(near_table.taps[0].weight.x + near_table.taps[1].weight.x > 0.99f);
    CHECK(near_table.taps[8].weight.x < 1.0e-4f);

    Profile far = skin_profile();
    far.diffuse_mean_free_path_mm = Vec3{40.0f, 40.0f, 40.0f};
    const TapTable far_table = build_binned_table(far, 9, Scaling::SearchLight);
    // With the energy out in the tail, the centre tap is a small share of it and
    // taps that were empty for the near profile start to matter.
    CHECK(far_table.taps[0].weight.x < near_table.taps[0].weight.x);
    CHECK(far_table.taps[4].weight.x > near_table.taps[4].weight.x);

    Profile dead = skin_profile();
    dead.diffuse_mean_free_path_mm = Vec3{0.0f, 0.0f, 0.0f};
    const TapTable dead_table = build_binned_table(dead, 9, Scaling::SearchLight);
    CHECK(dead_table.taps.size() == 9u);
    CHECK_NEAR(dead_table.taps[0].weight.x, 1.0f, 1.0e-6f);
    for (u32 i = 1; i < dead_table.taps.size(); ++i) {
        CHECK_NEAR(dead_table.taps[i].weight.x, 0.0f, 1.0e-6f);
    }
}

TEST_CASE(tap_binned_table_is_deterministic_and_degenerate_safe) {
    // A layout that jittered would shimmer, so the same profile and tap count
    // always produce the same table.
    const Profile profile = skin_profile();
    const TapTable first = build_binned_table(profile, 9, Scaling::SearchLight);
    for (u32 i = 0; i < 4u; ++i) {
        const TapTable again = build_binned_table(profile, 9, Scaling::SearchLight);
        CHECK(again.taps.size() == first.taps.size());
        for (u32 t = 0; t < again.taps.size(); ++t) {
            CHECK_NEAR(again.taps[t].offset_mm, first.taps[t].offset_mm, 0.0f);
            CHECK_NEAR(again.taps[t].weight.x, first.taps[t].weight.x, 0.0f);
        }
    }
    // A request below two taps has no bin to integrate and no span to divide by,
    // so it is empty rather than one meaningless entry. A request past the
    // working-set cap is clamped.
    CHECK(build_binned_table(profile, 1, Scaling::SearchLight).taps.empty());
    CHECK(build_binned_table(profile, 0, Scaling::SearchLight).taps.empty());
    CHECK(build_binned_table(profile, 64, Scaling::SearchLight).taps.size() == kMaxTableTaps / 2u);
    // Non-finite inputs stay finite everywhere, including the normalising peak.
    Profile broken = skin_profile();
    broken.surface_albedo = Vec3{std::numeric_limits<f32>::quiet_NaN(), 0.5f, 0.5f};
    const TapTable broken_table = build_binned_table(broken, 9, Scaling::SearchLight);
    CHECK(broken_table.taps.size() == 9u);
    for (const Tap& tap : broken_table.taps) {
        CHECK(std::isfinite(tap.weight.x));
        CHECK(std::isfinite(tap.weight.z));
        CHECK(std::isfinite(tap.offset_mm));
    }
    Profile negative = skin_profile();
    negative.scatter_radius_mm = -5.0f;
    const TapTable negative_table = build_binned_table(negative, 9, Scaling::SearchLight);
    for (const Tap& tap : negative_table.taps) {
        CHECK(std::isfinite(tap.weight.x));
    }
    // A very wide working set still lays out, because the span widens with it.
    const TapTable wide_set = build_binned_table(profile, 32, Scaling::SearchLight);
    CHECK(wide_set.taps.size() == 32u);
    CHECK_NEAR(wide_set.taps[31].offset_mm, 60.0f, 1.0e-3f);
}