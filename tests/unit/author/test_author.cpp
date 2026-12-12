#include "whale/author/Author.h"
#include "test_framework.h"

#include <cmath>
#include <limits>

namespace {

using namespace whale;
using namespace whale::author;

// The fits, written out independently of the implementation so the tests assert
// the authored curves rather than the code that evaluates them. The albedo one is
// a straight line to five digits; the path one is a quintic in the same falloff
// colour.
f64 expected_albedo(f64 x) { return 0.906 * x + 0.00004; }

f64 expected_path_cm(f64 x) {
    const f64 x2 = x * x;
    const f64 x4 = x2 * x2;
    return 10.39 * x4 * x - 15.18 * x4 + 8.332 * x2 * x - 2.039 * x2 + 0.7279 * x - 0.0014;
}

// The two fitted scalings, from their own definitions.
f64 expected_perpendicular(f64 albedo) {
    return 1.85 - albedo + 7.0 * std::pow(std::fabs(albedo - 0.8), 3.0);
}

f64 expected_searchlight(f64 albedo) {
    return 3.5 + 100.0 * std::pow(albedo - 0.33, 4.0);
}

} // namespace

TEST_CASE(author_fits_match_the_authored_curves) {
    // An artist dials one number and gets a material. Both fits are pinned
    // against their own definitions, across the whole range they claim to cover,
    // because a transcription error in a polynomial is invisible until the profile
    // it produces is wrong by a factor nobody can trace back.
    for (const f64 falloff : {0.0, 0.1, 0.25, 0.5, 0.75, 0.9, 1.0}) {
        const FalloffParameters p = parameters_from_falloff(static_cast<f32>(falloff));
        const f64 albedo = expected_albedo(falloff);
        const f64 path_mm = std::fmax(expected_path_cm(falloff), 0.0) * 10.0;
        CHECK_NEAR(p.surface_albedo.x, static_cast<f32>(albedo), 1.0e-5f);
        CHECK_NEAR(p.diffuse_mean_free_path_mm.x, static_cast<f32>(path_mm), 1.0e-4f);
        // A profile is three of everything, and the fit is one number, so all
        // three channels agree exactly.
        CHECK(p.surface_albedo.y == p.surface_albedo.x);
        CHECK(p.surface_albedo.z == p.surface_albedo.x);
        CHECK(p.diffuse_mean_free_path_mm.y == p.diffuse_mean_free_path_mm.x);
    }
    // The albedo fit is a line: twice the falloff is twice the offset, plus the
    // same constant. That is a property of the fit and not of any one sample. The
    // doubling stops at one, because a falloff past the end of the range clamps
    // rather than extrapolating the fit into nonsense.
    for (const f32 falloff : {0.1f, 0.3f, 0.5f}) {
        const f32 at_falloff = parameters_from_falloff(falloff).surface_albedo.x;
        const f32 at_double = parameters_from_falloff(2.0f * falloff).surface_albedo.x;
        CHECK_NEAR(at_double - 0.00004f, 0.906f * falloff * 2.0f, 1.0e-5f);
        CHECK_NEAR(at_falloff - 0.906f * falloff, 0.00004f, 1.0e-6f);
    }
    // Past the end of the range the curve stops, which is what clamping a
    // polynomial is for.
    CHECK_NEAR(parameters_from_falloff(1.6f).surface_albedo.x,
               parameters_from_falloff(1.0f).surface_albedo.x, 1.0e-9f);
    // A longer falloff is a longer path, monotonically, over the range where the
    // quintic is increasing.
    f32 previous = -1.0f;
    for (f32 falloff = 0.2f; falloff <= 1.0f; falloff += 0.05f) {
        const f32 path = parameters_from_falloff(falloff).diffuse_mean_free_path_mm.x;
        CHECK(path > previous);
        previous = path;
    }
    // The ends. A falloff of zero is the fit's own zero, not a jump: the albedo is
    // the line's intercept, and the path is the quintic's small negative excursion
    // clamped to a distance of nothing -- a surface that absorbs everything it is
    // given. A full falloff is the largest path the fit emits.
    const FalloffParameters dark = parameters_from_falloff(0.0f);
    CHECK_NEAR(dark.surface_albedo.x, 0.00004f, 1.0e-9f);
    CHECK_NEAR(dark.diffuse_mean_free_path_mm.x, 0.0f, 1e-9f);
    const FalloffParameters full = parameters_from_falloff(1.0f);
    CHECK(full.diffuse_mean_free_path_mm.x > parameters_from_falloff(0.9f).diffuse_mean_free_path_mm.x);
}

TEST_CASE(author_converts_between_paths_exactly) {
    // The two path measures are the same distance read two ways, so converting up
    // and back must give back what was started with -- for any albedo, and for any
    // magic number, because the magic number cancels. That exactness is the whole
    // reason this seam exists; everything else is a fit.
    for (const f32 albedo : {0.0f, 0.25f, 0.5f, 0.8f, 1.0f}) {
        for (const f32 magic : {0.1f, 0.6f, 2.5f}) {
            for (const f32 path : {0.25f, 1.0f, 7.5f, 40.0f}) {
                const f32 up = simulation_path(path, albedo, magic);
                const f32 back = diffuse_path(up, albedo, magic);
                CHECK_NEAR(back, path, 1.0e-4f * path + 1.0e-5f);
            }
        }
    }
    // The multiplier is the ratio of the two fitted scalings times the magic
    // number, evaluated here from their own definitions.
    for (const f32 albedo : {0.2f, 0.5f, 0.9f}) {
        const f32 expected = static_cast<f32>(
            author::kPathMagicNumber * expected_perpendicular(albedo) /
            expected_searchlight(albedo));
        CHECK_NEAR(path_multiplier(albedo), expected, 1.0e-5f);
    }
    // A longer diffusion length is a longer simulation path: multiply, never add.
    CHECK(simulation_path(4.0f, 0.5f) > simulation_path(2.0f, 0.5f));
    CHECK_NEAR(simulation_path(4.0f, 0.5f), 2.0f * simulation_path(2.0f, 0.5f), 1.0e-6f);
    // Doubling the magic number doubles the conversion, which is why it is a
    // parameter and not a constant buried in the formula.
    CHECK_NEAR(simulation_path(3.0f, 0.5f, 1.2f), 2.0f * simulation_path(3.0f, 0.5f, 0.6f), 1.0e-5f);
    // Per-channel forms agree with the scalar ones, channel by channel.
    const Vec3 albedos{0.2f, 0.5f, 0.9f};
    const Vec3 paths{2.0f, 3.0f, 4.0f};
    const Vec3 up = simulation_path(paths, albedos);
    CHECK_NEAR(up.x, simulation_path(paths.x, albedos.x), 1.0e-6f);
    CHECK_NEAR(up.y, simulation_path(paths.y, albedos.y), 1.0e-6f);
    CHECK_NEAR(up.z, simulation_path(paths.z, albedos.z), 1.0e-6f);
}

TEST_CASE(author_mask_retracts_the_profile) {
    // A surface mask retracts a profile, and the honest reading of "fifty percent
    // present" is a path fifty percent as long -- not a filter at half strength,
    // which would smear the same distance with less light.
    CHECK_NEAR(modulate_path(8.0f, 1.0f), 8.0f, 1e-6f);
    CHECK_NEAR(modulate_path(8.0f, 0.5f), 4.0f, 1e-6f);
    CHECK_NEAR(modulate_path(8.0f, 0.0f), 0.0f, 1e-9f);
    // An out-of-range opacity clamps rather than extending or inverting the path.
    CHECK_NEAR(modulate_path(8.0f, 4.0f), 8.0f, 1e-6f);
    CHECK_NEAR(modulate_path(8.0f, -2.0f), 0.0f, 1e-9f);
    // Retracting and then converting still round trips.
    const f32 retracted = modulate_path(6.0f, 0.5f);
    CHECK_NEAR(diffuse_path(simulation_path(retracted, 0.5f), 0.5f), retracted, 1.0e-5f);
}

TEST_CASE(author_is_deterministic_and_degenerate_safe) {
    // The same authored number always produces the same parameters, because a
    // profile that changed between two looks of the same asset is a bug nobody
    // can find.
    const FalloffParameters first = parameters_from_falloff(0.35f);
    for (u32 i = 0; i < 4u; ++i) {
        const FalloffParameters again = parameters_from_falloff(0.35f);
        CHECK_NEAR(again.surface_albedo.x, first.surface_albedo.x, 0.0f);
        CHECK_NEAR(again.diffuse_mean_free_path_mm.x, first.diffuse_mean_free_path_mm.x, 0.0f);
    }
    // Out-of-range and non-finite authored numbers stay finite and bounded: an
    // albedo is a fraction, and a falloff outside its range clamps rather than
    // extrapolating a polynomial into nonsense.
    const FalloffParameters clamped_high = parameters_from_falloff(4.0f);
    CHECK(clamped_high.surface_albedo.x <= 1.0f);
    CHECK(std::isfinite(clamped_high.diffuse_mean_free_path_mm.x));
    const FalloffParameters clamped_low = parameters_from_falloff(-3.0f);
    CHECK_NEAR(clamped_low.surface_albedo.x, 0.00004f, 1e-9f);
    CHECK_NEAR(clamped_low.diffuse_mean_free_path_mm.x, 0.0f, 1e-9f);
    const FalloffParameters nan = parameters_from_falloff(
        std::numeric_limits<f32>::quiet_NaN());
    CHECK(std::isfinite(nan.surface_albedo.x));
    CHECK(std::isfinite(nan.diffuse_mean_free_path_mm.x));
    // Non-finite albedos and paths stay finite through the conversion.
    CHECK(std::isfinite(path_multiplier(std::numeric_limits<f32>::quiet_NaN())));
    CHECK(std::isfinite(simulation_path(std::numeric_limits<f32>::quiet_NaN(), 0.5f)));
    CHECK(std::isfinite(diffuse_path(3.0f, std::numeric_limits<f32>::quiet_NaN())));
    CHECK(std::isfinite(simulation_path(-5.0f, 0.5f)));
    // A zero path converts to zero, not to a division artefact.
    CHECK_NEAR(diffuse_path(0.0f, 0.5f), 0.0f, 1e-9f);
    CHECK_NEAR(simulation_path(0.0f, 0.5f), 0.0f, 1e-9f);
    // A path that came back from a fit's negative excursion is clamped, and the
    // modules that consume a path already read zero as "absorbs everything".
    CHECK(parameters_from_falloff(0.02f).diffuse_mean_free_path_mm.x >= 0.0f);
}