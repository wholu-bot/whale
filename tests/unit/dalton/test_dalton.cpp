#include "whale/dalton/Dalton.h"
#include "test_framework.h"

#include <cmath>
#include <limits>
#include <vector>

namespace {

using namespace whale;
using namespace whale::dalton;

f32 err_norm(const Vec3& simulated, const Vec3& original) {
    const Vec3 d = simulated - original;
    return std::sqrt(d.x * d.x + d.y * d.y + d.z * d.z);
}

f32 det3(const Matrix3& m) {
    return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
           m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
           m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
}

constexpr DeficiencyKind kAnomalies[] = {DeficiencyKind::Deuteranomaly, DeficiencyKind::Protanomaly,
                                         DeficiencyKind::Tritanomaly};
constexpr DeficiencyKind kAllKinds[] = {DeficiencyKind::Normal, DeficiencyKind::Deuteranomaly,
                                        DeficiencyKind::Protanomaly, DeficiencyKind::Tritanomaly};

} // namespace

TEST_CASE(dalton_severity_zero_is_exact_identity) {
    const Vec3 colors[] = {{0.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f}, {0.18f, 0.18f, 0.18f}, {4.0f, 2.0f, 1.0f},
                           {-0.5f, 0.25f, 3.0f}};
    for (DeficiencyKind kind : kAllKinds) {
        for (const Vec3 c : colors) {
            const Vec3 simulated = simulate_color(c, kind, 0.0f);
            CHECK(simulated.x == c.x);
            CHECK(simulated.y == c.y);
            CHECK(simulated.z == c.z);
            // Evaluating with correction at severity 0 changes nothing: the
            // simulation error is zero, so the correction is zero.
            Params params;
            params.kind = kind;
            params.severity = 0.0f;
            params.correct = true;
            const Vec3 evaluated = evaluate_color(c, params);
            CHECK(evaluated.x == c.x);
            CHECK(evaluated.y == c.y);
            CHECK(evaluated.z == c.z);
        }
        // Typical vision is the identity at every severity.
        CHECK(simulate_color(Vec3{0.3f, 0.6f, 0.9f}, DeficiencyKind::Normal, 1.0f).x == 0.3f);
        CHECK(is_identity(Params{DeficiencyKind::Normal, 1.0f, false, false, false}));
        CHECK(is_identity(Params{kind, 0.0f, true, false, false}));
    }
    CHECK(!is_identity(Params{DeficiencyKind::Protanomaly, 0.5f, false, false, false}));
}

TEST_CASE(dalton_neutrals_are_preserved_at_every_level) {
    // Every row of every simulation matrix sums to one, so white and grey
    // come through untouched — and a transposed reading of the tables would
    // break this by up to ~0.7, far outside the tolerance.
    for (DeficiencyKind kind : kAnomalies) {
        for (u32 level = 0; level < kSeverityLevelCount; ++level) {
            const f32 severity = static_cast<f32>(level) / 10.0f;
            const Vec3 white = simulate_color(Vec3{1.0f, 1.0f, 1.0f}, kind, severity);
            CHECK_NEAR(white.x, 1.0, 4.0e-6);
            CHECK_NEAR(white.y, 1.0, 4.0e-6);
            CHECK_NEAR(white.z, 1.0, 4.0e-6);
            const Vec3 grey = simulate_color(Vec3{0.18f, 0.18f, 0.18f}, kind, severity);
            CHECK_NEAR(grey.x, 0.18, 4.0e-6);
            CHECK_NEAR(grey.y, 0.18, 4.0e-6);
            CHECK_NEAR(grey.z, 0.18, 4.0e-6);
            // Correcting a neutral is a no-op: its simulation error is zero
            // (up to rounding), so nothing is added.
            const Vec3 corrected = daltonize_color(Vec3{0.4f, 0.4f, 0.4f}, kind, severity);
            CHECK_NEAR(corrected.x, 0.4, 1.0e-5);
            CHECK_NEAR(corrected.y, 0.4, 1.0e-5);
            CHECK_NEAR(corrected.z, 0.4, 1.0e-5);
        }
    }
    // HDR neutrals are preserved too: nothing clamps.
    const Vec3 hdr = simulate_color(Vec3{4.0f, 4.0f, 4.0f}, DeficiencyKind::Protanomaly, 1.0f);
    CHECK_NEAR(hdr.x, 4.0, 1.0e-5);
    CHECK_NEAR(hdr.y, 4.0, 1.0e-5);
    CHECK_NEAR(hdr.z, 4.0, 1.0e-5);
}

TEST_CASE(dalton_simulation_is_linear) {
    const Vec3 a{0.8f, 0.1f, 0.05f};
    const Vec3 b{-0.2f, 0.9f, 1.7f};
    for (DeficiencyKind kind : kAnomalies) {
        for (f32 severity : {0.3f, 1.0f}) {
            const Vec3 both = simulate_color(a + b, kind, severity);
            const Vec3 separate = simulate_color(a, kind, severity) + simulate_color(b, kind, severity);
            CHECK_NEAR(both.x, separate.x, 1.0e-5);
            CHECK_NEAR(both.y, separate.y, 1.0e-5);
            CHECK_NEAR(both.z, separate.z, 1.0e-5);
        }
    }
}

TEST_CASE(dalton_error_grows_with_severity) {
    const Vec3 red{1.0f, 0.0f, 0.0f};
    const Vec3 green{0.0f, 1.0f, 0.0f};
    const Vec3 blue{0.0f, 0.0f, 1.0f};
    const Vec3 yellow{1.0f, 1.0f, 0.0f};
    const Vec3 cyan{0.0f, 1.0f, 1.0f};
    const Vec3 magenta{1.0f, 0.0f, 1.0f};
    const Vec3 orange{1.0f, 0.5f, 0.0f};
    const Vec3 palette[] = {red, green, blue, yellow, cyan, magenta, orange};
    // Protanomaly and deuteranomaly: the simulation error grows monotonically
    // with severity for every colour. (Tritanomaly is only claimed for five
    // of the seven — its red row is not monotonic in the source model, and
    // asserting growth for red/cyan there would assert a falsehood.)
    for (DeficiencyKind kind : {DeficiencyKind::Protanomaly, DeficiencyKind::Deuteranomaly}) {
        for (const Vec3 c : palette) {
            f32 previous = 0.0f;
            for (u32 level = 0; level < kSeverityLevelCount; ++level) {
                const f32 severity = static_cast<f32>(level) / 10.0f;
                const f32 error = err_norm(simulate_color(c, kind, severity), c);
                CHECK(error + 1.0e-6f >= previous);
                previous = error;
            }
            CHECK(previous > 0.05f); // every palette colour is genuinely affected
        }
    }
    // Tritanomaly: green, blue, yellow, magenta and orange grow monotonically.
    const Vec3 tritan_palette[] = {green, blue, yellow, magenta, orange};
    for (const Vec3 c : tritan_palette) {
        f32 previous = 0.0f;
        for (u32 level = 0; level < kSeverityLevelCount; ++level) {
            const f32 severity = static_cast<f32>(level) / 10.0f;
            const f32 error = err_norm(simulate_color(c, DeficiencyKind::Tritanomaly, severity), c);
            CHECK(error + 1.0e-6f >= previous);
            previous = error;
        }
    }
    // The documented exception: tritan red dips in the middle severities, so
    // only the endpoints are claimed — full severity still hurts more than
    // the first step.
    const f32 tritan_red_first = err_norm(simulate_color(red, DeficiencyKind::Tritanomaly, 0.1f), red);
    const f32 tritan_red_full = err_norm(simulate_color(red, DeficiencyKind::Tritanomaly, 1.0f), red);
    CHECK(tritan_red_full > tritan_red_first);
}

TEST_CASE(dalton_algebraic_anchors_level_ten) {
    // Hand-derived from the tabulated matrices (each value computed from the
    // printed decimal coefficients, independently of this implementation).
    struct Anchor {
        DeficiencyKind kind;
        Vec3 color;
        Vec3 simulated;
        Vec3 corrected;
    };
    const Anchor anchors[] = {
        {DeficiencyKind::Deuteranomaly, {1.0f, 0.0f, 0.0f}, {0.367322f, 0.280085f, -0.011820f},
         {1.322249f, 0.644498f, 0.322249f}},
        {DeficiencyKind::Protanomaly, {1.0f, 0.2f, 0.1f}, {0.342316f, 0.281681f, 0.091695f},
         {1.255467f, 0.492154f, 0.392154f}},
        {DeficiencyKind::Tritanomaly, {0.1f, 0.2f, 1.0f}, {-0.068576f, 0.325923f, 0.442647f},
         {0.400003f, 0.500003f, 1.321330f}},
    };
    for (const Anchor& a : anchors) {
        const Vec3 simulated = simulate_color(a.color, a.kind, 1.0f);
        CHECK_NEAR(simulated.x, a.simulated.x, 1.0e-5);
        CHECK_NEAR(simulated.y, a.simulated.y, 1.0e-5);
        CHECK_NEAR(simulated.z, a.simulated.z, 1.0e-5);
        const Vec3 corrected = daltonize_color(a.color, a.kind, 1.0f);
        CHECK_NEAR(corrected.x, a.corrected.x, 1.0e-5);
        CHECK_NEAR(corrected.y, a.corrected.y, 1.0e-5);
        CHECK_NEAR(corrected.z, a.corrected.z, 1.0e-5);
    }
    // The shared correction matrix on the deutan anchor: error routed through
    // the single matrix (0, .7, .7 / 0, 1, 0 / 0, 0, 1).
    const Vec3 single = daltonize_color(Vec3{1.0f, 0.0f, 0.0f}, DeficiencyKind::Deuteranomaly, 1.0f, true);
    CHECK_NEAR(single.x, 0.812214, 1.0e-5);
    CHECK_NEAR(single.y, -0.280085, 1.0e-5);
    CHECK_NEAR(single.z, 0.011820, 1.0e-5);
    // Unit colours at full severity are the matrix columns — these six
    // triples between them would all be wrong under a transposed reading.
    const Vec3 protan_r = simulate_color(Vec3{1.0f, 0.0f, 0.0f}, DeficiencyKind::Protanomaly, 1.0f);
    CHECK_NEAR(protan_r.x, 0.152286, 1.0e-5);
    CHECK_NEAR(protan_r.y, 0.114503, 1.0e-5);
    CHECK_NEAR(protan_r.z, -0.003882, 1.0e-5);
    const Vec3 protan_g = simulate_color(Vec3{0.0f, 1.0f, 0.0f}, DeficiencyKind::Protanomaly, 1.0f);
    CHECK_NEAR(protan_g.x, 1.052583, 1.0e-5);
    CHECK_NEAR(protan_g.y, 0.786281, 1.0e-5);
    CHECK_NEAR(protan_g.z, -0.048116, 1.0e-5);
    const Vec3 protan_b = simulate_color(Vec3{0.0f, 0.0f, 1.0f}, DeficiencyKind::Protanomaly, 1.0f);
    CHECK_NEAR(protan_b.x, -0.204868, 1.0e-5);
    CHECK_NEAR(protan_b.y, 0.099216, 1.0e-5);
    CHECK_NEAR(protan_b.z, 1.051998, 1.0e-5);
    const Vec3 deutan_g = simulate_color(Vec3{0.0f, 1.0f, 0.0f}, DeficiencyKind::Deuteranomaly, 1.0f);
    CHECK_NEAR(deutan_g.x, 0.860646, 1.0e-5);
    CHECK_NEAR(deutan_g.y, 0.672501, 1.0e-5);
    CHECK_NEAR(deutan_g.z, 0.042940, 1.0e-5);
    const Vec3 deutan_b = simulate_color(Vec3{0.0f, 0.0f, 1.0f}, DeficiencyKind::Deuteranomaly, 1.0f);
    CHECK_NEAR(deutan_b.x, -0.227968, 1.0e-5);
    CHECK_NEAR(deutan_b.y, 0.047413, 1.0e-5);
    CHECK_NEAR(deutan_b.z, 0.968881, 1.0e-5);
    const Vec3 tritan_r = simulate_color(Vec3{1.0f, 0.0f, 0.0f}, DeficiencyKind::Tritanomaly, 1.0f);
    CHECK_NEAR(tritan_r.x, 1.255528, 1.0e-5);
    CHECK_NEAR(tritan_r.y, -0.078411, 1.0e-5);
    CHECK_NEAR(tritan_r.z, 0.004733, 1.0e-5);
    const Vec3 tritan_g = simulate_color(Vec3{0.0f, 1.0f, 0.0f}, DeficiencyKind::Tritanomaly, 1.0f);
    CHECK_NEAR(tritan_g.x, -0.076749, 1.0e-5);
    CHECK_NEAR(tritan_g.y, 0.930809, 1.0e-5);
    CHECK_NEAR(tritan_g.z, 0.691367, 1.0e-5);
    const Vec3 tritan_b = simulate_color(Vec3{0.0f, 0.0f, 1.0f}, DeficiencyKind::Tritanomaly, 1.0f);
    CHECK_NEAR(tritan_b.x, -0.178779, 1.0e-5);
    CHECK_NEAR(tritan_b.y, 0.147602, 1.0e-5);
    CHECK_NEAR(tritan_b.z, 0.303900, 1.0e-5);
}

TEST_CASE(dalton_correction_restores_separation_where_it_can) {
    // The measured grid effect at full severity, on the 125-colour lattice
    // {0, .25, .5, .75, 1}^3 with no clamping: red-blind and blue-blind
    // correction reduce the mean simulation error; green-blind correction
    // makes that particular metric worse and is therefore NOT asserted here.
    const f32 steps[] = {0.0f, 0.25f, 0.5f, 0.75f, 1.0f};
    auto mean_error = [&](DeficiencyKind kind, bool corrected) {
        f64 total = 0.0;
        u32 count = 0;
        for (f32 r : steps) {
            for (f32 g : steps) {
                for (f32 b : steps) {
                    const Vec3 c{r, g, b};
                    const Vec3 shown = corrected ? daltonize_color(c, kind, 1.0f) : c;
                    total += err_norm(simulate_color(shown, kind, 1.0f), c);
                    ++count;
                }
            }
        }
        return total / static_cast<f64>(count);
    };
    CHECK(mean_error(DeficiencyKind::Protanomaly, true) < mean_error(DeficiencyKind::Protanomaly, false));
    CHECK(mean_error(DeficiencyKind::Tritanomaly, true) < mean_error(DeficiencyKind::Tritanomaly, false));

    // The correction's actual purpose — pairs the simulation would merge
    // come out still separable through it. Measured on the source model:
    // deuteranomaly red/green separation grows ~2.4x; tritanomaly pairs grow
    // slightly; protanomaly red/green separation SHRINKS under this metric
    // (1.1242 -> 0.8285 in the reference probe), which is a property of the
    // correction matrix, not a porting bug — so it is not asserted.
    auto separation = [&](DeficiencyKind kind, const Vec3& a, const Vec3& b, bool corrected) {
        const Vec3 sa = simulate_color(corrected ? daltonize_color(a, kind, 1.0f) : a, kind, 1.0f);
        const Vec3 sb = simulate_color(corrected ? daltonize_color(b, kind, 1.0f) : b, kind, 1.0f);
        const Vec3 d = sa - sb;
        return std::sqrt(d.x * d.x + d.y * d.y + d.z * d.z);
    };
    const Vec3 red{1.0f, 0.0f, 0.0f};
    const Vec3 green{0.0f, 1.0f, 0.0f};
    const f32 deutan_before = separation(DeficiencyKind::Deuteranomaly, red, green, false);
    const f32 deutan_after = separation(DeficiencyKind::Deuteranomaly, red, green, true);
    CHECK(deutan_before > 0.5f);
    CHECK(deutan_after > 1.5f * deutan_before);
    const Vec3 deutan_pairs[][2] = {
        {{1.0f, 0.0f, 0.0f}, {0.5f, 0.5f, 0.0f}},
        {{0.0f, 1.0f, 0.0f}, {0.25f, 0.75f, 0.25f}},
        {{1.0f, 0.3f, 0.1f}, {0.2f, 0.9f, 0.2f}},
        {{0.8f, 0.15f, 0.15f}, {0.15f, 0.8f, 0.15f}},
    };
    for (const auto& pair : deutan_pairs) {
        CHECK(separation(DeficiencyKind::Deuteranomaly, pair[0], pair[1], true) >
              separation(DeficiencyKind::Deuteranomaly, pair[0], pair[1], false));
    }
    CHECK(separation(DeficiencyKind::Tritanomaly, red, green, true) >=
          separation(DeficiencyKind::Tritanomaly, red, green, false));
    CHECK(separation(DeficiencyKind::Tritanomaly, green, Vec3{0.25f, 0.75f, 0.25f}, true) >=
          separation(DeficiencyKind::Tritanomaly, green, Vec3{0.25f, 0.75f, 0.25f}, false));
}

TEST_CASE(dalton_severity_interpolation_and_edges) {
    // Halfway between levels 5 and 6 for deuteranomaly red: the average of
    // the two neighbouring matrix columns.
    const Vec3 mid = simulate_color(Vec3{1.0f, 0.0f, 0.0f}, DeficiencyKind::Deuteranomaly, 0.55f);
    CHECK_NEAR(mid.x, 0.523179, 1.0e-5);
    CHECK_NEAR(mid.y, 0.193445, 1.0e-5);
    CHECK_NEAR(mid.z, -0.010771, 1.0e-5);
    // Below the range clamps to typical vision; above it to the full anomaly.
    const Vec3 color{0.2f, 0.5f, 0.9f};
    const Vec3 below = simulate_color(color, DeficiencyKind::Protanomaly, -0.5f);
    CHECK(below.x == color.x && below.y == color.y && below.z == color.z);
    const Vec3 above = simulate_color(color, DeficiencyKind::Protanomaly, 1.5f);
    const Vec3 full = simulate_color(color, DeficiencyKind::Protanomaly, 1.0f);
    CHECK_NEAR(above.x, full.x, 1.0e-7);
    CHECK_NEAR(above.y, full.y, 1.0e-7);
    CHECK_NEAR(above.z, full.z, 1.0e-7);
    // A non-finite severity reads as typical vision.
    const f32 nan = std::numeric_limits<f32>::quiet_NaN();
    const Vec3 nan_severity = simulate_color(color, DeficiencyKind::Protanomaly, nan);
    CHECK(nan_severity.x == color.x && nan_severity.y == color.y && nan_severity.z == color.z);
    CHECK(is_identity(Params{DeficiencyKind::Protanomaly, nan, false, false, false}));
    // A non-finite colour channel reads as zero in that channel only.
    const Vec3 nan_color = simulate_color(Vec3{nan, 0.2f, 0.1f}, DeficiencyKind::Protanomaly, 1.0f);
    CHECK(std::isfinite(nan_color.x) && std::isfinite(nan_color.y) && std::isfinite(nan_color.z));
    const Vec3 zero_red = simulate_color(Vec3{0.0f, 0.2f, 0.1f}, DeficiencyKind::Protanomaly, 1.0f);
    CHECK_NEAR(nan_color.x, zero_red.x, 1.0e-9);
    CHECK_NEAR(nan_color.y, zero_red.y, 1.0e-9);
    CHECK_NEAR(nan_color.z, zero_red.z, 1.0e-9);
    // A kind outside the enumeration's named values is typical vision, not a
    // wild table read.
    const DeficiencyKind bogus = static_cast<DeficiencyKind>(99u);
    const Vec3 bogus_shown = simulate_color(color, bogus, 1.0f);
    CHECK(bogus_shown.x == color.x && bogus_shown.y == color.y && bogus_shown.z == color.z);
}

TEST_CASE(dalton_matrix_invariants) {
    // Level 0 is the identity for every kind, exactly.
    for (DeficiencyKind kind : kAllKinds) {
        const Matrix3 m = deficiency_matrix(kind, 0u);
        CHECK(m[0][0] == 1.0f && m[0][1] == 0.0f && m[0][2] == 0.0f);
        CHECK(m[1][0] == 0.0f && m[1][1] == 1.0f && m[1][2] == 0.0f);
        CHECK(m[2][0] == 0.0f && m[2][1] == 0.0f && m[2][2] == 1.0f);
    }
    // Row sums of one and coefficient range across all tabulated matrices —
    // the structural invariants that catch a transposed or mis-copied table.
    for (DeficiencyKind kind : kAnomalies) {
        for (u32 level = 1; level < kSeverityLevelCount; ++level) {
            const Matrix3 m = deficiency_matrix(kind, level);
            for (u32 row = 0; row < 3; ++row) {
                const f32 sum = m[row][0] + m[row][1] + m[row][2];
                CHECK_NEAR(sum, 1.0, 2.0e-6);
                for (u32 col = 0; col < 3; ++col) {
                    CHECK(m[row][col] >= -0.23f);
                    CHECK(m[row][col] <= 1.29f);
                }
            }
        }
    }
    // At full severity the red/green matrices are singular to probe accuracy
    // (two channels genuinely merge); the blue one is not.
    CHECK(std::fabs(det3(deficiency_matrix(DeficiencyKind::Protanomaly, 10u))) < 1.0e-4f);
    CHECK(std::fabs(det3(deficiency_matrix(DeficiencyKind::Deuteranomaly, 10u))) < 1.0e-4f);
    CHECK_NEAR(det3(deficiency_matrix(DeficiencyKind::Tritanomaly, 10u)), 0.235629, 1.0e-4);
    // Levels past the end clamp to the last tabulated matrix.
    const Matrix3 clamped = deficiency_matrix(DeficiencyKind::Protanomaly, 4000u);
    const Matrix3 last = deficiency_matrix(DeficiencyKind::Protanomaly, 10u);
    CHECK(clamped[0][0] == last[0][0] && clamped[2][2] == last[2][2]);
    // Typical vision has no correction matrix of its own.
    const Matrix3 none = daltonize_matrix(DeficiencyKind::Normal, false);
    CHECK(none[0][0] == 0.0f && none[1][1] == 0.0f && none[2][2] == 0.0f);
    // The shared matrix is available for every kind.
    const Matrix3 shared = daltonize_matrix(DeficiencyKind::Normal, true);
    CHECK_NEAR(shared[0][1], 0.7, 1.0e-7);
    CHECK_NEAR(shared[1][1], 1.0, 1.0e-7);
}

TEST_CASE(dalton_evaluate_pipeline_and_apply) {
    const Vec3 color{0.8f, 0.3f, 0.1f};
    Params simulate_only;
    simulate_only.kind = DeficiencyKind::Deuteranomaly;
    simulate_only.severity = 0.8f;
    const Vec3 simulated = evaluate_color(color, simulate_only);
    const Vec3 direct_sim = simulate_color(color, simulate_only.kind, simulate_only.severity);
    CHECK(simulated.x == direct_sim.x && simulated.y == direct_sim.y && simulated.z == direct_sim.z);

    Params correct;
    correct.kind = DeficiencyKind::Deuteranomaly;
    correct.severity = 0.8f;
    correct.correct = true;
    const Vec3 corrected = evaluate_color(color, correct);
    const Vec3 direct_corr = daltonize_color(color, correct.kind, correct.severity);
    CHECK(corrected.x == direct_corr.x && corrected.y == direct_corr.y && corrected.z == direct_corr.z);

    Params preview = correct;
    preview.preview_corrected_with_deficiency = true;
    const Vec3 previewed = evaluate_color(color, preview);
    const Vec3 expected_preview = simulate_color(direct_corr, correct.kind, correct.severity);
    CHECK(previewed.x == expected_preview.x && previewed.y == expected_preview.y &&
          previewed.z == expected_preview.z);

    // The single-matrix choice flows through evaluate as well.
    Params shared = correct;
    shared.single_matrix = true;
    const Vec3 shared_result = evaluate_color(color, shared);
    const Vec3 direct_shared = daltonize_color(color, shared.kind, shared.severity, true);
    CHECK(shared_result.x == direct_shared.x && shared_result.y == direct_shared.y &&
          shared_result.z == direct_shared.z);

    // Whole-image application matches per-pixel evaluation, and a constant
    // grey image is untouched by any parameters.
    std::vector<Vec3> image(6, Vec3{0.3f, 0.5f, 0.2f});
    apply_daltonize(image, 3, 2, correct);
    const Vec3 expected_pixel = evaluate_color(Vec3{0.3f, 0.5f, 0.2f}, correct);
    for (const Vec3& pixel : image) {
        CHECK(pixel.x == expected_pixel.x && pixel.y == expected_pixel.y && pixel.z == expected_pixel.z);
    }
    std::vector<Vec3> grey(4, Vec3{0.5f, 0.5f, 0.5f});
    const std::vector<Vec3> grey_before = grey;
    apply_daltonize(grey, 2, 2, correct);
    for (std::size_t i = 0; i < grey.size(); ++i) {
        CHECK_NEAR(grey[i].x, grey_before[i].x, 1.0e-5);
        CHECK_NEAR(grey[i].y, grey_before[i].y, 1.0e-5);
        CHECK_NEAR(grey[i].z, grey_before[i].z, 1.0e-5);
    }
    // A size mismatch leaves the buffer exactly as it was.
    std::vector<Vec3> untouched{Vec3{1.0f, 0.0f, 0.0f}, Vec3{0.0f, 1.0f, 0.0f}};
    apply_daltonize(untouched, 3, 3, correct);
    CHECK(untouched[0].x == 1.0f && untouched[1].y == 1.0f);
    apply_daltonize(untouched, -1, 2, correct);
    CHECK(untouched[0].x == 1.0f && untouched[1].y == 1.0f);
}
