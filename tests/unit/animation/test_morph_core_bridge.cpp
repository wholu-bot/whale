// Stopgap core bridge: the C++ transcriptions in MorphCoreBridge.cpp of the
// morph core evaluation functions owned by the Rust morph.rs. Oracles are
// hand-computed from the Rust bodies and their tests (morph.rs:1496-1612)
// plus the Morph.h contracts. apply_morphs_selected is deliberately not
// called here: it has no C++ body in MorphCoreBridge.cpp (see the note at
// the bottom of that file), because its buffer-guard semantics diverge
// between the C++ global opt-in documented in MorphBufferState.h and the
// Rust explicit Option<MorphBufferState> parameter.

#include "test_framework.h"
#include "whale/visage/Morph.h"

#include <cmath>
#include <limits>
#include <string>
#include <vector>

using namespace whale;
using namespace whale::anim;

namespace {

const f32 kNaN = std::numeric_limits<f32>::quiet_NaN();
const f32 kInf = std::numeric_limits<f32>::infinity();

MorphDelta delta_px(f32 px) {
    MorphDelta delta;
    delta.position = Vec3{px, 0.0f, 0.0f};
    return delta;
}

MorphTarget make_target(const std::string& name, u32 vertex_offset, std::vector<MorphDelta> deltas,
                        u8 lod_mask = 0xFF) {
    MorphTarget target;
    target.name = name;
    target.name_hash = hash_name(name);
    target.vertex_offset = vertex_offset;
    target.deltas = std::move(deltas);
    target.lod_mask = lod_mask;
    return target;
}

// The Rust oracle fixture (morph.rs two_target_set): vertex_count 4,
// "jaw_open" (LOD mask FF) at offset 0 with deltas 1 and 2 (the first also
// carries a +Y normal delta), "brow_up" (LOD mask 0x01) at offset 2 with
// delta 0.5.
MorphSet two_target_set() {
    MorphDelta jaw_first = delta_px(1.0f);
    jaw_first.normal = Vec3{0.0f, 1.0f, 0.0f};
    MorphSet set;
    set.vertex_count = 4;
    set.targets = {
        make_target("jaw_open", 0, {jaw_first, delta_px(2.0f)}, 0xFF),
        make_target("brow_up", 2, {delta_px(0.5f)}, 0x01),
    };
    return set;
}

MorphSet three_target_set() {
    MorphSet set;
    set.vertex_count = 3;
    set.targets = {
        make_target("t0", 0, {delta_px(1.0f)}),
        make_target("t1", 1, {delta_px(1.0f)}),
        make_target("t2", 2, {delta_px(1.0f)}),
    };
    return set;
}

bool weights_eq(std::span<const f32> actual, std::vector<f32> expected) {
    if (actual.size() != expected.size()) {
        return false;
    }
    for (usize index = 0; index < actual.size(); ++index) {
        if (std::fabs(static_cast<double>(actual[index] - expected[index])) > 1.0e-6) {
            return false;
        }
    }
    return true;
}

bool targets_eq(const MorphActiveSet& active, std::vector<u32> expected) {
    return active.targets == expected;
}

void fill_stats_sentinel(MorphApplyStats& stats) {
    stats.applied_targets = 77u;
    stats.skipped_targets = 77u;
    stats.vertices_touched = 77u;
    stats.non_finite_vertices = 77u;
    stats.vertices_renormalized = 77u;
    stats.buffer_access = 77u;
    stats.buffer_zero_fills = 77u;
    stats.buffer_gpu_clears = 77u;
}

bool stats_all_zero(const MorphApplyStats& stats) {
    return stats.applied_targets == 0u && stats.skipped_targets == 0u && stats.vertices_touched == 0u &&
           stats.non_finite_vertices == 0u && stats.vertices_renormalized == 0u &&
           stats.buffer_access == 0u && stats.buffer_zero_fills == 0u && stats.buffer_gpu_clears == 0u;
}

MorphCorrective corrective_single(u32 output, u32 driver_a, f32 threshold, f32 band, f32 scale) {
    MorphCorrective corrective;
    corrective.name = "fix";
    corrective.output_target = output;
    corrective.driver_a = driver_a;
    corrective.driver_b = driver_a;
    corrective.mode = MorphCorrectiveMode::Single;
    corrective.threshold_a = threshold;
    corrective.band_a = band;
    corrective.threshold_b = 0.5f;
    corrective.band_b = 0.2f;
    corrective.scale = scale;
    corrective.lod_mask = 0xFF;
    return corrective;
}

MorphVertex marked_vertex(f32 px) {
    MorphVertex vertex;
    vertex.position = Vec3{px, 0.0f, 0.0f};
    return vertex; // normal (0,1,0), tangent (1,0,0) by default
}

} // namespace

// ---------------------------------------------------------------------------
// MorphSet::find / active_count (morph.rs validate_and_find)
// ---------------------------------------------------------------------------

TEST_CASE(morph_core_find_and_active_count) {
    const MorphSet set = two_target_set();
    CHECK(set.find(std::string_view{"jaw_open"}) == 0);
    CHECK(set.find(hash_name("brow_up")) == 1);
    CHECK(set.find(std::string_view{"nope"}) == -1);
    CHECK(set.find(12345u) == -1);
    CHECK(set.active_count(0) == 2u);
    CHECK(set.active_count(1) == 1u); // brow_up is LOD-0 only in the fixture
    CHECK(set.active_count(8) == 0u);
}

// ---------------------------------------------------------------------------
// combine_morph_weights / clamp_morph_weights (morph.rs
// combine_and_clamp_weights pins the first two cases directly)
// ---------------------------------------------------------------------------

TEST_CASE(morph_core_combine_additive_rust_oracle) {
    std::vector<f32> out(3, 0.0f);
    combine_morph_weights(std::vector<f32>{0.5f, kNaN}, std::vector<f32>{0.4f, 0.3f, 9.0f},
                          MorphCombine::Additive, out, 0.0f, 1.0f);
    CHECK(weights_eq(out, {0.9f, 0.3f, 1.0f})); // NaN base reads 0; 9.0 clamps to 1
}

TEST_CASE(morph_core_combine_override_missing_layer_keeps_base) {
    std::vector<f32> out(3, 0.0f);
    combine_morph_weights(std::vector<f32>{0.5f, 0.5f}, std::vector<f32>{0.9f}, MorphCombine::Override, out,
                          0.0f, 1.0f);
    // Index 2: missing base reads 0 and missing layer keeps it, so 0.
    CHECK(weights_eq(out, {0.9f, 0.5f, 0.0f}));
}

TEST_CASE(morph_core_combine_missing_layer_and_custom_bounds) {
    std::vector<f32> out(2, 0.0f);
    combine_morph_weights(std::vector<f32>{2.0f, -1.0f}, std::vector<f32>{}, MorphCombine::Additive, out,
                          0.0f, 1.0f);
    CHECK(weights_eq(out, {1.0f, 0.0f}));

    combine_morph_weights(std::vector<f32>{}, std::vector<f32>{0.25f, 9.0f}, MorphCombine::Override, out,
                          -0.5f, 0.5f);
    CHECK(weights_eq(out, {0.25f, 0.5f}));
}

TEST_CASE(morph_core_combine_nonfinite_and_overflow_sanitize_to_zero) {
    std::vector<f32> out(2, 0.0f);
    combine_morph_weights(std::vector<f32>{kInf}, std::vector<f32>{-kInf}, MorphCombine::Additive, out, 0.0f,
                          1.0f);
    CHECK(weights_eq(out, {0.0f, 0.0f})); // both sanitize to 0 before adding

    // 3e38 + 3e38 overflows to +inf, and clamped() sanitizes non-finite
    // results to 0 before clamping (morph.rs clamped helper).
    combine_morph_weights(std::vector<f32>{3.0e38f}, std::vector<f32>{3.0e38f}, MorphCombine::Additive, out,
                          0.0f, 1.0f);
    CHECK(out[0] == 0.0f);
}

TEST_CASE(morph_core_combine_aliases_base) {
    std::vector<f32> weights{0.5f, kNaN, 0.2f};
    combine_morph_weights(weights, std::vector<f32>{0.4f, 0.3f}, MorphCombine::Additive, weights, 0.0f, 1.0f);
    CHECK(weights_eq(weights, {0.9f, 0.3f, 0.2f}));

    std::vector<f32> overridden{0.5f, 0.5f};
    combine_morph_weights(overridden, std::vector<f32>{0.9f}, MorphCombine::Override, overridden, 0.0f, 1.0f);
    CHECK(weights_eq(overridden, {0.9f, 0.5f}));
}

TEST_CASE(morph_core_clamp_weights_sanitizes_then_clamps) {
    std::vector<f32> weights{kNaN, kInf, -kInf, -2.0f, 0.25f, 7.0f};
    clamp_morph_weights(weights);
    CHECK(weights_eq(weights, {0.0f, 0.0f, 0.0f, 0.0f, 0.25f, 1.0f}));

    std::vector<f32> custom{-5.0f, 5.0f, kNaN};
    clamp_morph_weights(custom, -1.0f, 2.0f);
    CHECK(weights_eq(custom, {-1.0f, 2.0f, 0.0f})); // NaN -> 0, inside the custom range
}

TEST_CASE(morph_core_reset_weights_resizes_and_zeroes) {
    const MorphSet set = two_target_set();
    std::vector<f32> weights{9.0f, 9.0f, 9.0f};
    reset_morph_weights(set, weights);
    CHECK(weights_eq(weights, {0.0f, 0.0f}));

    const MorphSet empty{};
    reset_morph_weights(empty, weights);
    CHECK(weights.empty());
}

// ---------------------------------------------------------------------------
// apply_morph_weight_set / validate_morph_weight_set (morph.rs
// sparse_weight_sets_apply_in_order)
// ---------------------------------------------------------------------------

TEST_CASE(morph_core_weight_set_additive_duplicates_and_drop) {
    MorphWeightSet set;
    set.name = "layer";
    set.keys = {{0, 0.5f}, {0, 0.25f}, {9, 1.0f}};
    std::vector<f32> weights(2, 0.0f);
    MorphWeightSetStats stats{99u, 99u};
    apply_morph_weight_set(set, weights, MorphCombine::Additive, &stats, 0.0f, 1.0f);
    CHECK(stats.applied_keys == 2u); // stats overwritten from zero, not accumulated
    CHECK(stats.dropped_keys == 1u);
    CHECK(weights_eq(weights, {0.75f, 0.0f}));
}

TEST_CASE(morph_core_weight_set_override_last_write_wins) {
    MorphWeightSet set;
    set.name = "layer";
    set.keys = {{1, 0.3f}, {1, 0.8f}, {0, 7.0f}};
    std::vector<f32> weights(2, 0.0f);
    apply_morph_weight_set(set, weights, MorphCombine::Override, nullptr, 0.0f, 1.0f);
    CHECK(weights_eq(weights, {1.0f, 0.8f})); // 7.0 clamps to 1
}

TEST_CASE(morph_core_weight_set_additive_uses_clamped_base) {
    MorphWeightSet set;
    set.name = "layer";
    set.keys = {{0, 0.5f}};
    std::vector<f32> weights{5.0f}; // pre-existing out-of-range value
    // Additive reads clamped(destination)=1, adds 0.5, clamps back to 1.
    apply_morph_weight_set(set, weights, MorphCombine::Additive, nullptr, 0.0f, 1.0f);
    CHECK(weights_eq(weights, {1.0f}));

    std::vector<f32> nan_base{kNaN};
    apply_morph_weight_set(set, nan_base, MorphCombine::Additive, nullptr, 0.0f, 1.0f);
    // set still carries key weight 0.5: clamped(NaN)=0 + 0.5.
    CHECK(weights_eq(nan_base, {0.5f}));
}

TEST_CASE(morph_core_weight_set_nonfinite_keys_dropped) {
    MorphWeightSet set;
    set.name = "layer";
    set.keys = {{0, kNaN}, {0, kInf}, {1, 0.5f}};
    std::vector<f32> weights(2, 0.0f);
    MorphWeightSetStats stats{};
    apply_morph_weight_set(set, weights, MorphCombine::Override, &stats, 0.0f, 1.0f);
    CHECK(stats.applied_keys == 1u);
    CHECK(stats.dropped_keys == 2u);
    CHECK(weights_eq(weights, {0.0f, 0.5f}));
}

TEST_CASE(morph_core_validate_weight_set_errors) {
    MorphWeightSet set;
    set.name = "";
    set.keys = {{99, kNaN}};
    std::string error = "unset";
    CHECK(!validate_morph_weight_set(set, 2, &error));
    CHECK(error == "morph weight set has an empty name"); // name check runs first

    set.name = "layer";
    set.keys = {{9, 1.0f}};
    CHECK(!validate_morph_weight_set(set, 2, &error));
    CHECK(error == "morph weight set 'layer' names an out-of-range target");

    set.keys = {{0, 0.5f}, {0, kNaN}}; // duplicate is checked before finiteness
    CHECK(!validate_morph_weight_set(set, 2, &error));
    CHECK(error == "morph weight set 'layer' names a target twice");

    set.keys = {{1, kInf}};
    CHECK(!validate_morph_weight_set(set, 2, &error));
    CHECK(error == "morph weight set 'layer' contains a non-finite weight");

    set.keys = {{0, 0.5f}, {1, -0.25f}};
    error = "unset";
    CHECK(validate_morph_weight_set(set, 2, &error));
    CHECK(error == "unset"); // untouched on success, as in MorphBridge
    CHECK(validate_morph_weight_set(set, 2, nullptr));
}

// ---------------------------------------------------------------------------
// apply_morphs (morph.rs apply_morphs_moves_vertices_and_counts)
// ---------------------------------------------------------------------------

TEST_CASE(morph_core_apply_moves_vertices_and_counts) {
    const MorphSet set = two_target_set();
    std::vector<MorphVertex> vertices(4);
    MorphApplyStats stats{};
    CHECK(apply_morphs(set, std::vector<f32>{1.0f, 2.0f}, vertices, 0, &stats, false));
    CHECK(stats.applied_targets == 2u);
    CHECK(stats.skipped_targets == 0u);
    CHECK(stats.vertices_touched == 3u);
    CHECK(vertices[0].position.x == 1.0f);
    CHECK(vertices[1].position.x == 2.0f);
    CHECK(vertices[2].position.x == 1.0f); // 0 + 0.5 * 2
    CHECK(vertices[3].position.x == 0.0f); // no delta reaches vertex 3
}

TEST_CASE(morph_core_apply_lod_drops_inactive_target) {
    const MorphSet set = two_target_set();
    std::vector<MorphVertex> vertices(4);
    MorphApplyStats stats{};
    CHECK(apply_morphs(set, std::vector<f32>{1.0f, 2.0f}, vertices, 1, &stats, false));
    CHECK(stats.applied_targets == 1u);
    CHECK(stats.skipped_targets == 1u); // brow_up is LOD-0 only
    CHECK(vertices[2].position.x == 0.0f);
}

TEST_CASE(morph_core_apply_skips_missing_epsilon_and_nonfinite_weights) {
    const MorphSet set = two_target_set();

    std::vector<MorphVertex> at_epsilon(4);
    MorphApplyStats stats{};
    CHECK(apply_morphs(set, std::vector<f32>{kMorphEpsilon}, at_epsilon, 0, &stats, false));
    // |w| <= epsilon skips jaw_open; brow_up has no weight entry at all.
    CHECK(stats.applied_targets == 0u);
    CHECK(stats.skipped_targets == 2u);

    std::vector<MorphVertex> nan_first(4);
    CHECK(apply_morphs(set, std::vector<f32>{kNaN, 2.0f}, nan_first, 0, &stats, false));
    CHECK(stats.applied_targets == 1u);
    CHECK(stats.skipped_targets == 1u);
    CHECK(nan_first[0].position.x == 0.0f);
    CHECK(nan_first[2].position.x == 1.0f);

    std::vector<MorphVertex> negative(4);
    CHECK(apply_morphs(set, std::vector<f32>{-1.0f, 0.0f}, negative, 0, &stats, false));
    CHECK(negative[0].position.x == -1.0f); // negative weights apply by magnitude rule
}

TEST_CASE(morph_core_apply_early_outs_follow_rust_formula) {
    const MorphSet set = two_target_set();
    std::vector<MorphVertex> vertices(4);

    MorphApplyStats stats{};
    fill_stats_sentinel(stats);
    const MorphSet empty{};
    CHECK(apply_morphs(empty, std::vector<f32>{}, vertices, 0, &stats, false));
    CHECK(stats_all_zero(stats)); // overwritten from zero even on early-out

    fill_stats_sentinel(stats);
    CHECK(!apply_morphs(set, std::vector<f32>{1.0f, 1.0f}, vertices, kMorphLodCount, &stats, false));
    CHECK(stats_all_zero(stats));

    fill_stats_sentinel(stats);
    std::vector<MorphVertex> no_vertices;
    // Rust early-out result is targets.is_empty() || lod < kMorphLodCount, so
    // an empty span with valid LOD and non-empty targets still returns true.
    // Pinned here as transcribed; Morph.h does not document this case.
    CHECK(apply_morphs(set, std::vector<f32>{1.0f, 1.0f}, no_vertices, 0, &stats, false));
    CHECK(stats_all_zero(stats));

    std::vector<MorphVertex> more(4);
    CHECK(apply_morphs(empty, std::vector<f32>{}, more, kMorphLodCount, &stats,
                       false)); // empty || invalid -> true
}

TEST_CASE(morph_core_apply_renormalize_default_visits_whole_span) {
    const MorphSet set = two_target_set();
    std::vector<MorphVertex> vertices(4);
    vertices[2].normal = Vec3{0.0f, 5.0f, 0.0f}; // untouched by jaw_open at weight {1,0}
    MorphApplyStats stats{};
    CHECK(apply_morphs(set, std::vector<f32>{1.0f, 0.0f}, vertices, 0, &stats, true));
    CHECK(stats.vertices_renormalized == 4u);
    CHECK(vertices[0].normal.y == 1.0f); // (0,1,0) + delta (0,1,0) renormalized from (0,2,0)
    CHECK(vertices[2].normal.y == 1.0f); // whole-span pass still fixes untouched vertices

    std::vector<MorphVertex> unnormalized(4);
    CHECK(apply_morphs(set, std::vector<f32>{1.0f, 0.0f}, unnormalized, 0, &stats, false));
    CHECK(stats.vertices_renormalized == 0u);
    CHECK(unnormalized[0].normal.y == 2.0f); // left unnormalized when renormalize is off
}

TEST_CASE(morph_core_apply_renormalize_touched_only_and_fallback) {
    const MorphSet set = two_target_set();

    std::vector<MorphVertex> none_applied(4);
    for (MorphVertex& vertex : none_applied) {
        vertex.normal = Vec3{0.0f, 5.0f, 0.0f};
    }
    MorphApplyStats stats{};
    CHECK(apply_morphs(set, std::vector<f32>{0.0f, 0.0f}, none_applied, 0, &stats, true, true));
    CHECK(stats.vertices_renormalized == 0u); // touched set allocated but empty
    CHECK(none_applied[0].normal.y == 5.0f);

    std::vector<MorphVertex> vertices(4);
    vertices[3].normal = Vec3{0.0f, 5.0f, 0.0f};
    CHECK(apply_morphs(set, std::vector<f32>{1.0f, 0.0f}, vertices, 0, &stats, true, true));
    CHECK(stats.vertices_renormalized == 2u); // jaw_open touches vertices 0 and 1 only
    CHECK(vertices[3].normal.y == 5.0f);

    // A non-finite position anywhere forces the whole span (position repair
    // is a safety net, not a renormalization), exactly as in morph.rs.
    vertices[3].normal = Vec3{0.0f, 5.0f, 0.0f};
    vertices[3].position.x = kNaN;
    std::vector<MorphVertex> fresh(4);
    fresh[3] = vertices[3];
    CHECK(apply_morphs(set, std::vector<f32>{1.0f, 0.0f}, fresh, 0, &stats, true, true));
    CHECK(stats.vertices_renormalized == 4u);
    CHECK(fresh[3].position.x == 0.0f);
    CHECK(fresh[3].normal.y == 1.0f);
    CHECK(stats.non_finite_vertices == 1u); // the repair count, from renormalization
}

TEST_CASE(morph_core_apply_renormalize_degenerate_normal_and_tangent) {
    const MorphSet set = two_target_set();
    std::vector<MorphVertex> vertices(4);
    vertices[3].normal = Vec3{0.0f, 0.0f, 0.0f};
    vertices[3].tangent = Vec3{0.0f, 3.0f, 0.0f}; // parallel to the repaired normal
    MorphApplyStats stats{};
    CHECK(apply_morphs(set, std::vector<f32>{0.0f, 0.0f}, vertices, 0, &stats, true));
    CHECK(vertices[3].normal.y == 1.0f);  // zero normal falls back to +Y
    CHECK(vertices[3].tangent.x == 1.0f); // re-orthogonalized tangent vanishes -> +X
    CHECK(vertices[3].tangent.y == 0.0f);
}

TEST_CASE(morph_core_apply_nonfinite_delta_skipped_per_vertex) {
    MorphSet set = two_target_set();
    set.targets[0].deltas[1].position.x = kNaN;
    std::vector<MorphVertex> vertices(4);
    MorphApplyStats stats{};
    CHECK(apply_morphs(set, std::vector<f32>{1.0f, 0.0f}, vertices, 0, &stats, false));
    CHECK(vertices[0].position.x == 1.0f);
    CHECK(vertices[1].position.x == 0.0f); // delta skipped, vertex untouched
    CHECK(stats.vertices_touched == 1u);
    CHECK(stats.non_finite_vertices == 0u); // rejected deltas are not counted here
    CHECK(stats.applied_targets == 1u);     // one vertex applied, so the target counts
}

TEST_CASE(morph_core_apply_nonfinite_result_rejected_not_skipped) {
    MorphSet set;
    set.vertex_count = 1;
    set.targets = {make_target("big", 0, {delta_px(3.0e38f)})};
    std::vector<MorphVertex> vertices{marked_vertex(3.0e38f)};
    MorphApplyStats stats{};
    CHECK(apply_morphs(set, std::vector<f32>{1.0f}, vertices, 0, &stats, false));
    // 3e38 + 3e38 overflows to +inf: the write is rejected wholesale.
    CHECK(vertices[0].position.x == 3.0e38f);
    CHECK(stats.non_finite_vertices == 1u);
    CHECK(stats.vertices_touched == 0u);
    CHECK(stats.applied_targets == 0u);
    CHECK(stats.skipped_targets == 0u); // rejection is not a target skip in morph.rs
}

TEST_CASE(morph_core_apply_null_stats_and_overwrite) {
    const MorphSet set = two_target_set();
    std::vector<MorphVertex> vertices(4);
    CHECK(apply_morphs(set, std::vector<f32>{1.0f, 0.0f}, vertices, 0, nullptr, false));

    MorphApplyStats stats{};
    fill_stats_sentinel(stats);
    CHECK(apply_morphs(set, std::vector<f32>{1.0f, 0.0f}, vertices, 0, &stats, false));
    CHECK(stats.applied_targets == 1u);
    CHECK(stats.buffer_access == 0u); // fresh-output semantics, trailing fields zeroed
    CHECK(stats.buffer_zero_fills == 0u);
    CHECK(stats.buffer_gpu_clears == 0u);
}

// ---------------------------------------------------------------------------
// evaluate_morph_correctives (morph.rs correctives_read_snapshot_not_output
// pins Single with a hard step; Pair/Between follow the morph.rs body)
// ---------------------------------------------------------------------------

TEST_CASE(morph_core_corrective_single_hard_step_rust_oracle) {
    const MorphSet set = two_target_set();
    MorphCorrectiveSet correctives;
    correctives.name = "fixes";
    correctives.correctives = {corrective_single(1, 0, 0.5f, 0.0f, 0.5f)};
    std::vector<f32> out(2, 0.0f);
    MorphCorrectiveStats stats{9u, 9u, 9u, 9u};
    evaluate_morph_correctives(set, correctives, std::vector<f32>{1.0f, 0.0f}, out, 0, &stats, 1.0f);
    CHECK(stats.evaluated == 1u);
    CHECK(stats.activated == 1u);
    CHECK(stats.lod_skipped == 0u);
    CHECK(stats.clamped == 0u);
    CHECK(weights_eq(out, {1.0f, 0.5f}));
}

TEST_CASE(morph_core_corrective_reads_snapshot_not_output) {
    const MorphSet set = two_target_set();
    MorphCorrective raise_driver = corrective_single(0, 0, 0.5f, 0.0f, 1.0f);
    MorphCorrective needs_high = corrective_single(1, 0, 0.9f, 0.0f, 0.5f);
    needs_high.name = "needs_high";
    MorphCorrectiveSet correctives;
    correctives.name = "fixes";
    correctives.correctives = {raise_driver, needs_high};
    std::vector<f32> out(2, 0.0f);
    MorphCorrectiveStats stats{};
    evaluate_morph_correctives(set, correctives, std::vector<f32>{0.6f, 0.0f}, out, 0, &stats, 1.0f);
    // First corrective lifts out[0] to the 1.0 clamp, but the second still
    // reads the snapshot driver 0.6 < 0.9, so it stays inactive.
    CHECK(stats.evaluated == 2u);
    CHECK(stats.activated == 1u);
    CHECK(stats.clamped == 1u); // 0.6 + 1.0 clamped to 1.0
    CHECK(weights_eq(out, {1.0f, 0.0f}));
}

TEST_CASE(morph_core_corrective_single_smoothstep_band) {
    const MorphSet set = two_target_set();
    MorphCorrectiveSet correctives;
    correctives.name = "fixes";
    correctives.correctives = {corrective_single(1, 0, 0.5f, 0.4f, 1.0f)};

    std::vector<f32> mid(2, 0.0f);
    MorphCorrectiveStats stats{};
    evaluate_morph_correctives(set, correctives, std::vector<f32>{0.5f, 0.0f}, mid, 0, &stats, 1.0f);
    // lower = 0.3, t = (0.5-0.3)/0.4 = 0.5, smoothstep(0.5) = 0.5.
    CHECK(weights_eq(mid, {0.5f, 0.5f}));
    CHECK(stats.activated == 1u);

    std::vector<f32> below(2, 0.0f);
    evaluate_morph_correctives(set, correctives, std::vector<f32>{0.3f, 0.0f}, below, 0, &stats, 1.0f);
    CHECK(weights_eq(below, {0.3f, 0.0f})); // t = 0, delta 0 is not an activation
    CHECK(stats.activated == 0u);

    std::vector<f32> above(2, 0.0f);
    evaluate_morph_correctives(set, correctives, std::vector<f32>{0.7f, 0.0f}, above, 0, &stats, 1.0f);
    CHECK(weights_eq(above, {0.7f, 1.0f})); // t clamps to 1
    CHECK(stats.activated == 1u);
}

TEST_CASE(morph_core_corrective_pair_product) {
    const MorphSet set = three_target_set();
    MorphCorrective pair = corrective_single(2, 0, 0.5f, 0.0f, 0.4f);
    pair.mode = MorphCorrectiveMode::Pair;
    pair.driver_b = 1;
    pair.threshold_b = 0.5f;
    pair.band_b = 0.0f;
    MorphCorrectiveSet correctives;
    correctives.name = "fixes";
    correctives.correctives = {pair};

    std::vector<f32> both(3, 0.0f);
    MorphCorrectiveStats stats{};
    evaluate_morph_correctives(set, correctives, std::vector<f32>{1.0f, 1.0f, 0.0f}, both, 0, &stats, 1.0f);
    CHECK(weights_eq(both, {1.0f, 1.0f, 0.4f}));
    CHECK(stats.activated == 1u);

    std::vector<f32> missing_b(3, 0.0f);
    evaluate_morph_correctives(set, correctives, std::vector<f32>{1.0f, 0.0f, 0.0f}, missing_b, 0, &stats,
                               1.0f);
    CHECK(weights_eq(missing_b, {1.0f, 0.0f, 0.0f}));
    CHECK(stats.activated == 0u);
}

TEST_CASE(morph_core_corrective_between_bell_ignores_threshold) {
    const MorphSet set = two_target_set();
    MorphCorrective between = corrective_single(1, 0, 0.9f, 0.2f, 0.3f);
    between.mode = MorphCorrectiveMode::Between;
    MorphCorrectiveSet correctives;
    correctives.name = "fixes";
    correctives.correctives = {between};

    std::vector<f32> peak(2, 0.0f);
    MorphCorrectiveStats stats{};
    evaluate_morph_correctives(set, correctives, std::vector<f32>{0.5f, 0.0f}, peak, 0, &stats, 1.0f);
    // morph.rs Between replaces the activation with 4*t*(1-t) on the raw
    // driver clamped to [0,1]; threshold_a/band_a (0.9/0.2 above) do not
    // enter. Header text only says "peaking at weight 0.5" -- flagged in
    // the bridge report, pinned here as the Rust body behaves.
    CHECK(weights_eq(peak, {0.5f, 0.3f}));
    CHECK(stats.activated == 1u);

    std::vector<f32> quarter(2, 0.0f);
    evaluate_morph_correctives(set, correctives, std::vector<f32>{0.25f, 0.0f}, quarter, 0, &stats, 1.0f);
    CHECK_NEAR(quarter[1], 0.225f, 1.0e-6); // 4*0.25*0.75 * 0.3

    std::vector<f32> end(2, 0.0f);
    evaluate_morph_correctives(set, correctives, std::vector<f32>{1.0f, 0.0f}, end, 0, &stats, 1.0f);
    CHECK(weights_eq(end, {1.0f, 0.0f})); // bell is zero at both ends
    CHECK(stats.activated == 0u);
}

TEST_CASE(morph_core_corrective_lod_and_range_skips) {
    const MorphSet set = two_target_set();
    MorphCorrectiveStats stats{};

    // Output target brow_up is inactive at LOD 1.
    MorphCorrectiveSet lod_set;
    lod_set.name = "fixes";
    lod_set.correctives = {corrective_single(1, 0, 0.5f, 0.0f, 0.5f)};
    std::vector<f32> out(2, 0.0f);
    evaluate_morph_correctives(set, lod_set, std::vector<f32>{1.0f, 0.25f}, out, 1, &stats, 1.0f);
    CHECK(stats.evaluated == 1u);
    CHECK(stats.lod_skipped == 1u);
    CHECK(stats.activated == 0u);
    CHECK(weights_eq(out, {1.0f, 0.25f})); // sanitized copy still written

    // Corrective's own lod_mask excludes LOD 0.
    MorphCorrective masked = corrective_single(1, 0, 0.5f, 0.0f, 0.5f);
    masked.lod_mask = 0x02;
    MorphCorrectiveSet masked_set;
    masked_set.name = "fixes";
    masked_set.correctives = {masked};
    evaluate_morph_correctives(set, masked_set, std::vector<f32>{1.0f, 0.0f}, out, 0, &stats, 1.0f);
    CHECK(stats.lod_skipped == 1u);
    CHECK(stats.activated == 0u);

    // Output target beyond the out span (and the morph set) is lod-skipped.
    MorphCorrectiveSet far_set;
    far_set.name = "fixes";
    far_set.correctives = {corrective_single(9, 0, 0.5f, 0.0f, 0.5f)};
    evaluate_morph_correctives(set, far_set, std::vector<f32>{1.0f, 0.0f}, out, 0, &stats, 1.0f);
    CHECK(stats.lod_skipped == 1u);

    // An invalid LOD skips every corrective the same way.
    evaluate_morph_correctives(set, lod_set, std::vector<f32>{1.0f, 0.0f}, out, kMorphLodCount, &stats, 1.0f);
    CHECK(stats.lod_skipped == 1u);
    CHECK(stats.activated == 0u);
}

TEST_CASE(morph_core_corrective_aliasing_sanitized_copy_and_scale) {
    const MorphSet set = two_target_set();
    MorphCorrectiveSet no_correctives;
    no_correctives.name = "fixes";

    std::vector<f32> aliased{kNaN, 2.0f};
    std::span<const f32> base{aliased.data(), aliased.size()};
    std::span<f32> out_span{aliased.data(), aliased.size()};
    MorphCorrectiveStats stats{};
    evaluate_morph_correctives(set, no_correctives, base, out_span, 0, &stats, 1.0f);
    CHECK(weights_eq(aliased, {0.0f, 1.0f})); // sanitized snapshot clamped to [0, max]

    std::vector<f32> short_base{0.25f};
    std::vector<f32> long_out{9.0f, 9.0f, 9.0f};
    evaluate_morph_correctives(set, no_correctives, short_base, long_out, 0, &stats, 1.0f);
    CHECK(weights_eq(long_out, {0.25f, 0.0f, 0.0f})); // beyond count reads zero

    // Negative and non-finite scales clamp to zero and never activate.
    MorphCorrective negative = corrective_single(1, 0, 0.5f, 0.0f, -2.0f);
    MorphCorrectiveSet negative_set;
    negative_set.name = "fixes";
    negative_set.correctives = {negative};
    std::vector<f32> out(2, 0.0f);
    evaluate_morph_correctives(set, negative_set, std::vector<f32>{1.0f, 0.0f}, out, 0, &stats, 1.0f);
    CHECK(stats.activated == 0u);
    CHECK(weights_eq(out, {1.0f, 0.0f}));

    negative.scale = kNaN;
    negative_set.correctives = {negative};
    evaluate_morph_correctives(set, negative_set, std::vector<f32>{1.0f, 0.0f}, out, 0, &stats, 1.0f);
    CHECK(stats.activated == 0u);
}

TEST_CASE(morph_core_validate_corrective_set_errors) {
    const MorphSet set = two_target_set();
    MorphCorrectiveSet correctives;
    std::string error = "unset";

    correctives.name = "";
    correctives.correctives = {corrective_single(0, 0, 0.5f, 0.2f, 1.0f)};
    CHECK(!validate_morph_corrective_set(set, correctives, &error));
    CHECK(error == "corrective set has an empty name");

    correctives.name = "fixes";
    correctives.correctives = {corrective_single(0, 0, 0.5f, 0.2f, 1.0f)};
    correctives.correctives[0].name = "";
    CHECK(!validate_morph_corrective_set(set, correctives, &error));
    CHECK(error == "corrective has an empty name");

    MorphCorrective duplicate = corrective_single(9, 0, 0.5f, 0.2f, 1.0f); // also out of range
    correctives.correctives = {corrective_single(0, 0, 0.5f, 0.2f, 1.0f), duplicate};
    CHECK(!validate_morph_corrective_set(set, correctives, &error));
    CHECK(error == "duplicate corrective name 'fix'"); // duplicate checked before range

    correctives.correctives = {corrective_single(9, 0, 0.5f, 0.2f, 1.0f)};
    CHECK(!validate_morph_corrective_set(set, correctives, &error));
    CHECK(error == "corrective 'fix' names an out-of-range target");

    correctives.correctives = {corrective_single(0, 9, 0.5f, 0.2f, 1.0f)};
    CHECK(!validate_morph_corrective_set(set, correctives, &error));
    CHECK(error == "corrective 'fix' names an out-of-range target");

    // driver_b is range-checked only for Pair mode (morph.rs): the same
    // out-of-range driver_b passes for Single and Between.
    MorphCorrective between = corrective_single(1, 0, 0.5f, 0.2f, 1.0f);
    between.mode = MorphCorrectiveMode::Between;
    between.driver_b = 99;
    correctives.correctives = {between};
    error = "unset";
    CHECK(validate_morph_corrective_set(set, correctives, &error));
    CHECK(error == "unset");

    MorphCorrective pair = between;
    pair.mode = MorphCorrectiveMode::Pair;
    correctives.correctives = {pair};
    CHECK(!validate_morph_corrective_set(set, correctives, &error));
    CHECK(error == "corrective 'fix' names an out-of-range target");

    MorphCorrective nonfinite = corrective_single(1, 0, kNaN, 0.2f, 1.0f);
    correctives.correctives = {nonfinite};
    CHECK(!validate_morph_corrective_set(set, correctives, &error));
    CHECK(error == "corrective 'fix' contains a non-finite parameter");

    MorphCorrective no_lod = corrective_single(1, 0, 0.5f, 0.2f, 1.0f);
    no_lod.lod_mask = 0;
    correctives.correctives = {no_lod};
    CHECK(!validate_morph_corrective_set(set, correctives, &error));
    CHECK(error == "corrective 'fix' is active at no LOD");

    correctives.correctives = {corrective_single(1, 0, 0.5f, 0.2f, 1.0f)};
    error = "unset";
    CHECK(validate_morph_corrective_set(set, correctives, &error));
    CHECK(error == "unset");
    CHECK(validate_morph_corrective_set(set, correctives, nullptr));
}

// ---------------------------------------------------------------------------
// select_active_morphs (morph.rs selection_ranks_by_magnitude_then_index)
// ---------------------------------------------------------------------------

TEST_CASE(morph_core_select_ranks_by_magnitude_rust_oracle) {
    const MorphSet set = two_target_set();
    MorphActiveBudget budget{1u, std::numeric_limits<u64>::max()};
    MorphActiveSet active;
    select_active_morphs(set, std::vector<f32>{0.2f, 0.9f}, 0, budget, active);
    CHECK(targets_eq(active, {1u}));
    CHECK(weights_eq(active.weights, {0.9f}));
    CHECK(active.dropped_targets == 1u);
    CHECK(active.delta_ops == 3u); // brow_up: 1 delta * 3
}

TEST_CASE(morph_core_select_ties_and_ascending_restore) {
    const MorphSet set = two_target_set();
    MorphActiveBudget budget{2u, std::numeric_limits<u64>::max()};
    MorphActiveSet active;
    select_active_morphs(set, std::vector<f32>{0.5f, -0.5f}, 0, budget, active);
    // Equal magnitudes rank by ascending index; the negative weight is a
    // candidate by |weight| and keeps its sign. Stored ascending.
    CHECK(targets_eq(active, {0u, 1u}));
    CHECK(weights_eq(active.weights, {0.5f, -0.5f}));
    CHECK(active.dropped_targets == 0u);
    CHECK(active.delta_ops == 9u); // (2 + 1) deltas * 3

    select_active_morphs(set, std::vector<f32>{0.2f, 0.9f}, 0, budget, active);
    // Ranking would visit target 1 first, storage is restored ascending.
    CHECK(targets_eq(active, {0u, 1u}));
    CHECK(weights_eq(active.weights, {0.2f, 0.9f}));
}

TEST_CASE(morph_core_select_filters_silently) {
    const MorphSet set = three_target_set();
    const MorphActiveBudget budget{};
    MorphActiveSet active;
    select_active_morphs(set, std::vector<f32>{0.0f, kNaN, kMorphEpsilon}, 0, budget, active);
    CHECK(active.empty());
    CHECK(active.dropped_targets == 0u); // filtered candidates are not budget drops
    CHECK(active.delta_ops == 0u);

    select_active_morphs(set, std::vector<f32>{-0.7f, 0.0f, 0.2f}, 0, budget, active);
    CHECK(targets_eq(active, {0u, 2u}));
    CHECK(weights_eq(active.weights, {-0.7f, 0.2f}));

    // LOD-inactive targets are filtered, not counted as dropped.
    const MorphSet lod_set = two_target_set();
    select_active_morphs(lod_set, std::vector<f32>{0.0f, 0.9f}, 1, budget, active);
    CHECK(active.empty());
    CHECK(active.dropped_targets == 0u);
}

TEST_CASE(morph_core_select_delta_ops_budget_continues) {
    const MorphSet set = two_target_set();
    // jaw_open costs 6 ops, brow_up costs 3. Ranked first by weight, jaw_open
    // blows the 3-op budget and is dropped; selection continues and the
    // smaller brow_up still fits (morph.rs never breaks out of the loop).
    MorphActiveBudget budget{32u, 3u};
    MorphActiveSet active;
    select_active_morphs(set, std::vector<f32>{0.9f, 0.1f}, 0, budget, active);
    CHECK(targets_eq(active, {1u}));
    CHECK(weights_eq(active.weights, {0.1f}));
    CHECK(active.dropped_targets == 1u);
    CHECK(active.delta_ops == 3u);
}

TEST_CASE(morph_core_select_count_budget_and_invalid_lod) {
    const MorphSet set = two_target_set();
    MorphActiveBudget zero_budget{0u, std::numeric_limits<u64>::max()};
    MorphActiveSet active;
    select_active_morphs(set, std::vector<f32>{0.5f, 0.5f}, 0, zero_budget, active);
    CHECK(active.empty());
    CHECK(active.dropped_targets == 2u);

    active.targets = {7u};
    active.weights = {7.0f};
    active.dropped_targets = 9u;
    active.delta_ops = 9u;
    const MorphActiveBudget budget{};
    select_active_morphs(set, std::vector<f32>{0.5f, 0.5f}, kMorphLodCount, budget, active);
    CHECK(active.empty()); // overwritten from empty, junk cleared
    CHECK(active.dropped_targets == 0u);
    CHECK(active.delta_ops == 0u);
}

// ---------------------------------------------------------------------------
// skin_morph_vertices (no Rust test pins this; oracle is the morph.rs body
// plus the verified-identical C++ Mat4/Vec3 primitives)
// ---------------------------------------------------------------------------

TEST_CASE(morph_core_skin_identity_fallback_normalizes) {
    std::vector<MorphVertex> local{marked_vertex(1.0f)};
    local[0].position = Vec3{1.0f, 2.0f, 3.0f};
    local[0].normal = Vec3{2.0f, 0.0f, 0.0f};
    local[0].tangent = Vec3{0.0f, 0.0f, 0.0f};
    std::vector<Vec4> joints{Vec4{0.0f, 0.0f, 0.0f, 0.0f}};
    std::vector<Vec4> weights{Vec4{0.0f, 0.0f, 0.0f, 0.0f}};
    std::vector<Mat4> palette{Mat4::translation(Vec3{10.0f, 0.0f, 0.0f})};
    std::vector<MorphVertex> out(1);
    skin_morph_vertices(local, joints, weights, palette, out);
    // Zero weight sum keeps identity: position passes through, but normal
    // and tangent still go through normalize() (zero stays zero).
    CHECK(out[0].position.x == 1.0f);
    CHECK(out[0].position.y == 2.0f);
    CHECK(out[0].normal.x == 1.0f);
    CHECK(out[0].tangent.x == 0.0f);
    CHECK(out[0].tangent.y == 0.0f);
    CHECK(out[0].tangent.z == 0.0f);
}

TEST_CASE(morph_core_skin_single_bone_and_blend) {
    std::vector<MorphVertex> local{marked_vertex(1.0f)};
    std::vector<Vec4> joints{Vec4{0.0f, 0.0f, 0.0f, 0.0f}};
    std::vector<Vec4> weights{Vec4{1.0f, 0.0f, 0.0f, 0.0f}};
    std::vector<Mat4> palette{Mat4::translation(Vec3{1.0f, 2.0f, 3.0f})};
    std::vector<MorphVertex> out(1);
    skin_morph_vertices(local, joints, weights, palette, out);
    CHECK(out[0].position.x == 2.0f);
    CHECK(out[0].position.y == 2.0f);
    CHECK(out[0].position.z == 3.0f);
    CHECK(out[0].normal.y == 1.0f);

    // Two-bone blend: 0.5*identity + 0.5*translation(10,0,0) moves +5 in X.
    local[0].position = Vec3{0.0f, 0.0f, 0.0f};
    joints[0] = Vec4{0.0f, 1.0f, 0.0f, 0.0f};
    weights[0] = Vec4{0.5f, 0.5f, 0.0f, 0.0f};
    palette = {Mat4::identity(), Mat4::translation(Vec3{10.0f, 0.0f, 0.0f})};
    skin_morph_vertices(local, joints, weights, palette, out);
    CHECK(out[0].position.x == 5.0f);
}

TEST_CASE(morph_core_skin_skips_bad_components_and_rounds_indices) {
    std::vector<MorphVertex> local{marked_vertex(0.0f)};
    std::vector<Mat4> palette{Mat4::identity(), Mat4::translation(Vec3{10.0f, 0.0f, 0.0f}),
                              Mat4::translation(Vec3{20.0f, 0.0f, 0.0f})};
    std::vector<MorphVertex> out(1);

    // Out-of-range bone index: nothing accumulates, identity fallback.
    skin_morph_vertices(local, std::vector<Vec4>{Vec4{9.0f, 0.0f, 0.0f, 0.0f}},
                        std::vector<Vec4>{Vec4{1.0f, 0.0f, 0.0f, 0.0f}}, palette, out);
    CHECK(out[0].position.x == 0.0f);

    // Negative component weight is skipped, same fallback.
    skin_morph_vertices(local, std::vector<Vec4>{Vec4{1.0f, 0.0f, 0.0f, 0.0f}},
                        std::vector<Vec4>{Vec4{-1.0f, 0.0f, 0.0f, 0.0f}}, palette, out);
    CHECK(out[0].position.x == 0.0f);

    // NaN weight skipped; the valid second bone (identity) drives the sum.
    skin_morph_vertices(local, std::vector<Vec4>{Vec4{1.0f, 0.0f, 0.0f, 0.0f}},
                        std::vector<Vec4>{Vec4{kNaN, 1.0f, 0.0f, 0.0f}}, palette, out);
    CHECK(out[0].position.x == 0.0f);

    // Joint indices round half away from zero: 0.6 -> bone 1.
    skin_morph_vertices(local, std::vector<Vec4>{Vec4{0.6f, 0.0f, 0.0f, 0.0f}},
                        std::vector<Vec4>{Vec4{1.0f, 0.0f, 0.0f, 0.0f}}, palette, out);
    CHECK(out[0].position.x == 10.0f);

    // -0.6 rounds to -1 and is skipped; -0.4 rounds to 0 and is bone 0.
    skin_morph_vertices(local, std::vector<Vec4>{Vec4{-0.6f, 0.0f, 0.0f, 0.0f}},
                        std::vector<Vec4>{Vec4{1.0f, 0.0f, 0.0f, 0.0f}}, palette, out);
    CHECK(out[0].position.x == 0.0f);
    skin_morph_vertices(local, std::vector<Vec4>{Vec4{-0.4f, 0.0f, 0.0f, 0.0f}},
                        std::vector<Vec4>{Vec4{1.0f, 0.0f, 0.0f, 0.0f}}, palette, out);
    CHECK(out[0].position.x == 0.0f);
}

TEST_CASE(morph_core_skin_count_is_min_span_and_aliasing) {
    std::vector<MorphVertex> local{marked_vertex(0.0f), marked_vertex(0.0f)};
    std::vector<Vec4> joints{Vec4{0.0f, 0.0f, 0.0f, 0.0f}}; // short: count = 1
    std::vector<Vec4> weights{Vec4{1.0f, 0.0f, 0.0f, 0.0f}, Vec4{1.0f, 0.0f, 0.0f, 0.0f}};
    std::vector<Mat4> palette{Mat4::translation(Vec3{10.0f, 0.0f, 0.0f})};
    std::vector<MorphVertex> out{marked_vertex(99.0f), marked_vertex(99.0f), marked_vertex(99.0f)};
    skin_morph_vertices(local, joints, weights, palette, out);
    CHECK(out[0].position.x == 10.0f);
    CHECK(out[1].position.x == 99.0f); // beyond the shortest span: untouched
    CHECK(out[2].position.x == 99.0f);

    // In-place (out aliases local) computes into a temp per vertex first.
    std::vector<MorphVertex> in_place{marked_vertex(0.0f)};
    const std::vector<Vec4> one_joint{Vec4{0.0f, 0.0f, 0.0f, 0.0f}};
    const std::vector<Vec4> one_weight{Vec4{1.0f, 0.0f, 0.0f, 0.0f}};
    skin_morph_vertices(in_place, one_joint, one_weight, palette, in_place);
    CHECK(in_place[0].position.x == 10.0f);
}

TEST_CASE(morph_core_skin_perspective_divide_matches_transform_point) {
    Mat4 projective = Mat4::identity();
    projective.m[15] = 2.0f; // w' = 2 * w, so transform_point divides xyz by 2
    std::vector<MorphVertex> local{marked_vertex(2.0f)};
    local[0].position = Vec3{2.0f, 2.0f, 2.0f};
    std::vector<MorphVertex> out(1);
    skin_morph_vertices(local, std::vector<Vec4>{Vec4{0.0f, 0.0f, 0.0f, 0.0f}},
                        std::vector<Vec4>{Vec4{1.0f, 0.0f, 0.0f, 0.0f}}, std::vector<Mat4>{projective}, out);
    CHECK(out[0].position.x == 1.0f);
    CHECK(out[0].position.y == 1.0f);
    CHECK(out[0].position.z == 1.0f);
}

// ---------------------------------------------------------------------------
// set_morph_lod_range (morph.rs selected_apply_and_lod_range)
// ---------------------------------------------------------------------------

TEST_CASE(morph_core_set_lod_range) {
    MorphTarget target;
    set_morph_lod_range(target, 2, 3);
    CHECK(target.lod_mask == 0x0C);
    set_morph_lod_range(target, 0, 0);
    CHECK(target.lod_mask == 0x01);
    set_morph_lod_range(target, 5, 3);
    CHECK(target.lod_mask == 0x00); // empty range
    set_morph_lod_range(target, 0, 99);
    CHECK(target.lod_mask == 0xFF); // end clamps to the last LOD
    set_morph_lod_range(target, 9, 10);
    CHECK(target.lod_mask == 0x80); // both ends clamp to LOD 7
}
