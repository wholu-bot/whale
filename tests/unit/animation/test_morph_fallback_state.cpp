// Header-inline fallback / morph-buffer state (whale/visage/Morph.h:341-435,
// whale/visage/MorphBufferState.h), which no other tests/ TU names at all.
//
// Scope is deliberately only the bodies that exist in C++ headers:
//   * Morph.h free helpers morph_material_fallback_state(),
//     morph_material_fallback_enabled_flag(),
//     is_morph_material_fallback_enabled(),
//     set_morph_material_fallback_enabled(bool);
//   * Morph.h MorphMaterialFallback inline methods update(),
//     resolve(string_view), resolve(u32), complete(), stats();
//   * MorphBufferState.h free helpers morph_buffer_state(),
//     morph_buffer_state_enabled_flag(), is_morph_buffer_state_enabled(),
//     set_morph_buffer_state_enabled(bool), guard_morph_buffer_update(),
//     finish_morph_buffer_update();
//   * every public MorphBufferState method/accessor (all inline).
//
// configure()/clear()/begin_update() of MorphMaterialFallback and
// morph_reaches_submesh() are only declarations in C++ (their bodies live in
// src/morph.rs), so this file must not call them: the pending/cached branches
// of resolve() are unreachable from C++ until a C++ definition exists. The
// existing unit/game/test_morph_material_fallback.cpp exercises those
// declarations; the inline passthrough contract reachable without them is
// pinned here. Semantics below mirror morph.rs exactly (finite weight,
// strict > threshold, per-frame stats overwritten with 1, ...).
//
// The two process-wide opt-in flags/singletons are shared mutable state:
// every global case restores the captured flag and resets the buffer state
// (RAII), so no case leaks state into a later one.

#include "test_framework.h"
#include "whale/visage/MorphBufferState.h"

#include <limits>
#include <string_view>
#include <vector>

using namespace whale;
using namespace whale::anim;

namespace {

MorphVertex marked_vertex() {
    MorphVertex vertex;
    vertex.position = Vec3{1.0f, 2.0f, 3.0f};
    vertex.normal = Vec3{0.0f, 1.0f, 0.0f};
    vertex.tangent = Vec3{1.0f, 0.0f, 0.0f};
    return vertex;
}

bool vertex_is_zero(const MorphVertex& vertex) {
    const Vec3 zero = Vec3::zero();
    return vertex.position.x == zero.x && vertex.position.y == zero.y && vertex.position.z == zero.z &&
           vertex.normal.x == zero.x && vertex.normal.y == zero.y && vertex.normal.z == zero.z &&
           vertex.tangent.x == zero.x && vertex.tangent.y == zero.y && vertex.tangent.z == zero.z;
}

bool vertex_is_marked(const MorphVertex& vertex) {
    const MorphVertex marked = marked_vertex();
    return vertex.position.x == marked.position.x && vertex.position.y == marked.position.y &&
           vertex.position.z == marked.position.z && vertex.normal.x == marked.normal.x &&
           vertex.normal.y == marked.normal.y && vertex.normal.z == marked.normal.z &&
           vertex.tangent.x == marked.tangent.x && vertex.tangent.y == marked.tangent.y &&
           vertex.tangent.z == marked.tangent.z;
}

bool settings_match(const MorphBufferSettings& settings, MorphBufferMode mode, bool force_update,
                    f32 weight_threshold) {
    return settings.mode == mode && settings.force_update == force_update &&
           settings.weight_threshold == weight_threshold;
}

bool buffer_stats_all_zero(const MorphBufferStats& stats) {
    return stats.guard_frames == 0u && stats.initial_zero_fills == 0u && stats.initial_gpu_clears == 0u &&
           stats.steady_frames_preserved == 0u && stats.first_updates_with_targets == 0u &&
           stats.settings_snapshots == 0u && stats.live_settings_frames == 0u && stats.rearm_count == 0u &&
           stats.srv_access_frames == 0u && stats.uav_access_frames == 0u;
}

bool fallback_stats_all_zero(const MorphMaterialFallbackStats& stats) {
    return stats.pending_sections == 0u && stats.checked_materials == 0u && stats.fallback_materials == 0u;
}

// MorphApplyStats with impossible sentinel values in the three trailing
// buffer-report fields, so "untouched" is distinguishable from "written".
MorphApplyStats sentinel_report() {
    MorphApplyStats report;
    report.buffer_access = 77u;
    report.buffer_zero_fills = 77u;
    report.buffer_gpu_clears = 77u;
    return report;
}

MorphActiveSet active_with_weights(std::vector<f32> weights) {
    MorphActiveSet active;
    active.weights = std::move(weights);
    return active;
}

// Restores both process-wide opt-in flags and resets the buffer singleton on
// scope exit, even when a case returns early. The fallback singleton needs
// no reset: no case here mutates it (configure/clear have no C++ body).
struct GlobalRestore {
    bool buffer_enabled = is_morph_buffer_state_enabled();
    bool fallback_enabled = is_morph_material_fallback_enabled();

    ~GlobalRestore() {
        morph_buffer_state().reset();
        set_morph_buffer_state_enabled(buffer_enabled);
        set_morph_material_fallback_enabled(fallback_enabled);
    }
};

} // namespace

// ---------------------------------------------------------------------------
// MorphBufferState: defaults, settings source and snapshot
// ---------------------------------------------------------------------------

TEST_CASE(morph_buffer_state_fresh_defaults) {
    MorphBufferState state;
    CHECK(settings_match(state.settings(), MorphBufferMode::Cpu, false, kMorphEpsilon));
    CHECK(settings_match(state.snapshot(), MorphBufferMode::Cpu, false, kMorphEpsilon));
    CHECK(!state.snapshot_valid());
    CHECK(state.needs_initial_clear());
    CHECK(!state.has_been_updated());
    CHECK(state.access() == MorphBufferAccess::None);
    CHECK(buffer_stats_all_zero(state.stats()));

    // No snapshot captured: current_settings() falls back to the live source.
    CHECK(settings_match(state.current_settings(), MorphBufferMode::Cpu, false, kMorphEpsilon));
    CHECK(&state.current_settings() == &state.settings());

    // Const overloads observe the same defaults.
    const MorphBufferState& view = state;
    CHECK(settings_match(view.settings(), MorphBufferMode::Cpu, false, kMorphEpsilon));
    CHECK(!view.snapshot_valid() && view.needs_initial_clear() && !view.has_been_updated());
    CHECK(view.access() == MorphBufferAccess::None);
}

TEST_CASE(morph_buffer_state_live_settings_before_snapshot) {
    MorphBufferState state;
    state.settings().mode = MorphBufferMode::Gpu;
    state.settings().force_update = true;
    state.settings().weight_threshold = 0.25f;

    // Live edits are visible immediately while no snapshot is captured...
    CHECK(settings_match(state.current_settings(), MorphBufferMode::Gpu, true, 0.25f));
    // ...but the (default) snapshot content is untouched.
    CHECK(!state.snapshot_valid());
    CHECK(settings_match(state.snapshot(), MorphBufferMode::Cpu, false, kMorphEpsilon));
}

TEST_CASE(morph_buffer_state_begin_frame_snapshots_and_isolates) {
    MorphBufferState state;
    state.settings().mode = MorphBufferMode::Gpu;
    state.settings().weight_threshold = 0.5f;
    state.begin_frame();

    CHECK(state.snapshot_valid());
    CHECK(settings_match(state.snapshot(), MorphBufferMode::Gpu, false, 0.5f));
    CHECK(&state.current_settings() == &state.snapshot());
    CHECK(&state.current_settings() != &state.settings());
    CHECK(state.access() == MorphBufferAccess::UavLike); // Gpu snapshot records UAV access
    CHECK(state.stats().settings_snapshots == 1u);
    CHECK(state.stats().uav_access_frames == 1u);
    CHECK(state.stats().srv_access_frames == 0u);

    // Mutating the source after frame entry must not change this frame.
    state.settings().mode = MorphBufferMode::Cpu;
    state.settings().force_update = true;
    state.settings().weight_threshold = 0.125f;
    CHECK(settings_match(state.current_settings(), MorphBufferMode::Gpu, false, 0.5f));
    CHECK(settings_match(state.snapshot(), MorphBufferMode::Gpu, false, 0.5f));

    // A second begin_frame() re-captures the mutated source.
    state.begin_frame();
    CHECK(settings_match(state.snapshot(), MorphBufferMode::Cpu, true, 0.125f));
    CHECK(state.stats().settings_snapshots == 2u);
    CHECK(state.access() == MorphBufferAccess::SrvLike);
    CHECK(state.stats().srv_access_frames == 1u);
    CHECK(state.stats().uav_access_frames == 1u);
}

TEST_CASE(morph_buffer_state_begin_frame_from_source_copies) {
    MorphBufferState state;
    MorphBufferSettings source{MorphBufferMode::Gpu, true, 0.25f};
    state.begin_frame(source);

    CHECK(state.snapshot_valid());
    CHECK(settings_match(state.settings(), MorphBufferMode::Gpu, true, 0.25f));
    CHECK(settings_match(state.snapshot(), MorphBufferMode::Gpu, true, 0.25f));
    CHECK(state.access() == MorphBufferAccess::UavLike);
    CHECK(state.stats().settings_snapshots == 1u);

    // The source was copied by value, in both directions.
    source.mode = MorphBufferMode::Cpu;
    source.force_update = false;
    source.weight_threshold = 9.0f;
    CHECK(settings_match(state.snapshot(), MorphBufferMode::Gpu, true, 0.25f));
    state.settings().force_update = false;
    CHECK(state.snapshot().force_update);
}

// ---------------------------------------------------------------------------
// MorphBufferState: guard_update / finish_update lifecycle
// ---------------------------------------------------------------------------

TEST_CASE(morph_buffer_state_guard_first_update_cpu_zeroes) {
    MorphBufferState state;
    std::vector<MorphVertex> vertices{marked_vertex(), marked_vertex()};
    MorphApplyStats report = sentinel_report();

    CHECK(state.guard_update(active_with_weights({}), vertices, &report));
    CHECK(vertex_is_zero(vertices[0]) && vertex_is_zero(vertices[1]));
    CHECK(!state.needs_initial_clear());
    CHECK(state.has_been_updated());
    CHECK(state.access() == MorphBufferAccess::SrvLike);

    // Telemetry is assigned (= 1), not accumulated; untouched fields keep
    // the caller's sentinel.
    CHECK(report.buffer_access == static_cast<u32>(MorphBufferAccess::SrvLike));
    CHECK(report.buffer_zero_fills == 1u);
    CHECK(report.buffer_gpu_clears == 77u);

    CHECK(state.stats().guard_frames == 1u);
    CHECK(state.stats().live_settings_frames == 1u); // no begin_frame() captured a snapshot
    CHECK(state.stats().initial_zero_fills == 1u);
    CHECK(state.stats().initial_gpu_clears == 0u);
    CHECK(state.stats().srv_access_frames == 1u);

    // A null report pointer is accepted on the same path.
    MorphBufferState no_report;
    std::vector<MorphVertex> more{marked_vertex()};
    CHECK(no_report.guard_update(active_with_weights({0.0f}), more, nullptr));
    CHECK(vertex_is_zero(more[0]));
    CHECK(no_report.stats().initial_zero_fills == 1u);
}

TEST_CASE(morph_buffer_state_guard_steady_frame_preserves) {
    MorphBufferState state;
    std::vector<MorphVertex> vertices{marked_vertex()};
    CHECK(state.guard_update(active_with_weights({}), vertices, nullptr)); // first update zeroes
    vertices[0] = marked_vertex();

    MorphApplyStats report = sentinel_report();
    CHECK(state.guard_update(active_with_weights({}), vertices, &report));
    CHECK(vertex_is_marked(vertices[0])); // live buffer left alone
    CHECK(state.stats().steady_frames_preserved == 1u);
    CHECK(state.stats().initial_zero_fills == 1u);
    CHECK(report.buffer_access == static_cast<u32>(MorphBufferAccess::SrvLike));
    CHECK(report.buffer_zero_fills == 77u); // steady path writes no zero-fill report
    CHECK(state.stats().guard_frames == 2u);
    CHECK(state.stats().srv_access_frames == 2u); // record_access runs on the steady path too
}

TEST_CASE(morph_buffer_state_guard_force_update_rezeroes) {
    MorphBufferState state;
    std::vector<MorphVertex> vertices{marked_vertex()};
    CHECK(state.guard_update(active_with_weights({}), vertices, nullptr));

    state.settings().force_update = true; // live settings (no snapshot captured)
    vertices[0] = marked_vertex();
    CHECK(state.guard_update(active_with_weights({}), vertices, nullptr));
    CHECK(vertex_is_zero(vertices[0])); // forced re-arm zeroes again this frame
    CHECK(state.stats().initial_zero_fills == 2u);
    CHECK(state.stats().steady_frames_preserved == 0u);

    state.settings().force_update = false;
    vertices[0] = marked_vertex();
    CHECK(state.guard_update(active_with_weights({}), vertices, nullptr));
    CHECK(vertex_is_marked(vertices[0]));
    CHECK(state.stats().steady_frames_preserved == 1u);

    // The snapshot form: force_update captured at begin_frame drives the guard
    // even after the live source is cleared.
    MorphBufferState snapped;
    snapped.settings().force_update = true;
    snapped.begin_frame();
    std::vector<MorphVertex> snapped_vertices{marked_vertex()};
    CHECK(snapped.guard_update(active_with_weights({}), snapped_vertices, nullptr));
    snapped.settings().force_update = false; // must not affect the captured snapshot
    snapped_vertices[0] = marked_vertex();
    CHECK(snapped.guard_update(active_with_weights({}), snapped_vertices, nullptr));
    CHECK(vertex_is_zero(snapped_vertices[0]));
    CHECK(snapped.stats().initial_zero_fills == 2u);
    CHECK(snapped.stats().live_settings_frames == 0u); // snapshot was valid throughout
}

TEST_CASE(morph_buffer_state_guard_authored_target_defers_to_normal_apply) {
    MorphBufferState state;
    std::vector<MorphVertex> vertices{marked_vertex()};
    MorphApplyStats report = sentinel_report();

    CHECK(!state.guard_update(active_with_weights({0.5f}), vertices, &report));
    CHECK(vertex_is_marked(vertices[0])); // guard must not touch the buffer
    CHECK(state.needs_initial_clear());   // finish_update() flips these, not the guard
    CHECK(!state.has_been_updated());
    CHECK(state.access() == MorphBufferAccess::None); // no access recorded on this path
    CHECK(report.buffer_access == 77u && report.buffer_zero_fills == 77u && report.buffer_gpu_clears == 77u);
    CHECK(state.stats().guard_frames == 1u);
    CHECK(state.stats().live_settings_frames == 1u);
    CHECK(state.stats().srv_access_frames == 0u && state.stats().uav_access_frames == 0u);

    // finish_update() performs the first-update flip exactly once.
    state.finish_update(&report);
    CHECK(!state.needs_initial_clear());
    CHECK(state.has_been_updated());
    CHECK(state.stats().first_updates_with_targets == 1u);
    CHECK(state.access() == MorphBufferAccess::SrvLike);
    CHECK(report.buffer_access == static_cast<u32>(MorphBufferAccess::SrvLike));

    state.finish_update(nullptr);
    CHECK(state.stats().first_updates_with_targets == 1u); // later frames: no repeat count
    CHECK(state.stats().srv_access_frames == 2u);          // but access is still recorded
}

TEST_CASE(morph_buffer_state_guard_threshold_boundary_and_nonfinite) {
    const f32 nan = std::numeric_limits<f32>::quiet_NaN();
    const f32 inf = std::numeric_limits<f32>::infinity();

    // Strictly greater than the threshold counts; exactly at it does not.
    MorphBufferState at_threshold;
    at_threshold.settings().weight_threshold = 0.25f;
    std::vector<MorphVertex> vertices{marked_vertex()};
    CHECK(at_threshold.guard_update(active_with_weights({0.25f}), vertices, nullptr));
    CHECK(vertex_is_zero(vertices[0]));

    MorphBufferState above_threshold;
    above_threshold.settings().weight_threshold = 0.25f;
    vertices[0] = marked_vertex();
    CHECK(!above_threshold.guard_update(active_with_weights({-0.5f}), vertices, nullptr)); // |w| rules
    CHECK(vertex_is_marked(vertices[0]));

    // Any single authored weight defers, wherever it sits in the list.
    MorphBufferState mixed;
    mixed.settings().weight_threshold = 0.25f;
    CHECK(!mixed.guard_update(active_with_weights({0.0f, nan, 0.26f}), vertices, nullptr));

    // Non-finite weights never count as authored (isfinite guard), so the
    // guard handles the frame and zeroes -- mirroring morph.rs.
    MorphBufferState nonfinite;
    vertices[0] = marked_vertex();
    CHECK(nonfinite.guard_update(active_with_weights({nan, inf, -inf}), vertices, nullptr));
    CHECK(vertex_is_zero(vertices[0]));
    CHECK(nonfinite.stats().initial_zero_fills == 1u);

    // Zero threshold: a zero weight is still not > 0, so no authored target.
    MorphBufferState zero_threshold;
    zero_threshold.settings().weight_threshold = 0.0f;
    vertices[0] = marked_vertex();
    CHECK(zero_threshold.guard_update(active_with_weights({0.0f}), vertices, nullptr));
    CHECK(vertex_is_zero(vertices[0]));

    // Out-of-domain thresholds are not validated by the header; the raw
    // comparison is the contract (mirrored in morph.rs). A negative
    // threshold makes even a zero weight "authored"; a NaN threshold makes
    // every comparison false, so nothing is ever authored.
    MorphBufferState negative_threshold;
    negative_threshold.settings().weight_threshold = -1.0f;
    vertices[0] = marked_vertex();
    CHECK(!negative_threshold.guard_update(active_with_weights({0.0f}), vertices, nullptr));
    CHECK(vertex_is_marked(vertices[0]));

    MorphBufferState nan_threshold;
    nan_threshold.settings().weight_threshold = nan;
    vertices[0] = marked_vertex();
    CHECK(nan_threshold.guard_update(active_with_weights({100.0f}), vertices, nullptr));
    CHECK(vertex_is_zero(vertices[0]));

    // Empty active set and empty vertex span: guard still consumes the first
    // update and flips the flags (the zero-fill loop is simply empty).
    MorphBufferState empty;
    std::vector<MorphVertex> no_vertices;
    CHECK(empty.guard_update(active_with_weights({}), no_vertices, nullptr));
    CHECK(empty.stats().initial_zero_fills == 1u);
    CHECK(!empty.needs_initial_clear() && empty.has_been_updated());
}

TEST_CASE(morph_buffer_state_guard_gpu_mode_models_clear_only) {
    MorphBufferState state;
    state.settings().mode = MorphBufferMode::Gpu;
    std::vector<MorphVertex> vertices{marked_vertex()};
    MorphApplyStats report = sentinel_report();

    CHECK(state.guard_update(active_with_weights({}), vertices, &report));
    CHECK(vertex_is_marked(vertices[0])); // modeled clear: no CPU zero-write
    CHECK(state.access() == MorphBufferAccess::UavLike);
    CHECK(!state.needs_initial_clear() && state.has_been_updated());
    CHECK(report.buffer_access == static_cast<u32>(MorphBufferAccess::UavLike));
    CHECK(report.buffer_gpu_clears == 1u);
    CHECK(report.buffer_zero_fills == 77u);
    CHECK(state.stats().initial_gpu_clears == 1u);
    CHECK(state.stats().initial_zero_fills == 0u);
    CHECK(state.stats().uav_access_frames == 1u);

    // Steady GPU frame: modeled clear is not repeated.
    CHECK(state.guard_update(active_with_weights({}), vertices, nullptr));
    CHECK(state.stats().steady_frames_preserved == 1u);
    CHECK(state.stats().initial_gpu_clears == 1u);

    // force_update re-takes the modeled-clear path.
    state.settings().force_update = true;
    CHECK(state.guard_update(active_with_weights({}), vertices, nullptr));
    CHECK(state.stats().initial_gpu_clears == 2u);
    CHECK(vertex_is_marked(vertices[0]));
}

TEST_CASE(morph_buffer_state_finish_update_first_only) {
    MorphBufferState state;
    MorphApplyStats report = sentinel_report();
    state.finish_update(&report);
    CHECK(!state.needs_initial_clear() && state.has_been_updated());
    CHECK(state.stats().first_updates_with_targets == 1u);
    CHECK(state.access() == MorphBufferAccess::SrvLike);
    CHECK(report.buffer_access == static_cast<u32>(MorphBufferAccess::SrvLike));

    state.finish_update(nullptr);
    state.finish_update(nullptr);
    CHECK(state.stats().first_updates_with_targets == 1u);
    CHECK(state.stats().srv_access_frames == 3u);

    // After a clear() re-arms, the next finish_update counts as first again.
    state.clear();
    state.finish_update(nullptr);
    CHECK(state.stats().first_updates_with_targets == 2u);
}

// ---------------------------------------------------------------------------
// MorphBufferState: clear / on_mesh_switch / reset / reset_stats
// ---------------------------------------------------------------------------

TEST_CASE(morph_buffer_state_clear_rearms_keeps_settings_and_stats) {
    MorphBufferState state;
    state.settings().mode = MorphBufferMode::Gpu;
    state.settings().force_update = true;
    state.settings().weight_threshold = 0.25f;
    state.begin_frame();
    std::vector<MorphVertex> vertices{marked_vertex()};
    CHECK(state.guard_update(active_with_weights({}), vertices, nullptr)); // GPU clear consumed

    // Diverge live settings from the snapshot before clearing.
    state.settings().mode = MorphBufferMode::Cpu;
    state.settings().force_update = false;
    state.clear();

    CHECK(state.needs_initial_clear());
    CHECK(!state.has_been_updated());
    CHECK(state.access() == MorphBufferAccess::None);
    CHECK(!state.snapshot_valid());
    CHECK(state.stats().rearm_count == 1u);

    // Settings source kept; current falls back to the diverged live values.
    CHECK(settings_match(state.settings(), MorphBufferMode::Cpu, false, 0.25f));
    CHECK(settings_match(state.current_settings(), MorphBufferMode::Cpu, false, 0.25f));
    CHECK(&state.current_settings() == &state.settings());
    // snapshot() still exposes the stale captured content (clear() only
    // invalidates the flag; reset() is what rewrites the snapshot).
    CHECK(settings_match(state.snapshot(), MorphBufferMode::Gpu, true, 0.25f));

    // All other counters survive clear().
    CHECK(state.stats().guard_frames == 1u);
    CHECK(state.stats().initial_gpu_clears == 1u);
    CHECK(state.stats().settings_snapshots == 1u);

    // The re-armed guard runs the initial path again, now on live CPU settings.
    CHECK(state.guard_update(active_with_weights({}), vertices, nullptr));
    CHECK(vertex_is_zero(vertices[0]));
    CHECK(state.stats().initial_zero_fills == 1u);
}

TEST_CASE(morph_buffer_state_on_mesh_switch_aliases_clear) {
    MorphBufferState state;
    std::vector<MorphVertex> vertices{marked_vertex()};
    CHECK(state.guard_update(active_with_weights({}), vertices, nullptr));
    CHECK(state.has_been_updated());

    state.on_mesh_switch();
    CHECK(state.needs_initial_clear());
    CHECK(!state.has_been_updated());
    CHECK(state.access() == MorphBufferAccess::None);
    CHECK(state.stats().rearm_count == 1u); // alias: exactly one clear, not two
    CHECK(state.stats().guard_frames == 1u);

    vertices[0] = marked_vertex();
    CHECK(state.guard_update(active_with_weights({}), vertices, nullptr));
    CHECK(vertex_is_zero(vertices[0]));
    CHECK(state.stats().initial_zero_fills == 2u);
}

TEST_CASE(morph_buffer_state_reset_restores_all_defaults) {
    MorphBufferState state;
    state.settings() = MorphBufferSettings{MorphBufferMode::Gpu, true, 0.75f};
    state.begin_frame();
    std::vector<MorphVertex> vertices{marked_vertex()};
    CHECK(state.guard_update(active_with_weights({}), vertices, nullptr));
    state.clear();

    state.reset();
    CHECK(settings_match(state.settings(), MorphBufferMode::Cpu, false, kMorphEpsilon));
    CHECK(settings_match(state.snapshot(), MorphBufferMode::Cpu, false, kMorphEpsilon));
    CHECK(!state.snapshot_valid());
    CHECK(state.needs_initial_clear());
    CHECK(!state.has_been_updated());
    CHECK(state.access() == MorphBufferAccess::None);
    CHECK(buffer_stats_all_zero(state.stats())); // rearm_count included: reset, not clear
}

TEST_CASE(morph_buffer_state_reset_stats_only_zeroes_counters) {
    MorphBufferState state;
    state.settings().mode = MorphBufferMode::Gpu;
    state.begin_frame();
    std::vector<MorphVertex> vertices{marked_vertex()};
    CHECK(state.guard_update(active_with_weights({}), vertices, nullptr));
    state.finish_update(nullptr);

    state.reset_stats();
    CHECK(buffer_stats_all_zero(state.stats()));
    // Lifecycle, access and settings are untouched by a stats-only reset.
    CHECK(!state.needs_initial_clear());
    CHECK(state.has_been_updated());
    CHECK(state.access() == MorphBufferAccess::UavLike);
    CHECK(state.snapshot_valid());
    CHECK(settings_match(state.current_settings(), MorphBufferMode::Gpu, false, kMorphEpsilon));
}

TEST_CASE(morph_buffer_state_instances_are_independent) {
    MorphBufferState first;
    MorphBufferState second;
    first.settings().mode = MorphBufferMode::Gpu;
    first.settings().weight_threshold = 0.75f;
    first.begin_frame();
    std::vector<MorphVertex> vertices{marked_vertex()};
    CHECK(first.guard_update(active_with_weights({}), vertices, nullptr));

    CHECK(first.has_been_updated());
    CHECK(settings_match(second.settings(), MorphBufferMode::Cpu, false, kMorphEpsilon));
    CHECK(!second.snapshot_valid());
    CHECK(second.needs_initial_clear());
    CHECK(!second.has_been_updated());
    CHECK(second.access() == MorphBufferAccess::None);
    CHECK(buffer_stats_all_zero(second.stats()));
}

// ---------------------------------------------------------------------------
// Process-wide MorphBufferState: singleton identity, opt-in flag, wrappers
// ---------------------------------------------------------------------------

TEST_CASE(morph_buffer_state_global_default_off_and_identity) {
    GlobalRestore restore;
    CHECK(!restore.buffer_enabled); // fresh process: opt-in starts off
    CHECK(&morph_buffer_state() == &morph_buffer_state());
    CHECK(&morph_buffer_state_enabled_flag() == &morph_buffer_state_enabled_flag());
    CHECK(!is_morph_buffer_state_enabled());
    CHECK(!morph_buffer_state_enabled_flag());

    // Same value twice is idempotent, both directions and via the raw flag.
    set_morph_buffer_state_enabled(true);
    set_morph_buffer_state_enabled(true);
    CHECK(is_morph_buffer_state_enabled());
    CHECK(morph_buffer_state_enabled_flag());
    set_morph_buffer_state_enabled(false);
    set_morph_buffer_state_enabled(false);
    CHECK(!is_morph_buffer_state_enabled());
    morph_buffer_state_enabled_flag() = true;
    CHECK(is_morph_buffer_state_enabled());
    morph_buffer_state_enabled_flag() = false;
    CHECK(!is_morph_buffer_state_enabled());
}

TEST_CASE(morph_buffer_state_global_shared_across_references) {
    GlobalRestore restore;
    auto& one = morph_buffer_state();
    auto& two = morph_buffer_state();
    CHECK(&one == &two);
    one.reset();
    one.settings().mode = MorphBufferMode::Gpu;
    CHECK(two.settings().mode == MorphBufferMode::Gpu); // one object, two names
    one.begin_frame();
    CHECK(two.snapshot_valid());
    CHECK(two.access() == MorphBufferAccess::UavLike);

    MorphBufferState local; // a local instance shares nothing with the singleton
    CHECK(local.settings().mode == MorphBufferMode::Cpu);
    CHECK(!local.snapshot_valid());
}

TEST_CASE(morph_buffer_state_global_wrappers_disabled_are_noop) {
    GlobalRestore restore;
    morph_buffer_state().reset();
    set_morph_buffer_state_enabled(false);

    std::vector<MorphVertex> vertices{marked_vertex()};
    MorphApplyStats report = sentinel_report();
    CHECK(!guard_morph_buffer_update(active_with_weights({}), vertices, &report));
    CHECK(vertex_is_marked(vertices[0]));
    CHECK(report.buffer_access == 77u && report.buffer_zero_fills == 77u && report.buffer_gpu_clears == 77u);
    CHECK(morph_buffer_state().needs_initial_clear());
    CHECK(buffer_stats_all_zero(morph_buffer_state().stats()));

    finish_morph_buffer_update(&report);
    CHECK(morph_buffer_state().access() == MorphBufferAccess::None);
    CHECK(buffer_stats_all_zero(morph_buffer_state().stats()));
    CHECK(report.buffer_access == 77u);
}

TEST_CASE(morph_buffer_state_global_wrappers_enabled_delegate) {
    GlobalRestore restore;
    morph_buffer_state().reset();
    set_morph_buffer_state_enabled(true);

    std::vector<MorphVertex> vertices{marked_vertex()};
    MorphApplyStats report = sentinel_report();
    CHECK(guard_morph_buffer_update(active_with_weights({}), vertices, &report));
    CHECK(vertex_is_zero(vertices[0]));
    CHECK(report.buffer_access == static_cast<u32>(MorphBufferAccess::SrvLike));
    CHECK(report.buffer_zero_fills == 1u);
    CHECK(morph_buffer_state().stats().guard_frames == 1u);

    // Authored frame through the wrapper defers, then finish flips nothing
    // new: the guard's first update already consumed the initial clear.
    vertices[0] = marked_vertex();
    CHECK(!guard_morph_buffer_update(active_with_weights({0.5f}), vertices, &report));
    CHECK(vertex_is_marked(vertices[0]));
    finish_morph_buffer_update(&report);
    CHECK(morph_buffer_state().stats().first_updates_with_targets == 0u);
    CHECK(morph_buffer_state().access() == MorphBufferAccess::SrvLike);

    // Steady frame through the wrapper preserves the buffer.
    CHECK(guard_morph_buffer_update(active_with_weights({}), vertices, &report));
    CHECK(vertex_is_marked(vertices[0]));
    CHECK(morph_buffer_state().stats().steady_frames_preserved == 1u);
}

// ---------------------------------------------------------------------------
// MorphMaterialFallback: process-wide state and flag (Morph.h)
// ---------------------------------------------------------------------------

TEST_CASE(morph_material_fallback_global_default_off_and_identity) {
    GlobalRestore restore;
    CHECK(!restore.fallback_enabled); // fresh process: opt-in starts off
    CHECK(&morph_material_fallback_state() == &morph_material_fallback_state());
    CHECK(&morph_material_fallback_enabled_flag() == &morph_material_fallback_enabled_flag());
    CHECK(!is_morph_material_fallback_enabled());
    CHECK(!morph_material_fallback_enabled_flag());

    set_morph_material_fallback_enabled(true);
    set_morph_material_fallback_enabled(true);
    CHECK(is_morph_material_fallback_enabled());
    CHECK(morph_material_fallback_enabled_flag());
    set_morph_material_fallback_enabled(false);
    set_morph_material_fallback_enabled(false);
    CHECK(!is_morph_material_fallback_enabled());
    morph_material_fallback_enabled_flag() = true;
    CHECK(is_morph_material_fallback_enabled());
    morph_material_fallback_enabled_flag() = false;
    CHECK(!is_morph_material_fallback_enabled());
}

TEST_CASE(morph_material_fallback_global_state_fresh_passthrough) {
    GlobalRestore restore;
    MorphMaterialFallback& state = morph_material_fallback_state();
    CHECK(state.complete());
    CHECK(fallback_stats_all_zero(state.stats()));

    // Never configured/begun in C++: nothing is pending, so resolve is a
    // passthrough and the section overload has no tracked sections.
    CHECK(state.resolve("mat_skin") == "mat_skin");
    CHECK(state.resolve("").empty());
    CHECK(state.resolve(0u) == std::string_view{});
    CHECK(state.resolve(std::numeric_limits<u32>::max()) == std::string_view{});

    state.update(); // empty pending set: no-op
    CHECK(state.complete());
    CHECK(fallback_stats_all_zero(state.stats()));
}

// ---------------------------------------------------------------------------
// MorphMaterialFallback: local instance inline contract
// ---------------------------------------------------------------------------

TEST_CASE(morph_material_fallback_local_fresh_inline_contract) {
    MorphMaterialFallback state;
    CHECK(state.complete());
    CHECK(fallback_stats_all_zero(state.stats()));
    CHECK(&state.stats() == &state.stats());

    CHECK(state.resolve("anything") == "anything");
    CHECK(state.resolve("").empty());
    CHECK(state.resolve(0u) == std::string_view{});
    CHECK(state.resolve(1u) == std::string_view{});
    CHECK(state.resolve(std::numeric_limits<u32>::max()) == std::string_view{});

    state.update();
    state.update();
    CHECK(state.complete());
    CHECK(fallback_stats_all_zero(state.stats()));
}

TEST_CASE(morph_material_fallback_local_instances_independent) {
    MorphMaterialFallback first;
    MorphMaterialFallback second;
    CHECK(&first != &second);
    CHECK(first.resolve("mat_rigid") == "mat_rigid");
    first.update();
    CHECK(second.complete());
    CHECK(fallback_stats_all_zero(second.stats()));

    // Copying (as the existing make_state() returning by value relies on)
    // carries no pending state in the fresh case and stays independent.
    MorphMaterialFallback copy = first;
    CHECK(copy.complete());
    CHECK(copy.resolve("mat_rigid") == "mat_rigid");
    CHECK(fallback_stats_all_zero(copy.stats()));
    CHECK(fallback_stats_all_zero(first.stats()));
}
