// Stopgap bridge validator: the C++ implementation in MorphBridge.cpp of the
// rules documented in whale/visage/Morph.h and owned by the Rust
// validate_morph_set in engine/animation/src/morph.rs. Every condition below
// mirrors that Rust validator (and its tests): target count bound, empty name,
// name/hash agreement, unique name hash, vertex range inside the set, and
// finite deltas. Error strings are asserted exactly, matching both sides.

#include "test_framework.h"
#include "whale/visage/Morph.h"

#include <limits>
#include <string>
#include <vector>

using namespace whale;
using namespace whale::anim;

namespace {

MorphDelta finite_delta(f32 position_x) {
    MorphDelta delta;
    delta.position = Vec3{position_x, 0.0f, 0.0f};
    delta.normal = Vec3{0.0f, 1.0f, 0.0f};
    return delta;
}

MorphTarget make_target(const std::string& name, u32 vertex_offset,
                        std::vector<MorphDelta> deltas) {
    MorphTarget target;
    target.name = name;
    target.name_hash = hash_name(name);
    target.vertex_offset = vertex_offset;
    target.deltas = std::move(deltas);
    return target;
}

// The Rust oracle's fixture (morph.rs two_target_set): vertex_count 4,
// "jaw_open" at offset 0 with two deltas, "brow_up" at offset 2 with one.
MorphSet two_target_set() {
    MorphSet set;
    set.vertex_count = 4;
    set.targets = {
        make_target("jaw_open", 0, {finite_delta(1.0f), finite_delta(2.0f)}),
        make_target("brow_up", 2, {finite_delta(0.5f)}),
    };
    return set;
}

MorphSet distinct_targets(u32 count) {
    MorphSet set;
    set.vertex_count = 0;
    set.targets.reserve(count);
    for (u32 index = 0; index < count; ++index) {
        set.targets.push_back(make_target("target_" + std::to_string(index), 0, {}));
    }
    return set;
}

} // namespace

TEST_CASE(morph_bridge_empty_set_passes) {
    std::string error = "unset";
    const MorphSet empty{};
    CHECK(validate_morph_set(empty, &error));
    CHECK(error == "unset");

    MorphSet no_targets;
    no_targets.vertex_count = 10;
    CHECK(validate_morph_set(no_targets, &error));
    CHECK(error == "unset");
}

TEST_CASE(morph_bridge_single_valid_target_passes) {
    MorphSet set;
    set.vertex_count = 1;
    set.targets = {make_target("jaw_open", 0, {finite_delta(1.0f)})};

    std::string error = "unset";
    CHECK(validate_morph_set(set, &error));
    CHECK(error == "unset");
}

TEST_CASE(morph_bridge_two_valid_targets_pass) {
    // Mirrors the Rust validate_and_find fixture, which asserts is_ok().
    std::string error = "unset";
    CHECK(validate_morph_set(two_target_set(), &error));
    CHECK(error == "unset");
}

TEST_CASE(morph_bridge_exactly_max_targets_passes) {
    // The bound is strict greater-than: exactly kMorphMaxTargets is valid.
    CHECK(kMorphMaxTargets == 256u);
    std::string error;
    CHECK(validate_morph_set(distinct_targets(kMorphMaxTargets), &error));
}

TEST_CASE(morph_bridge_too_many_targets_fails) {
    std::string error;
    CHECK(!validate_morph_set(distinct_targets(kMorphMaxTargets + 1u), &error));
    CHECK(error == "morph target count exceeds kMorphMaxTargets");
}

TEST_CASE(morph_bridge_count_checked_before_targets) {
    // 257 targets whose names are all empty: the count rule runs first, so the
    // reported reason is the count, not the empty name.
    MorphSet set;
    set.targets.assign(kMorphMaxTargets + 1u, MorphTarget{});

    std::string error;
    CHECK(!validate_morph_set(set, &error));
    CHECK(error == "morph target count exceeds kMorphMaxTargets");
}

TEST_CASE(morph_bridge_empty_name_fails) {
    MorphSet set;
    set.vertex_count = 1;
    MorphTarget target;
    target.name = "";
    target.name_hash = 0; // also a wrong hash; the empty-name rule runs first
    target.deltas = {finite_delta(1.0f)};
    set.targets = {target};

    std::string error;
    CHECK(!validate_morph_set(set, &error));
    CHECK(error == "morph target has an empty name");
}

TEST_CASE(morph_bridge_hash_mismatch_fails) {
    // Mirrors the Rust bad fixture: second target's hash replaced with 12345.
    MorphSet set = two_target_set();
    set.targets[1].name_hash = 12345u;

    std::string error;
    CHECK(!validate_morph_set(set, &error));
    CHECK(error == "morph target name hash does not match its name");

    // The correct hash for the same name passes the same set.
    set.targets[1].name_hash = hash_name(set.targets[1].name);
    CHECK(validate_morph_set(set, &error));
}

TEST_CASE(morph_bridge_duplicate_name_fails) {
    MorphSet set;
    set.vertex_count = 4;
    set.targets = {
        make_target("jaw_open", 0, {finite_delta(1.0f)}),
        make_target("jaw_open", 1, {finite_delta(1.0f)}),
    };

    std::string error;
    CHECK(!validate_morph_set(set, &error));
    CHECK(error == "duplicate morph target name 'jaw_open'");

    // A distinct second name with its own correct hash passes.
    set.targets[1] = make_target("brow_up", 1, {finite_delta(1.0f)});
    CHECK(validate_morph_set(set, &error));
}

TEST_CASE(morph_bridge_vertex_range_exceeds_fails) {
    MorphSet set = two_target_set();
    set.targets[0].vertex_offset = 3; // 3 + 2 deltas = 5 > vertex_count 4

    std::string error;
    CHECK(!validate_morph_set(set, &error));
    CHECK(error == "morph target 'jaw_open' exceeds the vertex range");
}

TEST_CASE(morph_bridge_vertex_range_exact_end_passes) {
    // range_end == vertex_count is inside the set (strict greater-than fails):
    // "brow_up" ends at 2 + 1 = 3, so vertex_count 3 is exactly enough.
    MorphSet set = two_target_set();
    set.vertex_count = 3;

    std::string error;
    CHECK(validate_morph_set(set, &error));

    // One vertex short of that exact end fails.
    set.vertex_count = 2;
    CHECK(!validate_morph_set(set, &error));
    CHECK(error == "morph target 'brow_up' exceeds the vertex range");
}

TEST_CASE(morph_bridge_vertex_range_with_no_deltas) {
    MorphSet set;
    set.vertex_count = 4;
    set.targets = {make_target("jaw_open", 4, {})};
    CHECK(validate_morph_set(set));

    // An offset past the end fails even with no deltas: range_end is the offset.
    set.targets[0].vertex_offset = 5;
    std::string error;
    CHECK(!validate_morph_set(set, &error));
    CHECK(error == "morph target 'jaw_open' exceeds the vertex range");
}

TEST_CASE(morph_bridge_non_finite_delta_fails) {
    const f32 nan = std::numeric_limits<f32>::quiet_NaN();
    const f32 inf = std::numeric_limits<f32>::infinity();

    // Non-finite position in the first target.
    MorphSet set = two_target_set();
    set.targets[0].deltas[1].position.x = nan;
    std::string error;
    CHECK(!validate_morph_set(set, &error));
    CHECK(error == "morph target 'jaw_open' contains a non-finite delta");

    // Non-finite normal in the second target is reported against that target.
    set = two_target_set();
    set.targets[1].deltas[0].normal.y = inf;
    CHECK(!validate_morph_set(set, &error));
    CHECK(error == "morph target 'brow_up' contains a non-finite delta");

    // Non-finite tangent is checked too (morph_delta_finite covers all three).
    set = two_target_set();
    set.targets[0].deltas[0].tangent.z = -inf;
    CHECK(!validate_morph_set(set, &error));
    CHECK(error == "morph target 'jaw_open' contains a non-finite delta");

    // Large but finite values pass: the rule is finiteness, not magnitude.
    set = two_target_set();
    set.targets[0].deltas[0].position.x = 1.0e30f;
    CHECK(validate_morph_set(set, &error));
}

TEST_CASE(morph_bridge_null_error_out_param) {
    // A null error pointer (and the default argument) must not change the
    // verdict or crash, on either outcome.
    CHECK(validate_morph_set(two_target_set(), nullptr));
    CHECK(validate_morph_set(two_target_set()));

    MorphSet bad = two_target_set();
    bad.targets[1].name_hash = 12345u;
    CHECK(!validate_morph_set(bad, nullptr));
    CHECK(!validate_morph_set(bad));
}
