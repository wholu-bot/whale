// Edge removal and pin-validity contracts of AnimGraphDocument that the main
// anim-graph suite never exercised:
//
//   disconnect_input(to, pin)        AnimGraphDocument.h:181
//   disconnect(from, to, pin)        AnimGraphDocument.h:182
//   is_valid_pin(pin, kind)          AnimGraphDocument.h:227
//   has_pose_output(kind)            AnimGraphDocument.h:228
//
// Oracles are derived from the header, not from the implementation tables:
// the header states that `to_pin` names a destination input ("Base", "Layer",
// "Pose" for the Output node) and that from-pins are always the node's "Pose"
// output (AnimGraphDocument.h:125-126), and connect()'s contract is that the
// target input is replaced and refused edges are left untouched
// (AnimGraphDocument.h:177-190). The hand-written pin sets below match the
// wires already used by test_anim_graph.cpp (Layered: Base/Layer, Additive:
// Base/Additive, Output: Pose) plus the source-node kinds, which accept no
// input at all. A consistency property additionally pins is_valid_pin /
// has_pose_output against the already-covered anim_node_pins() table.

#include "whale/editor/AnimGraphDocument.h"
#include "test_framework.h"

#include <array>
#include <string_view>

using namespace whale;
using namespace whale::editor;

namespace {

bool has_output_pin(AnimNodeKind kind) {
    for (const AnimPinInfo& pin : anim_node_pins(kind)) {
        if (!pin.input) {
            return true;
        }
    }
    return false;
}

struct PinCase {
    AnimNodeKind kind;
    std::array<std::string_view, 2> valid;
    usize valid_count;
};

// Hand-derived valid input pins per kind. Source kinds (Clip, Sequence,
// Blend1D, StateMachine) have no inputs; they only produce a pose.
constexpr std::array<PinCase, 7> kPinCases = {{
    {AnimNodeKind::Clip, {}, 0},
    {AnimNodeKind::Sequence, {}, 0},
    {AnimNodeKind::Blend1D, {}, 0},
    {AnimNodeKind::StateMachine, {}, 0},
    {AnimNodeKind::Layered, {"Base", "Layer"}, 2},
    {AnimNodeKind::Additive, {"Base", "Additive"}, 2},
    {AnimNodeKind::Output, {"Pose", ""}, 1},
}};

constexpr std::array<std::string_view, 8> kAllKindsPinProbes = {
    "Base", "Layer", "Additive", "Pose", "", "base", "Base ", "NoSuchPin"};

} // namespace

TEST_CASE(editor_anim_graph_disconnect_input_removes_only_matching_pin) {
    AnimGraphDocument document = AnimGraphDocument::make_empty();
    const u64 clip_a = document.add_node(AnimNodeKind::Clip, 0.0f, 0.0f);
    const u64 clip_b = document.add_node(AnimNodeKind::Clip, 0.0f, 200.0f);
    const u64 layered = document.add_node(AnimNodeKind::Layered, 200.0f, 0.0f);
    const u64 output = document.output_node();
    REQUIRE(document.connect(clip_a, layered, "Base"));
    REQUIRE(document.connect(clip_b, layered, "Layer"));
    REQUIRE(document.connect(layered, output, "Pose"));
    REQUIRE(document.edges().size() == 3);

    // Only the named input's edge is removed; sibling pins keep their wires.
    CHECK(document.disconnect_input(layered, "Base"));
    CHECK(document.input_source(layered, "Base") == 0);
    CHECK(document.input_edge(layered, "Base") == nullptr);
    CHECK(document.input_source(layered, "Layer") == clip_b);
    CHECK(document.input_source(output, "Pose") == layered);
    CHECK(document.edges().size() == 2);

    // Removal is reported truthfully: a repeat, an unknown pin and an unknown
    // node all report false and change nothing.
    CHECK(!document.disconnect_input(layered, "Base"));
    CHECK(!document.disconnect_input(layered, "NoSuchPin"));
    CHECK(!document.disconnect_input(9999, "Base"));
    CHECK(document.edges().size() == 2);

    // The freed input can be rewired afterwards.
    CHECK(document.connect(clip_a, layered, "Base"));
    CHECK(document.input_source(layered, "Base") == clip_a);

    // Removing the Output node's "Pose" input leaves the rest of the graph.
    CHECK(document.disconnect_input(output, "Pose"));
    CHECK(document.input_source(output, "Pose") == 0);
    CHECK(document.input_source(layered, "Base") == clip_a);
    CHECK(document.input_source(layered, "Layer") == clip_b);
    CHECK(document.edges().size() == 2);

    // With the opt-in single-consumer gate on, disconnecting the only wire of a
    // source frees it to feed a different input.
    AnimGraphDocument gated = AnimGraphDocument::make_empty();
    const u64 gated_clip = gated.add_node(AnimNodeKind::Clip, 0.0f, 0.0f);
    const u64 gated_layered = gated.add_node(AnimNodeKind::Layered, 200.0f, 0.0f);
    REQUIRE(gated.connect(gated_clip, gated_layered, "Base"));
    gated.set_single_consumer_validation(true);
    CHECK(!gated.can_connect(gated_clip, gated.output_node(), "Pose"));
    REQUIRE(gated.disconnect_input(gated_layered, "Base"));
    CHECK(gated.connect(gated_clip, gated.output_node(), "Pose"));
    CHECK(gated.input_source(gated.output_node(), "Pose") == gated_clip);
}

TEST_CASE(editor_anim_graph_disconnect_requires_exact_triple) {
    AnimGraphDocument document = AnimGraphDocument::make_empty();
    const u64 clip_a = document.add_node(AnimNodeKind::Clip, 0.0f, 0.0f);
    const u64 clip_b = document.add_node(AnimNodeKind::Clip, 0.0f, 200.0f);
    const u64 layered = document.add_node(AnimNodeKind::Layered, 200.0f, 0.0f);
    const u64 output = document.output_node();
    REQUIRE(document.connect(clip_a, layered, "Base"));
    REQUIRE(document.connect(clip_a, layered, "Layer"));
    REQUIRE(document.connect(layered, output, "Pose"));
    REQUIRE(document.edges().size() == 3);

    // Wrong source, wrong pin ("Pose" is Layered's output, not an input) and
    // wrong target must all refuse and leave every edge in place.
    CHECK(!document.disconnect(clip_b, layered, "Base"));
    CHECK(!document.disconnect(clip_a, layered, "Pose"));
    CHECK(!document.disconnect(clip_a, output, "Pose"));
    CHECK(!document.disconnect(9999, layered, "Base"));
    CHECK(document.edges().size() == 3);
    CHECK(document.input_source(layered, "Base") == clip_a);
    CHECK(document.input_source(layered, "Layer") == clip_a);

    // The exact (from, to, pin) triple removes only that edge.
    CHECK(document.disconnect(clip_a, layered, "Base"));
    CHECK(document.input_source(layered, "Base") == 0);
    CHECK(document.input_source(layered, "Layer") == clip_a);
    CHECK(document.input_source(output, "Pose") == layered);
    CHECK(document.edges().size() == 2);
    CHECK(!document.disconnect(clip_a, layered, "Base"));

    CHECK(document.disconnect(clip_a, layered, "Layer"));
    CHECK(document.edges().size() == 1);
    CHECK(document.input_source(output, "Pose") == layered);
}

TEST_CASE(editor_anim_graph_is_valid_pin_matches_authored_inputs) {
    for (const PinCase& pin_case : kPinCases) {
        for (usize index = 0; index < pin_case.valid_count; ++index) {
            CHECK(AnimGraphDocument::is_valid_pin(pin_case.valid[index], pin_case.kind));
        }
        // Every other probe name — including other kinds' valid pins, the
        // kind's own output pin, wrong case and trailing whitespace — is not
        // a valid input for this kind.
        for (const std::string_view probe : kAllKindsPinProbes) {
            bool expected = false;
            for (usize index = 0; index < pin_case.valid_count; ++index) {
                expected = expected || pin_case.valid[index] == probe;
            }
            CHECK(AnimGraphDocument::is_valid_pin(probe, pin_case.kind) == expected);
        }
        // Consistency with the pin table: a pin is a valid destination iff
        // anim_node_pins() lists it as an input pin of this kind.
        for (const AnimPinInfo& pin : anim_node_pins(pin_case.kind)) {
            CHECK(AnimGraphDocument::is_valid_pin(pin.name, pin_case.kind) == pin.input);
        }
    }

    // Behavioural consequence: "Pose" cannot be wired into a Layered node
    // (it is Layered's output), while the Output node accepts only "Pose".
    AnimGraphDocument document = AnimGraphDocument::make_empty();
    const u64 clip = document.add_node(AnimNodeKind::Clip, 0.0f, 0.0f);
    const u64 layered = document.add_node(AnimNodeKind::Layered, 200.0f, 0.0f);
    CHECK(!document.connect(clip, layered, "Pose"));
    CHECK(!document.connect(clip, document.output_node(), "Base"));
    CHECK(document.edges().empty());
    CHECK(document.connect(clip, document.output_node(), "Pose"));
}

TEST_CASE(editor_anim_graph_has_pose_output_only_output_is_sink) {
    // Every authoring kind produces a pose except the root Output, which
    // only consumes one.
    CHECK(AnimGraphDocument::has_pose_output(AnimNodeKind::Clip));
    CHECK(AnimGraphDocument::has_pose_output(AnimNodeKind::Sequence));
    CHECK(AnimGraphDocument::has_pose_output(AnimNodeKind::Blend1D));
    CHECK(AnimGraphDocument::has_pose_output(AnimNodeKind::Layered));
    CHECK(AnimGraphDocument::has_pose_output(AnimNodeKind::Additive));
    CHECK(AnimGraphDocument::has_pose_output(AnimNodeKind::StateMachine));
    CHECK(!AnimGraphDocument::has_pose_output(AnimNodeKind::Output));

    // Consistency: has_pose_output(kind) iff the kind's pin table carries a
    // non-input (output) pin.
    for (const PinCase& pin_case : kPinCases) {
        CHECK(AnimGraphDocument::has_pose_output(pin_case.kind) ==
              has_output_pin(pin_case.kind));
    }

    // Behavioural consequence: the Output node cannot be a wire source, and
    // the refused connection leaves the graph untouched.
    AnimGraphDocument document = AnimGraphDocument::make_empty();
    const u64 layered = document.add_node(AnimNodeKind::Layered, 200.0f, 0.0f);
    const u64 output = document.output_node();
    CHECK(!document.connect(output, layered, "Base"));
    CHECK(document.edges().empty());
    CHECK(document.connect(layered, output, "Pose"));
    CHECK(document.input_source(output, "Pose") == layered);
}
