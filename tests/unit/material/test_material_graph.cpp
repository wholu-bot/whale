#include "whale/material/MaterialGraph.h"
#include "test_framework.h"

#include <string>
#include <vector>

using namespace whale;
using namespace whale::material;

// The shared framework intentionally exposes only CHECK/REQUIRE; negative checks read better here.
#define CHECK_FALSE(expression) CHECK(!(expression))

namespace {

NodeId add_constant(MaterialGraph& graph, NodeId id, Vec4 value, ValueType type = ValueType::Vector4) {
    const NodeId node = graph.add_node(NodeKind::Constant, id);
    if (Node* entry = graph.find_node(node); entry != nullptr) {
        entry->value = value;
        entry->value_type = type;
    }
    return node;
}

} // namespace

TEST_CASE(material_graph_node_ids_and_pins_are_stable) {
    MaterialGraph graph;
    const NodeId constant = add_constant(graph, 7, Vec4{1.0f, 0.5f, 0.25f, 1.0f}, ValueType::Vector4);
    REQUIRE(constant == 7);
    CHECK(graph.find_node(7) != nullptr);
    CHECK(graph.find_node(8) == nullptr);

    // Pin identity is derived from the node id and the input index, not from insertion order.
    CHECK(make_pin_id(7, 0) == 57);
    CHECK(make_pin_id(7, 1) == 58);
    CHECK(pin_node(make_pin_id(7, 3)) == 7);
    CHECK(pin_index(make_pin_id(7, 3)) == 3);

    CHECK(graph.add_node(NodeKind::Constant, 7) == kInvalidNode);
    CHECK(graph.add_node(NodeKind::Count, 9) == kInvalidNode);
}

TEST_CASE(material_graph_auto_ids_skip_explicit_ids) {
    MaterialGraph graph;
    CHECK(graph.add_node(NodeKind::Constant, 4) == 4);
    const NodeId auto_id = graph.add_node(NodeKind::Constant);
    CHECK(auto_id == 5);
    const NodeId next = graph.add_node(NodeKind::Constant);
    CHECK(next == 6);
}

TEST_CASE(material_graph_connect_replaces_the_existing_edge) {
    MaterialGraph graph;
    const NodeId a = add_constant(graph, 1, Vec4{1.0f, 0.0f, 0.0f, 0.0f});
    const NodeId b = add_constant(graph, 2, Vec4{0.0f, 1.0f, 0.0f, 0.0f});
    const NodeId multiply = graph.add_node(NodeKind::Multiply, 3);
    REQUIRE(multiply == 3);

    CHECK(graph.connect(a, multiply, "a"));
    CHECK(graph.connect(b, multiply, "a"));
    const Edge* edge = graph.input_edge(multiply, "a");
    REQUIRE(edge != nullptr);
    CHECK(edge->from == b);
    CHECK(graph.edges().size() == 1);

    CHECK(graph.connect(a, multiply, "b"));
    CHECK(graph.edges().size() == 2);

    CHECK_FALSE(graph.connect(a, multiply, "not_an_input"));
    CHECK_FALSE(graph.connect(999, multiply, "a"));
    CHECK_FALSE(graph.connect(a, 999, "a"));
    CHECK_FALSE(graph.connect(a, a, "x"));
}

TEST_CASE(material_graph_disconnect_and_remove_drop_edges_and_outputs) {
    MaterialGraph graph;
    const NodeId a = add_constant(graph, 1, Vec4{1.0f, 0.0f, 0.0f, 1.0f});
    const NodeId multiply = graph.add_node(NodeKind::Multiply, 2);
    graph.connect(a, multiply, "a");
    graph.connect(a, multiply, "b");
    CHECK(graph.disconnect(multiply, "a"));
    CHECK(graph.input_edge(multiply, "a") == nullptr);
    CHECK(graph.edges().size() == 1);

    CHECK(graph.set_output(MaterialProperty::BaseColor, a));
    CHECK(graph.output(MaterialProperty::BaseColor).connected());
    CHECK(graph.remove_node(a));
    CHECK_FALSE(graph.output(MaterialProperty::BaseColor).connected());
    CHECK(graph.edges().empty());
    CHECK_FALSE(graph.remove_node(a));
}

TEST_CASE(material_graph_hash_ignores_insertion_order) {
    MaterialGraph first;
    const NodeId a1 = add_constant(first, 1, Vec4{0.5f, 0.25f, 0.125f, 1.0f});
    const NodeId b1 = first.add_node(NodeKind::Multiply, 2);
    first.connect(a1, b1, "a");
    first.connect(a1, b1, "b");
    first.set_output(MaterialProperty::BaseColor, b1);
    const u64 hash_a = first.graph_hash();

    MaterialGraph second;
    const NodeId b2 = second.add_node(NodeKind::Multiply, 2);
    const NodeId a2 = add_constant(second, 1, Vec4{0.5f, 0.25f, 0.125f, 1.0f});
    // Insert the second edge before the first: both orderings describe the same graph.
    second.connect(a2, b2, "b");
    second.connect(a2, b2, "a");
    second.set_output(MaterialProperty::BaseColor, b2);
    CHECK(second.graph_hash() == hash_a);

    second.find_node(1)->value.x = 0.75f;
    CHECK(second.graph_hash() != hash_a);
}

TEST_CASE(material_graph_value_types_promote_only_numerically) {
    CHECK(can_promote(ValueType::Scalar, ValueType::Vector3));
    CHECK(can_promote(ValueType::Vector2, ValueType::Vector4));
    CHECK(can_promote(ValueType::Vector4, ValueType::Scalar));
    CHECK_FALSE(can_promote(ValueType::Texture, ValueType::Vector4));
    CHECK_FALSE(can_promote(ValueType::Bool, ValueType::Scalar));
    CHECK(promote_numeric(ValueType::Scalar, ValueType::Vector2) == ValueType::Vector2);
    CHECK(promote_numeric(ValueType::Vector3, ValueType::Vector4) == ValueType::Vector4);
    CHECK(promote_numeric(ValueType::Texture, ValueType::Vector4) == ValueType::Invalid);
}

TEST_CASE(material_graph_property_names_round_trip) {
    for (u32 index = 0; index < kMaterialPropertyCount; ++index) {
        const auto property = static_cast<MaterialProperty>(index);
        const std::string name = property_name(property);
        MaterialProperty parsed = MaterialProperty::BaseColor;
        CHECK(parse_property(name, parsed));
        CHECK(parsed == property);
    }
    MaterialProperty parsed = MaterialProperty::BaseColor;
    CHECK_FALSE(parse_property("not_a_property", parsed));
}

TEST_CASE(material_graph_masks_map_to_component_types) {
    ComponentMask mask = ComponentMask::RGBA;
    CHECK(parse_mask("rgb", mask));
    CHECK(mask == ComponentMask::RGB);
    CHECK(mask_component_count(mask) == 3);
    CHECK(mask_value_type(mask) == ValueType::Vector3);
    CHECK(parse_mask("gb", mask));
    CHECK(mask == ComponentMask::GB);
    CHECK_FALSE(parse_mask("xyz", mask));
    CHECK(std::string(mask_name(ComponentMask::RG)) == "rg");
}

// The node-kind tables are the graph schema the compiler walks: an input count past
// kMaxNodeInputs, a duplicated input/kind name, or a name that node_input_index cannot
// resolve back would silently break connect()/compile() for every graph using that kind.
TEST_CASE(material_graph_node_kind_schema_is_consistent_for_every_kind) {
    std::vector<std::string> kind_names;
    for (u32 index = 0; index < kNodeKindCount; ++index) {
        const auto kind = static_cast<NodeKind>(index);
        const NodeKindInfo info = node_kind_info(kind);
        REQUIRE(info.name != nullptr);
        CHECK(info.name[0] != '\0');
        CHECK(std::string(info.name) == node_kind_name(kind));
        CHECK(node_input_count(kind) == info.input_count);
        CHECK(info.input_count <= kMaxNodeInputs);
        for (const std::string& seen : kind_names) {
            CHECK(seen != info.name);
        }
        kind_names.emplace_back(info.name);

        for (u32 input = 0; input < info.input_count; ++input) {
            const InputSpec* spec = node_input(kind, input);
            REQUIRE(spec != nullptr);
            CHECK(spec->name[0] != '\0');
            CHECK(spec->required);
            CHECK(node_input_index(kind, spec->name) == input);
            for (u32 earlier = 0; earlier < input; ++earlier) {
                CHECK(std::string(node_input(kind, earlier)->name) != spec->name);
            }
        }
        // One past the last input is out of range, and unknown names hit the sentinel
        // the header promises ("kMaxNodeInputs when the kind has no such input").
        CHECK(node_input(kind, info.input_count) == nullptr);
        CHECK(node_input_index(kind, "__no_such_input__") == kMaxNodeInputs);
        CHECK(node_input_index(kind, "") == kMaxNodeInputs);
    }

    // Kinds with no pins at all.
    for (const NodeKind kind : {NodeKind::Constant, NodeKind::ScalarParameter,
                                NodeKind::VectorParameter, NodeKind::TextureParameter,
                                NodeKind::CollectionScalarParameter,
                                NodeKind::CollectionVectorParameter, NodeKind::UV,
                                NodeKind::VertexColor, NodeKind::WorldNormal,
                                NodeKind::WorldPosition, NodeKind::Closure}) {
        CHECK(node_input_count(kind) == 0);
        CHECK(node_input(kind, 0) == nullptr);
    }
    CHECK(node_input_count(NodeKind::Lerp) == 3);
    CHECK(node_input_count(NodeKind::Clamp) == 3);
    CHECK(node_input_count(NodeKind::TextureSample) == 2);
    CHECK(std::string(node_kind_name(NodeKind::Add)) == "Add");
    CHECK(std::string(node_kind_name(NodeKind::TextureSample)) == "TextureSample");
    CHECK(std::string(node_kind_name(NodeKind::Closure)) == "Closure");

    // Typed pins keep their declared type; Invalid means "any numeric value" (InputSpec).
    CHECK(node_input(NodeKind::TextureSample, 0)->type == ValueType::Vector2);
    CHECK(node_input(NodeKind::TextureSample, 1)->type == ValueType::Texture);
    CHECK(node_input(NodeKind::Cross, 0)->type == ValueType::Vector3);
    CHECK(node_input(NodeKind::Cross, 1)->type == ValueType::Vector3);
    CHECK(node_input(NodeKind::Fresnel, 0)->type == ValueType::Vector3);
    CHECK(std::string(node_input(NodeKind::Fresnel, 0)->name) == "normal");
    CHECK(node_input(NodeKind::Add, 0)->type == ValueType::Invalid);
    CHECK(node_input(NodeKind::Lerp, 2)->type == ValueType::Invalid);
    CHECK(std::string(node_input(NodeKind::Lerp, 2)->name) == "t");
    CHECK(std::string(node_input(NodeKind::StaticSwitch, 0)->name) == "true_value");
    CHECK(std::string(node_input(NodeKind::StaticSwitch, 1)->name) == "false_value");
    CHECK(node_input_index(NodeKind::Clamp, "min") == 1);
    CHECK(node_input_index(NodeKind::Clamp, "max") == 2);

    // Fixed output types; Invalid means the output depends on the resolved inputs.
    CHECK(node_kind_info(NodeKind::Dot).output == ValueType::Scalar);
    CHECK(node_kind_info(NodeKind::Fresnel).output == ValueType::Scalar);
    CHECK(node_kind_info(NodeKind::ScalarParameter).output == ValueType::Scalar);
    CHECK(node_kind_info(NodeKind::CollectionScalarParameter).output == ValueType::Scalar);
    CHECK(node_kind_info(NodeKind::UV).output == ValueType::Vector2);
    CHECK(node_kind_info(NodeKind::TextureParameter).output == ValueType::Texture);
    CHECK(node_kind_info(NodeKind::CollectionVectorParameter).output == ValueType::Vector4);
    CHECK(node_kind_info(NodeKind::TextureSample).output == ValueType::Vector4);
    CHECK(node_kind_info(NodeKind::VertexColor).output == ValueType::Vector4);
    CHECK(node_kind_info(NodeKind::Cross).output == ValueType::Vector3);
    CHECK(node_kind_info(NodeKind::WorldNormal).output == ValueType::Vector3);
    CHECK(node_kind_info(NodeKind::WorldPosition).output == ValueType::Vector3);
    CHECK(node_kind_info(NodeKind::Add).output == ValueType::Invalid);
    CHECK(node_kind_info(NodeKind::Constant).output == ValueType::Invalid);
    CHECK(node_kind_info(NodeKind::Closure).output == ValueType::Invalid);
}

TEST_CASE(material_graph_invalid_node_kinds_are_inert) {
    for (const NodeKind kind :
         {NodeKind::Count, static_cast<NodeKind>(200), static_cast<NodeKind>(0xFF)}) {
        const NodeKindInfo info = node_kind_info(kind);
        CHECK(std::string(info.name) == "Invalid");
        CHECK(std::string(node_kind_name(kind)) == "Invalid");
        CHECK(info.output == ValueType::Invalid);
        CHECK(info.inputs == nullptr);
        CHECK(info.input_count == 0);
        CHECK(node_input_count(kind) == 0);
        CHECK(node_input(kind, 0) == nullptr);
        CHECK(node_input_index(kind, "a") == kMaxNodeInputs);
        CHECK(node_input_index(kind, "") == kMaxNodeInputs);
    }
}

// property_type feeds the compiler's output check, which only ever distinguishes a
// vector3 expectation from a scalar one; anything else would be misreported there.
TEST_CASE(material_graph_property_types_match_surface_outputs) {
    CHECK(property_type(MaterialProperty::BaseColor) == ValueType::Vector3);
    CHECK(property_type(MaterialProperty::Metallic) == ValueType::Scalar);
    CHECK(property_type(MaterialProperty::Roughness) == ValueType::Scalar);
    CHECK(property_type(MaterialProperty::Normal) == ValueType::Vector3);
    CHECK(property_type(MaterialProperty::Emissive) == ValueType::Vector3);
    CHECK(property_type(MaterialProperty::Opacity) == ValueType::Scalar);
    CHECK(property_type(MaterialProperty::AmbientOcclusion) == ValueType::Scalar);
    CHECK(property_type(MaterialProperty::WorldPositionOffset) == ValueType::Vector3);

    for (u32 index = 0; index < kMaterialPropertyCount; ++index) {
        const ValueType type = property_type(static_cast<MaterialProperty>(index));
        CHECK(type == ValueType::Vector3 || type == ValueType::Scalar);
    }
    CHECK(property_type(MaterialProperty::Count) == ValueType::Invalid);
    CHECK(property_type(static_cast<MaterialProperty>(200)) == ValueType::Invalid);
}

// connect_pin (MaterialGraph.h:261, MaterialGraph.cpp:278-291) stores one edge keyed by the
// destination pin: connecting a second producer to the same pin replaces the first instead of
// stacking, while other pins keep their own producer. The stored edge carries from_output 0
// (a node has a single output; header comment on connect()).
TEST_CASE(material_graph_connect_pin_stores_edge_and_replaces_existing_producer) {
    MaterialGraph graph;
    const NodeId a = add_constant(graph, 1, Vec4{1.0f, 0.0f, 0.0f, 0.0f});
    const NodeId b = add_constant(graph, 2, Vec4{0.0f, 1.0f, 0.0f, 0.0f});
    const NodeId multiply = graph.add_node(NodeKind::Multiply, 3);
    const NodeId add = graph.add_node(NodeKind::Add, 4);
    REQUIRE(multiply == 3);
    REQUIRE(add == 4);

    const PinId pin_a = make_pin_id(multiply, 0);
    const PinId pin_b = make_pin_id(multiply, 1);
    CHECK(graph.connect_pin(a, pin_a));
    REQUIRE(graph.edges().size() == 1);
    const Edge* edge = graph.input_edge(pin_a);
    REQUIRE(edge != nullptr);
    CHECK(edge->from == a);
    CHECK(edge->from_output == 0);
    CHECK(edge->to == multiply);
    CHECK(edge->to_pin == pin_a);
    CHECK(edge->valid());
    // Pin index 0 is the named "a" input: both lookups describe the same edge.
    const Edge* by_name = graph.input_edge(multiply, "a");
    REQUIRE(by_name != nullptr);
    CHECK(by_name->from == a);
    CHECK(by_name->to_pin == pin_a);

    // Reconnecting the same pin replaces its producer; the edge count does not grow.
    CHECK(graph.connect_pin(b, pin_a));
    CHECK(graph.edges().size() == 1);
    edge = graph.input_edge(pin_a);
    REQUIRE(edge != nullptr);
    CHECK(edge->from == b);

    // Reconnecting the identical producer is idempotent.
    CHECK(graph.connect_pin(b, pin_a));
    CHECK(graph.edges().size() == 1);
    CHECK(graph.input_edge(pin_a)->from == b);

    // A different pin holds its own edge alongside the first.
    CHECK(graph.connect_pin(a, pin_b));
    CHECK(graph.edges().size() == 2);
    CHECK(graph.input_edge(pin_a)->from == b);
    CHECK(graph.input_edge(pin_b)->from == a);
    CHECK(graph.input_edge(multiply, "b")->from == a);

    // A node that itself has inputs can still be a producer (chaining), and the graph layer
    // stores even a self-edge: cycle and type rejection belong to the compiler, which already
    // reports cycles built through connect() (test_material_compiler.cpp).
    CHECK(graph.connect_pin(multiply, make_pin_id(add, 0)));
    CHECK(graph.edges().size() == 3);
    CHECK(graph.input_edge(make_pin_id(add, 0))->from == multiply);
    CHECK(graph.connect_pin(multiply, pin_b));
    CHECK(graph.edges().size() == 3);
    CHECK(graph.input_edge(pin_b)->from == multiply);
    CHECK(graph.input_edge(pin_b)->to == multiply);
}

// connect_pin returns false for an unknown/invalid source, an unknown target node, the invalid
// pin, and a pin index past the target kind's inputs (MaterialGraph.cpp:280-287) — and a
// rejection must not disturb the edge already stored on the pin, because validation precedes
// the disconnect/replace step.
TEST_CASE(material_graph_connect_pin_rejects_invalid_source_target_and_index_without_mutating) {
    MaterialGraph graph;
    const NodeId a = add_constant(graph, 1, Vec4{1.0f, 0.0f, 0.0f, 0.0f});
    const NodeId multiply = graph.add_node(NodeKind::Multiply, 2);
    REQUIRE(multiply == 2);
    const PinId pin_a = make_pin_id(multiply, 0);
    REQUIRE(graph.connect_pin(a, pin_a));

    CHECK_FALSE(graph.connect_pin(kInvalidNode, pin_a));
    CHECK_FALSE(graph.connect_pin(999, pin_a));
    CHECK_FALSE(graph.connect_pin(a, kInvalidPin));
    CHECK_FALSE(graph.connect_pin(a, make_pin_id(kInvalidNode, 0)));
    CHECK_FALSE(graph.connect_pin(a, make_pin_id(999, 0)));
    CHECK_FALSE(graph.connect_pin(999, make_pin_id(999, 0)));
    // Multiply has two inputs (indices 0 and 1); 2 and 7 are past the end.
    CHECK_FALSE(graph.connect_pin(a, make_pin_id(multiply, 2)));
    CHECK_FALSE(graph.connect_pin(a, make_pin_id(multiply, 7)));

    // Nothing was replaced or dropped by the rejected calls above.
    CHECK(graph.edges().size() == 1);
    const Edge* edge = graph.input_edge(pin_a);
    REQUIRE(edge != nullptr);
    CHECK(edge->from == a);
    CHECK(edge->to == multiply);
    CHECK(graph.input_edge(make_pin_id(multiply, 2)) == nullptr);

    // An empty graph rejects every pin, and stays empty.
    MaterialGraph empty;
    CHECK_FALSE(empty.connect_pin(1, make_pin_id(1, 0)));
    CHECK_FALSE(empty.connect_pin(kInvalidNode, kInvalidPin));
    CHECK(empty.edges().empty());
}

// The valid pin indices are exactly 0..node_input_count(kind)-1 for the target kind
// (MaterialGraph.cpp:284-287): the last declared input connects, the next index does not, and
// kinds with no inputs (Constant, UV, Closure) accept no pin at all. connect_pin performs no
// type check — a Constant feeding TextureSample's Texture pin, or Fresnel's Vector3 pin, is
// stored here and left for the compiler to judge.
TEST_CASE(material_graph_connect_pin_respects_each_kinds_input_count) {
    MaterialGraph graph;
    const NodeId source = add_constant(graph, 1, Vec4{1.0f, 1.0f, 1.0f, 1.0f});

    const NodeId saturate = graph.add_node(NodeKind::Saturate, 10); // 1 input
    const NodeId multiply = graph.add_node(NodeKind::Multiply, 11); // 2 inputs
    const NodeId lerp = graph.add_node(NodeKind::Lerp, 12);         // 3 inputs
    const NodeId clamp = graph.add_node(NodeKind::Clamp, 13);       // 3 inputs
    const NodeId sample = graph.add_node(NodeKind::TextureSample, 14); // uv, texture
    const NodeId toggle = graph.add_node(NodeKind::StaticSwitch, 15);  // true_value, false_value
    const NodeId fresnel = graph.add_node(NodeKind::Fresnel, 16);      // 1 input (normal)
    const NodeId constant = graph.add_node(NodeKind::Constant, 17);    // 0 inputs
    const NodeId uv = graph.add_node(NodeKind::UV, 18);                // 0 inputs
    const NodeId closure = graph.add_node(NodeKind::Closure, 19);      // 0 inputs

    CHECK(graph.connect_pin(source, make_pin_id(saturate, 0)));
    CHECK_FALSE(graph.connect_pin(source, make_pin_id(saturate, 1)));

    CHECK(graph.connect_pin(source, make_pin_id(multiply, 1)));
    CHECK_FALSE(graph.connect_pin(source, make_pin_id(multiply, 2)));

    CHECK(graph.connect_pin(source, make_pin_id(lerp, 2)));
    CHECK_FALSE(graph.connect_pin(source, make_pin_id(lerp, 3)));

    CHECK(graph.connect_pin(source, make_pin_id(clamp, 2)));
    CHECK_FALSE(graph.connect_pin(source, make_pin_id(clamp, 3)));

    CHECK(graph.connect_pin(source, make_pin_id(sample, 0)));
    CHECK(graph.connect_pin(source, make_pin_id(sample, 1)));
    CHECK_FALSE(graph.connect_pin(source, make_pin_id(sample, 2)));

    CHECK(graph.connect_pin(source, make_pin_id(toggle, 1)));
    CHECK_FALSE(graph.connect_pin(source, make_pin_id(toggle, 2)));

    CHECK(graph.connect_pin(source, make_pin_id(fresnel, 0)));
    CHECK_FALSE(graph.connect_pin(source, make_pin_id(fresnel, 1)));

    for (const NodeId no_inputs : {constant, uv, closure}) {
        CHECK_FALSE(graph.connect_pin(source, make_pin_id(no_inputs, 0)));
        CHECK(graph.input_edge(make_pin_id(no_inputs, 0)) == nullptr);
    }

    // Exactly the eight successful connects above are stored, one per accepted pin.
    CHECK(graph.edges().size() == 8);
    CHECK(graph.input_edge(make_pin_id(saturate, 1)) == nullptr);
    CHECK(graph.input_edge(make_pin_id(multiply, 2)) == nullptr);
    CHECK(graph.input_edge(make_pin_id(lerp, 3)) == nullptr);
    CHECK(graph.input_edge(make_pin_id(clamp, 3)) == nullptr);
    CHECK(graph.input_edge(make_pin_id(sample, 2)) == nullptr);
    CHECK(graph.input_edge(make_pin_id(toggle, 2)) == nullptr);
    CHECK(graph.input_edge(make_pin_id(fresnel, 1)) == nullptr);
    // The rejected connects did not replace the valid edges on the boundary pins.
    CHECK(graph.input_edge(make_pin_id(sample, 1))->from == source);
    CHECK(graph.input_edge(make_pin_id(lerp, 2))->from == source);
}

// clear_output (MaterialGraph.h:268, MaterialGraph.cpp:341-345) resets exactly the named
// property's OutputConnection to the disconnected default: other properties, the nodes, and
// the edges feeding an output node are untouched. Clearing an empty property, and clearing an
// out-of-range property (Count or beyond), are no-ops rather than writes past the array.
TEST_CASE(material_graph_clear_output_clears_only_the_named_property) {
    MaterialGraph graph;
    const NodeId a = add_constant(graph, 1, Vec4{1.0f, 0.0f, 0.0f, 1.0f});
    const NodeId b = add_constant(graph, 2, Vec4{0.0f, 1.0f, 0.0f, 1.0f});
    const NodeId multiply = graph.add_node(NodeKind::Multiply, 3);
    REQUIRE(multiply == 3);
    REQUIRE(graph.connect_pin(a, make_pin_id(multiply, 0)));
    REQUIRE(graph.connect_pin(a, make_pin_id(multiply, 1)));

    REQUIRE(graph.set_output(MaterialProperty::BaseColor, a));
    REQUIRE(graph.set_output(MaterialProperty::Metallic, b));
    REQUIRE(graph.set_output(MaterialProperty::Roughness, multiply));
    REQUIRE(graph.set_output(MaterialProperty::Opacity, a));

    graph.clear_output(MaterialProperty::BaseColor);
    CHECK_FALSE(graph.output(MaterialProperty::BaseColor).connected());
    CHECK(graph.output(MaterialProperty::BaseColor).node == kInvalidNode);
    CHECK(graph.output(MaterialProperty::BaseColor).output == 0);
    // Every other property keeps its producer...
    CHECK(graph.output(MaterialProperty::Metallic).node == b);
    CHECK(graph.output(MaterialProperty::Roughness).node == multiply);
    CHECK(graph.output(MaterialProperty::Opacity).node == a);
    // ...and clearing an output removes neither nodes nor the edges into them.
    CHECK(graph.find_node(a) != nullptr);
    CHECK(graph.find_node(multiply) != nullptr);
    CHECK(graph.edges().size() == 2);
    CHECK(graph.input_edge(multiply, "a")->from == a);
    CHECK(graph.input_edge(multiply, "b")->from == a);

    // Clearing again, and clearing a never-set property, are idempotent no-ops.
    graph.clear_output(MaterialProperty::BaseColor);
    graph.clear_output(MaterialProperty::Emissive);
    CHECK_FALSE(graph.output(MaterialProperty::BaseColor).connected());
    CHECK_FALSE(graph.output(MaterialProperty::Emissive).connected());
    CHECK(graph.output(MaterialProperty::Metallic).node == b);

    // Out-of-range properties clear nothing (the impl guards index < kMaterialPropertyCount).
    graph.clear_output(MaterialProperty::Count);
    graph.clear_output(static_cast<MaterialProperty>(200));
    CHECK(graph.output(MaterialProperty::Metallic).node == b);
    CHECK(graph.output(MaterialProperty::Roughness).node == multiply);
    CHECK(graph.output(MaterialProperty::Opacity).node == a);
    CHECK_FALSE(graph.output(MaterialProperty::Count).connected());
    CHECK_FALSE(graph.output(MaterialProperty::BaseColor).connected());

    // A cleared property can be set again, and clearing it again empties it again.
    CHECK(graph.set_output(MaterialProperty::BaseColor, b));
    CHECK(graph.output(MaterialProperty::BaseColor).node == b);
    graph.clear_output(MaterialProperty::BaseColor);
    CHECK_FALSE(graph.output(MaterialProperty::BaseColor).connected());

    // Per-property isolation across the whole set: fill every property, then clear them one
    // by one, checking after each clear that only that property went disconnected.
    for (u32 index = 0; index < kMaterialPropertyCount; ++index) {
        REQUIRE(graph.set_output(static_cast<MaterialProperty>(index), multiply));
    }
    for (u32 index = 0; index < kMaterialPropertyCount; ++index) {
        graph.clear_output(static_cast<MaterialProperty>(index));
        for (u32 other = 0; other < kMaterialPropertyCount; ++other) {
            const MaterialProperty property = static_cast<MaterialProperty>(other);
            if (other <= index) {
                CHECK_FALSE(graph.output(property).connected());
            } else {
                CHECK(graph.output(property).node == multiply);
            }
        }
    }

    // The companion clear_outputs() empties every property at once, still without touching
    // nodes or edges.
    REQUIRE(graph.set_output(MaterialProperty::BaseColor, a));
    REQUIRE(graph.set_output(MaterialProperty::Normal, multiply));
    graph.clear_outputs();
    for (u32 index = 0; index < kMaterialPropertyCount; ++index) {
        CHECK_FALSE(graph.output(static_cast<MaterialProperty>(index)).connected());
    }
    CHECK(graph.nodes().size() == 3);
    CHECK(graph.edges().size() == 2);
}
