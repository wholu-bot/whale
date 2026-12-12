#include "whale/material/MaterialEval.h"
#include "whale/material/MaterialParameterCollection.h"
#include "test_framework.h"

#include <cmath>
#include <limits>
#include <string>
#include <string_view>

using namespace whale;
using namespace whale::material;

// Direct contracts of evaluate_material (MaterialEval.h:60-64): it compiles via
// compile_material(graph, options), returns the default surface on a failed compile
// (MaterialEval.h:58-59, MaterialEval.cpp:411-414), and otherwise forwards
// inputs/sampler/parameter values to evaluate_plan unchanged (MaterialEval.cpp:415).
// These cases pin that wrapper itself; test_material_compiler.cpp already covers the
// compile -> evaluate_plan chain.

namespace {

NodeId add_constant(MaterialGraph& graph, NodeId id, Vec4 value, ValueType type) {
    const NodeId node = graph.add_node(NodeKind::Constant, id);
    Node* entry = graph.find_node(node);
    entry->value = value;
    entry->value_type = type;
    return node;
}

NodeId add_scalar_parameter(MaterialGraph& graph, NodeId id, const char* name, f32 value) {
    const NodeId node = graph.add_node(NodeKind::ScalarParameter, id, name);
    graph.find_node(node)->value = Vec4{value, 0.0f, 0.0f, 0.0f};
    return node;
}

NodeId add_vector_parameter(MaterialGraph& graph, NodeId id, const char* name, Vec4 value) {
    const NodeId node = graph.add_node(NodeKind::VectorParameter, id, name);
    graph.find_node(node)->value = value;
    graph.find_node(node)->value_type = ValueType::Vector4;
    return node;
}

Vec4 white_texture(std::string_view, Vec2) {
    return Vec4{1.0f, 1.0f, 1.0f, 1.0f};
}

bool near_vec3(const Vec3& actual, const Vec3& expected) {
    return std::fabs(actual.x - expected.x) <= 1.0e-6f && std::fabs(actual.y - expected.y) <= 1.0e-6f &&
           std::fabs(actual.z - expected.z) <= 1.0e-6f;
}

} // namespace

TEST_CASE(material_eval_constant_graph_reaches_base_color) {
    MaterialGraph graph;
    const NodeId color = add_constant(graph, 1, Vec4{0.25f, 0.5f, 0.75f, 1.0f}, ValueType::Vector3);
    graph.set_output(MaterialProperty::BaseColor, color);

    MaterialSampleInputs inputs;
    inputs.normal = Vec3{0.0f, 3.0f, 0.0f};
    const MaterialSurfaceValue surface =
        evaluate_material(graph, MaterialCompileOptions{}, inputs, white_texture);

    // The authored constant, truncated from Vector3 output conversion (w is dropped).
    CHECK(near_vec3(surface.base_color, Vec3{0.25f, 0.5f, 0.75f}));
    // Unconnected outputs take the evaluate_plan defaults (MaterialEval.cpp:138-175).
    CHECK_NEAR(surface.metallic, 0.0f, 1.0e-6f);
    CHECK_NEAR(surface.roughness, 1.0f, 1.0e-6f);
    CHECK_NEAR(surface.opacity, 1.0f, 1.0e-6f);
    CHECK_NEAR(surface.ambient_occlusion, 1.0f, 1.0e-6f);
    CHECK(near_vec3(surface.emissive, Vec3{0.0f, 0.0f, 0.0f}));
    CHECK(near_vec3(surface.world_position_offset, Vec3{0.0f, 0.0f, 0.0f}));
    // No Normal output: the input normal is forwarded and normalized (MaterialEval.cpp:149).
    CHECK(near_vec3(surface.normal, Vec3{0.0f, 1.0f, 0.0f}));
}

TEST_CASE(material_eval_parameter_overrides_scalar_and_vector) {
    MaterialGraph graph;
    const NodeId rough = add_scalar_parameter(graph, 1, "RoughnessScale", 0.25f);
    const NodeId tint = add_vector_parameter(graph, 2, "Tint", Vec4{0.1f, 0.2f, 0.3f, 1.0f});
    graph.set_output(MaterialProperty::Roughness, rough);
    graph.set_output(MaterialProperty::BaseColor, tint);

    const MaterialSampleInputs inputs;
    const MaterialCompileOptions options;

    // No values: authored defaults are used (MaterialEval.h:52).
    const MaterialSurfaceValue defaults = evaluate_material(graph, options, inputs, white_texture);
    CHECK_NEAR(defaults.roughness, 0.25f, 1.0e-6f);
    CHECK(near_vec3(defaults.base_color, Vec3{0.1f, 0.2f, 0.3f}));

    // Values keyed by parameter name override the defaults, scalar via .x and vector
    // truncated to Vector3 at the BaseColor output (MaterialEval.cpp:191-207, 133-137).
    MaterialParameterValues values;
    values.scalars["RoughnessScale"] = Vec4{0.875f, 0.0f, 0.0f, 0.0f};
    values.vectors["Tint"] = Vec4{0.9f, 0.8f, 0.7f, 0.6f};
    const MaterialSurfaceValue overridden =
        evaluate_material(graph, options, inputs, white_texture, values);
    CHECK_NEAR(overridden.roughness, 0.875f, 1.0e-6f);
    CHECK(near_vec3(overridden.base_color, Vec3{0.9f, 0.8f, 0.7f}));

    // An unrelated entry does not disturb the authored defaults.
    MaterialParameterValues unrelated;
    unrelated.scalars["SomethingElse"] = Vec4{0.5f, 0.0f, 0.0f, 0.0f};
    const MaterialSurfaceValue with_unrelated =
        evaluate_material(graph, options, inputs, white_texture, unrelated);
    CHECK_NEAR(with_unrelated.roughness, 0.25f, 1.0e-6f);
    CHECK(near_vec3(with_unrelated.base_color, Vec3{0.1f, 0.2f, 0.3f}));
}

TEST_CASE(material_eval_collection_value_override) {
    ParameterCollection collection("GlobalWeather", 42);
    REQUIRE(collection.add_scalar("Wetness", 0.25f));

    MaterialGraph graph;
    const NodeId wetness = graph.add_node(NodeKind::CollectionScalarParameter, 1, "Wetness");
    graph.find_node(wetness)->collection_id = 42;
    graph.set_output(MaterialProperty::BaseColor, wetness);

    MaterialCompileOptions options;
    options.collections.push_back(collection.describe());

    MaterialParameterValues values;
    values.collections[42].scalars["Wetness"] = Vec4{0.75f, 0.0f, 0.0f, 0.0f};
    const MaterialSampleInputs inputs;
    const MaterialSurfaceValue surface = evaluate_material(graph, options, inputs, white_texture, values);
    // Scalar output splats into the Vector3 BaseColor conversion (MaterialEval.cpp:38-56).
    CHECK(near_vec3(surface.base_color, Vec3{0.75f, 0.75f, 0.75f}));
}

TEST_CASE(material_eval_forwards_compile_options_static_switch) {
    MaterialGraph graph;
    const NodeId when_true = add_constant(graph, 1, Vec4{0.75f, 0.0f, 0.0f, 0.0f}, ValueType::Scalar);
    const NodeId when_false = add_constant(graph, 2, Vec4{0.25f, 0.0f, 0.0f, 0.0f}, ValueType::Scalar);
    const NodeId toggle = graph.add_node(NodeKind::StaticSwitch, 3, "UseDetail");
    graph.find_node(toggle)->boolean = true;
    graph.connect(when_true, toggle, "true_value");
    graph.connect(when_false, toggle, "false_value");
    graph.set_output(MaterialProperty::BaseColor, toggle);

    const MaterialSampleInputs inputs;
    // Authored default (true) with default options.
    const MaterialSurfaceValue authored =
        evaluate_material(graph, MaterialCompileOptions{}, inputs, white_texture);
    CHECK(near_vec3(authored.base_color, Vec3{0.75f, 0.75f, 0.75f}));

    // The override only takes effect if evaluate_material forwards `options` into
    // compile_material (MaterialEval.cpp:411); a dropped options argument would read 0.75f.
    MaterialCompileOptions options;
    options.static_switch_overrides["UseDetail"] = false;
    const MaterialSurfaceValue overridden = evaluate_material(graph, options, inputs, white_texture);
    CHECK(near_vec3(overridden.base_color, Vec3{0.25f, 0.25f, 0.25f}));
}

TEST_CASE(material_eval_compile_failure_returns_default_surface) {
    // Controlled failure: a two-node Multiply cycle (same shape as the compiler cycle case).
    MaterialGraph graph;
    const NodeId first = graph.add_node(NodeKind::Multiply, 1);
    const NodeId second = graph.add_node(NodeKind::Multiply, 2);
    graph.connect(second, first, "a");
    graph.connect(second, first, "b");
    graph.connect(first, second, "a");
    graph.connect(first, second, "b");
    graph.set_output(MaterialProperty::BaseColor, first);
    REQUIRE(!compile_material(graph).success);

    int sampler_calls = 0;
    const TextureSampler counting = [&sampler_calls](std::string_view, Vec2) {
        ++sampler_calls;
        return Vec4{1.0f, 1.0f, 1.0f, 1.0f};
    };

    MaterialSampleInputs inputs;
    // Would normalize to (0,1,0) if the evaluator ran; the hard default must win instead
    // (MaterialEval.cpp:412-414 returns MaterialSurfaceValue{} without evaluating).
    inputs.normal = Vec3{0.0f, 3.0f, 0.0f};
    MaterialParameterValues values;
    values.scalars["Anything"] = Vec4{0.5f, 0.0f, 0.0f, 0.0f};

    const MaterialSurfaceValue surface =
        evaluate_material(graph, MaterialCompileOptions{}, inputs, counting, values);

    // Exactly the MaterialSurfaceValue defaults (MaterialEval.h:40-49).
    CHECK(near_vec3(surface.base_color, Vec3{1.0f, 1.0f, 1.0f}));
    CHECK_NEAR(surface.metallic, 0.0f, 1.0e-6f);
    CHECK_NEAR(surface.roughness, 1.0f, 1.0e-6f);
    CHECK(near_vec3(surface.normal, Vec3{0.0f, 0.0f, 1.0f}));
    CHECK(near_vec3(surface.emissive, Vec3{0.0f, 0.0f, 0.0f}));
    CHECK_NEAR(surface.opacity, 1.0f, 1.0e-6f);
    CHECK_NEAR(surface.ambient_occlusion, 1.0f, 1.0e-6f);
    CHECK(near_vec3(surface.world_position_offset, Vec3{0.0f, 0.0f, 0.0f}));
    // No plan was evaluated, so the sampler is never invoked.
    CHECK(sampler_calls == 0);
}

TEST_CASE(material_eval_sampler_called_once_with_transformed_uv) {
    MaterialGraph graph;
    const NodeId uv = graph.add_node(NodeKind::UV, 1);
    const NodeId texture = graph.add_node(NodeKind::TextureParameter, 2, "Albedo");
    const NodeId sample = graph.add_node(NodeKind::TextureSample, 3);
    graph.connect(uv, sample, "uv");
    graph.connect(texture, sample, "texture");
    graph.set_output(MaterialProperty::BaseColor, sample);

    MaterialSampleInputs inputs;
    inputs.uv = Vec2{0.25f, 0.75f};
    inputs.uv_transform = Vec4{10.0f, 20.0f, 2.0f, 3.0f};

    int calls = 0;
    std::string seen_name;
    Vec2 seen_uv{0.0f, 0.0f};
    const TextureSampler sampler = [&calls, &seen_name, &seen_uv](std::string_view name, Vec2 coord) {
        ++calls;
        seen_name = std::string(name);
        seen_uv = coord;
        return Vec4{coord.x, coord.y, 0.125f, 1.0f};
    };

    const MaterialSurfaceValue surface =
        evaluate_material(graph, MaterialCompileOptions{}, inputs, sampler);

    // One TextureSample instruction, evaluated once (MaterialEval.cpp:128-130, 275-281):
    // the texture parameter's name and the UV node's transformed coordinates
    // (0.25*2+10, 0.75*3+20) = (10.5, 22.25) per MaterialEval.cpp:264-268.
    CHECK(calls == 1);
    CHECK(seen_name == "Albedo");
    CHECK_NEAR(seen_uv.x, 10.5f, 1.0e-6f);
    CHECK_NEAR(seen_uv.y, 22.25f, 1.0e-6f);
    CHECK(near_vec3(surface.base_color, Vec3{10.5f, 22.25f, 0.125f}));

    // Missing sampler: textures read white (MaterialEval.h:52, MaterialEval.cpp:277-279).
    const TextureSampler missing;
    const MaterialSurfaceValue unsampled =
        evaluate_material(graph, MaterialCompileOptions{}, inputs, missing);
    CHECK(near_vec3(unsampled.base_color, Vec3{1.0f, 1.0f, 1.0f}));
}

TEST_CASE(material_eval_non_finite_guards_match_impl) {
    const MaterialSampleInputs inputs;

    // Divide-by-zero guard in the evaluator (MaterialEval.cpp:300): a zero divisor yields
    // 0, not inf. fold_constants is off so the evaluator branch, not the compiler fold,
    // produces the result.
    {
        MaterialGraph graph;
        const NodeId num = add_scalar_parameter(graph, 1, "Num", 5.0f);
        const NodeId den = add_scalar_parameter(graph, 2, "Den", 2.0f);
        const NodeId divide = graph.add_node(NodeKind::Divide, 3);
        graph.connect(num, divide, "a");
        graph.connect(den, divide, "b");
        graph.set_output(MaterialProperty::Roughness, divide);

        MaterialCompileOptions options;
        options.fold_constants = false;

        MaterialParameterValues zero_den;
        zero_den.scalars["Num"] = Vec4{5.0f, 0.0f, 0.0f, 0.0f};
        zero_den.scalars["Den"] = Vec4{0.0f, 0.0f, 0.0f, 0.0f};
        const MaterialSurfaceValue by_zero =
            evaluate_material(graph, options, inputs, white_texture, zero_den);
        CHECK(std::isfinite(by_zero.roughness));
        CHECK_NEAR(by_zero.roughness, 0.0f, 1.0e-6f);

        MaterialParameterValues two_den;
        two_den.scalars["Num"] = Vec4{5.0f, 0.0f, 0.0f, 0.0f};
        two_den.scalars["Den"] = Vec4{2.0f, 0.0f, 0.0f, 0.0f};
        const MaterialSurfaceValue normal =
            evaluate_material(graph, options, inputs, white_texture, two_den);
        CHECK_NEAR(normal.roughness, 2.5f, 1.0e-6f);
    }

    // Saturate clamps infinities to its range (MaterialEval.cpp:346, std::clamp).
    {
        MaterialGraph graph;
        const NodeId clip = add_scalar_parameter(graph, 1, "Clip", 0.5f);
        const NodeId saturate = graph.add_node(NodeKind::Saturate, 2);
        graph.connect(clip, saturate, "x");
        graph.set_output(MaterialProperty::Roughness, saturate);

        MaterialParameterValues values;
        values.scalars["Clip"] = Vec4{std::numeric_limits<f32>::infinity(), 0.0f, 0.0f, 0.0f};
        const MaterialSurfaceValue pos_inf =
            evaluate_material(graph, MaterialCompileOptions{}, inputs, white_texture, values);
        CHECK(std::isfinite(pos_inf.roughness));
        CHECK_NEAR(pos_inf.roughness, 1.0f, 1.0e-6f);

        values.scalars["Clip"] = Vec4{-std::numeric_limits<f32>::infinity(), 0.0f, 0.0f, 0.0f};
        const MaterialSurfaceValue neg_inf =
            evaluate_material(graph, MaterialCompileOptions{}, inputs, white_texture, values);
        CHECK(std::isfinite(neg_inf.roughness));
        CHECK_NEAR(neg_inf.roughness, 0.0f, 1.0e-6f);
    }

    // No NaN sanitization exists in evaluate_plan: a NaN parameter passes through the
    // identity conversion unchanged (MaterialEval.cpp:252-254, convert_value 38-56).
    // Pinning propagation so any future guard is a deliberate contract change.
    {
        MaterialGraph graph;
        const NodeId rough = add_scalar_parameter(graph, 1, "Rough", 0.5f);
        graph.set_output(MaterialProperty::Roughness, rough);

        MaterialParameterValues values;
        values.scalars["Rough"] =
            Vec4{std::numeric_limits<f32>::quiet_NaN(), 0.0f, 0.0f, 0.0f};
        const MaterialSurfaceValue surface =
            evaluate_material(graph, MaterialCompileOptions{}, inputs, white_texture, values);
        CHECK(!std::isfinite(surface.roughness));
    }
}
