use crate::*;
use std::collections::HashMap;

fn constant(graph: &mut MaterialGraph, value: Vec4, ty: ValueType) -> NodeId {
    let id = graph.add_node_auto(NodeKind::Constant, "");
    let node = graph.find_node_mut(id).unwrap();
    node.value = value;
    node.value_type = ty;
    id
}

fn scalar_param(graph: &mut MaterialGraph, name: &str, default: f32) -> NodeId {
    let id = graph.add_node_auto(NodeKind::ScalarParameter, name);
    graph.find_node_mut(id).unwrap().value = Vec4::new(default, 0.0, 0.0, 0.0);
    id
}

#[test]
fn graph_pins_replace_and_hash_is_order_independent() {
    let mut graph = MaterialGraph::new();
    let a = constant(&mut graph, Vec4::new(1.0, 0.0, 0.0, 0.0), ValueType::Scalar);
    let b = constant(&mut graph, Vec4::new(2.0, 0.0, 0.0, 0.0), ValueType::Scalar);
    let add = graph.add_node_auto(NodeKind::Add, "");
    assert!(graph.connect(a, add, "a"));
    assert!(graph.connect(b, add, "b"));
    // Reconnecting an input replaces its previous edge.
    let c = constant(&mut graph, Vec4::new(3.0, 0.0, 0.0, 0.0), ValueType::Scalar);
    assert!(graph.connect(c, add, "a"));
    let edge = graph.input_edge_named(add, "a").unwrap();
    assert_eq!(edge.from, c);
    assert_eq!(pin_node(edge.to_pin), add);
    assert_eq!(make_pin_id(add, 0), edge.to_pin);
    assert!(graph.set_output(MaterialProperty::Metallic, add));
    let hash = graph.graph_hash();

    // Same graph built in a different insertion order hashes identically.
    // (Node `a` exists in both graphs; only its edge was replaced in the first.)
    let mut other = MaterialGraph::new();
    let a2 = other.add_node(NodeKind::Constant, a, "");
    other.find_node_mut(a2).unwrap().value = Vec4::new(1.0, 0.0, 0.0, 0.0);
    other.find_node_mut(a2).unwrap().value_type = ValueType::Scalar;
    let c2 = other.add_node(NodeKind::Constant, c, "");
    other.find_node_mut(c2).unwrap().value = Vec4::new(3.0, 0.0, 0.0, 0.0);
    other.find_node_mut(c2).unwrap().value_type = ValueType::Scalar;
    let b2 = other.add_node(NodeKind::Constant, b, "");
    other.find_node_mut(b2).unwrap().value = Vec4::new(2.0, 0.0, 0.0, 0.0);
    other.find_node_mut(b2).unwrap().value_type = ValueType::Scalar;
    let add2 = other.add_node(NodeKind::Add, add, "");
    assert!(other.connect(c2, add2, "a"));
    assert!(other.connect(b2, add2, "b"));
    assert!(other.set_output(MaterialProperty::Metallic, add2));
    assert_eq!(other.graph_hash(), hash);
    assert!(!graph.remove_node(999));
}

#[test]
fn collection_layout_block_and_hash() {
    let mut collection = ParameterCollection::new("global", 7);
    assert!(collection.add_scalar("roughness_scale", 0.5));
    assert!(collection.add_scalar("metallic_scale", 1.0));
    assert!(collection.add_vector("tint", Vec4::new(1.0, 0.5, 0.25, 1.0)));
    assert!(!collection.add_scalar("tint", 0.0)); // names unique across kinds
    let layout = collection.layout();
    assert_eq!(layout.scalar_count, 2);
    assert_eq!(layout.scalar_vector_count, 1);
    assert_eq!(layout.vector_offset, 16);
    assert_eq!(layout.scalar_field_offset(1), 4);
    assert_eq!(layout.vector_field_offset(0), 16);

    let block = collection.build_block();
    assert_eq!(block.len(), 4096);
    assert_eq!(f32::from_le_bytes(block[4..8].try_into().unwrap()), 1.0);
    assert_eq!(f32::from_le_bytes(block[20..24].try_into().unwrap()), 0.5);

    let hash_before = collection.content_hash();
    assert!(collection.set_scalar("roughness_scale", 0.75));
    assert_ne!(collection.content_hash(), hash_before);
    assert_eq!(collection.version(), 5); // 3 adds (layout) + 1 set
    assert_eq!(collection.layout_generation(), 4);
    let desc = collection.describe();
    assert_eq!(desc.scalar_index("metallic_scale"), Some(1));
    assert_eq!(desc.vector_index("metallic_scale"), None);
}

#[test]
fn permutation_bits_follow_sorted_names_and_defaults() {
    let mut graph = MaterialGraph::new();
    for (name, value) in [("zeta", true), ("alpha", false), ("mid", true)] {
        let id = graph.add_node_auto(NodeKind::StaticSwitch, name);
        graph.find_node_mut(id).unwrap().boolean = value;
    }
    let manifest = SwitchManifest::from_graph(&graph, None);
    let names: Vec<&str> = manifest
        .switches()
        .iter()
        .map(|s| s.name.as_str())
        .collect();
    assert_eq!(names, vec!["alpha", "mid", "zeta"]);
    assert_eq!(manifest.bit_for("zeta"), Some(2));
    let key = manifest.key(&HashMap::new());
    assert_eq!(key, 0b110); // mid + zeta defaults
    let mut overrides = HashMap::new();
    overrides.insert("alpha".to_string(), true);
    assert_eq!(manifest.key(&overrides), 0b111);
    assert_eq!(manifest.value("alpha", &overrides), Some(true));
    assert_eq!(manifest.value("missing", &overrides), None);
    assert_ne!(manifest.generation(), 0);

    let permutation = make_permutation_key(
        &manifest,
        &HashMap::new(),
        UBER_FLAG_ALPHA_MASK | UBER_FLAG_TOON,
    );
    assert_eq!(
        permutation.feature_bits,
        UBER_PERMUTATION_ALPHA_MASK | UBER_PERMUTATION_TOON
    );
    assert!(permutation.valid());
}

#[test]
fn compiler_folds_constants_and_lays_out_parameters() {
    let mut graph = MaterialGraph::new();
    let one = constant(
        &mut graph,
        Vec4::new(1.0, 2.0, 3.0, 0.0),
        ValueType::Vector3,
    );
    let two = constant(
        &mut graph,
        Vec4::new(10.0, 20.0, 30.0, 0.0),
        ValueType::Vector3,
    );
    let add = graph.add_node_auto(NodeKind::Add, "");
    assert!(graph.connect(one, add, "a"));
    assert!(graph.connect(two, add, "b"));
    assert!(graph.set_output(MaterialProperty::BaseColor, add));
    let tint = scalar_param(&mut graph, "tint_scale", 2.0);
    let mul = graph.add_node_auto(NodeKind::Multiply, "");
    assert!(graph.connect(add, mul, "a"));
    assert!(graph.connect(tint, mul, "b"));
    assert!(graph.set_output(MaterialProperty::Metallic, mul));

    let result = compile_material(&graph, &MaterialCompileOptions::default());
    assert!(result.success, "{}", result.error_text());
    assert_eq!(result.plan.layout.scalars.len(), 1);
    assert_eq!(result.plan.layout.scalars[0].offset, kMaterialHeaderBytes);
    // header(96) + one scalar vec4(16) + one reserved vector vec4(16)
    assert_eq!(
        result.plan.layout.constant_buffer_bytes,
        kMaterialHeaderBytes + 32
    );
    let folded_add = result
        .plan
        .instruction(result.plan.outputs.base_color)
        .unwrap();
    assert!(folded_add.folded);
    assert_eq!(
        folded_add.constant,
        convert_value(
            Vec4::new(11.0, 22.0, 33.0, 0.0),
            ValueType::Vector3,
            ValueType::Vector3
        )
    );
    let mul_instruction = result
        .plan
        .instruction(result.plan.outputs.metallic)
        .unwrap();
    // metallic output is scalar; multiply of vec3 by scalar promotes to vec3, then output
    // conversion is checked by can_promote(vec3 -> scalar) is numeric-numeric: allowed.
    assert!(!mul_instruction.folded);
    assert_eq!(result.plan.stats.math_operations, 1);
    assert!(result.plan.source.contains("vec3"));
    assert!(result.plan.source.contains("whale_evaluate_material"));
    assert_eq!(result.plan.artifact_key, result.artifact_key);
    assert_eq!(
        material_artifact_key(&graph, &MaterialCompileOptions::default()),
        result.artifact_key
    );
}

#[test]
fn compiler_reports_cycle_missing_and_type_errors() {
    // Cycle: add feeds itself.
    let mut cyclic = MaterialGraph::new();
    let add = cyclic.add_node_auto(NodeKind::Add, "");
    assert!(cyclic.connect(add, add, "a"));
    let other = constant(
        &mut cyclic,
        Vec4::new(1.0, 0.0, 0.0, 0.0),
        ValueType::Scalar,
    );
    assert!(cyclic.connect(other, add, "b"));
    assert!(cyclic.set_output(MaterialProperty::Metallic, add));
    let result = compile_material(&cyclic, &MaterialCompileOptions::default());
    assert!(!result.success);
    assert!(
        result
            .diagnostics
            .iter()
            .any(|d| d.code == DiagnosticCode::Cycle)
    );
    assert_eq!(result.artifact_key, 0);
    assert!(result.plan.instructions.is_empty() || !result.success);

    // Missing input.
    let mut missing = MaterialGraph::new();
    let add = missing.add_node_auto(NodeKind::Add, "");
    let one = constant(
        &mut missing,
        Vec4::new(1.0, 0.0, 0.0, 0.0),
        ValueType::Scalar,
    );
    assert!(missing.connect(one, add, "a"));
    assert!(missing.set_output(MaterialProperty::Metallic, add));
    let result = compile_material(&missing, &MaterialCompileOptions::default());
    assert!(!result.success);
    assert!(
        result
            .diagnostics
            .iter()
            .any(|d| d.code == DiagnosticCode::MissingInput)
    );

    // Texture fed into a numeric output is a type mismatch.
    let mut typed = MaterialGraph::new();
    let tex = typed.add_node_auto(NodeKind::TextureParameter, "albedo");
    let uv = typed.add_node_auto(NodeKind::UV, "");
    let sample = typed.add_node_auto(NodeKind::TextureSample, "");
    assert!(typed.connect(uv, sample, "uv"));
    assert!(typed.connect(tex, sample, "texture"));
    assert!(typed.set_output(MaterialProperty::BaseColor, sample));
    let result = compile_material(&typed, &MaterialCompileOptions::default());
    assert!(result.success, "{}", result.error_text());
    assert_eq!(result.plan.layout.textures[0].binding, 1);
    assert!(result.plan.source.contains("texture("));

    // TextureSample with a constant in the texture pin is rejected.
    let mut bad = MaterialGraph::new();
    let uv = bad.add_node_auto(NodeKind::UV, "");
    let fake = constant(&mut bad, Vec4::new(1.0, 0.0, 0.0, 0.0), ValueType::Scalar);
    let sample = bad.add_node_auto(NodeKind::TextureSample, "");
    assert!(bad.connect(uv, sample, "uv"));
    assert!(bad.connect(fake, sample, "texture"));
    assert!(bad.set_output(MaterialProperty::BaseColor, sample));
    let result = compile_material(&bad, &MaterialCompileOptions::default());
    assert!(!result.success);
    assert!(
        result
            .diagnostics
            .iter()
            .any(|d| d.code == DiagnosticCode::InvalidTextureInput
                || d.code == DiagnosticCode::TypeMismatch)
    );
}

#[test]
fn static_switch_override_selects_branch() {
    let mut graph = MaterialGraph::new();
    let truthy = scalar_param(&mut graph, "gain_on", 5.0);
    let falsy = scalar_param(&mut graph, "gain_off", 5.0);
    graph.find_node_mut(falsy).unwrap().value = Vec4::new(9.0, 0.0, 0.0, 0.0);
    let switch = graph.add_node_auto(NodeKind::StaticSwitch, "enabled");
    graph.find_node_mut(switch).unwrap().boolean = true;
    assert!(graph.connect(truthy, switch, "true_value"));
    assert!(graph.connect(falsy, switch, "false_value"));
    assert!(graph.set_output(MaterialProperty::Metallic, switch));

    let result = compile_material(&graph, &MaterialCompileOptions::default());
    assert!(result.success, "{}", result.error_text());
    let surface = evaluate_plan(
        &result.plan,
        &MaterialSampleInputs::default(),
        None,
        &MaterialParameterValues::default(),
    );
    assert_eq!(surface.metallic, 5.0);

    let mut options = MaterialCompileOptions::default();
    options
        .static_switch_overrides
        .insert("enabled".to_string(), false);
    let result = compile_material(&graph, &options);
    assert!(result.success, "{}", result.error_text());
    let surface = evaluate_plan(
        &result.plan,
        &MaterialSampleInputs::default(),
        None,
        &MaterialParameterValues::default(),
    );
    assert_eq!(surface.metallic, 9.0);
}

#[test]
fn evaluator_applies_parameter_overrides_and_defaults() {
    let mut graph = MaterialGraph::new();
    let color = constant(
        &mut graph,
        Vec4::new(0.25, 0.5, 0.75, 0.0),
        ValueType::Vector3,
    );
    assert!(graph.set_output(MaterialProperty::BaseColor, color));
    let gain = scalar_param(&mut graph, "gain", 2.0);
    assert!(graph.set_output(MaterialProperty::Metallic, gain));

    let surface = evaluate_material(
        &graph,
        &MaterialCompileOptions::default(),
        &MaterialSampleInputs::default(),
        None,
        &MaterialParameterValues::default(),
    );
    assert_eq!(
        surface.base_color,
        Vec3 {
            x: 0.25,
            y: 0.5,
            z: 0.75
        }
    );
    assert_eq!(surface.metallic, 2.0); // authored default
    assert_eq!(surface.roughness, 1.0); // unconnected default

    let mut values = MaterialParameterValues::default();
    values
        .scalars
        .insert("gain".to_string(), Vec4::new(3.5, 0.0, 0.0, 0.0));
    let surface = evaluate_material(
        &graph,
        &MaterialCompileOptions::default(),
        &MaterialSampleInputs::default(),
        None,
        &values,
    );
    assert_eq!(surface.metallic, 3.5);
}

#[test]
fn cache_hits_misses_and_evicts() {
    let mut graph = MaterialGraph::new();
    let one = constant(&mut graph, Vec4::new(1.0, 0.0, 0.0, 0.0), ValueType::Scalar);
    assert!(graph.set_output(MaterialProperty::Metallic, one));
    let mut other_graph = MaterialGraph::new();
    let two = constant(
        &mut other_graph,
        Vec4::new(2.0, 0.0, 0.0, 0.0),
        ValueType::Scalar,
    );
    assert!(other_graph.set_output(MaterialProperty::Metallic, two));

    let mut cache = MaterialCache::new(1);
    let options = MaterialCompileOptions::default();
    assert!(cache.compile(&graph, &options).success);
    assert!(cache.compile(&graph, &options).success);
    assert_eq!(cache.stats().hits, 1);
    assert_eq!(cache.stats().misses, 1);
    assert!(cache.compile(&other_graph, &options).success); // evicts the first
    assert_eq!(cache.stats().evictions, 1);
    assert_eq!(cache.size(), 1);
}

#[test]
fn closure_evaluate_normalizes_weights_and_coat_shadows() {
    let mut material = ClosureMaterial::default();
    material.closures[0] = MaterialClosure {
        ty: ClosureType::Diffuse,
        weight: 2.0, // oversubscribed: must normalize down, never boost
        base_color: Vec3 {
            x: 0.5,
            y: 0.5,
            z: 0.5,
        },
        ..MaterialClosure::default()
    };
    material.closures[1] = MaterialClosure {
        ty: ClosureType::Clearcoat,
        weight: 1.0,
        ior: 1.5,
        ..MaterialClosure::default()
    };
    material.closure_count = 2;
    let composite = evaluate_closure_material(
        &material,
        Vec3 {
            x: 0.0,
            y: 0.0,
            z: 1.0,
        },
        Vec3 {
            x: 0.0,
            y: 0.0,
            z: 1.0,
        },
        1.0,
    );
    assert_eq!(composite.closure_count, 2);
    assert!((composite.closures[0].raw_weight - 1.0).abs() < 1e-6);
    assert!((composite.closures[0].weight + composite.closures[1].weight) <= 1.0 + 1e-6);
    assert!(composite.coat_attenuation < 1.0); // clearcoat at facing view reflects some energy
    assert!(closure_directional_albedo(&composite, 1.0) <= 1.0 + 1e-6);
    assert!((closure_ior_f0(1.5) - 0.04).abs() < 1e-3);
}

#[test]
fn closure_graph_bridge_round_trip() {
    let mut graph = MaterialGraph::new();
    let id = graph.add_node_auto(NodeKind::Closure, "");
    let closure = MaterialClosure {
        ty: ClosureType::Specular,
        weight: 0.75,
        metallic: 0.5,
        roughness: 0.25,
        ior: 1.75,
        layer_mask: 0.5,
        thickness: 2.0,
        ..MaterialClosure::default()
    };
    write_closure_node(graph.find_node_mut(id).unwrap(), &closure, true);
    let compiled = compile_closure_material(&graph).unwrap();
    assert_eq!(compiled.closure_count, 1);
    assert!(compiled.coverage_mask);
    assert_eq!(compiled.closures[0].ty, ClosureType::Specular);
    assert_eq!(compiled.closures[0].weight, 0.75);
    assert_eq!(compiled.closures[0].thickness, 2.0);
}

#[test]
fn instance_overrides_inherit_nearest_first() {
    let mut graph = MaterialGraph::new();
    let gain = scalar_param(&mut graph, "gain", 1.0);
    assert!(graph.set_output(MaterialProperty::Metallic, gain));
    let switch = graph.add_node_auto(NodeKind::StaticSwitch, "enabled");
    graph.find_node_mut(switch).unwrap().boolean = false;
    let root = std::rc::Rc::new(MaterialDefinition::new("Root", graph));

    let mut parent = MaterialInstance::new_root("Parent", root.clone());
    assert!(parent.set_scalar("gain", 2.0));
    assert!(parent.set_static_switch("enabled", true));
    assert!(!parent.set_scalar("unknown", 1.0));
    let parent = std::rc::Rc::new(parent);
    let mut child = MaterialInstance::new_root("Child", root.clone());
    child.set_parent(parent.clone());

    assert_eq!(child.resolve_scalar("gain").value.x, 2.0);
    assert_eq!(child.resolve_scalar("gain").source, "Parent");
    assert!(child.set_scalar("gain", 3.0));
    assert_eq!(child.resolve_scalar("gain").value.x, 3.0);
    assert!(child.static_switch_value("enabled")); // inherited from parent

    assert!(child.set_override_enabled("gain", false));
    assert_eq!(child.resolve_scalar("gain").value.x, 2.0); // disabled falls through

    let mut values = MaterialParameterValues::default();
    child.resolve_all(&mut values);
    assert_eq!(values.scalars["gain"].x, 2.0);
    assert_eq!(child.permutation().switch_bits, 1);
}

#[test]
fn document_serialization_round_trips_v1_and_v2() {
    let mut graph = MaterialGraph::new();
    let one = constant(&mut graph, Vec4::new(1.5, 0.0, 0.0, 0.0), ValueType::Scalar);
    let param = scalar_param(&mut graph, "gain", 2.0);
    let add = graph.add_node_auto(NodeKind::Add, "");
    assert!(graph.connect(one, add, "a"));
    assert!(graph.connect(param, add, "b"));
    assert!(graph.set_output(MaterialProperty::Metallic, add));

    let mut document = MaterialDocument {
        name: "TestMat".to_string(),
        graph: graph.clone(),
        ..MaterialDocument::default()
    };
    let v1 = serialize_material_document(&document, 1);
    let parsed_v1 = parse_material_document(&v1).unwrap();
    assert_eq!(parsed_v1.version, 1);
    assert!(!parsed_v1.has_closures);
    assert_eq!(parsed_v1.graph.graph_hash(), graph.graph_hash());
    assert_eq!(parsed_v1.graph.output(MaterialProperty::Metallic).node, add);

    document.has_closures = true;
    document.closures.closure_count = 1;
    document.closures.closures[0] = MaterialClosure {
        ty: ClosureType::Diffuse,
        weight: 0.8,
        ..MaterialClosure::default()
    };
    let v2 = serialize_material_document(&document, 2);
    let parsed_v2 = parse_material_document(&v2).unwrap();
    assert_eq!(parsed_v2.version, 2);
    assert!(parsed_v2.has_closures);
    assert_eq!(parsed_v2.closures.closures[0].weight, 0.8);
    assert_eq!(parsed_v2.graph.graph_hash(), graph.graph_hash());

    assert!(parse_material_document("not a material").is_err());
    assert!(parse_material_document(&v2.replace("whalematerial", "other")).is_err());
}

#[test]
fn diagnostics_format_matches_cpp_shape() {
    let diagnostic = MaterialDiagnostic::error(DiagnosticCode::Cycle, 7, 22, "cycle detected");
    assert_eq!(
        format_diagnostic(&diagnostic),
        "error[cycle] node 7 pin 22: cycle detected"
    );
    assert!(has_errors(&[diagnostic]));
}
