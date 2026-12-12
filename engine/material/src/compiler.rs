//! Graph -> SSA plan compiler: layout, collection binding, output
//! resolution, constant folding and artifact hashing. Plan/result data
//! types live in `plan.rs`; source emission lives in `source.rs`.

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};

use crate::collection::MaterialCollectionDesc;
use crate::diagnostics::{DiagnosticCode, MaterialDiagnostic};
use crate::graph::{
    MaterialGraph, MaterialProperty, Node, NodeId, NodeKind, PinId, kInvalidNode, kInvalidPin,
    kMaterialPropertyCount, kMaxNodeInputs, make_pin_id, node_kind_info,
};
use crate::hash::{hash_string, hash_u32, hash_u64, kMaterialHashOffset};
use crate::permutation::{SwitchManifest, make_permutation_key};
use crate::types::{ComponentMask, ValueType, Vec4, can_promote, convert_value, promote_numeric};

pub use crate::plan::*;

// ---- shared helpers ---------------------------------------------------------

pub(crate) fn make_components(ty: ValueType, values: [f32; 4]) -> Vec4 {
    let mut out = Vec4::default();
    for index in 0..ty.component_count() {
        out.set_component(index, values[index as usize]);
    }
    out
}

pub(crate) fn format_float(value: f32) -> String {
    if !value.is_finite() {
        return "0.0".to_string();
    }
    let text = format!("{value:.9e}");
    // C++ uses %.9g; Rust's LowerExp differs in shape, so format via {} and
    // fall back to exponent form only when the value is extreme.
    let _ = text;
    let mut text = format!("{value}");
    if !text.contains(['.', 'e', 'E']) {
        // Rust prints integers without a decimal point; shader literals need one.
        if value.abs() >= 1e16 || (value != 0.0 && value.abs() < 1e-4) {
            text = format!("{value:.9e}");
            // normalize exponent like %g (no +, at least two digits)
            if let Some((mantissa, exponent)) = text.split_once('e') {
                let exponent: i32 = exponent.parse().unwrap_or(0);
                text = format!("{mantissa}e{exponent:+03}");
            }
        } else {
            text.push_str(".0");
        }
    }
    text
}

pub(crate) fn sanitize_identifier(name: &str) -> String {
    let mut result: String = name
        .chars()
        .map(|character| {
            if character.is_ascii_alphanumeric() || character == '_' {
                character
            } else {
                '_'
            }
        })
        .collect();
    if result.is_empty() {
        result = "unnamed".to_string();
    }
    if result.as_bytes()[0].is_ascii_digit() {
        result.insert(0, '_');
    }
    result
}

pub(crate) fn texture_identifier(name: &str, slot: u32) -> String {
    format!("t_{}_{slot}", sanitize_identifier(name))
}

pub(crate) fn sampler_identifier(name: &str, slot: u32) -> String {
    format!("s_{}_{slot}", sanitize_identifier(name))
}

pub(crate) fn collection_identifier(slot: u32) -> String {
    format!("c_{slot}")
}

pub(crate) fn resolved_collection_limit(limit: i32) -> i32 {
    limit.max(0)
}

pub(crate) fn kind_is_math(kind: NodeKind) -> bool {
    (NodeKind::Add as u32..=NodeKind::Fresnel as u32).contains(&(kind as u32))
}

pub(crate) fn compute_source_hash(
    graph_hash: u64,
    permutation_value: u64,
    collections: &[MaterialCollectionBinding],
    target: MaterialTarget,
    stage: MaterialStage,
    collection_limit: i32,
) -> u64 {
    let mut collections_hash = hash_string(kMaterialHashOffset, "whale.material.collections.v1");
    collections_hash = hash_u64(collections_hash, collections.len() as u64);
    for binding in collections {
        collections_hash = hash_u64(collections_hash, binding.id);
        collections_hash = hash_string(collections_hash, &binding.name);
        collections_hash = hash_u64(collections_hash, binding.content_hash);
    }
    let mut hash = hash_string(kMaterialHashOffset, "whale.material.source.v1");
    hash = hash_u64(hash, graph_hash);
    hash = hash_u64(hash, permutation_value);
    hash = hash_u64(hash, collections_hash);
    hash = hash_u32(hash, if target == MaterialTarget::Glsl { 1 } else { 2 });
    hash = hash_u32(
        hash,
        if stage == MaterialStage::Fragment {
            1
        } else {
            2
        },
    );
    if collection_limit != kMaxMaterialCollections as i32 {
        hash = hash_u32(hash, collection_limit as u32);
    }
    hash_u32(hash, kMaterialCompilerVersion)
}

pub(crate) fn gather_collection_bindings(
    graph: &MaterialGraph,
    options: &MaterialCompileOptions,
) -> Vec<MaterialCollectionBinding> {
    let mut provided: BTreeMap<u64, MaterialCollectionDesc> = BTreeMap::new();
    for desc in &options.collections {
        provided.entry(desc.id).or_insert_with(|| desc.clone());
    }
    let mut used: BTreeSet<u64> = BTreeSet::new();
    for node in graph.nodes() {
        if matches!(
            node.kind,
            NodeKind::CollectionScalarParameter | NodeKind::CollectionVectorParameter
        ) && provided.contains_key(&node.collection_id)
        {
            used.insert(node.collection_id);
        }
    }
    let limit = resolved_collection_limit(options.max_collections) as u32;
    let mut bindings = Vec::new();
    for (slot, id) in used.iter().enumerate() {
        if slot as u32 >= limit {
            break;
        }
        let desc = &provided[id];
        bindings.push(MaterialCollectionBinding {
            id: *id,
            name: desc.name.clone(),
            identifier: collection_identifier(slot as u32),
            slot: slot as u32,
            layout: desc.layout,
            content_hash: desc.content_hash,
        });
    }
    bindings
}

// ---- build context ----------------------------------------------------------

struct BuildContext<'a> {
    graph: &'a MaterialGraph,
    options: &'a MaterialCompileOptions,
    result: MaterialCompileResult,
    built: HashMap<NodeId, u32>,
    building: HashSet<NodeId>,
    collection_slots: HashMap<u64, u32>,
    collection_scalar_indices: HashMap<(u64, String), u32>,
    collection_vector_indices: HashMap<(u64, String), u32>,
}

impl<'a> BuildContext<'a> {
    fn new(graph: &'a MaterialGraph, options: &'a MaterialCompileOptions) -> Self {
        Self {
            graph,
            options,
            result: MaterialCompileResult::default(),
            built: HashMap::new(),
            building: HashSet::new(),
            collection_slots: HashMap::new(),
            collection_scalar_indices: HashMap::new(),
            collection_vector_indices: HashMap::new(),
        }
    }

    fn error(&mut self, code: DiagnosticCode, node: NodeId, pin: PinId, message: String) {
        self.result
            .diagnostics
            .push(MaterialDiagnostic::error(code, node, pin, message));
    }

    fn warning(&mut self, code: DiagnosticCode, node: NodeId, pin: PinId, message: String) {
        self.result
            .diagnostics
            .push(MaterialDiagnostic::warning(code, node, pin, message));
    }

    fn finish_failure(&mut self) -> MaterialCompileResult {
        self.result.success = false;
        self.result.graph_hash = self.graph.graph_hash();
        self.result.source_hash = 0;
        self.result.artifact_key = 0;
        self.result.plan.graph_hash = self.result.graph_hash;
        std::mem::take(&mut self.result)
    }

    fn run(mut self) -> MaterialCompileResult {
        self.result.plan.target = self.options.target;
        self.result.plan.stage = self.options.stage;
        self.result.plan.outputs = MaterialPlanOutputs::new();
        if self.graph.nodes().is_empty() {
            self.warning(
                DiagnosticCode::EmptyGraph,
                kInvalidNode,
                kInvalidPin,
                "graph has no nodes; the material uses all surface defaults".to_string(),
            );
        }
        self.result.plan.switches =
            SwitchManifest::from_graph(self.graph, Some(&mut self.result.diagnostics));
        let permutation = make_permutation_key(
            &self.result.plan.switches.clone(),
            &self.options.static_switch_overrides,
            self.options.feature_flags,
        );
        self.result.permutation = permutation;
        self.result.plan.permutation = permutation;
        if self.result.has_errors() {
            return self.finish_failure();
        }
        self.validate_static_switch_overrides();
        self.build_layout();
        self.build_collections();
        self.report_unused_nodes();
        self.build_outputs();
        self.fill_hashes();
        if self.result.has_errors() {
            return self.finish_failure();
        }
        self.result.plan.stats.nodes = self.graph.nodes().len() as u32;
        self.result.plan.stats.instructions = self.result.plan.instructions.len() as u32;
        self.result.plan.stats.scalar_parameters = self.result.plan.layout.scalars.len() as u32;
        self.result.plan.stats.vector_parameters = self.result.plan.layout.vectors.len() as u32;
        self.result.plan.stats.texture_parameters = self.result.plan.layout.textures.len() as u32;
        self.result.plan.stats.collection_bindings = self.result.plan.collections.len() as u32;
        self.count_instruction_stats();
        self.result.plan.source =
            crate::source::emit_material_source(&self.result.plan, self.options);
        self.result.plan.stats.source_bytes = self.result.plan.source.len() as u32;
        self.result.success = true;
        std::mem::take(&mut self.result)
    }

    fn validate_static_switch_overrides(&mut self) {
        for name in self.options.static_switch_overrides.keys() {
            if self.result.plan.switches.find(name).is_none() {
                self.warning(
                    DiagnosticCode::UnknownStaticSwitch,
                    kInvalidNode,
                    kInvalidPin,
                    format!("override for unknown static switch '{name}' is ignored"),
                );
            }
        }
    }

    fn build_layout(&mut self) {
        #[derive(Clone)]
        struct Candidate {
            node: NodeId,
            kind: NodeKind,
            name: String,
            default_value: Vec4,
            value_type: ValueType,
        }
        fn rank(kind: NodeKind) -> u32 {
            match kind {
                NodeKind::ScalarParameter => 0,
                NodeKind::VectorParameter => 1,
                NodeKind::TextureParameter => 2,
                _ => 3,
            }
        }
        let mut candidates: Vec<Candidate> = self
            .graph
            .nodes()
            .iter()
            .filter(|node| {
                matches!(
                    node.kind,
                    NodeKind::ScalarParameter
                        | NodeKind::VectorParameter
                        | NodeKind::TextureParameter
                )
            })
            .map(|node| Candidate {
                node: node.id,
                kind: node.kind,
                name: node.name.clone(),
                default_value: node.value,
                value_type: node.value_type,
            })
            .collect();
        candidates.sort_by(|a, b| {
            rank(a.kind)
                .cmp(&rank(b.kind))
                .then_with(|| a.name.cmp(&b.name))
                .then_with(|| a.node.cmp(&b.node))
        });

        let mut declared: HashMap<String, ValueType> = HashMap::new();
        for candidate in candidates {
            if candidate.name.is_empty() {
                self.error(
                    DiagnosticCode::InvalidParameterName,
                    candidate.node,
                    kInvalidPin,
                    format!(
                        "parameter of kind '{}' has an empty name",
                        node_kind_info(candidate.kind).name
                    ),
                );
                continue;
            }
            let value_type = if candidate.kind == NodeKind::VectorParameter {
                if !matches!(
                    candidate.value_type,
                    ValueType::Vector2 | ValueType::Vector3 | ValueType::Vector4
                ) {
                    self.error(
                        DiagnosticCode::InvalidConstant,
                        candidate.node,
                        kInvalidPin,
                        format!(
                            "vector parameter '{}' must be float2/float3/float4",
                            candidate.name
                        ),
                    );
                    continue;
                }
                candidate.value_type
            } else if candidate.kind == NodeKind::TextureParameter {
                ValueType::Texture
            } else {
                ValueType::Scalar
            };
            if let Some(existing) = declared.get(&candidate.name) {
                if *existing != value_type {
                    self.error(
                        DiagnosticCode::ParameterTypeMismatch,
                        candidate.node,
                        kInvalidPin,
                        format!(
                            "parameter '{}' is declared with two different types",
                            candidate.name
                        ),
                    );
                } else {
                    self.warning(
                        DiagnosticCode::DuplicateParameter,
                        candidate.node,
                        kInvalidPin,
                        format!(
                            "parameter '{}' is declared more than once; the slot is shared",
                            candidate.name
                        ),
                    );
                }
                continue;
            }
            let default_value = if value_type == ValueType::Scalar {
                Vec4::new(candidate.default_value.x, 0.0, 0.0, 0.0)
            } else {
                candidate.default_value
            };
            let mut parameter = MaterialParameter {
                name: candidate.name.clone(),
                ty: value_type,
                slot: 0,
                offset: 0,
                binding: 0,
                default_value,
            };
            if value_type == ValueType::Texture {
                if self.result.plan.layout.textures.len() >= kMaxMaterialTextures {
                    self.error(
                        DiagnosticCode::ParameterBudgetExceeded,
                        candidate.node,
                        kInvalidPin,
                        format!("texture parameter budget of {kMaxMaterialTextures} exceeded"),
                    );
                    continue;
                }
                parameter.slot = self.result.plan.layout.textures.len() as u32;
                parameter.binding = parameter.slot + 1;
                self.result.plan.layout.textures.push(parameter);
            } else if value_type == ValueType::Scalar {
                if self.result.plan.layout.scalars.len() >= kMaxMaterialScalars {
                    self.error(
                        DiagnosticCode::ParameterBudgetExceeded,
                        candidate.node,
                        kInvalidPin,
                        format!("scalar parameter budget of {kMaxMaterialScalars} exceeded"),
                    );
                    continue;
                }
                parameter.slot = self.result.plan.layout.scalars.len() as u32;
                parameter.offset =
                    kMaterialHeaderBytes + (parameter.slot / 4) * 16 + (parameter.slot % 4) * 4;
                self.result.plan.layout.scalars.push(parameter);
            } else {
                if self.result.plan.layout.vectors.len() >= kMaxMaterialVectors {
                    self.error(
                        DiagnosticCode::ParameterBudgetExceeded,
                        candidate.node,
                        kInvalidPin,
                        format!("vector parameter budget of {kMaxMaterialVectors} exceeded"),
                    );
                    continue;
                }
                parameter.slot = self.result.plan.layout.vectors.len() as u32;
                parameter.offset = self.result.plan.layout.vector_base() + parameter.slot * 16;
                self.result.plan.layout.vectors.push(parameter);
            }
            declared.insert(candidate.name, value_type);
        }
        let vector_count = self.result.plan.layout.vectors.len() as u32;
        self.result.plan.layout.constant_buffer_bytes = self.result.plan.layout.vector_base()
            + if vector_count == 0 { 1 } else { vector_count } * 16;
    }

    fn build_collections(&mut self) {
        let mut provided: BTreeMap<u64, MaterialCollectionDesc> = BTreeMap::new();
        for desc in &self.options.collections {
            if provided.insert(desc.id, desc.clone()).is_some() {
                self.error(
                    DiagnosticCode::InvalidGraph,
                    kInvalidNode,
                    kInvalidPin,
                    format!("collection id {} is provided more than once", desc.id),
                );
            }
        }
        let mut used: BTreeSet<u64> = BTreeSet::new();
        // Clone the node list so index maps can be built without holding a
        // borrow on the graph while mutating the result.
        let nodes: Vec<Node> = self.graph.nodes().to_vec();
        for node in &nodes {
            if !matches!(
                node.kind,
                NodeKind::CollectionScalarParameter | NodeKind::CollectionVectorParameter
            ) {
                continue;
            }
            if node.name.is_empty() {
                self.error(
                    DiagnosticCode::InvalidParameterName,
                    node.id,
                    kInvalidPin,
                    "collection parameter has an empty name".to_string(),
                );
                continue;
            }
            let Some(desc) = provided.get(&node.collection_id) else {
                self.error(
                    DiagnosticCode::UnknownCollection,
                    node.id,
                    kInvalidPin,
                    format!(
                        "graph references collection {} which was not bound for this compile",
                        node.collection_id
                    ),
                );
                continue;
            };
            let scalar = node.kind == NodeKind::CollectionScalarParameter;
            let index = if scalar {
                desc.scalar_index(&node.name)
            } else {
                desc.vector_index(&node.name)
            };
            let Some(index) = index else {
                let wrong_kind = if scalar {
                    desc.vector_index(&node.name).is_some()
                } else {
                    desc.scalar_index(&node.name).is_some()
                };
                self.error(
                    DiagnosticCode::UnknownCollectionParameter,
                    node.id,
                    kInvalidPin,
                    format!(
                        "collection '{}' has no {} parameter '{}'{}",
                        desc.name,
                        if scalar { "scalar" } else { "vector" },
                        node.name,
                        if wrong_kind {
                            " (declared with the other type)"
                        } else {
                            ""
                        }
                    ),
                );
                continue;
            };
            if scalar {
                self.collection_scalar_indices
                    .insert((node.collection_id, node.name.clone()), index as u32);
            } else {
                self.collection_vector_indices
                    .insert((node.collection_id, node.name.clone()), index as u32);
            }
            used.insert(node.collection_id);
        }
        let limit = resolved_collection_limit(self.options.max_collections) as u32;
        if used.len() as u32 > limit {
            self.error(
                DiagnosticCode::ParameterBudgetExceeded,
                kInvalidNode,
                kInvalidPin,
                format!(
                    "graph binds {} parameter collections; the budget is {}",
                    used.len(),
                    limit
                ),
            );
        }
        for (slot, id) in used.iter().enumerate() {
            if slot as u32 >= limit {
                break;
            }
            let desc = &provided[id];
            self.collection_slots.insert(*id, slot as u32);
            self.result
                .plan
                .collections
                .push(MaterialCollectionBinding {
                    id: *id,
                    name: desc.name.clone(),
                    identifier: collection_identifier(slot as u32),
                    slot: slot as u32,
                    layout: desc.layout,
                    content_hash: desc.content_hash,
                });
        }
    }

    fn report_unused_nodes(&mut self) {
        let mut visited: HashSet<NodeId> = HashSet::new();
        for index in 0..kMaterialPropertyCount {
            let property = MaterialProperty::from_index(index).expect("property index in range");
            let output = self.graph.output(property);
            if output.connected() {
                self.visit_structurally(output.node, &mut visited);
            }
        }
        for node in self.graph.nodes() {
            if !visited.contains(&node.id) {
                self.warning(
                    DiagnosticCode::UnusedNode,
                    node.id,
                    kInvalidPin,
                    format!(
                        "node '{}' is not reachable from any material output",
                        node_kind_info(node.kind).name
                    ),
                );
            }
        }
    }

    fn visit_structurally(&self, id: NodeId, visited: &mut HashSet<NodeId>) {
        if id == kInvalidNode || !visited.insert(id) {
            return;
        }
        let Some(node) = self.graph.find_node(id) else {
            return;
        };
        for index in 0..node_kind_info(node.kind).inputs.len() as u32 {
            if let Some(edge) = self.graph.input_edge(make_pin_id(id, index)) {
                let from = edge.from;
                self.visit_structurally(from, visited);
            }
        }
    }

    fn build_outputs(&mut self) {
        for index in 0..kMaterialPropertyCount {
            let property = MaterialProperty::from_index(index).expect("property index in range");
            let output = self.graph.output(property);
            if !output.connected() {
                continue;
            }
            let instruction = self.build_node(output.node, kInvalidPin);
            if instruction == kInvalidInstruction {
                continue;
            }
            let source_type = self.result.plan.instructions[instruction as usize].ty;
            let target_type = property.expected_type();
            if !can_promote(source_type, target_type) {
                self.error(
                    DiagnosticCode::TypeMismatch,
                    output.node,
                    kInvalidPin,
                    format!(
                        "output '{}' expects {} but receives a {}",
                        property.name(),
                        target_type.type_label(),
                        source_type.type_label()
                    ),
                );
                continue;
            }
            self.result.plan.outputs.set(property, instruction);
        }
    }

    fn build_node(&mut self, id: NodeId, focus_pin: PinId) -> u32 {
        if let Some(index) = self.built.get(&id) {
            return *index;
        }
        let Some(node) = self.graph.find_node(id).cloned() else {
            self.error(
                DiagnosticCode::UnknownNode,
                id,
                focus_pin,
                "connection references an unknown node".to_string(),
            );
            return kInvalidInstruction;
        };
        if !self.building.insert(id) {
            self.error(
                DiagnosticCode::Cycle,
                id,
                focus_pin,
                format!(
                    "cycle detected through '{}'",
                    node_kind_info(node.kind).name
                ),
            );
            return kInvalidInstruction;
        }
        let result = if node.kind == NodeKind::StaticSwitch {
            self.build_static_switch(&node, focus_pin)
        } else {
            self.build_instruction(&node, focus_pin)
        };
        self.building.remove(&id);
        if result != kInvalidInstruction {
            self.built.insert(id, result);
        }
        result
    }

    fn build_static_switch(&mut self, node: &Node, focus_pin: PinId) -> u32 {
        let Some(value) = self
            .result
            .plan
            .switches
            .value(&node.name, &self.options.static_switch_overrides)
        else {
            self.error(
                DiagnosticCode::InvalidParameterName,
                node.id,
                focus_pin,
                "static switch has no resolvable name".to_string(),
            );
            return kInvalidInstruction;
        };
        let branch = if value { 0 } else { 1 };
        let pin = make_pin_id(node.id, branch);
        let Some(edge) = self.graph.input_edge(pin).copied() else {
            self.error(
                DiagnosticCode::MissingInput,
                node.id,
                pin,
                format!(
                    "static switch '{}' is missing its {} branch",
                    node.name,
                    if value { "true" } else { "false" }
                ),
            );
            return kInvalidInstruction;
        };
        self.build_node(edge.from, pin)
    }

    fn build_instruction(&mut self, node: &Node, focus_pin: PinId) -> u32 {
        let info = node_kind_info(node.kind);
        let mut instruction = MaterialInstruction {
            node: node.id,
            kind: node.kind,
            parameter: node.name.clone(),
            mask: node.mask,
            scalar: node.scalar,
            collection_id: node.collection_id,
            ..MaterialInstruction::default()
        };
        let mut input_types = [ValueType::Invalid; kMaxNodeInputs as usize];
        let mut inputs_ok = true;
        for (index, spec) in info.inputs.iter().enumerate() {
            let pin = make_pin_id(node.id, index as u32);
            let Some(edge) = self.graph.input_edge(pin).copied() else {
                if spec.required {
                    self.error(
                        DiagnosticCode::MissingInput,
                        node.id,
                        pin,
                        format!("input '{}' of '{}' is not connected", spec.name, info.name),
                    );
                    inputs_ok = false;
                }
                continue;
            };
            let input = self.build_node(edge.from, pin);
            if input == kInvalidInstruction {
                inputs_ok = false;
                continue;
            }
            let actual = self.result.plan.instructions[input as usize].ty;
            if spec.ty != ValueType::Invalid && !can_promote(actual, spec.ty) {
                self.error(
                    DiagnosticCode::TypeMismatch,
                    node.id,
                    pin,
                    format!(
                        "input '{}' expects {} but receives a {}",
                        spec.name,
                        spec.ty.type_label(),
                        actual.type_label()
                    ),
                );
                inputs_ok = false;
                continue;
            }
            instruction.inputs[index] = input;
            input_types[index] = actual;
        }
        if !inputs_ok {
            return kInvalidInstruction;
        }

        match node.kind {
            NodeKind::Constant => {
                if !node.value_type.is_numeric() {
                    self.error(
                        DiagnosticCode::InvalidConstant,
                        node.id,
                        focus_pin,
                        "constant node must be a scalar or vector".to_string(),
                    );
                    return kInvalidInstruction;
                }
                instruction.ty = node.value_type;
                instruction.constant =
                    convert_value(node.value, ValueType::Vector4, node.value_type);
                instruction.folded = true;
            }
            NodeKind::VectorParameter => {
                if !matches!(
                    node.value_type,
                    ValueType::Vector2 | ValueType::Vector3 | ValueType::Vector4
                ) {
                    self.error(
                        DiagnosticCode::InvalidConstant,
                        node.id,
                        focus_pin,
                        "vector parameter must be float2/float3/float4".to_string(),
                    );
                    return kInvalidInstruction;
                }
                let Some(parameter) = self
                    .result
                    .plan
                    .layout
                    .find(&node.name, node.value_type)
                    .map(|p| p.slot)
                else {
                    self.error(
                        DiagnosticCode::UnknownParameter,
                        node.id,
                        focus_pin,
                        format!("vector parameter '{}' is not part of the layout", node.name),
                    );
                    return kInvalidInstruction;
                };
                instruction.ty = node.value_type;
                instruction.parameter_slot = parameter;
            }
            NodeKind::ScalarParameter => {
                let Some(slot) = self
                    .result
                    .plan
                    .layout
                    .find(&node.name, ValueType::Scalar)
                    .map(|p| p.slot)
                else {
                    self.error(
                        DiagnosticCode::UnknownParameter,
                        node.id,
                        focus_pin,
                        format!("scalar parameter '{}' is not part of the layout", node.name),
                    );
                    return kInvalidInstruction;
                };
                instruction.ty = ValueType::Scalar;
                instruction.parameter_slot = slot;
            }
            NodeKind::TextureParameter => {
                let Some((slot, binding)) = self
                    .result
                    .plan
                    .layout
                    .find(&node.name, ValueType::Texture)
                    .map(|p| (p.slot, p.binding))
                else {
                    self.error(
                        DiagnosticCode::UnknownParameter,
                        node.id,
                        focus_pin,
                        format!(
                            "texture parameter '{}' is not part of the layout",
                            node.name
                        ),
                    );
                    return kInvalidInstruction;
                };
                instruction.ty = ValueType::Texture;
                instruction.texture_slot = slot;
                instruction.texture_binding = binding;
            }
            NodeKind::CollectionScalarParameter | NodeKind::CollectionVectorParameter => {
                let Some(binding_slot) = self.collection_slots.get(&node.collection_id).copied()
                else {
                    self.error(
                        DiagnosticCode::UnknownCollection,
                        node.id,
                        focus_pin,
                        "collection was not bound for this compile".to_string(),
                    );
                    return kInvalidInstruction;
                };
                instruction.collection_binding = binding_slot;
                if node.kind == NodeKind::CollectionScalarParameter {
                    instruction.ty = ValueType::Scalar;
                    let Some(slot) = self
                        .collection_scalar_indices
                        .get(&(node.collection_id, node.name.clone()))
                        .copied()
                    else {
                        self.error(
                            DiagnosticCode::UnknownCollectionParameter,
                            node.id,
                            focus_pin,
                            format!("collection parameter '{}' was not resolved", node.name),
                        );
                        return kInvalidInstruction;
                    };
                    instruction.collection_slot = slot;
                } else {
                    instruction.ty = ValueType::Vector4;
                    let Some(slot) = self
                        .collection_vector_indices
                        .get(&(node.collection_id, node.name.clone()))
                        .copied()
                    else {
                        self.error(
                            DiagnosticCode::UnknownCollectionParameter,
                            node.id,
                            focus_pin,
                            format!("collection parameter '{}' was not resolved", node.name),
                        );
                        return kInvalidInstruction;
                    };
                    instruction.collection_slot = slot;
                }
            }
            _ => {
                let mut output = info.output;
                if output == ValueType::Invalid || node.kind == NodeKind::Dot {
                    let Some(resolved) = self.resolve_dynamic_type(node, &input_types) else {
                        return kInvalidInstruction;
                    };
                    output = resolved;
                }
                instruction.ty = output;
            }
        }

        if node.kind == NodeKind::TextureSample {
            let texture_input = instruction.inputs[1];
            if texture_input == kInvalidInstruction {
                return kInvalidInstruction;
            }
            let texture = self.result.plan.instructions[texture_input as usize].clone();
            if texture.kind != NodeKind::TextureParameter {
                self.error(
                    DiagnosticCode::InvalidTextureInput,
                    node.id,
                    make_pin_id(node.id, 1),
                    "texture sample input must be a texture parameter".to_string(),
                );
                return kInvalidInstruction;
            }
            instruction.parameter = texture.parameter;
            instruction.texture_slot = texture.texture_slot;
            instruction.texture_binding = texture.texture_binding;
        }

        if self.options.fold_constants && node.kind != NodeKind::TextureSample {
            if let Some(folded) = self.fold_instruction(&instruction) {
                instruction.constant = convert_value(folded, instruction.ty, instruction.ty);
                instruction.folded = true;
                self.result.plan.stats.folded_instructions += 1;
            }
        }
        let index = self.result.plan.instructions.len() as u32;
        self.result.plan.instructions.push(instruction);
        index
    }

    fn resolve_dynamic_type(
        &mut self,
        node: &Node,
        input_types: &[ValueType; 4],
    ) -> Option<ValueType> {
        let numeric = |ctx: &mut Self, index: usize| -> bool {
            if input_types[index].is_numeric() {
                true
            } else {
                ctx.error(
                    DiagnosticCode::TypeMismatch,
                    node.id,
                    make_pin_id(node.id, index as u32),
                    format!(
                        "'{}' requires a numeric input",
                        node_kind_info(node.kind).name
                    ),
                );
                false
            }
        };
        match node.kind {
            NodeKind::Add
            | NodeKind::Subtract
            | NodeKind::Multiply
            | NodeKind::Divide
            | NodeKind::Min
            | NodeKind::Max
            | NodeKind::Power => {
                if !numeric(self, 0) || !numeric(self, 1) {
                    return None;
                }
                let out = promote_numeric(input_types[0], input_types[1]);
                (out != ValueType::Invalid).then_some(out)
            }
            NodeKind::Lerp => {
                if !numeric(self, 0) || !numeric(self, 1) || !numeric(self, 2) {
                    return None;
                }
                let out = promote_numeric(input_types[0], input_types[1]);
                (out != ValueType::Invalid).then_some(out)
            }
            NodeKind::Clamp => {
                if !numeric(self, 0) || !numeric(self, 1) || !numeric(self, 2) {
                    return None;
                }
                Some(input_types[0])
            }
            NodeKind::Saturate
            | NodeKind::Abs
            | NodeKind::OneMinus
            | NodeKind::Frac
            | NodeKind::Floor
            | NodeKind::Sin
            | NodeKind::Cos
            | NodeKind::Sqrt => {
                if !numeric(self, 0) {
                    return None;
                }
                Some(input_types[0])
            }
            NodeKind::Normalize => {
                if !numeric(self, 0) {
                    return None;
                }
                if input_types[0].component_count() < 2 {
                    self.error(
                        DiagnosticCode::TypeMismatch,
                        node.id,
                        make_pin_id(node.id, 0),
                        "normalize requires a vector".to_string(),
                    );
                    return None;
                }
                Some(input_types[0])
            }
            NodeKind::Dot => {
                if !numeric(self, 0) || !numeric(self, 1) {
                    return None;
                }
                Some(ValueType::Scalar)
            }
            NodeKind::ComponentMask => {
                if !numeric(self, 0) {
                    return None;
                }
                Some(node.mask.value_type())
            }
            NodeKind::Cross => Some(ValueType::Vector3),
            NodeKind::Fresnel => Some(ValueType::Scalar),
            _ => None,
        }
    }

    fn fold_instruction(&self, instruction: &MaterialInstruction) -> Option<Vec4> {
        let instructions = &self.result.plan.instructions;
        let all_folded = instruction.kind == NodeKind::Constant
            || instruction
                .inputs
                .iter()
                .filter(|input| **input != kInvalidInstruction)
                .all(|input| instructions[*input as usize].folded);
        if !all_folded {
            return None;
        }
        let value = |index: u32| instructions[index as usize].constant;
        let itype = |index: u32| instructions[index as usize].ty;
        match instruction.kind {
            NodeKind::Constant => Some(instruction.constant),
            NodeKind::Abs
            | NodeKind::OneMinus
            | NodeKind::Frac
            | NodeKind::Floor
            | NodeKind::Sin
            | NodeKind::Cos
            | NodeKind::Sqrt
            | NodeKind::Saturate
            | NodeKind::Normalize
            | NodeKind::ComponentMask
            | NodeKind::Add
            | NodeKind::Subtract
            | NodeKind::Multiply
            | NodeKind::Divide
            | NodeKind::Min
            | NodeKind::Max
            | NodeKind::Lerp
            | NodeKind::Clamp
            | NodeKind::Power
            | NodeKind::Dot
            | NodeKind::Cross => {
                let first_input = instruction.inputs[0];
                if first_input == kInvalidInstruction {
                    return None;
                }
                let ty = instruction.ty;
                let first_type = itype(first_input);
                let first = convert_value(value(first_input), first_type, ty);
                if instruction.kind == NodeKind::ComponentMask {
                    return Some(fold_mask(first, first_type, instruction.mask));
                }
                if instruction.kind == NodeKind::Normalize {
                    let count = ty.component_count();
                    let length_squared: f32 = (0..count).map(|i| first.component(i).powi(2)).sum();
                    if length_squared <= 0.0 {
                        return Some(Vec4::default());
                    }
                    let inverse = 1.0 / length_squared.sqrt();
                    let mut out = [0f32; 4];
                    for index in 0..count {
                        out[index as usize] = first.component(index) * inverse;
                    }
                    return Some(make_components(ty, out));
                }
                if instruction.kind == NodeKind::Dot {
                    let second_type = itype(instruction.inputs[1]);
                    let promoted = promote_numeric(first_type, second_type);
                    let a = convert_value(value(instruction.inputs[0]), first_type, promoted);
                    let b = convert_value(value(instruction.inputs[1]), second_type, promoted);
                    let sum: f32 = (0..promoted.component_count())
                        .map(|i| a.component(i) * b.component(i))
                        .sum();
                    return Some(Vec4::new(sum, 0.0, 0.0, 0.0));
                }
                if instruction.kind == NodeKind::Cross {
                    let a =
                        convert_value(value(instruction.inputs[0]), first_type, ValueType::Vector3);
                    let b = convert_value(
                        value(instruction.inputs[1]),
                        itype(instruction.inputs[1]),
                        ValueType::Vector3,
                    );
                    return Some(Vec4::new(
                        a.y * b.z - a.z * b.y,
                        a.z * b.x - a.x * b.z,
                        a.x * b.y - a.y * b.x,
                        0.0,
                    ));
                }
                let second = if instruction.inputs[1] == kInvalidInstruction {
                    Vec4::default()
                } else {
                    convert_value(
                        value(instruction.inputs[1]),
                        itype(instruction.inputs[1]),
                        ty,
                    )
                };
                let count = ty.component_count();
                let mut out = [0f32; 4];
                for index in 0..count {
                    let i = index as usize;
                    let (a, b) = (first.component(index), second.component(index));
                    out[i] = match instruction.kind {
                        NodeKind::Add => a + b,
                        NodeKind::Subtract => a - b,
                        NodeKind::Multiply => a * b,
                        NodeKind::Divide => {
                            if b == 0.0 {
                                0.0
                            } else {
                                a / b
                            }
                        }
                        NodeKind::Min => a.min(b),
                        NodeKind::Max => a.max(b),
                        NodeKind::Power => a.max(0.0).powf(b),
                        NodeKind::Saturate => a.clamp(0.0, 1.0),
                        NodeKind::Abs => a.abs(),
                        NodeKind::OneMinus => 1.0 - a,
                        NodeKind::Frac => a - a.floor(),
                        NodeKind::Floor => a.floor(),
                        NodeKind::Sin => a.sin(),
                        NodeKind::Cos => a.cos(),
                        NodeKind::Sqrt => a.max(0.0).sqrt(),
                        NodeKind::Lerp => {
                            let t = convert_value(
                                value(instruction.inputs[2]),
                                itype(instruction.inputs[2]),
                                ty,
                            )
                            .component(index);
                            a * (1.0 - t) + b * t
                        }
                        NodeKind::Clamp => {
                            let low = convert_value(
                                value(instruction.inputs[1]),
                                itype(instruction.inputs[1]),
                                ty,
                            )
                            .component(index);
                            let high = convert_value(
                                value(instruction.inputs[2]),
                                itype(instruction.inputs[2]),
                                ty,
                            )
                            .component(index);
                            a.clamp(low, high)
                        }
                        _ => return None,
                    };
                }
                Some(make_components(ty, out))
            }
            _ => None,
        }
    }

    fn fill_hashes(&mut self) {
        self.result.graph_hash = self.graph.graph_hash();
        self.result.source_hash = compute_source_hash(
            self.result.graph_hash,
            self.result.permutation.value,
            &self.result.plan.collections.clone(),
            self.options.target,
            self.options.stage,
            resolved_collection_limit(self.options.max_collections),
        );
        self.result.artifact_key = self.result.source_hash;
        self.result.plan.graph_hash = self.result.graph_hash;
        self.result.plan.source_hash = self.result.source_hash;
        self.result.plan.artifact_key = self.result.artifact_key;
    }

    fn count_instruction_stats(&mut self) {
        for instruction in &self.result.plan.instructions {
            if instruction.kind == NodeKind::TextureSample {
                self.result.plan.stats.texture_samples += 1;
            }
            if kind_is_math(instruction.kind) && !instruction.folded {
                self.result.plan.stats.math_operations += 1;
            }
        }
    }
}

fn fold_mask(source: Vec4, from: ValueType, mask: ComponentMask) -> Vec4 {
    use crate::types::MASK_CHANNELS;
    let count = mask.component_count();
    let from_count = from.component_count();
    let mut out = [0f32; 4];
    for index in 0..count {
        let channel = MASK_CHANNELS[mask as usize][index as usize];
        out[index as usize] = if from_count == 1 {
            source.x
        } else if channel < from_count {
            source.component(channel)
        } else {
            0.0
        };
    }
    make_components(mask.value_type(), out)
}

#[must_use]
pub fn compile_material(
    graph: &MaterialGraph,
    options: &MaterialCompileOptions,
) -> MaterialCompileResult {
    BuildContext::new(graph, options).run()
}

#[must_use]
pub fn material_artifact_key(graph: &MaterialGraph, options: &MaterialCompileOptions) -> u64 {
    let manifest = SwitchManifest::from_graph(graph, None);
    let permutation = make_permutation_key(
        &manifest,
        &options.static_switch_overrides,
        options.feature_flags,
    );
    let bindings = gather_collection_bindings(graph, options);
    compute_source_hash(
        graph.graph_hash(),
        permutation.value,
        &bindings,
        options.target,
        options.stage,
        resolved_collection_limit(options.max_collections),
    )
}
