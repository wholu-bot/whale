//! Material definitions and instances. Ported from
//! `MaterialInstance.h/.cpp`.
//!
//! Ownership differs from C++ on purpose: a definition is shared as
//! `Rc<MaterialDefinition>` and a parent instance as `Rc<MaterialInstance>`,
//! so the override chain is acyclic by construction and resolution can walk
//! it with plain references instead of raw parent/root pointers.

use std::collections::HashMap;
use std::rc::Rc;

use crate::cache::MaterialCache;
use crate::compiler::{
    MaterialCompileOptions, MaterialCompileResult, MaterialParameter, MaterialPlan,
    compile_material, kMaterialHeaderBytes,
};
use crate::diagnostics::MaterialDiagnostic;
use crate::eval::MaterialParameterValues;
use crate::graph::{MaterialGraph, Node, NodeKind};
use crate::permutation::{MaterialPermutationKey, SwitchManifest, make_permutation_key};
use crate::types::{ValueType, Vec4};

pub const kMaxMaterialInstanceDepth: u32 = 8;

#[derive(Clone, Debug)]
pub struct ScalarOverride {
    pub name: String,
    pub value: f32,
    pub enabled: bool,
}

#[derive(Clone, Debug)]
pub struct VectorOverride {
    pub name: String,
    pub value: Vec4,
    pub enabled: bool,
}

#[derive(Clone, Debug)]
pub struct TextureOverride {
    pub name: String,
    pub texture: u64,
    pub enabled: bool,
}

#[derive(Clone, Debug)]
pub struct StaticSwitchValueOverride {
    pub name: String,
    pub value: bool,
}

#[derive(Clone, Debug, Default)]
pub struct ResolvedValue {
    pub found: bool,
    pub value: Vec4,
    pub source: String,
}

#[derive(Clone, Debug, Default)]
pub struct ResolvedTexture {
    pub found: bool,
    pub texture: u64,
    pub source: String,
}

fn parameter_rank(kind: NodeKind) -> u32 {
    match kind {
        NodeKind::ScalarParameter => 0,
        NodeKind::VectorParameter => 1,
        NodeKind::TextureParameter => 2,
        _ => 3,
    }
}

fn collect_authored_parameters(graph: &MaterialGraph) -> Vec<MaterialParameter> {
    struct Candidate {
        node: u64,
        kind: NodeKind,
        ty: ValueType,
        name: String,
        value: Vec4,
    }
    let mut candidates: Vec<Candidate> = Vec::new();
    for node in graph.nodes() {
        if !matches!(
            node.kind,
            NodeKind::ScalarParameter | NodeKind::VectorParameter | NodeKind::TextureParameter
        ) || node.name.is_empty()
        {
            continue;
        }
        let ty = if node.kind == NodeKind::VectorParameter {
            if !matches!(
                node.value_type,
                ValueType::Vector2 | ValueType::Vector3 | ValueType::Vector4
            ) {
                continue;
            }
            node.value_type
        } else if node.kind == NodeKind::TextureParameter {
            ValueType::Texture
        } else {
            ValueType::Scalar
        };
        candidates.push(Candidate {
            node: node.id,
            kind: node.kind,
            ty,
            name: node.name.clone(),
            value: node.value,
        });
    }
    candidates.sort_by(|a, b| {
        parameter_rank(a.kind)
            .cmp(&parameter_rank(b.kind))
            .then_with(|| a.name.cmp(&b.name))
            .then_with(|| a.node.cmp(&b.node))
    });
    let mut declared: HashMap<String, ValueType> = HashMap::new();
    let mut parameters: Vec<MaterialParameter> = Vec::new();
    for candidate in candidates {
        if declared
            .insert(candidate.name.clone(), candidate.ty)
            .is_some()
        {
            continue;
        }
        parameters.push(MaterialParameter {
            name: candidate.name.clone(),
            ty: candidate.ty,
            slot: 0,
            offset: 0,
            binding: 0,
            default_value: if candidate.ty == ValueType::Scalar {
                Vec4::new(candidate.value.x, 0.0, 0.0, 0.0)
            } else {
                candidate.value
            },
        });
    }
    let (mut scalar_slot, mut vector_slot, mut texture_slot) = (0u32, 0u32, 0u32);
    for parameter in &mut parameters {
        if parameter.ty == ValueType::Scalar {
            parameter.slot = scalar_slot;
            parameter.offset =
                kMaterialHeaderBytes + (parameter.slot / 4) * 16 + (parameter.slot % 4) * 4;
            scalar_slot += 1;
        } else if parameter.ty == ValueType::Texture {
            parameter.slot = texture_slot;
            parameter.binding = parameter.slot + 1;
            texture_slot += 1;
        } else {
            parameter.slot = vector_slot;
            vector_slot += 1;
        }
    }
    let scalar_vectors = scalar_slot.div_ceil(4);
    let vector_base = kMaterialHeaderBytes
        + if scalar_vectors == 0 {
            1
        } else {
            scalar_vectors
        } * 16;
    for parameter in &mut parameters {
        if !matches!(parameter.ty, ValueType::Scalar | ValueType::Texture) {
            parameter.offset = vector_base + parameter.slot * 16;
        }
    }
    let _ = vector_slot;
    parameters
}

pub struct MaterialDefinition {
    name: String,
    graph: MaterialGraph,
    switches: SwitchManifest,
    authored: Vec<MaterialParameter>,
    last_good: Option<MaterialPlan>,
    diagnostics: Vec<MaterialDiagnostic>,
    stale: bool,
    feature_flags: u32,
}

impl MaterialDefinition {
    #[must_use]
    pub fn new(name: impl Into<String>, graph: MaterialGraph) -> Self {
        let mut definition = Self {
            name: name.into(),
            graph,
            switches: SwitchManifest::default(),
            authored: Vec::new(),
            last_good: None,
            diagnostics: Vec::new(),
            stale: false,
            feature_flags: 0,
        };
        definition.refresh_parameters();
        definition.refresh_switch_manifest();
        definition
    }

    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    #[must_use]
    pub fn graph(&self) -> &MaterialGraph {
        &self.graph
    }

    pub fn graph_mut(&mut self) -> &mut MaterialGraph {
        &mut self.graph
    }

    #[must_use]
    pub fn parameters(&self) -> &[MaterialParameter] {
        &self.authored
    }

    #[must_use]
    pub fn parameter(&self, name: &str) -> Option<&MaterialParameter> {
        self.authored
            .iter()
            .find(|parameter| parameter.name == name)
    }

    pub fn refresh_parameters(&mut self) {
        self.authored = collect_authored_parameters(&self.graph);
    }

    pub fn refresh_switch_manifest(&mut self) {
        self.switches = SwitchManifest::from_graph(&self.graph, None);
    }

    pub fn apply_compile_result(&mut self, result: MaterialCompileResult) -> bool {
        self.diagnostics = result.diagnostics;
        if !result.success {
            self.stale = true;
            return false;
        }
        self.last_good = Some(result.plan);
        self.stale = false;
        self.refresh_parameters();
        self.refresh_switch_manifest();
        true
    }

    pub fn compile_with_cache(
        &mut self,
        cache: &mut MaterialCache,
        options: &MaterialCompileOptions,
    ) -> bool {
        let result = cache.compile(&self.graph, options);
        self.feature_flags = options.feature_flags;
        self.apply_compile_result(result)
    }

    pub fn compile(&mut self, options: &MaterialCompileOptions) -> bool {
        let result = compile_material(&self.graph, options);
        self.apply_compile_result(result)
    }

    #[must_use]
    pub fn plan(&self) -> Option<&MaterialPlan> {
        self.last_good.as_ref()
    }

    #[must_use]
    pub fn has_compiled(&self) -> bool {
        self.last_good.is_some()
    }

    #[must_use]
    pub fn stale(&self) -> bool {
        self.stale
    }

    #[must_use]
    pub fn diagnostics(&self) -> &[MaterialDiagnostic] {
        &self.diagnostics
    }

    #[must_use]
    pub fn switch_manifest(&self) -> &SwitchManifest {
        &self.switches
    }

    #[must_use]
    pub fn source_hash(&self) -> u64 {
        self.last_good.as_ref().map_or(0, |plan| plan.source_hash)
    }

    #[must_use]
    pub fn artifact_key(&self) -> u64 {
        self.last_good.as_ref().map_or(0, |plan| plan.artifact_key)
    }

    #[must_use]
    pub fn feature_flags(&self) -> u32 {
        self.feature_flags
    }

    pub fn set_feature_flags(&mut self, flags: u32) {
        self.feature_flags = flags;
    }
}

pub struct MaterialInstance {
    name: String,
    root: Rc<MaterialDefinition>,
    parent: Option<Rc<MaterialInstance>>,
    scalars: Vec<ScalarOverride>,
    vectors: Vec<VectorOverride>,
    textures: Vec<TextureOverride>,
    switches: Vec<StaticSwitchValueOverride>,
}

impl MaterialInstance {
    #[must_use]
    pub fn new_root(name: impl Into<String>, root: Rc<MaterialDefinition>) -> Self {
        Self {
            name: name.into(),
            root,
            parent: None,
            scalars: Vec::new(),
            vectors: Vec::new(),
            textures: Vec::new(),
            switches: Vec::new(),
        }
    }

    #[must_use]
    pub fn new_child(name: impl Into<String>, parent: Rc<MaterialInstance>) -> Rc<Self> {
        Rc::new(Self {
            name: name.into(),
            root: Rc::clone(&parent.root),
            parent: Some(parent),
            scalars: Vec::new(),
            vectors: Vec::new(),
            textures: Vec::new(),
            switches: Vec::new(),
        })
    }

    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    #[must_use]
    pub fn root(&self) -> &Rc<MaterialDefinition> {
        &self.root
    }

    #[must_use]
    pub fn depth(&self) -> u32 {
        let mut result = 1;
        let mut cursor = self.parent.as_deref();
        while let Some(parent) = cursor {
            result += 1;
            cursor = parent.parent.as_deref();
        }
        result
    }

    pub fn set_parent(&mut self, parent: Rc<MaterialInstance>) -> bool {
        if parent.depth() + 1 > kMaxMaterialInstanceDepth {
            return false;
        }
        self.root = Rc::clone(&parent.root);
        self.parent = Some(parent);
        true
    }

    fn declares_scalar(&self, name: &str) -> bool {
        self.root
            .parameter(name)
            .is_some_and(|parameter| parameter.ty == ValueType::Scalar)
    }

    fn declares_vector(&self, name: &str) -> bool {
        self.root.parameter(name).is_some_and(|parameter| {
            matches!(
                parameter.ty,
                ValueType::Vector2 | ValueType::Vector3 | ValueType::Vector4
            )
        })
    }

    fn declares_texture(&self, name: &str) -> bool {
        self.root
            .parameter(name)
            .is_some_and(|parameter| parameter.ty == ValueType::Texture)
    }

    fn declares_switch(&self, name: &str) -> bool {
        self.root.switch_manifest().find(name).is_some()
    }

    pub fn set_scalar(&mut self, name: impl Into<String>, value: f32) -> bool {
        let name = name.into();
        if !self.declares_scalar(&name) {
            return false;
        }
        if let Some(entry) = self.scalars.iter_mut().find(|entry| entry.name == name) {
            entry.value = value;
            entry.enabled = true;
        } else {
            self.scalars.push(ScalarOverride {
                name,
                value,
                enabled: true,
            });
        }
        true
    }

    pub fn set_vector(&mut self, name: impl Into<String>, value: Vec4) -> bool {
        let name = name.into();
        if !self.declares_vector(&name) {
            return false;
        }
        if let Some(entry) = self.vectors.iter_mut().find(|entry| entry.name == name) {
            entry.value = value;
            entry.enabled = true;
        } else {
            self.vectors.push(VectorOverride {
                name,
                value,
                enabled: true,
            });
        }
        true
    }

    pub fn set_texture(&mut self, name: impl Into<String>, texture: u64) -> bool {
        let name = name.into();
        if !self.declares_texture(&name) {
            return false;
        }
        if let Some(entry) = self.textures.iter_mut().find(|entry| entry.name == name) {
            entry.texture = texture;
            entry.enabled = true;
        } else {
            self.textures.push(TextureOverride {
                name,
                texture,
                enabled: true,
            });
        }
        true
    }

    pub fn set_override_enabled(&mut self, name: &str, enabled: bool) -> bool {
        let mut found = false;
        for entry in self.scalars.iter_mut().filter(|entry| entry.name == name) {
            entry.enabled = enabled;
            found = true;
        }
        for entry in self.vectors.iter_mut().filter(|entry| entry.name == name) {
            entry.enabled = enabled;
            found = true;
        }
        for entry in self.textures.iter_mut().filter(|entry| entry.name == name) {
            entry.enabled = enabled;
            found = true;
        }
        found
    }

    pub fn remove_override(&mut self, name: &str) -> bool {
        let before = self.scalars.len() + self.vectors.len() + self.textures.len();
        self.scalars.retain(|entry| entry.name != name);
        self.vectors.retain(|entry| entry.name != name);
        self.textures.retain(|entry| entry.name != name);
        before != self.scalars.len() + self.vectors.len() + self.textures.len()
    }

    #[must_use]
    pub fn resolve_scalar(&self, name: &str) -> ResolvedValue {
        if let Some(entry) = self.scalars.iter().find(|entry| entry.name == name) {
            if entry.enabled {
                return ResolvedValue {
                    found: true,
                    value: Vec4::new(entry.value, 0.0, 0.0, 0.0),
                    source: self.name.clone(),
                };
            }
        }
        if let Some(parent) = &self.parent {
            return parent.resolve_scalar(name);
        }
        match self.root.parameter(name) {
            Some(parameter) if parameter.ty == ValueType::Scalar => ResolvedValue {
                found: true,
                value: parameter.default_value,
                source: self.root.name().to_string(),
            },
            _ => ResolvedValue::default(),
        }
    }

    #[must_use]
    pub fn resolve_vector(&self, name: &str) -> ResolvedValue {
        if let Some(entry) = self.vectors.iter().find(|entry| entry.name == name) {
            if entry.enabled {
                return ResolvedValue {
                    found: true,
                    value: entry.value,
                    source: self.name.clone(),
                };
            }
        }
        if let Some(parent) = &self.parent {
            return parent.resolve_vector(name);
        }
        match self.root.parameter(name) {
            Some(parameter)
                if matches!(
                    parameter.ty,
                    ValueType::Vector2 | ValueType::Vector3 | ValueType::Vector4
                ) =>
            {
                ResolvedValue {
                    found: true,
                    value: parameter.default_value,
                    source: self.root.name().to_string(),
                }
            }
            _ => ResolvedValue::default(),
        }
    }

    #[must_use]
    pub fn resolve_texture(&self, name: &str) -> ResolvedTexture {
        if let Some(entry) = self.textures.iter().find(|entry| entry.name == name) {
            if entry.enabled {
                return ResolvedTexture {
                    found: true,
                    texture: entry.texture,
                    source: self.name.clone(),
                };
            }
        }
        if let Some(parent) = &self.parent {
            return parent.resolve_texture(name);
        }
        match self.root.parameter(name) {
            Some(parameter) if parameter.ty == ValueType::Texture => ResolvedTexture {
                found: true,
                texture: 0,
                source: self.root.name().to_string(),
            },
            _ => ResolvedTexture::default(),
        }
    }

    pub fn resolve_all(&self, values: &mut MaterialParameterValues) {
        for parameter in self.root.parameters() {
            match parameter.ty {
                ValueType::Scalar => {
                    let resolved = self.resolve_scalar(&parameter.name);
                    if resolved.found {
                        values.scalars.insert(
                            parameter.name.clone(),
                            Vec4::new(resolved.value.x, 0.0, 0.0, 0.0),
                        );
                    }
                }
                ValueType::Vector2 | ValueType::Vector3 | ValueType::Vector4 => {
                    let resolved = self.resolve_vector(&parameter.name);
                    if resolved.found {
                        values
                            .vectors
                            .insert(parameter.name.clone(), resolved.value);
                    }
                }
                _ => {}
            }
        }
    }

    pub fn set_static_switch(&mut self, name: impl Into<String>, value: bool) -> bool {
        let name = name.into();
        if !self.declares_switch(&name) {
            return false;
        }
        if let Some(entry) = self.switches.iter_mut().find(|entry| entry.name == name) {
            entry.value = value;
        } else {
            self.switches
                .push(StaticSwitchValueOverride { name, value });
        }
        true
    }

    pub fn remove_static_switch(&mut self, name: &str) -> bool {
        let before = self.switches.len();
        self.switches.retain(|entry| entry.name != name);
        self.switches.len() != before
    }

    #[must_use]
    pub fn static_switch_value(&self, name: &str) -> bool {
        if let Some(entry) = self.switches.iter().find(|entry| entry.name == name) {
            return entry.value;
        }
        if let Some(parent) = &self.parent {
            return parent.static_switch_value(name);
        }
        self.root
            .switch_manifest()
            .find(name)
            .is_some_and(|entry| entry.default_value)
    }

    pub fn gather_static_switch_overrides(&self, values: &mut HashMap<String, bool>) {
        if let Some(parent) = &self.parent {
            parent.gather_static_switch_overrides(values);
        }
        for entry in &self.switches {
            values.insert(entry.name.clone(), entry.value);
        }
    }

    #[must_use]
    pub fn permutation(&self) -> MaterialPermutationKey {
        let mut values = HashMap::new();
        self.gather_static_switch_overrides(&mut values);
        make_permutation_key(
            self.root.switch_manifest(),
            &values,
            self.root.feature_flags(),
        )
    }

    #[must_use]
    pub fn static_switch_key(&self) -> u64 {
        let mut values = HashMap::new();
        self.gather_static_switch_overrides(&mut values);
        self.root.switch_manifest().key(&values)
    }

    #[must_use]
    pub fn scalar_overrides(&self) -> &[ScalarOverride] {
        &self.scalars
    }

    #[must_use]
    pub fn vector_overrides(&self) -> &[VectorOverride] {
        &self.vectors
    }

    #[must_use]
    pub fn texture_overrides(&self) -> &[TextureOverride] {
        &self.textures
    }

    #[must_use]
    pub fn static_switch_overrides(&self) -> &[StaticSwitchValueOverride] {
        &self.switches
    }
}

#[allow(dead_code)]
fn _node_needs_import(_: &Node) {}
