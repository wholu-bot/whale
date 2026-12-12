//! Compile options and plan/result data types. Split out of the compiler
//! so the build algorithm in `compiler.rs` stays focused on resolution.

use std::collections::HashMap;

use crate::collection::MaterialCollectionDesc;
use crate::diagnostics::{
    MaterialDiagnostic, format_diagnostics, has_errors as diagnostics_has_errors,
};
use crate::graph::{MaterialProperty, NodeId, NodeKind, kInvalidNode, kMaxNodeInputs};
use crate::permutation::{MaterialPermutationKey, SwitchManifest};
use crate::types::{ComponentMask, ValueType, Vec4};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum MaterialTarget {
    #[default]
    Glsl,
    Hlsl,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum MaterialStage {
    #[default]
    Fragment,
    Vertex,
}

pub const kMaterialCompilerVersion: u32 = 1;
pub const kMaterialHeaderBytes: u32 = 96;
pub const kMaxMaterialScalars: usize = 24;
pub const kMaxMaterialVectors: usize = 24;
pub const kMaxMaterialTextures: usize = 24;
pub const kMaxMaterialCollections: u32 = 2;
pub const kInvalidInstruction: u32 = u32::MAX;

#[derive(Clone, Debug)]
pub struct MaterialCompileOptions {
    pub target: MaterialTarget,
    pub stage: MaterialStage,
    pub static_switch_overrides: HashMap<String, bool>,
    pub collections: Vec<MaterialCollectionDesc>,
    pub feature_flags: u32,
    pub fold_constants: bool,
    pub debug_comments: bool,
    pub max_collections: i32,
}

impl Default for MaterialCompileOptions {
    fn default() -> Self {
        Self {
            target: MaterialTarget::Glsl,
            stage: MaterialStage::Fragment,
            static_switch_overrides: HashMap::new(),
            collections: Vec::new(),
            feature_flags: 0,
            fold_constants: true,
            debug_comments: true,
            max_collections: kMaxMaterialCollections as i32,
        }
    }
}

#[derive(Clone, Debug)]
pub struct MaterialParameter {
    pub name: String,
    pub ty: ValueType,
    pub slot: u32,
    pub offset: u32,
    pub binding: u32,
    pub default_value: Vec4,
}

#[derive(Clone, Debug, Default)]
pub struct MaterialParameterLayout {
    pub scalars: Vec<MaterialParameter>,
    pub vectors: Vec<MaterialParameter>,
    pub textures: Vec<MaterialParameter>,
    pub constant_buffer_bytes: u32,
}

impl MaterialParameterLayout {
    #[must_use]
    pub fn find(&self, name: &str, ty: ValueType) -> Option<&MaterialParameter> {
        let list = if ty == ValueType::Texture {
            &self.textures
        } else if ty == ValueType::Scalar {
            &self.scalars
        } else {
            &self.vectors
        };
        list.iter().find(|parameter| parameter.name == name)
    }

    #[must_use]
    pub fn find_any(&self, name: &str) -> Option<&MaterialParameter> {
        self.scalars
            .iter()
            .chain(self.vectors.iter())
            .chain(self.textures.iter())
            .find(|parameter| parameter.name == name)
    }

    #[must_use]
    pub fn scalar_vec4_count(&self) -> u32 {
        self.scalars.len().div_ceil(4) as u32
    }

    #[must_use]
    pub fn scalar_vec4_storage(&self) -> u32 {
        let count = self.scalar_vec4_count();
        if count == 0 { 1 } else { count }
    }

    #[must_use]
    pub fn vector_base(&self) -> u32 {
        kMaterialHeaderBytes + self.scalar_vec4_storage() * 16
    }
}

#[derive(Clone, Debug, Default)]
pub struct MaterialCollectionBinding {
    pub id: u64,
    pub name: String,
    pub identifier: String,
    pub slot: u32,
    pub layout: crate::collection::CollectionLayout,
    pub content_hash: u64,
}

#[derive(Clone, Debug)]
pub struct MaterialInstruction {
    pub node: NodeId,
    pub kind: NodeKind,
    pub ty: ValueType,
    pub folded: bool,
    pub constant: Vec4,
    pub inputs: [u32; kMaxNodeInputs as usize],
    pub parameter: String,
    pub parameter_slot: u32,
    pub texture_slot: u32,
    pub texture_binding: u32,
    pub collection_id: u64,
    pub collection_slot: u32,
    pub collection_binding: u32,
    pub mask: ComponentMask,
    pub scalar: f32,
}

impl Default for MaterialInstruction {
    fn default() -> Self {
        Self {
            node: kInvalidNode,
            kind: NodeKind::Constant,
            ty: ValueType::Invalid,
            folded: false,
            constant: Vec4::default(),
            inputs: [kInvalidInstruction; kMaxNodeInputs as usize],
            parameter: String::new(),
            parameter_slot: 0,
            texture_slot: 0,
            texture_binding: 0,
            collection_id: 0,
            collection_slot: 0,
            collection_binding: kInvalidInstruction,
            mask: ComponentMask::RGBA,
            scalar: 0.0,
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct MaterialPlanOutputs {
    pub base_color: u32,
    pub metallic: u32,
    pub roughness: u32,
    pub normal: u32,
    pub emissive: u32,
    pub opacity: u32,
    pub ambient_occlusion: u32,
    pub world_position_offset: u32,
}

impl MaterialPlanOutputs {
    #[must_use]
    pub fn new() -> Self {
        Self {
            base_color: kInvalidInstruction,
            metallic: kInvalidInstruction,
            roughness: kInvalidInstruction,
            normal: kInvalidInstruction,
            emissive: kInvalidInstruction,
            opacity: kInvalidInstruction,
            ambient_occlusion: kInvalidInstruction,
            world_position_offset: kInvalidInstruction,
        }
    }

    #[must_use]
    pub fn at(&self, property: MaterialProperty) -> u32 {
        match property {
            MaterialProperty::BaseColor => self.base_color,
            MaterialProperty::Metallic => self.metallic,
            MaterialProperty::Roughness => self.roughness,
            MaterialProperty::Normal => self.normal,
            MaterialProperty::Emissive => self.emissive,
            MaterialProperty::Opacity => self.opacity,
            MaterialProperty::AmbientOcclusion => self.ambient_occlusion,
            MaterialProperty::WorldPositionOffset => self.world_position_offset,
        }
    }

    pub fn set(&mut self, property: MaterialProperty, value: u32) {
        match property {
            MaterialProperty::BaseColor => self.base_color = value,
            MaterialProperty::Metallic => self.metallic = value,
            MaterialProperty::Roughness => self.roughness = value,
            MaterialProperty::Normal => self.normal = value,
            MaterialProperty::Emissive => self.emissive = value,
            MaterialProperty::Opacity => self.opacity = value,
            MaterialProperty::AmbientOcclusion => self.ambient_occlusion = value,
            MaterialProperty::WorldPositionOffset => self.world_position_offset = value,
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct MaterialStats {
    pub nodes: u32,
    pub instructions: u32,
    pub folded_instructions: u32,
    pub texture_samples: u32,
    pub math_operations: u32,
    pub scalar_parameters: u32,
    pub vector_parameters: u32,
    pub texture_parameters: u32,
    pub collection_bindings: u32,
    pub source_bytes: u32,
}

#[derive(Clone, Debug, Default)]
pub struct MaterialPlan {
    pub instructions: Vec<MaterialInstruction>,
    pub outputs: MaterialPlanOutputs,
    pub layout: MaterialParameterLayout,
    pub switches: SwitchManifest,
    pub collections: Vec<MaterialCollectionBinding>,
    pub permutation: MaterialPermutationKey,
    pub target: MaterialTarget,
    pub stage: MaterialStage,
    pub graph_hash: u64,
    pub source_hash: u64,
    pub artifact_key: u64,
    pub source: String,
    pub stats: MaterialStats,
}

impl MaterialPlan {
    #[must_use]
    pub fn instruction(&self, index: u32) -> Option<&MaterialInstruction> {
        self.instructions.get(index as usize)
    }
}

#[derive(Clone, Debug, Default)]
pub struct MaterialCompileResult {
    pub success: bool,
    pub plan: MaterialPlan,
    pub diagnostics: Vec<MaterialDiagnostic>,
    pub graph_hash: u64,
    pub source_hash: u64,
    pub artifact_key: u64,
    pub permutation: MaterialPermutationKey,
}

impl MaterialCompileResult {
    #[must_use]
    pub fn has_errors(&self) -> bool {
        diagnostics_has_errors(&self.diagnostics)
    }

    #[must_use]
    pub fn error_text(&self) -> String {
        format_diagnostics(&self.diagnostics)
    }
}
