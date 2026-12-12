//! Whale material port, split by concern:
//! `hash`, `types`, `graph`, `diagnostics`, `collection`, `permutation`,
//! `compiler` (plan + folding), `source` (GLSL/HLSL emission), `eval`
//! (CPU plan interpreter), `cache` (LRU artifact cache).
//! No C++ glue is inlined here.

#![deny(unsafe_code)]
#![allow(non_upper_case_globals)]

pub mod cache;
pub mod closure;
pub mod collection;
pub mod compiler;
pub mod diagnostics;
pub mod eval;
pub mod ffi;
pub mod graph;
pub mod hash;
pub mod instance;
pub mod permutation;
pub mod plan;
pub mod serialization;
pub mod source;
pub mod types;

pub use cache::{MaterialCache, MaterialCacheStats};
pub use closure::{
    ClosureComposite, ClosureContribution, ClosureMaterial, ClosureType, MaterialClosure,
    closure_directional_albedo, closure_effective_f0, closure_fresnel, closure_ior_f0,
    compile_closure_material, evaluate_closure_material, read_closure_node, write_closure_node,
};
pub use collection::{
    CollectionLayout, CollectionParameter, MaterialCollectionDesc, ParameterCollection,
};
pub use compiler::{
    MaterialCollectionBinding, MaterialCompileOptions, MaterialCompileResult, MaterialInstruction,
    MaterialParameter, MaterialParameterLayout, MaterialPlan, MaterialPlanOutputs, MaterialStage,
    MaterialStats, MaterialTarget, compile_material, kInvalidInstruction, kMaterialCompilerVersion,
    kMaterialHeaderBytes, material_artifact_key,
};
pub use diagnostics::{
    DiagnosticCode, DiagnosticSeverity, MaterialDiagnostic, count_severity, format_diagnostic,
    format_diagnostics, has_errors,
};
pub use eval::{
    MaterialCollectionValues, MaterialParameterValues, MaterialSampleInputs, MaterialSurfaceValue,
    evaluate_material, evaluate_plan,
};
pub use graph::{
    Edge, InputSpec, MaterialGraph, MaterialProperty, Node, NodeId, NodeKind, NodeKindInfo,
    OutputConnection, PinId, make_pin_id, node_input_index, node_kind_info, pin_index, pin_node,
};
pub use hash::{hash_bool, hash_bytes, hash_f32, hash_string, hash_u32, hash_u64};
pub use instance::{
    MaterialDefinition, MaterialInstance, ResolvedTexture, ResolvedValue, ScalarOverride,
    StaticSwitchValueOverride, TextureOverride, VectorOverride,
};
pub use permutation::{
    MaterialPermutationKey, StaticSwitch, SwitchManifest, UBER_FLAG_ALPHA_MASK, UBER_FLAG_TOON,
    UBER_PERMUTATION_ALPHA_MASK, UBER_PERMUTATION_TOON, make_permutation_key,
    uber_shader_permutation,
};
pub use serialization::{
    MaterialDocument, load_lamina_scene_extension, parse_material_document,
    save_lamina_scene_extension, serialize_material_document,
};
pub use types::{
    ComponentMask, ValueType, Vec2, Vec3, Vec4, can_promote, convert_value, promote_numeric,
};

#[cfg(test)]
mod tests;
