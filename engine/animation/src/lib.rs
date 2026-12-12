//! Whale animation port, split by concern:
//! `math`, `skeleton` (skeleton+clip types), `pose`, `sampler`, `blend`
//! (1D/2D), `events`, `sync`, `montage`, `player` (+snapshot),
//! `statemachine`, `ik`, `graph`, `motion` (database/query/matcher + KD-tree),
//! `controlrig`, `footground`, `footplacement`, `retarget`, `motionbuild`.

#![deny(unsafe_code)]
#![allow(non_upper_case_globals)]
// Signatures mirror the C++ free functions (many explicit params), negated
// float comparisons mirror the C++ NaN-fails-closed guards, and the 4x4
// matrix elimination indexes a fixed [4][8] array by row/col.
#![allow(clippy::too_many_arguments)]
#![allow(clippy::neg_cmp_op_on_partial_ord)]
#![allow(clippy::needless_range_loop)]

pub mod ffi;

pub mod blend;
pub mod controlrig;
pub mod events;
pub mod face;
pub mod facelod;
pub mod footground;
pub mod footplacement;
pub mod graph;
pub mod ik;
pub mod math;
pub mod montage;
pub mod morph;
pub mod motion;
pub mod motionbuild;
pub mod player;
pub mod pose;
pub mod retarget;
pub mod sampler;
pub mod skeleton;
pub mod statemachine;
pub mod sync;

pub use blend::{
    BlendSample, BlendSample2D, BlendSpace1D, BlendSpace2D, BlendTriangle, WeightedBlendSample,
};
pub use controlrig::{
    ControlRig, K_INVALID_RIG_CHAIN, K_RIG_MAX_CHAIN_BONES, RigAsset, RigAxisFilter, RigChain,
    RigOp, RigOpType, rig_global_matrix, rig_global_position, rig_local_transform,
    rig_skeleton_fingerprint,
};
pub use events::{append_events, collect_events, has_notify_state, sort_events};
pub use face::{
    apply_face_expression, apply_procedural_face, blink_weight, breath_phase, evaluate_face_rig,
    evaluate_procedural_face, face_expression_default, face_hash01, face_region_color,
    face_region_name, face_shape_index, find_face_expression, find_face_shape,
    find_face_shape_by_index, make_demo_lip_flap_track, saccade_gaze, sample_lip_flap, BlinkParams,
    BreathParams, FaceExpression, FaceKey, FaceRegion, FaceRig, FaceRigInput, FaceShape,
    FaceWeights, K_FACE_EXPRESSIONS, K_FACE_REGION_COUNT, K_FACE_SHAPE_COUNT, K_FACE_SHAPES,
    K_INVALID_FACE_SHAPE, LipFlapTrack, Phoneme, PhonemeEvent, ProceduralFaceParams,
    ProceduralFaceState, SaccadeParams,
};
pub use facelod::{
    default_face_lod_model, face_lod_screen_error, select_face_lod, solve_face_morph_frame,
    FaceLodDecision, FaceLodInput, FaceLodLevel, FaceLodModel, FaceLodState, FaceMorphFrameStats,
    K_FACE_LOD_MAX_LEVELS,
};
pub use morph::{
    apply_morph_weight_set, apply_morphs, apply_morphs_selected, clamp_morph_weights,
    combine_morph_weights, evaluate_morph_correctives, morph_delta_finite, morph_reaches_submesh,
    reset_morph_weights, select_active_morphs, set_morph_lod_range, skin_morph_vertices,
    validate_morph_corrective_set, validate_morph_set, validate_morph_weight_set, MorphActiveBudget,
    MorphActiveSet, MorphBufferAccess, MorphBufferMode, MorphBufferSettings, MorphBufferState,
    MorphBufferStats, MorphCombine, MorphCorrective, MorphCorrectiveMode, MorphCorrectiveSet,
    MorphCorrectiveStats, MorphDelta, MorphMaterialFallback, MorphMaterialFallbackConfig,
    MorphMaterialFallbackStats, MorphMaterialSection, MorphSet, MorphSubmeshRange, MorphTarget,
    MorphVertex, MorphWeightKey, MorphWeightSet, MorphWeightSetStats, K_MORPH_EPSILON,
    K_MORPH_LOD_COUNT, K_MORPH_MAX_TARGETS,
};
pub use footground::{
    FootGroundField, FootGroundPrimitive, FootGroundPrimitiveKind, FootGroundQuery,
    FootGroundSample, acceptable_normal,
};
pub use footplacement::{
    FootPlacement, FootPlacementReport, FootPlacementRig, FootPlacementSettings, FootPlantPhase,
    FootPlantResult, FootPlantSettings, FootPlantState, FootPlantTracker,
};
pub use graph::{
    AnimationGraph, GraphBlendSample, GraphBlendSample2D, GraphNode, GraphNodeType,
    K_INVALID_GRAPH_NODE,
};
pub use ik::{
    ChainIkSettings, FootIkSettings, FullBodyIk, FullBodyIkRig, FullBodyIkSettings,
    FullBodyIkTargets, HandIkSettings, IkChainSolver, K_IK_MAX_CHAIN_BONES,
    PoleVectorAngleContribution, TwoBoneIkSettings, build_ik_chain, pole_vector_blend_twist,
    pole_vector_compress_angle, pole_vector_stretch_fade, pole_vector_stretch_ratio, solve_ccd,
    solve_chain_ik, solve_fabrik, solve_foot_ik_settings, solve_foot_ik_target, solve_hand_ik,
    solve_two_bone, solve_two_bone_pose, solve_two_bone_settings,
};
pub use math::{
    Mat4, Quat, Transform, Vec2, Vec3, Vec4, clamp, decompose, lerp, quat_from_rotation,
    quat_from_to,
};
pub use montage::{
    K_INVALID_MONTAGE_SECTION, MontageAsset, MontageInertializationStats, MontageSection,
    MontageSlot,
};
pub use motion::{
    K_KD_NEIGHBOUR_COUNT, K_MAX_MOTION_KD_DEPTH, K_MOTION_INVALID_POSE, K_MOTION_SAMPLE_RATE,
    MotionAsset, MotionBakeOptions, MotionDatabase, MotionFeatureKind, MotionFeatureSpec,
    MotionHistoryEntry, MotionIntent, MotionKdNode, MotionMatcher, MotionPose, MotionQuery,
    MotionSchema, MotionSearchBackend, MotionSearchOptions, MotionSearchResult, MotionSearchStats,
    TAG_CROUCH, TAG_IDLE, TAG_JUMP, TAG_MIRROR, TAG_RUN, TAG_SPRINT, TAG_STRAFE, TAG_TURN,
    TAG_WALK, bake_motion_database, build_motion_kd_tree, build_motion_query,
    decode_motion_database, encode_motion_database, extract_motion_features,
    make_default_motion_schema, motion_database_hash, motion_frame_cost, motion_play_rate,
    motion_schema_hash, motion_skeleton_hash, motion_tag_from_name, motion_tag_list,
    motion_tag_name, search_motion_database, search_motion_database_backend,
    search_motion_database_ranked, search_motion_database_ranked_backend,
};
pub use motionbuild::{
    MotionBuildManifest, MotionBuildResult, MotionClipSource, MotionManifestAsset,
    MotionManifestGroup, MotionMirrorMap, bake_motion_database_from_sources,
    build_motion_mirror_map, encode_motion_manifest, mirror_motion_clip, motion_manifest_path,
    save_motion_manifest,
};
pub use player::{AnimationSnapshot, Player, RootMotionDelta};
pub use pose::{
    BoneMask, Pose, apply_additive, apply_additive_bone_mask, apply_additive_masked, blend_pose,
    blend_pose_bone_mask, blend_pose_masked, bone_mask_guard_enabled, bone_mask_stale_updates,
    bone_mask_zeroed_weights, compose_global, compose_global_transforms, compose_palette,
    fill_bone_mask, make_additive, make_additive_bind, reset_bone_mask_stats, set_bone_mask_guard,
    set_subtree_mask,
};
pub use retarget::{
    IkBlendToSourceBodyPointsConfig, IkPoleVectorBody, IkPoleVectorStretchFixConfig,
    IkRetargetChainPair, IkRetargetOptions, IkRetargeter, RetargetBonePair, RetargetBuildReport,
    RetargetLodStats, RetargetMap, RetargetOptions, folded_bone_name, retarget_sample_clip,
    retarget_time,
};
pub use sampler::{sample_clip, sample_clip_pose, sample_root, sample_track, wrap_clip_time};
pub use skeleton::{
    AnimEvent, AnimEventKind, Bone, BoneDesc, BoneIndex, Clip, Interpolation, K_INVALID_BONE,
    K_INVALID_CLIP, K_MAX_BONES, Skeleton, SyncMarker, SyncMethod, Track, TrackPath, hash_name,
};
pub use statemachine::{
    CompareOp, Condition, Parameter, ParameterSet, ParameterType, State, StateMachine,
    StateMachineRuntime, Transition, evaluate_condition, update_state_machine,
};
pub use sync::{SyncGroup, normalized_phase, sort_sync_markers, sync_clip_time};

#[cfg(test)]
mod tests;
