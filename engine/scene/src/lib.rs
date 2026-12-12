//! Whale scene port: entity registry, hierarchy, component codecs,
//! WHLS binary serialization and `whalescene` JSON serialization,
//! plus the fixed-step systems (animation, physics sync, navigation,
//! behavior tree, destruction sync) over backend traits.

#![deny(unsafe_code)]
#![allow(non_upper_case_globals)]

pub mod ffi;

pub mod animation_system;
pub mod behavior_system;
pub mod behavior_tree;
pub mod binary;
pub mod binary_scene;
pub mod codecs;
pub mod components;
pub mod destruction_sync_system;
pub mod entity;
pub mod extra_components;
pub mod hlod;
pub mod json;
pub mod json_scene;
pub mod math;
pub mod mosaic;
pub mod mosaic_hlod;
pub mod navigation_system;
pub mod physics_components;
pub mod physics_sync_system;
pub mod pvs;
pub mod registry;
pub mod scheduler;
pub mod simulation;
pub mod sparseset;
pub mod streaming;
pub mod world_asset;
pub mod systems;
pub mod transform_system;
pub mod view;

pub use animation_system::{
    AnimationClip, AnimationLibrary, AnimationPlayer, AnimationPlayerComponent, AnimationSystem,
    RootMotionDelta, RootMotionKey, SkeletonComponent, register_animation_components,
};
pub use behavior_system::BehaviorTreeSystem;
pub use behavior_tree::{
    BehaviorTree, BehaviorTreeRuntime, Blackboard, BtAction, BtContext, BtEffect, BtNode, BtStatus,
    BtValue,
};
pub use binary::{BinaryReader, BinaryWriter, read_numeric_array, write_numeric_array};
pub use binary_scene::{K_SCENE_FORMAT_VERSION, K_SCENE_MAGIC, load_scene, save_scene};
pub use codecs::register_scene_components;
pub use components::{
    BehaviorTreeComponent, DecalComponent, HiddenTag, NameComponent, RenderableComponent,
    TransformComponent, VisibleTag,
};
pub use destruction_sync_system::DestructionSyncSystem;
pub use entity::{
    Entity, K_ENTITY_FIRST_VERSION, K_ENTITY_LAST_VERSION, K_ENTITY_MAX_INDEX, K_INVALID_ENTITY,
    K_INVALID_SERIAL_ENTITY, entity_index, entity_is_null, entity_version, next_entity_version,
    pack_entity,
};
pub use extra_components::{
    AgentStatus, AudioBus, AudioListenerComponent, AudioReverbZoneComponent, AudioReverbZoneShape,
    AudioSourceComponent, AudioState, BodyHandle as SceneBodyHandle, DebrisEvictionPolicy,
    DestructibleComponent, DestructibleHandle, JointComponent, JointDesc, JointHandle,
    JointMotorMode, JointMotorSettings, JointType, K_AUDIO_BUS_COUNT, K_INVALID_AUDIO_VOICE,
    K_NAV_ALL_FLAGS, NavAgentComponent, NavMeshComponent, audio_bus_name,
};
pub use hlod::{
    HlodBuildSettings, HlodCollisionDraw, HlodCollisionShape, HlodDraw, HlodFrame, HlodHandoff,
    HlodProxy, HlodSourceItem, HlodStats, HlodSwitchSettings, HlodTransitionMeasure,
    IHlodProxyProvider, K_INVALID_HLOD_ID, build_hlod_proxies,
};
pub use mosaic::{
    cell_coord_hash, generation_completion_enabled, set_generation_completion_enabled,
    write_file_atomic, CellCoord, CellGrid, CellGridConfig, CellLod, CellReadResult,
    CellReadStatus, CellRepresentation, CellSource, CellStreamState, DirectoryCellSource,
    HlodHandoffConfig, InMemoryCellSource, Mosaic, StreamingCensus, StreamingConfig,
    StreamingStats, UploadPlanItem, UploadQueue,
};
pub use mosaic_hlod::{MosaicHlod, MosaicHlodConfig, MosaicHlodStats};
pub use streaming::{
    make_mosaic_source, make_player_controller_source, streaming_radius_for_range,
    PredictedStreamingSource, StreamingFocus, StreamingSource, StreamingSourceConfig,
    StreamingSourceKind, StreamingSourceManager,
};
pub use world_asset::{
    make_actor_guid, ActorFileCellSource, ActorGuid, ActorRecord, DataLayerDefinition,
    DataLayerPolicy, DataLayerRegistry, IdentityResolution, WorldAsset, WorldAssetConfig,
    K_ACTOR_IDENTITY_COLLISION_REFUSED, K_ACTOR_IDENTITY_MAX_SALTS,
};
pub use json::{JsonParser, JsonValue};
pub use json_scene::{
    K_SCENE_JSON_FORMAT, K_SCENE_JSON_MIN_VERSION, K_SCENE_JSON_VERSION, PreparedScene,
    SceneComponentCodec, SceneSerializationOptions, SceneTextExtension, count_scene_json_entities,
    is_scene_json, load_scene_json, load_scene_json_additive, prepare_scene, save_scene_json,
};
pub use math::{Aabb, Mat4, Quat, Transform, Vec2, Vec3, Vec4};
pub use navigation_system::{
    DebugLine as NavDebugLine, NavAgentController, NavDebugDrawOptions, NavEdge, NavMeshGraph,
    NavPath, NavigationSystem,
};
pub use physics_components::{
    BodyDesc, BodyHandle as PhysicsBodyHandle, BodyState, CharacterComponent, CharacterDesc,
    CharacterHandle, CharacterState, DestructibleHandle as PhysicsDestructibleHandle,
    DestructibleSettings, DestructionBackend, JointHandle as PhysicsJointHandle, K_INVALID_BODY,
    K_INVALID_CHARACTER, K_INVALID_DESTRUCTIBLE, K_INVALID_JOINT, K_INVALID_VEHICLE,
    K_MAX_VEHICLE_WHEELS, Layer, MotionType, PhysicsBackend, RigidBodyComponent, ShapeDesc,
    ShapeType, VehicleComponent, VehicleHandle, VehicleInput, VehicleSettings, VehicleState,
    WheelState, register_runtime_components,
};
pub use physics_sync_system::PhysicsSyncSystem;
pub use pvs::{BspPlane, BspPvs, OrientedPlane, Portal, PortalPvs, PvsSolver, aabb_center};
pub use registry::{ComponentInfo, ComponentRegistry, Hierarchy, Scene};
pub use scheduler::{
    CommandBuffer, K_SYSTEM_STAGE_COUNT, SystemAccess, SystemDesc, SystemScheduler, SystemStage,
};
pub use simulation::{SimulationConfig, SimulationLoop, StepPhases};
pub use sparseset::{K_SPARSE_EMPTY_CELL, K_SPARSE_PAGE_SIZE, SparseSet, TagSet};
pub use systems::{
    K_SYSTEM_PHASE_COUNT, SceneSystem, SystemCollection, SystemPhase, SystemRunReport,
    system_phase_name,
};
pub use transform_system::{TransformSystem, decompose_matrix};
pub use view::View;

#[cfg(test)]
mod tests;
