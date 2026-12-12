//! Whale physics glue port: value types, layer collision/predicate logic,
//! PhysicsConfig, shape geometry registry, snapshot capture/restore
//! contract, fracture assets + generation, destruction settings/component.
//! Jolt-backed simulation (PhysicsWorld, Character, Vehicle, Joints,
//! Queries, DestructionSystem runtime) stays in C++ by design.

#![deny(unsafe_code)]
#![allow(non_upper_case_globals)]

pub mod ffi;

pub mod destruction;
pub mod fracture;
pub mod math;
pub mod obb;
pub mod partition;
pub mod rayhit;
pub mod shapes;
pub mod snapshot;
pub mod spring;
pub mod sweep;
pub mod types;

pub use destruction::{
    ContactIngestionResult, DebrisEvictionPolicy, DebrisEvictionReason, DebrisFadeEvent,
    DebrisSnapshot, DestructibleComponent, DestructibleSettings, HullColliderStats,
    K_MAX_PENDING_DESTRUCTION_EVENTS, RadialField, RadialFieldResult, pick_eviction,
};
pub use fracture::{
    FractureAsset, FractureChunk, FractureGenerationParams, FractureGenerationResult,
    FracturePattern, K_FRACTURE_FORMAT_VERSION, K_MAX_FRACTURE_CHUNKS, K_MAX_FRACTURE_DEPTH,
    K_MAX_VORONOI_CHUNKS, K_NO_CHUNK_PARENT, fracture_asset_hash, fracture_pattern_name,
    generate_fracture, load_fracture_asset, validate_fracture_structure,
};
pub use math::{Aabb, Extent, Quat, Vec2, Vec3, Vec4};
pub use obb::OrientedBox;
pub use partition::{
    CellCoord, CellId, CellRequest, CellState, CollisionSafeKey, CollisionStats, EntityId, Grid,
    GridDesc, Partition, StreamingSource,
};
pub use spring::{SpringParams, SpringState};
pub use shapes::{ShapeKey, ShapeRegistry};
pub use snapshot::{BodySnapshot, JointSnapshot, PhysicsSnapshot, SnapshotWorld};
pub use types::{
    ActivationEvent, ActivationPhase, BodyDesc, BodyHandle, BodyState, CharacterDesc,
    CharacterHandle, CharacterState, ContactEvent, ContactPhase, DebugDrawOptions, DebugLine,
    DebugLineList, DestructibleHandle, GroundState, JointDesc, JointHandle, JointMotorMode,
    JointMotorSettings, JointState, JointType, K_DEBRIS_USER_DATA_BIT, K_DEFAULT_QUERY_MASK,
    K_INVALID_BODY, K_INVALID_CHARACTER, K_INVALID_DESTRUCTIBLE, K_INVALID_JOINT,
    K_INVALID_VEHICLE, K_LAYER_COUNT, K_MAX_VEHICLE_WHEELS, Layer, LayerMask, MotionType,
    OverlapHit, PhysicsConfig, QueryFilter, RayHit, ShapeDesc, ShapeType, SweepHit, VehicleDesc,
    VehicleDifferentialDesc, VehicleEngineDesc, VehicleHandle, VehicleInput, VehicleState,
    VehicleTransmissionDesc, WheelDesc, WheelState, debris_user_data_serial, default_vehicle_body,
    default_wheeled_vehicle, is_debris_user_data, layer_bit, layer_from_u32, layers_collide,
    layers_collide_u32, make_debris_user_data,
};

#[cfg(test)]
mod tests;
