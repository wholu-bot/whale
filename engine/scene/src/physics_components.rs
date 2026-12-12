//! Runtime physics components, ported from `PhysicsComponents.h`
//! (RigidBody / Character / Vehicle). These carry live Jolt handles
//! and are runtime state, not serialized component payloads (the
//! serialized Joint codec lives in `extra_components.rs`). The
//! physics backend itself stays behind [`PhysicsBackend`] /
//! [`DestructionBackend`] traits — Jolt remains C++ by design.

use crate::entity::K_INVALID_ENTITY;
use crate::math::{Quat, Vec3};
use crate::registry::ComponentRegistry;

macro_rules! make_handle {
    ($name:ident, $invalid:ident) => {
        #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
        pub struct $name {
            pub index: u32,
            pub generation: u32,
        }
        impl $name {
            pub const fn new(index: u32, generation: u32) -> Self {
                Self { index, generation }
            }
            #[must_use]
            pub const fn valid(self) -> bool {
                self.index != u32::MAX
            }
            #[must_use]
            pub const fn invalid() -> Self {
                Self {
                    index: u32::MAX,
                    generation: 0,
                }
            }
        }
        impl Default for $name {
            fn default() -> Self {
                Self::invalid()
            }
        }
        pub const $invalid: $name = $name {
            index: u32::MAX,
            generation: 0,
        };
    };
}

make_handle!(BodyHandle, K_INVALID_BODY);
make_handle!(CharacterHandle, K_INVALID_CHARACTER);
make_handle!(VehicleHandle, K_INVALID_VEHICLE);
make_handle!(JointHandle, K_INVALID_JOINT);
make_handle!(DestructibleHandle, K_INVALID_DESTRUCTIBLE);

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum MotionType {
    Static = 0,
    #[default]
    Dynamic = 1,
    Kinematic = 2,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Layer {
    Static = 0,
    Dynamic = 1,
    Character = 2,
    Vehicle = 3,
    Debris = 4,
}
pub const K_LAYER_COUNT: u32 = 5;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ShapeType {
    Box,
    Sphere,
    Capsule,
    ConvexHull,
    Mesh,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ShapeDesc {
    pub ty: ShapeType,
    pub half_extents: Vec3,
    pub radius: f32,
    pub half_height: f32,
    pub density: f32,
    pub geometry_id: u64,
}

impl Default for ShapeDesc {
    fn default() -> Self {
        Self::box_(Vec3::new(0.5, 0.5, 0.5))
    }
}

impl ShapeDesc {
    #[must_use]
    pub const fn box_(half_extents: Vec3) -> Self {
        Self {
            ty: ShapeType::Box,
            half_extents,
            radius: 0.0,
            half_height: 0.0,
            density: 1000.0,
            geometry_id: 0,
        }
    }
    #[must_use]
    pub const fn sphere(radius: f32) -> Self {
        Self {
            ty: ShapeType::Sphere,
            half_extents: Vec3::new(radius, radius, radius),
            radius,
            half_height: 0.0,
            density: 1000.0,
            geometry_id: 0,
        }
    }
    #[must_use]
    pub const fn capsule(half_height: f32, radius: f32) -> Self {
        Self {
            ty: ShapeType::Capsule,
            half_extents: Vec3::new(radius, half_height + radius, radius),
            radius,
            half_height,
            density: 1000.0,
            geometry_id: 0,
        }
    }
    pub const fn convex(geometry_id: u64) -> Self {
        Self {
            ty: ShapeType::ConvexHull,
            half_extents: Vec3::new(0.5, 0.5, 0.5),
            radius: 0.0,
            half_height: 0.0,
            density: 1000.0,
            geometry_id,
        }
    }
    pub const fn mesh(geometry_id: u64) -> Self {
        Self {
            ty: ShapeType::Mesh,
            half_extents: Vec3::new(0.5, 0.5, 0.5),
            radius: 0.0,
            half_height: 0.0,
            density: 1000.0,
            geometry_id,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct BodyDesc {
    pub shape: ShapeDesc,
    pub motion: MotionType,
    pub layer: Layer,
    pub position: Vec3,
    pub rotation: Quat,
    pub user_data: u64,
    pub mass: f32,
    pub center_of_mass_offset: Vec3,
    pub friction: f32,
    pub restitution: f32,
    pub linear_damping: f32,
    pub angular_damping: f32,
    pub allow_sleep: bool,
    pub ccd: bool,
    pub sensor: bool,
    pub allow_motion_change: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BodyState {
    pub position: Vec3,
    pub rotation: Quat,
    pub linear_velocity: Vec3,
    pub angular_velocity: Vec3,
    pub active: bool,
}
impl Default for BodyState {
    fn default() -> Self {
        Self {
            position: Vec3::zero(),
            rotation: Quat::identity(),
            linear_velocity: Vec3::zero(),
            angular_velocity: Vec3::zero(),
            active: false,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct CharacterDesc {
    pub radius: f32,
    pub half_height: f32,
    pub max_slope_deg: f32,
    pub step_height: f32,
    pub mass: f32,
    pub max_strength: f32,
    pub jump_speed: f32,
    pub gravity_scale: f32,
    pub inner_body: bool,
    pub layer: Layer,
    pub user_data: u64,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CharacterState {
    pub position: Vec3,
    pub rotation: Quat,
    pub on_ground: bool,
    pub on_steep_ground: bool,
    pub active: bool,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct VehicleInput {
    pub throttle: f32,
    pub steering: f32,
    pub brake: f32,
    pub handbrake: bool,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct WheelState {
    pub position: Vec3,
    pub rotation: Quat,
    pub contact: bool,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct VehicleState {
    pub speed: f32,
    pub wheel_count: u32,
    pub active: bool,
}

pub const K_MAX_VEHICLE_WHEELS: usize = 8;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VehicleSettings {
    pub body: BodyHandle,
    pub user_data: u64,
}
impl Default for VehicleSettings {
    fn default() -> Self {
        Self {
            body: K_INVALID_BODY,
            user_data: 0,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct RigidBodyComponent {
    pub body: BodyHandle,
    pub motion: MotionType,
    pub layer: Layer,
    pub shape: ShapeDesc,
    pub mass: f32,
    pub center_of_mass_offset: Vec3,
    pub friction: f32,
    pub restitution: f32,
    pub linear_damping: f32,
    pub angular_damping: f32,
    pub allow_sleep: bool,
    pub ccd: bool,
    pub sensor: bool,
    pub allow_motion_change: bool,
    pub teleport_requested: bool,
    pub prev_position: Vec3,
    pub prev_rotation: Quat,
    pub curr_position: Vec3,
    pub curr_rotation: Quat,
}

impl Default for RigidBodyComponent {
    fn default() -> Self {
        Self {
            body: K_INVALID_BODY,
            motion: MotionType::Dynamic,
            layer: Layer::Dynamic,
            shape: ShapeDesc::default(),
            mass: 0.0,
            center_of_mass_offset: Vec3::zero(),
            friction: 0.5,
            restitution: 0.0,
            linear_damping: 0.05,
            angular_damping: 0.05,
            allow_sleep: true,
            ccd: false,
            sensor: false,
            allow_motion_change: false,
            teleport_requested: false,
            prev_position: Vec3::zero(),
            prev_rotation: Quat::identity(),
            curr_position: Vec3::zero(),
            curr_rotation: Quat::identity(),
        }
    }
}

impl RigidBodyComponent {
    #[must_use]
    pub fn interpolated_position(&self, alpha: f32) -> Vec3 {
        self.prev_position + (self.curr_position - self.prev_position) * alpha
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct CharacterComponent {
    pub character: CharacterHandle,
    pub radius: f32,
    pub half_height: f32,
    pub max_slope_deg: f32,
    pub step_height: f32,
    pub mass: f32,
    pub max_strength: f32,
    pub jump_speed: f32,
    pub gravity_scale: f32,
    pub inner_body: bool,
    pub desired_velocity: Vec3,
    pub want_jump: bool,
    pub on_ground: bool,
    pub on_steep_ground: bool,
}

impl Default for CharacterComponent {
    fn default() -> Self {
        Self {
            character: K_INVALID_CHARACTER,
            radius: 0.3,
            half_height: 0.6,
            max_slope_deg: 50.0,
            step_height: 0.4,
            mass: 70.0,
            max_strength: 250.0,
            jump_speed: 5.5,
            gravity_scale: 1.0,
            inner_body: true,
            desired_velocity: Vec3::zero(),
            want_jump: false,
            on_ground: false,
            on_steep_ground: false,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct VehicleComponent {
    pub vehicle: VehicleHandle,
    pub body_entity: crate::entity::Entity,
    pub settings: VehicleSettings,
    pub input: VehicleInput,
    pub state: VehicleState,
    pub wheels: [WheelState; K_MAX_VEHICLE_WHEELS],
    pub wheel_count: u32,
    pub steering_assist: bool,
    pub steer_ramp_rate: f32,
}

impl Default for VehicleComponent {
    fn default() -> Self {
        Self {
            vehicle: K_INVALID_VEHICLE,
            body_entity: K_INVALID_ENTITY,
            settings: VehicleSettings::default(),
            input: VehicleInput::default(),
            state: VehicleState::default(),
            wheels: [WheelState::default(); K_MAX_VEHICLE_WHEELS],
            wheel_count: 0,
            steering_assist: true,
            steer_ramp_rate: 4.5,
        }
    }
}

/// Backend contract used by the scene sync systems. Implementations
/// wrap the Jolt world (kept in C++) or a test fake.
pub trait PhysicsBackend {
    fn create_body(&mut self, desc: &BodyDesc) -> BodyHandle;
    fn destroy_body(&mut self, handle: BodyHandle);
    fn set_body_position(
        &mut self,
        handle: BodyHandle,
        position: Vec3,
        rotation: Quat,
        teleport: bool,
    );
    fn move_kinematic(&mut self, handle: BodyHandle, position: Vec3, rotation: Quat, dt: f32);
    fn get_body_state(&self, handle: BodyHandle) -> BodyState;
    fn set_body_linear_velocity(&mut self, handle: BodyHandle, velocity: Vec3);
    fn body_slot_handles(&self) -> Vec<BodyHandle>;
    fn body_user_data(&self, handle: BodyHandle) -> u64;

    fn create_character(
        &mut self,
        desc: &CharacterDesc,
        position: Vec3,
        rotation: Quat,
    ) -> CharacterHandle;
    fn destroy_character(&mut self, handle: CharacterHandle);
    fn set_character_input(
        &mut self,
        handle: CharacterHandle,
        desired_velocity: Vec3,
        want_jump: bool,
    );
    fn get_character_state(&self, handle: CharacterHandle) -> CharacterState;
    fn character_slot_handles(&self) -> Vec<CharacterHandle>;
    fn character_user_data(&self, handle: CharacterHandle) -> u64;

    fn create_vehicle(&mut self, settings: &VehicleSettings) -> VehicleHandle;
    fn destroy_vehicle(&mut self, handle: VehicleHandle);
    fn set_vehicle_input(&mut self, handle: VehicleHandle, input: VehicleInput);
    fn get_vehicle_state(&self, handle: VehicleHandle) -> VehicleState;
    fn get_wheel_state(&self, handle: VehicleHandle, wheel: u32, out: &mut WheelState) -> bool;
    fn vehicle_slot_handles(&self) -> Vec<VehicleHandle>;
    fn vehicle_user_data(&self, handle: VehicleHandle) -> u64;

    fn create_joint(&mut self, desc: &crate::extra_components::JointDesc) -> JointHandle;
    fn destroy_joint(&mut self, handle: JointHandle);
    fn joint_slot_handles(&self) -> Vec<JointHandle>;
    fn joint_user_data(&self, handle: JointHandle) -> u64;

    /// Optional raycast used by the behavior-tree visibility probe.
    /// Returns true when something blocks the segment.
    fn raycast_blocked(&self, _from: Vec3, _to: Vec3) -> bool {
        false
    }
}

/// Debris user-data tagging (mirrors physics `make_debris_user_data`).
pub const K_DEBRIS_USER_DATA_BIT: u64 = 1 << 63;
#[must_use]
pub const fn make_debris_user_data(serial: u64) -> u64 {
    K_DEBRIS_USER_DATA_BIT | serial
}
#[must_use]
pub const fn is_debris_user_data(user_data: u64) -> bool {
    user_data & K_DEBRIS_USER_DATA_BIT != 0
}

/// Destruction backend contract (wraps physics::DestructionSystem).
pub trait DestructionBackend {
    type Asset: Clone;
    fn find_asset(&self, hash: u64) -> Option<&Self::Asset>;
    fn create(
        &mut self,
        body: BodyHandle,
        asset: &Self::Asset,
        settings: &DestructibleSettings,
        user_data: u64,
    ) -> DestructibleHandle;
    fn alive(&self, handle: DestructibleHandle) -> bool;
    fn apply_damage(&mut self, handle: DestructibleHandle, damage: f32) -> bool;
    fn apply_impact(&mut self, handle: DestructibleHandle, impulse: Vec3, point: Vec3) -> bool;
    fn break_now(&mut self, handle: DestructibleHandle, point: Vec3) -> bool;
    fn update(&mut self, dt: f32, focus: Vec3);
    fn slot_handles(&self) -> Vec<DestructibleHandle>;
    fn user_data(&self, handle: DestructibleHandle) -> u64;
    fn health(&self, handle: DestructibleHandle) -> f32;
    fn max_health(&self, handle: DestructibleHandle) -> f32;
    fn is_broken(&self, handle: DestructibleHandle) -> bool;
    fn debris_count(&self, handle: DestructibleHandle) -> u32;
    fn live_debris_mass(&self, handle: DestructibleHandle) -> f32;
    fn remove(&mut self, handle: DestructibleHandle) -> bool;
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DestructibleSettings {
    pub health: f32,
    pub impact_threshold: f32,
    pub damage_per_impulse: f32,
    pub break_impulse: f32,
    pub max_live_debris: u32,
    pub debris_lifetime: f32,
    pub eviction_distance: f32,
    pub sleep_grace: f32,
    pub eviction_policy: crate::extra_components::DebrisEvictionPolicy,
    pub inherit_velocity: bool,
    pub evict_when_asleep: bool,
    pub allow_secondary_fracture: bool,
    pub chunk_health_per_kg: f32,
}

impl Default for DestructibleSettings {
    fn default() -> Self {
        Self {
            health: 100.0,
            impact_threshold: 0.0,
            damage_per_impulse: 1.0,
            break_impulse: 2.0,
            max_live_debris: 64,
            debris_lifetime: 10.0,
            eviction_distance: 100.0,
            sleep_grace: 2.0,
            eviction_policy: crate::extra_components::DebrisEvictionPolicy::OldestFirst,
            inherit_velocity: true,
            evict_when_asleep: true,
            allow_secondary_fracture: true,
            chunk_health_per_kg: 40.0,
        }
    }
}

fn save_empty(
    _value: &dyn std::any::Any,
    _w: &mut crate::binary::BinaryWriter,
    _to_serial: crate::registry::ToSerial,
) {
}
fn load_empty(
    _r: &mut crate::binary::BinaryReader,
    _size: u32,
    _value: &mut dyn std::any::Any,
    _from_serial: crate::registry::FromSerial,
) -> bool {
    true
}

/// Registers the runtime-only system components. Not called by
/// `Scene::new`, so serialized payloads are unchanged; hosts that run
/// the sync systems call this once.
pub fn register_runtime_components(registry: &mut ComponentRegistry) {
    registry.register::<RigidBodyComponent>("RigidBodyComponent", 1, false, save_empty, load_empty);
    registry.register::<CharacterComponent>("CharacterComponent", 1, false, save_empty, load_empty);
    registry.register::<VehicleComponent>("VehicleComponent", 1, false, save_empty, load_empty);
}
