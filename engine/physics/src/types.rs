//! Physics value types, ported from `PhysicsTypes.h` and `PhysicsConfig.h`.
//! Jolt-backed simulation itself stays in C++; this module is the exact
//! data contract shared between ECS and the physics world.

use crate::math::{Quat, Vec3};

macro_rules! slot_handle {
    ($name:ident, $invalid:ident) => {
        #[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
        pub struct $name {
            pub index: u32,
            pub generation: u32,
        }
        impl $name {
            pub const fn new(index: u32, generation: u32) -> Self {
                Self { index, generation }
            }
            pub const fn valid(&self) -> bool {
                self.generation != 0
            }
        }
        pub const $invalid: $name = $name {
            index: 0,
            generation: 0,
        };
    };
}
slot_handle!(BodyHandle, K_INVALID_BODY);
slot_handle!(CharacterHandle, K_INVALID_CHARACTER);
slot_handle!(JointHandle, K_INVALID_JOINT);
slot_handle!(VehicleHandle, K_INVALID_VEHICLE);
slot_handle!(DestructibleHandle, K_INVALID_DESTRUCTIBLE);

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum MotionType {
    Static = 0,
    Kinematic = 1,
    #[default]
    Dynamic = 2,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Layer {
    Static = 0,
    Dynamic = 1,
    Character = 2,
    Sensor = 3,
    Debris = 4,
    Count = 5,
}
pub const K_LAYER_COUNT: u32 = 5;
pub const fn layer_bit(layer: Layer) -> u32 {
    1u32 << (layer as u32)
}
pub fn layer_from_u32(v: u32) -> Option<Layer> {
    match v {
        0 => Some(Layer::Static),
        1 => Some(Layer::Dynamic),
        2 => Some(Layer::Character),
        3 => Some(Layer::Sensor),
        4 => Some(Layer::Debris),
        _ => None,
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct LayerMask {
    pub bits: u32,
}
impl LayerMask {
    pub const fn new(bits: u32) -> Self {
        Self { bits }
    }
    pub const fn all() -> Self {
        Self {
            bits: (1u32 << K_LAYER_COUNT) - 1,
        }
    }
    pub const fn of(layer: Layer) -> Self {
        Self {
            bits: layer_bit(layer),
        }
    }
    pub const fn empty(&self) -> bool {
        self.bits == 0
    }
    pub const fn test(&self, layer: Layer) -> bool {
        (self.bits & layer_bit(layer)) != 0
    }
    pub const fn contains_any(&self, other: LayerMask) -> bool {
        (self.bits & other.bits) != 0
    }
    pub const fn any_moving(&self) -> bool {
        (self.bits
            & (layer_bit(Layer::Dynamic)
                | layer_bit(Layer::Character)
                | layer_bit(Layer::Sensor)
                | layer_bit(Layer::Debris)))
            != 0
    }
}
impl std::ops::BitOr for LayerMask {
    type Output = Self;
    fn bitor(self, o: Self) -> Self {
        Self::new(self.bits | o.bits)
    }
}
impl std::ops::BitAnd for LayerMask {
    type Output = Self;
    fn bitand(self, o: Self) -> Self {
        Self::new(self.bits & o.bits)
    }
}
impl std::ops::BitOrAssign for LayerMask {
    fn bitor_assign(&mut self, o: Self) {
        self.bits |= o.bits;
    }
}
impl std::ops::BitAndAssign for LayerMask {
    fn bitand_assign(&mut self, o: Self) {
        self.bits &= o.bits;
    }
}
pub const K_DEFAULT_QUERY_MASK: LayerMask = LayerMask {
    bits: layer_bit(Layer::Static) | layer_bit(Layer::Dynamic) | layer_bit(Layer::Character),
};

pub const K_DEBRIS_USER_DATA_BIT: u64 = 1u64 << 63;
pub const fn make_debris_user_data(serial: u64) -> u64 {
    K_DEBRIS_USER_DATA_BIT | (serial & (K_DEBRIS_USER_DATA_BIT - 1))
}
pub const fn is_debris_user_data(user_data: u64) -> bool {
    (user_data & K_DEBRIS_USER_DATA_BIT) != 0
}
pub const fn debris_user_data_serial(user_data: u64) -> u64 {
    user_data & (K_DEBRIS_USER_DATA_BIT - 1)
}

/// Symmetric collision matrix from `Layers.cpp`.
const COLLISION_MATRIX: [[bool; 5]; 5] = [
    [false, true, true, false, true],
    [true, true, true, true, true],
    [true, true, false, true, true],
    [false, true, true, false, false],
    [true, true, true, false, false],
];
pub fn layers_collide(a: Layer, b: Layer) -> bool {
    COLLISION_MATRIX[a as usize][b as usize]
}
pub fn layers_collide_u32(a: u32, b: u32) -> bool {
    match (layer_from_u32(a), layer_from_u32(b)) {
        (Some(x), Some(y)) => layers_collide(x, y),
        _ => false,
    }
}

/// Pure query-filter predicates mirrored from the Jolt-side filters in
/// `Layers.h` (broadphase/object-layer/body), without Jolt types.
#[derive(Clone, Copy, Debug)]
pub struct QueryFilter {
    pub mask: LayerMask,
    pub ignore_user_data: u64,
    pub ignore_user_data_b: u64,
    pub include_sensors: bool,
    pub back_faces: bool,
}
impl Default for QueryFilter {
    fn default() -> Self {
        Self {
            mask: K_DEFAULT_QUERY_MASK,
            ignore_user_data: 0,
            ignore_user_data_b: 0,
            include_sensors: false,
            back_faces: false,
        }
    }
}
impl QueryFilter {
    pub fn should_collide_broadphase(&self, layer: Layer) -> bool {
        if layer == Layer::Static {
            self.mask.test(Layer::Static)
        } else {
            self.mask.any_moving()
        }
    }
    pub fn should_collide_object_layer(&self, layer: Option<Layer>) -> bool {
        match layer {
            None => false,
            Some(l) => {
                if !self.mask.test(l) {
                    return false;
                }
                l != Layer::Sensor || self.include_sensors
            }
        }
    }
    pub fn should_collide_body(&self, user_data: u64, is_sensor: bool) -> bool {
        if self.ignore_user_data != 0 && user_data == self.ignore_user_data {
            return false;
        }
        if self.ignore_user_data_b != 0 && user_data == self.ignore_user_data_b {
            return false;
        }
        if is_sensor && !self.include_sensors {
            return false;
        }
        true
    }
}

#[derive(Clone, Copy, Debug)]
pub struct PhysicsConfig {
    pub max_bodies: u32,
    pub max_body_pairs: u32,
    pub max_contact_constraints: u32,
    pub temp_allocator_bytes: usize,
    pub max_jobs: u32,
    pub max_barriers: u32,
    pub worker_threads: i32,
    pub gravity: Vec3,
}
impl Default for PhysicsConfig {
    fn default() -> Self {
        Self {
            max_bodies: 65_536,
            max_body_pairs: 65_536,
            max_contact_constraints: 10_240,
            temp_allocator_bytes: 32 * 1024 * 1024,
            max_jobs: 2_048,
            max_barriers: 8,
            worker_threads: -1,
            gravity: Vec3::new(0.0, -9.81, 0.0),
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ShapeType {
    #[default]
    Box = 0,
    Sphere = 1,
    Capsule = 2,
    ConvexHull = 3,
    Mesh = 4,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ShapeDesc {
    pub ty: ShapeType,
    pub half_extents: Vec3,
    pub radius: f32,
    pub half_height: f32,
    pub offset: Vec3,
    pub rotation: Quat,
    pub geometry: u64,
}
impl Default for ShapeDesc {
    fn default() -> Self {
        Self {
            ty: ShapeType::Box,
            half_extents: Vec3::new(0.5, 0.5, 0.5),
            radius: 0.5,
            half_height: 0.5,
            offset: Vec3::zero(),
            rotation: Quat::identity(),
            geometry: 0,
        }
    }
}
impl ShapeDesc {
    pub fn box_(half_extents: Vec3) -> Self {
        Self {
            ty: ShapeType::Box,
            half_extents,
            ..Default::default()
        }
    }
    pub fn sphere(radius: f32) -> Self {
        Self {
            ty: ShapeType::Sphere,
            radius,
            ..Default::default()
        }
    }
    pub fn capsule(half_height: f32, radius: f32) -> Self {
        Self {
            ty: ShapeType::Capsule,
            half_height,
            radius,
            ..Default::default()
        }
    }
    pub fn convex(geometry_id: u64) -> Self {
        Self {
            ty: ShapeType::ConvexHull,
            geometry: geometry_id,
            ..Default::default()
        }
    }
    pub fn mesh(geometry_id: u64) -> Self {
        Self {
            ty: ShapeType::Mesh,
            geometry: geometry_id,
            ..Default::default()
        }
    }
    pub fn has_offset(&self) -> bool {
        self.offset != Vec3::zero() || self.rotation != Quat::identity()
    }
    /// Analytic volume for primitive shapes; convex/mesh use their
    /// registered AABB volume when a registry is supplied via
    /// `shape_volume_registered`.
    pub fn analytic_volume(&self) -> f32 {
        match self.ty {
            ShapeType::Box => 8.0 * self.half_extents.x * self.half_extents.y * self.half_extents.z,
            ShapeType::Sphere => 4.0 / 3.0 * std::f32::consts::PI * self.radius.powi(3),
            ShapeType::Capsule => {
                let cyl = std::f32::consts::PI
                    * self.radius
                    * self.radius
                    * 2.0
                    * self.half_height.max(0.0);
                let caps = 4.0 / 3.0 * std::f32::consts::PI * self.radius.powi(3);
                cyl + caps
            }
            ShapeType::ConvexHull | ShapeType::Mesh => 0.0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BodyDesc {
    pub shape: ShapeDesc,
    pub motion: MotionType,
    pub layer: Layer,
    pub position: Vec3,
    pub rotation: Quat,
    pub linear_velocity: Vec3,
    pub angular_velocity: Vec3,
    pub user_data: u64,
    pub mass: f32,
    pub center_of_mass_offset: Vec3,
    pub friction: f32,
    pub restitution: f32,
    pub linear_damping: f32,
    pub angular_damping: f32,
    pub gravity_factor: f32,
    pub allow_sleep: bool,
    pub ccd: bool,
    pub sensor: bool,
    pub allow_motion_change: bool,
    pub enhanced_internal_edge_removal: bool,
}
impl Default for BodyDesc {
    fn default() -> Self {
        Self {
            shape: ShapeDesc::default(),
            motion: MotionType::Dynamic,
            layer: Layer::Dynamic,
            position: Vec3::zero(),
            rotation: Quat::identity(),
            linear_velocity: Vec3::zero(),
            angular_velocity: Vec3::zero(),
            user_data: 0,
            mass: 0.0,
            center_of_mass_offset: Vec3::zero(),
            friction: 0.5,
            restitution: 0.0,
            linear_damping: 0.05,
            angular_damping: 0.05,
            gravity_factor: 1.0,
            allow_sleep: true,
            ccd: false,
            sensor: false,
            allow_motion_change: false,
            enhanced_internal_edge_removal: true,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BodyState {
    pub position: Vec3,
    pub rotation: Quat,
    pub linear_velocity: Vec3,
    pub angular_velocity: Vec3,
    pub motion: MotionType,
    pub mass: f32,
    pub active: bool,
}
impl Default for BodyState {
    fn default() -> Self {
        Self {
            position: Vec3::zero(),
            rotation: Quat::identity(),
            linear_velocity: Vec3::zero(),
            angular_velocity: Vec3::zero(),
            motion: MotionType::Dynamic,
            mass: 0.0,
            active: false,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CharacterDesc {
    pub radius: f32,
    pub half_height: f32,
    pub max_slope_deg: f32,
    pub step_height: f32,
    pub mass: f32,
    pub max_strength: f32,
    pub jump_speed: f32,
    pub gravity_scale: f32,
    pub max_substep_distance: f32,
    pub max_substeps: u32,
    pub inner_body: bool,
    pub layer: Layer,
    pub user_data: u64,
}
impl Default for CharacterDesc {
    fn default() -> Self {
        Self {
            radius: 0.3,
            half_height: 0.6,
            max_slope_deg: 50.0,
            step_height: 0.4,
            mass: 70.0,
            max_strength: 250.0,
            jump_speed: 5.5,
            gravity_scale: 1.0,
            max_substep_distance: 0.08,
            max_substeps: 8,
            inner_body: true,
            layer: Layer::Character,
            user_data: 0,
        }
    }
}
impl CharacterDesc {
    pub fn total_height(&self) -> f32 {
        2.0 * (self.half_height + self.radius)
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum GroundState {
    OnGround = 0,
    OnSteepGround = 1,
    NotSupported = 2,
    #[default]
    InAir = 3,
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CharacterState {
    pub position: Vec3,
    pub rotation: Quat,
    pub linear_velocity: Vec3,
    pub ground_normal: Vec3,
    pub ground_velocity: Vec3,
    pub ground: GroundState,
    pub supported: bool,
    pub on_ground: bool,
    pub on_steep_ground: bool,
}
impl Default for CharacterState {
    fn default() -> Self {
        Self {
            position: Vec3::zero(),
            rotation: Quat::identity(),
            linear_velocity: Vec3::zero(),
            ground_normal: Vec3::unit_y(),
            ground_velocity: Vec3::zero(),
            ground: GroundState::InAir,
            supported: false,
            on_ground: false,
            on_steep_ground: false,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum JointType {
    #[default]
    Fixed = 0,
    Point = 1,
    Hinge = 2,
    Slider = 3,
    Distance = 4,
    Cone = 5,
    SixDOF = 6,
    SwingTwist = 7,
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum JointMotorMode {
    #[default]
    Off = 0,
    Velocity = 1,
    Position = 2,
    PositionAndVelocity = 3,
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JointMotorSettings {
    pub mode: JointMotorMode,
    pub target_velocity: f32,
    pub target_position: f32,
    pub max_force: f32,
    pub max_torque: f32,
    pub frequency: f32,
    pub damping: f32,
}
impl Default for JointMotorSettings {
    fn default() -> Self {
        Self {
            mode: JointMotorMode::Off,
            target_velocity: 0.0,
            target_position: 0.0,
            max_force: 0.0,
            max_torque: 0.0,
            frequency: 2.0,
            damping: 1.0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JointDesc {
    pub ty: JointType,
    pub body_a: BodyHandle,
    pub body_b: BodyHandle,
    pub pivot_a: Vec3,
    pub pivot_b: Vec3,
    pub axis_a: Vec3,
    pub axis_b: Vec3,
    pub normal_a: Vec3,
    pub normal_b: Vec3,
    pub limits: bool,
    pub limit_min: f32,
    pub limit_max: f32,
    pub min_distance: f32,
    pub max_distance: f32,
    pub half_cone_angle: f32,
    pub swing_normal_half_angle: f32,
    pub swing_plane_half_angle: f32,
    pub twist_min: f32,
    pub twist_max: f32,
    pub motor: JointMotorSettings,
    pub max_friction_force: f32,
    pub max_friction_torque: f32,
    pub dof_limit_min: [f32; 6],
    pub dof_limit_max: [f32; 6],
    pub dof_motor: [JointMotorSettings; 6],
    pub dof_friction: [f32; 6],
    pub collide_connected: bool,
    pub break_force: f32,
    pub break_torque: f32,
    pub user_data: u64,
}
impl Default for JointDesc {
    fn default() -> Self {
        Self {
            ty: JointType::Fixed,
            body_a: BodyHandle::default(),
            body_b: BodyHandle::default(),
            pivot_a: Vec3::zero(),
            pivot_b: Vec3::zero(),
            axis_a: Vec3::unit_x(),
            axis_b: Vec3::unit_x(),
            normal_a: Vec3::unit_y(),
            normal_b: Vec3::unit_y(),
            limits: false,
            limit_min: 0.0,
            limit_max: 0.0,
            min_distance: -1.0,
            max_distance: -1.0,
            half_cone_angle: 0.0,
            swing_normal_half_angle: 0.0,
            swing_plane_half_angle: 0.0,
            twist_min: 0.0,
            twist_max: 0.0,
            motor: JointMotorSettings::default(),
            max_friction_force: 0.0,
            max_friction_torque: 0.0,
            dof_limit_min: [-f32::MAX; 6],
            dof_limit_max: [f32::MAX; 6],
            dof_motor: [JointMotorSettings::default(); 6],
            dof_friction: [0.0; 6],
            collide_connected: true,
            break_force: 0.0,
            break_torque: 0.0,
            user_data: 0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JointState {
    pub ty: JointType,
    pub alive: bool,
    pub enabled: bool,
    pub broken: bool,
    pub value: f32,
    pub linear_impulse: f32,
    pub angular_impulse: f32,
    pub force: f32,
    pub torque: f32,
}
impl Default for JointState {
    fn default() -> Self {
        Self {
            ty: JointType::Fixed,
            alive: false,
            enabled: true,
            broken: false,
            value: 0.0,
            linear_impulse: 0.0,
            angular_impulse: 0.0,
            force: 0.0,
            torque: 0.0,
        }
    }
}

// ---- Vehicles ----
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WheelDesc {
    pub position: Vec3,
    pub suspension_direction: Vec3,
    pub steering_axis: Vec3,
    pub wheel_up: Vec3,
    pub wheel_forward: Vec3,
    pub radius: f32,
    pub width: f32,
    pub suspension_min_length: f32,
    pub suspension_max_length: f32,
    pub suspension_preload: f32,
    pub suspension_frequency: f32,
    pub suspension_damping: f32,
    pub max_steer_angle_deg: f32,
    pub inertia: f32,
    pub angular_damping: f32,
    pub max_brake_torque: f32,
    pub max_hand_brake_torque: f32,
    pub fixed_force_point: bool,
}
impl Default for WheelDesc {
    fn default() -> Self {
        Self {
            position: Vec3::zero(),
            suspension_direction: Vec3::new(0.0, -1.0, 0.0),
            steering_axis: Vec3::unit_y(),
            wheel_up: Vec3::unit_y(),
            wheel_forward: Vec3::new(0.0, 0.0, -1.0),
            radius: 0.35,
            width: 0.24,
            suspension_min_length: 0.16,
            suspension_max_length: 0.42,
            suspension_preload: 0.0,
            suspension_frequency: 2.1,
            suspension_damping: 0.85,
            max_steer_angle_deg: 0.0,
            inertia: 1.2,
            angular_damping: 0.15,
            max_brake_torque: 2200.0,
            max_hand_brake_torque: 0.0,
            fixed_force_point: true,
        }
    }
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VehicleEngineDesc {
    pub max_torque: f32,
    pub min_rpm: f32,
    pub max_rpm: f32,
    pub inertia: f32,
    pub angular_damping: f32,
}
impl Default for VehicleEngineDesc {
    fn default() -> Self {
        Self {
            max_torque: 620.0,
            min_rpm: 900.0,
            max_rpm: 7200.0,
            inertia: 0.45,
            angular_damping: 0.2,
        }
    }
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VehicleTransmissionDesc {
    pub automatic: bool,
    pub gear_ratios: [f32; 6],
    pub gear_count: u32,
    pub reverse_gear_ratio: f32,
    pub switch_time: f32,
    pub clutch_release_time: f32,
    pub switch_latency: f32,
    pub shift_up_rpm: f32,
    pub shift_down_rpm: f32,
    pub clutch_strength: f32,
}
impl Default for VehicleTransmissionDesc {
    fn default() -> Self {
        Self {
            automatic: true,
            gear_ratios: [3.10, 2.05, 1.48, 1.12, 0.88, 0.0],
            gear_count: 5,
            reverse_gear_ratio: -3.20,
            switch_time: 0.32,
            clutch_release_time: 0.18,
            switch_latency: 0.22,
            shift_up_rpm: 6400.0,
            shift_down_rpm: 2600.0,
            clutch_strength: 18.0,
        }
    }
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VehicleDifferentialDesc {
    pub left_wheel: i32,
    pub right_wheel: i32,
    pub ratio: f32,
    pub left_right_split: f32,
    pub limited_slip_ratio: f32,
    pub engine_torque_ratio: f32,
}
impl Default for VehicleDifferentialDesc {
    fn default() -> Self {
        Self {
            left_wheel: 0,
            right_wheel: 1,
            ratio: 3.60,
            left_right_split: 0.5,
            limited_slip_ratio: 1.4,
            engine_torque_ratio: 1.0,
        }
    }
}
pub const K_MAX_VEHICLE_WHEELS: u32 = 8;

#[derive(Clone, Debug, PartialEq)]
pub struct VehicleDesc {
    pub body: BodyHandle,
    pub up: Vec3,
    pub forward: Vec3,
    pub max_pitch_roll_angle_deg: f32,
    pub wheels: Vec<WheelDesc>,
    pub engine: VehicleEngineDesc,
    pub transmission: VehicleTransmissionDesc,
    pub differentials: Vec<VehicleDifferentialDesc>,
    pub four_wheel_drive: bool,
    pub anti_roll_bars: bool,
    pub anti_roll_stiffness: f32,
    pub sphere_cast: bool,
    pub sphere_cast_radius: f32,
    pub max_slope_deg: f32,
    pub wheel_layer: Layer,
    pub grip_scale: f32,
    pub longitudinal_impulse_scale: f32,
    pub lateral_impulse_scale: f32,
    pub user_data: u64,
}
impl Default for VehicleDesc {
    fn default() -> Self {
        Self {
            body: BodyHandle::default(),
            up: Vec3::unit_y(),
            forward: Vec3::new(0.0, 0.0, -1.0),
            max_pitch_roll_angle_deg: 60.0,
            wheels: Vec::new(),
            engine: VehicleEngineDesc::default(),
            transmission: VehicleTransmissionDesc::default(),
            differentials: Vec::new(),
            four_wheel_drive: true,
            anti_roll_bars: true,
            anti_roll_stiffness: 2600.0,
            sphere_cast: false,
            sphere_cast_radius: 0.12,
            max_slope_deg: 80.0,
            wheel_layer: Layer::Dynamic,
            grip_scale: 1.0,
            longitudinal_impulse_scale: 10.0,
            lateral_impulse_scale: 1.0,
            user_data: 0,
        }
    }
}
impl VehicleDesc {
    /// Derive differentials when none authored: two for 4WD 4-wheel layouts,
    /// otherwise a single rear differential (mirrors `derive_differentials`).
    pub fn effective_differentials(&self) -> Vec<VehicleDifferentialDesc> {
        if !self.differentials.is_empty() {
            return self.differentials.clone();
        }
        if self.four_wheel_drive && self.wheels.len() >= 4 {
            vec![
                VehicleDifferentialDesc {
                    left_wheel: 0,
                    right_wheel: 1,
                    ..Default::default()
                },
                VehicleDifferentialDesc {
                    left_wheel: 2,
                    right_wheel: 3,
                    ..Default::default()
                },
            ]
        } else if self.wheels.len() >= 2 {
            // Last two wheels as the driven axle.
            let n = self.wheels.len() as i32;
            vec![VehicleDifferentialDesc {
                left_wheel: n - 2,
                right_wheel: n - 1,
                ..Default::default()
            }]
        } else {
            Vec::new()
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct VehicleInput {
    pub forward: f32,
    pub right: f32,
    pub brake: f32,
    pub hand_brake: f32,
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WheelState {
    pub rotation_angle: f32,
    pub steer_angle: f32,
    pub angular_velocity: f32,
    pub suspension_length: f32,
    pub has_contact: bool,
    pub contact_position: Vec3,
    pub contact_normal: Vec3,
}
impl Default for WheelState {
    fn default() -> Self {
        Self {
            rotation_angle: 0.0,
            steer_angle: 0.0,
            angular_velocity: 0.0,
            suspension_length: 0.0,
            has_contact: false,
            contact_position: Vec3::zero(),
            contact_normal: Vec3::unit_y(),
        }
    }
}
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct VehicleState {
    pub alive: bool,
    pub engine_rpm: f32,
    pub gear: i32,
    pub speed: f32,
    pub wheel_speed_at_clutch: f32,
    pub wheel_count: u32,
}

pub fn default_vehicle_body() -> BodyDesc {
    BodyDesc {
        shape: ShapeDesc::box_(Vec3::new(0.90, 0.32, 1.95)),
        motion: MotionType::Dynamic,
        layer: Layer::Dynamic,
        mass: 900.0,
        friction: 0.6,
        restitution: 0.0,
        linear_damping: 0.02,
        angular_damping: 0.05,
        allow_sleep: true,
        ccd: false,
        enhanced_internal_edge_removal: true,
        center_of_mass_offset: Vec3::new(0.0, -0.45, 0.0),
        ..BodyDesc::default()
    }
}

pub fn default_wheeled_vehicle() -> VehicleDesc {
    let mut desc = VehicleDesc::default();
    let add_wheel = |desc: &mut VehicleDesc, x: f32, z: f32, front: bool| {
        desc.wheels.push(WheelDesc {
            position: Vec3::new(x, -0.08, z),
            radius: 0.36,
            width: 0.25,
            suspension_min_length: 0.12,
            suspension_max_length: 0.36,
            suspension_frequency: 2.2,
            suspension_damping: 0.9,
            inertia: 1.1,
            angular_damping: 0.12,
            max_brake_torque: 2400.0,
            max_hand_brake_torque: if front { 0.0 } else { 3200.0 },
            max_steer_angle_deg: if front { 32.0 } else { 0.0 },
            ..WheelDesc::default()
        });
    };
    add_wheel(&mut desc, -0.84, -1.28, true);
    add_wheel(&mut desc, 0.84, -1.28, true);
    add_wheel(&mut desc, -0.84, 1.28, false);
    add_wheel(&mut desc, 0.84, 1.28, false);
    desc.engine.max_torque = 620.0;
    desc.engine.min_rpm = 900.0;
    desc.engine.max_rpm = 7200.0;
    desc.engine.inertia = 0.45;
    desc.engine.angular_damping = 0.2;
    desc.transmission.automatic = true;
    desc.transmission.gear_count = 5;
    desc.transmission.clutch_strength = 18.0;
    desc.four_wheel_drive = true;
    desc.differentials = vec![
        VehicleDifferentialDesc {
            left_wheel: 0,
            right_wheel: 1,
            ratio: 3.6,
            engine_torque_ratio: 0.42,
            ..Default::default()
        },
        VehicleDifferentialDesc {
            left_wheel: 2,
            right_wheel: 3,
            ratio: 3.6,
            engine_torque_ratio: 0.58,
            ..Default::default()
        },
    ];
    desc.anti_roll_bars = true;
    desc.anti_roll_stiffness = 2600.0;
    desc.grip_scale = 1.35;
    desc.max_pitch_roll_angle_deg = 60.0;
    desc
}

// ---- Hits / debug / events ----
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RayHit {
    pub user_data: u64,
    pub point: Vec3,
    pub normal: Vec3,
    pub fraction: f32,
}
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SweepHit {
    pub user_data: u64,
    pub point: Vec3,
    pub normal: Vec3,
    pub fraction: f32,
}
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct OverlapHit {
    pub user_data: u64,
    pub contact_point: Vec3,
}
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DebugLine {
    pub from: Vec3,
    pub to: Vec3,
    pub rgba: u32,
}
#[derive(Clone, Debug, Default)]
pub struct DebugLineList {
    lines: Vec<DebugLine>,
}
impl DebugLineList {
    pub fn clear(&mut self) {
        self.lines.clear();
    }
    pub fn add_line(&mut self, from: Vec3, to: Vec3, rgba: u32) {
        self.lines.push(DebugLine { from, to, rgba });
    }
    pub fn len(&self) -> usize {
        self.lines.len()
    }
    pub fn is_empty(&self) -> bool {
        self.lines.is_empty()
    }
    pub fn lines(&self) -> &[DebugLine] {
        &self.lines
    }
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DebugDrawOptions {
    pub bodies: bool,
    pub bounds: bool,
    pub velocity: bool,
    pub characters: bool,
}
impl Default for DebugDrawOptions {
    fn default() -> Self {
        Self {
            bodies: true,
            bounds: false,
            velocity: false,
            characters: true,
        }
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ContactPhase {
    Added = 0,
    Removed = 1,
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContactEvent {
    pub user_a: u64,
    pub user_b: u64,
    pub phase: ContactPhase,
    pub point: Vec3,
    pub normal: Vec3,
    pub impulse: f32,
    pub contact_points: u32,
}
impl ContactEvent {
    /// Canonicalize so user_a <= user_b, flipping the normal when swapped.
    pub fn canonical(mut self) -> Self {
        if self.user_a > self.user_b {
            std::mem::swap(&mut self.user_a, &mut self.user_b);
            self.normal = -self.normal;
        }
        self
    }
}
impl Default for ContactEvent {
    fn default() -> Self {
        Self {
            user_a: 0,
            user_b: 0,
            phase: ContactPhase::Added,
            point: Vec3::zero(),
            normal: Vec3::unit_y(),
            impulse: 0.0,
            contact_points: 0,
        }
    }
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ActivationPhase {
    #[default]
    Activated = 0,
    Deactivated = 1,
}
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ActivationEvent {
    pub user_data: u64,
    pub phase: ActivationPhase,
}
