//! Additional scene component types + payload codecs, ported from
//! `AudioComponents.h`, `PhysicsComponents.h` (Joint only — the other
//! physics components are runtime state, not serialized), and
//! `NavigationComponents.h`. Layouts are byte-identical to
//! `ComponentRegistry.cpp`; joint/motor settings mirror the physics
//! types so this crate stays dependency-free.

use crate::binary::{BinaryReader, BinaryWriter};
use crate::entity::{Entity, K_INVALID_ENTITY, K_INVALID_SERIAL_ENTITY};
use crate::math::{Quat, Vec3};
use crate::registry::{CompLoadFn, CompSaveFn, ComponentRegistry, FromSerial, ToSerial};
use std::any::Any;

// ---- Audio ----
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum AudioBus {
    Music = 0,
    #[default]
    Sfx = 1,
    Ui = 2,
    Ambient = 3,
    Voice = 4,
}
pub const K_AUDIO_BUS_COUNT: usize = 5;
pub const K_INVALID_AUDIO_VOICE: u32 = 0xFFFF_FFFF;
pub fn audio_bus_name(bus: AudioBus) -> &'static str {
    match bus {
        AudioBus::Music => "Music",
        AudioBus::Sfx => "SFX",
        AudioBus::Ui => "UI",
        AudioBus::Ambient => "Ambient",
        AudioBus::Voice => "Voice",
    }
}
impl AudioBus {
    pub fn from_u8(v: u8) -> Self {
        match v {
            0 => Self::Music,
            2 => Self::Ui,
            3 => Self::Ambient,
            4 => Self::Voice,
            _ => Self::Sfx,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum AudioState {
    #[default]
    Stopped = 0,
    Playing = 1,
    Paused = 2,
    Virtual = 3,
}

#[derive(Clone, Debug, PartialEq)]
pub struct AudioSourceComponent {
    pub clip_uri: String,
    pub bus: AudioBus,
    pub gain_db: f32,
    pub pitch: f32,
    pub loop_: bool,
    pub play_on_awake: bool,
    pub spatial: bool,
    pub ref_distance: f32,
    pub max_distance: f32,
    pub rolloff: f32,
    pub inner_angle: f32,
    pub outer_angle: f32,
    pub outer_gain: f32,
    pub start_offset: f32,
    pub state: AudioState,
    pub voice: u32,
    pub hrtf: bool,
}
impl Default for AudioSourceComponent {
    fn default() -> Self {
        Self {
            clip_uri: String::new(),
            bus: AudioBus::Sfx,
            gain_db: 0.0,
            pitch: 1.0,
            loop_: false,
            play_on_awake: false,
            spatial: true,
            ref_distance: 1.0,
            max_distance: 30.0,
            rolloff: 1.0,
            inner_angle: 360.0,
            outer_angle: 360.0,
            outer_gain: 1.0,
            start_offset: 0.0,
            state: AudioState::Stopped,
            voice: K_INVALID_AUDIO_VOICE,
            hrtf: false,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AudioListenerComponent {
    pub gain_db: f32,
    pub priority: i32,
    pub active: bool,
}
impl Default for AudioListenerComponent {
    fn default() -> Self {
        Self {
            gain_db: 0.0,
            priority: 0,
            active: true,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum AudioReverbZoneShape {
    #[default]
    Sphere = 0,
    Box = 1,
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AudioReverbZoneComponent {
    pub shape: AudioReverbZoneShape,
    pub half_extents: Vec3,
    pub radius: f32,
    pub inner_fade: f32,
    pub send_level: f32,
    pub room_size: f32,
    pub damping: f32,
    pub width: f32,
    pub priority: i32,
    pub enabled: bool,
}
impl Default for AudioReverbZoneComponent {
    fn default() -> Self {
        Self {
            shape: AudioReverbZoneShape::Sphere,
            half_extents: Vec3::new(10.0, 4.0, 10.0),
            radius: 10.0,
            inner_fade: 0.25,
            send_level: 0.35,
            room_size: 0.6,
            damping: 0.45,
            width: 0.8,
            priority: 0,
            enabled: true,
        }
    }
}
impl AudioReverbZoneComponent {
    /// Containment factor in [0,1]: 1 inside the inner region, fading to 0
    /// at the boundary (inner_fade fraction of radius/extent).
    pub fn containment(&self, point: Vec3) -> f32 {
        match self.shape {
            AudioReverbZoneShape::Sphere => {
                if self.radius <= 0.0 {
                    return 0.0;
                }
                let d = point.length();
                let fade_start = self.radius * (1.0 - self.inner_fade.clamp(0.0, 1.0));
                if d <= fade_start {
                    1.0
                } else if d >= self.radius {
                    0.0
                } else {
                    (self.radius - d) / (self.radius - fade_start).max(1e-6)
                }
            }
            AudioReverbZoneShape::Box => {
                let he = self.half_extents;
                let fade = self.inner_fade.clamp(0.0, 1.0);
                let inner = Vec3::new(
                    he.x * (1.0 - fade),
                    he.y * (1.0 - fade),
                    he.z * (1.0 - fade),
                );
                let over = [
                    (point.x.abs() - inner.x).max(0.0) / (he.x * fade).max(1e-6),
                    (point.y.abs() - inner.y).max(0.0) / (he.y * fade).max(1e-6),
                    (point.z.abs() - inner.z).max(0.0) / (he.z * fade).max(1e-6),
                ];
                let outside = point.x.abs() > he.x || point.y.abs() > he.y || point.z.abs() > he.z;
                if outside {
                    0.0
                } else {
                    (1.0 - over.iter().cloned().fold(0.0f32, f32::max)).clamp(0.0, 1.0)
                }
            }
        }
    }
}

// ---- Joint (mirrors physics::JointDesc) ----
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum JointType {
    #[default]
    Fixed = 0,
    Point = 1,
    Hinge = 2,
    Slider = 3,
    Distance = 4,
    Cone = 5,
    SixDof = 6,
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
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct JointHandle {
    pub index: u32,
    pub generation: u32,
}
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BodyHandle {
    pub index: u32,
    pub generation: u32,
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
pub struct JointComponent {
    pub joint: JointHandle,
    pub body_a: Entity,
    pub body_b: Entity,
    pub settings: JointDesc,
}
impl Default for JointComponent {
    fn default() -> Self {
        Self {
            joint: JointHandle::default(),
            body_a: K_INVALID_ENTITY,
            body_b: K_INVALID_ENTITY,
            settings: JointDesc::default(),
        }
    }
}

// ---- Navigation ----
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct NavMeshComponent {
    pub asset_id: u64,
    pub active: bool,
}
impl NavMeshComponent {
    pub fn new(asset_id: u64) -> Self {
        Self {
            asset_id,
            active: true,
        }
    }
}
pub const K_NAV_ALL_FLAGS: u16 = 0xFFFF;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum AgentStatus {
    #[default]
    Idle = 0,
    HasPath = 1,
    Moving = 2,
    Arrived = 3,
    Failed = 4,
}

#[derive(Clone, Debug, PartialEq)]
pub struct NavAgentComponent {
    pub radius: f32,
    pub height: f32,
    pub speed: f32,
    pub acceleration: f32,
    pub target_tolerance: f32,
    pub max_path_nodes: u32,
    pub max_path_length: f32,
    pub path_include_flags: u16,
    pub path_exclude_flags: u16,
    pub target: Vec3,
    pub has_target: bool,
    pub enabled: bool,
    // Runtime state, reset on load.
    pub desired_velocity: Vec3,
    pub status: AgentStatus,
    pub path_target: Vec3,
    pub path_generation: u32,
}
impl Default for NavAgentComponent {
    fn default() -> Self {
        Self {
            radius: 0.4,
            height: 1.8,
            speed: 3.0,
            acceleration: 12.0,
            target_tolerance: 0.2,
            max_path_nodes: 512,
            max_path_length: 0.0,
            path_include_flags: K_NAV_ALL_FLAGS,
            path_exclude_flags: 0,
            target: Vec3::zero(),
            has_target: false,
            enabled: true,
            desired_velocity: Vec3::zero(),
            status: AgentStatus::Idle,
            path_target: Vec3::zero(),
            path_generation: 0,
        }
    }
}

// ---- Destructible (mirrors physics component authored fields) ----
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum DebrisEvictionPolicy {
    #[default]
    OldestFirst = 0,
    SmallestFirst = 1,
}
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DestructibleHandle {
    pub index: u32,
    pub generation: u32,
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DestructibleComponent {
    pub asset_hash: u64,
    pub health: f32,
    pub max_health: f32,
    pub impact_threshold: f32,
    pub damage_per_impulse: f32,
    pub break_impulse: f32,
    pub max_live_debris: u32,
    pub debris_lifetime: f32,
    pub eviction_distance: f32,
    pub eviction_policy: DebrisEvictionPolicy,
    pub inherit_velocity: bool,
    pub evict_when_asleep: bool,
    pub allow_secondary_fracture: bool,
    pub chunk_health_per_kg: f32,
    pub enabled: bool,
    pub destructible: DestructibleHandle,
    pub pending_damage: f32,
    pub pending_impulse: Vec3,
    pub pending_impact_point: Vec3,
    pub request_break: bool,
    pub broken: bool,
    pub debris_count: u32,
    pub live_debris_mass: f32,
}
impl Default for DestructibleComponent {
    fn default() -> Self {
        Self {
            asset_hash: 0,
            health: 100.0,
            max_health: 100.0,
            impact_threshold: 0.0,
            damage_per_impulse: 1.0,
            break_impulse: 2.0,
            max_live_debris: 64,
            debris_lifetime: 10.0,
            eviction_distance: 100.0,
            eviction_policy: DebrisEvictionPolicy::OldestFirst,
            inherit_velocity: true,
            evict_when_asleep: true,
            allow_secondary_fracture: true,
            chunk_health_per_kg: 40.0,
            enabled: true,
            destructible: DestructibleHandle::default(),
            pending_damage: 0.0,
            pending_impulse: Vec3::zero(),
            pending_impact_point: Vec3::zero(),
            request_break: false,
            broken: false,
            debris_count: 0,
            live_debris_mass: 0.0,
        }
    }
}

// ---- shared codec helpers ----
fn sanitize(v: f32) -> f32 {
    if v.is_finite() { v } else { 0.0 }
}
fn wf(w: &mut BinaryWriter, v: f32) {
    w.write_f32(sanitize(v));
}
fn rf(r: &mut BinaryReader) -> Option<f32> {
    let v = r.read_f32()?;
    if v.is_finite() { Some(v) } else { None }
}
fn wv3(w: &mut BinaryWriter, v: Vec3) {
    wf(w, v.x);
    wf(w, v.y);
    wf(w, v.z);
}
fn rv3(r: &mut BinaryReader) -> Option<Vec3> {
    Some(Vec3::new(rf(r)?, rf(r)?, rf(r)?))
}

// ---- Audio codecs ----
fn save_audio_source(value: &dyn Any, w: &mut BinaryWriter, _t: ToSerial) {
    let s = value
        .downcast_ref::<AudioSourceComponent>()
        .expect("AudioSourceComponent");
    w.write_string(&s.clip_uri);
    w.write_u8(s.bus as u8);
    wf(w, s.gain_db);
    wf(w, s.pitch);
    w.write_u8(s.loop_ as u8);
    w.write_u8(s.play_on_awake as u8);
    w.write_u8(s.spatial as u8);
    wf(w, s.ref_distance);
    wf(w, s.max_distance);
    wf(w, s.rolloff);
    wf(w, s.inner_angle);
    wf(w, s.outer_angle);
    wf(w, s.outer_gain);
    wf(w, s.start_offset);
    w.write_u8(s.hrtf as u8);
}
fn load_audio_source(
    r: &mut BinaryReader,
    payload_size: u32,
    value: &mut dyn Any,
    _ctx: FromSerial,
) -> bool {
    if payload_size < 4 {
        return false;
    }
    let Some(uri_len) = r.read_u32() else {
        return false;
    };
    if uri_len as usize > payload_size as usize - 4 {
        return false;
    }
    let Some(uri_bytes) = r.read_bytes(uri_len as usize) else {
        return false;
    };
    if uri_bytes.contains(&0) {
        return false;
    }
    let uri = match String::from_utf8(uri_bytes.to_vec()) {
        Ok(s) => s,
        Err(_) => return false,
    };
    let parsed = (|| {
        Some(AudioSourceComponent {
            clip_uri: uri,
            bus: AudioBus::from_u8(r.read_u8()?),
            gain_db: rf(r)?,
            pitch: rf(r)?,
            loop_: r.read_u8()? != 0,
            play_on_awake: r.read_u8()? != 0,
            spatial: r.read_u8().map(|v| v != 0).unwrap_or(true),
            ref_distance: rf(r)?,
            max_distance: rf(r)?,
            rolloff: rf(r)?,
            inner_angle: rf(r)?,
            outer_angle: rf(r)?,
            outer_gain: rf(r)?,
            start_offset: rf(r)?,
            state: AudioState::Stopped,
            voice: K_INVALID_AUDIO_VOICE,
            hrtf: false,
        })
    })();
    let mut parsed = match parsed {
        Some(p) => p,
        None => return false,
    };
    if let Some(hrtf) = r.read_u8() {
        parsed.hrtf = hrtf != 0;
    }
    if !r.at_end() {
        return false;
    }
    *value
        .downcast_mut::<AudioSourceComponent>()
        .expect("AudioSourceComponent") = parsed;
    true
}
fn save_audio_listener(value: &dyn Any, w: &mut BinaryWriter, _t: ToSerial) {
    let l = value
        .downcast_ref::<AudioListenerComponent>()
        .expect("AudioListenerComponent");
    wf(w, l.gain_db);
    w.write_u32(l.priority as u32);
    w.write_u8(l.active as u8);
}
fn load_audio_listener(
    r: &mut BinaryReader,
    payload_size: u32,
    value: &mut dyn Any,
    _ctx: FromSerial,
) -> bool {
    if payload_size != 9 {
        return false;
    }
    let Some(gain) = rf(r) else { return false };
    let (Some(priority), Some(active)) = (r.read_u32(), r.read_u8()) else {
        return false;
    };
    if !r.at_end() {
        return false;
    }
    *value
        .downcast_mut::<AudioListenerComponent>()
        .expect("AudioListenerComponent") = AudioListenerComponent {
        gain_db: gain,
        priority: priority as i32,
        active: active != 0,
    };
    true
}
fn save_audio_reverb_zone(value: &dyn Any, w: &mut BinaryWriter, _t: ToSerial) {
    let z = value
        .downcast_ref::<AudioReverbZoneComponent>()
        .expect("AudioReverbZoneComponent");
    w.write_u8(z.shape as u8);
    wv3(w, z.half_extents);
    wf(w, z.radius);
    wf(w, z.inner_fade);
    wf(w, z.send_level);
    wf(w, z.room_size);
    wf(w, z.damping);
    wf(w, z.width);
    w.write_u32(z.priority as u32);
    w.write_u8(z.enabled as u8);
}
fn load_audio_reverb_zone(
    r: &mut BinaryReader,
    payload_size: u32,
    value: &mut dyn Any,
    _ctx: FromSerial,
) -> bool {
    const MIN_PAYLOAD: u32 = 1 + 12 + 24 + 4 + 1;
    if payload_size < MIN_PAYLOAD {
        return false;
    }
    let parsed = (|| {
        Some(AudioReverbZoneComponent {
            shape: if r.read_u8()? == 1 {
                AudioReverbZoneShape::Box
            } else {
                AudioReverbZoneShape::Sphere
            },
            half_extents: rv3(r)?,
            radius: rf(r)?,
            inner_fade: rf(r)?,
            send_level: rf(r)?,
            room_size: rf(r)?,
            damping: rf(r)?,
            width: rf(r)?,
            priority: r.read_u32()? as i32,
            enabled: r.read_u8()? != 0,
        })
    })();
    match parsed {
        Some(p) => {
            *value
                .downcast_mut::<AudioReverbZoneComponent>()
                .expect("AudioReverbZoneComponent") = p;
            true
        }
        None => false,
    }
}

// ---- Joint codec ----
fn write_motor(w: &mut BinaryWriter, m: &JointMotorSettings) {
    w.write_u8(m.mode as u8);
    wf(w, m.target_velocity);
    wf(w, m.target_position);
    wf(w, m.max_force);
    wf(w, m.max_torque);
    wf(w, m.frequency);
    wf(w, m.damping);
}
fn read_motor(r: &mut BinaryReader) -> Option<JointMotorSettings> {
    let mode = r.read_u8()?;
    Some(JointMotorSettings {
        mode: match mode {
            1 => JointMotorMode::Velocity,
            2 => JointMotorMode::Position,
            3 => JointMotorMode::PositionAndVelocity,
            _ => JointMotorMode::Off,
        },
        target_velocity: rf(r)?,
        target_position: rf(r)?,
        max_force: rf(r)?,
        max_torque: rf(r)?,
        frequency: rf(r)?,
        damping: rf(r)?,
    })
}
fn save_joint(value: &dyn Any, w: &mut BinaryWriter, to_serial: ToSerial) {
    let j = value
        .downcast_ref::<JointComponent>()
        .expect("JointComponent");
    let serial = |e: Entity| -> u32 {
        if e == K_INVALID_ENTITY {
            K_INVALID_SERIAL_ENTITY
        } else {
            to_serial(e)
        }
    };
    w.write_u32(serial(j.body_a));
    w.write_u32(serial(j.body_b));
    w.write_u8(j.settings.ty as u8);
    wv3(w, j.settings.pivot_a);
    wv3(w, j.settings.pivot_b);
    wv3(w, j.settings.axis_a);
    wv3(w, j.settings.axis_b);
    wv3(w, j.settings.normal_a);
    wv3(w, j.settings.normal_b);
    w.write_u8(j.settings.limits as u8);
    wf(w, j.settings.limit_min);
    wf(w, j.settings.limit_max);
    wf(w, j.settings.min_distance);
    wf(w, j.settings.max_distance);
    wf(w, j.settings.half_cone_angle);
    wf(w, j.settings.swing_normal_half_angle);
    wf(w, j.settings.swing_plane_half_angle);
    wf(w, j.settings.twist_min);
    wf(w, j.settings.twist_max);
    write_motor(w, &j.settings.motor);
    wf(w, j.settings.max_friction_force);
    wf(w, j.settings.max_friction_torque);
    for axis in 0..6 {
        wf(w, j.settings.dof_limit_min[axis]);
        wf(w, j.settings.dof_limit_max[axis]);
        write_motor(w, &j.settings.dof_motor[axis]);
        wf(w, j.settings.dof_friction[axis]);
    }
    w.write_u8(j.settings.collide_connected as u8);
    wf(w, j.settings.break_force);
    wf(w, j.settings.break_torque);
}
#[allow(clippy::field_reassign_with_default)] // sequential stream decode
fn load_joint(
    r: &mut BinaryReader,
    payload_size: u32,
    value: &mut dyn Any,
    from_serial: FromSerial,
) -> bool {
    if payload_size < 10 {
        return false;
    }
    let parsed = (|| {
        let serial_a = r.read_u32()?;
        let serial_b = r.read_u32()?;
        let type_byte = r.read_u8()?;
        let mut settings = JointDesc::default();
        settings.ty = match type_byte {
            1 => JointType::Point,
            2 => JointType::Hinge,
            3 => JointType::Slider,
            4 => JointType::Distance,
            5 => JointType::Cone,
            6 => JointType::SixDof,
            7 => JointType::SwingTwist,
            _ => JointType::Fixed,
        };
        settings.pivot_a = rv3(r)?;
        settings.pivot_b = rv3(r)?;
        settings.axis_a = rv3(r)?;
        settings.axis_b = rv3(r)?;
        settings.normal_a = rv3(r)?;
        settings.normal_b = rv3(r)?;
        settings.limits = r.read_u8()? != 0;
        settings.limit_min = rf(r)?;
        settings.limit_max = rf(r)?;
        settings.min_distance = rf(r)?;
        settings.max_distance = rf(r)?;
        settings.half_cone_angle = rf(r)?;
        settings.swing_normal_half_angle = rf(r)?;
        settings.swing_plane_half_angle = rf(r)?;
        settings.twist_min = rf(r)?;
        settings.twist_max = rf(r)?;
        settings.motor = read_motor(r)?;
        settings.max_friction_force = rf(r)?;
        settings.max_friction_torque = rf(r)?;
        for axis in 0..6 {
            settings.dof_limit_min[axis] = rf(r)?;
            settings.dof_limit_max[axis] = rf(r)?;
            settings.dof_motor[axis] = read_motor(r)?;
            settings.dof_friction[axis] = rf(r)?;
        }
        settings.collide_connected = r.read_u8().map(|v| v != 0).unwrap_or(true);
        settings.break_force = rf(r)?;
        settings.break_torque = rf(r)?;
        Some((serial_a, serial_b, settings))
    })();
    let Some((serial_a, serial_b, settings)) = parsed else {
        return false;
    };
    if !r.at_end() {
        return false;
    }
    let mut joint = *value
        .downcast_mut::<JointComponent>()
        .expect("JointComponent");
    joint.body_a = if serial_a == K_INVALID_SERIAL_ENTITY {
        K_INVALID_ENTITY
    } else {
        from_serial(serial_a).unwrap_or(K_INVALID_ENTITY)
    };
    joint.body_b = if serial_b == K_INVALID_SERIAL_ENTITY {
        K_INVALID_ENTITY
    } else {
        from_serial(serial_b).unwrap_or(K_INVALID_ENTITY)
    };
    joint.settings = settings;
    joint.joint = JointHandle::default();
    joint.settings.body_a = BodyHandle::default();
    joint.settings.body_b = BodyHandle::default();
    joint.settings.user_data = 0;
    *value
        .downcast_mut::<JointComponent>()
        .expect("JointComponent") = joint;
    true
}

// ---- Nav codecs ----
fn save_nav_mesh(value: &dyn Any, w: &mut BinaryWriter, _t: ToSerial) {
    let m = value
        .downcast_ref::<NavMeshComponent>()
        .expect("NavMeshComponent");
    w.write_u64(m.asset_id);
    w.write_u8(m.active as u8);
}
fn load_nav_mesh(
    r: &mut BinaryReader,
    payload_size: u32,
    value: &mut dyn Any,
    _ctx: FromSerial,
) -> bool {
    if payload_size != 9 {
        return false;
    }
    let (Some(id), Some(active)) = (r.read_u64(), r.read_u8()) else {
        return false;
    };
    if !r.at_end() {
        return false;
    }
    *value
        .downcast_mut::<NavMeshComponent>()
        .expect("NavMeshComponent") = NavMeshComponent {
        asset_id: id,
        active: active != 0,
    };
    true
}
fn save_nav_agent(value: &dyn Any, w: &mut BinaryWriter, _t: ToSerial) {
    let a = value
        .downcast_ref::<NavAgentComponent>()
        .expect("NavAgentComponent");
    wf(w, a.radius);
    wf(w, a.height);
    wf(w, a.speed);
    wf(w, a.acceleration);
    wf(w, a.target_tolerance);
    w.write_u32(a.max_path_nodes);
    wf(w, a.max_path_length);
    w.write_u16(a.path_include_flags);
    w.write_u16(a.path_exclude_flags);
    wv3(w, a.target);
    w.write_u8(a.has_target as u8);
    w.write_u8(a.enabled as u8);
}
#[allow(clippy::field_reassign_with_default)] // sequential stream decode
fn load_nav_agent(
    r: &mut BinaryReader,
    payload_size: u32,
    value: &mut dyn Any,
    _ctx: FromSerial,
) -> bool {
    if payload_size != 42 && payload_size != 46 {
        return false;
    }
    let parsed = (|| {
        let mut agent = NavAgentComponent::default();
        agent.radius = rf(r)?;
        agent.height = rf(r)?;
        agent.speed = rf(r)?;
        agent.acceleration = rf(r)?;
        agent.target_tolerance = rf(r)?;
        agent.max_path_nodes = r.read_u32()?;
        agent.max_path_length = rf(r)?;
        if payload_size == 46 {
            agent.path_include_flags = r.read_u16()?;
            agent.path_exclude_flags = r.read_u16()?;
        }
        agent.target = rv3(r)?;
        agent.has_target = r.read_u8()? != 0;
        agent.enabled = r.read_u8().map(|v| v != 0).unwrap_or(true);
        agent.desired_velocity = Vec3::zero();
        agent.status = AgentStatus::Idle;
        agent.path_target = Vec3::zero();
        agent.path_generation = 0;
        Some(agent)
    })();
    match parsed {
        Some(p) if r.at_end() => {
            *value
                .downcast_mut::<NavAgentComponent>()
                .expect("NavAgentComponent") = p;
            true
        }
        _ => false,
    }
}

// ---- Destructible codec (v2 write, v1+v2 read) ----
fn save_destructible(value: &dyn Any, w: &mut BinaryWriter, _t: ToSerial) {
    let d = value
        .downcast_ref::<DestructibleComponent>()
        .expect("DestructibleComponent");
    w.write_u64(d.asset_hash);
    wf(w, d.health);
    wf(w, d.max_health);
    wf(w, d.impact_threshold);
    wf(w, d.damage_per_impulse);
    wf(w, d.break_impulse);
    w.write_u32(d.max_live_debris);
    wf(w, d.debris_lifetime);
    wf(w, d.eviction_distance);
    w.write_u8(d.eviction_policy as u8);
    w.write_u8(d.inherit_velocity as u8);
    w.write_u8(d.evict_when_asleep as u8);
    w.write_u8(d.allow_secondary_fracture as u8);
    wf(w, d.chunk_health_per_kg);
    w.write_u8(d.enabled as u8);
}
#[allow(clippy::field_reassign_with_default)] // sequential stream decode
fn load_destructible(
    r: &mut BinaryReader,
    payload_size: u32,
    value: &mut dyn Any,
    _ctx: FromSerial,
) -> bool {
    if payload_size != 43 && payload_size != 49 {
        return false;
    }
    let parsed = (|| {
        let mut d = DestructibleComponent::default();
        d.asset_hash = r.read_u64()?;
        d.health = rf(r)?;
        d.max_health = rf(r)?;
        d.impact_threshold = rf(r)?;
        d.damage_per_impulse = rf(r)?;
        d.break_impulse = rf(r)?;
        d.max_live_debris = r.read_u32()?;
        d.debris_lifetime = rf(r)?;
        d.eviction_distance = rf(r)?;
        let policy = r.read_u8()?;
        if policy > 1 {
            return None;
        }
        d.eviction_policy = if policy == 1 {
            DebrisEvictionPolicy::SmallestFirst
        } else {
            DebrisEvictionPolicy::OldestFirst
        };
        d.inherit_velocity = r.read_u8()? != 0;
        d.evict_when_asleep = r.read_u8()? != 0;
        if payload_size == 49 {
            d.allow_secondary_fracture = r.read_u8()? != 0;
            d.chunk_health_per_kg = rf(r)?;
            d.enabled = r.read_u8()? != 0;
        }
        d.destructible = DestructibleHandle::default();
        d.pending_damage = 0.0;
        d.pending_impulse = Vec3::zero();
        d.pending_impact_point = Vec3::zero();
        d.request_break = false;
        d.broken = false;
        d.debris_count = 0;
        d.live_debris_mass = 0.0;
        Some(d)
    })();
    match parsed {
        Some(p) if r.at_end() => {
            *value
                .downcast_mut::<DestructibleComponent>()
                .expect("DestructibleComponent") = p;
            true
        }
        _ => false,
    }
}

pub fn register_extra_components(registry: &mut ComponentRegistry) {
    let s: CompSaveFn = save_audio_source;
    let l: CompLoadFn = load_audio_source;
    registry.register::<AudioSourceComponent>("AudioSourceComponent", 1, false, s, l);
    let s: CompSaveFn = save_audio_listener;
    let l: CompLoadFn = load_audio_listener;
    registry.register::<AudioListenerComponent>("AudioListenerComponent", 1, false, s, l);
    let s: CompSaveFn = save_audio_reverb_zone;
    let l: CompLoadFn = load_audio_reverb_zone;
    registry.register::<AudioReverbZoneComponent>("AudioReverbZoneComponent", 1, false, s, l);
    let s: CompSaveFn = save_joint;
    let l: CompLoadFn = load_joint;
    registry.register::<JointComponent>("JointComponent", 1, false, s, l);
    let s: CompSaveFn = save_nav_mesh;
    let l: CompLoadFn = load_nav_mesh;
    registry.register::<NavMeshComponent>("NavMeshComponent", 1, false, s, l);
    let s: CompSaveFn = save_nav_agent;
    let l: CompLoadFn = load_nav_agent;
    registry.register::<NavAgentComponent>("NavAgentComponent", 1, false, s, l);
    let s: CompSaveFn = save_destructible;
    let l: CompLoadFn = load_destructible;
    registry.register::<DestructibleComponent>("DestructibleComponent", 2, false, s, l);
    let _ = Quat::identity();
}
