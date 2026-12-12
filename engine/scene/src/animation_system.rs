//! Animation system, ported from `AnimationSystem.cpp`: samples
//! every AnimationPlayerComponent before the physics sync, in
//! ascending entity order, advances only on the fixed step, and
//! converts root motion into character desired velocity or a
//! local-transform delta for pure animated roots.

use crate::components::TransformComponent;
use crate::math::{Quat, Transform, Vec3};
use crate::physics_components::CharacterComponent;
use crate::registry::{ComponentRegistry, Scene};

/// Renderer-facing binding for a skinned mesh (handles, not dereferenced).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SkeletonComponent {
    pub mesh: u32,
    pub material: u32,
    pub skeleton_index: u16,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RootMotionKey {
    pub time: f32,
    pub position: Vec3,
    pub rotation: Quat,
}

#[derive(Clone, Debug, PartialEq)]
pub struct AnimationClip {
    pub duration: f32,
    pub loop_: bool,
    pub root_keys: Vec<RootMotionKey>,
}

impl AnimationClip {
    #[must_use]
    pub fn sample_root(&self, time: f32) -> (Vec3, Quat) {
        if self.root_keys.is_empty() {
            return (Vec3::zero(), Quat::identity());
        }
        if self.root_keys.len() == 1 || time <= self.root_keys[0].time {
            let key = &self.root_keys[0];
            return (key.position, key.rotation);
        }
        for window in self.root_keys.windows(2) {
            let (a, b) = (&window[0], &window[1]);
            if time <= b.time {
                let span = (b.time - a.time).max(1e-6);
                let t = ((time - a.time) / span).clamp(0.0, 1.0);
                return (
                    a.position + (b.position - a.position) * t,
                    a.rotation.nlerp(b.rotation, t),
                );
            }
        }
        let last = self.root_keys.last().expect("keys");
        (last.position, last.rotation)
    }
}

#[derive(Clone, Debug, Default)]
pub struct AnimationLibrary {
    pub skeleton_bone_count: usize,
    pub clips: Vec<AnimationClip>,
}

impl AnimationLibrary {
    #[must_use]
    pub fn ready(&self) -> bool {
        self.skeleton_bone_count > 0 && !self.clips.is_empty()
    }
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.skeleton_bone_count == 0 && self.clips.is_empty()
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RootMotionDelta {
    pub has_motion: bool,
    pub translation: Vec3,
    pub rotation: Quat,
}
impl RootMotionDelta {
    pub fn none() -> Self {
        Self {
            has_motion: false,
            translation: Vec3::zero(),
            rotation: Quat::identity(),
        }
    }
}

/// Minimal player mirroring the anim::Player surface the system uses:
/// bind/play/update with root-motion accumulation.
#[derive(Clone, Debug)]
pub struct AnimationPlayer {
    bound: bool,
    clip: u16,
    time: f32,
    speed: f32,
    paused: bool,
    root_motion_enabled: bool,
    pending_root_motion: RootMotionDelta,
    prev_root_position: Vec3,
    prev_root_rotation: Quat,
    has_prev_root: bool,
}

impl Default for AnimationPlayer {
    fn default() -> Self {
        Self {
            bound: false,
            clip: 0,
            time: 0.0,
            speed: 1.0,
            paused: false,
            root_motion_enabled: false,
            pending_root_motion: RootMotionDelta::none(),
            prev_root_position: Vec3::zero(),
            prev_root_rotation: Quat::identity(),
            has_prev_root: false,
        }
    }
}

impl AnimationPlayer {
    pub fn bind(&mut self, library: &AnimationLibrary) {
        self.bound = library.ready();
        if self.bound {
            self.clip = 0;
            self.time = 0.0;
            self.has_prev_root = false;
        }
    }
    pub fn set_root_motion_enabled(&mut self, enabled: bool) {
        self.root_motion_enabled = enabled;
    }
    pub fn set_speed(&mut self, speed: f32) {
        self.speed = if speed.is_finite() { speed } else { 1.0 };
    }
    pub fn set_paused(&mut self, paused: bool) {
        self.paused = paused;
    }
    #[must_use]
    pub const fn bound(&self) -> bool {
        self.bound
    }
    #[must_use]
    pub const fn clip(&self) -> u16 {
        self.clip
    }
    #[must_use]
    pub const fn time(&self) -> f32 {
        self.time
    }
    #[must_use]
    pub const fn paused(&self) -> bool {
        self.paused
    }

    pub fn play(&mut self, clip: u16, _fade_duration: f32, restart: bool) {
        self.clip = clip;
        if restart {
            self.time = 0.0;
            self.has_prev_root = false;
            self.pending_root_motion = RootMotionDelta::none();
        }
    }

    pub fn update(&mut self, dt: f32, library: &AnimationLibrary) {
        if !self.bound || self.paused || dt <= 0.0 {
            return;
        }
        let Some(clip) = library.clips.get(self.clip as usize) else {
            return;
        };
        let (prev_pos, prev_rot) = if self.has_prev_root {
            (self.prev_root_position, self.prev_root_rotation)
        } else {
            clip.sample_root(self.time)
        };
        let mut next_time = self.time + dt * self.speed;
        if clip.duration > 0.0 {
            if clip.loop_ {
                next_time = next_time.rem_euclid(clip.duration);
            } else {
                next_time = next_time.clamp(0.0, clip.duration);
            }
        }
        self.time = next_time;
        if self.root_motion_enabled {
            let (pos, rot) = clip.sample_root(self.time);
            let delta_rot =
                rot.mul_quat(Quat::new(-prev_rot.x, -prev_rot.y, -prev_rot.z, prev_rot.w));
            self.pending_root_motion = RootMotionDelta {
                has_motion: true,
                translation: pos - prev_pos,
                rotation: delta_rot.normalized(),
            };
            self.prev_root_position = pos;
            self.prev_root_rotation = rot;
            self.has_prev_root = true;
        }
    }

    pub fn take_root_motion(&mut self) -> RootMotionDelta {
        std::mem::replace(&mut self.pending_root_motion, RootMotionDelta::none())
    }
}

#[derive(Clone, Debug)]
pub struct AnimationPlayerComponent {
    pub skeleton_index: u16,
    pub clip_index: u16,
    pub speed: f32,
    pub loop_: bool,
    pub paused: bool,
    pub root_motion: bool,
    pub root_pinned: bool,
    pub player: AnimationPlayer,
    pub bound: bool,
}

impl Default for AnimationPlayerComponent {
    fn default() -> Self {
        Self {
            skeleton_index: 0,
            clip_index: 0,
            speed: 1.0,
            loop_: true,
            paused: false,
            root_motion: false,
            root_pinned: false,
            player: AnimationPlayer::default(),
            bound: false,
        }
    }
}

#[derive(Default)]
pub struct AnimationSystem {
    library: AnimationLibrary,
    ready: bool,
}

impl AnimationSystem {
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }
    pub fn set_library(&mut self, library: AnimationLibrary) {
        self.ready = library.ready();
        self.library = library;
    }
    #[must_use]
    pub const fn ready(&self) -> bool {
        self.ready
    }
    #[must_use]
    pub fn library(&self) -> &AnimationLibrary {
        &self.library
    }

    fn bind(&self, component: &mut AnimationPlayerComponent) {
        component.player.bind(&self.library);
        component
            .player
            .set_root_motion_enabled(component.root_motion);
        component.bound = true;
    }

    pub fn play(
        &self,
        scene: &mut Scene,
        entity: crate::entity::Entity,
        clip: u16,
        fade_duration: f32,
        restart: bool,
    ) {
        if clip as usize >= self.library.clips.len() {
            return;
        }
        let Some(component) = scene.get_mut::<AnimationPlayerComponent>(entity) else {
            return;
        };
        if !component.bound {
            self.bind(component);
        }
        component.clip_index = clip;
        component.player.play(clip, fade_duration, restart);
    }

    pub fn update(&mut self, scene: &mut Scene, fixed_dt: f32) {
        if !self.ready {
            return;
        }
        let mut entities = scene.entities();
        entities.sort_by_key(|&e| crate::entity::entity_index(e));
        for entity in entities {
            if !scene.has::<AnimationPlayerComponent>(entity) {
                continue;
            }
            let library = self.library.clone();
            let mut delta = RootMotionDelta::none();
            let root_motion_enabled;
            {
                let component = scene
                    .get_mut::<AnimationPlayerComponent>(entity)
                    .expect("anim");
                if !component.bound {
                    self.bind(component);
                    component.player.play(component.clip_index, 0.0, true);
                }
                component.player.set_speed(component.speed);
                component.player.set_paused(component.paused);
                component
                    .player
                    .set_root_motion_enabled(component.root_motion);
                root_motion_enabled = component.root_motion;
                if !component.paused {
                    component.player.update(fixed_dt, &library);
                }
                if component.root_motion {
                    delta = component.player.take_root_motion();
                }
            }
            if root_motion_enabled && delta.has_motion {
                if scene.has::<CharacterComponent>(entity) {
                    if fixed_dt > 0.0 {
                        if let Some(character) = scene.get_mut::<CharacterComponent>(entity) {
                            character.desired_velocity += delta.translation / fixed_dt;
                        }
                    }
                } else if let Some(transform) = scene.get::<TransformComponent>(entity).copied() {
                    let mut local = transform.local;
                    local.position += delta.translation;
                    local.rotation = delta.rotation.mul_quat(local.rotation).normalized();
                    let _ = scene.set_local_transform(entity, local);
                }
            }
            let _ = Transform::default();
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

/// Registers the runtime animation components (not serialized).
pub fn register_animation_components(registry: &mut ComponentRegistry) {
    registry.register::<SkeletonComponent>("SkeletonComponent", 1, false, save_empty, load_empty);
    registry.register::<AnimationPlayerComponent>(
        "AnimationPlayerComponent",
        1,
        false,
        save_empty,
        load_empty,
    );
}
