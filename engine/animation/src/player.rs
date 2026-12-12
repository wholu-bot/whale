//! Player + AnimationSnapshot, ported from `Player.cpp` /
//! `AnimationSnapshot.h` (core: bind/play/play_at/stop, cross-fade with two
//! clocks, root-motion accumulation, montage layering, events). The C++
//! ControlRig hook is not carried over; `pre_rig_pose` still snapshots the
//! sampled pose before any external rig could run.

use crate::events::{append_events, sort_events};
use crate::math::{Quat, Vec3, clamp};
use crate::montage::{MontageAsset, MontageSlot};
use crate::pose::{Pose, blend_pose, blend_pose_masked};
use crate::sampler::{sample_clip, sample_root, wrap_clip_time};
use crate::skeleton::{AnimEvent, Clip, K_INVALID_CLIP, Skeleton};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RootMotionDelta {
    pub translation: Vec3,
    pub rotation: Quat,
    pub has_motion: bool,
}
impl Default for RootMotionDelta {
    fn default() -> Self {
        Self {
            translation: Vec3::zero(),
            rotation: Quat::identity(),
            has_motion: false,
        }
    }
}

fn repeat_rotation(base: Quat, mut count: u32) -> Quat {
    let mut result = Quat::identity();
    let mut base = base;
    while count > 0 {
        if count & 1 != 0 {
            result = (base * result).normalized();
        }
        base = (base * base).normalized();
        count >>= 1;
    }
    result
}

pub struct Player<'a> {
    skeleton: Option<&'a Skeleton>,
    clips: Option<&'a [Clip]>,
    current_clip: u16,
    previous_clip: u16,
    current_time: f32,
    previous_time: f32,
    fade_elapsed: f32,
    fade_duration: f32,
    speed: f32,
    time_scale: f32,
    play_rate: f32,
    paused: bool,
    root_motion_enabled: bool,
    current_pose: Pose,
    previous_pose: Pose,
    montage_pose: Pose,
    pre_rig_pose: Pose,
    montage: MontageSlot<'a>,
    control_rig: Option<crate::controlrig::ControlRig>,
    events: Vec<AnimEvent>,
    root_delta: RootMotionDelta,
}
impl<'a> Default for Player<'a> {
    fn default() -> Self {
        Self::new()
    }
}
impl<'a> Player<'a> {
    pub fn new() -> Self {
        Self {
            skeleton: None,
            clips: None,
            current_clip: K_INVALID_CLIP,
            previous_clip: K_INVALID_CLIP,
            current_time: 0.0,
            previous_time: 0.0,
            fade_elapsed: 0.0,
            fade_duration: 0.0,
            speed: 1.0,
            time_scale: 1.0,
            play_rate: 1.0,
            paused: false,
            root_motion_enabled: false,
            current_pose: Pose::default(),
            previous_pose: Pose::default(),
            montage_pose: Pose::default(),
            pre_rig_pose: Pose::default(),
            montage: MontageSlot::default(),
            control_rig: None,
            events: Vec::new(),
            root_delta: RootMotionDelta::default(),
        }
    }
    pub fn bind(&mut self, skeleton: Option<&'a Skeleton>, clips: Option<&'a [Clip]>) {
        self.skeleton = skeleton;
        self.clips = clips;
        if let Some(s) = skeleton {
            self.current_pose.reset_to_bind(s);
            self.previous_pose.reset_to_bind(s);
            self.montage_pose.reset_to_bind(s);
            self.pre_rig_pose.reset_to_bind(s);
        }
        self.current_clip = K_INVALID_CLIP;
        self.previous_clip = K_INVALID_CLIP;
        self.current_time = 0.0;
        self.previous_time = 0.0;
        self.fade_elapsed = 0.0;
        self.fade_duration = 0.0;
        self.root_delta = RootMotionDelta::default();
        self.events.clear();
        self.montage.bind(skeleton, clips);
    }
    fn clip_at(&self, index: u16) -> Option<&'a Clip> {
        self.clips.and_then(|c| c.get(index as usize))
    }
    pub fn play(&mut self, clip: u16, fade_duration: f32, restart: bool) {
        if self.clip_at(clip).is_none() {
            return;
        }
        if !restart && clip == self.current_clip && self.previous_clip == K_INVALID_CLIP {
            return;
        }
        if self.current_clip != K_INVALID_CLIP {
            self.previous_clip = self.current_clip;
            self.previous_time = self.current_time;
            self.previous_pose = self.current_pose.clone();
        } else {
            self.previous_clip = K_INVALID_CLIP;
        }
        self.current_clip = clip;
        self.current_time = 0.0;
        self.fade_duration = fade_duration.max(0.0);
        self.fade_elapsed = 0.0;
        if self.fade_duration <= 0.0 || self.previous_clip == K_INVALID_CLIP {
            self.previous_clip = K_INVALID_CLIP;
        }
        self.evaluate();
    }
    pub fn play_at(&mut self, clip: u16, time: f32, fade_duration: f32) {
        let Some(target) = self.clip_at(clip).cloned() else {
            return;
        };
        let wrapped = wrap_clip_time(time, target.duration, target.loop_);
        if clip == self.current_clip
            && self.previous_clip == K_INVALID_CLIP
            && (wrapped - self.current_time).abs() <= 0.5 / 30.0
        {
            return;
        }
        if self.current_clip != K_INVALID_CLIP {
            self.previous_clip = self.current_clip;
            self.previous_time = self.current_time;
            self.previous_pose = self.current_pose.clone();
        } else {
            self.previous_clip = K_INVALID_CLIP;
        }
        self.current_clip = clip;
        self.current_time = wrapped;
        self.fade_duration = fade_duration.max(0.0);
        self.fade_elapsed = 0.0;
        if self.fade_duration <= 0.0 || self.previous_clip == K_INVALID_CLIP {
            self.previous_clip = K_INVALID_CLIP;
        }
        self.evaluate();
    }
    pub fn stop(&mut self) {
        self.current_clip = K_INVALID_CLIP;
        self.previous_clip = K_INVALID_CLIP;
        if let Some(s) = self.skeleton {
            self.current_pose.reset_to_bind(s);
            self.pre_rig_pose = self.current_pose.clone();
        }
    }
    fn accumulate_root_motion(&mut self, clip_index: u16, previous_time: f32, current_time: f32) {
        if !self.root_motion_enabled {
            return;
        }
        let Some(skeleton) = self.skeleton else {
            return;
        };
        let Some(clip) = self.clip_at(clip_index).cloned() else {
            return;
        };
        if clip.root_bone == crate::skeleton::K_INVALID_BONE {
            return;
        }
        let duration = clip.duration;
        if !(duration > 0.0) || !previous_time.is_finite() || !current_time.is_finite() {
            return;
        }
        self.root_delta.has_motion = true;
        let total = current_time - previous_time;
        if total == 0.0 {
            return;
        }
        let backwards = total < 0.0;
        let magnitude = total.abs();
        let start = sample_root(&clip, skeleton, 0.0);
        let end = sample_root(&clip, skeleton, duration);
        let position = wrap_clip_time(previous_time, duration, clip.loop_);
        let reachable = if backwards {
            position
        } else {
            duration - position
        };
        let add_segment = |from_t: f32, to_t: f32, delta: &mut RootMotionDelta| {
            let from = sample_root(&clip, skeleton, from_t);
            let to = sample_root(&clip, skeleton, to_t);
            delta.translation += to.position - from.position;
            let d = (to.rotation * from.rotation.conjugate()).normalized();
            delta.rotation = (d * delta.rotation).normalized();
        };
        if !clip.loop_ || magnitude <= reachable {
            let to = if backwards {
                (position - magnitude).max(0.0)
            } else {
                (position + magnitude).min(duration)
            };
            add_segment(position, to, &mut self.root_delta);
            return;
        }
        let remainder = magnitude - reachable;
        let loops = (remainder as f64) / (duration as f64);
        if !(loops >= 0.0) || loops > 1e9 {
            self.root_delta.has_motion = false;
            return;
        }
        let whole = loops as u32;
        let partial = remainder - (whole as f32) * duration;
        if backwards {
            add_segment(position, 0.0, &mut self.root_delta);
        } else {
            add_segment(position, duration, &mut self.root_delta);
        }
        if whole > 0 {
            self.root_delta.translation += (end.position - start.position) * (whole as f32);
            let loop_rot = (end.rotation * start.rotation.conjugate()).normalized();
            self.root_delta.rotation =
                (repeat_rotation(loop_rot, whole) * self.root_delta.rotation).normalized();
        }
        if partial > 0.0 {
            if backwards {
                add_segment(duration, duration - partial, &mut self.root_delta);
            } else {
                add_segment(0.0, partial, &mut self.root_delta);
            }
        }
    }
    pub fn update(&mut self, dt: f32) {
        if self.skeleton.is_none() {
            return;
        }
        self.events.clear();
        let step = dt.max(0.0);
        let animation_dt = step * self.speed * self.time_scale * self.play_rate;
        let old_current = self.current_time;
        let old_previous = self.previous_time;
        let ev_current = self.current_clip;
        let ev_previous = self.previous_clip;
        if !self.paused {
            if self.current_clip != K_INVALID_CLIP && self.clip_at(self.current_clip).is_some() {
                let raw = self.current_time + animation_dt;
                let old = self.current_time;
                let clip = self.clip_at(self.current_clip).unwrap();
                self.current_time = wrap_clip_time(raw, clip.duration, clip.loop_);
                self.accumulate_root_motion(self.current_clip, old, raw);
                let _ = old_current;
            }
            if self.previous_clip != K_INVALID_CLIP {
                let clip = self.clip_at(self.previous_clip).cloned();
                if let Some(clip) = clip {
                    self.previous_time = wrap_clip_time(
                        self.previous_time + animation_dt,
                        clip.duration,
                        clip.loop_,
                    );
                }
                self.fade_elapsed += step;
            }
            self.montage.update(step);
        }
        self.evaluate();
        if let Some(rig) = &mut self.control_rig {
            rig.apply(&mut self.current_pose, step);
        }
        if self.paused {
            return;
        }
        if let Some(current) = self.clip_at(ev_current).cloned() {
            append_events(&current, old_current, self.current_time, &mut self.events);
        }
        if let Some(previous) = self.clip_at(ev_previous).cloned() {
            append_events(
                &previous,
                old_previous,
                self.previous_time,
                &mut self.events,
            );
        }
        self.montage.collect_events(&mut self.events);
        sort_events(&mut self.events);
    }
    pub fn evaluate(&mut self) {
        let Some(skeleton) = self.skeleton else {
            return;
        };
        self.current_pose.reset_to_bind(skeleton);
        if let Some(clip) = self.clip_at(self.current_clip).cloned() {
            sample_clip(&clip, self.current_time, &mut self.current_pose);
        }
        if self.previous_clip != K_INVALID_CLIP {
            self.previous_pose.reset_to_bind(skeleton);
            if let Some(clip) = self.clip_at(self.previous_clip).cloned() {
                sample_clip(&clip, self.previous_time, &mut self.previous_pose);
            }
            let alpha = if self.fade_duration > 0.0 {
                clamp(self.fade_elapsed / self.fade_duration, 0.0, 1.0)
            } else {
                1.0
            };
            let blended = blend_pose(
                &self.previous_pose.clone(),
                &self.current_pose.clone(),
                alpha,
            );
            self.current_pose = blended;
            if alpha >= 1.0 {
                self.previous_clip = K_INVALID_CLIP;
            }
        }
        if self.montage.active()
            && self.montage.weight() > 0.0
            && self.montage.sample(&mut self.montage_pose)
        {
            let w = self.montage.weight();
            let mask = self.montage.mask().to_vec();
            self.current_pose = blend_pose_masked(
                &self.current_pose.clone(),
                &self.montage_pose.clone(),
                w,
                &mask,
            );
        }
        self.pre_rig_pose = self.current_pose.clone();
    }
    // Montage delegations
    pub fn play_montage(&mut self, clip: u16, blend_in: f32, loop_: bool, play_rate: f32) -> bool {
        let ok = self.montage.play(clip, blend_in, loop_, play_rate);
        if ok {
            self.evaluate();
        }
        ok
    }
    pub fn play_montage_asset(
        &mut self,
        asset: &'a MontageAsset,
        section: u16,
        blend_in: f32,
        play_rate: f32,
    ) -> bool {
        let ok = self.montage.play_asset(asset, section, blend_in, play_rate);
        if ok {
            self.evaluate();
        }
        ok
    }
    pub fn jump_montage_section(&mut self, name_hash: u32) -> bool {
        let ok = self.montage.jump_to_section(name_hash);
        if ok {
            self.evaluate();
        }
        ok
    }
    pub fn stop_montage(&mut self, blend_out: f32) {
        self.montage.stop(blend_out);
        self.evaluate();
    }
    pub fn set_montage_mask(&mut self, mask: Vec<f32>) {
        self.montage.set_mask(mask);
        self.evaluate();
    }
    pub fn set_upper_body_montage_mask(
        &mut self,
        skeleton: &Skeleton,
        spine_root: u16,
        include_root: bool,
    ) {
        // Skeleton passed must be the bound one for mask sizing; clone-free path
        // uses the provided reference only to build the mask.
        self.montage
            .set_upper_body_mask(skeleton, spine_root, include_root);
        self.evaluate();
    }
    pub fn set_control_rig(&mut self, rig: Option<crate::controlrig::ControlRig>) {
        self.control_rig = rig;
    }
    pub fn control_rig(&self) -> Option<&crate::controlrig::ControlRig> {
        self.control_rig.as_ref()
    }
    pub fn control_rig_mut(&mut self) -> Option<&mut crate::controlrig::ControlRig> {
        self.control_rig.as_mut()
    }
    pub fn apply_control_rig(&mut self, dt: f32) -> bool {
        match &mut self.control_rig {
            Some(rig) => rig.apply(&mut self.current_pose, dt),
            None => false,
        }
    }
    pub fn montage_mut(&mut self) -> &mut MontageSlot<'a> {
        &mut self.montage
    }
    pub fn montage(&self) -> &MontageSlot<'a> {
        &self.montage
    }
    pub fn take_montage_section_changes(&mut self) -> Vec<u32> {
        self.montage.take_section_changes()
    }
    // Accessors / setters
    pub fn set_speed(&mut self, speed: f32) {
        if speed.is_finite() {
            self.speed = speed;
        }
    }
    pub fn set_time_scale(&mut self, v: f32) {
        if v.is_finite() {
            self.time_scale = v;
        }
    }
    pub fn set_paused(&mut self, p: bool) {
        self.paused = p;
    }
    pub fn set_root_motion_enabled(&mut self, e: bool) {
        self.root_motion_enabled = e;
    }
    pub fn set_play_rate(&mut self, rate: f32) {
        if rate.is_finite() {
            self.play_rate = rate;
        }
    }
    pub fn play_rate(&self) -> f32 {
        self.play_rate
    }
    pub fn pose(&self) -> &Pose {
        &self.current_pose
    }
    pub fn previous_pose(&self) -> &Pose {
        &self.previous_pose
    }
    pub fn pre_rig_pose(&self) -> &Pose {
        &self.pre_rig_pose
    }
    pub fn current_clip(&self) -> u16 {
        self.current_clip
    }
    pub fn current_time(&self) -> f32 {
        self.current_time
    }
    pub fn speed(&self) -> f32 {
        self.speed
    }
    pub fn time_scale(&self) -> f32 {
        self.time_scale
    }
    pub fn paused(&self) -> bool {
        self.paused
    }
    pub fn fading(&self) -> bool {
        self.previous_clip != K_INVALID_CLIP
    }
    pub fn skeleton(&self) -> Option<&'a Skeleton> {
        self.skeleton
    }
    pub fn clips(&self) -> Option<&'a [Clip]> {
        self.clips
    }
    pub fn take_root_motion(&mut self) -> RootMotionDelta {
        std::mem::take(&mut self.root_delta)
    }
    pub fn events(&self) -> &[AnimEvent] {
        &self.events
    }
    pub fn take_events(&mut self) -> Vec<AnimEvent> {
        std::mem::take(&mut self.events)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AnimationSnapshot {
    pub clip: u16,
    pub clip_time: f32,
    pub speed: f32,
    pub time_scale: f32,
    pub paused: bool,
    pub has_state_machine: bool,
    pub state: u16,
    pub state_elapsed: f32,
    pub state_initialized: bool,
}
impl Default for AnimationSnapshot {
    fn default() -> Self {
        Self {
            clip: K_INVALID_CLIP,
            clip_time: 0.0,
            speed: 1.0,
            time_scale: 1.0,
            paused: false,
            has_state_machine: false,
            state: 0,
            state_elapsed: 0.0,
            state_initialized: false,
        }
    }
}
impl AnimationSnapshot {
    pub fn capture(
        player: &Player,
        runtime: Option<&crate::statemachine::StateMachineRuntime>,
    ) -> Self {
        let mut s = Self {
            clip: player.current_clip(),
            clip_time: player.current_time(),
            speed: player.speed(),
            time_scale: player.time_scale(),
            paused: player.paused(),
            ..Default::default()
        };
        if let Some(r) = runtime {
            s.has_state_machine = true;
            s.state = r.current;
            s.state_elapsed = r.elapsed;
            s.state_initialized = r.initialized;
        }
        s
    }
    pub fn restore(
        &self,
        player: &mut Player,
        runtime: Option<&mut crate::statemachine::StateMachineRuntime>,
    ) -> bool {
        if self.clip == K_INVALID_CLIP {
            return false;
        }
        player.play_at(self.clip, self.clip_time, 0.0);
        player.set_speed(self.speed);
        player.set_time_scale(self.time_scale);
        player.set_paused(self.paused);
        if let Some(r) = runtime {
            if self.has_state_machine {
                r.current = self.state;
                r.elapsed = self.state_elapsed;
                r.initialized = self.state_initialized;
            }
        }
        true
    }
}
