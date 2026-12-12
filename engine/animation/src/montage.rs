//! Montage slot, ported (core) from `Montage.h/.cpp`: plain-clip and asset
//! playback with sections, fade in/out weight, upper-body mask, section
//! changes and event windows. Dead-blend/inertialization-deficit shaping is
//! represented by the documented stats fields but the fade stays linear.

use crate::events::append_events;
use crate::pose::{Pose, set_subtree_mask};
use crate::sampler::{sample_clip, wrap_clip_time};
use crate::skeleton::{AnimEvent, Clip, K_INVALID_BONE, K_INVALID_CLIP, Skeleton};

pub const K_INVALID_MONTAGE_SECTION: u16 = 0xFFFF;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MontageSection {
    pub name_hash: u32,
    pub start_time: f32,
    pub next_section: u32,
}
impl Default for MontageSection {
    fn default() -> Self {
        Self {
            name_hash: 0,
            start_time: 0.0,
            next_section: 0,
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct MontageAsset {
    pub name: String,
    pub clip: u16,
    pub sections: Vec<MontageSection>,
    pub loop_: bool,
}
impl MontageAsset {
    pub fn normalize(&mut self) {
        self.sections.sort_by(|a, b| {
            a.start_time
                .partial_cmp(&b.start_time)
                .unwrap_or(std::cmp::Ordering::Equal)
        });
    }
    pub fn find_section(&self, name_hash: u32) -> u16 {
        self.sections
            .iter()
            .position(|s| s.name_hash == name_hash)
            .map(|i| i as u16)
            .unwrap_or(K_INVALID_MONTAGE_SECTION)
    }
    pub fn valid(&self) -> bool {
        self.clip != K_INVALID_CLIP
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct MontageInertializationStats {
    pub applied_duration: f32,
    pub deficit: f32,
    pub chain_count: u32,
}

pub struct MontageSlot<'a> {
    skeleton: Option<&'a Skeleton>,
    clips: Option<&'a [Clip]>,
    asset: Option<&'a MontageAsset>,
    section: u16,
    clip: u16,
    time: f32,
    previous_time: f32,
    blend_in: f32,
    blend_elapsed: f32,
    blend_out: f32,
    stop_elapsed: f32,
    stop_start_weight: f32,
    weight: f32,
    play_rate: f32,
    loop_: bool,
    active: bool,
    stopping: bool,
    finished: bool,
    event_windows: Vec<(f32, f32)>,
    section_changes: Vec<u32>,
    mask: Vec<f32>,
}
impl<'a> Default for MontageSlot<'a> {
    fn default() -> Self {
        Self {
            skeleton: None,
            clips: None,
            asset: None,
            section: K_INVALID_MONTAGE_SECTION,
            clip: K_INVALID_CLIP,
            time: 0.0,
            previous_time: 0.0,
            blend_in: 0.0,
            blend_elapsed: 0.0,
            blend_out: 0.0,
            stop_elapsed: 0.0,
            stop_start_weight: 1.0,
            weight: 0.0,
            play_rate: 1.0,
            loop_: false,
            active: false,
            stopping: false,
            finished: false,
            event_windows: Vec::new(),
            section_changes: Vec::new(),
            mask: Vec::new(),
        }
    }
}
impl<'a> MontageSlot<'a> {
    pub fn bind(&mut self, skeleton: Option<&'a Skeleton>, clips: Option<&'a [Clip]>) {
        self.skeleton = skeleton;
        self.clips = clips;
        self.reset();
    }
    fn clip_at(&self, index: u16) -> Option<&'a Clip> {
        self.clips.and_then(|c| c.get(index as usize))
    }
    pub fn play(&mut self, clip: u16, blend_in: f32, loop_: bool, play_rate: f32) -> bool {
        if self.clip_at(clip).is_none() || self.skeleton.is_none() {
            return false;
        }
        self.clip = clip;
        self.time = 0.0;
        self.previous_time = 0.0;
        self.blend_in = blend_in.max(0.0);
        self.blend_elapsed = 0.0;
        self.blend_out = 0.0;
        self.stop_elapsed = 0.0;
        self.stop_start_weight = 1.0;
        self.weight = if self.blend_in > 0.0 { 0.0 } else { 1.0 };
        self.play_rate = if play_rate.is_finite() {
            play_rate
        } else {
            1.0
        };
        self.loop_ = loop_;
        self.active = true;
        self.stopping = false;
        self.finished = false;
        self.asset = None;
        self.section = K_INVALID_MONTAGE_SECTION;
        self.event_windows.clear();
        self.section_changes.clear();
        true
    }
    pub fn play_asset(
        &mut self,
        asset: &'a MontageAsset,
        section_index: u16,
        blend_in: f32,
        play_rate: f32,
    ) -> bool {
        if !asset.valid() || self.clip_at(asset.clip).is_none() || self.skeleton.is_none() {
            return false;
        }
        if asset.sections.is_empty() {
            return self.play(asset.clip, blend_in, asset.loop_, play_rate);
        }
        if !self.play(asset.clip, blend_in, false, play_rate) {
            return false;
        }
        self.asset = Some(asset);
        let index = if (section_index as usize) < asset.sections.len() {
            section_index
        } else {
            0
        };
        self.enter_section(index, true);
        self.event_windows.clear();
        true
    }
    fn push_section_change(&mut self) {
        if let (Some(asset), idx) = (self.asset, self.section) {
            if (idx as usize) < asset.sections.len() {
                self.section_changes
                    .push(asset.sections[idx as usize].name_hash);
            }
        }
    }
    fn enter_section(&mut self, index: u16, record: bool) -> bool {
        let Some(asset) = self.asset else {
            return false;
        };
        if (index as usize) >= asset.sections.len() {
            return false;
        }
        self.section = index;
        self.time = asset.sections[index as usize].start_time;
        self.previous_time = self.time;
        self.finished = false;
        if record {
            self.push_section_change();
        }
        true
    }
    pub fn jump_to_section(&mut self, name_hash: u32) -> bool {
        let Some(asset) = self.asset else {
            return false;
        };
        let idx = asset.find_section(name_hash);
        if idx == K_INVALID_MONTAGE_SECTION {
            return false;
        }
        self.jump_to_section_index(idx)
    }
    pub fn jump_to_section_index(&mut self, section_index: u16) -> bool {
        if self.asset.is_none() {
            return false;
        }
        if !self.enter_section(section_index, true) {
            return false;
        }
        self.event_windows.clear();
        self.previous_time = self.time;
        true
    }
    pub fn stop(&mut self, blend_out: f32) {
        if !self.active {
            return;
        }
        self.blend_out = blend_out.max(0.0);
        self.stop_elapsed = 0.0;
        self.stop_start_weight = self.weight;
        self.stopping = true;
        if self.blend_out <= 0.0 {
            self.reset();
        }
    }
    pub fn reset(&mut self) {
        self.clip = K_INVALID_CLIP;
        self.time = 0.0;
        self.previous_time = 0.0;
        self.blend_in = 0.0;
        self.blend_elapsed = 0.0;
        self.blend_out = 0.0;
        self.stop_elapsed = 0.0;
        self.stop_start_weight = 1.0;
        self.weight = 0.0;
        self.play_rate = 1.0;
        self.loop_ = false;
        self.active = false;
        self.stopping = false;
        self.finished = false;
        self.asset = None;
        self.section = K_INVALID_MONTAGE_SECTION;
        self.event_windows.clear();
        self.section_changes.clear();
    }
    fn section_end(&self) -> f32 {
        let Some(asset) = self.asset else {
            return f32::INFINITY;
        };
        let Some(clip) = self.clip_at(self.clip) else {
            return f32::INFINITY;
        };
        if (self.section as usize) < asset.sections.len() {
            let i = self.section as usize;
            if i + 1 < asset.sections.len() {
                asset.sections[i + 1].start_time
            } else {
                clip.duration
            }
        } else {
            clip.duration
        }
    }
    fn advance_to_next_section(&mut self) -> bool {
        let Some(asset) = self.asset else {
            return false;
        };
        if (self.section as usize) >= asset.sections.len() {
            return false;
        }
        let next = asset.sections[self.section as usize].next_section;
        if next == 0 {
            self.finished = true;
            return false;
        }
        let idx = asset.find_section(next);
        if idx == K_INVALID_MONTAGE_SECTION {
            self.finished = true;
            return false;
        }
        self.enter_section(idx, true)
    }
    fn advance_clock(&mut self, dt: f32) {
        let Some(clip) = self.clip_at(self.clip).cloned() else {
            return;
        };
        self.previous_time = self.time;
        if !(clip.duration > 0.0) {
            self.time = 0.0;
            self.finished = true;
        } else if self.asset.is_some() {
            // Section-aware advance.
            let mut remaining = dt * self.play_rate;
            let mut guard = 0;
            while remaining > 0.0 && guard < 64 {
                guard += 1;
                let end = self.section_end();
                let room = end - self.time;
                if remaining < room {
                    self.time += remaining;
                    remaining = 0.0;
                } else {
                    self.time = end;
                    remaining -= room;
                    if !self.advance_to_next_section() {
                        break;
                    }
                }
            }
            if self.finished {
                self.time = self.section_end();
            }
        } else {
            self.time = wrap_clip_time(self.time + dt * self.play_rate, clip.duration, self.loop_);
            if !self.loop_ && self.time >= clip.duration {
                self.finished = true;
            }
        }
        self.event_windows.push((self.previous_time, self.time));
    }
    pub fn update(&mut self, dt: f32) {
        let step = dt.max(0.0);
        if !self.active {
            return;
        }
        self.advance_clock(step);
        if self.blend_elapsed < self.blend_in {
            self.blend_elapsed += step;
        }
        if self.stopping {
            self.stop_elapsed += step;
            if self.blend_out > 0.0 {
                let t = (self.stop_elapsed / self.blend_out).clamp(0.0, 1.0);
                self.weight = self.stop_start_weight * (1.0 - t);
            }
            if self.stop_elapsed >= self.blend_out {
                // Keep event windows for final dispatch, deactivate.
                let finished = self.finished;
                let windows = std::mem::take(&mut self.event_windows);
                let changes = std::mem::take(&mut self.section_changes);
                self.reset();
                self.event_windows = windows;
                self.section_changes = changes;
                self.finished = finished;
            }
        } else {
            self.weight = if self.blend_in > 0.0 {
                (self.blend_elapsed / self.blend_in).clamp(0.0, 1.0)
            } else {
                1.0
            };
            if self.finished && !self.loop_ && self.asset.is_none() {
                // Non-looping plain clip finished: fade handled by caller weight;
                // deactivate after reaching end (events retained).
                let windows = std::mem::take(&mut self.event_windows);
                let changes = std::mem::take(&mut self.section_changes);
                self.reset();
                self.event_windows = windows;
                self.section_changes = changes;
                self.finished = true;
            }
        }
    }
    pub fn sample(&self, out: &mut Pose) -> bool {
        let Some(skeleton) = self.skeleton else {
            return false;
        };
        out.reset_to_bind(skeleton);
        if !self.active {
            return false;
        }
        let Some(clip) = self.clip_at(self.clip) else {
            return false;
        };
        sample_clip(clip, self.time, out);
        true
    }
    pub fn set_mask(&mut self, mask: Vec<f32>) {
        self.mask = mask;
    }
    pub fn mask(&self) -> &[f32] {
        &self.mask
    }
    pub fn set_upper_body_mask(
        &mut self,
        skeleton: &Skeleton,
        spine_root: u16,
        include_root: bool,
    ) {
        self.mask = vec![0.0; skeleton.bone_count()];
        set_subtree_mask(skeleton, spine_root, 1.0, &mut self.mask, include_root);
        if skeleton.root() != K_INVALID_BONE && (skeleton.root() as usize) < self.mask.len() {
            self.mask[skeleton.root() as usize] = 0.0;
        }
    }
    pub fn active(&self) -> bool {
        self.active
    }
    pub fn stopping(&self) -> bool {
        self.stopping
    }
    pub fn finished(&self) -> bool {
        self.finished
    }
    pub fn clip(&self) -> u16 {
        self.clip
    }
    pub fn time(&self) -> f32 {
        self.time
    }
    pub fn weight(&self) -> f32 {
        self.weight
    }
    pub fn play_rate(&self) -> f32 {
        self.play_rate
    }
    pub fn section_index(&self) -> u16 {
        self.section
    }
    pub fn section_name(&self) -> u32 {
        match self.asset {
            Some(a) if (self.section as usize) < a.sections.len() => {
                a.sections[self.section as usize].name_hash
            }
            _ => 0,
        }
    }
    pub fn section_start(&self) -> f32 {
        match self.asset {
            Some(a) if (self.section as usize) < a.sections.len() => {
                a.sections[self.section as usize].start_time
            }
            _ => 0.0,
        }
    }
    pub fn section_end_time(&self) -> f32 {
        self.section_end()
    }
    pub fn take_section_changes(&mut self) -> Vec<u32> {
        std::mem::take(&mut self.section_changes)
    }
    pub fn collect_events(&self, out: &mut Vec<AnimEvent>) {
        let Some(clip) = self.clip_at(self.clip) else {
            return;
        };
        for &(from, to) in &self.event_windows {
            append_events(clip, from, to, out);
        }
    }
    pub fn inertialization_stats(&self) -> MontageInertializationStats {
        MontageInertializationStats::default()
    }
}
