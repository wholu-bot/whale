//! Sync markers/groups, ported from `Sync.cpp`.

use crate::sampler::wrap_clip_time;
use crate::skeleton::{Clip, K_INVALID_CLIP, SyncMarker, SyncMethod};

pub fn sort_sync_markers(clip: &mut Clip) {
    clip.sync_markers.sort_by(|a, b| {
        a.time
            .partial_cmp(&b.time)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then_with(|| a.name_hash.cmp(&b.name_hash))
    });
}
fn sorted_markers(clip: &Clip) -> Vec<SyncMarker> {
    let mut m = clip.sync_markers.clone();
    m.sort_by(|a, b| {
        a.time
            .partial_cmp(&b.time)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then_with(|| a.name_hash.cmp(&b.name_hash))
    });
    m
}

pub fn normalized_phase(clip: &Clip, time: f32) -> f32 {
    if !(clip.duration > 0.0) {
        return 0.0;
    }
    (time / clip.duration).clamp(0.0, 1.0)
}

fn segment_fraction(
    markers: &[SyncMarker],
    index: usize,
    duration: f32,
    loop_: bool,
    time: f32,
) -> Option<f32> {
    if markers.is_empty() {
        return None;
    }
    let start = markers[index].time;
    let last = index + 1 >= markers.len();
    let end = if !last {
        markers[index + 1].time
    } else if loop_ {
        markers[0].time + duration
    } else {
        duration
    };
    let mut query = time;
    if loop_ && end > duration && query < start {
        query += duration;
    }
    if !(end > start) || query < start || query >= end {
        return None;
    }
    Some(((query - start) / (end - start)).clamp(0.0, 1.0))
}

pub fn sync_clip_time(leader: &Clip, leader_time: f32, target: &Clip, method: SyncMethod) -> f32 {
    if !(leader.duration > 0.0) || !(target.duration > 0.0) {
        return 0.0;
    }
    let leader_local = wrap_clip_time(leader_time, leader.duration, leader.loop_);
    let phase = normalized_phase(leader, leader_local);
    if method == SyncMethod::Marker
        && leader.sync_markers.len() >= 2
        && target.sync_markers.len() >= 2
    {
        let lm = sorted_markers(leader);
        let tm = sorted_markers(target);
        for (index, marker) in lm.iter().enumerate() {
            let Some(fraction) =
                segment_fraction(&lm, index, leader.duration, leader.loop_, leader_local)
            else {
                continue;
            };
            let name = marker.name_hash;
            for (ti, tmark) in tm.iter().enumerate() {
                if tmark.name_hash != name {
                    continue;
                }
                let target_next = if ti + 1 < tm.len() { ti + 1 } else { 0 };
                let next_name = lm[if index + 1 < lm.len() { index + 1 } else { 0 }].name_hash;
                if tm[target_next].name_hash != next_name {
                    break;
                }
                let start = tm[ti].time;
                let end = if target_next > ti {
                    tm[target_next].time
                } else if target.loop_ {
                    tm[0].time + target.duration
                } else {
                    target.duration
                };
                let mapped = start + (end - start) * fraction;
                return wrap_clip_time(mapped, target.duration, target.loop_);
            }
            break;
        }
    }
    wrap_clip_time(phase * target.duration, target.duration, target.loop_)
}

#[derive(Clone, Debug, Default)]
pub struct SyncGroup {
    clips: Vec<u16>,
    leader: usize,
    method: SyncMethod,
}
impl SyncGroup {
    pub fn add(&mut self, clip: u16) {
        self.clips.push(clip);
    }
    pub fn clear(&mut self) {
        self.clips.clear();
        self.leader = 0;
    }
    pub fn set_leader(&mut self, index: usize) {
        if index < self.clips.len() {
            self.leader = index;
        }
    }
    pub fn set_method(&mut self, method: SyncMethod) {
        self.method = method;
    }
    pub fn is_empty(&self) -> bool {
        self.clips.is_empty()
    }
    pub fn len(&self) -> usize {
        self.clips.len()
    }
    pub fn clip(&self, index: usize) -> u16 {
        self.clips[index]
    }
    pub fn leader_clip(&self) -> u16 {
        if self.clips.is_empty() {
            K_INVALID_CLIP
        } else {
            self.clips[self.leader]
        }
    }
    pub fn leader_index(&self) -> usize {
        self.leader
    }
    pub fn method(&self) -> SyncMethod {
        self.method
    }
    pub fn map_times(&self, library: &[Clip], leader_time: f32, out: &mut [f32]) {
        if out.len() != self.clips.len() || self.clips.is_empty() {
            return;
        }
        let Some(leader) = library.get(self.clips[self.leader] as usize) else {
            out.fill(0.0);
            return;
        };
        let leader_local = wrap_clip_time(leader_time, leader.duration, leader.loop_);
        for (i, &clip_idx) in self.clips.iter().enumerate() {
            if i == self.leader {
                out[i] = leader_local;
            } else {
                out[i] = library
                    .get(clip_idx as usize)
                    .map(|t| sync_clip_time(leader, leader_local, t, self.method))
                    .unwrap_or(0.0);
            }
        }
    }
    pub fn map(&self, library: &[Clip], leader_time: f32) -> Vec<f32> {
        let mut out = vec![0.0; self.clips.len()];
        self.map_times(library, leader_time, &mut out);
        out
    }
}
