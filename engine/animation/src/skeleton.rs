//! Skeleton + Clip types, ported from `Skeleton.h/.cpp` and `Clip.h`.

use crate::math::{Mat4, Transform, decompose};

pub type BoneIndex = u16;
pub const K_INVALID_BONE: BoneIndex = 0xFFFF;
pub const K_MAX_BONES: u16 = 128;
pub const K_MAX_INFLUENCES: u16 = 4;

pub fn hash_name(name: &str) -> u32 {
    let mut hash: u32 = 2166136261;
    for b in name.bytes() {
        hash ^= u32::from(b);
        hash = hash.wrapping_mul(16777619);
    }
    hash
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bone {
    pub parent: BoneIndex,
    pub first_child: BoneIndex,
    pub next_sibling: BoneIndex,
    pub name_hash: u32,
    pub bind_local: Transform,
    pub inverse_bind: Mat4,
}
impl Default for Bone {
    fn default() -> Self {
        Self {
            parent: K_INVALID_BONE,
            first_child: K_INVALID_BONE,
            next_sibling: K_INVALID_BONE,
            name_hash: 0,
            bind_local: Transform::default(),
            inverse_bind: Mat4::identity(),
        }
    }
}

#[derive(Clone, Debug)]
pub struct BoneDesc {
    pub name_hash: u32,
    pub parent: BoneIndex,
    pub bind_local: Transform,
    pub bind_global: Mat4,
    pub has_bind_global: bool,
    pub name: String,
}
impl Default for BoneDesc {
    fn default() -> Self {
        Self {
            name_hash: 0,
            parent: K_INVALID_BONE,
            bind_local: Transform::default(),
            bind_global: Mat4::identity(),
            has_bind_global: false,
            name: String::new(),
        }
    }
}
impl BoneDesc {
    pub fn named(name: &str, parent: BoneIndex, bind_local: Transform) -> Self {
        Self {
            name_hash: hash_name(name),
            parent,
            bind_local,
            name: name.to_string(),
            ..Default::default()
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct Skeleton {
    pub bones: Vec<Bone>,
    pub bind_global: Vec<Mat4>,
    names: Vec<String>,
    root: BoneIndex,
    active_bones: u16,
    max_influences: u16,
}

fn invertible(m: &Mat4) -> bool {
    let d = m.m[0] * (m.m[5] * m.m[10] - m.m[9] * m.m[6])
        - m.m[4] * (m.m[1] * m.m[10] - m.m[9] * m.m[2])
        + m.m[8] * (m.m[1] * m.m[6] - m.m[5] * m.m[2]);
    d.is_finite() && d.abs() > 1e-12
}

impl Skeleton {
    pub fn new() -> Self {
        Self {
            max_influences: K_MAX_INFLUENCES,
            root: K_INVALID_BONE,
            ..Default::default()
        }
    }
    pub fn build(&mut self, descs: &[BoneDesc]) -> bool {
        let reject = |s: &mut Self| -> bool {
            s.bones.clear();
            s.bind_global.clear();
            s.names.clear();
            s.root = K_INVALID_BONE;
            s.active_bones = 0;
            false
        };
        if descs.is_empty() || descs.len() > K_MAX_BONES as usize {
            return reject(self);
        }
        self.bones = vec![Bone::default(); descs.len()];
        self.bind_global = vec![Mat4::identity(); descs.len()];
        self.root = K_INVALID_BONE;
        for (i, d) in descs.iter().enumerate() {
            if d.parent != K_INVALID_BONE && d.parent as usize >= i {
                return reject(self);
            }
            if d.has_bind_global {
                if !d.bind_global.is_finite() {
                    return reject(self);
                }
            } else if !d.bind_local.is_finite() {
                return reject(self);
            }
            if descs[..i].iter().any(|p| p.name_hash == d.name_hash) {
                return reject(self);
            }
            let bone = &mut self.bones[i];
            bone.parent = d.parent;
            bone.name_hash = d.name_hash;
            if !d.has_bind_global {
                bone.bind_local = d.bind_local;
            }
            if d.parent == K_INVALID_BONE {
                if self.root != K_INVALID_BONE {
                    return reject(self);
                }
                self.root = i as BoneIndex;
            }
        }
        if self.root == K_INVALID_BONE {
            return reject(self);
        }
        // Link children in declaration order.
        for i in 0..self.bones.len() {
            let parent = self.bones[i].parent;
            if parent == K_INVALID_BONE {
                continue;
            }
            let p = parent as usize;
            if self.bones[p].first_child == K_INVALID_BONE {
                self.bones[p].first_child = i as BoneIndex;
            } else {
                let mut sib = self.bones[p].first_child;
                while self.bones[sib as usize].next_sibling != K_INVALID_BONE {
                    sib = self.bones[sib as usize].next_sibling;
                }
                self.bones[sib as usize].next_sibling = i as BoneIndex;
            }
        }
        for i in 0..descs.len() {
            let d = &descs[i];
            let parent = self.bones[i].parent;
            let global = if d.has_bind_global {
                d.bind_global
            } else if parent == K_INVALID_BONE {
                d.bind_local.matrix()
            } else {
                self.bind_global[parent as usize] * d.bind_local.matrix()
            };
            self.bind_global[i] = global;
            if d.has_bind_global {
                let local = if parent == K_INVALID_BONE {
                    decompose(global)
                } else {
                    decompose(self.bind_global[parent as usize].inverse() * global)
                };
                if !local.is_finite() {
                    return reject(self);
                }
                self.bones[i].bind_local = local;
            }
            if !invertible(&global) {
                return reject(self);
            }
            self.bones[i].inverse_bind = global.inverse();
        }
        self.names = descs.iter().map(|d| d.name.clone()).collect();
        self.active_bones = self.bones.len() as u16;
        true
    }
    pub fn bone_count(&self) -> usize {
        self.bones.len()
    }
    pub fn is_empty(&self) -> bool {
        self.bones.is_empty()
    }
    pub fn root(&self) -> BoneIndex {
        self.root
    }
    pub fn active_bones(&self) -> u16 {
        self.active_bones
    }
    pub fn set_active_bones(&mut self, count: u16) {
        self.active_bones = count.min(self.bones.len() as u16);
    }
    pub fn max_influences(&self) -> u16 {
        self.max_influences
    }
    pub fn find_bone(&self, name_hash: u32) -> BoneIndex {
        self.bones
            .iter()
            .position(|b| b.name_hash == name_hash)
            .map(|i| i as BoneIndex)
            .unwrap_or(K_INVALID_BONE)
    }
    pub fn bone(&self, index: BoneIndex) -> Option<&Bone> {
        self.bones.get(index as usize)
    }
    pub fn bone_name(&self, index: BoneIndex) -> &str {
        self.names
            .get(index as usize)
            .map(|s| s.as_str())
            .unwrap_or("")
    }
    pub fn children_of(&self, bone: BoneIndex) -> Vec<BoneIndex> {
        let mut out = Vec::new();
        if let Some(b) = self.bone(bone) {
            let mut child = b.first_child;
            while child != K_INVALID_BONE {
                out.push(child);
                match self.bone(child) {
                    Some(c) => child = c.next_sibling,
                    None => break,
                }
            }
        }
        out
    }
}

// ---- Clip ----

pub const K_INVALID_CLIP: u16 = 0xFFFF;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TrackPath {
    Translation,
    Rotation,
    Scale,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Interpolation {
    Step,
    Linear,
    Cubic,
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum AnimEventKind {
    #[default]
    Notify = 0,
    NotifyStateBegin = 1,
    NotifyStateTick = 2,
    NotifyStateEnd = 3,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AnimEvent {
    pub time: f32,
    pub name_hash: u32,
    pub duration: f32,
    pub kind: AnimEventKind,
}
impl Default for AnimEvent {
    fn default() -> Self {
        Self {
            time: 0.0,
            name_hash: 0,
            duration: 0.0,
            kind: AnimEventKind::Notify,
        }
    }
}
impl AnimEvent {
    pub fn new(time: f32, name_hash: u32) -> Self {
        Self {
            time,
            name_hash,
            ..Default::default()
        }
    }
    pub fn state(time: f32, name_hash: u32, duration: f32) -> Self {
        Self {
            time,
            name_hash,
            duration,
            kind: AnimEventKind::Notify,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SyncMarker {
    pub time: f32,
    pub name_hash: u32,
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum SyncMethod {
    Normalized,
    #[default]
    Marker,
}

#[derive(Clone, Debug)]
pub struct Track {
    pub bone: BoneIndex,
    pub path: TrackPath,
    pub interpolation: Interpolation,
    pub times: Vec<f32>,
    pub values: Vec<crate::math::Vec4>,
}
impl Default for Track {
    fn default() -> Self {
        Self {
            bone: K_INVALID_BONE,
            path: TrackPath::Translation,
            interpolation: Interpolation::Linear,
            times: Vec::new(),
            values: Vec::new(),
        }
    }
}

#[derive(Clone, Debug)]
pub struct Clip {
    pub name: String,
    pub duration: f32,
    pub loop_: bool,
    pub root_bone: BoneIndex,
    pub tracks: Vec<Track>,
    pub events: Vec<AnimEvent>,
    pub sync_markers: Vec<SyncMarker>,
}
impl Default for Clip {
    fn default() -> Self {
        Self {
            name: String::new(),
            duration: 0.0,
            loop_: true,
            root_bone: K_INVALID_BONE,
            tracks: Vec::new(),
            events: Vec::new(),
            sync_markers: Vec::new(),
        }
    }
}
impl Clip {
    pub fn new(name: &str, duration: f32) -> Self {
        Self {
            name: name.to_string(),
            duration,
            ..Default::default()
        }
    }
}
