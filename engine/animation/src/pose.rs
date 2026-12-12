//! Pose + blending, ported from `Pose.h/.cpp`. Rust port returns owned
//! poses (no aliasing), with the same math: TRS lerp + shortest-arc slerp,
//! additive delta relative to base/bind, masked variants and the opt-in
//! stale-mask guard counters.

use crate::math::{Mat4, Quat, Transform, clamp, lerp};
use crate::skeleton::{K_INVALID_BONE, K_MAX_BONES, Skeleton};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Pose {
    pub local: Vec<Transform>,
    pub active: u16,
}
impl Pose {
    pub fn new(count: usize) -> Self {
        Self {
            local: vec![Transform::default(); count],
            active: count as u16,
        }
    }
    pub fn resize(&mut self, count: usize) {
        self.local = vec![Transform::default(); count];
        self.active = count as u16;
    }
    pub fn reset_to_bind(&mut self, skeleton: &Skeleton) {
        self.resize(skeleton.bone_count());
        for (i, t) in self.local.iter_mut().enumerate() {
            *t = skeleton.bones[i].bind_local;
        }
        self.active = skeleton.active_bones();
    }
    pub fn from_bind(skeleton: &Skeleton) -> Self {
        let mut p = Self::default();
        p.reset_to_bind(skeleton);
        p
    }
    pub fn is_finite(&self) -> bool {
        self.local.iter().all(|t| t.is_finite())
    }
    pub fn len(&self) -> usize {
        self.local.len()
    }
    pub fn is_empty(&self) -> bool {
        self.local.is_empty()
    }
}

fn blend_transform(a: Transform, b: Transform, alpha: f32) -> Transform {
    Transform {
        position: a.position + (b.position - a.position) * alpha,
        rotation: Quat::slerp(a.rotation, b.rotation, alpha),
        scale: a.scale + (b.scale - a.scale) * alpha,
    }
}

fn out_pose(count: usize) -> Pose {
    let mut p = Pose::default();
    p.resize(count);
    p
}

pub fn blend_pose(a: &Pose, b: &Pose, alpha: f32) -> Pose {
    let count = a.local.len().min(b.local.len());
    let clamped = clamp(alpha, 0.0, 1.0);
    let mut out = out_pose(count);
    for i in 0..count {
        out.local[i] = blend_transform(a.local[i], b.local[i], clamped);
    }
    out
}

pub fn blend_pose_masked(a: &Pose, b: &Pose, alpha: f32, mask: &[f32]) -> Pose {
    let count = a.local.len().min(b.local.len());
    let clamped = clamp(alpha, 0.0, 1.0);
    let mut out = out_pose(count);
    for i in 0..count {
        let m = mask.get(i).copied().unwrap_or(1.0);
        out.local[i] = blend_transform(a.local[i], b.local[i], clamped * m);
    }
    out
}

fn safe_scale_ratio(src: f32, base: f32) -> f32 {
    if base.abs() > 1e-8 { src / base } else { src }
}

fn additive_from(src_t: Transform, base_t: Transform) -> Transform {
    Transform {
        position: src_t.position - base_t.position,
        rotation: (src_t.rotation * base_t.rotation.conjugate()).normalized(),
        scale: crate::math::Vec3::new(
            safe_scale_ratio(src_t.scale.x, base_t.scale.x),
            safe_scale_ratio(src_t.scale.y, base_t.scale.y),
            safe_scale_ratio(src_t.scale.z, base_t.scale.z),
        ),
    }
}

pub fn make_additive(src: &Pose, base: &Pose) -> Pose {
    let count = src.local.len().min(base.local.len());
    let mut out = out_pose(count);
    for i in 0..count {
        out.local[i] = additive_from(src.local[i], base.local[i]);
    }
    out
}
pub fn make_additive_bind(src: &Pose, skeleton: &Skeleton) -> Pose {
    let count = src.local.len().min(skeleton.bone_count());
    let mut out = out_pose(count);
    for i in 0..count {
        out.local[i] = additive_from(src.local[i], skeleton.bones[i].bind_local);
    }
    out
}

fn apply_one(base_t: Transform, delta_t: Transform, alpha: f32) -> Transform {
    Transform {
        position: base_t.position + delta_t.position * alpha,
        rotation: (Quat::slerp(Quat::identity(), delta_t.rotation, alpha) * base_t.rotation)
            .normalized(),
        scale: crate::math::Vec3::new(
            base_t.scale.x * lerp(1.0, delta_t.scale.x, alpha),
            base_t.scale.y * lerp(1.0, delta_t.scale.y, alpha),
            base_t.scale.z * lerp(1.0, delta_t.scale.z, alpha),
        ),
    }
}

pub fn apply_additive(base: &Pose, delta: &Pose, alpha: f32) -> Pose {
    let count = base.local.len();
    if alpha <= 0.0 || delta.local.len() < count {
        return base.clone();
    }
    let mut out = base.clone();
    for i in 0..count {
        out.local[i] = apply_one(base.local[i], delta.local[i], alpha);
    }
    out.active = base.active;
    out
}

pub fn apply_additive_masked(base: &Pose, delta: &Pose, alpha: f32, mask: &[f32]) -> Pose {
    let count = base.local.len();
    let mut out = out_pose(count);
    for i in 0..count {
        let m = mask.get(i).copied().unwrap_or(1.0);
        out.local[i] = apply_one(base.local[i], delta.local[i], alpha * m);
    }
    out.active = base.active;
    out
}

pub fn fill_bone_mask(mask: &mut [f32], weight: f32) {
    mask.fill(weight);
}

pub fn set_subtree_mask(
    skeleton: &Skeleton,
    root: u16,
    weight: f32,
    mask: &mut [f32],
    include_root: bool,
) {
    if root as usize >= skeleton.bone_count() {
        return;
    }
    let mut stack: Vec<u16> = vec![root];
    let mut visited = 0usize;
    while let Some(bone) = stack.pop() {
        visited += 1;
        if visited > K_MAX_BONES as usize {
            break;
        }
        if (include_root || bone != root) && (bone as usize) < mask.len() {
            mask[bone as usize] = weight;
        }
        for child in skeleton.children_of(bone) {
            stack.push(child);
        }
    }
}

/// Mask with authored bone count (for the stale guard).
#[derive(Clone, Copy, Debug, Default)]
pub struct BoneMask<'a> {
    pub weights: &'a [f32],
    pub bones: u32,
}
impl<'a> BoneMask<'a> {
    pub fn stale_for(&self, skeleton_bones: u32) -> bool {
        self.bones != skeleton_bones
    }
}

static MASK_GUARD: AtomicBool = AtomicBool::new(false);
static MASK_STALE: AtomicU64 = AtomicU64::new(0);
static MASK_ZEROED: AtomicU64 = AtomicU64::new(0);
pub fn set_bone_mask_guard(enabled: bool) {
    MASK_GUARD.store(enabled, Ordering::Relaxed);
}
pub fn bone_mask_guard_enabled() -> bool {
    MASK_GUARD.load(Ordering::Relaxed)
}
pub fn bone_mask_stale_updates() -> u64 {
    MASK_STALE.load(Ordering::Relaxed)
}
pub fn bone_mask_zeroed_weights() -> u64 {
    MASK_ZEROED.load(Ordering::Relaxed)
}
pub fn reset_bone_mask_stats() {
    MASK_STALE.store(0, Ordering::Relaxed);
    MASK_ZEROED.store(0, Ordering::Relaxed);
}
fn note_stale(mask: &BoneMask, bones: u32) -> bool {
    if !bone_mask_guard_enabled() || !mask.stale_for(bones) {
        return false;
    }
    MASK_STALE.fetch_add(1, Ordering::Relaxed);
    MASK_ZEROED.fetch_add(u64::from(bones), Ordering::Relaxed);
    true
}

pub fn blend_pose_bone_mask(a: &Pose, b: &Pose, alpha: f32, mask: &BoneMask) -> Pose {
    let count = a.local.len().min(b.local.len());
    let stale = note_stale(mask, count as u32);
    let clamped = clamp(alpha, 0.0, 1.0);
    let mut out = out_pose(count);
    for i in 0..count {
        let m = if stale {
            0.0
        } else {
            mask.weights.get(i).copied().unwrap_or(1.0)
        };
        out.local[i] = blend_transform(a.local[i], b.local[i], clamped * m);
    }
    out
}
pub fn apply_additive_bone_mask(base: &Pose, delta: &Pose, alpha: f32, mask: &BoneMask) -> Pose {
    let count = base.local.len();
    if note_stale(mask, count as u32) {
        return base.clone();
    }
    apply_additive_masked(base, delta, alpha, mask.weights)
}

/// Compose globals into `out` (count clamped by active/output/pose like C++).
pub fn compose_global(pose: &Pose, skeleton: &Skeleton, out: &mut [Mat4]) {
    let count = (skeleton.active_bones() as usize)
        .min(out.len())
        .min(pose.local.len());
    for i in 0..count {
        let local = pose.local[i].matrix();
        let parent = skeleton.bones[i].parent;
        out[i] = if parent == K_INVALID_BONE {
            local
        } else {
            out[parent as usize] * local
        };
    }
}

/// Compose skinning palette: global * inverse_bind, identity-filled first.
pub fn compose_palette(pose: &Pose, skeleton: &Skeleton, root_pinned: bool, out: &mut [Mat4]) {
    out.fill(Mat4::identity());
    let count = (skeleton.active_bones() as usize)
        .min(out.len())
        .min(pose.local.len());
    let mut globals = vec![Mat4::identity(); count.max(1)];
    for i in 0..count {
        let bone = &skeleton.bones[i];
        let local_t = if root_pinned && i as u16 == skeleton.root() {
            bone.bind_local
        } else {
            pose.local[i]
        };
        let lm = local_t.matrix();
        globals[i] = if bone.parent == K_INVALID_BONE {
            lm
        } else {
            globals[bone.parent as usize] * lm
        };
        out[i] = globals[i] * bone.inverse_bind;
    }
}

/// Global transforms (positions/rotations) composed root-first.
pub fn compose_global_transforms(pose: &Pose, skeleton: &Skeleton) -> Vec<Transform> {
    let count = pose.local.len().min(skeleton.bone_count());
    let mut out = vec![Transform::default(); count];
    for i in 0..count {
        let parent = skeleton.bones[i].parent;
        out[i] = if parent == K_INVALID_BONE || parent as usize >= i {
            pose.local[i]
        } else {
            out[parent as usize].compose(pose.local[i])
        };
    }
    out
}
