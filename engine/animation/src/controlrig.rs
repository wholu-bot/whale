//! ControlRig, ported (core) from `ControlRig.h/.cpp`: name-based rig
//! asset with finalize-time resolution/validation, per-op runtime state,
//! ground-query foot samples with one pelvis pre-pass, two-bone/foot/
//! look-at/aim/parent/transform ops evaluated in declaration order.

use crate::ik::{
    FootIkSettings, TwoBoneIkSettings, solve_foot_ik_settings, solve_two_bone_settings,
};
use crate::math::{Mat4, Quat, Transform, Vec3, decompose, quat_from_to};
use crate::pose::{Pose, compose_global};
use crate::skeleton::{K_INVALID_BONE, Skeleton, hash_name};

pub const K_INVALID_RIG_CHAIN: u16 = 0xFFFF;
pub const K_RIG_MAX_CHAIN_BONES: usize = 5;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum RigAxisFilter {
    None = 0,
    X = 1,
    Y = 2,
    Z = 4,
    #[default]
    All = 7,
}
impl RigAxisFilter {
    pub fn has(&self, axis: u8) -> bool {
        (*self as u8) & axis != 0
    }
}
impl std::ops::BitOr for RigAxisFilter {
    type Output = Self;
    fn bitor(self, o: Self) -> Self {
        match (self as u8) | (o as u8) {
            1 => Self::X,
            2 => Self::Y,
            4 => Self::Z,
            7 => Self::All,
            _ => Self::None,
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct RigChain {
    pub name: String,
    pub count: u8,
    pub bones: [u16; K_RIG_MAX_CHAIN_BONES],
    pub lengths: [f32; K_RIG_MAX_CHAIN_BONES],
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum RigOpType {
    #[default]
    TwoBone,
    Foot,
    LookAt,
    Parent,
    Aim,
    Transform,
}

#[derive(Clone, Debug)]
pub struct RigOp {
    pub ty: RigOpType,
    pub chain: u16,
    pub weight: f32,
    pub twist: f32,
    pub max_angle: f32,
    pub allow_stretch: bool,
    pub stretch_min: f32,
    pub stretch_max: f32,
    pub target: Vec3,
    pub pole: Vec3,
    pub axis: Vec3,
    pub foot_index: u8,
    pub foot_offset: Vec3,
    pub foot_up_axis: Vec3,
    pub normal_alpha: f32,
    pub pelvis_max_drop: f32,
    pub pelvis_name: u32,
    pub pelvis: u16,
    pub source_name: u32,
    pub target_name: u32,
    pub source: u16,
    pub destination: u16,
    pub translation_filter: RigAxisFilter,
    pub rotation_filter: RigAxisFilter,
    pub scale_filter: RigAxisFilter,
    pub copy_offset: Transform,
    pub distribution: [f32; K_RIG_MAX_CHAIN_BONES],
}
impl Default for RigOp {
    fn default() -> Self {
        Self {
            ty: RigOpType::TwoBone,
            chain: K_INVALID_RIG_CHAIN,
            weight: 1.0,
            twist: 0.0,
            max_angle: 0.0,
            allow_stretch: false,
            stretch_min: 0.75,
            stretch_max: 1.25,
            target: Vec3::zero(),
            pole: Vec3::zero(),
            axis: Vec3::unit_x(),
            foot_index: 0,
            foot_offset: Vec3::zero(),
            foot_up_axis: Vec3::unit_y(),
            normal_alpha: 1.0,
            pelvis_max_drop: 0.0,
            pelvis_name: 0,
            pelvis: K_INVALID_BONE,
            source_name: 0,
            target_name: 0,
            source: K_INVALID_BONE,
            destination: K_INVALID_BONE,
            translation_filter: RigAxisFilter::All,
            rotation_filter: RigAxisFilter::All,
            scale_filter: RigAxisFilter::All,
            copy_offset: Transform::default(),
            distribution: [1.0, 1.0, 1.0, 1.0, 1.0],
        }
    }
}

#[derive(Clone, Debug, Default)]
struct ChainDesc {
    name: String,
    bone_names: Vec<u32>,
}

#[derive(Clone, Debug, Default)]
pub struct RigAsset {
    chain_descs: Vec<ChainDesc>,
    chains: Vec<RigChain>,
    ops: Vec<RigOp>,
    skeleton_hash: u32,
    finalized: bool,
}
impl RigAsset {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn add_chain(&mut self, name: &str, bone_names: &[&str]) -> u16 {
        let index = self.chain_descs.len() as u16;
        self.chain_descs.push(ChainDesc {
            name: name.to_string(),
            bone_names: bone_names.iter().map(|n| hash_name(n)).collect(),
        });
        self.finalized = false;
        index
    }
    fn push_op(&mut self, op: RigOp) -> u16 {
        let index = self.ops.len() as u16;
        self.ops.push(op);
        self.finalized = false;
        index
    }
    pub fn add_two_bone(
        &mut self,
        chain: u16,
        target: Vec3,
        pole: Vec3,
        twist: f32,
        allow_stretch: bool,
        stretch_max: f32,
        weight: f32,
    ) -> u16 {
        self.push_op(RigOp {
            ty: RigOpType::TwoBone,
            chain,
            target,
            pole,
            twist,
            allow_stretch,
            stretch_max,
            weight,
            ..Default::default()
        })
    }
    pub fn add_foot(
        &mut self,
        chain: u16,
        foot_index: u8,
        foot_offset: Vec3,
        foot_up_axis: Vec3,
        normal_alpha: f32,
        pelvis_bone: &str,
        pelvis_max_drop: f32,
        weight: f32,
    ) -> u16 {
        self.push_op(RigOp {
            ty: RigOpType::Foot,
            chain,
            foot_index,
            foot_offset,
            foot_up_axis,
            normal_alpha,
            pelvis_name: if pelvis_bone.is_empty() {
                0
            } else {
                hash_name(pelvis_bone)
            },
            pelvis_max_drop,
            weight,
            ..Default::default()
        })
    }
    pub fn add_look_at(
        &mut self,
        chain: u16,
        target: Vec3,
        axis: Vec3,
        max_angle: f32,
        distribution: &[f32],
        weight: f32,
    ) -> u16 {
        let mut op = RigOp {
            ty: RigOpType::LookAt,
            chain,
            target,
            axis,
            max_angle,
            weight,
            ..Default::default()
        };
        for (i, w) in distribution.iter().take(K_RIG_MAX_CHAIN_BONES).enumerate() {
            op.distribution[i] = *w;
        }
        self.push_op(op)
    }
    pub fn add_parent(
        &mut self,
        source: &str,
        destination: &str,
        translation_filter: RigAxisFilter,
        rotation_filter: RigAxisFilter,
        scale_filter: RigAxisFilter,
        weight: f32,
    ) -> u16 {
        self.push_op(RigOp {
            ty: RigOpType::Parent,
            source_name: hash_name(source),
            target_name: hash_name(destination),
            translation_filter,
            rotation_filter,
            scale_filter,
            weight,
            ..Default::default()
        })
    }
    pub fn add_aim(
        &mut self,
        bone: &str,
        target: Vec3,
        axis: Vec3,
        max_angle: f32,
        twist: f32,
        weight: f32,
    ) -> u16 {
        self.push_op(RigOp {
            ty: RigOpType::Aim,
            target_name: hash_name(bone),
            target,
            axis,
            max_angle,
            twist,
            weight,
            ..Default::default()
        })
    }
    pub fn add_transform(
        &mut self,
        source: &str,
        destination: &str,
        offset: Transform,
        translation_filter: RigAxisFilter,
        rotation_filter: RigAxisFilter,
        scale_filter: RigAxisFilter,
        weight: f32,
    ) -> u16 {
        self.push_op(RigOp {
            ty: RigOpType::Transform,
            source_name: hash_name(source),
            target_name: hash_name(destination),
            copy_offset: offset,
            translation_filter,
            rotation_filter,
            scale_filter,
            weight,
            ..Default::default()
        })
    }
    pub fn finalize(&mut self, skeleton: &Skeleton) -> bool {
        self.finalized = false;
        if skeleton.is_empty() {
            return false;
        }
        let mut resolved_chains: Vec<RigChain> = Vec::with_capacity(self.chain_descs.len());
        for desc in &self.chain_descs {
            if desc.bone_names.len() < 2 || desc.bone_names.len() > K_RIG_MAX_CHAIN_BONES {
                return false;
            }
            let mut chain = RigChain {
                name: desc.name.clone(),
                count: desc.bone_names.len() as u8,
                ..Default::default()
            };
            for (i, &hash) in desc.bone_names.iter().enumerate() {
                let bone = skeleton.find_bone(hash);
                if bone == K_INVALID_BONE {
                    return false;
                }
                chain.bones[i] = bone;
                if i > 0 {
                    if skeleton.bones[bone as usize].parent != chain.bones[i - 1] {
                        return false;
                    }
                    let delta = skeleton.bind_global[bone as usize].transform_point(Vec3::zero())
                        - skeleton.bind_global[chain.bones[i - 1] as usize]
                            .transform_point(Vec3::zero());
                    let len = delta.length();
                    if !(len > 1e-4) {
                        return false;
                    }
                    chain.lengths[i - 1] = len;
                }
            }
            chain.lengths[(chain.count as usize) - 1] = 0.0;
            resolved_chains.push(chain);
        }
        let mut resolved_ops = self.ops.clone();
        let resolve = |hash: u32| -> u16 {
            if hash == 0 {
                K_INVALID_BONE
            } else {
                skeleton.find_bone(hash)
            }
        };
        for op in &mut resolved_ops {
            match op.ty {
                RigOpType::TwoBone | RigOpType::Foot => {
                    if (op.chain as usize) >= resolved_chains.len()
                        || resolved_chains[op.chain as usize].count != 3
                    {
                        return false;
                    }
                    if op.ty == RigOpType::Foot && op.pelvis_name != 0 {
                        op.pelvis = resolve(op.pelvis_name);
                        if op.pelvis == K_INVALID_BONE {
                            return false;
                        }
                    }
                }
                RigOpType::LookAt => {
                    if (op.chain as usize) >= resolved_chains.len()
                        || resolved_chains[op.chain as usize].count < 2
                    {
                        return false;
                    }
                }
                RigOpType::Parent | RigOpType::Transform => {
                    op.source = resolve(op.source_name);
                    op.destination = resolve(op.target_name);
                    if op.source == K_INVALID_BONE || op.destination == K_INVALID_BONE {
                        return false;
                    }
                }
                RigOpType::Aim => {
                    op.destination = resolve(op.target_name);
                    if op.destination == K_INVALID_BONE {
                        return false;
                    }
                }
            }
        }
        self.chains = resolved_chains;
        self.ops = resolved_ops;
        self.skeleton_hash = rig_skeleton_fingerprint(skeleton);
        self.finalized = true;
        true
    }
    pub fn finalized(&self) -> bool {
        self.finalized
    }
    pub fn compatible(&self, skeleton: &Skeleton) -> bool {
        self.finalized && self.skeleton_hash == rig_skeleton_fingerprint(skeleton)
    }
    pub fn skeleton_fingerprint(&self) -> u32 {
        self.skeleton_hash
    }
    pub fn chains(&self) -> &[RigChain] {
        &self.chains
    }
    pub fn ops(&self) -> &[RigOp] {
        &self.ops
    }
    pub fn find_chain(&self, name: &str) -> Option<&RigChain> {
        if !self.finalized {
            return None;
        }
        self.chains.iter().find(|c| c.name == name)
    }
    pub fn chain_index(&self, name: &str) -> u16 {
        self.chain_descs
            .iter()
            .position(|c| c.name == name)
            .map(|i| i as u16)
            .unwrap_or(K_INVALID_RIG_CHAIN)
    }
}

pub fn rig_skeleton_fingerprint(skeleton: &Skeleton) -> u32 {
    let mut hash: u32 = 2166136261;
    let mut mix = |v: u32| {
        hash ^= v;
        hash = hash.wrapping_mul(16777619);
    };
    mix(skeleton.bone_count() as u32);
    for bone in &skeleton.bones {
        mix(bone.name_hash);
        mix(if bone.parent == K_INVALID_BONE {
            0xFFFF_FFFF
        } else {
            bone.parent as u32
        });
        mix(bone.bind_local.position.x.to_bits());
        mix(bone.bind_local.position.y.to_bits());
        mix(bone.bind_local.position.z.to_bits());
        mix(bone.bind_local.rotation.x.to_bits());
        mix(bone.bind_local.rotation.y.to_bits());
        mix(bone.bind_local.rotation.z.to_bits());
        mix(bone.bind_local.rotation.w.to_bits());
        mix(bone.bind_local.scale.x.to_bits());
        mix(bone.bind_local.scale.y.to_bits());
        mix(bone.bind_local.scale.z.to_bits());
    }
    hash
}

pub fn rig_local_transform(pose: &Pose, bone: u16) -> Transform {
    pose.local.get(bone as usize).copied().unwrap_or_default()
}
pub fn rig_global_matrix(pose: &Pose, skeleton: &Skeleton, bone: u16) -> Mat4 {
    if (bone as usize) >= skeleton.bone_count() || (bone as usize) >= pose.local.len() {
        return Mat4::identity();
    }
    let mut chain: Vec<u16> = Vec::new();
    let mut current = bone;
    while current != K_INVALID_BONE && chain.len() < 128 {
        chain.push(current);
        current = skeleton.bones[current as usize].parent;
    }
    let mut result = Mat4::identity();
    for &b in chain.iter().rev() {
        result = result * pose.local[b as usize].matrix();
    }
    result
}
pub fn rig_global_position(pose: &Pose, skeleton: &Skeleton, bone: u16) -> Vec3 {
    let m = rig_global_matrix(pose, skeleton, bone);
    Vec3::new(m.m[12], m.m[13], m.m[14])
}

fn clamp_swing(swing0: Quat, max_angle: f32) -> Quat {
    let mut swing = swing0.normalized();
    if swing.w < 0.0 {
        swing = Quat::new(-swing.x, -swing.y, -swing.z, -swing.w);
    }
    if !(max_angle > 0.0) {
        return swing;
    }
    let angle = 2.0 * swing.w.clamp(-1.0, 1.0).acos();
    if angle <= max_angle {
        return swing;
    }
    let axis = Vec3::new(swing.x, swing.y, swing.z);
    let len = axis.length();
    if len < 1e-5 {
        return Quat::identity();
    }
    Quat::from_axis_angle(axis / len, max_angle)
}
fn safe_normalize(v: Vec3, fallback: Vec3) -> Vec3 {
    let len = v.length();
    if len > 1e-5 { v / len } else { fallback }
}
fn filter_vector(current: Vec3, target: Vec3, filter: RigAxisFilter) -> Vec3 {
    Vec3::new(
        if filter.has(1) { target.x } else { current.x },
        if filter.has(2) { target.y } else { current.y },
        if filter.has(4) { target.z } else { current.z },
    )
}
fn filter_rotation(current: Quat, target: Quat, filter: RigAxisFilter) -> Quat {
    if filter == RigAxisFilter::All {
        return target;
    }
    if filter == RigAxisFilter::None {
        return current;
    }
    let mut t = target;
    if current.dot(t) < 0.0 {
        t = Quat::new(-t.x, -t.y, -t.z, -t.w);
    }
    let result = Quat::new(
        if filter.has(1) { t.x } else { current.x },
        if filter.has(2) { t.y } else { current.y },
        if filter.has(4) { t.z } else { current.z },
        t.w,
    );
    if result.length_squared() < 1e-8 {
        current
    } else {
        result.normalized()
    }
}
fn blend_transform(a: Transform, b: Transform, alpha: f32) -> Transform {
    Transform {
        position: a.position + (b.position - a.position) * alpha,
        rotation: Quat::slerp(a.rotation, b.rotation, alpha),
        scale: a.scale + (b.scale - a.scale) * alpha,
    }
}
fn set_local_from_global(pose: &mut Pose, skeleton: &Skeleton, bone: u16, desired_global: Mat4) {
    let parent = skeleton.bones[bone as usize].parent;
    let local = if parent != K_INVALID_BONE {
        rig_global_matrix(pose, skeleton, parent).inverse() * desired_global
    } else {
        desired_global
    };
    pose.local[bone as usize] = decompose(local);
}

pub type RigGroundQueryFn = Box<dyn Fn(&Pose, &Skeleton, u16, Vec3, u8) -> Option<(Vec3, Vec3)>>;

#[derive(Clone, Copy)]
struct OpState {
    enabled: bool,
    weight: f32,
    has_target: bool,
    target: Vec3,
    has_offset: bool,
    offset: Transform,
}
impl Default for OpState {
    fn default() -> Self {
        Self {
            enabled: true,
            weight: 1.0,
            has_target: false,
            target: Vec3::zero(),
            has_offset: false,
            offset: Transform::default(),
        }
    }
}
#[derive(Clone, Copy, Default)]
struct FootSample {
    hit: bool,
    point: Vec3,
    normal: Vec3,
}

#[derive(Default)]
pub struct ControlRig {
    asset: Option<RigAsset>,
    skeleton: Option<Skeleton>,
    ground_query: Option<RigGroundQueryFn>,
    states: Vec<OpState>,
    foot_samples: Vec<FootSample>,
    feet_prepared: bool,
    pelvis_adjusted: bool,
}
impl ControlRig {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn bind(&mut self, asset: RigAsset, skeleton: Skeleton) -> bool {
        if !asset.compatible(&skeleton) {
            self.unbind();
            return false;
        }
        self.states = vec![OpState::default(); asset.ops.len()];
        self.foot_samples = vec![
            FootSample {
                normal: Vec3::unit_y(),
                ..Default::default()
            };
            asset.ops.len()
        ];
        for (index, op) in asset.ops.iter().enumerate() {
            self.states[index].enabled = true;
            self.states[index].weight = op.weight;
            if op.ty == RigOpType::Parent
                && op.source != K_INVALID_BONE
                && op.destination != K_INVALID_BONE
            {
                let offset = skeleton.bind_global[op.source as usize].inverse()
                    * skeleton.bind_global[op.destination as usize];
                self.states[index].offset = decompose(offset);
                self.states[index].has_offset = true;
            }
        }
        self.asset = Some(asset);
        self.skeleton = Some(skeleton);
        self.reset();
        true
    }
    pub fn unbind(&mut self) {
        self.asset = None;
        self.skeleton = None;
        self.states.clear();
        self.foot_samples.clear();
        self.ground_query = None;
    }
    pub fn bound(&self) -> bool {
        self.asset.is_some() && self.skeleton.is_some()
    }
    pub fn asset(&self) -> Option<&RigAsset> {
        self.asset.as_ref()
    }
    pub fn skeleton(&self) -> Option<&Skeleton> {
        self.skeleton.as_ref()
    }
    pub fn set_ground_query(&mut self, query: Option<RigGroundQueryFn>) {
        self.ground_query = query;
    }
    pub fn set_target(&mut self, op: u16, target: Vec3) {
        if let Some(s) = self.states.get_mut(op as usize) {
            s.has_target = true;
            s.target = target;
        }
    }
    pub fn clear_target(&mut self, op: u16) {
        if let Some(s) = self.states.get_mut(op as usize) {
            s.has_target = false;
        }
    }
    pub fn set_weight(&mut self, op: u16, weight: f32) {
        if let Some(s) = self.states.get_mut(op as usize) {
            s.weight = if weight.is_finite() {
                weight.max(0.0)
            } else {
                0.0
            };
        }
    }
    pub fn set_enabled(&mut self, op: u16, enabled: bool) {
        if let Some(s) = self.states.get_mut(op as usize) {
            s.enabled = enabled;
        }
    }
    pub fn enabled(&self, op: u16) -> bool {
        self.states
            .get(op as usize)
            .map(|s| s.enabled)
            .unwrap_or(false)
    }
    pub fn weight(&self, op: u16) -> f32 {
        self.states
            .get(op as usize)
            .map(|s| s.weight)
            .unwrap_or(0.0)
    }
    pub fn has_target(&self, op: u16) -> bool {
        self.states
            .get(op as usize)
            .map(|s| s.has_target)
            .unwrap_or(false)
    }
    pub fn reset(&mut self) {
        let Some(asset) = &self.asset else { return };
        for (i, s) in self.states.iter_mut().enumerate() {
            s.enabled = true;
            s.weight = asset.ops[i].weight;
            s.has_target = false;
            s.target = Vec3::zero();
            // Parent offsets captured at bind persist across reset (C++ keeps has_offset).
        }
        self.feet_prepared = false;
        self.pelvis_adjusted = false;
    }

    fn prepare_feet(&mut self, pose: &mut Pose) -> bool {
        if self.feet_prepared {
            return true;
        }
        self.feet_prepared = true;
        let (Some(asset), Some(skeleton)) = (&self.asset, &self.skeleton) else {
            return false;
        };
        let skeleton = skeleton.clone();
        let mut any_hit = false;
        for index in 0..asset.ops.len() {
            let op = &asset.ops[index];
            if op.ty != RigOpType::Foot
                || !self.states[index].enabled
                || self.states[index].weight <= 0.0
            {
                continue;
            }
            let mut sample = FootSample {
                normal: Vec3::unit_y(),
                ..Default::default()
            };
            if self.states[index].has_target {
                sample.hit = true;
                sample.point = self.states[index].target;
                sample.normal = Vec3::unit_y();
            } else if let Some(query) = &self.ground_query {
                if (op.chain as usize) < asset.chains.len() {
                    let chain = &asset.chains[op.chain as usize];
                    let foot_position = rig_global_position(pose, &skeleton, chain.bones[2]);
                    if let Some((point, normal)) = query(
                        pose,
                        &skeleton,
                        chain.bones[2],
                        foot_position,
                        op.foot_index,
                    ) {
                        sample.hit = true;
                        sample.point = point;
                        sample.normal = safe_normalize(normal, Vec3::unit_y());
                    }
                }
            }
            any_hit = any_hit || sample.hit;
            self.foot_samples[index] = sample;
        }
        if !self.pelvis_adjusted {
            let mut maximum_drop = 0.0f32;
            let mut pelvis = K_INVALID_BONE;
            for index in 0..asset.ops.len() {
                let op = &asset.ops[index];
                if op.ty != RigOpType::Foot
                    || op.pelvis == K_INVALID_BONE
                    || op.pelvis_max_drop <= 0.0
                    || !self.states[index].enabled
                    || self.states[index].weight <= 0.0
                    || !self.foot_samples[index].hit
                    || (op.chain as usize) >= asset.chains.len()
                {
                    continue;
                }
                let chain = &asset.chains[op.chain as usize];
                let hip = rig_global_position(pose, &skeleton, chain.bones[0]);
                let target = self.foot_samples[index].point + op.foot_offset;
                let required =
                    (target - hip).length() - (chain.lengths[0] + chain.lengths[1]) + 1e-3;
                let bounded = required.clamp(0.0, op.pelvis_max_drop);
                if bounded > maximum_drop {
                    maximum_drop = bounded;
                    pelvis = op.pelvis;
                }
            }
            if maximum_drop > 1e-5 && pelvis != K_INVALID_BONE {
                let parent = skeleton.bones[pelvis as usize].parent;
                let mut local_offset = Vec3::new(0.0, -maximum_drop, 0.0);
                if parent != K_INVALID_BONE {
                    let parent_global = rig_global_matrix(pose, &skeleton, parent);
                    let parent_rotation =
                        crate::math::quat_from_rotation(rotation_only(&parent_global));
                    local_offset = parent_rotation.inverse().rotate(local_offset);
                }
                pose.local[pelvis as usize].position += local_offset;
            }
            self.pelvis_adjusted = true;
        }
        any_hit
    }

    fn apply_two_bone(
        &mut self,
        pose: &mut Pose,
        op: &RigOp,
        weight: f32,
        override_target: Option<Vec3>,
    ) -> bool {
        let Some(skeleton) = self.skeleton.clone() else {
            return false;
        };
        let Some(asset) = &self.asset else {
            return false;
        };
        if (op.chain as usize) >= asset.chains.len() {
            return false;
        }
        let chain = &asset.chains[op.chain as usize];
        if chain.count != 3 {
            return false;
        }
        solve_two_bone_settings(
            pose,
            &skeleton,
            chain.bones[0],
            chain.bones[1],
            chain.bones[2],
            &TwoBoneIkSettings {
                target: override_target.unwrap_or(op.target),
                pole: op.pole,
                twist: op.twist * weight,
                alpha: weight,
                allow_stretch: op.allow_stretch,
                stretch_min: op.stretch_min,
                stretch_max: op.stretch_max,
            },
        )
    }
    fn apply_foot(&mut self, pose: &mut Pose, op: &RigOp, sample: FootSample, weight: f32) -> bool {
        let Some(skeleton) = self.skeleton.clone() else {
            return false;
        };
        let Some(asset) = &self.asset else {
            return false;
        };
        if (op.chain as usize) >= asset.chains.len() {
            return false;
        }
        let chain = &asset.chains[op.chain as usize];
        if chain.count != 3 || !sample.hit {
            return false;
        }
        solve_foot_ik_settings(
            pose,
            &skeleton,
            chain.bones[0],
            chain.bones[1],
            chain.bones[2],
            &FootIkSettings {
                target: sample.point + op.foot_offset,
                ground_normal: sample.normal,
                foot_up_axis: op.foot_up_axis,
                normal_alpha: op.normal_alpha,
                alpha: weight,
            },
        )
    }
    fn apply_look_at(&mut self, pose: &mut Pose, op: &RigOp, weight: f32) -> bool {
        let Some(skeleton) = self.skeleton.clone() else {
            return false;
        };
        let Some(asset) = &self.asset else {
            return false;
        };
        if (op.chain as usize) >= asset.chains.len() {
            return false;
        }
        let chain = asset.chains[op.chain as usize].clone();
        if chain.count < 2 {
            return false;
        }
        let mut globals = vec![Mat4::identity(); skeleton.bone_count()];
        compose_global(pose, &skeleton, &mut globals);
        let tip = chain.bones[(chain.count - 1) as usize];
        let tip_position = Vec3::new(
            globals[tip as usize].m[12],
            globals[tip as usize].m[13],
            globals[tip as usize].m[14],
        );
        let local_axis = safe_normalize(op.axis, Vec3::unit_x());
        let current_direction = quat_from_rotation(&globals[tip as usize]).rotate(local_axis);
        let target_direction = safe_normalize(op.target - tip_position, current_direction);
        let swing = Quat::slerp(
            Quat::identity(),
            clamp_swing(
                quat_from_to(current_direction, target_direction),
                op.max_angle,
            ),
            weight,
        );
        let total_weight: f32 = op.distribution[..chain.count as usize]
            .iter()
            .map(|w| w.max(0.0))
            .sum();
        let equal = !(total_weight > 1e-5);
        for i in 0..chain.count as usize {
            let share = if equal {
                1.0 / chain.count as f32
            } else {
                op.distribution[i].max(0.0) / total_weight
            };
            if share <= 1e-6 {
                continue;
            }
            let bone = chain.bones[i];
            let parent = skeleton.bones[bone as usize].parent;
            let parent_rotation = if parent == K_INVALID_BONE {
                Quat::identity()
            } else {
                quat_from_rotation(&rig_global_matrix(pose, &skeleton, parent))
            };
            let old_global = quat_from_rotation(&rig_global_matrix(pose, &skeleton, bone));
            let bone_swing = Quat::slerp(Quat::identity(), swing, share);
            let new_global = (bone_swing * old_global).normalized();
            pose.local[bone as usize].rotation =
                (parent_rotation.inverse() * new_global).normalized();
        }
        true
    }
    fn apply_aim(&mut self, pose: &mut Pose, op: &RigOp, weight: f32) -> bool {
        let Some(skeleton) = self.skeleton.clone() else {
            return false;
        };
        if op.destination == K_INVALID_BONE || (op.destination as usize) >= skeleton.bone_count() {
            return false;
        }
        let global = rig_global_matrix(pose, &skeleton, op.destination);
        let position = Vec3::new(global.m[12], global.m[13], global.m[14]);
        let local_axis = safe_normalize(op.axis, Vec3::unit_x());
        let old_global = quat_from_rotation(&global);
        let current_direction = old_global.rotate(local_axis);
        let target_direction = safe_normalize(op.target - position, current_direction);
        let mut swing = Quat::slerp(
            Quat::identity(),
            clamp_swing(
                quat_from_to(current_direction, target_direction),
                op.max_angle,
            ),
            weight,
        );
        if op.twist.abs() > 1e-6 {
            swing =
                (Quat::from_axis_angle(target_direction, op.twist * weight) * swing).normalized();
        }
        let parent = skeleton.bones[op.destination as usize].parent;
        let parent_rotation = if parent == K_INVALID_BONE {
            Quat::identity()
        } else {
            quat_from_rotation(&rig_global_matrix(pose, &skeleton, parent))
        };
        let new_global = (swing * old_global).normalized();
        pose.local[op.destination as usize].rotation =
            (parent_rotation.inverse() * new_global).normalized();
        true
    }
    fn apply_constraint(
        &mut self,
        pose: &mut Pose,
        op: &RigOp,
        state: OpState,
        weight: f32,
        parent_mode: bool,
    ) -> bool {
        let Some(skeleton) = self.skeleton.clone() else {
            return false;
        };
        if op.source == K_INVALID_BONE || op.destination == K_INVALID_BONE {
            return false;
        }
        if parent_mode && !state.has_offset {
            return false;
        }
        let source_global = rig_global_matrix(pose, &skeleton, op.source);
        let destination_global = rig_global_matrix(pose, &skeleton, op.destination);
        let offset = if parent_mode {
            state.offset.matrix()
        } else {
            op.copy_offset.matrix()
        };
        let desired = decompose(source_global * offset);
        let current = decompose(destination_global);
        let filtered = Transform {
            position: filter_vector(current.position, desired.position, op.translation_filter),
            rotation: filter_rotation(current.rotation, desired.rotation, op.rotation_filter),
            scale: filter_vector(current.scale, desired.scale, op.scale_filter),
        };
        let result = blend_transform(current, filtered, weight);
        set_local_from_global(pose, &skeleton, op.destination, result.matrix());
        true
    }

    pub fn apply(&mut self, pose: &mut Pose, _dt: f32) -> bool {
        let Some(asset) = self.asset.clone() else {
            return false;
        };
        let Some(skeleton) = self.skeleton.clone() else {
            return false;
        };
        if !asset.finalized() || pose.local.len() < skeleton.bone_count() {
            return false;
        }
        self.feet_prepared = false;
        self.pelvis_adjusted = false;
        let mut applied = false;
        for index in 0..asset.ops.len() {
            let op = asset.ops[index].clone();
            let state = self.states[index];
            let weight = state.weight.clamp(0.0, 1.0);
            if !state.enabled || !(weight > 0.0) {
                continue;
            }
            let override_target = if state.has_target {
                Some(state.target)
            } else {
                None
            };
            let ran = match op.ty {
                RigOpType::TwoBone => self.apply_two_bone(pose, &op, weight, override_target),
                RigOpType::Foot => {
                    self.prepare_feet(pose);
                    self.apply_foot(pose, &op, self.foot_samples[index], weight)
                }
                RigOpType::LookAt => self.apply_look_at(pose, &op, weight),
                RigOpType::Parent => self.apply_constraint(pose, &op, state, weight, true),
                RigOpType::Aim => self.apply_aim(pose, &op, weight),
                RigOpType::Transform => self.apply_constraint(pose, &op, state, weight, false),
            };
            applied = applied || ran;
        }
        applied
    }
}

fn rotation_only(m: &Mat4) -> Mat4 {
    let mut r = Mat4::identity();
    for col in 0..3 {
        for row in 0..3 {
            r.m[col * 4 + row] = m.m[col * 4 + row];
        }
    }
    r
}
fn quat_from_rotation(m: &Mat4) -> Quat {
    crate::math::quat_from_rotation(rotation_only(m))
}
