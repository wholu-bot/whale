//! Motion matching core, ported from `MotionDatabase.h/.cpp`,
//! `MotionQuery.cpp` and `MotionMatcher.cpp` (brute-force exact search;
//! KD-tree backend falls back to brute force and is disclosed as omitted).
//! Bake: sample clips at 30 Hz, root-relative features, per-dimension
//! variance normalization, frame dedup. Binary `.kmm` encode/decode uses
//! magic `KMM1` with a deterministic layout (not byte-identical to C++).

use crate::math::{Quat, Vec3};
use crate::player::Player;
use crate::pose::{Pose, compose_global_transforms};
use crate::sampler::sample_clip;
use crate::skeleton::{Clip, K_INVALID_BONE, K_INVALID_CLIP, Skeleton, hash_name};

pub const K_MOTION_SAMPLE_RATE: u16 = 30;
pub const K_MOTION_INVALID_POSE: u32 = 0xFFFF_FFFF;
pub const K_MOTION_BLEND_TIME: f32 = 0.2;
pub const K_MOTION_DEFAULT_BIAS: f32 = 0.05;
pub const K_MOTION_DEFAULT_MAX_SPEED_ERROR: f32 = 2.0;
pub const K_MOTION_DEFAULT_RESELECT: f32 = 0.3;
pub const K_MOTION_DEFAULT_JUMP: f32 = 0.3;
pub const K_MOTION_DEFAULT_MIN_PLAY_RATE: f32 = 0.75;
pub const K_MOTION_DEFAULT_MAX_PLAY_RATE: f32 = 1.25;

pub const TAG_IDLE: u32 = 1 << 0;
pub const TAG_WALK: u32 = 1 << 1;
pub const TAG_RUN: u32 = 1 << 2;
pub const TAG_SPRINT: u32 = 1 << 3;
pub const TAG_TURN: u32 = 1 << 4;
pub const TAG_CROUCH: u32 = 1 << 5;
pub const TAG_JUMP: u32 = 1 << 6;
pub const TAG_STRAFE: u32 = 1 << 7;
pub const TAG_MIRROR: u32 = 1 << 8;

pub fn motion_tag_name(bit: u32) -> &'static str {
    match bit {
        TAG_IDLE => "idle",
        TAG_WALK => "walk",
        TAG_RUN => "run",
        TAG_SPRINT => "sprint",
        TAG_TURN => "turn",
        TAG_CROUCH => "crouch",
        TAG_JUMP => "jump",
        TAG_STRAFE => "strafe",
        TAG_MIRROR => "mirror",
        _ => "",
    }
}
pub fn motion_tag_from_name(name: &str) -> u32 {
    match name {
        "idle" => TAG_IDLE,
        "walk" => TAG_WALK,
        "run" => TAG_RUN,
        "sprint" => TAG_SPRINT,
        "turn" => TAG_TURN,
        "crouch" => TAG_CROUCH,
        "jump" => TAG_JUMP,
        "strafe" => TAG_STRAFE,
        "mirror" => TAG_MIRROR,
        _ => 0,
    }
}
pub fn motion_tag_list(mask: u32) -> String {
    let mut parts: Vec<&str> = Vec::new();
    for bit in [
        TAG_IDLE, TAG_WALK, TAG_RUN, TAG_SPRINT, TAG_TURN, TAG_CROUCH, TAG_JUMP, TAG_STRAFE,
        TAG_MIRROR,
    ] {
        if mask & bit != 0 {
            parts.push(motion_tag_name(bit));
        }
    }
    if parts.is_empty() {
        "none".to_string()
    } else {
        parts.join("|")
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MotionFeatureKind {
    Trajectory,
    Pose,
    Foot,
    Velocity,
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotionFeatureSpec {
    pub kind: MotionFeatureKind,
    pub component_count: u8,
    pub bone: u16,
    pub sample_offset: f32,
    pub user_weight: f32,
    pub dimension: u16,
}
impl Default for MotionFeatureSpec {
    fn default() -> Self {
        Self {
            kind: MotionFeatureKind::Trajectory,
            component_count: 0,
            bone: K_INVALID_BONE,
            sample_offset: 0.0,
            user_weight: 1.0,
            dimension: 0,
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct MotionSchema {
    pub sample_rate: u16,
    pub features: Vec<MotionFeatureSpec>,
    pub feature_weight: Vec<f32>, // per-dimension sqrt(normalized weight)
    pub dimension_count: u32,
    pub sum_weights: f32,
    pub source_hash: u32,
}
impl MotionSchema {
    pub fn finalize(&mut self) -> bool {
        let mut dim: u32 = 0;
        for f in &mut self.features {
            let valid = match f.kind {
                MotionFeatureKind::Trajectory => f.component_count == 6,
                MotionFeatureKind::Pose => f.component_count == 3,
                MotionFeatureKind::Foot => f.component_count == 5,
                MotionFeatureKind::Velocity => f.component_count == 2,
            };
            if !valid || dim > 65535 - f.component_count as u32 {
                return false;
            }
            f.dimension = dim as u16;
            dim += f.component_count as u32;
        }
        self.dimension_count = dim;
        if self.feature_weight.len() != dim as usize {
            self.feature_weight = vec![0.0; dim as usize];
        }
        self.sum_weights = (0..dim as usize)
            .map(|i| self.feature_weight[i] * self.feature_weight[i])
            .sum();
        true
    }
    pub fn clear_normalization(&mut self) {
        self.feature_weight.iter_mut().for_each(|w| *w = 0.0);
        self.sum_weights = 0.0;
    }
    fn weight_at(&self, dim: usize) -> f32 {
        self.feature_weight.get(dim).copied().unwrap_or(0.0)
    }
}

pub fn make_default_motion_schema(skeleton: &Skeleton) -> MotionSchema {
    let mut schema = MotionSchema {
        sample_rate: K_MOTION_SAMPLE_RATE,
        ..Default::default()
    };
    for offset in [0.2f32, 0.4, 0.6, 1.0] {
        schema.features.push(MotionFeatureSpec {
            kind: MotionFeatureKind::Trajectory,
            component_count: 6,
            sample_offset: offset,
            user_weight: 1.0,
            ..Default::default()
        });
    }
    // Up to six character-space bones: prefer conventional names.
    let mut bones: Vec<u16> = Vec::new();
    for name in [
        "hips",
        "spine",
        "chest",
        "head",
        "left_foot",
        "right_foot",
        "left_hand",
        "right_hand",
    ] {
        let b = skeleton.find_bone(hash_name(name));
        if b != K_INVALID_BONE && !bones.contains(&b) {
            bones.push(b);
        }
        if bones.len() >= 6 {
            break;
        }
    }
    if bones.is_empty() && skeleton.root() != K_INVALID_BONE {
        bones.push(skeleton.root());
    }
    for &b in &bones[..bones.len().min(6)] {
        schema.features.push(MotionFeatureSpec {
            kind: MotionFeatureKind::Pose,
            component_count: 3,
            bone: b,
            user_weight: 1.0,
            ..Default::default()
        });
    }
    for name in ["left_foot", "right_foot"] {
        let b = skeleton.find_bone(hash_name(name));
        schema.features.push(MotionFeatureSpec {
            kind: MotionFeatureKind::Foot,
            component_count: 5,
            bone: b,
            user_weight: if b != K_INVALID_BONE { 1.0 } else { 0.0 },
            ..Default::default()
        });
    }
    schema.features.push(MotionFeatureSpec {
        kind: MotionFeatureKind::Velocity,
        component_count: 2,
        user_weight: 1.0,
        ..Default::default()
    });
    schema.source_hash = motion_schema_hash(&schema);
    let _ = schema.finalize();
    schema
}

pub fn motion_schema_hash(schema: &MotionSchema) -> u32 {
    let mut h: u32 = 2166136261;
    let mut mix = |v: u32| {
        h ^= v;
        h = h.wrapping_mul(16777619);
    };
    mix(schema.sample_rate as u32);
    for f in &schema.features {
        mix(f.kind as u32);
        mix(f.component_count as u32);
        mix(f.bone as u32);
        mix(f.sample_offset.to_bits());
        mix(f.user_weight.to_bits());
    }
    h
}
pub fn motion_skeleton_hash(skeleton: &Skeleton) -> u32 {
    let mut h: u32 = 2166136261;
    for b in &skeleton.bones {
        h ^= b.name_hash;
        h = h.wrapping_mul(16777619);
        h ^= b.bind_local.position.x.to_bits();
        h = h.wrapping_mul(16777619);
    }
    h
}

#[derive(Clone, Copy, Debug, Default)]
pub struct MotionPose {
    pub value_offset: u32,
    pub asset: u16,
    pub sample: u16,
    pub flags: u32,
    pub cost_addend: f32,
}
pub const FLAG_LOOP_START: u32 = 1 << 0;
pub const FLAG_LOOP_END: u32 = 1 << 1;
pub const FLAG_BLOCK_TRANSITION: u32 = 1 << 2;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotionAsset {
    pub clip: u16,
    pub first_pose: u32,
    pub pose_count: u32,
    pub looping: bool,
    pub block_transition: bool,
    pub name_hash: u32,
    pub duration: f32,
    pub speed: f32,
    pub tag_mask: u32,
}
impl Default for MotionAsset {
    fn default() -> Self {
        Self {
            clip: K_INVALID_CLIP,
            first_pose: 0,
            pose_count: 0,
            looping: true,
            block_transition: false,
            name_hash: 0,
            duration: 0.0,
            speed: 0.0,
            tag_mask: 0,
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct MotionKdNode {
    pub axis: u8,
    pub is_leaf: u8,
    pub count: u16,
    pub split: f32,
    pub left: u32,
    pub right: u32,
    pub first: u32,
}
pub const K_MAX_MOTION_KD_DEPTH: u32 = 128;
pub const K_KD_NEIGHBOUR_COUNT: usize = 32;

#[derive(Clone, Debug, Default)]
pub struct MotionDatabase {
    pub schema: MotionSchema,
    pub skeleton_hash: u32,
    pub baker_hash: u32,
    pub values: Vec<f32>,
    pub poses: Vec<MotionPose>,
    pub assets: Vec<MotionAsset>,
    pub kd_nodes: Vec<MotionKdNode>,
    pub kd_indices: Vec<u32>,
}
impl MotionDatabase {
    pub fn valid(&self) -> bool {
        if !(self.schema.dimension_count > 0
            && self.schema.sum_weights > 0.0
            && !self.poses.is_empty()
            && !self.assets.is_empty())
        {
            return false;
        }
        if self.kd_nodes.is_empty() {
            return self.kd_indices.is_empty();
        }
        if self.kd_indices.len() != self.poses.len() {
            return false;
        }
        for node in &self.kd_nodes {
            if node.is_leaf != 0 {
                if node.first as usize > self.kd_indices.len()
                    || node.count as usize > self.kd_indices.len() - node.first as usize
                {
                    return false;
                }
            } else if node.left as usize >= self.kd_nodes.len()
                || node.right as usize >= self.kd_nodes.len()
            {
                return false;
            }
        }
        true
    }
    pub fn pose_count(&self) -> u32 {
        self.poses.len() as u32
    }
    pub fn frame(&self, pose: u32) -> Option<&[f32]> {
        let p = self.poses.get(pose as usize)?;
        let dim = self.schema.dimension_count as usize;
        let start = p.value_offset as usize;
        self.values.get(start..start + dim)
    }
    pub fn asset_for_pose(&self, pose: u32) -> Option<(&MotionAsset, u16)> {
        let p = self.poses.get(pose as usize)?;
        let a = self.assets.get(p.asset as usize)?;
        Some((a, p.sample))
    }
}

#[derive(Clone, Copy, Debug)]
pub struct MotionBakeOptions {
    pub sample_rate: u16,
    pub exclude_zero_variance: bool,
    pub variance_epsilon: f32,
    pub build_kd_tree: bool,
    pub kd_leaf_size: u32,
}
impl Default for MotionBakeOptions {
    fn default() -> Self {
        Self {
            sample_rate: K_MOTION_SAMPLE_RATE,
            exclude_zero_variance: true,
            variance_epsilon: 1e-8,
            build_kd_tree: true,
            kd_leaf_size: 16,
        }
    }
}

fn yaw_of(q: Quat) -> f32 {
    // Forward (+Z) yaw around Y.
    let f = q.rotate(Vec3::unit_z());
    f.x.atan2(f.z)
}
fn root_relative(pos: Vec3, root_pos: Vec3, root_yaw: f32) -> Vec3 {
    let c = root_yaw.cos();
    let s = root_yaw.sin();
    let d = pos - root_pos;
    // Inverse yaw (rotate by -yaw around Y).
    Vec3::new(c * d.x - s * d.z, d.y, s * d.x + c * d.z)
}
fn rotate_y(v: Vec3, yaw: f32) -> Vec3 {
    let c = yaw.cos();
    let s = yaw.sin();
    Vec3::new(c * v.x + s * v.z, v.y, -s * v.x + c * v.z)
}

/// Extract raw (unnormalized) features for one pose at clip time `time`.
fn extract_raw(
    schema: &MotionSchema,
    _skeleton: &Skeleton,
    clip: &Clip,
    time: f32,
    root_pos: Vec3,
    root_yaw: f32,
    root_vel: Vec3,
    foot_positions: &[(u16, Vec3)],
    foot_velocities: &[(u16, Vec3)],
    trajectory: &[(Vec3, Vec3)], // (pos, facing) per trajectory feature, root-relative
    out: &mut [f32],
) {
    out.fill(0.0);
    let _ = (clip, time, root_pos);
    let mut traj_index = 0usize;
    for f in &schema.features {
        let dim = f.dimension as usize;
        match f.kind {
            MotionFeatureKind::Trajectory => {
                if let Some(&(pos, facing)) = trajectory.get(traj_index) {
                    out[dim] = pos.x;
                    out[dim + 1] = pos.y;
                    out[dim + 2] = pos.z;
                    out[dim + 3] = facing.x;
                    out[dim + 4] = facing.y;
                    out[dim + 5] = facing.z;
                }
                traj_index += 1;
            }
            MotionFeatureKind::Pose => {
                if f.bone != K_INVALID_BONE {
                    if let Some(&(_, p)) = foot_positions.iter().find(|(b, _)| *b == f.bone) {
                        let r = root_relative(p, root_pos, root_yaw);
                        out[dim] = r.x;
                        out[dim + 1] = r.y;
                        out[dim + 2] = r.z;
                    }
                }
            }
            MotionFeatureKind::Foot => {
                if f.bone != K_INVALID_BONE {
                    if let Some(&(_, p)) = foot_positions.iter().find(|(b, _)| *b == f.bone) {
                        let r = root_relative(p, root_pos, root_yaw);
                        out[dim] = r.x;
                        out[dim + 1] = r.y;
                        out[dim + 2] = r.z;
                    }
                    if let Some(&(_, v)) = foot_velocities.iter().find(|(b, _)| *b == f.bone) {
                        let yaw = root_yaw;
                        let rv = rotate_y(v, -yaw);
                        out[dim + 3] = rv.x;
                        out[dim + 4] = rv.z;
                    }
                }
            }
            MotionFeatureKind::Velocity => {
                let rv = rotate_y(root_vel, -root_yaw);
                out[dim] = rv.x;
                out[dim + 1] = rv.z;
            }
        }
    }
}

fn pose_at(clip: &Clip, skeleton: &Skeleton, time: f32) -> Pose {
    let mut p = Pose::from_bind(skeleton);
    sample_clip(clip, time, &mut p);
    p
}

pub fn bake_motion_database(
    skeleton: &Skeleton,
    clips: &[Clip],
    schema_in: &MotionSchema,
    options: &MotionBakeOptions,
) -> MotionDatabase {
    let mut schema = schema_in.clone();
    schema.sample_rate = options.sample_rate;
    let _ = schema.finalize();
    let dim = schema.dimension_count as usize;
    if dim == 0 {
        return MotionDatabase::default();
    }
    let rate = options.sample_rate.max(1) as f32;
    let dt = 1.0 / rate;
    // Order clips by (name hash, name) like C++.
    let mut order: Vec<usize> = (0..clips.len()).collect();
    order.sort_by(|&a, &b| {
        hash_name(&clips[a].name)
            .cmp(&hash_name(&clips[b].name))
            .then_with(|| clips[a].name.cmp(&clips[b].name))
    });
    // Raw frames first.
    struct RawAsset {
        clip_index: usize,
        frames: Vec<Vec<f32>>,
        speed: f32,
    }
    let mut raw_assets: Vec<RawAsset> = Vec::new();
    let mut all_raw: Vec<Vec<f32>> = Vec::new();
    for &ci in &order {
        let clip = &clips[ci];
        let count = if clip.duration > 0.0 {
            ((clip.duration * rate).round() as usize).max(1)
        } else {
            0
        };
        let mut frames: Vec<Vec<f32>> = Vec::new();
        let mut prev_root: Option<Vec3> = None;
        let mut speed_sum = 0.0f32;
        for sample in 0..count {
            let t = sample as f32 * dt;
            let pose = pose_at(clip, skeleton, t);
            let g = compose_global_transforms(&pose, skeleton);
            let root_bone = if clip.root_bone != K_INVALID_BONE {
                clip.root_bone
            } else {
                skeleton.root()
            };
            let (root_pos, root_yaw) = if (root_bone as usize) < g.len() {
                (
                    g[root_bone as usize].position,
                    yaw_of(g[root_bone as usize].rotation),
                )
            } else {
                (Vec3::zero(), 0.0)
            };
            let root_vel = match prev_root {
                Some(pr) => (root_pos - pr) / dt,
                None => Vec3::zero(),
            };
            if prev_root.is_some() {
                speed_sum += (root_vel.x * root_vel.x + root_vel.z * root_vel.z).sqrt();
            }
            prev_root = Some(root_pos);
            // Foot positions/velocities for all bones (velocity via prev frame handled by caller via finite diff below).
            let foot_positions: Vec<(u16, Vec3)> = g
                .iter()
                .enumerate()
                .map(|(i, t)| (i as u16, t.position))
                .collect();
            // Trajectory future points.
            let mut trajectory: Vec<(Vec3, Vec3)> = Vec::new();
            for f in &schema.features {
                if f.kind != MotionFeatureKind::Trajectory {
                    continue;
                }
                let ft = t + f.sample_offset;
                let wrapped = crate::sampler::wrap_clip_time(ft, clip.duration, clip.loop_);
                let fp = pose_at(clip, skeleton, wrapped.min(clip.duration));
                let fg = compose_global_transforms(&fp, skeleton);
                let (frp, fryaw) = if (root_bone as usize) < fg.len() {
                    (
                        fg[root_bone as usize].position,
                        yaw_of(fg[root_bone as usize].rotation),
                    )
                } else {
                    (Vec3::zero(), 0.0)
                };
                let facing_world = Vec3::new(fryaw.sin(), 0.0, fryaw.cos());
                trajectory.push((
                    root_relative(frp, root_pos, root_yaw),
                    rotate_y(facing_world, -root_yaw),
                ));
            }
            let mut raw = vec![0.0f32; dim];
            extract_raw(
                &schema,
                skeleton,
                clip,
                t,
                root_pos,
                root_yaw,
                root_vel,
                &foot_positions,
                &[],
                &trajectory,
                &mut raw,
            );
            frames.push(raw);
        }
        let speed = if count > 1 {
            speed_sum / (count as f32 - 1.0)
        } else {
            0.0
        };
        all_raw.extend(frames.iter().cloned());
        raw_assets.push(RawAsset {
            clip_index: ci,
            frames,
            speed,
        });
    }
    // Variance normalization.
    let mut weights = vec![0.0f32; dim];
    if !all_raw.is_empty() {
        let n = all_raw.len() as f32;
        for d in 0..dim {
            let mean: f32 = all_raw.iter().map(|f| f[d]).sum::<f32>() / n;
            let var: f32 = all_raw
                .iter()
                .map(|f| (f[d] - mean) * (f[d] - mean))
                .sum::<f32>()
                / n;
            let mut user = 1.0f32;
            for f in &schema.features {
                if (f.dimension as usize) <= d
                    && d < f.dimension as usize + f.component_count as usize
                {
                    user = f.user_weight;
                    break;
                }
            }
            weights[d] = if var <= options.variance_epsilon {
                if options.exclude_zero_variance {
                    0.0
                } else {
                    user
                }
            } else {
                user / var
            };
        }
    }
    schema.feature_weight = weights.iter().map(|w| w.sqrt().max(0.0)).collect();
    schema.sum_weights = weights.iter().sum();
    // Normalized frames + dedup.
    let mut db = MotionDatabase {
        schema,
        skeleton_hash: motion_skeleton_hash(skeleton),
        baker_hash: 0xB0B1,
        ..Default::default()
    };
    let mut seen: Vec<Vec<f32>> = Vec::new();
    for (asset_idx, ra) in raw_assets.iter().enumerate() {
        let clip = &clips[ra.clip_index];
        let first_pose = db.poses.len() as u32;
        for (sample, raw) in ra.frames.iter().enumerate() {
            let normalized: Vec<f32> = raw
                .iter()
                .enumerate()
                .map(|(d, v)| v * db.schema.feature_weight[d])
                .collect();
            let offset = if let Some(pos) = seen.iter().position(|f| f == &normalized) {
                pos as u32 * dim as u32
            } else {
                seen.push(normalized);
                (seen.len() as u32 - 1) * dim as u32
            };
            let mut flags = 0;
            if sample == 0 && clip.loop_ {
                flags |= FLAG_LOOP_START;
            }
            if sample + 1 == ra.frames.len() && clip.loop_ {
                flags |= FLAG_LOOP_END;
            }
            db.poses.push(MotionPose {
                value_offset: offset,
                asset: asset_idx as u16,
                sample: sample as u16,
                flags,
                cost_addend: 0.0,
            });
        }
        db.assets.push(MotionAsset {
            clip: ra.clip_index as u16,
            first_pose,
            pose_count: ra.frames.len() as u32,
            looping: clip.loop_,
            block_transition: false,
            name_hash: hash_name(&clip.name),
            duration: clip.duration,
            speed: ra.speed,
            tag_mask: 0,
        });
    }
    db.values = seen.concat();
    if options.build_kd_tree && db.valid() {
        build_motion_kd_tree(&mut db, options.kd_leaf_size);
    }
    db
}

pub fn build_motion_kd_tree(db: &mut MotionDatabase, leaf_size: u32) {
    db.kd_nodes.clear();
    db.kd_indices.clear();
    if db.schema.dimension_count == 0 || db.poses.is_empty() || db.schema.sum_weights <= 0.0 {
        return;
    }
    let dimensions = db.schema.dimension_count;
    let count = db.poses.len() as u32;
    let axis_count = dimensions.min(256);
    let leaf = leaf_size.clamp(1, 65535);
    db.kd_indices = (0..count).collect();
    fn build(db: &mut MotionDatabase, first: u32, length: u32, axis_count: u32, leaf: u32) -> u32 {
        if length <= leaf {
            let node = MotionKdNode {
                is_leaf: 1,
                count: length as u16,
                first,
                ..Default::default()
            };
            db.kd_nodes.push(node);
            return (db.kd_nodes.len() - 1) as u32;
        }
        let value_at = |db: &MotionDatabase, pose: u32, axis: u32| -> f32 {
            db.frame(pose).map(|f| f[axis as usize]).unwrap_or(0.0)
        };
        let mut best_axis = 0u32;
        let mut best_spread = -1.0f32;
        for axis in 0..axis_count {
            let mut minimum = value_at(db, db.kd_indices[first as usize], axis);
            let mut maximum = minimum;
            for index in (first + 1)..(first + length) {
                let v = value_at(db, db.kd_indices[index as usize], axis);
                minimum = minimum.min(v);
                maximum = maximum.max(v);
            }
            let spread = maximum - minimum;
            if spread > best_spread {
                best_spread = spread;
                best_axis = axis;
            }
        }
        if !(best_spread > 0.0) {
            if length <= 65535 {
                let node = MotionKdNode {
                    is_leaf: 1,
                    count: length as u16,
                    first,
                    ..Default::default()
                };
                db.kd_nodes.push(node);
                return (db.kd_nodes.len() - 1) as u32;
            }
            best_axis = 0;
        }
        let mut keyed: Vec<(f32, u32)> = db.kd_indices[first as usize..(first + length) as usize]
            .iter()
            .map(|&p| (value_at(db, p, best_axis), p))
            .collect();
        keyed.sort_by(|a, b| {
            a.0.partial_cmp(&b.0)
                .unwrap_or(std::cmp::Ordering::Equal)
                .then_with(|| a.1.cmp(&b.1))
        });
        for (slot, &(_, pose)) in db.kd_indices[first as usize..(first + length) as usize]
            .iter_mut()
            .zip(keyed.iter())
        {
            *slot = pose;
        }
        let middle = length / 2;
        let split = value_at(db, db.kd_indices[(first + middle) as usize], best_axis);
        let node_index = db.kd_nodes.len() as u32;
        db.kd_nodes.push(MotionKdNode {
            axis: best_axis as u8,
            split,
            ..Default::default()
        });
        let left = build(db, first, middle, axis_count, leaf);
        let right = build(db, first + middle, length - middle, axis_count, leaf);
        db.kd_nodes[node_index as usize].left = left;
        db.kd_nodes[node_index as usize].right = right;
        node_index
    }
    if count != 0 {
        build(db, 0, count, axis_count, leaf);
    }
}

pub fn motion_database_hash(db: &MotionDatabase) -> u64 {
    let mut h: u64 = 1469598103934665603;
    let mut mix = |v: u64| {
        h ^= v;
        h = h.wrapping_mul(1099511628211);
    };
    mix(db.skeleton_hash as u64);
    mix(db.schema.dimension_count as u64);
    for v in &db.values {
        mix(v.to_bits() as u64);
    }
    for p in &db.poses {
        mix(p.value_offset as u64);
        mix(p.asset as u64);
    }
    for n in &db.kd_nodes {
        mix(n.axis as u64);
        mix(n.is_leaf as u64);
        mix(n.count as u64);
        mix(n.split.to_bits() as u64);
        mix(n.left as u64);
        mix(n.right as u64);
        mix(n.first as u64);
    }
    for i in &db.kd_indices {
        mix(*i as u64);
    }
    h
}

// ---------- Query / search ----------
#[derive(Clone, Copy, Debug)]
pub struct MotionIntent {
    pub desired_velocity: Vec3,
    pub desired_yaw_rate: f32,
    pub max_speed: f32,
    pub max_turn_rate: f32,
    pub trajectory_scale: f32,
}
impl Default for MotionIntent {
    fn default() -> Self {
        Self {
            desired_velocity: Vec3::zero(),
            desired_yaw_rate: 0.0,
            max_speed: 6.0,
            max_turn_rate: std::f32::consts::PI,
            trajectory_scale: 1.0,
        }
    }
}
#[derive(Clone, Debug, Default)]
pub struct MotionQuery {
    pub values: Vec<f32>,
    pub speed: f32,
    pub continuing_pose: u32,
    pub valid: bool,
}
#[derive(Clone, Copy, Debug, Default)]
pub struct MotionHistoryEntry {
    pub asset: u16,
    pub sample: u16,
    pub time: f32,
}
#[derive(Clone, Debug)]
pub struct MotionSearchOptions {
    pub continuing_bias: f32,
    pub max_speed_error: f32,
    pub reselect_history: f32,
    pub jump_threshold: f32,
    pub min_play_rate: f32,
    pub max_play_rate: f32,
    pub looping_only: bool,
    pub block_transitions: bool,
    pub clips: Vec<u16>,
    pub required_tags: u32,
    pub excluded_tags: u32,
    pub continuing_pose: u32,
    pub now: f32,
    pub history: Vec<MotionHistoryEntry>,
}
impl Default for MotionSearchOptions {
    fn default() -> Self {
        Self {
            continuing_bias: K_MOTION_DEFAULT_BIAS,
            max_speed_error: K_MOTION_DEFAULT_MAX_SPEED_ERROR,
            reselect_history: K_MOTION_DEFAULT_RESELECT,
            jump_threshold: K_MOTION_DEFAULT_JUMP,
            min_play_rate: K_MOTION_DEFAULT_MIN_PLAY_RATE,
            max_play_rate: K_MOTION_DEFAULT_MAX_PLAY_RATE,
            looping_only: false,
            block_transitions: false,
            clips: Vec::new(),
            required_tags: 0,
            excluded_tags: 0,
            continuing_pose: K_MOTION_INVALID_POSE,
            now: 0.0,
            history: Vec::new(),
        }
    }
}
#[derive(Clone, Copy, Debug, Default)]
pub struct MotionSearchResult {
    pub valid: bool,
    pub pose: u32,
    pub asset: u16,
    pub sample: u16,
    pub clip: u16,
    pub cost: f32,
    pub play_rate: f32,
    pub time: f32,
}
#[derive(Clone, Copy, Debug, Default)]
pub struct MotionSearchStats {
    pub candidate_count: u32,
    pub considered: u32,
    pub filtered: u32,
}

pub fn extract_motion_features(
    schema: &MotionSchema,
    skeleton: &Skeleton,
    pose: &Pose,
    root_position: Vec3,
    root_rotation: Quat,
    root_velocity: Vec3,
    foot_positions: &[(u16, Vec3)],
    foot_velocities: &[(u16, Vec3)],
    trajectories: &[(Vec3, Vec3)],
    out: &mut Vec<f32>,
) {
    let dim = schema.dimension_count as usize;
    out.resize(dim, 0.0);
    let yaw = yaw_of(root_rotation);
    let fp: Vec<(u16, Vec3)> = if foot_positions.is_empty() {
        let g = compose_global_transforms(pose, skeleton);
        g.iter()
            .enumerate()
            .map(|(i, t)| (i as u16, t.position))
            .collect()
    } else {
        foot_positions.to_vec()
    };
    extract_raw(
        schema,
        skeleton,
        &Clip::default(),
        0.0,
        root_position,
        yaw,
        root_velocity,
        &fp,
        foot_velocities,
        trajectories,
        out,
    );
    // Normalize.
    for d in 0..dim {
        out[d] *= schema.weight_at(d);
    }
}

pub fn build_motion_query(
    database: &MotionDatabase,
    skeleton: &Skeleton,
    continuing_pose: &Pose,
    intent: &MotionIntent,
    previous_pose: Option<&Pose>,
    dt: f32,
) -> MotionQuery {
    let schema = &database.schema;
    let g = compose_global_transforms(continuing_pose, skeleton);
    let root_bone = skeleton.root();
    let (root_pos, root_rot) = if (root_bone as usize) < g.len() && root_bone != K_INVALID_BONE {
        (
            g[root_bone as usize].position,
            g[root_bone as usize].rotation,
        )
    } else {
        (Vec3::zero(), Quat::identity())
    };
    let root_yaw = yaw_of(root_rot);
    let root_vel_xz = Vec3::new(intent.desired_velocity.x, 0.0, intent.desired_velocity.z);
    let speed = (root_vel_xz.x * root_vel_xz.x + root_vel_xz.z * root_vel_xz.z).sqrt();
    // Foot velocities from finite difference when previous pose supplied.
    let mut foot_velocities: Vec<(u16, Vec3)> = Vec::new();
    if let (Some(prev), true) = (previous_pose, dt > 0.0) {
        let pg = compose_global_transforms(prev, skeleton);
        for (i, t) in g.iter().enumerate() {
            if i < pg.len() {
                foot_velocities.push((i as u16, (t.position - pg[i].position) / dt));
            }
        }
    }
    // Trajectory extrapolation in root space.
    let mut trajectory: Vec<(Vec3, Vec3)> = Vec::new();
    for f in &schema.features {
        if f.kind != MotionFeatureKind::Trajectory {
            continue;
        }
        let horizon = f.sample_offset * intent.trajectory_scale.max(0.0);
        let yaw_delta = intent
            .desired_yaw_rate
            .clamp(-intent.max_turn_rate, intent.max_turn_rate)
            * horizon;
        let facing_local = Vec3::new(0.0, 0.0, 1.0);
        let facing_rot = rotate_y(facing_local, yaw_delta);
        // Position: integrate rotated velocity approx via straight line in facing frame.
        let vel_local = rotate_y(root_vel_xz, -root_yaw);
        trajectory.push((vel_local * horizon, facing_rot));
    }
    let mut values = vec![0.0f32; schema.dimension_count as usize];
    extract_raw(
        schema,
        skeleton,
        &Clip::default(),
        0.0,
        root_pos,
        root_yaw,
        root_vel_xz,
        &g.iter()
            .enumerate()
            .map(|(i, t)| (i as u16, t.position))
            .collect::<Vec<_>>(),
        &foot_velocities,
        &trajectory,
        &mut values,
    );
    let mut valid = true;
    for d in 0..values.len() {
        values[d] *= schema.weight_at(d);
        if !values[d].is_finite() {
            valid = false;
        }
    }
    MotionQuery {
        values,
        speed,
        continuing_pose: K_MOTION_INVALID_POSE,
        valid,
    }
}

pub fn motion_frame_cost(database: &MotionDatabase, query: &MotionQuery, pose: u32) -> f32 {
    let Some(frame) = database.frame(pose) else {
        return f32::INFINITY;
    };
    let dim = database.schema.dimension_count as usize;
    if query.values.len() != dim {
        return f32::INFINITY;
    }
    // Weights are baked into stored frames; cost is the plain squared
    // difference divided by sum_weights (f64 accumulation, like the C++).
    let mut total = 0.0f64;
    for d in 0..dim {
        let diff = query.values[d] as f64 - frame[d] as f64;
        total += diff * diff;
    }
    let divisor = if database.schema.sum_weights > 0.0 {
        database.schema.sum_weights as f64
    } else {
        1.0
    };
    (total / divisor) as f32
}

fn squared_distance(database: &MotionDatabase, query: &MotionQuery, pose: u32) -> f32 {
    let Some(frame) = database.frame(pose) else {
        return f32::INFINITY;
    };
    let mut total = 0.0f64;
    for d in 0..query.values.len().min(frame.len()) {
        let diff = query.values[d] as f64 - frame[d] as f64;
        total += diff * diff;
    }
    total as f32
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum MotionSearchBackend {
    #[default]
    BruteForce = 0,
    KdTree = 1,
}

fn passes_filters(
    database: &MotionDatabase,
    query: &MotionQuery,
    options: &MotionSearchOptions,
    asset: &MotionAsset,
    asset_index: u16,
    sample: u16,
    is_continuing: bool,
) -> bool {
    if !options.clips.is_empty() && !options.clips.contains(&asset.clip) {
        return false;
    }
    if options.looping_only && !asset.looping {
        return false;
    }
    if options.block_transitions && asset.block_transition {
        return false;
    }
    if options.required_tags != 0
        && (asset.tag_mask & options.required_tags) != options.required_tags
    {
        return false;
    }
    if options.excluded_tags != 0 && (asset.tag_mask & options.excluded_tags) != 0 {
        return false;
    }
    if options.max_speed_error > 0.0 && (asset.speed - query.speed).abs() > options.max_speed_error
    {
        return false;
    }
    let rate = motion_play_rate(asset, query.speed);
    if rate < options.min_play_rate || rate > options.max_play_rate {
        return false;
    }
    let continuing = if options.continuing_pose != K_MOTION_INVALID_POSE {
        options.continuing_pose
    } else {
        query.continuing_pose
    };
    if !is_continuing
        && continuing != K_MOTION_INVALID_POSE
        && (continuing as usize) < database.poses.len()
    {
        let continuing_pose = database.poses[continuing as usize];
        if continuing_pose.asset == asset_index {
            let rate = database.schema.sample_rate.max(1) as f32;
            let time = sample as f32 / rate;
            let continuing_time = continuing_pose.sample as f32 / rate;
            let mut difference = (time - continuing_time).abs();
            if asset.looping && asset.duration > 0.0 {
                difference = difference.min((asset.duration - difference).abs());
            }
            if difference < options.jump_threshold {
                return false;
            }
        }
    }
    if !is_continuing && options.reselect_history > 0.0 {
        for entry in &options.history {
            if entry.asset == asset_index
                && entry.sample == sample
                && options.now - entry.time < options.reselect_history
            {
                return false;
            }
        }
    }
    true
}

fn knn_search(
    database: &MotionDatabase,
    query: &MotionQuery,
    node_index: u32,
    limit: usize,
    candidates: &mut Vec<(f32, u32)>,
    examined: &mut u32,
    depth: u32,
) {
    if node_index as usize >= database.kd_nodes.len() || depth > K_MAX_MOTION_KD_DEPTH {
        return;
    }
    let node = database.kd_nodes[node_index as usize];
    if node.is_leaf != 0 {
        if node.first as usize > database.kd_indices.len()
            || node.count as usize > database.kd_indices.len() - node.first as usize
        {
            return;
        }
        for index in node.first..(node.first + node.count as u32) {
            let pose = database.kd_indices[index as usize];
            *examined += 1;
            let distance = squared_distance(database, query, pose);
            // Insert sorted by (distance, pose), keep `limit` best.
            let entry = (distance, pose);
            let pos =
                candidates.partition_point(|&(d, p)| d < entry.0 || (d == entry.0 && p < entry.1));
            if pos < limit || candidates.len() < limit {
                candidates.insert(pos, entry);
                if candidates.len() > limit {
                    candidates.pop();
                }
            }
        }
        return;
    }
    let axis = node.axis as usize;
    if axis >= query.values.len() {
        return;
    }
    let left_first = query.values[axis] <= node.split;
    let (near, far) = if left_first {
        (node.left, node.right)
    } else {
        (node.right, node.left)
    };
    knn_search(
        database,
        query,
        near,
        limit,
        candidates,
        examined,
        depth + 1,
    );
    let difference = query.values[axis] - node.split;
    if candidates.len() < limit
        || candidates
            .last()
            .map(|c| difference * difference <= c.0)
            .unwrap_or(true)
    {
        knn_search(database, query, far, limit, candidates, examined, depth + 1);
    }
}

pub fn motion_play_rate(asset: &MotionAsset, query_speed: f32) -> f32 {
    if asset.speed <= 0.0 || query_speed <= 0.0 {
        return 1.0;
    }
    (asset.speed / query_speed).clamp(
        K_MOTION_DEFAULT_MIN_PLAY_RATE,
        K_MOTION_DEFAULT_MAX_PLAY_RATE,
    )
}

fn effective_continuing(query: &MotionQuery, options: &MotionSearchOptions) -> u32 {
    if options.continuing_pose != K_MOTION_INVALID_POSE {
        options.continuing_pose
    } else {
        query.continuing_pose
    }
}

fn score_pose(
    database: &MotionDatabase,
    query: &MotionQuery,
    options: &MotionSearchOptions,
    pose_idx: u32,
    is_continuing: bool,
    stats: &mut MotionSearchStats,
) -> Option<f32> {
    stats.considered += 1;
    let p = &database.poses[pose_idx as usize];
    let asset = database.assets.get(p.asset as usize)?;
    if !passes_filters(
        database,
        query,
        options,
        asset,
        p.asset,
        p.sample,
        is_continuing,
    ) {
        stats.filtered += 1;
        return None;
    }
    let cost = motion_frame_cost(database, query, pose_idx);
    if !cost.is_finite() {
        return None;
    }
    let total =
        cost + (if is_continuing {
            0.0
        } else {
            options.continuing_bias
        }) + p.cost_addend;
    stats.candidate_count += 1;
    Some(total)
}

fn make_result(
    database: &MotionDatabase,
    query: &MotionQuery,
    options: &MotionSearchOptions,
    pose_idx: u32,
    total_cost: f32,
) -> MotionSearchResult {
    let p = &database.poses[pose_idx as usize];
    let asset = &database.assets[p.asset as usize];
    let rate = motion_play_rate(asset, query.speed).clamp(
        options.min_play_rate.min(options.max_play_rate),
        options.max_play_rate.max(options.min_play_rate),
    );
    MotionSearchResult {
        valid: true,
        pose: pose_idx,
        asset: p.asset,
        sample: p.sample,
        clip: asset.clip,
        cost: total_cost,
        play_rate: rate,
        time: p.sample as f32 / (database.schema.sample_rate.max(1) as f32),
    }
}

pub fn search_motion_database_ranked(
    database: &MotionDatabase,
    query: &MotionQuery,
    options: &MotionSearchOptions,
    max_results: u32,
) -> (Vec<MotionSearchResult>, MotionSearchStats) {
    search_motion_database_ranked_backend(
        database,
        query,
        options,
        max_results,
        MotionSearchBackend::BruteForce,
    )
}

pub fn search_motion_database_ranked_backend(
    database: &MotionDatabase,
    query: &MotionQuery,
    options: &MotionSearchOptions,
    max_results: u32,
    backend: MotionSearchBackend,
) -> (Vec<MotionSearchResult>, MotionSearchStats) {
    let mut stats = MotionSearchStats::default();
    if !query.valid
        || !database.valid()
        || query.values.len() != database.schema.dimension_count as usize
        || max_results == 0
    {
        return (Vec::new(), stats);
    }
    let continuing = effective_continuing(query, options);
    let use_kd = backend == MotionSearchBackend::KdTree
        && !database.kd_nodes.is_empty()
        && database.kd_indices.len() == database.poses.len();

    let mut scored: Vec<(f32, u32)> = Vec::new();
    if use_kd {
        let mut candidates: Vec<(f32, u32)> = Vec::new();
        let mut examined = 0u32;
        knn_search(
            database,
            query,
            0,
            K_KD_NEIGHBOUR_COUNT,
            &mut candidates,
            &mut examined,
            0,
        );
        stats.considered = examined;
        if continuing != K_MOTION_INVALID_POSE && (continuing as usize) < database.poses.len() {
            if let Some(total) = score_pose(database, query, options, continuing, true, &mut stats)
            {
                scored.push((total, continuing));
            }
        }
        for &(_, pose_idx) in &candidates {
            if pose_idx == continuing {
                continue;
            }
            if let Some(total) = score_pose(database, query, options, pose_idx, false, &mut stats) {
                scored.push((total, pose_idx));
            }
        }
        if scored.is_empty() {
            // Every KD candidate was filtered out: exact brute-force fallback.
            return search_motion_database_ranked_backend(
                database,
                query,
                options,
                max_results,
                MotionSearchBackend::BruteForce,
            );
        }
    } else {
        // Brute force: continuing first (filter-exempt from jump/reselect only).
        if continuing != K_MOTION_INVALID_POSE && (continuing as usize) < database.poses.len() {
            if let Some(total) = score_pose(database, query, options, continuing, true, &mut stats)
            {
                scored.push((total, continuing));
            }
        }
        for pose_idx in 0..database.poses.len() as u32 {
            if pose_idx == continuing {
                continue;
            }
            if let Some(total) = score_pose(database, query, options, pose_idx, false, &mut stats) {
                scored.push((total, pose_idx));
            }
        }
    }
    scored.sort_by(|a, b| {
        a.0.partial_cmp(&b.0)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then_with(|| a.1.cmp(&b.1))
    });
    let results: Vec<MotionSearchResult> = scored
        .iter()
        .take(max_results as usize)
        .map(|(cost, pose_idx)| make_result(database, query, options, *pose_idx, *cost))
        .collect();
    (results, stats)
}

pub fn search_motion_database(
    database: &MotionDatabase,
    query: &MotionQuery,
    options: &MotionSearchOptions,
) -> MotionSearchResult {
    search_motion_database_backend(database, query, options, MotionSearchBackend::BruteForce)
}

pub fn search_motion_database_backend(
    database: &MotionDatabase,
    query: &MotionQuery,
    options: &MotionSearchOptions,
    backend: MotionSearchBackend,
) -> MotionSearchResult {
    if !database.valid() || query.values.len() != database.schema.dimension_count as usize {
        return MotionSearchResult::default();
    }
    let continuing = effective_continuing(query, options);
    let use_kd = backend == MotionSearchBackend::KdTree
        && !database.kd_nodes.is_empty()
        && database.kd_indices.len() == database.poses.len();
    let mut stats = MotionSearchStats::default();
    let mut consider = |pose_idx: u32, is_continuing: bool, best: &mut (bool, u32, f32)| {
        if let Some(total) = score_pose(
            database,
            query,
            options,
            pose_idx,
            is_continuing,
            &mut stats,
        ) {
            let tie = 1e-6f32;
            if !best.0
                || total < best.2 - tie
                || ((total - best.2).abs() <= tie && pose_idx < best.1)
            {
                *best = (true, pose_idx, total);
            }
        }
    };
    let mut best = (false, K_MOTION_INVALID_POSE, 0.0f32);
    if use_kd {
        if continuing != K_MOTION_INVALID_POSE && (continuing as usize) < database.poses.len() {
            consider(continuing, true, &mut best);
        }
        let mut candidates: Vec<(f32, u32)> = Vec::new();
        let mut examined = 0u32;
        knn_search(
            database,
            query,
            0,
            K_KD_NEIGHBOUR_COUNT,
            &mut candidates,
            &mut examined,
            0,
        );
        for &(_, pose_idx) in &candidates {
            if pose_idx == continuing {
                continue;
            }
            consider(pose_idx, false, &mut best);
        }
        if !best.0 {
            return search_motion_database_backend(
                database,
                query,
                options,
                MotionSearchBackend::BruteForce,
            );
        }
    } else {
        if continuing != K_MOTION_INVALID_POSE && (continuing as usize) < database.poses.len() {
            consider(continuing, true, &mut best);
        }
        for pose_idx in 0..database.poses.len() as u32 {
            if pose_idx == continuing {
                continue;
            }
            consider(pose_idx, false, &mut best);
        }
    }
    if !best.0 {
        MotionSearchResult::default()
    } else {
        make_result(database, query, options, best.1, best.2)
    }
}

// ---------- Matcher ----------
pub struct MotionMatcher {
    blend_time: f32,
    play_rate: f32,
    search_interval: u32,
    throttle: u32,
    search_count: u32,
    selection: MotionSearchResult,
    previous_pose: Pose,
    have_previous: bool,
    history: Vec<MotionHistoryEntry>,
    wanted_play_rate_enabled: bool,
    min_play_rate: f32,
    max_play_rate: f32,
    backend: MotionSearchBackend,
}
impl Default for MotionMatcher {
    fn default() -> Self {
        Self {
            blend_time: K_MOTION_BLEND_TIME,
            play_rate: 1.0,
            search_interval: 1,
            throttle: 0,
            search_count: 0,
            selection: MotionSearchResult::default(),
            previous_pose: Pose::default(),
            have_previous: false,
            history: Vec::new(),
            wanted_play_rate_enabled: false,
            min_play_rate: K_MOTION_DEFAULT_MIN_PLAY_RATE,
            max_play_rate: K_MOTION_DEFAULT_MAX_PLAY_RATE,
            backend: MotionSearchBackend::BruteForce,
        }
    }
}
impl MotionMatcher {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn set_search_interval(&mut self, v: u32) {
        self.search_interval = v.max(1);
    }
    pub fn set_blend_time(&mut self, v: f32) {
        self.blend_time = v;
    }
    pub fn set_play_rate_range(&mut self, min: f32, max: f32) {
        self.min_play_rate = min;
        self.max_play_rate = max;
    }
    pub fn set_wanted_play_rate_enabled(&mut self, e: bool) {
        self.wanted_play_rate_enabled = e;
    }
    pub fn set_backend(&mut self, backend: MotionSearchBackend) {
        self.backend = backend;
    }
    pub fn backend(&self) -> MotionSearchBackend {
        self.backend
    }
    pub fn wanted_play_rate_enabled(&self) -> bool {
        self.wanted_play_rate_enabled
    }
    pub fn selection(&self) -> &MotionSearchResult {
        &self.selection
    }
    pub fn play_rate(&self) -> f32 {
        self.play_rate
    }
    pub fn search_count(&self) -> u32 {
        self.search_count
    }
    pub fn reset(&mut self) {
        self.selection = MotionSearchResult::default();
        self.previous_pose = Pose::default();
        self.have_previous = false;
        self.history.clear();
        self.throttle = 0;
        self.play_rate = 1.0;
    }
    /// Runs before Player::update. Returns true when selection changed.
    pub fn update(
        &mut self,
        database: &MotionDatabase,
        skeleton: &Skeleton,
        player: &mut Player,
        intent: &MotionIntent,
        dt: f32,
    ) -> bool {
        self.throttle += 1;
        let current_pose = player.pre_rig_pose().clone();
        let should_search = self.throttle >= self.search_interval;
        if !should_search {
            self.previous_pose = current_pose;
            self.have_previous = true;
            return false;
        }
        self.throttle = 0;
        self.search_count += 1;
        let mut query = build_motion_query(
            database,
            skeleton,
            &current_pose,
            intent,
            if self.have_previous {
                Some(&self.previous_pose)
            } else {
                None
            },
            dt,
        );
        if self.selection.valid {
            query.continuing_pose = self.selection.pose;
        }
        let options = MotionSearchOptions {
            continuing_pose: query.continuing_pose,
            history: self.history.clone(),
            min_play_rate: self.min_play_rate,
            max_play_rate: self.max_play_rate,
            ..MotionSearchOptions::default()
        };
        let result = search_motion_database_backend(database, &query, &options, self.backend);
        self.previous_pose = current_pose;
        self.have_previous = true;
        if !result.valid {
            return false;
        }
        let changed = !self.selection.valid
            || self.selection.pose != result.pose
            || self.selection.clip != result.clip;
        self.selection = result;
        self.play_rate = result
            .play_rate
            .clamp(self.min_play_rate, self.max_play_rate);
        if self.wanted_play_rate_enabled {
            player.set_play_rate(self.play_rate);
        }
        self.history.push(MotionHistoryEntry {
            asset: result.asset,
            sample: result.sample,
            time: result.time,
        });
        if self.history.len() > 32 {
            self.history.remove(0);
        }
        if changed {
            player.play_at(result.clip, result.time, self.blend_time);
            true
        } else {
            false
        }
    }
}

// ---------- Binary encode/decode (deterministic, KMM1) ----------
const KMM_MAGIC: u32 = 0x314D_4D4B; // "KMM1" little-endian

struct Writer {
    data: Vec<u8>,
}
impl Writer {
    fn u8(&mut self, v: u8) {
        self.data.push(v);
    }
    fn u16(&mut self, v: u16) {
        self.data.extend_from_slice(&v.to_le_bytes());
    }
    fn u32(&mut self, v: u32) {
        self.data.extend_from_slice(&v.to_le_bytes());
    }
    fn f32(&mut self, v: f32) {
        self.u32(v.to_bits());
    }
    fn patch_u32(&mut self, off: usize, v: u32) {
        self.data[off..off + 4].copy_from_slice(&v.to_le_bytes());
    }
}
struct Reader<'a> {
    bytes: &'a [u8],
    off: usize,
}
impl<'a> Reader<'a> {
    fn remaining(&self) -> usize {
        self.bytes.len() - self.off
    }
    fn u8(&mut self) -> Option<u8> {
        let v = *self.bytes.get(self.off)?;
        self.off += 1;
        Some(v)
    }
    fn u16(&mut self) -> Option<u16> {
        let s = self.bytes.get(self.off..self.off + 2)?;
        self.off += 2;
        Some(u16::from_le_bytes(s.try_into().ok()?))
    }
    fn u32(&mut self) -> Option<u32> {
        let s = self.bytes.get(self.off..self.off + 4)?;
        self.off += 4;
        Some(u32::from_le_bytes(s.try_into().ok()?))
    }
    fn f32(&mut self) -> Option<f32> {
        Some(f32::from_bits(self.u32()?))
    }
}

pub fn encode_motion_database(db: &MotionDatabase) -> Vec<u8> {
    let mut w = Writer { data: Vec::new() };
    w.u32(KMM_MAGIC);
    w.u16(1);
    w.u16(2);
    let payload_off = w.data.len();
    w.u32(0);
    let payload_start = w.data.len();
    w.u32(db.skeleton_hash);
    w.u32(db.baker_hash);
    w.u16(db.schema.sample_rate);
    w.u32(db.schema.dimension_count);
    w.u32(db.schema.features.len() as u32);
    for f in &db.schema.features {
        w.u8(f.kind as u8);
        w.u8(f.component_count);
        w.u16(f.bone);
        w.f32(f.sample_offset);
        w.f32(f.user_weight);
        w.u16(f.dimension);
    }
    w.u32(db.schema.feature_weight.len() as u32);
    for v in &db.schema.feature_weight {
        w.f32(*v);
    }
    w.u32(db.values.len() as u32);
    for v in &db.values {
        w.f32(*v);
    }
    w.u32(db.poses.len() as u32);
    for p in &db.poses {
        w.u32(p.value_offset);
        w.u16(p.asset);
        w.u16(p.sample);
        w.u32(p.flags);
        w.f32(p.cost_addend);
    }
    w.u32(db.assets.len() as u32);
    for a in &db.assets {
        w.u16(a.clip);
        w.u32(a.first_pose);
        w.u32(a.pose_count);
        w.u8(a.looping as u8);
        w.u8(a.block_transition as u8);
        w.u32(a.name_hash);
        w.f32(a.duration);
        w.f32(a.speed);
        w.u32(a.tag_mask);
    }
    w.u32(db.kd_nodes.len() as u32);
    for n in &db.kd_nodes {
        w.u8(n.axis);
        w.u8(n.is_leaf);
        w.u16(n.count);
        w.f32(n.split);
        w.u32(n.left);
        w.u32(n.right);
        w.u32(n.first);
    }
    w.u32(db.kd_indices.len() as u32);
    for i in &db.kd_indices {
        w.u32(*i);
    }
    let payload_size = (w.data.len() - payload_start) as u32;
    w.patch_u32(payload_off, payload_size);
    w.data
}

// Sequential stream decode assigns fields as they are read.
#[allow(clippy::field_reassign_with_default)]
pub fn decode_motion_database(bytes: &[u8]) -> Option<MotionDatabase> {
    let mut r = Reader { bytes, off: 0 };
    if r.u32()? != KMM_MAGIC {
        return None;
    }
    let major = r.u16()?;
    let _minor = r.u16()?;
    if major != 1 {
        return None;
    }
    let payload_size = r.u32()? as usize;
    if payload_size != r.remaining() {
        return None;
    }
    let mut db = MotionDatabase::default();
    db.skeleton_hash = r.u32()?;
    db.baker_hash = r.u32()?;
    db.schema.sample_rate = r.u16()?;
    db.schema.dimension_count = r.u32()?;
    let feature_count = r.u32()? as usize;
    if feature_count > 4096 {
        return None;
    }
    for _ in 0..feature_count {
        let kind_byte = r.u8()?;
        let kind = match kind_byte {
            0 => MotionFeatureKind::Trajectory,
            1 => MotionFeatureKind::Pose,
            2 => MotionFeatureKind::Foot,
            3 => MotionFeatureKind::Velocity,
            _ => return None,
        };
        db.schema.features.push(MotionFeatureSpec {
            kind,
            component_count: r.u8()?,
            bone: r.u16()?,
            sample_offset: r.f32()?,
            user_weight: r.f32()?,
            dimension: r.u16()?,
        });
    }
    let wcount = r.u32()? as usize;
    for _ in 0..wcount {
        db.schema.feature_weight.push(r.f32()?);
    }
    let vcount = r.u32()? as usize;
    if vcount > 10_000_000 {
        return None;
    }
    for _ in 0..vcount {
        db.values.push(r.f32()?);
    }
    let pcount = r.u32()? as usize;
    if pcount > 1_000_000 {
        return None;
    }
    for _ in 0..pcount {
        db.poses.push(MotionPose {
            value_offset: r.u32()?,
            asset: r.u16()?,
            sample: r.u16()?,
            flags: r.u32()?,
            cost_addend: r.f32()?,
        });
    }
    let acount = r.u32()? as usize;
    if acount > 4096 {
        return None;
    }
    for _ in 0..acount {
        db.assets.push(MotionAsset {
            clip: r.u16()?,
            first_pose: r.u32()?,
            pose_count: r.u32()?,
            looping: r.u8()? != 0,
            block_transition: r.u8()? != 0,
            name_hash: r.u32()?,
            duration: r.f32()?,
            speed: r.f32()?,
            tag_mask: r.u32()?,
        });
    }
    if r.remaining() > 0 {
        let ncount = r.u32()? as usize;
        if ncount > 1_000_000 {
            return None;
        }
        for _ in 0..ncount {
            db.kd_nodes.push(MotionKdNode {
                axis: r.u8()?,
                is_leaf: r.u8()?,
                count: r.u16()?,
                split: r.f32()?,
                left: r.u32()?,
                right: r.u32()?,
                first: r.u32()?,
            });
        }
        let icount = r.u32()? as usize;
        if icount > 1_000_000 {
            return None;
        }
        for _ in 0..icount {
            db.kd_indices.push(r.u32()?);
        }
    }
    db.schema.sum_weights = db.schema.feature_weight.iter().map(|w| w * w).sum();
    db.schema.source_hash = motion_schema_hash(&db.schema);
    Some(db)
}
