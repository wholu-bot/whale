//! Retargeting, ported (core) from `Retarget.h/.cpp`: explicit/name/
//! normalized bone mapping (exact hash → folded name → hierarchy
//! fallback), bind-relative rotation deltas with optional bone-translation
//! copy, root/hips translation re-expression between rest frames, foot
//! contact height correction, and the IK retargeter (FK base + chain goals
//! solved two-bone/FABRIK with end-rotation transfer). Opt-in blend-to-
//! source-body-points and pole-vector stretch fix are carried as configs
//! with the same gating; the pole twist path is implemented.

use crate::ik::{
    ChainIkSettings, PoleVectorAngleContribution, TwoBoneIkSettings, pole_vector_blend_twist,
    pole_vector_stretch_fade, pole_vector_stretch_ratio, solve_fabrik, solve_two_bone_settings,
};
use crate::math::{Mat4, Quat, Vec3, clamp, quat_from_rotation};
use crate::pose::{Pose, compose_global};
use crate::skeleton::{K_INVALID_BONE, Skeleton, hash_name};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RetargetBonePair {
    pub source_name: u32,
    pub target_name: u32,
    pub weight: f32,
}
impl Default for RetargetBonePair {
    fn default() -> Self {
        Self {
            source_name: 0,
            target_name: 0,
            weight: 1.0,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct RetargetOptions {
    pub height_scale: f32,
    pub root_motion_scale: f32,
    pub bind_pose_height_scale: bool,
    pub copy_root_translation: bool,
    pub copy_hips_translation: bool,
    pub copy_bone_translation: bool,
    pub respect_source_lod: bool,
    pub preserve_foot_contact: bool,
    pub contact_height: f32,
    pub source_root_name: u32,
    pub target_root_name: u32,
    pub source_hips_name: u32,
    pub target_hips_name: u32,
}
impl Default for RetargetOptions {
    fn default() -> Self {
        Self {
            height_scale: 1.0,
            root_motion_scale: 1.0,
            bind_pose_height_scale: false,
            copy_root_translation: true,
            copy_hips_translation: true,
            copy_bone_translation: false,
            respect_source_lod: false,
            preserve_foot_contact: true,
            contact_height: 0.02,
            source_root_name: 0,
            target_root_name: 0,
            source_hips_name: 0,
            target_hips_name: 0,
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct RetargetBuildReport {
    pub mapped: usize,
    pub exact_name: usize,
    pub normalized_name: usize,
    pub hierarchy_fallback: usize,
    pub unmapped: usize,
    pub rest_height_scale: f32,
}
#[derive(Clone, Copy, Debug, Default)]
pub struct RetargetLodStats {
    pub skipped_entries: usize,
    pub skipped_roots: usize,
    pub skipped_chains: usize,
    pub contacts_used: usize,
}

fn safe_scale(v: f32) -> f32 {
    if !v.is_finite() {
        1.0
    } else {
        v.clamp(0.01, 100.0)
    }
}
fn bind_stature(skeleton: &Skeleton) -> f32 {
    if skeleton.bone_count() == 0 {
        return 0.0;
    }
    let mut min = f32::MAX;
    let mut max = f32::MIN;
    for i in 0..skeleton.bone_count() {
        let y = skeleton.bind_global[i].m[13];
        min = min.min(y);
        max = max.max(y);
    }
    let s = max - min;
    if s.is_finite() { s } else { 0.0 }
}
fn compute_rest_height_scale(source: &Skeleton, target: &Skeleton) -> f32 {
    let ss = bind_stature(source);
    let ts = bind_stature(target);
    if ss < 1e-4 || ts < 1e-4 {
        1.0
    } else {
        safe_scale(ts / ss)
    }
}
fn bind_translation_ratio(source_bind: Vec3, target_bind: Vec3) -> f32 {
    let sl = source_bind.length();
    let tl = target_bind.length();
    if sl < 1e-5 || tl < 1e-5 {
        1.0
    } else {
        safe_scale(tl / sl)
    }
}
fn matrix_position(m: &Mat4) -> Vec3 {
    Vec3::new(m.m[12], m.m[13], m.m[14])
}
fn matrix_rotation(m: &Mat4) -> Quat {
    let mut r = Mat4::identity();
    for col in 0..3 {
        for row in 0..3 {
            r.m[col * 4 + row] = m.m[col * 4 + row];
        }
    }
    quat_from_rotation(r)
}
fn hips_bone(skeleton: &Skeleton, explicit: u32) -> u16 {
    if explicit != 0 {
        return skeleton.find_bone(explicit);
    }
    let hips = skeleton.find_bone(hash_name("hips"));
    if hips != K_INVALID_BONE {
        hips
    } else {
        skeleton.find_bone(hash_name("pelvis"))
    }
}
fn source_bone_evaluable(pose: &Pose, skeleton: &Skeleton, bone: u16) -> bool {
    let i = bone as usize;
    bone != K_INVALID_BONE
        && i < skeleton.active_bones() as usize
        && i < pose.active as usize
        && i < pose.local.len()
        && i < skeleton.bone_count()
}
fn scaled_translation(delta: Vec3, height_scale: f32, motion_scale: f32) -> Vec3 {
    Vec3::new(
        delta.x * motion_scale,
        delta.y * height_scale,
        delta.z * motion_scale,
    )
}
fn retarget_local_delta(
    source: &Skeleton,
    target: &Skeleton,
    source_parent: u16,
    target_parent: u16,
    source_delta: Vec3,
    height_scale: f32,
    motion_scale: f32,
) -> Vec3 {
    let source_rotation = if source_parent == K_INVALID_BONE {
        Quat::identity()
    } else {
        matrix_rotation(&source.bind_global[source_parent as usize])
    };
    let target_rotation = if target_parent == K_INVALID_BONE {
        Quat::identity()
    } else {
        matrix_rotation(&target.bind_global[target_parent as usize])
    };
    let model_delta = source_rotation.rotate(source_delta);
    target_rotation
        .inverse()
        .rotate(scaled_translation(model_delta, height_scale, motion_scale))
}
fn lerp_normalized(a: Quat, b: Quat, t: f32) -> Quat {
    Quat::new(
        a.x + (b.x - a.x) * t,
        a.y + (b.y - a.y) * t,
        a.z + (b.z - a.z) * t,
        a.w + (b.w - a.w) * t,
    )
    .normalized()
}
fn lerp_vec3(a: Vec3, b: Vec3, t: f32) -> Vec3 {
    a + (b - a) * t
}

fn is_side_token(token: &str) -> Option<bool> {
    match token {
        "l" | "lf" | "left" => Some(true),
        "r" | "rt" | "right" => Some(false),
        _ => None,
    }
}

pub fn folded_bone_name(raw: &str) -> String {
    let raw = match raw.rfind([':', '|']) {
        Some(i) if i + 1 < raw.len() => &raw[i + 1..],
        _ => raw,
    };
    let mut tokens: Vec<String> = Vec::new();
    let mut current = String::new();
    let mut previous: char = '\0';
    for ch in raw.chars() {
        if !ch.is_alphanumeric() {
            if !current.is_empty() {
                tokens.push(std::mem::take(&mut current));
            }
            previous = '\0';
            continue;
        }
        let upper = ch.is_uppercase();
        let prev_lower = previous.is_lowercase() || previous.is_ascii_digit();
        if upper && prev_lower && !current.is_empty() {
            tokens.push(std::mem::take(&mut current));
        }
        current.extend(ch.to_lowercase());
        previous = ch;
    }
    if !current.is_empty() {
        tokens.push(current);
    }
    let mut has_side = false;
    let mut left = false;
    let mut normalized: Vec<String> = Vec::new();
    let mut i = 0usize;
    while i < tokens.len() {
        if let Some(side) = is_side_token(&tokens[i]) {
            has_side = true;
            left = side;
            i += 1;
            continue;
        }
        let token = tokens[i].clone();
        let next = tokens.get(i + 1).cloned().unwrap_or_default();
        match (token.as_str(), next.as_str()) {
            ("upper", "arm") => {
                normalized.push("upperarm".to_string());
                i += 1;
            }
            ("lower", "arm") => {
                normalized.push("lowerarm".to_string());
                i += 1;
            }
            ("fore", "arm") => {
                normalized.push("lowerarm".to_string());
                i += 1;
            }
            ("upper", "leg") | ("up", "leg") => {
                normalized.push("thigh".to_string());
                i += 1;
            }
            ("lower", "leg") | ("low", "leg") => {
                normalized.push("calf".to_string());
                i += 1;
            }
            ("shin", _) => normalized.push("calf".to_string()),
            ("forearm", _) => normalized.push("lowerarm".to_string()),
            ("arm", _) => normalized.push("upperarm".to_string()),
            ("leg", _) => normalized.push("calf".to_string()),
            ("pelvis", _) => normalized.push("hips".to_string()),
            ("shoulder", _) => normalized.push("clavicle".to_string()),
            ("base", _) => {}
            _ => normalized.push(token),
        }
        i += 1;
    }
    let mut key: String = normalized.concat();
    if has_side {
        key.push(if left { 'l' } else { 'r' });
    }
    key
}

fn child_ordinal(skeleton: &Skeleton, parent: u16, child: u16) -> Option<u8> {
    skeleton
        .children_of(parent)
        .iter()
        .position(|&c| c == child)
        .map(|i| i as u8)
}
fn nth_child(skeleton: &Skeleton, parent: u16, ordinal: u8) -> u16 {
    skeleton
        .children_of(parent)
        .get(ordinal as usize)
        .copied()
        .unwrap_or(K_INVALID_BONE)
}

#[derive(Clone, Copy, Debug)]
struct Entry {
    source: u16,
    target: u16,
    weight: f32,
}
#[derive(Clone, Copy, Debug)]
struct FootEntry {
    source: u16,
    target: u16,
}

#[derive(Clone, Debug, Default)]
pub struct RetargetMap {
    entries: Vec<Entry>,
    feet: Vec<FootEntry>,
    report: RetargetBuildReport,
    stats: RetargetLodStats,
    source_hash: u32,
    target_hash: u32,
}
impl RetargetMap {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn build(
        &mut self,
        source: &Skeleton,
        target: &Skeleton,
        pairs: &[RetargetBonePair],
    ) -> bool {
        self.clear();
        self.source_hash = crate::controlrig::rig_skeleton_fingerprint(source);
        self.target_hash = crate::controlrig::rig_skeleton_fingerprint(target);
        self.report.rest_height_scale = compute_rest_height_scale(source, target);
        for pair in pairs {
            let s = source.find_bone(pair.source_name);
            let t = target.find_bone(pair.target_name);
            if s == K_INVALID_BONE || t == K_INVALID_BONE {
                continue;
            }
            if self.entries.iter().any(|e| e.source == s || e.target == t) {
                continue;
            }
            self.entries.push(Entry {
                source: s,
                target: t,
                weight: pair.weight,
            });
        }
        self.report.mapped = self.entries.len();
        self.report.unmapped = source.bone_count() - self.entries.len();
        !self.entries.is_empty()
    }
    pub fn build_by_name(&mut self, source: &Skeleton, target: &Skeleton) -> bool {
        self.clear();
        self.source_hash = crate::controlrig::rig_skeleton_fingerprint(source);
        self.target_hash = crate::controlrig::rig_skeleton_fingerprint(target);
        self.report.rest_height_scale = compute_rest_height_scale(source, target);
        for s in 0..source.bone_count() as u16 {
            let hash = source.bones[s as usize].name_hash;
            let t = target.find_bone(hash);
            if t == K_INVALID_BONE {
                continue;
            }
            if self.entries.iter().any(|e| e.target == t) {
                continue;
            }
            self.entries.push(Entry {
                source: s,
                target: t,
                weight: 1.0,
            });
            self.report.exact_name += 1;
        }
        self.report.mapped = self.entries.len();
        self.report.unmapped = source.bone_count() - self.entries.len();
        !self.entries.is_empty()
    }
    pub fn build_normalized(&mut self, source: &Skeleton, target: &Skeleton) -> bool {
        self.clear();
        self.source_hash = crate::controlrig::rig_skeleton_fingerprint(source);
        self.target_hash = crate::controlrig::rig_skeleton_fingerprint(target);
        self.report.rest_height_scale = compute_rest_height_scale(source, target);
        let bone_count = source.bone_count();
        let mut source_to_target = vec![K_INVALID_BONE; bone_count];
        let mut target_used = vec![false; target.bone_count()];
        let target_keys: Vec<(String, u16)> = (0..target.bone_count() as u16)
            .filter_map(|i| {
                let key = folded_bone_name(target.bone_name(i));
                if key.is_empty() { None } else { Some((key, i)) }
            })
            .collect();
        // Pass 1: exact hash, then folded name.
        for s in 0..bone_count as u16 {
            let mut matched = target.find_bone(source.bones[s as usize].name_hash);
            if matched != K_INVALID_BONE && target_used[matched as usize] {
                matched = K_INVALID_BONE;
            }
            if matched != K_INVALID_BONE {
                source_to_target[s as usize] = matched;
                target_used[matched as usize] = true;
                self.report.exact_name += 1;
                continue;
            }
            let key = folded_bone_name(source.bone_name(s));
            if key.is_empty() {
                continue;
            }
            for (cand_key, cand) in &target_keys {
                if *cand_key == key && !target_used[*cand as usize] {
                    source_to_target[s as usize] = *cand;
                    target_used[*cand as usize] = true;
                    self.report.normalized_name += 1;
                    break;
                }
            }
        }
        // Pass 2: hierarchy fallback by sibling ordinal.
        for s in 0..bone_count as u16 {
            if source_to_target[s as usize] != K_INVALID_BONE {
                continue;
            }
            let source_parent = source.bones[s as usize].parent;
            if source_parent == K_INVALID_BONE {
                continue;
            }
            let target_parent = source_to_target[source_parent as usize];
            if target_parent == K_INVALID_BONE {
                continue;
            }
            let Some(ordinal) = child_ordinal(source, source_parent, s) else {
                continue;
            };
            let children = target.children_of(target_parent);
            let mut unused = 0u32;
            let mut only_unused = K_INVALID_BONE;
            for c in &children {
                if !target_used[*c as usize] {
                    unused += 1;
                    only_unused = *c;
                }
            }
            let mut candidate = nth_child(target, target_parent, ordinal);
            let candidate_ok = candidate != K_INVALID_BONE && !target_used[candidate as usize];
            if !candidate_ok {
                if unused != 1 || only_unused == K_INVALID_BONE {
                    continue;
                }
                candidate = only_unused;
            }
            if target.children_of(target_parent).len() == source.children_of(source_parent).len()
                || unused == 1
            {
                source_to_target[s as usize] = candidate;
                target_used[candidate as usize] = true;
                self.report.hierarchy_fallback += 1;
            }
        }
        // Pass 3: root fallback.
        let (sr, tr) = (source.root(), target.root());
        if sr != K_INVALID_BONE
            && tr != K_INVALID_BONE
            && source_to_target[sr as usize] == K_INVALID_BONE
            && !target_used[tr as usize]
        {
            source_to_target[sr as usize] = tr;
            target_used[tr as usize] = true;
            self.report.hierarchy_fallback += 1;
        }
        for s in 0..bone_count as u16 {
            let t = source_to_target[s as usize];
            if t != K_INVALID_BONE {
                self.entries.push(Entry {
                    source: s,
                    target: t,
                    weight: 1.0,
                });
            }
        }
        self.report.mapped = self.entries.len();
        self.report.unmapped = bone_count - self.entries.len();
        !self.entries.is_empty()
    }
    pub fn clear(&mut self) {
        self.entries.clear();
        self.feet.clear();
        self.report = RetargetBuildReport::default();
        self.stats = RetargetLodStats::default();
        self.source_hash = 0;
        self.target_hash = 0;
    }
    pub fn add_foot_contact(
        &mut self,
        source: &Skeleton,
        target: &Skeleton,
        source_foot: &str,
        target_foot: &str,
    ) -> bool {
        if self.source_hash == 0 || self.target_hash == 0 {
            return false;
        }
        let s = source.find_bone(hash_name(source_foot));
        let t = target.find_bone(hash_name(target_foot));
        if s == K_INVALID_BONE || t == K_INVALID_BONE {
            return false;
        }
        self.feet.push(FootEntry {
            source: s,
            target: t,
        });
        true
    }
    pub fn mapping_count(&self) -> usize {
        self.entries.len()
    }
    pub fn foot_count(&self) -> usize {
        self.feet.len()
    }
    pub fn build_report(&self) -> &RetargetBuildReport {
        &self.report
    }
    pub fn lod_stats(&self) -> RetargetLodStats {
        self.stats
    }
    pub fn rest_height_scale(&self) -> f32 {
        self.report.rest_height_scale
    }
    pub fn compatible(&self, source: &Skeleton, target: &Skeleton) -> bool {
        !self.entries.is_empty()
            && self.source_hash == crate::controlrig::rig_skeleton_fingerprint(source)
            && self.target_hash == crate::controlrig::rig_skeleton_fingerprint(target)
    }
    pub fn source_fingerprint(&self) -> u32 {
        self.source_hash
    }
    pub fn target_fingerprint(&self) -> u32 {
        self.target_hash
    }

    pub fn apply(
        &mut self,
        source_pose: &Pose,
        source: &Skeleton,
        target_pose: &mut Pose,
        target: &Skeleton,
        options: &RetargetOptions,
        source_foot_contact: &[u8],
    ) -> bool {
        self.stats = RetargetLodStats::default();
        if self.entries.is_empty()
            || source_pose.local.len() < source.bone_count()
            || !self.compatible(source, target)
        {
            if options.respect_source_lod {
                target_pose.reset_to_bind(target);
            }
            return false;
        }
        target_pose.reset_to_bind(target);
        if !source_pose.is_finite() {
            return false;
        }
        let height_scale = safe_scale(options.height_scale)
            * (if options.bind_pose_height_scale {
                self.report.rest_height_scale
            } else {
                1.0
            });
        let motion_scale = safe_scale(options.root_motion_scale);
        for entry in self.entries.clone() {
            if options.respect_source_lod
                && !source_bone_evaluable(source_pose, source, entry.source)
            {
                self.stats.skipped_entries += 1;
                continue;
            }
            let weight = entry.weight.clamp(0.0, 1.0);
            if weight <= 0.0 {
                continue;
            }
            let source_local = source_pose.local[entry.source as usize];
            let source_bind = source.bones[entry.source as usize].bind_local;
            let target_bind = target.bones[entry.target as usize].bind_local;
            if !source_local.is_finite() || !source_bind.is_finite() || !target_bind.is_finite() {
                continue;
            }
            let delta = (source_local.rotation * source_bind.rotation.conjugate()).normalized();
            let desired = (delta * target_bind.rotation).normalized();
            target_pose.local[entry.target as usize].rotation =
                Quat::slerp(target_bind.rotation, desired, weight).normalized();
            if options.copy_bone_translation {
                let source_delta = source_local.position - source_bind.position;
                let rest_delta =
                    (target_bind.rotation * source_bind.rotation.conjugate()).normalized();
                let target_delta = rest_delta.rotate(source_delta)
                    * bind_translation_ratio(source_bind.position, target_bind.position);
                let desired_position = target_bind.position + target_delta;
                let blended =
                    target_bind.position + (desired_position - target_bind.position) * weight;
                if blended.is_finite() {
                    target_pose.local[entry.target as usize].position = blended;
                }
            }
        }
        let source_root = if options.source_root_name != 0 {
            source.find_bone(options.source_root_name)
        } else {
            source.root()
        };
        let target_root = if options.target_root_name != 0 {
            target.find_bone(options.target_root_name)
        } else {
            target.root()
        };
        let source_hips = hips_bone(source, options.source_hips_name);
        let target_hips = hips_bone(target, options.target_hips_name);
        if options.copy_root_translation
            && source_root != K_INVALID_BONE
            && target_root != K_INVALID_BONE
        {
            if options.respect_source_lod
                && !source_bone_evaluable(source_pose, source, source_root)
            {
                self.stats.skipped_roots += 1;
            } else {
                let delta = source_pose.local[source_root as usize].position
                    - source.bones[source_root as usize].bind_local.position;
                target_pose.local[target_root as usize].position =
                    target.bones[target_root as usize].bind_local.position
                        + retarget_local_delta(
                            source,
                            target,
                            source.bones[source_root as usize].parent,
                            target.bones[target_root as usize].parent,
                            delta,
                            height_scale,
                            motion_scale,
                        );
            }
        }
        if options.copy_hips_translation
            && source_hips != K_INVALID_BONE
            && target_hips != K_INVALID_BONE
        {
            if options.respect_source_lod
                && !source_bone_evaluable(source_pose, source, source_hips)
            {
                self.stats.skipped_roots += 1;
            } else {
                let delta = source_pose.local[source_hips as usize].position
                    - source.bones[source_hips as usize].bind_local.position;
                target_pose.local[target_hips as usize].position =
                    target.bones[target_hips as usize].bind_local.position
                        + retarget_local_delta(
                            source,
                            target,
                            source.bones[source_hips as usize].parent,
                            target.bones[target_hips as usize].parent,
                            delta,
                            height_scale,
                            motion_scale,
                        );
            }
        }
        if options.preserve_foot_contact && target_root != K_INVALID_BONE {
            let mut correction_sum = 0.0f32;
            let mut contact_count = 0u32;
            let contact_height = if options.contact_height.is_finite() {
                options.contact_height
            } else {
                0.0
            };
            for (index, foot) in self.feet.clone().iter().enumerate() {
                if (foot.source as usize) >= source.bone_count()
                    || (foot.target as usize) >= target.bone_count()
                {
                    continue;
                }
                if options.respect_source_lod
                    && !source_bone_evaluable(source_pose, source, foot.source)
                {
                    continue;
                }
                let source_height =
                    matrix_position(&rig_global(source_pose, source, foot.source)).y;
                if !source_height.is_finite() {
                    continue;
                }
                let contact = source_foot_contact
                    .get(index)
                    .map(|&c| c != 0)
                    .unwrap_or(source_height <= contact_height);
                if !contact {
                    continue;
                }
                let target_height =
                    matrix_position(&rig_global(target_pose, target, foot.target)).y;
                if !target_height.is_finite() {
                    continue;
                }
                self.stats.contacts_used += 1;
                correction_sum += source_height * height_scale - target_height;
                contact_count += 1;
            }
            if contact_count > 0 && correction_sum.is_finite() {
                let correction = correction_sum / contact_count as f32;
                let mut offset = Vec3::new(0.0, correction, 0.0);
                let contact_parent = target.bones[target_root as usize].parent;
                if contact_parent != K_INVALID_BONE {
                    let parent_rotation =
                        matrix_rotation(&rig_global(target_pose, target, contact_parent));
                    offset = parent_rotation.inverse().rotate(offset);
                }
                let new_pos = target_pose.local[target_root as usize].position + offset;
                if new_pos.is_finite() {
                    target_pose.local[target_root as usize].position = new_pos;
                }
            }
        }
        if !target_pose.is_finite() {
            target_pose.reset_to_bind(target);
            return false;
        }
        true
    }
}

fn rig_global(pose: &Pose, skeleton: &Skeleton, bone: u16) -> Mat4 {
    crate::controlrig::rig_global_matrix(pose, skeleton, bone)
}

// ---- IK retargeter ----
#[derive(Clone, Copy, Debug, Default)]
pub struct IkRetargetChainPair {
    pub source_start: u32,
    pub source_end: u32,
    pub target_start: u32,
    pub target_end: u32,
    pub weight: f32,
    pub extension: f32,
    pub static_offset: Vec3,
}
impl IkRetargetChainPair {
    pub fn new(source_start: &str, source_end: &str, target_start: &str, target_end: &str) -> Self {
        Self {
            source_start: hash_name(source_start),
            source_end: hash_name(source_end),
            target_start: hash_name(target_start),
            target_end: hash_name(target_end),
            weight: 1.0,
            extension: 1.0,
            static_offset: Vec3::zero(),
        }
    }
}
#[derive(Clone, Copy, Debug)]
pub struct IkRetargetOptions {
    pub enable_ik: bool,
    pub vertical_scale: f32,
}
impl Default for IkRetargetOptions {
    fn default() -> Self {
        Self {
            enable_ik: true,
            vertical_scale: 1.0,
        }
    }
}
#[derive(Clone, Copy, Debug)]
pub struct IkBlendToSourceBodyPointsConfig {
    pub blend_to_source_body_points: bool,
    pub blend_alpha: f32,
    pub rotation_alpha: f32,
    pub source_body_centre: Vec3,
    pub target_body_centre: Vec3,
}
impl Default for IkBlendToSourceBodyPointsConfig {
    fn default() -> Self {
        Self {
            blend_to_source_body_points: false,
            blend_alpha: 1.0,
            rotation_alpha: 1.0,
            source_body_centre: Vec3::zero(),
            target_body_centre: Vec3::zero(),
        }
    }
}
#[derive(Clone, Copy, Debug)]
pub struct IkPoleVectorStretchFixConfig {
    pub pole_vector_stretch_fix: bool,
    pub stretch_fade_start: f32,
    pub stretch_fade_end: f32,
    pub fade_start_angle_deg: f32,
    pub fade_end_angle_deg: f32,
}
impl Default for IkPoleVectorStretchFixConfig {
    fn default() -> Self {
        Self {
            pole_vector_stretch_fix: false,
            stretch_fade_start: 0.9,
            stretch_fade_end: 1.2,
            fade_start_angle_deg: 90.0,
            fade_end_angle_deg: 165.0,
        }
    }
}
#[derive(Clone, Copy, Debug, Default)]
pub struct IkPoleVectorBody {
    pub position: Vec3,
    pub weight: f32,
}

#[derive(Clone, Debug)]
struct ResolvedChain {
    source: Vec<u16>,
    target: Vec<u16>,
    weight: f32,
    extension: f32,
    static_offset: Vec3,
    initial_source_length: f32,
    initial_target_length: f32,
    initial_source_end_rotation: Quat,
    initial_target_end_rotation: Quat,
}

fn chain_length(skeleton: &Skeleton, chain: &[u16]) -> f32 {
    let mut total = 0.0;
    for w in chain.windows(2) {
        total += matrix_position(&skeleton.bind_global[w[0] as usize])
            .distance(matrix_position(&skeleton.bind_global[w[1] as usize]));
    }
    total
}

#[derive(Clone, Debug, Default)]
pub struct IkRetargeter {
    base: RetargetMap,
    chains: Vec<ResolvedChain>,
    source_hash: u32,
    target_hash: u32,
    skipped_chains: usize,
    blend_config: IkBlendToSourceBodyPointsConfig,
    pole_config: IkPoleVectorStretchFixConfig,
    pole_bodies: Vec<IkPoleVectorBody>,
    ref_delta_operand_order: bool,
}
impl IkRetargeter {
    pub fn new() -> Self {
        Self::default()
    }
    fn resolve_chains(
        &mut self,
        source: &Skeleton,
        target: &Skeleton,
        chains: &[IkRetargetChainPair],
    ) {
        for pair in chains {
            let (Some(src_chain), Some(tgt_chain)) = (
                resolve_named_chain(source, pair.source_start, pair.source_end),
                resolve_named_chain(target, pair.target_start, pair.target_end),
            ) else {
                continue;
            };
            if src_chain.len() < 2 || tgt_chain.len() < 2 {
                continue;
            }
            let initial_source_length = chain_length(source, &src_chain);
            let initial_target_length = chain_length(target, &tgt_chain);
            if initial_source_length < 1e-5 || initial_target_length < 1e-5 {
                continue;
            }
            if !pair.extension.is_finite() || !pair.static_offset.is_finite() {
                continue;
            }
            self.chains.push(ResolvedChain {
                initial_source_end_rotation: matrix_rotation(
                    &source.bind_global[*src_chain.last().unwrap() as usize],
                ),
                initial_target_end_rotation: matrix_rotation(
                    &target.bind_global[*tgt_chain.last().unwrap() as usize],
                ),
                weight: if pair.weight.is_finite() {
                    clamp(pair.weight, 0.0, 1.0)
                } else {
                    0.0
                },
                source: src_chain,
                target: tgt_chain,
                extension: pair.extension,
                static_offset: pair.static_offset,
                initial_source_length,
                initial_target_length,
            });
        }
    }
    pub fn build(
        &mut self,
        source: &Skeleton,
        target: &Skeleton,
        pairs: &[RetargetBonePair],
        chains: &[IkRetargetChainPair],
    ) -> bool {
        self.clear();
        if !self.base.build(source, target, pairs) {
            return false;
        }
        self.source_hash = self.base.source_fingerprint();
        self.target_hash = self.base.target_fingerprint();
        self.resolve_chains(source, target, chains);
        !self.chains.is_empty()
    }
    pub fn build_by_name(
        &mut self,
        source: &Skeleton,
        target: &Skeleton,
        chains: &[IkRetargetChainPair],
    ) -> bool {
        self.clear();
        if !self.base.build_by_name(source, target) {
            return false;
        }
        self.source_hash = self.base.source_fingerprint();
        self.target_hash = self.base.target_fingerprint();
        self.resolve_chains(source, target, chains);
        !self.chains.is_empty()
    }
    pub fn build_normalized(
        &mut self,
        source: &Skeleton,
        target: &Skeleton,
        chains: &[IkRetargetChainPair],
    ) -> bool {
        self.clear();
        if !self.base.build_normalized(source, target) {
            return false;
        }
        self.source_hash = self.base.source_fingerprint();
        self.target_hash = self.base.target_fingerprint();
        self.resolve_chains(source, target, chains);
        !self.chains.is_empty()
    }
    pub fn clear(&mut self) {
        self.base.clear();
        self.chains.clear();
        self.skipped_chains = 0;
        self.source_hash = 0;
        self.target_hash = 0;
    }
    pub fn chain_count(&self) -> usize {
        self.chains.len()
    }
    pub fn lod_stats(&self) -> RetargetLodStats {
        let mut s = self.base.lod_stats();
        s.skipped_chains = self.skipped_chains;
        s
    }
    pub fn base_map(&self) -> &RetargetMap {
        &self.base
    }
    pub fn base_map_mut(&mut self) -> &mut RetargetMap {
        &mut self.base
    }
    pub fn compatible(&self, source: &Skeleton, target: &Skeleton) -> bool {
        !self.chains.is_empty()
            && self.source_hash != 0
            && self.target_hash != 0
            && self.base.compatible(source, target)
    }
    pub fn set_blend_to_source_body_points_config(&mut self, cfg: IkBlendToSourceBodyPointsConfig) {
        self.blend_config = cfg;
    }
    pub fn blend_to_source_body_points_config(&self) -> &IkBlendToSourceBodyPointsConfig {
        &self.blend_config
    }
    pub fn set_pole_vector_stretch_fix_config(&mut self, cfg: IkPoleVectorStretchFixConfig) {
        self.pole_config = cfg;
    }
    pub fn pole_vector_stretch_fix_config(&self) -> &IkPoleVectorStretchFixConfig {
        &self.pole_config
    }
    pub fn set_pole_vector_bodies(&mut self, bodies: &[IkPoleVectorBody]) {
        self.pole_bodies = bodies.to_vec();
    }
    pub fn clear_pole_vector_bodies(&mut self) {
        self.pole_bodies.clear();
    }
    pub fn pole_vector_bodies(&self) -> &[IkPoleVectorBody] {
        &self.pole_bodies
    }
    pub fn chain_source_rest_reach(&self, index: usize) -> f32 {
        self.chains
            .get(index)
            .map(|c| c.initial_source_length)
            .unwrap_or(0.0)
    }
    pub fn chain_target_rest_reach(&self, index: usize) -> f32 {
        self.chains
            .get(index)
            .map(|c| c.initial_target_length)
            .unwrap_or(0.0)
    }
    pub fn set_ref_delta_operand_order(&mut self, enabled: bool) {
        self.ref_delta_operand_order = enabled;
    }
    pub fn ref_delta_operand_order(&self) -> bool {
        self.ref_delta_operand_order
    }

    pub fn apply(
        &mut self,
        source_pose: &Pose,
        source: &Skeleton,
        target_pose: &mut Pose,
        target: &Skeleton,
        options: &RetargetOptions,
        ik_options: &IkRetargetOptions,
        source_foot_contact: &[u8],
    ) -> bool {
        self.skipped_chains = 0;
        if !self.compatible(source, target) {
            return false;
        }
        if !self.base.apply(
            source_pose,
            source,
            target_pose,
            target,
            options,
            source_foot_contact,
        ) {
            return false;
        }
        if !ik_options.enable_ik || self.chains.is_empty() {
            return true;
        }
        if !ik_options.vertical_scale.is_finite() {
            target_pose.reset_to_bind(target);
            return false;
        }
        let bone_count = source.bone_count();
        let mut source_globals = vec![Mat4::identity(); bone_count];
        compose_global(source_pose, source, &mut source_globals);
        let chains = self.chains.clone();
        for chain in &chains {
            if chain.weight <= 0.0 {
                continue;
            }
            if options.respect_source_lod {
                let evaluable = chain
                    .source
                    .iter()
                    .all(|&b| source_bone_evaluable(source_pose, source, b));
                if !evaluable {
                    self.skipped_chains += 1;
                    continue;
                }
            }
            let target_count = target.bone_count();
            let mut target_globals = vec![Mat4::identity(); target_count];
            compose_global(target_pose, target, &mut target_globals);
            let source_start = chain.source[0];
            let source_end = *chain.source.last().unwrap();
            let target_start = chain.target[0];
            let target_end = *chain.target.last().unwrap();
            let source_start_position = matrix_position(&source_globals[source_start as usize]);
            let source_end_position = matrix_position(&source_globals[source_end as usize]);
            let source_vector = source_end_position - source_start_position;
            let source_length = source_vector.length();
            if source_length < 1e-5 {
                continue;
            }
            let direction = source_vector / source_length;
            let normalized_length = source_length / chain.initial_source_length;
            let target_start_position = matrix_position(&target_globals[target_start as usize]);
            let mut goal = target_start_position
                + direction * (chain.initial_target_length * normalized_length * chain.extension)
                + chain.static_offset;
            goal.y *= ik_options.vertical_scale;
            if !goal.is_finite() {
                continue;
            }
            let source_end_rotation = matrix_rotation(&source_globals[source_end as usize]);
            let source_delta = if self.ref_delta_operand_order {
                (chain.initial_source_end_rotation.inverse() * source_end_rotation).normalized()
            } else {
                (source_end_rotation * chain.initial_source_end_rotation.inverse()).normalized()
            };
            let mut goal_rotation = (source_delta * chain.initial_target_end_rotation).normalized();
            let mut applied_pole_twist = 0.0f32;
            let mut pole_twist_axis = Vec3::unit_y();

            let body_points = self.blend_config;
            if body_points.blend_to_source_body_points
                && body_points.source_body_centre.is_finite()
                && body_points.target_body_centre.is_finite()
                && body_points.blend_alpha.is_finite()
                && body_points.rotation_alpha.is_finite()
            {
                let blend_alpha = chain.weight * body_points.blend_alpha;
                if blend_alpha > 1e-6 {
                    let previous_goal = goal;
                    let previous_rotation = goal_rotation;
                    let rotation_alpha = blend_alpha * body_points.rotation_alpha;
                    if rotation_alpha > 1e-6 && source_end_rotation.is_finite() {
                        let source_goal_rotation =
                            (source_delta * chain.initial_target_end_rotation).normalized();
                        if source_goal_rotation.is_finite() {
                            goal_rotation = lerp_normalized(
                                goal_rotation,
                                source_goal_rotation,
                                rotation_alpha,
                            );
                        }
                    }
                    if goal_rotation.is_finite() {
                        let source_body_point = source_end_position
                            + source_end_rotation.rotate(body_points.source_body_centre);
                        let desired_goal_position = source_body_point
                            - goal_rotation.rotate(body_points.target_body_centre);
                        if source_body_point.is_finite() && desired_goal_position.is_finite() {
                            goal = lerp_vec3(goal, desired_goal_position, blend_alpha);
                        }
                    }
                    if !goal.is_finite() || !goal_rotation.is_finite() {
                        goal = previous_goal;
                        goal_rotation = previous_rotation;
                    }
                }
            }

            if chain.target.len() == 3 {
                let source_mid = chain.source[1];
                let source_mid_position = matrix_position(&source_globals[source_mid as usize]);
                let mid_offset = source_mid_position - source_start_position;
                let mut bend = mid_offset - direction * mid_offset.dot(direction);
                if bend.length_squared() < 1e-10 {
                    let target_mid_position =
                        matrix_position(&target_globals[chain.target[1] as usize]);
                    let target_offset = target_mid_position - target_start_position;
                    bend = target_offset - direction * target_offset.dot(direction);
                }
                let pole = goal
                    + if bend.length_squared() > 1e-10 {
                        bend.normalized()
                    } else {
                        Vec3::unit_y()
                    };
                let mut settings = TwoBoneIkSettings {
                    target: goal,
                    pole,
                    alpha: chain.weight,
                    ..Default::default()
                };
                let pole_fix = self.pole_config;
                if pole_fix.pole_vector_stretch_fix && !self.pole_bodies.is_empty() {
                    let mut stretch_fade = 0.0f32;
                    if chain.initial_source_length > 1e-6 && chain.initial_target_length > 1e-6 {
                        let ratio =
                            pole_vector_stretch_ratio(source_length, chain.initial_source_length);
                        stretch_fade = pole_vector_stretch_fade(
                            ratio,
                            pole_fix.stretch_fade_start,
                            pole_fix.stretch_fade_end,
                        );
                    }
                    if stretch_fade > 1e-6 {
                        let solve_to_goal = goal - target_start_position;
                        let axis_length = solve_to_goal.length();
                        let target_mid_position =
                            matrix_position(&target_globals[chain.target[1] as usize]);
                        let mid_offset = target_mid_position - target_start_position;
                        if axis_length > 1e-6 && mid_offset.length_squared() > 1e-10 {
                            let axis = solve_to_goal / axis_length;
                            let mut current_bend = mid_offset - axis * mid_offset.dot(axis);
                            if current_bend.length_squared() > 1e-10 {
                                current_bend = current_bend.normalized();
                                let mut contributions: Vec<PoleVectorAngleContribution> =
                                    Vec::new();
                                for body in &self.pole_bodies {
                                    let pole_offset = body.position - target_start_position;
                                    let pole_direction = pole_offset - axis * pole_offset.dot(axis);
                                    if pole_direction.length_squared() <= 1e-10 {
                                        continue;
                                    }
                                    let pole_direction = pole_direction.normalized();
                                    let cosine = current_bend.dot(pole_direction).clamp(-1.0, 1.0);
                                    let angle =
                                        current_bend.cross(pole_direction).dot(axis).atan2(cosine);
                                    if angle.is_finite() {
                                        contributions.push(PoleVectorAngleContribution {
                                            angle_rad: angle,
                                            weight: body.weight,
                                        });
                                    }
                                }
                                let twist = pole_vector_blend_twist(
                                    &contributions,
                                    stretch_fade,
                                    pole_fix.fade_start_angle_deg,
                                    pole_fix.fade_end_angle_deg,
                                );
                                if twist.is_finite() {
                                    settings.twist = twist;
                                    applied_pole_twist = twist;
                                    pole_twist_axis = axis;
                                }
                            }
                        }
                    }
                }
                if !solve_two_bone_settings(
                    target_pose,
                    target,
                    target_start,
                    chain.target[1],
                    chain.target[2],
                    &settings,
                ) {
                    continue;
                }
            } else {
                let settings = ChainIkSettings {
                    target: goal,
                    alpha: chain.weight,
                    max_iterations: 16,
                    tolerance: 1e-3,
                    ..Default::default()
                };
                if !solve_fabrik(target_pose, target, target_start, target_end, &settings) {
                    continue;
                }
            }

            compose_global(target_pose, target, &mut target_globals);
            let current_end_rotation = matrix_rotation(&target_globals[target_end as usize]);
            let mut transfer_rotation = goal_rotation;
            if applied_pole_twist.abs() > 1e-6 {
                transfer_rotation = (Quat::from_axis_angle(pole_twist_axis, applied_pole_twist)
                    * goal_rotation)
                    .normalized();
            }
            let desired_end_rotation =
                Quat::slerp(current_end_rotation, transfer_rotation, chain.weight).normalized();
            let parent = target.bones[target_end as usize].parent;
            let parent_rotation = if parent == K_INVALID_BONE {
                Quat::identity()
            } else {
                matrix_rotation(&target_globals[parent as usize])
            };
            target_pose.local[target_end as usize].rotation =
                (parent_rotation.inverse() * desired_end_rotation).normalized();
        }
        if !target_pose.is_finite() {
            target_pose.reset_to_bind(target);
            return false;
        }
        true
    }
}

fn resolve_named_chain(skeleton: &Skeleton, start_hash: u32, end_hash: u32) -> Option<Vec<u16>> {
    let start = skeleton.find_bone(start_hash);
    let end = skeleton.find_bone(end_hash);
    if start == K_INVALID_BONE || end == K_INVALID_BONE {
        return None;
    }
    crate::ik::build_ik_chain(skeleton, start, end)
}

pub fn retarget_time(normalized: f32, duration: f32, loop_: bool) -> f32 {
    if !duration.is_finite() || !(duration > 0.0) {
        return 0.0;
    }
    let clamped = if normalized.is_nan() {
        0.0
    } else {
        normalized.clamp(0.0, 1.0)
    };
    let time = clamped * duration;
    if loop_ && clamped >= 1.0 {
        0.0
    } else {
        time.min(duration)
    }
}

pub fn retarget_sample_clip(
    source_clip: &crate::skeleton::Clip,
    source: &Skeleton,
    normalized_time: f32,
    target: &Skeleton,
    map: &mut RetargetMap,
    options: &RetargetOptions,
    target_pose: &mut Pose,
    source_foot_contact: &[u8],
) -> bool {
    let mut sampled = Pose::from_bind(source);
    let time = retarget_time(normalized_time, source_clip.duration, source_clip.loop_);
    crate::sampler::sample_clip(source_clip, time, &mut sampled);
    map.apply(
        &sampled,
        source,
        target_pose,
        target,
        options,
        source_foot_contact,
    )
}
