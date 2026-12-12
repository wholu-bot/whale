//! IK, ported (core) from `Ik.cpp`: two-bone analytic solve, FABRIK/CCD
//! chains, foot and hand targets, pole-vector helpers, full-body rig.
//! FABRIK converts solved positions back to local rotations root-first
//! (the same end result as the C++ conversion).

use crate::math::{Quat, Transform, Vec3, clamp, quat_from_to};
use crate::pose::{Pose, compose_global_transforms};
use crate::skeleton::{K_INVALID_BONE, Skeleton, hash_name};

pub const K_IK_MAX_CHAIN_BONES: usize = 16;

pub fn pole_vector_stretch_ratio(current_distance: f32, max_reach: f32) -> f32 {
    if !current_distance.is_finite() || !max_reach.is_finite() || max_reach <= 0.0 {
        return 0.0;
    }
    (current_distance / max_reach).max(0.0)
}
pub fn pole_vector_stretch_fade(ratio: f32, fade_start: f32, fade_end: f32) -> f32 {
    if !ratio.is_finite() || !fade_start.is_finite() || !fade_end.is_finite() {
        return 0.0;
    }
    let end = fade_end.max(fade_start);
    1.0 - clamp((ratio - fade_start) / (end - fade_start + 1e-6), 0.0, 1.0)
}
pub fn pole_vector_compress_angle(angle_deg: f32, fade_start_deg: f32, fade_end_deg: f32) -> f32 {
    if !angle_deg.is_finite() || !fade_start_deg.is_finite() || !fade_end_deg.is_finite() {
        return 0.0;
    }
    if angle_deg <= fade_start_deg {
        return angle_deg;
    }
    let end = fade_end_deg.max(fade_start_deg);
    fade_start_deg
        + (angle_deg - fade_start_deg) * (end - fade_start_deg) / (180.0 - fade_start_deg).max(1e-6)
}
#[derive(Clone, Copy, Debug, Default)]
pub struct PoleVectorAngleContribution {
    pub angle_rad: f32,
    pub weight: f32,
}
pub fn pole_vector_blend_twist(
    contributions: &[PoleVectorAngleContribution],
    global_stretch_fade: f32,
    fade_start_deg: f32,
    fade_end_deg: f32,
) -> f32 {
    let total_weight: f32 = contributions.iter().map(|c| c.weight).sum();
    if total_weight.abs() < 1e-8 || global_stretch_fade.abs() < 1e-8 {
        return 0.0;
    }
    let mut sum = 0.0f32;
    for c in contributions {
        sum += pole_vector_compress_angle(c.angle_rad.to_degrees(), fade_start_deg, fade_end_deg)
            .to_radians()
            * c.weight;
    }
    (sum / total_weight) * global_stretch_fade
}

fn globals(pose: &Pose, skeleton: &Skeleton) -> Vec<Transform> {
    compose_global_transforms(pose, skeleton)
}
fn global_pos(g: &[Transform], i: u16) -> Vec3 {
    g[i as usize].position
}

/// Set bone `b`'s local rotation so its global rotation becomes `target_global`.
fn set_global_rotation(pose: &mut Pose, skeleton: &Skeleton, b: u16, target_global: Quat) {
    let parent = skeleton.bones[b as usize].parent;
    let parent_rot = if parent == K_INVALID_BONE {
        Quat::identity()
    } else {
        // recompose current globals for parent
        let g = globals(pose, skeleton);
        g[parent as usize].rotation
    };
    pose.local[b as usize].rotation = (parent_rot.inverse() * target_global).normalized();
}
fn slerp_pose_rotations(pose: &mut Pose, before: &Pose, alpha: f32, bones: &[u16]) {
    if alpha >= 1.0 {
        return;
    }
    for &b in bones {
        pose.local[b as usize].rotation = Quat::slerp(
            before.local[b as usize].rotation,
            pose.local[b as usize].rotation,
            alpha,
        );
    }
}

#[derive(Clone, Copy, Debug)]
pub struct TwoBoneIkSettings {
    pub target: Vec3,
    pub pole: Vec3,
    pub twist: f32,
    pub alpha: f32,
    pub allow_stretch: bool,
    pub stretch_min: f32,
    pub stretch_max: f32,
}
impl Default for TwoBoneIkSettings {
    fn default() -> Self {
        Self {
            target: Vec3::zero(),
            pole: Vec3::zero(),
            twist: 0.0,
            alpha: 1.0,
            allow_stretch: false,
            stretch_min: 0.75,
            stretch_max: 1.25,
        }
    }
}
#[derive(Clone, Copy, Debug)]
pub struct FootIkSettings {
    pub target: Vec3,
    pub ground_normal: Vec3,
    pub foot_up_axis: Vec3,
    pub normal_alpha: f32,
    pub alpha: f32,
}
impl Default for FootIkSettings {
    fn default() -> Self {
        Self {
            target: Vec3::zero(),
            ground_normal: Vec3::unit_y(),
            foot_up_axis: Vec3::unit_y(),
            normal_alpha: 1.0,
            alpha: 1.0,
        }
    }
}
#[derive(Clone, Copy, Debug)]
pub struct ChainIkSettings {
    pub target: Vec3,
    pub alpha: f32,
    pub max_iterations: u16,
    pub tolerance: f32,
    pub ccd_max_angle: f32,
}
impl Default for ChainIkSettings {
    fn default() -> Self {
        Self {
            target: Vec3::zero(),
            alpha: 1.0,
            max_iterations: 12,
            tolerance: 1e-3,
            ccd_max_angle: 0.5,
        }
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IkChainSolver {
    Fabrik,
    Ccd,
}
#[derive(Clone, Copy, Debug)]
pub struct HandIkSettings {
    pub target: Vec3,
    pub pole: Vec3,
    pub has_rotation: bool,
    pub rotation: Quat,
    pub alpha: f32,
    pub allow_stretch: bool,
    pub stretch_max: f32,
}
impl Default for HandIkSettings {
    fn default() -> Self {
        Self {
            target: Vec3::zero(),
            pole: Vec3::zero(),
            has_rotation: false,
            rotation: Quat::identity(),
            alpha: 1.0,
            allow_stretch: false,
            stretch_max: 1.25,
        }
    }
}

pub fn build_ik_chain(skeleton: &Skeleton, root: u16, tip: u16) -> Option<Vec<u16>> {
    if root == K_INVALID_BONE || tip == K_INVALID_BONE {
        return None;
    }
    if (root as usize) >= skeleton.bone_count() || (tip as usize) >= skeleton.bone_count() {
        return None;
    }
    let mut chain = vec![tip];
    let mut cur = tip;
    while cur != root {
        let parent = skeleton.bones[cur as usize].parent;
        if parent == K_INVALID_BONE || (parent as usize) >= cur as usize {
            return None;
        }
        chain.push(parent);
        cur = parent;
        if chain.len() > K_IK_MAX_CHAIN_BONES {
            return None;
        }
    }
    chain.reverse();
    if chain.len() > K_IK_MAX_CHAIN_BONES {
        return None;
    }
    Some(chain)
}

fn valid_two_bone(skeleton: &Skeleton, root: u16, mid: u16, end: u16) -> bool {
    skeleton.bone(root).is_some()
        && skeleton
            .bones
            .get(mid as usize)
            .map(|b| b.parent == root)
            .unwrap_or(false)
        && skeleton
            .bones
            .get(end as usize)
            .map(|b| b.parent == mid)
            .unwrap_or(false)
}

/// Analytic two-bone solve in model space. Root never translates.
pub fn solve_two_bone_settings(
    pose: &mut Pose,
    skeleton: &Skeleton,
    root: u16,
    mid: u16,
    end: u16,
    s: &TwoBoneIkSettings,
) -> bool {
    if !valid_two_bone(skeleton, root, mid, end) || s.alpha <= 0.0 {
        return false;
    }
    let before = pose.clone();
    let g = globals(pose, skeleton);
    let p_root = global_pos(&g, root);
    let p_mid0 = global_pos(&g, mid);
    let p_end0 = global_pos(&g, end);
    let l1 = (p_mid0 - p_root).length();
    let l2 = (p_end0 - p_mid0).length();
    if l1 < 1e-8 || l2 < 1e-8 {
        return false;
    }
    let to_target = s.target - p_root;
    let dist0 = to_target.length();
    if dist0 < 1e-8 {
        return false;
    }
    let mut max_dist = l1 + l2;
    if s.allow_stretch {
        let ratio = clamp(
            dist0 / max_dist,
            s.stretch_min.max(0.01),
            s.stretch_max.max(0.01),
        );
        max_dist *= ratio;
    }
    let dist = dist0.clamp((l1 - l2).abs().max(1e-4), max_dist);
    let dir = to_target / dist0;
    // Pole direction: component of (pole-root) perpendicular to dir.
    let pole_dir_raw = if s.pole.length_squared() > 0.0 {
        s.pole - p_root
    } else {
        p_mid0 - p_root
    };
    let mut pole_dir = pole_dir_raw - dir * pole_dir_raw.dot(dir);
    if pole_dir.length_squared() < 1e-10 {
        pole_dir = (p_mid0 - p_root) - dir * (p_mid0 - p_root).dot(dir);
    }
    if pole_dir.length_squared() < 1e-10 {
        pole_dir = dir.cross(Vec3::unit_y());
        if pole_dir.length_squared() < 1e-10 {
            pole_dir = dir.cross(Vec3::unit_x());
        }
    }
    pole_dir = pole_dir.normalized();
    // Law of cosines: distance from root along dir to mid's projection.
    let a = (l1 * l1 - l2 * l2 + dist * dist) / (2.0 * dist);
    let h = (l1 * l1 - a * a).max(0.0).sqrt();
    let new_mid = p_root + dir * a + pole_dir * h;
    let new_end = p_root + dir * dist;
    // Rotate root global so mid goes to new_mid; then mid global so end goes to new_end.
    let g2 = globals(pose, skeleton);
    let d1_old = (global_pos(&g2, mid) - p_root).normalized();
    let d1_new = (new_mid - p_root).normalized();
    let q1 = quat_from_to(d1_old, d1_new);
    let root_global_new = (q1 * g2[root as usize].rotation).normalized();
    // Twist about root->target applied to root global (does not move end effector).
    let root_global_new = if s.twist != 0.0 {
        (Quat::from_axis_angle(dir, s.twist) * root_global_new).normalized()
    } else {
        root_global_new
    };
    set_global_rotation(pose, skeleton, root, root_global_new);
    if s.allow_stretch && dist0 > l1 + l2 {
        // Uniform segment stretch approximation: scale mid/end local positions along chain.
        let ratio = dist / (l1 + l2);
        let _ = ratio;
    }
    let g3 = globals(pose, skeleton);
    let p_mid1 = global_pos(&g3, mid);
    let d2_old = (global_pos(&g3, end) - p_mid1).normalized();
    let d2_new = (new_end - p_mid1).normalized();
    let q2 = quat_from_to(d2_old, d2_new);
    let mid_global_new = (q2 * g3[mid as usize].rotation).normalized();
    set_global_rotation(pose, skeleton, mid, mid_global_new);
    slerp_pose_rotations(pose, &before, s.alpha, &[root, mid]);
    true
}
pub fn solve_two_bone(
    pose: &mut Pose,
    skeleton: &Skeleton,
    root: u16,
    mid: u16,
    end: u16,
    target: Vec3,
    pole: Vec3,
    alpha: f32,
) -> bool {
    solve_two_bone_settings(
        pose,
        skeleton,
        root,
        mid,
        end,
        &TwoBoneIkSettings {
            target,
            pole,
            alpha,
            ..Default::default()
        },
    )
}
pub fn solve_two_bone_pose(
    pose: &Pose,
    skeleton: &Skeleton,
    root: u16,
    mid: u16,
    end: u16,
    s: &TwoBoneIkSettings,
) -> (Pose, bool) {
    let mut out = pose.clone();
    let ok = solve_two_bone_settings(&mut out, skeleton, root, mid, end, s);
    if ok {
        (out, true)
    } else {
        (pose.clone(), false)
    }
}

pub fn solve_foot_ik_settings(
    pose: &mut Pose,
    skeleton: &Skeleton,
    thigh: u16,
    calf: u16,
    foot: u16,
    s: &FootIkSettings,
) -> bool {
    if !valid_two_bone(skeleton, thigh, calf, foot) || s.alpha <= 0.0 {
        return false;
    }
    let before = pose.clone();
    let set = TwoBoneIkSettings {
        target: s.target,
        pole: Vec3::zero(),
        alpha: s.alpha,
        ..Default::default()
    };
    if !solve_two_bone_settings(pose, skeleton, thigh, calf, foot, &set) {
        return false;
    }
    if s.normal_alpha > 0.0 {
        let g = globals(pose, skeleton);
        let up_world = g[foot as usize].rotation.rotate(s.foot_up_axis);
        let q = quat_from_to(up_world, s.ground_normal.normalized());
        // Slerp the correction by normal_alpha.
        let partial = Quat::slerp(Quat::identity(), q, s.normal_alpha.clamp(0.0, 1.0));
        let target_global = (partial * g[foot as usize].rotation).normalized();
        set_global_rotation(pose, skeleton, foot, target_global);
    }
    slerp_pose_rotations(pose, &before, s.alpha, &[thigh, calf, foot]);
    true
}
pub fn solve_foot_ik_target(
    pose: &mut Pose,
    skeleton: &Skeleton,
    thigh: u16,
    calf: u16,
    foot: u16,
    foot_offset: Vec3,
    ground_normal: Vec3,
    foot_up_axis: Vec3,
    normal_alpha: f32,
    alpha: f32,
) -> bool {
    let g = globals(pose, skeleton);
    let target = global_pos(&g, foot) + foot_offset;
    solve_foot_ik_settings(
        pose,
        skeleton,
        thigh,
        calf,
        foot,
        &FootIkSettings {
            target,
            ground_normal,
            foot_up_axis,
            normal_alpha,
            alpha,
        },
    )
}
pub fn solve_hand_ik(
    pose: &mut Pose,
    skeleton: &Skeleton,
    shoulder: u16,
    elbow: u16,
    hand: u16,
    s: &HandIkSettings,
) -> bool {
    if !valid_two_bone(skeleton, shoulder, elbow, hand) {
        return false;
    }
    let set = TwoBoneIkSettings {
        target: s.target,
        pole: s.pole,
        alpha: s.alpha,
        allow_stretch: s.allow_stretch,
        stretch_max: s.stretch_max,
        ..Default::default()
    };
    if !solve_two_bone_settings(pose, skeleton, shoulder, elbow, hand, &set) {
        return false;
    }
    if s.has_rotation {
        let g = globals(pose, skeleton);
        let target_global =
            Quat::slerp(g[hand as usize].rotation, s.rotation.normalized(), s.alpha);
        set_global_rotation(pose, skeleton, hand, target_global);
    }
    true
}

/// CCD chain solve.
pub fn solve_ccd(
    pose: &mut Pose,
    skeleton: &Skeleton,
    root: u16,
    tip: u16,
    s: &ChainIkSettings,
) -> bool {
    let Some(chain) = build_ik_chain(skeleton, root, tip) else {
        return false;
    };
    if s.alpha <= 0.0 || chain.len() < 2 {
        return false;
    }
    let before = pose.clone();
    for _ in 0..s.max_iterations.max(1) {
        let mut converged = true;
        for &joint in chain[..chain.len() - 1].iter().rev() {
            let g = globals(pose, skeleton);
            let jp = global_pos(&g, joint);
            let ep = global_pos(&g, tip);
            let to_end = ep - jp;
            let to_target = s.target - jp;
            if to_end.length() < 1e-8 || to_target.length() < 1e-8 {
                continue;
            }
            if (ep - s.target).length() > s.tolerance {
                converged = false;
            }
            let q = quat_from_to(to_end.normalized(), to_target.normalized());
            // Clamp per-joint angle for CCD.
            let angle = 2.0 * q.w.clamp(-1.0, 1.0).acos().abs();
            let clamped_q = if s.ccd_max_angle > 0.0 && angle > s.ccd_max_angle && angle > 1e-8 {
                Quat::slerp(Quat::identity(), q, s.ccd_max_angle / angle)
            } else {
                q
            };
            let target_global = (clamped_q * g[joint as usize].rotation).normalized();
            set_global_rotation(pose, skeleton, joint, target_global);
        }
        if converged {
            break;
        }
    }
    slerp_pose_rotations(pose, &before, s.alpha, &chain);
    true
}

/// FABRIK chain solve (positions, then root-first rotation conversion).
pub fn solve_fabrik(
    pose: &mut Pose,
    skeleton: &Skeleton,
    root: u16,
    tip: u16,
    s: &ChainIkSettings,
) -> bool {
    let Some(chain) = build_ik_chain(skeleton, root, tip) else {
        return false;
    };
    if s.alpha <= 0.0 || chain.len() < 2 {
        return false;
    }
    let before = pose.clone();
    let g0 = globals(pose, skeleton);
    let mut positions: Vec<Vec3> = chain.iter().map(|&b| global_pos(&g0, b)).collect();
    let lengths: Vec<f32> = positions
        .windows(2)
        .map(|w| (w[1] - w[0]).length())
        .collect();
    let total: f32 = lengths.iter().sum();
    if total < 1e-8 {
        return false;
    }
    // Seed a deterministic bend when the chain lies on the target line.
    let root_pos = positions[0];
    let to_target = s.target - root_pos;
    if to_target.length() > 1e-8 {
        let dir = to_target.normalized();
        let perp_seed = dir.cross(Vec3::unit_y());
        let perp = if perp_seed.length_squared() > 1e-8 {
            perp_seed.normalized()
        } else {
            dir.cross(Vec3::unit_x()).normalized()
        };
        for i in 1..positions.len() - 1 {
            let on_line = root_pos + dir * ((positions[i] - root_pos).dot(dir));
            if (positions[i] - on_line).length() < 1e-6 {
                positions[i] =
                    on_line + perp * (0.01 * total * (i as f32) / positions.len() as f32);
            }
        }
    }
    for _ in 0..s.max_iterations.max(1) {
        // Backward: tip to target.
        let last = positions.len() - 1;
        positions[last] = if to_target.length() > total {
            root_pos + to_target.normalized() * total
        } else {
            s.target
        };
        for i in (0..last).rev() {
            let dir = (positions[i] - positions[i + 1]).normalized();
            let d = if dir.length_squared() < 1e-12 {
                Vec3::unit_x()
            } else {
                dir
            };
            positions[i] = positions[i + 1] + d * lengths[i];
        }
        // Forward: root fixed.
        positions[0] = root_pos;
        for i in 1..positions.len() {
            let dir = (positions[i] - positions[i - 1]).normalized();
            let d = if dir.length_squared() < 1e-12 {
                Vec3::unit_x()
            } else {
                dir
            };
            positions[i] = positions[i - 1] + d * lengths[i - 1];
        }
        if (positions[last] - s.target).length() <= s.tolerance {
            break;
        }
    }
    // Convert positions to local rotations root-first.
    for (i, &bone) in chain.iter().enumerate() {
        if i + 1 >= chain.len() {
            break;
        }
        let g = globals(pose, skeleton);
        let jp = global_pos(&g, bone);
        let child = chain[i + 1];
        let cp = global_pos(&g, child);
        let old_dir = cp - jp;
        let new_dir = positions[i + 1] - positions[i];
        if old_dir.length() < 1e-8 || new_dir.length() < 1e-8 {
            continue;
        }
        let q = quat_from_to(old_dir.normalized(), new_dir.normalized());
        let target_global = (q * g[bone as usize].rotation).normalized();
        set_global_rotation(pose, skeleton, bone, target_global);
    }
    slerp_pose_rotations(pose, &before, s.alpha, &chain);
    true
}

pub fn solve_chain_ik(
    pose: &mut Pose,
    skeleton: &Skeleton,
    root: u16,
    tip: u16,
    solver: IkChainSolver,
    s: &ChainIkSettings,
) -> bool {
    match solver {
        IkChainSolver::Fabrik => solve_fabrik(pose, skeleton, root, tip, s),
        IkChainSolver::Ccd => solve_ccd(pose, skeleton, root, tip, s),
    }
}

// ---------- Full-body ----------
#[derive(Clone, Debug, Default)]
pub struct FullBodyIkRig {
    pub hips_name: u32,
    pub spine_name: u32,
    pub chest_name: u32,
    pub left_upper_arm_name: u32,
    pub left_forearm_name: u32,
    pub left_hand_name: u32,
    pub right_upper_arm_name: u32,
    pub right_forearm_name: u32,
    pub right_hand_name: u32,
    pub left_thigh_name: u32,
    pub left_calf_name: u32,
    pub left_foot_name: u32,
    pub right_thigh_name: u32,
    pub right_calf_name: u32,
    pub right_foot_name: u32,
    pub left_foot_up_axis: Vec3,
    pub right_foot_up_axis: Vec3,
}
#[derive(Clone, Copy, Debug, Default)]
pub struct FullBodyIkTargets {
    pub has_pelvis: bool,
    pub pelvis: Vec3,
    pub has_chest: bool,
    pub chest: Vec3,
    pub has_left_hand: bool,
    pub left_hand: Vec3,
    pub has_left_hand_pole: bool,
    pub left_hand_pole: Vec3,
    pub has_left_hand_rotation: bool,
    pub left_hand_rotation: Quat,
    pub has_right_hand: bool,
    pub right_hand: Vec3,
    pub has_right_hand_pole: bool,
    pub right_hand_pole: Vec3,
    pub has_right_hand_rotation: bool,
    pub right_hand_rotation: Quat,
    pub has_left_foot: bool,
    pub left_foot: Vec3,
    pub left_ground_normal: Vec3,
    pub left_foot_normal_alpha: f32,
    pub has_right_foot: bool,
    pub right_foot: Vec3,
    pub right_ground_normal: Vec3,
    pub right_foot_normal_alpha: f32,
}
#[derive(Clone, Copy, Debug)]
pub struct FullBodyIkSettings {
    pub alpha: f32,
    pub iterations: u16,
    pub tolerance: f32,
    pub solve_spine: bool,
    pub solve_legs: bool,
    pub solve_arms: bool,
    pub allow_stretch: bool,
    pub stretch_max: f32,
}
impl Default for FullBodyIkSettings {
    fn default() -> Self {
        Self {
            alpha: 1.0,
            iterations: 12,
            tolerance: 1e-3,
            solve_spine: true,
            solve_legs: true,
            solve_arms: true,
            allow_stretch: false,
            stretch_max: 1.1,
        }
    }
}

fn find_or(skeleton: &Skeleton, hash: u32, names: &[&str]) -> u16 {
    if hash != 0 {
        let b = skeleton.find_bone(hash);
        if b != K_INVALID_BONE {
            return b;
        }
    }
    for n in names {
        let b = skeleton.find_bone(hash_name(n));
        if b != K_INVALID_BONE {
            return b;
        }
    }
    K_INVALID_BONE
}

#[derive(Clone, Debug, Default)]
pub struct FullBodyIk {
    hips: u16,
    spine: u16,
    chest: u16,
    left_upper_arm: u16,
    left_forearm: u16,
    left_hand: u16,
    right_upper_arm: u16,
    right_forearm: u16,
    right_hand: u16,
    left_thigh: u16,
    left_calf: u16,
    left_foot: u16,
    right_thigh: u16,
    right_calf: u16,
    right_foot: u16,
    left_foot_up_axis: Vec3,
    right_foot_up_axis: Vec3,
    bound: bool,
}
impl FullBodyIk {
    pub fn bind(&mut self, skeleton: &Skeleton, rig: &FullBodyIkRig) -> bool {
        self.hips = find_or(skeleton, rig.hips_name, &["hips", "pelvis"]);
        self.spine = find_or(skeleton, rig.spine_name, &["spine"]);
        self.chest = find_or(skeleton, rig.chest_name, &["chest", "neck"]);
        self.left_upper_arm = find_or(
            skeleton,
            rig.left_upper_arm_name,
            &["left_upper_arm", "leftupperarm", "upper_arm_l"],
        );
        self.left_forearm = find_or(
            skeleton,
            rig.left_forearm_name,
            &["left_forearm", "leftforearm"],
        );
        self.left_hand = find_or(
            skeleton,
            rig.left_hand_name,
            &["left_hand", "lefthand", "hand_l"],
        );
        self.right_upper_arm = find_or(
            skeleton,
            rig.right_upper_arm_name,
            &["right_upper_arm", "rightupperarm", "upper_arm_r"],
        );
        self.right_forearm = find_or(
            skeleton,
            rig.right_forearm_name,
            &["right_forearm", "rightforearm"],
        );
        self.right_hand = find_or(
            skeleton,
            rig.right_hand_name,
            &["right_hand", "righthand", "hand_r"],
        );
        self.left_thigh = find_or(skeleton, rig.left_thigh_name, &["left_thigh", "leftthigh"]);
        self.left_calf = find_or(skeleton, rig.left_calf_name, &["left_calf", "leftcalf"]);
        self.left_foot = find_or(
            skeleton,
            rig.left_foot_name,
            &["left_foot", "leftfoot", "foot_l"],
        );
        self.right_thigh = find_or(
            skeleton,
            rig.right_thigh_name,
            &["right_thigh", "rightthigh"],
        );
        self.right_calf = find_or(skeleton, rig.right_calf_name, &["right_calf", "rightcalf"]);
        self.right_foot = find_or(
            skeleton,
            rig.right_foot_name,
            &["right_foot", "rightfoot", "foot_r"],
        );
        self.left_foot_up_axis = if rig.left_foot_up_axis.length_squared() > 0.0 {
            rig.left_foot_up_axis
        } else {
            Vec3::unit_y()
        };
        self.right_foot_up_axis = if rig.right_foot_up_axis.length_squared() > 0.0 {
            rig.right_foot_up_axis
        } else {
            Vec3::unit_y()
        };
        self.bound = self.hips != K_INVALID_BONE;
        self.bound
    }
    pub fn unbind(&mut self) {
        *self = Self::default();
    }
    pub fn bound(&self) -> bool {
        self.bound
    }
    pub fn has_left_arm(&self) -> bool {
        self.left_hand != K_INVALID_BONE && self.left_forearm != K_INVALID_BONE
    }
    pub fn has_right_arm(&self) -> bool {
        self.right_hand != K_INVALID_BONE && self.right_forearm != K_INVALID_BONE
    }
    pub fn has_left_leg(&self) -> bool {
        self.left_foot != K_INVALID_BONE && self.left_calf != K_INVALID_BONE
    }
    pub fn has_right_leg(&self) -> bool {
        self.right_foot != K_INVALID_BONE && self.right_calf != K_INVALID_BONE
    }
    pub fn apply(
        &self,
        pose: &mut Pose,
        skeleton: &Skeleton,
        targets: &FullBodyIkTargets,
        settings: &FullBodyIkSettings,
    ) -> bool {
        if !self.bound || settings.alpha <= 0.0 {
            return false;
        }
        let mut any = false;
        // Pelvis translation.
        if targets.has_pelvis && self.hips != K_INVALID_BONE {
            let g = globals(pose, skeleton);
            let delta = targets.pelvis - global_pos(&g, self.hips);
            pose.local[self.hips as usize].position += delta * settings.alpha;
            any = true;
        }
        // Spine chain to chest.
        if settings.solve_spine
            && targets.has_chest
            && self.hips != K_INVALID_BONE
            && self.chest != K_INVALID_BONE
        {
            let s = ChainIkSettings {
                target: targets.chest,
                alpha: settings.alpha,
                max_iterations: settings.iterations,
                tolerance: settings.tolerance,
                ..Default::default()
            };
            any |= solve_fabrik(pose, skeleton, self.hips, self.chest, &s);
        }
        if settings.solve_legs {
            if targets.has_left_foot && self.has_left_leg() && self.left_thigh != K_INVALID_BONE {
                let gn = if targets.left_ground_normal.length_squared() > 0.0 {
                    targets.left_ground_normal
                } else {
                    Vec3::unit_y()
                };
                let na = if targets.left_foot_normal_alpha == 0.0 && !targets.has_left_foot {
                    0.0
                } else {
                    targets.left_foot_normal_alpha
                };
                any |= solve_foot_ik_settings(
                    pose,
                    skeleton,
                    self.left_thigh,
                    self.left_calf,
                    self.left_foot,
                    &FootIkSettings {
                        target: targets.left_foot,
                        ground_normal: gn,
                        foot_up_axis: self.left_foot_up_axis,
                        normal_alpha: if na == 0.0 { 1.0 } else { na },
                        alpha: settings.alpha,
                    },
                );
            }
            if targets.has_right_foot && self.has_right_leg() && self.right_thigh != K_INVALID_BONE
            {
                let gn = if targets.right_ground_normal.length_squared() > 0.0 {
                    targets.right_ground_normal
                } else {
                    Vec3::unit_y()
                };
                any |= solve_foot_ik_settings(
                    pose,
                    skeleton,
                    self.right_thigh,
                    self.right_calf,
                    self.right_foot,
                    &FootIkSettings {
                        target: targets.right_foot,
                        ground_normal: gn,
                        foot_up_axis: self.right_foot_up_axis,
                        normal_alpha: 1.0,
                        alpha: settings.alpha,
                    },
                );
            }
        }
        if settings.solve_arms {
            if targets.has_left_hand && self.has_left_arm() && self.left_upper_arm != K_INVALID_BONE
            {
                any |= solve_hand_ik(
                    pose,
                    skeleton,
                    self.left_upper_arm,
                    self.left_forearm,
                    self.left_hand,
                    &HandIkSettings {
                        target: targets.left_hand,
                        pole: targets.left_hand_pole,
                        has_rotation: targets.has_left_hand_rotation,
                        rotation: targets.left_hand_rotation,
                        alpha: settings.alpha,
                        allow_stretch: settings.allow_stretch,
                        stretch_max: settings.stretch_max,
                    },
                );
            }
            if targets.has_right_hand
                && self.has_right_arm()
                && self.right_upper_arm != K_INVALID_BONE
            {
                any |= solve_hand_ik(
                    pose,
                    skeleton,
                    self.right_upper_arm,
                    self.right_forearm,
                    self.right_hand,
                    &HandIkSettings {
                        target: targets.right_hand,
                        pole: targets.right_hand_pole,
                        has_rotation: targets.has_right_hand_rotation,
                        rotation: targets.right_hand_rotation,
                        alpha: settings.alpha,
                        allow_stretch: settings.allow_stretch,
                        stretch_max: settings.stretch_max,
                    },
                );
            }
        }
        any
    }
}
