//! Foot placement + plant tracker, ported from `FootPlacement.h/.cpp`:
//! clamp both foot targets, one bounded pelvis correction, tilt, then
//! solve left before right via the two-bone foot IK. Input pose is
//! copied, never mutated.

use crate::footground::{FootGroundQuery, FootGroundSample, acceptable_normal, safe_normal_up};
use crate::ik::{FootIkSettings, solve_foot_ik_settings};
use crate::math::{Mat4, Quat, Vec3};
use crate::pose::{Pose, compose_global};
use crate::skeleton::{K_INVALID_BONE, Skeleton, hash_name};

#[derive(Clone, Debug)]
pub struct FootPlacementRig {
    pub pelvis_name: u32,
    pub left_thigh_name: u32,
    pub left_calf_name: u32,
    pub left_foot_name: u32,
    pub right_thigh_name: u32,
    pub right_calf_name: u32,
    pub right_foot_name: u32,
    pub left_foot_up_axis: Vec3,
    pub right_foot_up_axis: Vec3,
}
impl Default for FootPlacementRig {
    fn default() -> Self {
        Self {
            pelvis_name: 0,
            left_thigh_name: 0,
            left_calf_name: 0,
            left_foot_name: 0,
            right_thigh_name: 0,
            right_calf_name: 0,
            right_foot_name: 0,
            left_foot_up_axis: Vec3::unit_y(),
            right_foot_up_axis: Vec3::unit_y(),
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct FootPlacementSettings {
    pub sole_height: f32,
    pub max_step_up: f32,
    pub max_step_down: f32,
    pub max_target_offset: f32,
    pub pelvis_max_drop: f32,
    pub pelvis_max_rise: f32,
    pub pelvis_max_tilt_degrees: f32,
    pub normal_alpha: f32,
    pub alpha: f32,
    pub compensate_pelvis: bool,
}
impl Default for FootPlacementSettings {
    fn default() -> Self {
        Self {
            sole_height: 0.05,
            max_step_up: 0.35,
            max_step_down: 0.35,
            max_target_offset: 0.55,
            pelvis_max_drop: 0.30,
            pelvis_max_rise: 0.0,
            pelvis_max_tilt_degrees: 0.0,
            normal_alpha: 1.0,
            alpha: 1.0,
            compensate_pelvis: true,
        }
    }
}

#[derive(Clone, Debug)]
pub struct FootPlacementReport {
    pub pose: Pose,
    pub finite: bool,
    pub left_hit: bool,
    pub right_hit: bool,
    pub left_solved: bool,
    pub right_solved: bool,
    pub left_offset: f32,
    pub right_offset: f32,
    pub pelvis_drop: f32,
    pub pelvis_tilt_degrees: f32,
    pub solved_feet: u32,
}
impl Default for FootPlacementReport {
    fn default() -> Self {
        Self {
            pose: Pose::default(),
            finite: true,
            left_hit: false,
            right_hit: false,
            left_solved: false,
            right_solved: false,
            left_offset: 0.0,
            right_offset: 0.0,
            pelvis_drop: 0.0,
            pelvis_tilt_degrees: 0.0,
            solved_feet: 0,
        }
    }
}

fn find_named(skeleton: &Skeleton, explicit: u32, fallbacks: &[&str]) -> u16 {
    if explicit != 0 {
        return skeleton.find_bone(explicit);
    }
    for name in fallbacks {
        let b = skeleton.find_bone(hash_name(name));
        if b != K_INVALID_BONE {
            return b;
        }
    }
    K_INVALID_BONE
}
fn valid_leg(skeleton: &Skeleton, thigh: u16, calf: u16, foot: u16) -> bool {
    if (thigh as usize) >= skeleton.bone_count()
        || (calf as usize) >= skeleton.bone_count()
        || (foot as usize) >= skeleton.bone_count()
    {
        return false;
    }
    skeleton.bones[calf as usize].parent == thigh && skeleton.bones[foot as usize].parent == calf
}
fn bounded(value: f32, min: f32, max: f32) -> f32 {
    if !value.is_finite() {
        return min;
    }
    value.clamp(min, max)
}
fn position_of(m: &Mat4) -> Vec3 {
    Vec3::new(m.m[12], m.m[13], m.m[14])
}
fn rotation_of(m: &Mat4) -> Quat {
    crate::math::quat_from_rotation(rotation_only(m))
}
fn rotation_only(m: &Mat4) -> Mat4 {
    let mut r = Mat4::identity();
    for &(i, j) in &[
        (0, 0),
        (1, 0),
        (2, 0),
        (0, 1),
        (1, 1),
        (2, 1),
        (0, 2),
        (1, 2),
        (2, 2),
    ] {
        r.m[j * 4 + i] = m.m[j * 4 + i];
    }
    r
}

#[derive(Clone, Copy, Debug)]
struct Leg {
    thigh: u16,
    calf: u16,
    foot: u16,
    up_axis: Vec3,
}
impl Default for Leg {
    fn default() -> Self {
        Self {
            thigh: K_INVALID_BONE,
            calf: K_INVALID_BONE,
            foot: K_INVALID_BONE,
            up_axis: Vec3::unit_y(),
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct FootPlacement {
    pelvis: u16,
    left: Leg,
    right: Leg,
    left_valid: bool,
    right_valid: bool,
    bound: bool,
}
impl FootPlacement {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn bind(&mut self, skeleton: &Skeleton, rig: &FootPlacementRig) -> bool {
        self.unbind();
        if skeleton.is_empty() {
            return false;
        }
        self.bound = true;
        self.pelvis = find_named(skeleton, rig.pelvis_name, &["hips", "pelvis", "root"]);
        self.left = Leg {
            thigh: find_named(
                skeleton,
                rig.left_thigh_name,
                &["thigh_l", "upperleg_l", "upleg_l"],
            ),
            calf: find_named(
                skeleton,
                rig.left_calf_name,
                &["calf_l", "shin_l", "lowerleg_l", "lowleg_l"],
            ),
            foot: find_named(skeleton, rig.left_foot_name, &["foot_l"]),
            up_axis: rig.left_foot_up_axis,
        };
        self.right = Leg {
            thigh: find_named(
                skeleton,
                rig.right_thigh_name,
                &["thigh_r", "upperleg_r", "upleg_r"],
            ),
            calf: find_named(
                skeleton,
                rig.right_calf_name,
                &["calf_r", "shin_r", "lowerleg_r", "lowleg_r"],
            ),
            foot: find_named(skeleton, rig.right_foot_name, &["foot_r"]),
            up_axis: rig.right_foot_up_axis,
        };
        self.left_valid = valid_leg(skeleton, self.left.thigh, self.left.calf, self.left.foot);
        self.right_valid = valid_leg(skeleton, self.right.thigh, self.right.calf, self.right.foot);
        if !self.left_valid && !self.right_valid {
            self.unbind();
            return false;
        }
        true
    }
    pub fn unbind(&mut self) {
        *self = Self::default();
    }
    pub fn bound(&self) -> bool {
        self.bound
    }
    pub fn has_left_leg(&self) -> bool {
        self.left_valid
    }
    pub fn has_right_leg(&self) -> bool {
        self.right_valid
    }
    pub fn has_pelvis(&self) -> bool {
        self.pelvis != K_INVALID_BONE
    }
    pub fn left_foot_bone(&self) -> u16 {
        self.left.foot
    }
    pub fn right_foot_bone(&self) -> u16 {
        self.right.foot
    }

    pub fn solve(
        &self,
        skeleton: &Skeleton,
        input: &Pose,
        left: &FootGroundSample,
        right: &FootGroundSample,
        settings: &FootPlacementSettings,
    ) -> FootPlacementReport {
        let mut report = FootPlacementReport {
            pose: input.clone(),
            ..FootPlacementReport::default()
        };
        if !self.bound
            || (!self.left_valid && !self.right_valid)
            || input.local.len() < skeleton.bone_count()
        {
            report.pose = Pose::from_bind(skeleton);
            report.finite = false;
            return report;
        }
        if !input.is_finite() {
            report.pose = Pose::from_bind(skeleton);
            report.finite = false;
            return report;
        }
        let bone_count = skeleton.bone_count();
        let mut out = input.clone();
        let mut globals = vec![Mat4::identity(); bone_count];
        compose_global(&out, skeleton, &mut globals);

        let clip_target = |animated: Vec3, ground_point: Vec3, offset: &mut f32| -> Vec3 {
            let mut correction = Vec3::new(
                ground_point.x - animated.x,
                ground_point.y + settings.sole_height - animated.y,
                ground_point.z - animated.z,
            );
            correction.y = bounded(
                correction.y,
                -settings.max_step_down.max(0.0),
                settings.max_step_up.max(0.0),
            );
            let maximum = settings.max_target_offset.max(0.0);
            let magnitude = correction.length();
            if maximum > 0.0 && magnitude > maximum {
                correction = correction * (maximum / magnitude);
            }
            *offset = correction.length();
            animated + correction
        };

        let animated_left = if self.left_valid {
            position_of(&globals[self.left.foot as usize])
        } else {
            Vec3::zero()
        };
        let animated_right = if self.right_valid {
            position_of(&globals[self.right.foot as usize])
        } else {
            Vec3::zero()
        };
        let alpha = bounded(settings.alpha, 0.0, 1.0);
        let normal_alpha = bounded(settings.normal_alpha, 0.0, 1.0);

        let (mut left_target, mut right_target) = (Vec3::zero(), Vec3::zero());
        if self.left_valid {
            report.left_hit = left.hit && left.point.is_finite();
            if report.left_hit {
                left_target = clip_target(animated_left, left.point, &mut report.left_offset);
            }
        }
        if self.right_valid {
            report.right_hit = right.hit && right.point.is_finite();
            if report.right_hit {
                right_target = clip_target(animated_right, right.point, &mut report.right_offset);
            }
        }

        if settings.compensate_pelvis && self.pelvis != K_INVALID_BONE {
            let (mut required_drop, mut required_rise) = (0.0f32, 0.0f32);
            let accumulate =
                |leg: &Leg, hit: bool, target: Vec3, drop: &mut f32, rise: &mut f32| {
                    if !hit {
                        return;
                    }
                    let hip = position_of(&globals[leg.thigh as usize]);
                    let knee = position_of(&globals[leg.calf as usize]);
                    let foot_p = position_of(&globals[leg.foot as usize]);
                    let upper = hip.distance(knee);
                    let lower = knee.distance(foot_p);
                    let target_distance = hip.distance(target);
                    let excess = target_distance - (upper + lower) + 1e-3;
                    if excess > *drop {
                        *drop = excess;
                    }
                    let deficit = (upper - lower).abs() - target_distance - 1e-3;
                    if deficit > *rise {
                        *rise = deficit;
                    }
                };
            accumulate(
                &self.left,
                report.left_hit && self.left_valid,
                left_target,
                &mut required_drop,
                &mut required_rise,
            );
            accumulate(
                &self.right,
                report.right_hit && self.right_valid,
                right_target,
                &mut required_drop,
                &mut required_rise,
            );
            let mut pelvis_delta = 0.0f32;
            if required_drop > 1e-5 {
                pelvis_delta = -bounded(required_drop, 0.0, settings.pelvis_max_drop.max(0.0));
            } else if required_rise > 1e-5 {
                pelvis_delta = bounded(required_rise, 0.0, settings.pelvis_max_rise.max(0.0));
            }
            pelvis_delta *= alpha;
            report.pelvis_drop = (-pelvis_delta).max(0.0);
            if pelvis_delta.abs() > 1e-6 {
                let mut world_offset = Vec3::new(0.0, pelvis_delta, 0.0);
                let parent = skeleton.bones[self.pelvis as usize].parent;
                if parent != K_INVALID_BONE {
                    let parent_rotation = rotation_of(&globals[parent as usize]);
                    world_offset = parent_rotation.inverse().rotate(world_offset);
                }
                out.local[self.pelvis as usize].position += world_offset;
                compose_global(&out, skeleton, &mut globals);
                let restore =
                    |out: &mut Pose, leg: &Leg, valid: bool, hit: bool, animated: Vec3| {
                        if !valid || hit {
                            return;
                        }
                        let foot_parent = skeleton.bones[leg.foot as usize].parent;
                        if foot_parent == K_INVALID_BONE {
                            out.local[leg.foot as usize].position = animated;
                        } else {
                            out.local[leg.foot as usize].position =
                                mat_inverse_point(&globals[foot_parent as usize], animated);
                        }
                    };
                restore(
                    &mut out,
                    &self.left,
                    self.left_valid,
                    report.left_hit,
                    animated_left,
                );
                restore(
                    &mut out,
                    &self.right,
                    self.right_valid,
                    report.right_hit,
                    animated_right,
                );
            }
        }

        if !animated_left.is_finite() || !animated_right.is_finite() {
            report.pose = Pose::from_bind(skeleton);
            report.finite = false;
            return report;
        }

        if settings.pelvis_max_tilt_degrees > 0.0 && self.pelvis != K_INVALID_BONE {
            let mut average_normal = Vec3::zero();
            if report.left_hit {
                average_normal += safe_normal_up(left.normal);
            }
            if report.right_hit {
                average_normal += safe_normal_up(right.normal);
            }
            if average_normal.length() > 1e-5 {
                let desired = safe_normal_up(average_normal);
                let model_up = Vec3::unit_y();
                let cosine = model_up.dot(desired).clamp(-1.0, 1.0);
                let angle = cosine.acos();
                let limit = settings.pelvis_max_tilt_degrees.clamp(0.0, 89.0)
                    * std::f32::consts::PI
                    / 180.0;
                if angle > 1e-4 {
                    let axis = model_up.cross(desired);
                    if axis.length() > 1e-6 {
                        let applied = angle.min(limit) * alpha;
                        let tilt = Quat::from_axis_angle(axis, applied);
                        let parent = skeleton.bones[self.pelvis as usize].parent;
                        let parent_rotation = if parent != K_INVALID_BONE {
                            rotation_of(&globals[parent as usize])
                        } else {
                            Quat::identity()
                        };
                        let world_rotation = tilt * rotation_of(&globals[self.pelvis as usize]);
                        out.local[self.pelvis as usize].rotation =
                            (parent_rotation.inverse() * world_rotation).normalized();
                        compose_global(&out, skeleton, &mut globals);
                        report.pelvis_tilt_degrees = applied * 180.0 / std::f32::consts::PI;
                    }
                }
            }
        }

        if self.left_valid && report.left_hit {
            report.left_solved = solve_foot_ik_settings(
                &mut out,
                skeleton,
                self.left.thigh,
                self.left.calf,
                self.left.foot,
                &FootIkSettings {
                    target: left_target,
                    ground_normal: safe_normal_up(left.normal),
                    foot_up_axis: self.left.up_axis,
                    normal_alpha,
                    alpha,
                },
            );
            if report.left_solved {
                report.solved_feet += 1;
            }
        }
        if self.right_valid && report.right_hit {
            report.right_solved = solve_foot_ik_settings(
                &mut out,
                skeleton,
                self.right.thigh,
                self.right.calf,
                self.right.foot,
                &FootIkSettings {
                    target: right_target,
                    ground_normal: safe_normal_up(right.normal),
                    foot_up_axis: self.right.up_axis,
                    normal_alpha,
                    alpha,
                },
            );
            if report.right_solved {
                report.solved_feet += 1;
            }
        }

        if !out.is_finite() {
            report.pose = Pose::from_bind(skeleton);
            report.finite = false;
            return report;
        }
        report.pose = out;
        report
    }
}

fn mat_inverse_point(m: &Mat4, p: Vec3) -> Vec3 {
    m.inverse().transform_point(p)
}

// ---- Plant tracker ----
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum FootPlantPhase {
    #[default]
    Unplanted = 0,
    Planted,
    Replanted,
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FootPlantState {
    pub phase: FootPlantPhase,
    pub locked: bool,
    pub point: Vec3,
    pub normal: Vec3,
    pub age: f32,
    pub speed: f32,
}
impl Default for FootPlantState {
    fn default() -> Self {
        Self {
            phase: FootPlantPhase::Unplanted,
            locked: false,
            point: Vec3::zero(),
            normal: Vec3::unit_y(),
            age: 0.0,
            speed: 0.0,
        }
    }
}
#[derive(Clone, Debug, Default)]
pub struct FootPlantResult {
    pub left: FootGroundSample,
    pub right: FootGroundSample,
    pub left_state: FootPlantState,
    pub right_state: FootPlantState,
    pub planted_feet: u32,
    pub traced_feet: u32,
}
#[derive(Clone, Copy, Debug)]
pub struct FootPlantSettings {
    pub plant_speed: f32,
    pub plant_height: f32,
    pub release_height: f32,
    pub release_distance: f32,
    pub replant_distance: f32,
    pub max_lock_time: f32,
    pub enable: bool,
}
impl Default for FootPlantSettings {
    fn default() -> Self {
        Self {
            plant_speed: 0.35,
            plant_height: 0.25,
            release_height: 0.20,
            release_distance: 0.60,
            replant_distance: 0.25,
            max_lock_time: 1.50,
            enable: true,
        }
    }
}

#[derive(Clone, Copy, Default)]
struct PlantFoot {
    state: FootPlantState,
    last_animated: Vec3,
    has_last_animated: bool,
    released: bool,
    plant_height_offset: f32,
}

#[derive(Clone, Copy, Default)]
pub struct FootPlantTracker {
    left: PlantFoot,
    right: PlantFoot,
}
impl FootPlantTracker {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn reset(&mut self) {
        *self = Self::default();
    }
    pub fn left_state(&self) -> &FootPlantState {
        &self.left.state
    }
    pub fn right_state(&self) -> &FootPlantState {
        &self.right.state
    }
    pub fn update(
        &mut self,
        skeleton: &Skeleton,
        placement: &FootPlacement,
        input: &Pose,
        query: &FootGroundQuery,
        delta_seconds: f32,
        settings: &FootPlantSettings,
    ) -> FootPlantResult {
        let mut result = FootPlantResult::default();
        if !placement.bound() || input.local.len() < skeleton.bone_count() || !input.is_finite() {
            return result;
        }
        let dt = bounded(delta_seconds, 0.0, 0.25);
        let mut globals = vec![Mat4::identity(); skeleton.bone_count()];
        compose_global(input, skeleton, &mut globals);

        let mut left_out = FootGroundSample::default();
        let mut right_out = FootGroundSample::default();
        let mut left_state = FootPlantState::default();
        let mut right_state = FootPlantState::default();
        let mut left_traced = false;
        let mut right_traced = false;
        Self::update_foot(
            placement.left_foot_bone(),
            placement.has_left_leg(),
            skeleton,
            &globals,
            query,
            dt,
            settings,
            &mut left_out,
            &mut left_state,
            &mut left_traced,
            &mut self.left,
        );
        Self::update_foot(
            placement.right_foot_bone(),
            placement.has_right_leg(),
            skeleton,
            &globals,
            query,
            dt,
            settings,
            &mut right_out,
            &mut right_state,
            &mut right_traced,
            &mut self.right,
        );
        result.left = left_out;
        result.right = right_out;
        result.left_state = left_state;
        result.right_state = right_state;
        if left_state.locked {
            result.planted_feet += 1;
        }
        if right_state.locked {
            result.planted_feet += 1;
        }
        if left_traced {
            result.traced_feet += 1;
        }
        if right_traced {
            result.traced_feet += 1;
        }
        result
    }
    #[allow(clippy::too_many_arguments)]
    fn update_foot(
        bone: u16,
        valid: bool,
        skeleton: &Skeleton,
        globals: &[Mat4],
        query: &FootGroundQuery,
        dt: f32,
        settings: &FootPlantSettings,
        out_sample: &mut FootGroundSample,
        out_state: &mut FootPlantState,
        out_traced: &mut bool,
        foot: &mut PlantFoot,
    ) {
        let _ = skeleton;
        *out_traced = false;
        if !valid {
            foot.state = FootPlantState::default();
            *out_state = foot.state;
            *out_sample = FootGroundSample::default();
            return;
        }
        let animated = position_of(&globals[bone as usize]);
        let mut speed = 0.0f32;
        if foot.has_last_animated && dt > 1e-5 {
            speed = animated.distance(foot.last_animated) / dt;
        }
        foot.last_animated = animated;
        foot.has_last_animated = true;
        foot.state.speed = speed;

        let mut sampled = FootGroundSample::default();
        if query.valid() {
            if let Some(hit) = query.trace(
                animated,
                Vec3::new(0.0, -1.0, 0.0),
                query.trace_distance,
                query.collision_mask,
            ) {
                if acceptable_normal(hit.normal, query.max_slope_degrees) {
                    sampled = FootGroundSample {
                        hit: true,
                        point: hit.point,
                        normal: safe_normal_up(hit.normal),
                    };
                    *out_traced = true;
                }
            }
        }

        if !settings.enable {
            foot.state.locked = false;
            foot.state.phase = FootPlantPhase::Unplanted;
            foot.state.age = 0.0;
            *out_sample = sampled;
            *out_state = foot.state;
            return;
        }

        if foot.state.locked {
            foot.state.age += dt;
            let lift = (animated.y - foot.state.point.y) - foot.plant_height_offset;
            let drift = animated.distance(foot.state.point);
            let expired = foot.state.age > settings.max_lock_time.max(0.0);
            let lifted = lift > settings.release_height.max(0.0);
            let unreachable = drift > settings.release_distance.max(0.0);
            if expired || lifted || unreachable {
                foot.state.locked = false;
                foot.state.phase = FootPlantPhase::Unplanted;
                foot.state.age = 0.0;
                foot.released = true;
            }
        }

        if !foot.state.locked {
            let height = if sampled.hit {
                animated.y - sampled.point.y
            } else {
                0.0
            };
            let close = sampled.hit && height <= settings.plant_height.max(0.0);
            if foot.released {
                if !sampled.hit || !close {
                    foot.released = false;
                }
            } else if sampled.hit && speed <= settings.plant_speed.max(0.0) && close {
                foot.state.locked = true;
                foot.state.phase = FootPlantPhase::Planted;
                foot.state.point = sampled.point;
                foot.state.normal = safe_normal_up(sampled.normal);
                foot.state.age = 0.0;
                foot.plant_height_offset = height;
            } else {
                foot.state.phase = FootPlantPhase::Unplanted;
            }
        } else if sampled.hit {
            let moved = sampled.point.distance(foot.state.point);
            if moved > settings.replant_distance.max(0.0) {
                foot.state.point = sampled.point;
                foot.state.normal = safe_normal_up(sampled.normal);
                foot.state.age = 0.0;
                foot.state.phase = FootPlantPhase::Replanted;
            }
        }

        if foot.state.locked {
            *out_sample = FootGroundSample {
                hit: true,
                point: foot.state.point,
                normal: foot.state.normal,
            };
        } else {
            *out_sample = sampled;
        }
        *out_state = foot.state;
    }
}
