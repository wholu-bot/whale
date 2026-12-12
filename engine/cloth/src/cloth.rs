//! XPBD cloth solver, ported from `Cloth.cpp`: distance constraints
//! (edge/shear/bend with XPBD compliance+lambda, rigid fast path for zero
//! compliance), tethers to nearest pin (BFS over edge adjacency),
//! animation drive, sphere/capsule/plane colliders, stretch clamp,
//! velocity update with contact friction, sleep, state hash.
//! The C++ wall-clock step_ms is reported as 0 here (no timing in a
//! deterministic core).

use crate::math::{Mat4, Vec2, Vec3};
use crate::types::{
    BendConstraint, ClothDesc, ClothParams, ClothStats, Collider, ColliderKind, Constraint,
    ConstraintKind, SkinBinding,
};
use std::collections::HashSet;

const MIN_LENGTH: f32 = 1e-6;
const TELEPORT_EPS: f32 = 1e-5;
const INVALID_VERTEX: u32 = 0xFFFF_FFFF;

fn clamp(v: f32, lo: f32, hi: f32) -> f32 {
    v.clamp(lo, hi)
}
fn edge_key(a: u32, b: u32) -> u64 {
    let (low, high) = if a < b { (a, b) } else { (b, a) };
    ((low as u64) << 32) | high as u64
}

#[derive(Clone, Debug, Default)]
pub struct Cloth {
    params: ClothParams,
    rest: Vec<Vec3>,
    uv: Vec<Vec2>,
    indices: Vec<u32>,
    pinned: Vec<u8>,
    skin: Vec<SkinBinding>,
    anim_weight: Vec<f32>,
    position: Vec<Vec3>,
    previous: Vec<Vec3>,
    velocity: Vec<Vec3>,
    goal: Vec<Vec3>,
    normal: Vec<Vec3>,
    rest_normal: Vec<Vec3>,
    constraints: Vec<Constraint>,
    bends: Vec<BendConstraint>,
    tether_anchor: Vec<u32>,
    tether_length: Vec<f32>,
    colliders: Vec<Collider>,
    contact: Vec<u8>,
    contact_normal: Vec<Vec3>,
    pinned_count: u32,
    reset_count: u32,
    sleep_counter: u32,
    steps_since_wake: u32,
    sleeping: bool,
    have_goal: bool,
    stats: ClothStats,
}

impl Cloth {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn valid(&self) -> bool {
        !self.rest.is_empty()
    }
    pub fn params(&self) -> &ClothParams {
        &self.params
    }
    pub fn colliders(&self) -> &[Collider] {
        &self.colliders
    }
    pub fn positions(&self) -> &[Vec3] {
        &self.position
    }
    pub fn normals(&self) -> &[Vec3] {
        &self.normal
    }
    pub fn velocities(&self) -> &[Vec3] {
        &self.velocity
    }
    pub fn goal_positions(&self) -> &[Vec3] {
        &self.goal
    }
    pub fn rest_positions(&self) -> &[Vec3] {
        &self.rest
    }
    pub fn uvs(&self) -> &[Vec2] {
        &self.uv
    }
    pub fn indices(&self) -> &[u32] {
        &self.indices
    }
    pub fn constraints(&self) -> &[Constraint] {
        &self.constraints
    }
    pub fn bend_constraints(&self) -> &[BendConstraint] {
        &self.bends
    }
    pub fn pins(&self) -> &[u8] {
        &self.pinned
    }
    pub fn animation_weights(&self) -> &[f32] {
        &self.anim_weight
    }
    pub fn tethers(&self) -> &[u32] {
        &self.tether_anchor
    }
    pub fn tether_lengths(&self) -> &[f32] {
        &self.tether_length
    }
    pub fn stats(&self) -> &ClothStats {
        &self.stats
    }
    pub fn vertex_count(&self) -> u32 {
        self.rest.len() as u32
    }
    pub fn sleeping(&self) -> bool {
        self.sleeping
    }

    fn sanitize_params(p: &mut ClothParams) {
        p.substeps = clamp(p.substeps as f32, 1.0, 16.0) as u32;
        p.iterations = clamp(p.iterations as f32, 1.0, 32.0) as u32;
        p.max_stretch = p.max_stretch.max(1.0);
        p.thickness = p.thickness.max(0.0);
        p.friction = clamp(p.friction, 0.0, 1.0);
        p.teleport_threshold = p.teleport_threshold.max(0.01);
        p.max_speed = p.max_speed.max(1.0);
        p.max_acceleration = p.max_acceleration.max(1.0);
        p.sleep_speed = p.sleep_speed.max(0.0);
    }

    pub fn build(&mut self, desc: &ClothDesc, params: ClothParams) -> bool {
        self.clear();
        let count = desc.rest_positions.len();
        if count < 3 || desc.indices.is_empty() || desc.indices.len() % 3 != 0 {
            return false;
        }
        if desc.indices.iter().any(|&i| i as usize >= count) {
            self.clear();
            return false;
        }
        if desc.rest_positions.iter().any(|p| !p.is_finite()) {
            self.clear();
            return false;
        }
        self.params = params;
        Self::sanitize_params(&mut self.params);
        self.rest = desc.rest_positions.clone();
        self.indices = desc.indices.clone();
        self.uv = vec![Vec2::default(); count];
        if desc.uvs.len() == count {
            self.uv = desc.uvs.clone();
        }
        self.pinned = vec![0u8; count];
        for i in 0..count.min(desc.pinned.len()) {
            self.pinned[i] = if desc.pinned[i] != 0 { 1 } else { 0 };
        }
        self.pinned_count = self.pinned.iter().filter(|&&p| p != 0).count() as u32;
        self.skin = vec![SkinBinding::default(); count];
        if !desc.skin.is_empty() {
            for i in 0..count.min(desc.skin.len()) {
                self.skin[i] = desc.skin[i];
            }
        }
        for i in 0..count {
            let mut total = 0.0f32;
            for k in 0..4 {
                if self.skin[i].weight[k] < 0.0 || !self.skin[i].weight[k].is_finite() {
                    self.skin[i].weight[k] = 0.0;
                }
                total += self.skin[i].weight[k];
            }
            if total <= 0.0 {
                self.skin[i].joint[0] = 0;
                self.skin[i].weight[0] = 1.0;
            } else {
                for k in 0..4 {
                    self.skin[i].weight[k] /= total;
                }
            }
        }
        self.anim_weight = vec![0.0; count];
        if desc.animation_weights.len() == count {
            for i in 0..count {
                let w = desc.animation_weights[i];
                self.anim_weight[i] = if w.is_finite() {
                    clamp(w, 0.0, 1.0)
                } else {
                    0.0
                };
            }
        }
        for i in 0..count {
            if self.pinned[i] != 0 {
                self.anim_weight[i] = 1.0;
            }
        }
        self.position = self.rest.clone();
        self.previous = self.rest.clone();
        self.velocity = vec![Vec3::zero(); count];
        self.goal = self.rest.clone();
        self.have_goal = true;
        self.normal = vec![Vec3::zero(); count];
        self.compute_normals();
        self.rest_normal = self.normal.clone();
        self.stats = ClothStats::default();
        self.build_constraints();
        self.build_tethers();
        self.contact = vec![0u8; count];
        self.contact_normal = vec![Vec3::zero(); count];
        self.stats.vertices = count as u32;
        self.stats.pinned_vertices = self.pinned_count;
        self.stats.max_stretch = 1.0;
        self.sleeping = false;
        self.sleep_counter = 0;
        self.steps_since_wake = 1;
        true
    }

    pub fn clear(&mut self) {
        *self = Self::default();
    }

    pub fn set_params(&mut self, params: ClothParams) {
        let changed = params != self.params;
        let lra_changed = params.enable_lra != self.params.enable_lra
            || params.tether_scale != self.params.tether_scale;
        self.params = params;
        Self::sanitize_params(&mut self.params);
        if changed {
            for c in &mut self.constraints {
                c.compliance = if c.kind == ConstraintKind::Edge {
                    self.params.edge_compliance
                } else {
                    self.params.shear_compliance
                };
            }
            for b in &mut self.bends {
                b.compliance = self.params.bend_compliance;
            }
            if lra_changed {
                self.build_tethers();
            }
            self.wake();
        }
    }

    pub fn set_colliders(&mut self, colliders: &[Collider]) {
        let changed = colliders.len() != self.colliders.len()
            || colliders
                .iter()
                .zip(self.colliders.iter())
                .any(|(a, b)| a != b);
        if changed {
            self.colliders = colliders
                .iter()
                .copied()
                .filter(|c| c.enabled && (c.kind == ColliderKind::Plane || c.radius > 0.0))
                .collect();
            self.wake();
        }
    }

    pub fn set_goal(&mut self, palette: &[Mat4], teleport: bool) {
        if !self.valid() {
            return;
        }
        if palette.is_empty() {
            self.wake();
            return;
        }
        let mut next = vec![Vec3::zero(); self.rest.len()];
        let mut failed = false;
        for (i, slot) in next.iter_mut().enumerate() {
            let mut acc = Vec3::zero();
            let mut total = 0.0f32;
            for k in 0..4 {
                let w = self.skin[i].weight[k];
                if w <= 0.0 {
                    continue;
                }
                let joint = self.skin[i].joint[k] as usize;
                if joint >= palette.len() {
                    continue;
                }
                acc += palette[joint].transform_point(self.rest[i]) * w;
                total += w;
            }
            *slot = if total > 0.0 {
                acc / total
            } else {
                self.rest[i]
            };
            if !slot.is_finite() {
                failed = true;
                break;
            }
        }
        if failed {
            self.wake();
            return;
        }
        self.set_goal_positions(&next, teleport);
    }

    pub fn set_goal_positions(&mut self, positions: &[Vec3], teleport: bool) {
        if !self.valid() || positions.len() != self.position.len() {
            return;
        }
        let mut max_disp = 0.0f32;
        if self.have_goal {
            for (pos, goal_pos) in positions.iter().zip(self.goal.iter()) {
                if !pos.is_finite() {
                    return;
                }
                max_disp = max_disp.max((*pos - *goal_pos).length());
            }
        }
        self.goal.copy_from_slice(positions);
        self.have_goal = true;
        if teleport || max_disp > self.params.teleport_threshold {
            self.reset_to_goal();
        } else if max_disp > TELEPORT_EPS {
            self.wake();
        }
    }

    pub fn adopt_state(&mut self, positions: &[Vec3], velocities: &[Vec3]) {
        if !self.valid()
            || positions.len() != self.position.len()
            || velocities.len() != self.velocity.len()
        {
            return;
        }
        if positions.iter().any(|p| !p.is_finite()) || velocities.iter().any(|v| !v.is_finite()) {
            return;
        }
        self.wake();
        for i in 0..positions.len() {
            self.position[i] = positions[i];
            self.previous[i] = positions[i];
            self.velocity[i] = velocities[i];
            if i < self.contact.len() {
                self.contact[i] = 0;
            }
        }
        self.compute_normals();
        self.steps_since_wake += 1;
        self.update_stats();
    }

    pub fn step(&mut self, dt_in: f32) {
        if !self.valid() {
            return;
        }
        if !(dt_in > 0.0) || !dt_in.is_finite() {
            self.stats.sub_steps_used = 0;
            self.stats.step_ms = 0.0;
            return;
        }
        let dt = dt_in.min(1.0 / 30.0);
        if self.sleeping {
            self.stats.sleeping = true;
            self.stats.sub_steps_used = 0;
            self.stats.step_ms = 0.0;
            return;
        }
        let substeps = clamp(self.params.substeps as f32, 1.0, 16.0) as u32;
        let sub_dt = dt / substeps as f32;
        self.steps_since_wake += 1;
        for _ in 0..substeps {
            self.solve_substep(sub_dt);
        }
        self.compute_normals();
        self.validate_state();
        self.stats.sub_steps_used = substeps;
        self.stats.iterations_used = self.params.iterations;
        self.update_stats();
        // Sleep check.
        if self.params.sleep_frames > 0 && self.steps_since_wake > 1 {
            let max_speed = self
                .velocity
                .iter()
                .enumerate()
                .filter(|(i, _)| self.pinned[*i] == 0)
                .map(|(_, v)| v.length())
                .fold(0.0f32, f32::max);
            if max_speed <= self.params.sleep_speed {
                self.sleep_counter += 1;
                if self.sleep_counter >= self.params.sleep_frames {
                    self.sleep();
                }
            } else {
                self.sleep_counter = 0;
            }
        }
    }

    fn solve_substep(&mut self, dt: f32) {
        self.compute_normals();
        for i in 0..self.position.len() {
            if self.pinned[i] != 0 {
                self.position[i] = self.goal[i];
                self.previous[i] = self.goal[i];
                self.velocity[i] = Vec3::zero();
            }
        }
        let has_wind = self.params.wind.length_squared() > 0.0;
        let wind_dir = if has_wind {
            self.params.wind / self.params.wind.length()
        } else {
            Vec3::zero()
        };
        for i in 0..self.position.len() {
            if self.pinned[i] != 0 {
                continue;
            }
            self.previous[i] = self.position[i];
            let mut accel = self.params.gravity;
            let relative = self.params.wind - self.velocity[i];
            let projected = if has_wind {
                self.normal[i].dot(wind_dir).abs()
            } else {
                1.0
            };
            accel += relative * (self.params.wind_drag * projected + self.params.air_drag);
            let alen = accel.length();
            if alen > self.params.max_acceleration && alen > 0.0 {
                accel *= self.params.max_acceleration / alen;
            }
            self.velocity[i] += accel * dt;
            self.velocity[i] *= 1.0 / (1.0 + self.params.damping * dt);
            let speed = self.velocity[i].length();
            if speed > self.params.max_speed && speed > 0.0 {
                self.velocity[i] *= self.params.max_speed / speed;
            }
            self.position[i] += self.velocity[i] * dt;
        }
        for c in &mut self.constraints {
            c.lambda = 0.0;
        }
        for b in &mut self.bends {
            b.lambda = 0.0;
        }
        self.contact.iter_mut().for_each(|f| *f = 0);
        for _ in 0..self.params.iterations {
            for ci in 0..self.constraints.len() {
                if self.constraints[ci].kind == ConstraintKind::Edge {
                    self.solve_distance_idx(ci, dt);
                }
            }
            for ci in 0..self.constraints.len() {
                if self.constraints[ci].kind == ConstraintKind::Shear {
                    self.solve_distance_idx(ci, dt);
                }
            }
            for bi in 0..self.bends.len() {
                let (a, b, rest, comp) = {
                    let bend = &self.bends[bi];
                    (bend.a, bend.b, bend.rest_length, bend.compliance)
                };
                let mut lambda = self.bends[bi].lambda;
                self.solve_pair(a, b, rest, comp, &mut lambda, dt);
                self.bends[bi].lambda = lambda;
            }
            self.apply_collisions();
        }
        self.apply_tethers();
        self.apply_animation_drive(dt * self.params.iterations as f32);
        self.clamp_stretch();
        self.apply_collisions();
        self.update_velocities(dt);
    }

    fn solve_pair(
        &mut self,
        a: u32,
        b: u32,
        rest_length: f32,
        compliance: f32,
        lambda: &mut f32,
        dt: f32,
    ) {
        let (x0, x1) = (self.position[a as usize], self.position[b as usize]);
        let w0 = if self.pinned[a as usize] != 0 {
            0.0
        } else {
            1.0
        };
        let w1 = if self.pinned[b as usize] != 0 {
            0.0
        } else {
            1.0
        };
        if w0 + w1 <= 0.0 {
            return;
        }
        let delta = x1 - x0;
        let len = delta.length();
        if len < MIN_LENGTH {
            return;
        }
        let alpha = compliance / (dt * dt);
        let denom = w0 + w1 + alpha;
        if denom <= 0.0 {
            return;
        }
        let equation = len - rest_length;
        let dl = (-equation - alpha * *lambda) / denom;
        *lambda += dl;
        let dir = delta / len;
        self.position[a as usize] = x0 - dir * (w0 * dl);
        self.position[b as usize] = x1 + dir * (w1 * dl);
    }
    fn solve_distance_idx(&mut self, ci: usize, dt: f32) {
        let c = self.constraints[ci];
        if c.compliance <= 0.0 {
            let (x0, x1) = (self.position[c.a as usize], self.position[c.b as usize]);
            let w0 = if self.pinned[c.a as usize] != 0 {
                0.0
            } else {
                1.0
            };
            let w1 = if self.pinned[c.b as usize] != 0 {
                0.0
            } else {
                1.0
            };
            if w0 + w1 <= 0.0 {
                return;
            }
            let delta = x1 - x0;
            let len = delta.length();
            if len < MIN_LENGTH {
                return;
            }
            let dl = -(len - c.rest_length) / (w0 + w1);
            let dir = delta / len;
            self.position[c.a as usize] = x0 - dir * (w0 * dl);
            self.position[c.b as usize] = x1 + dir * (w1 * dl);
            return;
        }
        let mut lambda = c.lambda;
        self.solve_pair(c.a, c.b, c.rest_length, c.compliance, &mut lambda, dt);
        self.constraints[ci].lambda = lambda;
    }

    fn apply_tethers(&mut self) {
        if !self.params.enable_lra
            || self.params.tether_scale <= 0.0
            || self.tether_anchor.len() != self.position.len()
        {
            return;
        }
        for i in 0..self.position.len() {
            if self.pinned[i] != 0 || self.tether_anchor[i] == INVALID_VERTEX {
                continue;
            }
            let anchor = self.position[self.tether_anchor[i] as usize];
            let delta = self.position[i] - anchor;
            let max = self.tether_length[i];
            let d2 = delta.length_squared();
            if d2 > max * max && d2 > 0.0 {
                self.position[i] = anchor + delta * (max / d2.sqrt());
            }
        }
    }
    fn apply_animation_drive(&mut self, dt: f32) {
        for i in 0..self.position.len() {
            if self.pinned[i] != 0 || self.anim_weight[i] <= 0.0 {
                continue;
            }
            let blend = clamp(
                self.anim_weight[i] * self.params.anim_drive_stiffness * dt,
                0.0,
                1.0,
            );
            let goal = self.goal[i];
            let cur = self.position[i];
            self.position[i] = cur + (goal - cur) * blend;
        }
    }
    fn apply_collisions(&mut self) {
        for i in 0..self.position.len() {
            if self.pinned[i] != 0 {
                continue;
            }
            for ci in 0..self.colliders.len() {
                let collider = self.colliders[ci];
                let pos = self.position[i];
                let (push, normal) = match collider.kind {
                    ColliderKind::Sphere => {
                        let delta = pos - collider.a;
                        let dist = delta.length();
                        let minimum = collider.radius + self.params.thickness;
                        if dist >= minimum {
                            continue;
                        }
                        let n = if dist > MIN_LENGTH {
                            delta / dist
                        } else {
                            Vec3::unit_y()
                        };
                        (n * (minimum - dist), n)
                    }
                    ColliderKind::Capsule => {
                        let axis = collider.b - collider.a;
                        let axis2 = axis.length_squared();
                        let t = if axis2 > MIN_LENGTH {
                            clamp((pos - collider.a).dot(axis) / axis2, 0.0, 1.0)
                        } else {
                            0.0
                        };
                        let closest = collider.a + axis * t;
                        let delta = pos - closest;
                        let dist = delta.length();
                        let minimum = collider.radius + self.params.thickness;
                        if dist >= minimum {
                            continue;
                        }
                        let n = if dist > MIN_LENGTH {
                            delta / dist
                        } else {
                            Vec3::unit_y()
                        };
                        (n * (minimum - dist), n)
                    }
                    ColliderKind::Plane => {
                        let nl = collider.normal.length();
                        if nl < MIN_LENGTH {
                            continue;
                        }
                        let un = collider.normal / nl;
                        let sd = un.dot(pos) - collider.offset;
                        let minimum = self.params.thickness;
                        if sd >= minimum {
                            continue;
                        }
                        (un * (minimum - sd), un)
                    }
                };
                self.position[i] += push;
                self.contact[i] = 1;
                self.contact_normal[i] = normal;
            }
        }
    }
    fn clamp_stretch(&mut self) {
        for _ in 0..4 {
            let mut corrected = false;
            for ci in 0..self.constraints.len() {
                let c = self.constraints[ci];
                let w0 = if self.pinned[c.a as usize] != 0 {
                    0.0
                } else {
                    1.0
                };
                let w1 = if self.pinned[c.b as usize] != 0 {
                    0.0
                } else {
                    1.0
                };
                let total = w0 + w1;
                if total <= 0.0 || c.rest_length <= MIN_LENGTH {
                    continue;
                }
                let (x0, x1) = (self.position[c.a as usize], self.position[c.b as usize]);
                let delta = x1 - x0;
                let len = delta.length();
                if len < MIN_LENGTH {
                    continue;
                }
                let maximum = c.rest_length * self.params.max_stretch;
                if len <= maximum {
                    continue;
                }
                let dir = delta / len;
                let overlap = len - maximum;
                self.position[c.a as usize] = x0 + dir * (overlap * w0 / total);
                self.position[c.b as usize] = x1 - dir * (overlap * w1 / total);
                corrected = true;
            }
            if !corrected {
                break;
            }
        }
    }
    fn update_velocities(&mut self, dt: f32) {
        for i in 0..self.position.len() {
            if self.pinned[i] != 0 {
                self.velocity[i] = Vec3::zero();
                continue;
            }
            self.velocity[i] = (self.position[i] - self.previous[i]) / dt;
            let speed = self.velocity[i].length();
            if speed > self.params.max_speed && speed > 0.0 {
                self.velocity[i] *= self.params.max_speed / speed;
            }
            if self.contact[i] != 0 {
                let n = self.contact_normal[i].normalized();
                let ns = self.velocity[i].dot(n);
                if ns < 0.0 {
                    self.velocity[i] -= n * ns;
                }
                let tangential = self.velocity[i] - n * self.velocity[i].dot(n);
                self.velocity[i] -= tangential * self.params.friction;
            }
        }
    }
    pub fn wake(&mut self) {
        self.sleeping = false;
        self.sleep_counter = 0;
        self.steps_since_wake = 0;
        self.stats.sleeping = false;
    }
    pub fn sleep(&mut self) {
        self.sleeping = true;
        self.sleep_counter = self.params.sleep_frames;
        self.velocity.iter_mut().for_each(|v| *v = Vec3::zero());
        self.stats.sleeping = true;
    }
    pub fn reset(&mut self) {
        self.reset_to_goal();
    }
    fn reset_to_goal(&mut self) {
        if self.goal.len() != self.position.len() {
            return;
        }
        for i in 0..self.position.len() {
            self.position[i] = self.goal[i];
            self.previous[i] = self.goal[i];
            self.velocity[i] = Vec3::zero();
            if i < self.contact.len() {
                self.contact[i] = 0;
            }
        }
        self.reset_count += 1;
        self.stats.resets = self.reset_count;
        self.wake();
    }
    fn compute_normals(&mut self) {
        let count = self.position.len();
        if count == 0 {
            return;
        }
        if self.normal.len() != count {
            self.normal = vec![Vec3::zero(); count];
        }
        self.normal.iter_mut().for_each(|n| *n = Vec3::zero());
        let mut t = 0;
        while t + 2 < self.indices.len() {
            let (i0, i1, i2) = (
                self.indices[t] as usize,
                self.indices[t + 1] as usize,
                self.indices[t + 2] as usize,
            );
            if i0 < count && i1 < count && i2 < count {
                let face = (self.position[i1] - self.position[i0])
                    .cross(self.position[i2] - self.position[i0]);
                self.normal[i0] += face;
                self.normal[i1] += face;
                self.normal[i2] += face;
            }
            t += 3;
        }
        for i in 0..count {
            let s = self.normal[i].length_squared();
            if s > 1e-16 {
                self.normal[i] /= s.sqrt();
            } else if self.rest_normal.len() == count {
                self.normal[i] = self.rest_normal[i];
            } else {
                self.normal[i] = Vec3::unit_y();
            }
        }
    }
    fn validate_state(&mut self) {
        for i in 0..self.position.len() {
            if !self.position[i].is_finite() {
                self.position[i] = self.rest[i];
                self.velocity[i] = Vec3::zero();
            }
        }
    }
    fn update_stats(&mut self) {
        let mut max_stretch = 1.0f32;
        for c in &self.constraints {
            if c.rest_length > MIN_LENGTH {
                let cur = (self.position[c.a as usize] - self.position[c.b as usize]).length();
                max_stretch = max_stretch.max(cur / c.rest_length);
            }
        }
        self.stats.max_stretch = max_stretch;
        self.stats.max_speed = self
            .velocity
            .iter()
            .map(|v| v.length())
            .fold(0.0f32, f32::max);
        self.stats.step_ms = 0.0;
    }
    pub fn state_hash(&self) -> u64 {
        let mut h: u64 = 1469598103934665603;
        let mut mix = |v: u32| {
            h ^= v as u64;
            h = h.wrapping_mul(1099511628211);
        };
        for p in &self.position {
            mix(p.x.to_bits());
            mix(p.y.to_bits());
            mix(p.z.to_bits());
        }
        for v in &self.velocity {
            mix(v.x.to_bits());
            mix(v.y.to_bits());
            mix(v.z.to_bits());
        }
        h
    }

    fn build_constraints(&mut self) {
        self.constraints.clear();
        self.bends.clear();
        struct EdgeRef {
            key: u64,
            a: u32,
            b: u32,
            opposite: u32,
        }
        let mut refs: Vec<EdgeRef> = Vec::new();
        let mut t = 0;
        while t + 2 < self.indices.len() {
            let idx = [self.indices[t], self.indices[t + 1], self.indices[t + 2]];
            t += 3;
            if idx[0] == idx[1] || idx[0] == idx[2] || idx[1] == idx[2] {
                continue;
            }
            let (a, b, c) = (
                self.rest[idx[0] as usize],
                self.rest[idx[1] as usize],
                self.rest[idx[2] as usize],
            );
            if (b - a).cross(c - a).length_squared() < 1e-16 {
                continue;
            }
            for corner in 0..3 {
                let first = idx[corner];
                let second = idx[(corner + 1) % 3];
                let opposite = idx[(corner + 2) % 3];
                refs.push(EdgeRef {
                    key: edge_key(first, second),
                    a: first.min(second),
                    b: first.max(second),
                    opposite,
                });
            }
        }
        refs.sort_by(|x, y| x.key.cmp(&y.key).then_with(|| x.opposite.cmp(&y.opposite)));
        let mut begin = 0;
        while begin < refs.len() {
            let mut end = begin + 1;
            while end < refs.len() && refs[end].key == refs[begin].key {
                end += 1;
            }
            let first = &refs[begin];
            let edge_length = self.rest[first.a as usize].distance(self.rest[first.b as usize]);
            if edge_length > MIN_LENGTH {
                self.constraints.push(Constraint {
                    a: first.a,
                    b: first.b,
                    rest_length: edge_length,
                    compliance: self.params.edge_compliance,
                    kind: ConstraintKind::Edge,
                    lambda: 0.0,
                });
            }
            if end - begin == 2 && refs[begin].opposite != refs[begin + 1].opposite {
                let (c, d) = (refs[begin].opposite, refs[begin + 1].opposite);
                let shear_length = self.rest[c as usize].distance(self.rest[d as usize]);
                if shear_length > MIN_LENGTH && edge_length >= shear_length * 0.999 {
                    self.constraints.push(Constraint {
                        a: c,
                        b: d,
                        rest_length: shear_length,
                        compliance: self.params.shear_compliance,
                        kind: ConstraintKind::Shear,
                        lambda: 0.0,
                    });
                }
            }
            begin = end;
        }
        // Bend: straight two-edge paths not already constrained.
        let excluded: HashSet<u64> = self
            .constraints
            .iter()
            .map(|c| edge_key(c.a, c.b))
            .collect();
        let adjacency = self.edge_adjacency();
        let mut bend_keys: Vec<u64> = Vec::new();
        for v in 0..self.rest.len() {
            for &middle in &adjacency[v] {
                for &other in &adjacency[middle as usize] {
                    if other as usize <= v {
                        continue;
                    }
                    let key = edge_key(v as u32, other);
                    if excluded.contains(&key) {
                        continue;
                    }
                    let e1 = self.rest[middle as usize] - self.rest[v];
                    let e2 = self.rest[other as usize] - self.rest[middle as usize];
                    let (l1, l2) = (e1.length(), e2.length());
                    if l1 <= MIN_LENGTH || l2 <= MIN_LENGTH {
                        continue;
                    }
                    if e1.dot(e2) < 0.95 * l1 * l2 {
                        continue;
                    }
                    bend_keys.push(key);
                }
            }
        }
        bend_keys.sort();
        bend_keys.dedup();
        for key in bend_keys {
            let (a, b) = ((key >> 32) as u32, key as u32);
            let rest_length = self.rest[a as usize].distance(self.rest[b as usize]);
            if rest_length > MIN_LENGTH {
                self.bends.push(BendConstraint {
                    a,
                    b,
                    rest_length,
                    compliance: self.params.bend_compliance,
                    lambda: 0.0,
                });
            }
        }
        self.stats.edge_constraints = self
            .constraints
            .iter()
            .filter(|c| c.kind == ConstraintKind::Edge)
            .count() as u32;
        self.stats.shear_constraints = self
            .constraints
            .iter()
            .filter(|c| c.kind == ConstraintKind::Shear)
            .count() as u32;
        self.stats.bend_constraints = self.bends.len() as u32;
    }
    fn edge_adjacency(&self) -> Vec<Vec<u32>> {
        let mut adj = vec![Vec::new(); self.rest.len()];
        for c in &self.constraints {
            if c.kind == ConstraintKind::Edge {
                adj[c.a as usize].push(c.b);
                adj[c.b as usize].push(c.a);
            }
        }
        adj
    }
    fn build_tethers(&mut self) {
        self.tether_anchor.clear();
        self.tether_length.clear();
        if !self.params.enable_lra || self.params.tether_scale <= 0.0 || self.pinned_count == 0 {
            return;
        }
        let count = self.rest.len();
        let adjacency = self.edge_adjacency();
        let mut anchor = vec![INVALID_VERTEX; count];
        let mut queue: std::collections::VecDeque<u32> = std::collections::VecDeque::new();
        for (i, &pinned) in self.pinned.iter().enumerate() {
            if pinned != 0 {
                anchor[i] = i as u32;
                queue.push_back(i as u32);
            }
        }
        while let Some(v) = queue.pop_front() {
            for &nb in &adjacency[v as usize] {
                if anchor[nb as usize] == INVALID_VERTEX {
                    anchor[nb as usize] = anchor[v as usize];
                    queue.push_back(nb);
                }
            }
        }
        self.tether_anchor = anchor;
        self.tether_length = vec![0.0; count];
        for i in 0..count {
            let a = self.tether_anchor[i];
            if a != INVALID_VERTEX {
                let d = self.rest[i].distance(self.rest[a as usize]);
                self.tether_length[i] = d * self.params.tether_scale;
            }
        }
    }
}
