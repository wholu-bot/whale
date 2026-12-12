//! Lag compensation: capsule history rings, rewind policy, capsule raycast
//! and hitscan validation. Ported from `NetLagCompensation.h/.cpp`.

use std::collections::HashMap;

use crate::types::{Quat, Vec3};

pub type PlayerId = u32;
pub type NetTick = u32;
pub const kInvalidPlayer: PlayerId = u32::MAX;

#[derive(Clone, Copy, Debug)]
pub struct CapsuleTransform {
    pub feet: Vec3,
    pub rotation: Quat,
    pub radius: f32,
    pub half_height: f32,
    pub alive: bool,
}

impl Default for CapsuleTransform {
    fn default() -> Self {
        Self {
            feet: Vec3::default(),
            rotation: Quat::identity(),
            radius: 0.30,
            half_height: 0.60,
            alive: true,
        }
    }
}

impl CapsuleTransform {
    #[must_use]
    pub fn axis(&self) -> Vec3 {
        self.rotation.rotate(Vec3::unit_y())
    }

    #[must_use]
    pub fn center(&self) -> Vec3 {
        let axis = self.axis();
        let reach = self.half_height + self.radius;
        Vec3 {
            x: self.feet.x + axis.x * reach,
            y: self.feet.y + axis.y * reach,
            z: self.feet.z + axis.z * reach,
        }
    }

    #[must_use]
    pub fn segment_a(&self) -> Vec3 {
        let axis = self.axis();
        let center = self.center();
        Vec3 {
            x: center.x + axis.x * self.half_height,
            y: center.y + axis.y * self.half_height,
            z: center.z + axis.z * self.half_height,
        }
    }

    #[must_use]
    pub fn segment_b(&self) -> Vec3 {
        let axis = self.axis();
        let center = self.center();
        Vec3 {
            x: center.x - axis.x * self.half_height,
            y: center.y - axis.y * self.half_height,
            z: center.z - axis.z * self.half_height,
        }
    }

    #[must_use]
    pub fn as_sphere(center: Vec3, radius: f32) -> Self {
        Self {
            feet: center,
            rotation: Quat::identity(),
            radius,
            half_height: 0.0,
            alive: true,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct HistorySample {
    pub tick: NetTick,
    pub time: f64,
    pub capsule: CapsuleTransform,
}

#[derive(Clone, Copy, Debug)]
pub struct RewindSample {
    pub capsule: CapsuleTransform,
    pub tick: NetTick,
    pub time: f64,
    pub alpha: f32,
    pub interpolated: bool,
    pub clamped: bool,
    pub found: bool,
}

impl Default for RewindSample {
    fn default() -> Self {
        Self {
            capsule: CapsuleTransform::default(),
            tick: 0,
            time: 0.0,
            alpha: 0.0,
            interpolated: false,
            clamped: false,
            found: false,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct RewindPolicy {
    pub max_rewind_seconds: f64,
    pub interpolation_delay_seconds: f64,
    pub max_claim_error_meters: f64,
    pub max_rtt_seconds: f64,
}

impl Default for RewindPolicy {
    fn default() -> Self {
        Self {
            max_rewind_seconds: 0.250,
            interpolation_delay_seconds: 0.100,
            max_claim_error_meters: 0.05,
            max_rtt_seconds: 1.0,
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct RewindTargetTime {
    pub requested_time: f64,
    pub target_time: f64,
    pub rewind_seconds: f64,
    pub clamped_by_policy: bool,
}

#[must_use]
pub fn compute_rewind_time(
    policy: &RewindPolicy,
    server_time: f64,
    rtt_seconds: f64,
) -> RewindTargetTime {
    let server_time = if server_time.is_finite() {
        server_time
    } else {
        0.0
    };
    let rtt = if rtt_seconds.is_finite() && rtt_seconds >= 0.0 {
        rtt_seconds
    } else {
        0.0
    };
    let max_rewind = policy.max_rewind_seconds.max(0.0);
    let interpolation_delay = policy.interpolation_delay_seconds.max(0.0);
    let requested = server_time - rtt * 0.5 - interpolation_delay;
    let mut target = requested;
    let mut clamped = false;
    if target > server_time {
        target = server_time;
    }
    if server_time - target > max_rewind {
        target = server_time - max_rewind;
        clamped = true;
    }
    RewindTargetTime {
        requested_time: requested,
        target_time: target,
        rewind_seconds: server_time - target,
        clamped_by_policy: clamped,
    }
}

fn finite_vec(value: Vec3) -> bool {
    value.x.is_finite() && value.y.is_finite() && value.z.is_finite()
}

fn finite_capsule(capsule: &CapsuleTransform) -> bool {
    finite_vec(capsule.feet)
        && capsule.rotation.x.is_finite()
        && capsule.rotation.y.is_finite()
        && capsule.rotation.z.is_finite()
        && capsule.rotation.w.is_finite()
        && capsule.radius.is_finite()
        && capsule.half_height.is_finite()
        && capsule.radius > 0.0
        && capsule.half_height >= 0.0
}

#[derive(Default)]
struct PlayerRing {
    id: PlayerId,
    samples: Vec<HistorySample>,
    head: usize,
    count: usize,
}

impl PlayerRing {
    fn at(&self, chronological_index: usize) -> &HistorySample {
        let capacity = self.samples.len();
        let index = (self.head + capacity - self.count + 1 + chronological_index) % capacity;
        &self.samples[index]
    }
}

pub struct CapsuleHistory {
    players: Vec<PlayerRing>,
    ticks: u32,
    max_players: u32,
    tick_seconds: f64,
}

impl Default for CapsuleHistory {
    fn default() -> Self {
        Self::new(60, 16, 1.0 / 60.0)
    }
}

impl CapsuleHistory {
    #[must_use]
    pub fn new(ticks: u32, max_players: u32, tick_seconds: f64) -> Self {
        Self {
            players: Vec::new(),
            ticks: ticks.max(1),
            max_players: max_players.max(1),
            tick_seconds: if tick_seconds.is_finite() && tick_seconds > 0.0 {
                tick_seconds.clamp(0.001, 1.0)
            } else {
                1.0 / 60.0
            },
        }
    }

    fn find(&self, player: PlayerId) -> Option<&PlayerRing> {
        self.players.iter().find(|ring| ring.id == player)
    }

    fn find_mut(&mut self, player: PlayerId) -> Option<&mut PlayerRing> {
        self.players.iter_mut().find(|ring| ring.id == player)
    }

    pub fn record(
        &mut self,
        player: PlayerId,
        tick: NetTick,
        server_time: f64,
        capsule: CapsuleTransform,
    ) -> bool {
        if player == kInvalidPlayer || !server_time.is_finite() || !finite_capsule(&capsule) {
            return false;
        }
        if self.find(player).is_none() {
            if self.players.len() >= self.max_players as usize {
                return false;
            }
            self.players.push(PlayerRing {
                id: player,
                samples: vec![
                    HistorySample {
                        tick: 0,
                        time: 0.0,
                        capsule: CapsuleTransform::default(),
                    };
                    self.ticks as usize
                ],
                head: 0,
                count: 0,
            });
        }
        let ring = self.find_mut(player).unwrap();
        let sample = HistorySample {
            tick,
            time: server_time,
            capsule,
        };
        if ring.count == 0 {
            ring.head = 0;
            ring.samples[0] = sample;
            ring.count = 1;
            return true;
        }
        let newest_tick = ring.at(ring.count - 1).tick;
        if tick == newest_tick {
            ring.samples[ring.head] = sample;
            return true;
        }
        if tick < newest_tick {
            return false;
        }
        let capacity = ring.samples.len();
        let next = (ring.head + 1) % capacity;
        ring.head = next;
        ring.samples[next] = sample;
        if ring.count < capacity {
            ring.count += 1;
        }
        true
    }

    pub fn remove(&mut self, player: PlayerId) {
        self.players.retain(|ring| ring.id != player);
    }

    pub fn clear(&mut self) {
        self.players.clear();
    }

    #[must_use]
    pub fn sample(&self, player: PlayerId, target_time: f64) -> Option<RewindSample> {
        let ring = self.find(player)?;
        if ring.count == 0 || !target_time.is_finite() {
            return None;
        }
        let oldest = ring.at(0);
        let newest = ring.at(ring.count - 1);
        if target_time <= oldest.time {
            return Some(RewindSample {
                capsule: oldest.capsule,
                tick: oldest.tick,
                time: oldest.time,
                alpha: 0.0,
                interpolated: false,
                clamped: target_time < oldest.time,
                found: true,
            });
        }
        if target_time >= newest.time {
            return Some(RewindSample {
                capsule: newest.capsule,
                tick: newest.tick,
                time: newest.time,
                alpha: 0.0,
                interpolated: false,
                clamped: target_time > newest.time + self.tick_seconds,
                found: true,
            });
        }
        for index in 0..ring.count.saturating_sub(1) {
            let first = ring.at(index);
            let second = ring.at(index + 1);
            if target_time < first.time || target_time > second.time {
                continue;
            }
            let span = second.time - first.time;
            let alpha = if span > 0.0 {
                ((target_time - first.time) / span) as f32
            } else {
                0.0
            };
            let lerp = |a: f32, b: f32| a + (b - a) * alpha;
            let capsule = CapsuleTransform {
                feet: Vec3 {
                    x: lerp(first.capsule.feet.x, second.capsule.feet.x),
                    y: lerp(first.capsule.feet.y, second.capsule.feet.y),
                    z: lerp(first.capsule.feet.z, second.capsule.feet.z),
                },
                rotation: Quat::slerp(first.capsule.rotation, second.capsule.rotation, alpha),
                radius: lerp(first.capsule.radius, second.capsule.radius),
                half_height: lerp(first.capsule.half_height, second.capsule.half_height),
                alive: first.capsule.alive && second.capsule.alive,
            };
            return Some(RewindSample {
                capsule,
                tick: if alpha >= 1.0 {
                    second.tick
                } else {
                    first.tick
                },
                time: target_time,
                alpha,
                interpolated: alpha > 0.0 && alpha < 1.0,
                clamped: false,
                found: true,
            });
        }
        Some(RewindSample {
            capsule: newest.capsule,
            tick: newest.tick,
            time: newest.time,
            alpha: 0.0,
            interpolated: false,
            clamped: false,
            found: true,
        })
    }

    #[must_use]
    pub fn latest(&self, player: PlayerId) -> Option<RewindSample> {
        let ring = self.find(player)?;
        if ring.count == 0 {
            return None;
        }
        let newest = ring.at(ring.count - 1);
        Some(RewindSample {
            capsule: newest.capsule,
            tick: newest.tick,
            time: newest.time,
            alpha: 0.0,
            interpolated: false,
            clamped: false,
            found: true,
        })
    }

    #[must_use]
    pub fn player_ids(&self) -> Vec<PlayerId> {
        self.players
            .iter()
            .filter(|ring| ring.id != kInvalidPlayer)
            .map(|ring| ring.id)
            .collect()
    }

    #[must_use]
    pub fn sample_count(&self, player: PlayerId) -> u32 {
        self.find(player).map_or(0, |ring| ring.count as u32)
    }

    #[must_use]
    pub fn span_seconds(&self) -> f64 {
        let mut span = 0.0f64;
        for ring in &self.players {
            if ring.count >= 2 {
                span = span.max(ring.at(ring.count - 1).time - ring.at(0).time);
            }
        }
        span
    }

    #[must_use]
    pub fn ticks(&self) -> u32 {
        self.ticks
    }

    #[must_use]
    pub fn tick_seconds(&self) -> f64 {
        self.tick_seconds
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Ray {
    pub origin: Vec3,
    pub direction: Vec3,
    pub max_distance: f32,
}

impl Default for Ray {
    fn default() -> Self {
        Self {
            origin: Vec3::default(),
            direction: Vec3::unit_z(),
            max_distance: 200.0,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct CapsuleRayHit {
    pub hit: bool,
    pub distance: f32,
    pub point: Vec3,
    pub normal: Vec3,
}

impl Default for CapsuleRayHit {
    fn default() -> Self {
        Self {
            hit: false,
            distance: 0.0,
            point: Vec3::default(),
            normal: Vec3::unit_y(),
        }
    }
}

const RAY_EPSILON: f32 = 1e-6;

#[derive(Default)]
struct Candidate {
    found: bool,
    distance: f32,
    point: Vec3,
    normal: Vec3,
}

fn sub(a: Vec3, b: Vec3) -> Vec3 {
    Vec3 {
        x: a.x - b.x,
        y: a.y - b.y,
        z: a.z - b.z,
    }
}
fn add(a: Vec3, b: Vec3) -> Vec3 {
    Vec3 {
        x: a.x + b.x,
        y: a.y + b.y,
        z: a.z + b.z,
    }
}
fn scale(a: Vec3, s: f32) -> Vec3 {
    Vec3 {
        x: a.x * s,
        y: a.y * s,
        z: a.z * s,
    }
}

fn consider(
    candidate: &mut Candidate,
    distance: f32,
    point: Vec3,
    normal: Vec3,
    max_distance: f32,
) {
    if distance.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater)
        && distance.partial_cmp(&0.0) != Some(std::cmp::Ordering::Equal)
        || distance > max_distance
    {
        return;
    }
    if candidate.found && distance >= candidate.distance {
        return;
    }
    candidate.found = true;
    candidate.distance = distance;
    candidate.point = point;
    candidate.normal = normal;
}

fn closest_on_segment(point: Vec3, a: Vec3, b: Vec3) -> Vec3 {
    let ba = sub(b, a);
    let length_squared = ba.dot(ba);
    if length_squared <= RAY_EPSILON {
        return a;
    }
    let t = (sub(point, a).dot(ba) / length_squared).clamp(0.0, 1.0);
    add(a, scale(ba, t))
}

#[must_use]
pub fn raycast_capsule(ray: &Ray, capsule: &CapsuleTransform) -> CapsuleRayHit {
    let mut result = CapsuleRayHit::default();
    if !finite_vec(ray.origin)
        || !finite_vec(ray.direction)
        || !ray.max_distance.is_finite()
        || ray.max_distance <= 0.0
        || !finite_capsule(capsule)
    {
        return result;
    }
    let direction_length_squared = ray.direction.dot(ray.direction);
    if direction_length_squared.partial_cmp(&RAY_EPSILON) != Some(std::cmp::Ordering::Greater) {
        return result;
    }
    let direction = scale(ray.direction, 1.0 / direction_length_squared.sqrt());

    let a = capsule.segment_a();
    let b = capsule.segment_b();
    let ba = sub(b, a);
    let baba = ba.dot(ba);
    let radius_squared = capsule.radius * capsule.radius;
    let max_distance = ray.max_distance;

    let closest = closest_on_segment(ray.origin, a, b);
    let offset = sub(ray.origin, closest);
    if offset.dot(offset) <= radius_squared {
        result.hit = true;
        result.distance = 0.0;
        result.point = ray.origin;
        result.normal = if offset.dot(offset) > RAY_EPSILON {
            offset.normalized()
        } else {
            Vec3::unit_y()
        };
        return result;
    }

    let mut candidate = Candidate::default();

    if baba > RAY_EPSILON {
        let oa = sub(ray.origin, a);
        let bard = ba.dot(direction);
        let baoa = ba.dot(oa);
        let direction_perp = sub(direction, scale(ba, bard / baba));
        let oa_perp = sub(oa, scale(ba, baoa / baba));
        let qa = direction_perp.dot(direction_perp);
        let qb = 2.0 * direction_perp.dot(oa_perp);
        let qc = oa_perp.dot(oa_perp) - radius_squared;
        if qa > RAY_EPSILON {
            let discriminant = qb * qb - 4.0 * qa * qc;
            if discriminant >= 0.0 {
                let root = discriminant.sqrt();
                let t = (-qb - root) / (2.0 * qa);
                if t >= 0.0 {
                    let axial = (baoa + t * bard) / baba;
                    if (0.0..=1.0).contains(&axial) {
                        let point = add(ray.origin, scale(direction, t));
                        let axis_point = add(a, scale(ba, axial));
                        consider(
                            &mut candidate,
                            t,
                            point,
                            sub(point, axis_point).normalized(),
                            max_distance,
                        );
                    }
                }
            }
        }
    }

    let sphere_hit = |candidate: &mut Candidate, center: Vec3, outward: Vec3| {
        let oc = sub(ray.origin, center);
        let half_b = direction.dot(oc);
        let c = oc.dot(oc) - radius_squared;
        let discriminant = half_b * half_b - c;
        if discriminant < 0.0 {
            return;
        }
        let root = discriminant.sqrt();
        for t in [-half_b - root, -half_b + root] {
            if t < 0.0 || t > max_distance {
                continue;
            }
            let point = add(ray.origin, scale(direction, t));
            if baba > RAY_EPSILON && sub(point, center).dot(outward) < -RAY_EPSILON {
                continue;
            }
            consider(
                candidate,
                t,
                point,
                sub(point, center).normalized(),
                max_distance,
            );
        }
    };

    if baba > RAY_EPSILON {
        let axis = ba.normalized();
        sphere_hit(&mut candidate, a, scale(axis, -1.0));
        sphere_hit(&mut candidate, b, axis);
    } else {
        sphere_hit(&mut candidate, a, Vec3::unit_y());
    }

    if !candidate.found {
        return result;
    }
    result.hit = true;
    result.distance = candidate.distance;
    result.point = candidate.point;
    result.normal = if candidate.normal.dot(direction) > 0.0 {
        scale(candidate.normal, -1.0)
    } else {
        candidate.normal
    };
    result
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HitRejectReason {
    None,
    InvalidRay,
    NoTargets,
    NoHistory,
    ShooterOnly,
}

#[derive(Clone, Copy, Debug)]
pub struct HitscanRequest {
    pub shooter: PlayerId,
    pub origin: Vec3,
    pub direction: Vec3,
    pub max_distance: f32,
    pub server_time: f64,
    pub rtt_seconds: f64,
}

impl Default for HitscanRequest {
    fn default() -> Self {
        Self {
            shooter: kInvalidPlayer,
            origin: Vec3::default(),
            direction: Vec3::unit_z(),
            max_distance: 200.0,
            server_time: 0.0,
            rtt_seconds: 0.0,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct HitClaim {
    pub target: PlayerId,
    pub point: Vec3,
}

#[derive(Clone, Debug)]
pub struct HitValidation {
    pub hit: bool,
    pub target: PlayerId,
    pub point: Vec3,
    pub normal: Vec3,
    pub distance: f32,
    pub rewound_tick: NetTick,
    pub requested_time: f64,
    pub rewound_time: f64,
    pub rewind_seconds: f64,
    pub clamped_by_policy: bool,
    pub clamped_by_history: bool,
    pub interpolated: bool,
    pub reject: HitRejectReason,
    pub claim_checked: bool,
    pub claim_accepted: bool,
    pub claim_error_meters: f64,
    pub targets_considered: u32,
    pub targets_with_history: u32,
    pub shooter_skips: u32,
}

impl Default for HitValidation {
    fn default() -> Self {
        Self {
            hit: false,
            target: kInvalidPlayer,
            point: Vec3::default(),
            normal: Vec3::unit_y(),
            distance: 0.0,
            rewound_tick: 0,
            requested_time: 0.0,
            rewound_time: 0.0,
            rewind_seconds: 0.0,
            clamped_by_policy: false,
            clamped_by_history: false,
            interpolated: false,
            reject: HitRejectReason::None,
            claim_checked: false,
            claim_accepted: false,
            claim_error_meters: 0.0,
            targets_considered: 0,
            targets_with_history: 0,
            shooter_skips: 0,
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct HitValidationMetrics {
    pub requests: u64,
    pub hits: u64,
    pub misses: u64,
    pub rejected: u64,
    pub shooter_skips: u64,
    pub policy_clamps: u64,
    pub history_clamps: u64,
    pub interpolated_samples: u64,
    pub missing_history: u64,
    pub claim_checks: u64,
    pub claims_accepted: u64,
    pub claims_rejected: u64,
    pub total_rewind_seconds: f64,
    pub max_rewind_seconds: f64,
    pub max_claim_error_meters: f64,
}

pub struct HitValidator {
    policy: RewindPolicy,
    metrics: HitValidationMetrics,
}

impl Default for HitValidator {
    fn default() -> Self {
        Self::new(RewindPolicy::default())
    }
}

impl HitValidator {
    #[must_use]
    pub fn new(policy: RewindPolicy) -> Self {
        Self {
            policy,
            metrics: HitValidationMetrics::default(),
        }
    }

    #[must_use]
    pub fn metrics(&self) -> &HitValidationMetrics {
        &self.metrics
    }

    pub fn reset_metrics(&mut self) {
        self.metrics = HitValidationMetrics::default();
    }

    fn note(&mut self, result: &HitValidation) {
        self.metrics.requests += 1;
        if result.hit {
            self.metrics.hits += 1;
        } else {
            self.metrics.misses += 1;
        }
        if result.reject != HitRejectReason::None {
            self.metrics.rejected += 1;
        }
        self.metrics.shooter_skips += u64::from(result.shooter_skips);
        if result.clamped_by_policy {
            self.metrics.policy_clamps += 1;
        }
        if result.clamped_by_history {
            self.metrics.history_clamps += 1;
        }
        if result.interpolated {
            self.metrics.interpolated_samples += 1;
        }
        self.metrics.total_rewind_seconds += result.rewind_seconds;
        self.metrics.max_rewind_seconds =
            self.metrics.max_rewind_seconds.max(result.rewind_seconds);
        if result.claim_checked {
            self.metrics.claim_checks += 1;
            if result.claim_accepted {
                self.metrics.claims_accepted += 1;
            } else {
                self.metrics.claims_rejected += 1;
            }
            self.metrics.max_claim_error_meters = self
                .metrics
                .max_claim_error_meters
                .max(result.claim_error_meters);
        }
    }

    pub fn validate(
        &mut self,
        history: &CapsuleHistory,
        request: &HitscanRequest,
        claim: Option<&HitClaim>,
    ) -> HitValidation {
        let mut result = HitValidation::default();
        if !finite_vec(request.origin)
            || !finite_vec(request.direction)
            || !request.max_distance.is_finite()
            || request.max_distance <= 0.0
            || !request.server_time.is_finite()
            || !request.rtt_seconds.is_finite()
            || request.rtt_seconds < 0.0
        {
            result.reject = HitRejectReason::InvalidRay;
            self.note(&result);
            return result;
        }
        let rtt = request.rtt_seconds.min(self.policy.max_rtt_seconds);
        let target = compute_rewind_time(&self.policy, request.server_time, rtt);
        result.requested_time = target.requested_time;
        result.rewound_time = target.target_time;
        result.rewind_seconds = target.rewind_seconds;
        result.clamped_by_policy = target.clamped_by_policy;

        let mut ids = history.player_ids();
        if ids.is_empty() {
            result.reject = HitRejectReason::NoTargets;
            self.note(&result);
            return result;
        }
        ids.sort_unstable();
        let ray = Ray {
            origin: request.origin,
            direction: request.direction.normalized(),
            max_distance: request.max_distance,
        };
        let mut best: Option<(f32, PlayerId, CapsuleRayHit, RewindSample)> = None;
        for id in ids {
            if id == request.shooter {
                result.shooter_skips += 1;
                continue;
            }
            result.targets_considered += 1;
            let Some(sample) = history.sample(id, target.target_time) else {
                self.metrics.missing_history += 1;
                continue;
            };
            if sample.clamped {
                self.metrics.missing_history += 1;
                continue;
            }
            result.targets_with_history += 1;
            if !sample.capsule.alive {
                continue;
            }
            let hit = raycast_capsule(&ray, &sample.capsule);
            if !hit.hit {
                continue;
            }
            let better = match &best {
                None => true,
                Some((best_distance, _, _, _)) => hit.distance < *best_distance - 1e-5,
            };
            if better {
                best = Some((hit.distance, id, hit, sample));
            }
        }
        if let Some((_, target_id, hit, sample)) = best {
            result.hit = true;
            result.target = target_id;
            result.point = hit.point;
            result.normal = hit.normal;
            result.distance = hit.distance;
            result.rewound_tick = sample.tick;
            result.clamped_by_history = sample.clamped;
            result.interpolated = sample.interpolated;
            if let Some(claim) = claim {
                result.claim_checked = true;
                let error = sub(claim.point, hit.point).length_squared().sqrt() as f64;
                result.claim_error_meters = error;
                result.claim_accepted =
                    claim.target == target_id && error <= self.policy.max_claim_error_meters;
            }
        }
        self.note(&result);
        result
    }
}

// Kept for callers that index histories by player id in a map.
pub type HistoryMap = HashMap<PlayerId, CapsuleHistory>;
