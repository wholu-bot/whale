//! Destruction settings/component + pure damage/eviction helpers, ported
//! from `DestructionSystem.h` and `DestructibleComponent.h`. The Jolt
//! runtime (debris bodies, contact ingestion) stays in C++.

use crate::math::{Quat, Vec3};
use crate::types::{BodyHandle, DestructibleHandle};

pub const K_MAX_PENDING_DESTRUCTION_EVENTS: usize = 4096;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum DebrisEvictionPolicy {
    #[default]
    OldestFirst = 0,
    SmallestFirst = 1,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DestructibleSettings {
    pub health: f32,
    pub impact_threshold: f32,
    pub damage_per_impulse: f32,
    pub break_impulse: f32,
    pub max_live_debris: u32,
    pub debris_lifetime: f32,
    pub eviction_distance: f32,
    pub sleep_grace: f32,
    pub eviction_policy: DebrisEvictionPolicy,
    pub inherit_velocity: bool,
    pub evict_when_asleep: bool,
    pub allow_secondary_fracture: bool,
    pub chunk_health_per_kg: f32,
}
impl Default for DestructibleSettings {
    fn default() -> Self {
        Self {
            health: 0.0,
            impact_threshold: 0.0,
            damage_per_impulse: 1.0,
            break_impulse: 2.0,
            max_live_debris: 64,
            debris_lifetime: 10.0,
            eviction_distance: 100.0,
            sleep_grace: 2.0,
            eviction_policy: DebrisEvictionPolicy::OldestFirst,
            inherit_velocity: true,
            evict_when_asleep: true,
            allow_secondary_fracture: true,
            chunk_health_per_kg: 40.0,
        }
    }
}
impl DestructibleSettings {
    /// Effective health: per-instance override, else the asset threshold.
    pub fn effective_health(&self, asset_break_threshold: f32) -> f32 {
        if self.health > 0.0 {
            self.health
        } else {
            asset_break_threshold
        }
    }
    /// Damage from an impulse magnitude: per-N*s above the threshold.
    pub fn damage_from_impulse(&self, impulse: f32) -> f32 {
        (impulse - self.impact_threshold).max(0.0) * self.damage_per_impulse
    }
    /// Chunk health derived from mass when authored health is 0.
    pub fn chunk_health(&self, authored_health: f32, mass: f32) -> f32 {
        if authored_health > 0.0 {
            authored_health
        } else {
            mass * self.chunk_health_per_kg
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum DebrisEvictionReason {
    #[default]
    Lifetime = 0,
    Distance = 1,
    Sleep = 2,
    Budget = 3,
    BodyLost = 4,
    Removed = 5,
    Fractured = 6,
}

/// Pick the next debris serial to evict. `candidates` are (serial, mass).
/// OldestFirst removes the lowest serial; SmallestFirst the lowest mass,
/// ties by lowest serial (both deterministic).
pub fn pick_eviction(candidates: &[(u64, f32)], policy: DebrisEvictionPolicy) -> Option<u64> {
    match policy {
        DebrisEvictionPolicy::OldestFirst => candidates.iter().map(|c| c.0).min(),
        DebrisEvictionPolicy::SmallestFirst => candidates
            .iter()
            .min_by(|a, b| {
                a.1.partial_cmp(&b.1)
                    .unwrap_or(std::cmp::Ordering::Equal)
                    .then_with(|| a.0.cmp(&b.0))
            })
            .map(|c| c.0),
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RadialField {
    pub center: Vec3,
    pub radius: f32,
    pub impulse: f32,
    pub damage_scale: f32,
    pub upward_bias: f32,
    pub max_targets: u32,
    pub affect_intact: bool,
    pub affect_debris: bool,
}
impl Default for RadialField {
    fn default() -> Self {
        Self {
            center: Vec3::zero(),
            radius: 0.0,
            impulse: 0.0,
            damage_scale: 1.0,
            upward_bias: 0.0,
            max_targets: 0,
            affect_intact: true,
            affect_debris: true,
        }
    }
}
impl RadialField {
    /// `(1 - distance/radius)^2` inside the radius, 0 outside.
    pub fn falloff_at(&self, point: Vec3) -> f32 {
        if self.radius <= 0.0 {
            return 0.0;
        }
        let d = (point - self.center).length();
        if d >= self.radius {
            0.0
        } else {
            let t = 1.0 - d / self.radius;
            t * t
        }
    }
    pub fn impulse_at(&self, point: Vec3) -> f32 {
        self.impulse * self.falloff_at(point)
    }
    /// Impulse direction: radial, blended toward +Y by `upward_bias`.
    pub fn direction_at(&self, point: Vec3) -> Vec3 {
        let delta = point - self.center;
        let radial = if delta.length_squared() > 1e-12 {
            delta.normalized()
        } else {
            Vec3::unit_y()
        };
        let bias = self.upward_bias.clamp(0.0, 1.0);
        let blended = radial * (1.0 - bias) + Vec3::unit_y() * bias;
        if blended.length_squared() > 1e-12 {
            blended.normalized()
        } else {
            Vec3::unit_y()
        }
    }
    pub fn impulse_vector_at(&self, point: Vec3) -> Vec3 {
        self.direction_at(point) * self.impulse_at(point)
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RadialFieldResult {
    pub intact_targets: u32,
    pub debris_targets: u32,
    pub debris_fractured: u32,
    pub total_impulse: f32,
}
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ContactIngestionResult {
    pub events_scanned: u32,
    pub events_routed: u32,
    pub intact_hits: u32,
    pub debris_hits: u32,
    pub breaks: u32,
    pub debris_fractured: u32,
    pub rejected: u32,
    pub damage: f32,
    pub impulse: f32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DebrisSnapshot {
    pub body: BodyHandle,
    pub serial: u64,
    pub destructible_user_data: u64,
    pub chunk_id: u32,
    pub depth: u8,
    pub position: Vec3,
    pub rotation: Quat,
    pub half_extents: Vec3,
    pub box_offset: Vec3,
    pub age: f32,
    pub asleep: bool,
}
impl Default for DebrisSnapshot {
    fn default() -> Self {
        Self {
            body: BodyHandle::default(),
            serial: 0,
            destructible_user_data: 0,
            chunk_id: 0,
            depth: 0,
            position: Vec3::zero(),
            rotation: Quat::identity(),
            half_extents: Vec3::new(0.5, 0.5, 0.5),
            box_offset: Vec3::zero(),
            age: 0.0,
            asleep: false,
        }
    }
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DebrisFadeEvent {
    pub serial: u64,
    pub destructible_user_data: u64,
    pub position: Vec3,
    pub rotation: Quat,
    pub half_extents: Vec3,
    pub box_offset: Vec3,
    pub age: f32,
    pub reason: DebrisEvictionReason,
}
impl Default for DebrisFadeEvent {
    fn default() -> Self {
        Self {
            serial: 0,
            destructible_user_data: 0,
            position: Vec3::zero(),
            rotation: Quat::identity(),
            half_extents: Vec3::new(0.5, 0.5, 0.5),
            box_offset: Vec3::zero(),
            age: 0.0,
            reason: DebrisEvictionReason::Lifetime,
        }
    }
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct HullColliderStats {
    pub hull_colliders: u64,
    pub box_colliders: u64,
    pub hull_fallbacks: u64,
}

// ---- ECS component (authored + runtime mirrors) ----
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DestructibleComponent {
    pub asset_hash: u64,
    pub health: f32,
    pub max_health: f32,
    pub impact_threshold: f32,
    pub damage_per_impulse: f32,
    pub break_impulse: f32,
    pub max_live_debris: u32,
    pub debris_lifetime: f32,
    pub eviction_distance: f32,
    pub eviction_policy: DebrisEvictionPolicy,
    pub inherit_velocity: bool,
    pub evict_when_asleep: bool,
    pub allow_secondary_fracture: bool,
    pub chunk_health_per_kg: f32,
    pub enabled: bool,
    // Runtime state (reset on load, never serialized).
    pub destructible: DestructibleHandle,
    pub pending_damage: f32,
    pub pending_impulse: Vec3,
    pub pending_impact_point: Vec3,
    pub request_break: bool,
    pub broken: bool,
    pub debris_count: u32,
    pub live_debris_mass: f32,
}
impl Default for DestructibleComponent {
    fn default() -> Self {
        Self {
            asset_hash: 0,
            health: 100.0,
            max_health: 100.0,
            impact_threshold: 0.0,
            damage_per_impulse: 1.0,
            break_impulse: 2.0,
            max_live_debris: 64,
            debris_lifetime: 10.0,
            eviction_distance: 100.0,
            eviction_policy: DebrisEvictionPolicy::OldestFirst,
            inherit_velocity: true,
            evict_when_asleep: true,
            allow_secondary_fracture: true,
            chunk_health_per_kg: 40.0,
            enabled: true,
            destructible: DestructibleHandle::default(),
            pending_damage: 0.0,
            pending_impulse: Vec3::zero(),
            pending_impact_point: Vec3::zero(),
            request_break: false,
            broken: false,
            debris_count: 0,
            live_debris_mass: 0.0,
        }
    }
}
impl DestructibleComponent {
    pub fn to_settings(&self) -> DestructibleSettings {
        DestructibleSettings {
            health: self.health,
            impact_threshold: self.impact_threshold,
            damage_per_impulse: self.damage_per_impulse,
            break_impulse: self.break_impulse,
            max_live_debris: self.max_live_debris,
            debris_lifetime: self.debris_lifetime,
            eviction_distance: self.eviction_distance,
            sleep_grace: 2.0,
            eviction_policy: self.eviction_policy,
            inherit_velocity: self.inherit_velocity,
            evict_when_asleep: self.evict_when_asleep,
            allow_secondary_fracture: self.allow_secondary_fracture,
            chunk_health_per_kg: self.chunk_health_per_kg,
        }
    }
    /// Runtime fields are reset on load (mirrors the C++ loader tail).
    pub fn reset_runtime(&mut self) {
        self.destructible = DestructibleHandle::default();
        self.pending_damage = 0.0;
        self.pending_impulse = Vec3::zero();
        self.pending_impact_point = Vec3::zero();
        self.request_break = false;
        self.broken = false;
        self.debris_count = 0;
        self.live_debris_mass = 0.0;
    }
    pub fn apply_damage(&mut self, damage: f32) -> bool {
        if !self.enabled || self.broken {
            return false;
        }
        self.health -= damage.max(0.0);
        if self.health <= 0.0 {
            self.health = 0.0;
            self.request_break = true;
            return true;
        }
        false
    }
}
