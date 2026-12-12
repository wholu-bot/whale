//! Destruction sync system, ported from `DestructionSyncSystem.cpp`:
//! creates runtime destructibles once the intact body is live,
//! drains pending damage/impulse/break requests, ages debris via
//! the backend, mirrors health/broken/debris counts back, and
//! removes wrappers whose entity disappeared.

use crate::extra_components::DestructibleComponent;
use crate::math::Vec3;
use crate::physics_components::{
    DestructibleHandle as BackendHandle, DestructibleSettings, DestructionBackend,
    RigidBodyComponent,
};

fn to_backend(handle: crate::extra_components::DestructibleHandle) -> BackendHandle {
    BackendHandle::new(handle.index, handle.generation)
}
fn from_backend(handle: BackendHandle) -> crate::extra_components::DestructibleHandle {
    crate::extra_components::DestructibleHandle {
        index: handle.index,
        generation: handle.generation,
    }
}
fn scene_handle_valid(handle: crate::extra_components::DestructibleHandle) -> bool {
    // The serialized default {0,0} means "no runtime wrapper yet".
    !(handle.index == u32::MAX || (handle.index == 0 && handle.generation == 0))
}
use crate::registry::Scene;

fn make_settings(component: &DestructibleComponent) -> DestructibleSettings {
    DestructibleSettings {
        health: if component.max_health > 0.0 {
            component.max_health
        } else {
            component.health
        },
        impact_threshold: component.impact_threshold,
        damage_per_impulse: component.damage_per_impulse,
        break_impulse: component.break_impulse,
        max_live_debris: component.max_live_debris,
        debris_lifetime: component.debris_lifetime,
        eviction_distance: component.eviction_distance,
        sleep_grace: 2.0,
        eviction_policy: component.eviction_policy,
        inherit_velocity: component.inherit_velocity,
        evict_when_asleep: component.evict_when_asleep,
        allow_secondary_fracture: component.allow_secondary_fracture,
        chunk_health_per_kg: component.chunk_health_per_kg,
    }
}

pub struct DestructionSyncSystem<B: DestructionBackend> {
    backend: B,
    focus: Vec3,
}

impl<B: DestructionBackend> DestructionSyncSystem<B> {
    #[must_use]
    pub fn new(backend: B) -> Self {
        Self {
            backend,
            focus: Vec3::zero(),
        }
    }
    #[must_use]
    pub fn backend(&mut self) -> &mut B {
        &mut self.backend
    }
    #[must_use]
    pub fn backend_ref(&self) -> &B {
        &self.backend
    }
    pub fn set_focus(&mut self, focus: Vec3) {
        self.focus = focus;
    }
    #[must_use]
    pub const fn focus(&self) -> Vec3 {
        self.focus
    }

    pub fn update(&mut self, scene: &mut Scene, fixed_dt: f32) {
        // ---- Create, drain authored requests ----
        for entity in scene.entities() {
            let Some(component) = scene.get::<DestructibleComponent>(entity).cloned() else {
                continue;
            };
            if !component.enabled {
                continue;
            }
            let Some(body) = scene.get::<RigidBodyComponent>(entity).cloned() else {
                continue;
            };
            if !body.body.valid() {
                continue;
            }
            if !scene_handle_valid(component.destructible) {
                let settings = make_settings(&component);
                let Some(asset) = self.backend.find_asset(component.asset_hash).cloned() else {
                    continue;
                };
                let handle = self
                    .backend
                    .create(body.body, &asset, &settings, u64::from(entity));
                if !handle.valid() {
                    continue;
                }
                if let Some(c) = scene.get_mut::<DestructibleComponent>(entity) {
                    c.destructible = from_backend(handle);
                }
                // Restore authored health after a load. Zero health is a
                // valid "already destroyed" state and breaks immediately.
                if component.max_health > 0.0 && component.health <= 0.0 {
                    let _ = self.backend.apply_damage(handle, component.max_health);
                } else if component.health > 0.0 && component.max_health > component.health {
                    let _ = self
                        .backend
                        .apply_damage(handle, component.max_health - component.health);
                }
            }
            let handle = to_backend(
                scene
                    .get::<DestructibleComponent>(entity)
                    .expect("destructible")
                    .destructible,
            );
            if !self.backend.alive(handle) {
                if let Some(c) = scene.get_mut::<DestructibleComponent>(entity) {
                    c.destructible =
                        from_backend(crate::physics_components::K_INVALID_DESTRUCTIBLE);
                    c.broken = false;
                    c.debris_count = 0;
                    c.live_debris_mass = 0.0;
                }
                continue;
            }
            let current = *scene
                .get::<DestructibleComponent>(entity)
                .expect("destructible");
            if current.pending_damage > 0.0 {
                let _ = self.backend.apply_damage(handle, current.pending_damage);
                if let Some(c) = scene.get_mut::<DestructibleComponent>(entity) {
                    c.pending_damage = 0.0;
                }
            }
            if current.pending_impulse.length_squared() > 0.0 {
                let _ = self.backend.apply_impact(
                    handle,
                    current.pending_impulse,
                    current.pending_impact_point,
                );
                if let Some(c) = scene.get_mut::<DestructibleComponent>(entity) {
                    c.pending_impulse = Vec3::zero();
                    c.pending_impact_point = Vec3::zero();
                }
            }
            if current.request_break {
                let _ = self.backend.break_now(handle, current.pending_impact_point);
                if let Some(c) = scene.get_mut::<DestructibleComponent>(entity) {
                    c.request_break = false;
                }
            }
        }

        // Maintenance happens after requests so a break this tick is
        // aged and budgeted immediately.
        self.backend.update(fixed_dt, self.focus);

        // ---- Mirror back and drop orphaned wrappers ----
        for handle in self.backend.slot_handles() {
            if !handle.valid() {
                continue;
            }
            let user = self.backend.user_data(handle);
            if user == 0 {
                continue; // runtime-only wrapper, not owned by this scene
            }
            let entity = user as crate::entity::Entity;
            if !scene.valid(entity) || !scene.has::<DestructibleComponent>(entity) {
                let _ = self.backend.remove(handle);
                continue;
            }
            if to_backend(
                scene
                    .get::<DestructibleComponent>(entity)
                    .expect("destructible")
                    .destructible,
            ) != handle
            {
                let _ = self.backend.remove(handle);
                continue;
            }
            let health = self.backend.health(handle);
            let runtime_max = self.backend.max_health(handle);
            let broken = self.backend.is_broken(handle);
            let debris = self.backend.debris_count(handle);
            let mass = self.backend.live_debris_mass(handle);
            let c = scene
                .get_mut::<DestructibleComponent>(entity)
                .expect("destructible");
            c.health = health;
            if runtime_max > 0.0 {
                c.max_health = runtime_max;
            }
            c.broken = broken;
            c.debris_count = debris;
            c.live_debris_mass = mass;
        }
    }
}
