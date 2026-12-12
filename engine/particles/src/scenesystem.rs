//! Scene-system bridge, ported from `ParticleSceneSystem.h/.cpp`:
//! per-entity `ParticleSystem` instances keyed by entity id, asset store
//! with hot reload (keeps instance seed), opt-in publish-time playback
//! rebuild with stats, furthest-first render collection under the global
//! budget. The C++ version reads ECS components from a `Scene`; this port
//! takes the component/transform values directly, which is the same data
//! the scene system would read each frame.

use crate::asset::EmitterAsset;
use crate::budget::{ParticleBudget, ParticleBudgetLimits, ParticleBudgetRequest};
use crate::components::ParticleEmitterComponent;
use crate::math::Mat4;
use crate::playback::refresh_playback_resolution;
use crate::render::{
    ParticleRenderContext, ParticleRenderPacket, append_particle_render_packet,
    build_particle_render_data,
};
use crate::system::ParticleSystem;
use std::collections::BTreeMap;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};

#[derive(Clone, Copy, Debug, Default)]
pub struct PublishRebuildStats {
    pub derives: u64,
    pub no_op_rederives: u64,
    pub mismatches_healed: u64,
}

static PUBLISH_REBUILD_ENABLED: AtomicBool = AtomicBool::new(false);
static REBUILD_DERIVES: AtomicU64 = AtomicU64::new(0);
static REBUILD_NOOP: AtomicU64 = AtomicU64::new(0);
static REBUILD_HEALED: AtomicU64 = AtomicU64::new(0);

pub fn set_publish_rebuild_enabled(enabled: bool) {
    PUBLISH_REBUILD_ENABLED.store(enabled, Ordering::Relaxed);
}
pub fn publish_rebuild_enabled() -> bool {
    PUBLISH_REBUILD_ENABLED.load(Ordering::Relaxed)
}
pub fn publish_rebuild_stats() -> PublishRebuildStats {
    PublishRebuildStats {
        derives: REBUILD_DERIVES.load(Ordering::Relaxed),
        no_op_rederives: REBUILD_NOOP.load(Ordering::Relaxed),
        mismatches_healed: REBUILD_HEALED.load(Ordering::Relaxed),
    }
}
pub fn reset_publish_rebuild_stats() {
    REBUILD_DERIVES.store(0, Ordering::Relaxed);
    REBUILD_NOOP.store(0, Ordering::Relaxed);
    REBUILD_HEALED.store(0, Ordering::Relaxed);
}

struct Entry {
    system: ParticleSystem,
    asset_id: u64,
    applied_seed: u64,
    asset_applied: bool,
    seed_applied: bool,
    applied_playing: bool,
    applied_time_scale: f32,
    applied_max_particles: u32,
    component: ParticleEmitterComponent,
    world: Mat4,
}

#[derive(Default)]
pub struct ParticleSceneSystem {
    entries: BTreeMap<u32, Entry>,
    assets: BTreeMap<u64, EmitterAsset>,
    completion_enabled: bool,
}
impl ParticleSceneSystem {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn set_asset(&mut self, asset_id: u64, mut asset: EmitterAsset) {
        if publish_rebuild_enabled() {
            let before = (
                asset.resolved_playback_type,
                asset.playback_reason,
                asset.playback_warning.clone(),
            );
            refresh_playback_resolution(&mut asset);
            REBUILD_DERIVES.fetch_add(1, Ordering::Relaxed);
            let after = (
                asset.resolved_playback_type,
                asset.playback_reason,
                asset.playback_warning.clone(),
            );
            if before == after {
                REBUILD_NOOP.fetch_add(1, Ordering::Relaxed);
            } else {
                REBUILD_HEALED.fetch_add(1, Ordering::Relaxed);
            }
        }
        self.assets.insert(asset_id, asset);
    }
    pub fn remove_asset(&mut self, asset_id: u64) {
        self.assets.remove(&asset_id);
    }
    pub fn has_asset(&self, asset_id: u64) -> bool {
        self.assets.contains_key(&asset_id)
    }
    pub fn find_asset(&self, asset_id: u64) -> Option<&EmitterAsset> {
        self.assets.get(&asset_id)
    }
    pub fn set_playback_completion_enabled(&mut self, enabled: bool) {
        self.completion_enabled = enabled;
        for entry in self.entries.values_mut() {
            entry.system.set_playback_completion_enabled(enabled);
        }
    }
    pub fn playback_completion_enabled(&self) -> bool {
        self.completion_enabled
    }
    pub fn set_playback_mode(&mut self, asset_id: u64, mode: crate::playback::PlaybackMode) {
        if let Some(asset) = self.assets.get_mut(&asset_id) {
            asset.playback_mode = mode;
            refresh_playback_resolution(asset);
        }
        // Re-resolve matching instances (hot edits restart nothing; the mode
        // cache is refreshed in place like the C++).
        for entry in self.entries.values_mut() {
            if entry.asset_id == asset_id {
                entry.system.set_playback_mode(mode);
            }
        }
    }
    pub fn is_completed(&self, entity: u32) -> bool {
        self.entries
            .get(&entity)
            .map(|e| e.system.is_completed())
            .unwrap_or(false)
    }

    /// Registers or refreshes one entity's emitter from its component and
    /// world transform (the per-frame sync the C++ does from Scene).
    pub fn sync_entity(&mut self, entity: u32, component: ParticleEmitterComponent, world: Mat4) {
        let asset = component.asset_id;
        let needs_create = match self.entries.get(&entity) {
            None => true,
            Some(e) => e.asset_id != asset && self.assets.contains_key(&asset),
        };
        if needs_create {
            if let Some(asset_data) = self.assets.get(&asset).cloned() {
                let mut system = ParticleSystem::new(asset_data, component.seed);
                system.set_playback_completion_enabled(self.completion_enabled);
                system.set_transform(world);
                self.entries.insert(
                    entity,
                    Entry {
                        system,
                        asset_id: asset,
                        applied_seed: component.seed,
                        asset_applied: true,
                        seed_applied: true,
                        applied_playing: component.playing,
                        applied_time_scale: component.time_scale,
                        applied_max_particles: component.max_particles_override,
                        component,
                        world,
                    },
                );
                return;
            } else if matches!(
                self.entries.entry(entity),
                std::collections::btree_map::Entry::Vacant(_)
            ) {
                // No asset registered yet: remember the component only.
                self.entries.insert(
                    entity,
                    Entry {
                        system: ParticleSystem::default(),
                        asset_id: asset,
                        applied_seed: component.seed,
                        asset_applied: false,
                        seed_applied: false,
                        applied_playing: component.playing,
                        applied_time_scale: component.time_scale,
                        applied_max_particles: component.max_particles_override,
                        component,
                        world,
                    },
                );
                return;
            }
        }
        let Some(entry) = self.entries.get_mut(&entity) else {
            return;
        };
        entry.component = component;
        entry.world = world;
        entry.system.set_transform(world);
        if !entry.asset_applied {
            if let Some(asset_data) = self
                .assets
                .get(&asset)
                .cloned()
                .or_else(|| self.assets.get(&entry.asset_id).cloned())
            {
                entry.system.set_asset(asset_data);
                entry.system.set_seed(component.seed);
                entry.asset_applied = true;
                entry.seed_applied = true;
                entry.applied_seed = component.seed;
            }
        } else {
            // Hot reload: asset content changed under the same id restarts
            // the instance but keeps its seed (set_asset clears particles).
            let current_asset = self.assets.get(&entry.asset_id).cloned();
            if let Some(asset_data) = current_asset {
                if asset_data != entry.system.asset().clone() {
                    let seed = entry.system.seed();
                    entry.system.set_asset(asset_data);
                    entry.system.set_seed(seed);
                }
            }
            if entry.applied_seed != component.seed {
                entry.system.set_seed(component.seed);
                entry.applied_seed = component.seed;
            }
        }
        if entry.applied_playing != component.playing {
            entry.system.set_playing(component.playing);
            entry.applied_playing = component.playing;
        }
        if entry.applied_time_scale != component.time_scale {
            entry.system.set_time_scale(component.time_scale);
            entry.applied_time_scale = component.time_scale;
        }
        if entry.applied_max_particles != component.max_particles_override {
            entry
                .system
                .set_max_particles_override(component.max_particles_override);
            entry.applied_max_particles = component.max_particles_override;
        }
    }
    pub fn remove_entity(&mut self, entity: u32) {
        self.entries.remove(&entity);
    }
    pub fn prune(&mut self, alive: &[u32]) {
        self.entries.retain(|e, _| alive.contains(e));
    }
    pub fn update(&mut self, fixed_dt: f32) {
        for entry in self.entries.values_mut() {
            entry.system.set_transform(entry.world);
            entry.system.advance(fixed_dt);
        }
    }
    pub fn restart(&mut self, entity: u32) {
        if let Some(entry) = self.entries.get_mut(&entity) {
            entry.system.restart(true);
        }
    }
    pub fn burst(&mut self, entity: u32, count: u32) {
        if let Some(entry) = self.entries.get_mut(&entity) {
            entry.system.burst(count);
        }
    }
    pub fn instance(&self, entity: u32) -> Option<&ParticleSystem> {
        self.entries.get(&entity).map(|e| &e.system)
    }
    pub fn instance_mut(&mut self, entity: u32) -> Option<&mut ParticleSystem> {
        self.entries.get_mut(&entity).map(|e| &mut e.system)
    }
    pub fn instance_entities(&self) -> Vec<u32> {
        self.entries.keys().copied().collect()
    }
    pub fn clear(&mut self) {
        self.entries.clear();
        self.assets.clear();
    }

    pub fn collect_render_data(
        &self,
        context: &ParticleRenderContext,
        limits: ParticleBudgetLimits,
    ) -> ParticleRenderPacket {
        let mut out = ParticleRenderPacket::default();
        // Visible entries: asset-applied, not completed-retired.
        let mut visible: Vec<(u32, &Entry)> = Vec::new();
        for (entity, entry) in &self.entries {
            if !entry.asset_applied {
                continue;
            }
            if self.completion_enabled && entry.system.is_completed() {
                continue;
            }
            visible.push((*entity, entry));
        }
        // Furthest-first by emitter bounds centre distance (ties: entity id).
        let distance_of = |entry: &Entry| -> f64 {
            let b = entry.system.bounds();
            let c = if b.is_valid() {
                b.center()
            } else {
                entry.world.transform_point(crate::math::Vec3::zero())
            };
            let dx = c.x - context.camera_position.x;
            let dy = c.y - context.camera_position.y;
            let dz = c.z - context.camera_position.z;
            (dx * dx + dy * dy + dz * dz) as f64
        };
        visible.sort_by(|a, b| {
            distance_of(b.1)
                .partial_cmp(&distance_of(a.1))
                .unwrap_or(std::cmp::Ordering::Equal)
                .then_with(|| a.0.cmp(&b.0))
        });
        let requests: Vec<ParticleBudgetRequest> = visible
            .iter()
            .map(|(_, e)| ParticleBudgetRequest {
                requested: e.system.active_count() as u32,
                minimum: 0,
                priority: if e.component.priority != 0 {
                    e.component.priority
                } else {
                    e.system.asset().priority
                },
                max_per_emitter: 0,
            })
            .collect();
        let budget = ParticleBudget::new(limits);
        let allocations = budget.allocate(&requests);
        for (i, (_, entry)) in visible.iter().enumerate() {
            let allocated = allocations.get(i).copied().unwrap_or(0);
            if allocated == 0 {
                continue;
            }
            let mut packet = ParticleRenderPacket::default();
            let mut ctx = *context;
            ctx.budget = allocated;
            build_particle_render_data(
                entry.system.particles(),
                entry.system.asset(),
                &ctx,
                None,
                &mut packet,
            );
            append_particle_render_packet(&mut out, packet);
        }
        out
    }
}
