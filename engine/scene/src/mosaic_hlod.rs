//! Per-cell HLOD bridge between world streaming (Mosaic) and the HLOD
//! handoff. The handoff owns the distance switch, cross-fade,
//! hysteresis, and collision stub; this module only describes one
//! coarse proxy per streamed cell plus one far proxy per 4x4 cell group.
//!
//! Distance model (defaults, 256 m cells):
//! - full cell detail      0 .. 640 m from the cell centre
//! - cell proxy (near)     640 m .. 1.28 km
//! - far group proxy       1.28 km .. 1.792 km (Mosaic HLOD ring)
//! - released              beyond the streaming HLOD ring
//!
//! The near switch (2.5 cells) is larger than the load radius (2 cells,
//! 512 m) so a cell is already represented by its proxy when streaming
//! unloads it at 768 m; that ordering is what makes the handoff pop-free.

use crate::components::{HiddenTag, RenderableComponent, TransformComponent};
use crate::entity::Entity;
use crate::hlod::{
    HlodFrame, HlodHandoff, HlodProxy, HlodSourceItem, HlodSwitchSettings, HlodTransitionMeasure,
    K_INVALID_HLOD_ID,
};
use crate::math::{Aabb, Mat4, Vec3};
use crate::mosaic::{CellCoord, CellGrid, CellLod, Mosaic};
use crate::registry::Scene;
use std::collections::BTreeMap;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MosaicHlodConfig {
    pub enabled: bool,
    pub near_transition_m: f32,
    pub far_transition_m: f32,
    pub fade_seconds: f32,
    /// Far groups span this many cells on each axis. 4 x 4 x 256 m = 1 km.
    pub far_group_cells: u32,
    /// A cell whose fine data is missing or budget-deferred still draws
    /// its coarse proxy immediately instead of leaving a hole. The
    /// proxy keeps the parent group link so the far tier can take over
    /// beyond the coarse ring.
    pub fallback_missing_fine: bool,
    /// Distance measurement for `near_transition_m` / `far_transition_m`.
    /// When false (default) the camera is compared against a proxy's
    /// bounds centre. When true the comparison reaches the nearest point
    /// of those bounds.
    pub nearest_point_transition: bool,
}
impl Default for MosaicHlodConfig {
    fn default() -> Self {
        Self {
            enabled: true,
            near_transition_m: 640.0,
            far_transition_m: 1280.0,
            fade_seconds: 0.1,
            far_group_cells: 4,
            fallback_missing_fine: true,
            nearest_point_transition: false,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MosaicHlodStats {
    pub cell_proxies: usize,
    pub far_proxies: usize,
    pub source_items: usize,
    pub draws: usize,
    pub source_draws: usize,
    pub proxy_draws: usize,
    /// Proxies engaged immediately because their fine cell was not resident.
    pub fallback_proxies: usize,
}

fn aabb_expand(bounds: &mut Aabb, other: &Aabb) {
    bounds.min = Vec3::new(
        bounds.min.x.min(other.min.x),
        bounds.min.y.min(other.min.y),
        bounds.min.z.min(other.min.z),
    );
    bounds.max = Vec3::new(
        bounds.max.x.max(other.max.x),
        bounds.max.y.max(other.max.y),
        bounds.max.z.max(other.max.z),
    );
}

fn aabb_from_center_extents(center: Vec3, extents: Vec3) -> Aabb {
    Aabb {
        min: Vec3::new(center.x - extents.x, center.y - extents.y, center.z - extents.z),
        max: Vec3::new(center.x + extents.x, center.y + extents.y, center.z + extents.z),
    }
}

// Exact AABB of a local box after an affine transform. Eight corners
// keep a rotated or non-uniformly scaled actor from under-reporting its
// world extent.
fn transform_bounds(local: &Aabb, transform: &Mat4) -> Aabb {
    if !local.is_valid() {
        return Aabb::default();
    }
    let mut result = Aabb::default();
    result.min = Vec3::new(f32::MAX, f32::MAX, f32::MAX);
    result.max = Vec3::new(f32::MIN, f32::MIN, f32::MIN);
    for corner in 0..8u32 {
        let point = Vec3::new(
            if corner & 1 != 0 { local.max.x } else { local.min.x },
            if corner & 2 != 0 { local.max.y } else { local.min.y },
            if corner & 4 != 0 { local.max.z } else { local.min.z },
        );
        let transformed = transform.transform_point(point);
        result.expand_point(transformed);
    }
    result
}

fn transform_direction(transform: &Mat4, direction: Vec3) -> Vec3 {
    // The crate Mat4 has no direction transform; directions are
    // translation-invariant, so difference two transformed points.
    transform.transform_point(direction) - transform.transform_point(Vec3::zero())
}

// World-space bounds of the unit box after `transform` (conservative
// under rotation because it sums the absolute axis contributions).
fn unit_box_at(transform: &Mat4) -> Aabb {
    let center = transform.transform_point(Vec3::zero());
    let axis_x = transform_direction(transform, Vec3::new(1.0, 0.0, 0.0));
    let axis_y = transform_direction(transform, Vec3::new(0.0, 1.0, 0.0));
    let axis_z = transform_direction(transform, Vec3::new(0.0, 0.0, 1.0));
    let extents = Vec3::new(
        0.5 * (axis_x.x.abs() + axis_y.x.abs() + axis_z.x.abs()),
        0.5 * (axis_x.y.abs() + axis_y.y.abs() + axis_z.y.abs()),
        0.5 * (axis_x.z.abs() + axis_y.z.abs() + axis_z.z.abs()),
    );
    if !(extents.x > 0.0) || !(extents.y > 0.0) || !(extents.z > 0.0) {
        return aabb_from_center_extents(center, Vec3::new(0.5, 0.5, 0.5));
    }
    aabb_from_center_extents(center, extents)
}

// Renderable bounds are authored in the actor's local space. A parented
// actor must contribute its full world transform, otherwise a proxy
// built from its children lands at the local offset instead of the
// streamed position.
fn entity_bounds(scene: &Scene, entity: Entity) -> Aabb {
    let Some(transform) = scene.get::<TransformComponent>(entity) else {
        return aabb_from_center_extents(Vec3::zero(), Vec3::new(0.5, 0.5, 0.5));
    };
    let world = transform.world_matrix;
    if let Some(renderable) = scene.get::<RenderableComponent>(entity) {
        if renderable.bounds.is_valid() {
            let bounds = transform_bounds(&renderable.bounds, &world);
            if bounds.is_valid() {
                return bounds;
            }
        }
    }
    unit_box_at(&world)
}

/// Per-cell HLOD bridge between world streaming and the handoff.
pub struct MosaicHlod {
    config: MosaicHlodConfig,
    handoff: HlodHandoff,
    stats: MosaicHlodStats,
    proxy_by_cell: BTreeMap<CellCoord, u32>,
}

impl Default for MosaicHlod {
    fn default() -> Self {
        Self::new(MosaicHlodConfig::default())
    }
}

impl MosaicHlod {
    pub fn new(config: MosaicHlodConfig) -> Self {
        let mut bridge = Self {
            config: MosaicHlodConfig::default(),
            handoff: HlodHandoff::new(),
            stats: MosaicHlodStats::default(),
            proxy_by_cell: BTreeMap::new(),
        };
        bridge.set_config(config);
        bridge
    }

    pub fn config(&self) -> &MosaicHlodConfig {
        &self.config
    }

    pub fn set_config(&mut self, mut config: MosaicHlodConfig) {
        config.near_transition_m = config.near_transition_m.max(1.0);
        config.far_transition_m = config.far_transition_m.max(config.near_transition_m);
        config.fade_seconds = config.fade_seconds.clamp(0.0, 1.0);
        config.far_group_cells = config.far_group_cells.clamp(1, 32);
        self.handoff.set_switch_settings(HlodSwitchSettings {
            fade_duration: config.fade_seconds,
            release_fraction: 0.1,
        });
        self.handoff.set_transition_measure(if config.nearest_point_transition {
            HlodTransitionMeasure::NearestPoint
        } else {
            HlodTransitionMeasure::Centre
        });
        self.config = config;
    }

    pub fn reset(&mut self) {
        self.handoff.reset();
        self.proxy_by_cell.clear();
        self.stats = MosaicHlodStats::default();
    }

    /// Rebuilds the proxy table from the partition's current resident
    /// cells and advances the handoff fade. `cell_radius` is normally
    /// the partition config's hlod_radius.
    pub fn update(
        &mut self,
        scene: &Scene,
        partition: &Mosaic,
        camera: Vec3,
        cell_radius: i32,
        dt: f32,
    ) {
        if !self.config.enabled {
            self.reset();
            return;
        }

        let grid: &CellGrid = partition.grid();
        let camera_cell = grid.cell_at(camera);
        let cells: Vec<CellCoord> = if grid.contains(camera_cell) {
            grid.cells_in_radius(camera_cell, cell_radius.max(0))
        } else {
            Vec::new()
        };

        let mut sources: Vec<HlodSourceItem> = Vec::new();
        let mut cell_sources: BTreeMap<CellCoord, Vec<u32>> = BTreeMap::new();
        let mut cell_source_bounds: BTreeMap<CellCoord, Aabb> = BTreeMap::new();
        let mut next_source_id = 0u32;
        for &cell in &cells {
            if !partition.is_loaded(cell) {
                continue;
            }
            let mut entities: Vec<Entity> = partition.owned_entities(cell).to_vec();
            entities.sort_unstable();
            for entity in entities {
                if !scene.valid(entity) || scene.has::<HiddenTag>(entity) {
                    continue;
                }
                let (mesh, material) = match scene.get::<RenderableComponent>(entity) {
                    Some(renderable) => (renderable.mesh, renderable.material),
                    None => (0, 0),
                };
                let bounds = entity_bounds(scene, entity);
                let source = HlodSourceItem {
                    id: next_source_id,
                    entity,
                    mesh,
                    material,
                    bounds,
                    dynamic: false,
                };
                next_source_id += 1;
                cell_sources.entry(cell).or_default().push(source.id);
                match cell_source_bounds.get_mut(&cell) {
                    Some(existing) => aabb_expand(existing, &bounds),
                    None => {
                        cell_source_bounds.insert(cell, bounds);
                    }
                }
                sources.push(source);
            }
        }

        // One near proxy per visible cell. Cells with no resident
        // sources still get a proxy so the unloaded ring keeps a coarse
        // representation.
        let mut proxies: Vec<HlodProxy> = Vec::new();
        let mut near_index_by_cell: BTreeMap<CellCoord, u32> = BTreeMap::new();
        let mut far_groups: BTreeMap<(i32, i32), Vec<u32>> = BTreeMap::new();
        let mut next_proxy_id = 0u32;
        let mut fallback_proxies = 0usize;

        for &cell in &cells {
            let resident = partition.is_loaded(cell);
            let lod = partition.lod_level(cell);
            let mut proxy = HlodProxy {
                id: next_proxy_id,
                level: 0,
                bounds: grid.cell_bounds(cell),
                // Synthetic coarse mesh id. The real cooked mesh replaces
                // this with the uploaded proxy handle; the renderer skips
                // mesh 0, which is only used when a cell has no geometry.
                mesh: 0x8000_0000u32 | ((cell.x as u32) << 12) | (cell.z as u32),
                material: 0,
                transition_distance: self.config.near_transition_m,
                parent: K_INVALID_HLOD_ID,
                sources: Vec::new(),
                collision: Default::default(),
                resident: true, // metadata proxy is always available in v1
            };
            next_proxy_id += 1;
            if let Some(found) = cell_source_bounds.get(&cell) {
                let expanded = found.clone();
                aabb_expand(&mut proxy.bounds, &expanded);
            }
            // LOD fallback: a fine cell that is not resident (source
            // missing, budget-deferred, or still in flight) engages its
            // coarse proxy at any distance. Otherwise the distance
            // transition still applies. A missing/deferred fine cell
            // inside the cell-proxy range engages its per-cell proxy
            // immediately; a Group-tier cell keeps the normal near
            // transition so the far parent group takes over beyond the
            // far breakpoint instead of drawing the per-cell proxy at
            // world distance.
            let fallback = self.config.fallback_missing_fine && !resident && lod == CellLod::Coarse;
            proxy.transition_distance = if fallback {
                0.0
            } else {
                self.config.near_transition_m
            };
            if fallback {
                fallback_proxies += 1;
            }
            proxy.collision.bounds = proxy.bounds.clone();
            proxy.collision.layer = 0;
            proxy.collision.enabled = true;
            if let Some(found) = cell_sources.get(&cell) {
                proxy.sources = found.clone();
            }
            near_index_by_cell.insert(cell, proxies.len() as u32);
            proxies.push(proxy);

            let group = self.config.far_group_cells as i32;
            let key = (cell.x / group, cell.z / group);
            far_groups.entry(key).or_default().push(proxies.len() as u32 - 1);
        }

        // Far proxies: union of the near proxies in one 4 x 4 group.
        // Parent links must point at a level-1 proxy, so they are
        // patched after the ids exist.
        for (key, near_indices) in &far_groups {
            let mut far = HlodProxy {
                id: next_proxy_id,
                level: 1,
                bounds: Aabb {
                    min: Vec3::new(f32::MAX, f32::MAX, f32::MAX),
                    max: Vec3::new(f32::MIN, f32::MIN, f32::MIN),
                },
                mesh: 0x9000_0000u32 | ((key.0 as u32) << 12) | (key.1 as u32),
                material: 0,
                transition_distance: self.config.far_transition_m,
                parent: K_INVALID_HLOD_ID,
                sources: Vec::new(),
                collision: Default::default(),
                resident: true,
            };
            next_proxy_id += 1;
            let mut bounds_valid = false;
            for &near_index in near_indices {
                let near = &proxies[near_index as usize];
                aabb_expand(&mut far.bounds, &near.bounds);
                bounds_valid = true;
                far.sources.extend(near.sources.iter().copied());
                proxies[near_index as usize].parent = far.id;
            }
            far.collision.bounds = far.bounds.clone();
            far.collision.layer = 1;
            far.collision.enabled = bounds_valid;
            proxies.push(far);
        }

        self.proxy_by_cell.clear();
        for (&cell, &index) in &near_index_by_cell {
            self.proxy_by_cell.insert(cell, proxies[index as usize].id);
        }

        self.stats.source_items = sources.len();
        self.stats.cell_proxies = near_index_by_cell.len();
        self.stats.far_proxies = far_groups.len();
        self.stats.fallback_proxies = fallback_proxies;

        if !self.handoff.set_scene(&sources, &proxies) {
            // Invalid topology (duplicate ids, bad parent) leaves the
            // handoff empty so the renderer falls back to drawing
            // sources directly.
            self.stats.draws = 0;
            self.stats.source_draws = 0;
            self.stats.proxy_draws = 0;
            return;
        }
        self.handoff.update(camera, dt);

        let frame: &HlodFrame = self.handoff.frame();
        self.stats.draws = frame.draws.len();
        self.stats.source_draws = 0;
        self.stats.proxy_draws = 0;
        for draw in &frame.draws {
            if draw.proxy {
                self.stats.proxy_draws += 1;
            } else {
                self.stats.source_draws += 1;
            }
        }
    }

    pub fn frame(&self) -> &HlodFrame {
        self.handoff.frame()
    }
    pub fn proxy_weight(&self, proxy_id: u32) -> f32 {
        self.handoff.proxy_weight(proxy_id)
    }
    pub fn stats(&self) -> &MosaicHlodStats {
        &self.stats
    }
    pub fn valid(&self) -> bool {
        self.handoff.valid()
    }

    /// The proxy id representing a cell, or `kInvalidHlodId`.
    pub fn proxy_for_cell(&self, cell: CellCoord) -> u32 {
        self.proxy_by_cell
            .get(&cell)
            .copied()
            .unwrap_or(K_INVALID_HLOD_ID)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::binary_scene::save_scene;
    use crate::components::RenderableComponent;
    use crate::math::Aabb;
    use crate::mosaic::{CellGridConfig, InMemoryCellSource, Mosaic, StreamingConfig};
    use std::sync::Arc;

    #[test]
    fn config_clamps_and_defaults() {
        let mut config = MosaicHlodConfig::default();
        config.near_transition_m = 0.0;
        let bridge = MosaicHlod::new(config);
        assert!(bridge.config().near_transition_m >= 1.0);
        assert!(bridge.config().far_transition_m >= bridge.config().near_transition_m);
    }

    #[test]
    fn proxies_cover_loaded_and_missing_cells() {
        let mut donor = Scene::new();
        let entity = donor.create_with_transform();
        donor.add_component(
            entity,
            RenderableComponent {
                mesh: 7,
                material: 3,
                bounds: Aabb {
                    min: Vec3::new(-1.0, -1.0, -1.0),
                    max: Vec3::new(1.0, 1.0, 1.0),
                },
                flags: 0,
            },
        );
        let source = Arc::new(InMemoryCellSource::new());
        source.set_cell(CellCoord { x: 0, z: 0 }, save_scene(&donor));

        let mut partition = Mosaic::new(
            CellGrid::new(CellGridConfig {
                cell_size: 100.0,
                cells_x: 4,
                cells_z: 4,
                ..CellGridConfig::default()
            }),
            source,
            StreamingConfig {
                asynchronous: false,
                load_radius: 1,
                unload_radius: 2,
                hlod_radius: 3,
                ..StreamingConfig::default()
            },
        );
        let mut scene = Scene::new();
        partition.update_viewer(&mut scene, Vec3::new(50.0, 0.0, 50.0), 0.016);
        assert!(partition.is_loaded(CellCoord { x: 0, z: 0 }));

        let mut bridge = MosaicHlod::new(MosaicHlodConfig::default());
        bridge.update(&scene, &partition, Vec3::new(50.0, 0.0, 50.0), 3, 0.016);
        assert_eq!(bridge.stats().source_items, 1);
        assert!(bridge.stats().cell_proxies >= 1);
        assert_ne!(
            bridge.proxy_for_cell(CellCoord { x: 0, z: 0 }),
            K_INVALID_HLOD_ID
        );
        assert_eq!(bridge.proxy_for_cell(CellCoord { x: 99, z: 99 }), K_INVALID_HLOD_ID);
    }
}
