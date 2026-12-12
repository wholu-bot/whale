//! Interest management: XZ radius/cone screening over a uniform grid.
//! Ported from `NetInterest.h/.cpp` (spatial path; the line-of-sight trace
//! budget is modelled by an occlusion callback with a per-query trace cap).

use std::collections::{HashMap, HashSet};

use crate::types::{NetId, Vec3};

#[derive(Clone, Copy, Debug)]
pub struct InterestSettings {
    pub cell_size: f32,
    pub world_half_extent: f32,
    pub radius: f32,
    pub leave_radius: f32,
    pub view_cone_cos: f32,
    pub view_cone_near_radius: f32,
}

impl Default for InterestSettings {
    fn default() -> Self {
        Self {
            cell_size: 32.0,
            world_half_extent: 1024.0,
            radius: 120.0,
            leave_radius: 132.0,
            view_cone_cos: -1.0,
            view_cone_near_radius: 2.0,
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct InterestEntity {
    pub id: NetId,
    pub position: Vec3,
}

#[derive(Clone, Copy, Debug)]
pub struct InterestView {
    pub position: Vec3,
    pub forward: Vec3,
    pub has_viewpoint: bool,
}

impl Default for InterestView {
    fn default() -> Self {
        Self {
            position: Vec3::default(),
            forward: Vec3::unit_z(),
            has_viewpoint: true,
        }
    }
}

fn xz_distance(a: Vec3, b: Vec3) -> f32 {
    let dx = a.x - b.x;
    let dz = a.z - b.z;
    (dx * dx + dz * dz).sqrt()
}

fn in_cone(
    view: &InterestView,
    settings: &InterestSettings,
    position: Vec3,
    distance: f32,
) -> bool {
    if settings.view_cone_cos <= -1.0
        || distance <= settings.view_cone_near_radius
        || !view.has_viewpoint
    {
        return true;
    }
    let dx = position.x - view.position.x;
    let dz = position.z - view.position.z;
    let length = (dx * dx + dz * dz).sqrt();
    if length <= 0.0 {
        return true;
    }
    let forward_length = (view.forward.x * view.forward.x + view.forward.z * view.forward.z).sqrt();
    if forward_length <= 0.0 {
        return true;
    }
    let cos = (dx * view.forward.x + dz * view.forward.z) / (length * forward_length);
    cos >= settings.view_cone_cos
}

fn relevant(
    view: &InterestView,
    settings: &InterestSettings,
    entity: &InterestEntity,
    known: &HashSet<NetId>,
) -> bool {
    if !view.has_viewpoint {
        return true;
    }
    let distance = xz_distance(view.position, entity.position);
    let limit = if known.contains(&entity.id) {
        settings.leave_radius.max(settings.radius)
    } else {
        settings.radius
    };
    if distance > limit {
        return false;
    }
    in_cone(view, settings, entity.position, distance)
}

/// Straight O(n) reference query. Output is ascending packed NetId.
#[must_use]
pub fn interest_query_bruteforce(
    entities: &[InterestEntity],
    view: &InterestView,
    settings: &InterestSettings,
    known: &HashSet<NetId>,
) -> Vec<NetId> {
    let mut out: Vec<NetId> = entities
        .iter()
        .filter(|entity| relevant(view, settings, entity, known))
        .map(|entity| entity.id)
        .collect();
    out.sort_by_key(|id| id.pack());
    out
}

/// Uniform XZ grid. Queries walk only cells overlapping the interest circle
/// and then apply the exact distance test, so results match the brute force.
#[derive(Default)]
pub struct InterestGrid {
    cells: HashMap<(i32, i32), Vec<usize>>,
    entities: Vec<InterestEntity>,
    settings: InterestSettings,
    rebuild_count: u64,
}

impl InterestGrid {
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    fn cell_coords(&self, position: Vec3) -> (i32, i32) {
        let cell = if self.settings.cell_size > 0.0 {
            self.settings.cell_size
        } else {
            32.0
        };
        let half = self.settings.world_half_extent;
        let cx = (((position.x + half) / cell).floor() as i32).max(0);
        let cz = (((position.z + half) / cell).floor() as i32).max(0);
        (cx, cz)
    }

    pub fn rebuild(&mut self, entities: &[InterestEntity], settings: InterestSettings) {
        self.settings = settings;
        self.entities = entities.to_vec();
        self.cells.clear();
        for (index, entity) in entities.iter().enumerate() {
            self.cells
                .entry(self.cell_coords(entity.position))
                .or_default()
                .push(index);
        }
        self.rebuild_count += 1;
    }

    pub fn clear(&mut self) {
        self.cells.clear();
        self.entities.clear();
    }

    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.entities.is_empty()
    }

    #[must_use]
    pub fn entity_count(&self) -> usize {
        self.entities.len()
    }

    #[must_use]
    pub fn rebuild_count(&self) -> u64 {
        self.rebuild_count
    }

    pub fn query(
        &self,
        view: &InterestView,
        known: &HashSet<NetId>,
        occlusion: Option<&dyn Fn(Vec3, Vec3) -> bool>,
        max_traces: u32,
        traces_used: &mut u32,
    ) -> Vec<NetId> {
        if !view.has_viewpoint {
            let mut out: Vec<NetId> = self.entities.iter().map(|entity| entity.id).collect();
            out.sort_by_key(|id| id.pack());
            return out;
        }
        let settings = &self.settings;
        let radius = settings.leave_radius.max(settings.radius);
        let (min_cx, min_cz) = self.cell_coords(Vec3 {
            x: view.position.x - radius,
            y: 0.0,
            z: view.position.z - radius,
        });
        let (max_cx, max_cz) = self.cell_coords(Vec3 {
            x: view.position.x + radius,
            y: 0.0,
            z: view.position.z + radius,
        });
        let mut out = Vec::new();
        for cz in min_cz..=max_cz {
            for cx in min_cx..=max_cx {
                let Some(indices) = self.cells.get(&(cx, cz)) else {
                    continue;
                };
                for &index in indices {
                    let entity = &self.entities[index];
                    if !relevant(view, settings, entity, known) {
                        continue;
                    }
                    if let Some(probe) = occlusion {
                        if *traces_used < max_traces {
                            *traces_used += 1;
                            let from = Vec3 {
                                y: view.position.y + 1.5,
                                ..view.position
                            };
                            let to = Vec3 {
                                y: entity.position.y + 1.5,
                                ..entity.position
                            };
                            if probe(from, to) {
                                continue;
                            }
                        }
                        // Past the trace budget the entity is accepted.
                    }
                    out.push(entity.id);
                }
            }
        }
        out.sort_by_key(|id| id.pack());
        out.dedup();
        out
    }
}

/// Hysteresis tracker: `frames_before_cull` extra frames an entity that left
/// range stays relevant. 0 disables retention (spatial-only behaviour).
#[derive(Default)]
pub struct InterestCullTracker {
    frames_before_cull: u32,
    remaining: HashMap<u32, HashMap<NetId, u32>>,
}

impl InterestCullTracker {
    #[must_use]
    pub fn new(frames_before_cull: u32) -> Self {
        Self {
            frames_before_cull,
            remaining: HashMap::new(),
        }
    }

    /// Returns the retained relevant set for one client after this frame.
    pub fn update(&mut self, client_id: u32, relevant_now: &HashSet<NetId>) -> HashSet<NetId> {
        let entry = self.remaining.entry(client_id).or_default();
        if self.frames_before_cull == 0 {
            *entry = relevant_now.iter().map(|id| (*id, 0)).collect();
            return relevant_now.clone();
        }
        let mut retained = HashSet::new();
        for id in relevant_now {
            entry.insert(*id, self.frames_before_cull);
            retained.insert(*id);
        }
        let expired: Vec<NetId> = entry
            .iter()
            .filter_map(|(id, left)| {
                if relevant_now.contains(id) {
                    None
                } else if *left > 1 {
                    Some(*id)
                } else {
                    None
                }
            })
            .collect();
        for id in &expired {
            let left = entry.get_mut(id).unwrap();
            *left -= 1;
            retained.insert(*id);
        }
        entry.retain(|_id, left| *left > 0);
        retained
    }

    pub fn remove_client(&mut self, client_id: u32) {
        self.remaining.remove(&client_id);
    }
}
