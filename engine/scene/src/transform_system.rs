//! Incremental transform resolution, ported from `TransformSystem.cpp`:
//! dirty-subtree ranges merged over the hierarchy preorder, plus
//! `decompose_matrix` (shear gets nearest rotation/scale).

use crate::components::TransformComponent;
use crate::entity::Entity;
use crate::math::{Mat4, Quat, Transform, Vec3};
use crate::registry::Scene;
use std::collections::HashSet;

pub fn decompose_matrix(matrix: Mat4) -> Transform {
    let position = Vec3::new(matrix.m[12], matrix.m[13], matrix.m[14]);
    let col0 = Vec3::new(matrix.m[0], matrix.m[1], matrix.m[2]);
    let col1 = Vec3::new(matrix.m[4], matrix.m[5], matrix.m[6]);
    let col2 = Vec3::new(matrix.m[8], matrix.m[9], matrix.m[10]);
    let mut scale_x = col0.length();
    let scale_y = col1.length();
    let scale_z = col2.length();
    // Negative determinant = mirrored basis; fold into X scale.
    let cross01 = Vec3::new(
        col0.y * col1.z - col0.z * col1.y,
        col0.z * col1.x - col0.x * col1.z,
        col0.x * col1.y - col0.y * col1.x,
    );
    if cross01.x * col2.x + cross01.y * col2.y + cross01.z * col2.z < 0.0 {
        scale_x = -scale_x;
    }
    let scale = Vec3::new(scale_x, scale_y, scale_z);
    let mut c0 = col0;
    let mut c1 = col1;
    let mut c2 = col2;
    if scale_x.abs() > 1e-6 {
        c0 = c0 / scale_x;
    }
    if scale_y > 1e-6 {
        c1 = c1 / scale_y;
    }
    if scale_z > 1e-6 {
        c2 = c2 / scale_z;
    }
    let (r00, r10, r20) = (c0.x, c0.y, c0.z);
    let (r01, r11, r21) = (c1.x, c1.y, c1.z);
    let (r02, r12, r22) = (c2.x, c2.y, c2.z);
    let trace = r00 + r11 + r22;
    let rotation = if trace > 0.0 {
        let s = (trace + 1.0).sqrt() * 2.0;
        Quat::new((r21 - r12) / s, (r02 - r20) / s, (r10 - r01) / s, 0.25 * s)
    } else if r00 > r11 && r00 > r22 {
        let s = (1.0 + r00 - r11 - r22).sqrt() * 2.0;
        Quat::new(0.25 * s, (r01 + r10) / s, (r02 + r20) / s, (r21 - r12) / s)
    } else if r11 > r22 {
        let s = (1.0 + r11 - r00 - r22).sqrt() * 2.0;
        Quat::new((r01 + r10) / s, 0.25 * s, (r12 + r21) / s, (r02 + r20) / s)
    } else {
        let s = (1.0 + r22 - r00 - r11).sqrt() * 2.0;
        Quat::new((r02 + r20) / s, (r12 + r21) / s, 0.25 * s, (r10 - r01) / s)
    };
    Transform {
        position,
        rotation: rotation.normalized(),
        scale,
    }
}

#[derive(Clone, Debug)]
pub struct TransformSystem {
    dirty: Vec<Entity>,
    synced_version: u64,
    resolved_version: u64,
}
impl Default for TransformSystem {
    fn default() -> Self {
        Self::new()
    }
}
impl TransformSystem {
    pub fn new() -> Self {
        Self {
            dirty: Vec::new(),
            synced_version: u64::MAX,
            resolved_version: u64::MAX,
        }
    }
    pub fn reset(&mut self) {
        self.dirty.clear();
        self.synced_version = u64::MAX;
        self.resolved_version = u64::MAX;
    }
    pub fn sync(&mut self, scene: &mut Scene) {
        let version = scene.structural_version();
        if version == self.synced_version {
            return;
        }
        self.synced_version = version;
        for e in scene.entities() {
            if scene.has::<TransformComponent>(e) {
                scene.hierarchy.touch(e);
            }
        }
        let stale: Vec<Entity> = scene
            .hierarchy_order()
            .into_iter()
            .filter(|e| scene.valid(*e) && !scene.has::<TransformComponent>(*e))
            .collect();
        for e in stale {
            scene.hierarchy.forget(e);
        }
    }
    fn enqueue(&mut self, entity: Entity) {
        self.dirty.push(entity);
    }
    pub fn set_local(&mut self, scene: &mut Scene, entity: Entity, local: Transform) -> bool {
        let Some(t) = scene.get_mut::<TransformComponent>(entity) else {
            return false;
        };
        t.local = local;
        t.local_matrix = local.matrix();
        t.local_dirty = false;
        t.world_dirty = true;
        self.enqueue(entity);
        true
    }
    pub fn set_local_parts(
        &mut self,
        scene: &mut Scene,
        entity: Entity,
        position: Vec3,
        rotation: Quat,
        scale: Vec3,
    ) -> bool {
        self.set_local(
            scene,
            entity,
            Transform {
                position,
                rotation,
                scale,
            },
        )
    }
    pub fn mark_transform_dirty(&mut self, scene: &mut Scene, entity: Entity) -> bool {
        let Some(t) = scene.get_mut::<TransformComponent>(entity) else {
            return false;
        };
        t.local_matrix = t.local.matrix();
        t.local_dirty = false;
        t.world_dirty = true;
        self.enqueue(entity);
        true
    }
    pub fn mark_dirty(&mut self, scene: &mut Scene, entity: Entity) -> bool {
        let Some(t) = scene.get_mut::<TransformComponent>(entity) else {
            return false;
        };
        t.world_dirty = true;
        self.enqueue(entity);
        true
    }
    pub fn dirty_count(&self) -> usize {
        self.dirty.len()
    }
    pub fn dirty_entities(&self) -> &[Entity] {
        &self.dirty
    }
    pub fn world_matrix(&self, scene: &Scene, entity: Entity) -> Mat4 {
        scene
            .get::<TransformComponent>(entity)
            .map(|t| t.world_matrix)
            .unwrap_or_else(Mat4::identity)
    }
    pub fn resolve_all(&mut self, scene: &mut Scene) {
        self.sync(scene);
        scene.resolve_transforms();
        self.dirty.clear();
        self.resolved_version = scene.structural_version();
    }
    pub fn resolve_dirty(&mut self, scene: &mut Scene) {
        let version = scene.structural_version();
        if version != self.resolved_version {
            self.resolve_all(scene);
            return;
        }
        self.sync(scene);
        if self.dirty.is_empty() {
            return;
        }
        // Subtree-closed dirty set: an entity rewrites when it or any
        // ancestor is dirty (merged-range behaviour of the C++).
        let dirty_set: HashSet<Entity> = self.dirty.iter().copied().collect();
        self.dirty.clear();
        let order = scene.hierarchy_order();
        let mut inherited: HashSet<Entity> = HashSet::new();
        for e in &order {
            let parent = scene.parent_of(*e);
            let is_dirty = dirty_set.contains(e) || inherited.contains(&parent);
            if is_dirty {
                inherited.insert(*e);
            }
            let parent_world = if parent != crate::entity::K_INVALID_ENTITY && scene.valid(parent) {
                scene
                    .get::<TransformComponent>(parent)
                    .map(|p| p.world_matrix)
            } else {
                None
            };
            if let Some(t) = scene.get_mut::<TransformComponent>(*e) {
                if t.local_dirty {
                    t.local_matrix = t.local.matrix();
                    t.local_dirty = false;
                }
                t.world_matrix = match parent_world {
                    Some(pw) => pw * t.local_matrix,
                    None => t.local_matrix,
                };
                t.world_dirty = false;
            }
        }
        // Entities linked outside the preorder (no hierarchy node) with
        // dirty transforms still resolve against their parent chain head.
        for e in scene.entities() {
            if inherited.contains(&e) || dirty_set.contains(&e) {
                if let Some(t) = scene.get_mut::<TransformComponent>(e) {
                    if t.world_dirty {
                        t.world_matrix = t.local_matrix;
                        t.world_dirty = false;
                    }
                }
            }
        }
    }
}
