//! Component registry + scene (entity slots, hierarchy, typed pools),
//! ported from `ComponentRegistry.h`, `Registry.h`, `Hierarchy.h`,
//! `Scene.h` (core) and `TransformSystem` resolve behaviour.
//!
//! Rust shape: one `Scene` owns the entity slots/free-list, the hierarchy
//! maps, the component infos and the erased component values keyed by
//! `(info_index, entity)`. Destroy detaches + orphans children before
//! components are removed, exactly like the C++ DestroyHook order.

use crate::binary::{BinaryReader, BinaryWriter};
use crate::components::{NameComponent, TransformComponent};
use crate::entity::{
    Entity, K_ENTITY_FIRST_VERSION, K_ENTITY_LAST_VERSION, K_ENTITY_MAX_INDEX,
    K_ENTITY_VERSION_MASK, K_INVALID_ENTITY, entity_index, entity_version, next_entity_version,
    pack_entity,
};
use std::any::{Any, TypeId};
use std::collections::{HashMap, HashSet};

pub type ToSerial<'a> = &'a dyn Fn(Entity) -> u32;
pub type FromSerial<'a> = &'a dyn Fn(u32) -> Option<Entity>;

pub type CompSaveFn = fn(&dyn Any, &mut BinaryWriter, ToSerial);
pub type CompLoadFn = fn(&mut BinaryReader, u32, &mut dyn Any, FromSerial) -> bool;

#[derive(Clone)]
pub struct ComponentInfo {
    pub name: String,
    pub version: u32,
    pub is_tag: bool,
    pub type_id: Option<TypeId>,
    pub save: Option<CompSaveFn>,
    pub load: Option<CompLoadFn>,
    make_default: fn() -> Box<dyn Any + Send>,
    clone_value: fn(&dyn Any) -> Box<dyn Any + Send>,
}
impl ComponentInfo {
    pub fn make_default(&self) -> Box<dyn Any + Send> {
        (self.make_default)()
    }
    pub fn clone_value(&self, v: &dyn Any) -> Box<dyn Any + Send> {
        (self.clone_value)(v)
    }
}

#[derive(Clone, Default)]
pub struct ComponentRegistry {
    infos: Vec<ComponentInfo>,
}
impl ComponentRegistry {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn register<T>(
        &mut self,
        name: &str,
        version: u32,
        is_tag: bool,
        save: CompSaveFn,
        load: CompLoadFn,
    ) where
        T: Clone + Default + Send + 'static,
    {
        debug_assert!(!name.is_empty());
        debug_assert!(self.find(name).is_none(), "duplicate component name {name}");
        self.infos.push(ComponentInfo {
            name: name.to_string(),
            version,
            is_tag,
            type_id: Some(TypeId::of::<T>()),
            save: Some(save),
            load: Some(load),
            make_default: || Box::new(T::default()),
            clone_value: |v: &dyn Any| {
                Box::new(
                    v.downcast_ref::<T>()
                        .expect("component value type mismatch")
                        .clone(),
                )
            },
        });
    }
    pub fn find(&self, name: &str) -> Option<&ComponentInfo> {
        self.infos.iter().find(|i| i.name == name)
    }
    pub fn find_index(&self, name: &str) -> Option<usize> {
        self.infos.iter().position(|i| i.name == name)
    }
    pub fn index_for_type<T: 'static>(&self) -> Option<usize> {
        let id = TypeId::of::<T>();
        self.infos.iter().position(|i| i.type_id == Some(id))
    }
    pub fn info(&self, index: usize) -> &ComponentInfo {
        &self.infos[index]
    }
    pub fn all_sorted_by_name(&self) -> Vec<&ComponentInfo> {
        let mut v: Vec<&ComponentInfo> = self.infos.iter().collect();
        v.sort_by(|a, b| a.name.cmp(&b.name));
        v
    }
    pub fn sorted_indices(&self) -> Vec<usize> {
        let mut v: Vec<usize> = (0..self.infos.len()).collect();
        v.sort_by(|&a, &b| self.infos[a].name.cmp(&self.infos[b].name));
        v
    }
    pub fn size(&self) -> usize {
        self.infos.len()
    }
    pub fn is_empty(&self) -> bool {
        self.infos.is_empty()
    }
}

// ---- Hierarchy ----
#[derive(Clone, Debug, Default)]
pub struct Hierarchy {
    parent: HashMap<Entity, Entity>,
    children: HashMap<Entity, Vec<Entity>>,
    touched: HashSet<Entity>,
}
impl Hierarchy {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn touch(&mut self, entity: Entity) {
        if entity != K_INVALID_ENTITY {
            self.touched.insert(entity);
        }
    }
    pub fn exists(&self, entity: Entity) -> bool {
        self.touched.contains(&entity)
    }
    pub fn parent(&self, entity: Entity) -> Entity {
        self.parent
            .get(&entity)
            .copied()
            .unwrap_or(K_INVALID_ENTITY)
    }
    pub fn children_of(&self, entity: Entity) -> Vec<Entity> {
        self.children.get(&entity).cloned().unwrap_or_default()
    }
    pub fn child_count(&self, entity: Entity) -> usize {
        self.children.get(&entity).map(|v| v.len()).unwrap_or(0)
    }
    pub fn is_descendant_of(&self, entity: Entity, ancestor: Entity) -> bool {
        let mut cur = entity;
        let mut guard = 0usize;
        while cur != K_INVALID_ENTITY && guard <= self.touched.len() + 1 {
            guard += 1;
            if cur == ancestor {
                return true;
            }
            cur = self.parent.get(&cur).copied().unwrap_or(K_INVALID_ENTITY);
        }
        false
    }
    pub fn attach(&mut self, child: Entity, parent: Entity) -> bool {
        if child == K_INVALID_ENTITY || parent == K_INVALID_ENTITY || child == parent {
            return false;
        }
        if self.is_descendant_of(parent, child) {
            return false;
        }
        self.detach(child);
        self.touch(child);
        self.touch(parent);
        self.parent.insert(child, parent);
        self.children.entry(parent).or_default().push(child);
        true
    }
    pub fn detach(&mut self, entity: Entity) -> bool {
        let Some(parent) = self.parent.remove(&entity) else {
            return false;
        };
        if let Some(siblings) = self.children.get_mut(&parent) {
            siblings.retain(|&c| c != entity);
        }
        true
    }
    pub fn orphan_children(&mut self, entity: Entity) -> usize {
        let kids = self.children.remove(&entity).unwrap_or_default();
        for k in &kids {
            self.parent.remove(k);
        }
        kids.len()
    }
    pub fn forget(&mut self, entity: Entity) {
        self.detach(entity);
        self.orphan_children(entity);
        self.touched.remove(&entity);
        self.children.remove(&entity);
    }
    /// Preorder: roots by entity index ascending, siblings in insertion order.
    pub fn preorder(&self) -> Vec<Entity> {
        let mut roots: Vec<Entity> = self
            .touched
            .iter()
            .copied()
            .filter(|e| match self.parent.get(e) {
                Some(p) => !self.touched.contains(p),
                None => true,
            })
            .collect();
        roots.sort_by_key(|e| entity_index(*e));
        let mut out = Vec::new();
        let mut stack: Vec<Entity> = roots.into_iter().rev().collect();
        let mut seen: HashSet<Entity> = HashSet::new();
        while let Some(e) = stack.pop() {
            if !seen.insert(e) {
                continue;
            }
            out.push(e);
            if let Some(kids) = self.children.get(&e) {
                for k in kids.iter().rev() {
                    stack.push(*k);
                }
            }
        }
        out
    }
    pub fn clear(&mut self) {
        *self = Self::default();
    }
}

// ---- Scene ----
#[derive(Clone, Copy, Debug, Default)]
struct Slot {
    version: u32,
    live: bool,
}

#[derive(Default)]
pub struct Scene {
    slots: Vec<Slot>,
    free_list: Vec<u32>,
    next_index: u32,
    live_count: u32,
    structural: u64,
    pub hierarchy: Hierarchy,
    pub components: ComponentRegistry,
    values: HashMap<usize, HashMap<Entity, Box<dyn Any + Send>>>,
}
impl Scene {
    pub fn new() -> Self {
        let mut scene = Self::default();
        crate::codecs::register_scene_components(&mut scene.components);
        scene
    }
    /// Empty scene sharing another scene's component registrations
    /// (the scratch scene of the C++ two-pass binary load).
    pub fn scratch_like(&self) -> Self {
        Self {
            components: self.components.clone(),
            ..Default::default()
        }
    }
    pub fn deep_clone(&self) -> Self {
        let mut values: HashMap<usize, HashMap<Entity, Box<dyn Any + Send>>> = HashMap::new();
        for (idx, pool) in &self.values {
            let info = &self.components.infos[*idx];
            let mut cloned_pool = HashMap::new();
            for (e, v) in pool {
                cloned_pool.insert(*e, info.clone_value(v.as_ref()));
            }
            values.insert(*idx, cloned_pool);
        }
        Self {
            slots: self.slots.clone(),
            free_list: self.free_list.clone(),
            next_index: self.next_index,
            live_count: self.live_count,
            structural: self.structural,
            hierarchy: self.hierarchy.clone(),
            components: self.components.clone(),
            values,
        }
    }
    /// Swap entity/component/hierarchy contents, keep own registrations
    /// (mirrors `Scene::swap_contents`).
    pub fn swap_contents(&mut self, other: &mut Self) {
        std::mem::swap(&mut self.slots, &mut other.slots);
        std::mem::swap(&mut self.free_list, &mut other.free_list);
        std::mem::swap(&mut self.next_index, &mut other.next_index);
        std::mem::swap(&mut self.live_count, &mut other.live_count);
        std::mem::swap(&mut self.structural, &mut other.structural);
        std::mem::swap(&mut self.hierarchy, &mut other.hierarchy);
        std::mem::swap(&mut self.values, &mut other.values);
    }
    pub fn clear(&mut self) {
        self.slots.clear();
        self.free_list.clear();
        self.next_index = 0;
        self.live_count = 0;
        self.hierarchy.clear();
        self.values.clear();
    }

    pub fn create(&mut self) -> Entity {
        let index = if let Some(i) = self.free_list.pop() {
            i
        } else {
            if self.next_index > K_ENTITY_MAX_INDEX {
                return K_INVALID_ENTITY;
            }
            let i = self.next_index;
            self.next_index += 1;
            if i as usize >= self.slots.len() {
                self.slots.push(Slot::default());
            }
            i
        };
        let slot = &mut self.slots[index as usize];
        debug_assert!(!slot.live);
        if slot.version == 0 {
            slot.version = K_ENTITY_FIRST_VERSION;
        }
        slot.live = true;
        self.live_count += 1;
        self.structural += 1;
        pack_entity(index, slot.version)
    }
    pub fn valid(&self, entity: Entity) -> bool {
        if entity == K_INVALID_ENTITY {
            return false;
        }
        let idx = entity_index(entity) as usize;
        match self.slots.get(idx) {
            Some(s) => s.live && s.version != 0 && s.version == entity_version(entity),
            None => false,
        }
    }
    pub fn restore(&mut self, entity: Entity) -> bool {
        if entity == K_INVALID_ENTITY {
            return false;
        }
        let index = entity_index(entity);
        let version = entity_version(entity);
        if index > K_ENTITY_MAX_INDEX || version == 0 || version == K_ENTITY_VERSION_MASK {
            return false;
        }
        if index as usize >= self.slots.len() {
            self.slots.resize(index as usize + 1, Slot::default());
        }
        if self.slots[index as usize].live {
            return false;
        }
        if let Some(pos) = self.free_list.iter().position(|&i| i == index) {
            self.free_list.remove(pos);
        }
        let slot = &mut self.slots[index as usize];
        slot.version = version;
        slot.live = true;
        if index >= self.next_index {
            self.next_index = index + 1;
        }
        self.live_count += 1;
        self.structural += 1;
        true
    }
    pub fn destroy(&mut self, entity: Entity) -> bool {
        if !self.valid(entity) {
            return false;
        }
        // Detach + orphan before components disappear (DestroyHook order).
        self.hierarchy.forget(entity);
        for pool in self.values.values_mut() {
            pool.remove(&entity);
        }
        let idx = entity_index(entity) as usize;
        let slot = &mut self.slots[idx];
        slot.live = false;
        let previous = slot.version;
        slot.version = next_entity_version(previous);
        let _ = (previous, K_ENTITY_LAST_VERSION);
        self.free_list.push(idx as u32);
        self.live_count -= 1;
        self.structural += 1;
        true
    }
    pub fn entities(&self) -> Vec<Entity> {
        let mut out = Vec::with_capacity(self.live_count as usize);
        for (i, s) in self.slots.iter().enumerate() {
            if s.live {
                out.push(pack_entity(i as u32, s.version));
            }
        }
        out
    }
    pub fn live_count(&self) -> u32 {
        self.live_count
    }
    pub fn structural_version(&self) -> u64 {
        self.structural
    }
    pub fn create_with_transform(&mut self) -> Entity {
        let e = self.create();
        if e != K_INVALID_ENTITY {
            let _ = self.add_component(e, TransformComponent::default());
            self.hierarchy.touch(e);
        }
        e
    }
    pub fn add_transform(&mut self, entity: Entity) -> bool {
        if !self.valid(entity) {
            return false;
        }
        if self.has::<TransformComponent>(entity) {
            return true;
        }
        self.add_component(entity, TransformComponent::default())
    }
    pub fn set_parent(&mut self, child: Entity, parent: Entity) -> bool {
        if !self.valid(child) || !self.valid(parent) {
            return false;
        }
        if !self.has::<TransformComponent>(child) || !self.has::<TransformComponent>(parent) {
            return false;
        }
        self.hierarchy.attach(child, parent)
    }
    pub fn detach(&mut self, child: Entity) -> bool {
        self.hierarchy.detach(child)
    }
    pub fn parent_of(&self, entity: Entity) -> Entity {
        self.hierarchy.parent(entity)
    }
    pub fn children_of(&self, entity: Entity) -> Vec<Entity> {
        self.hierarchy.children_of(entity)
    }
    pub fn hierarchy_order(&self) -> Vec<Entity> {
        self.hierarchy.preorder()
    }

    // ---- component storage ----
    pub fn add_component<T>(&mut self, entity: Entity, value: T) -> bool
    where
        T: Clone + Default + Send + 'static,
    {
        if !self.valid(entity) {
            return false;
        }
        let Some(idx) = self.components.index_for_type::<T>() else {
            return false;
        };
        self.values
            .entry(idx)
            .or_default()
            .insert(entity, Box::new(value));
        self.structural += 1;
        true
    }
    pub fn add_value(
        &mut self,
        info_idx: usize,
        entity: Entity,
        value: Box<dyn Any + Send>,
    ) -> bool {
        if !self.valid(entity) {
            return false;
        }
        self.values
            .entry(info_idx)
            .or_default()
            .insert(entity, value);
        true
    }
    pub fn get<T: 'static>(&self, entity: Entity) -> Option<&T> {
        let idx = self.components.index_for_type::<T>()?;
        self.values.get(&idx)?.get(&entity)?.downcast_ref::<T>()
    }
    pub fn get_mut<T: 'static>(&mut self, entity: Entity) -> Option<&mut T> {
        let idx = self.components.index_for_type::<T>()?;
        self.values
            .get_mut(&idx)?
            .get_mut(&entity)?
            .downcast_mut::<T>()
    }
    pub fn has<T: 'static>(&self, entity: Entity) -> bool {
        self.get::<T>(entity).is_some()
    }
    pub fn has_info(&self, info_idx: usize, entity: Entity) -> bool {
        self.values
            .get(&info_idx)
            .map(|p| p.contains_key(&entity))
            .unwrap_or(false)
    }
    pub fn remove_component<T: 'static>(&mut self, entity: Entity) -> bool {
        let Some(idx) = self.components.index_for_type::<T>() else {
            return false;
        };
        let removed = self
            .values
            .get_mut(&idx)
            .map(|p| p.remove(&entity).is_some())
            .unwrap_or(false);
        if removed {
            self.structural += 1;
        }
        removed
    }
    pub fn remove_info(&mut self, info_idx: usize, entity: Entity) -> bool {
        self.values
            .get_mut(&info_idx)
            .map(|p| p.remove(&entity).is_some())
            .unwrap_or(false)
    }
    pub fn value(&self, info_idx: usize, entity: Entity) -> Option<&dyn Any> {
        self.values
            .get(&info_idx)?
            .get(&entity)
            .map(|b| b.as_ref() as &dyn Any)
    }
    pub fn value_mut(&mut self, info_idx: usize, entity: Entity) -> Option<&mut (dyn Any + Send)> {
        self.values
            .get_mut(&info_idx)?
            .get_mut(&entity)
            .map(|b| b.as_mut() as &mut (dyn Any + Send))
    }
    pub fn pool_entities(&self, info_idx: usize) -> Vec<Entity> {
        self.values
            .get(&info_idx)
            .map(|p| p.keys().copied().collect())
            .unwrap_or_default()
    }
    pub fn pool_size(&self, info_idx: usize) -> usize {
        self.values.get(&info_idx).map(|p| p.len()).unwrap_or(0)
    }

    pub fn set_local_transform(&mut self, entity: Entity, local: crate::math::Transform) -> bool {
        let Some(t) = self.get_mut::<TransformComponent>(entity) else {
            return false;
        };
        t.local = local;
        t.local_dirty = true;
        t.world_dirty = true;
        true
    }
    /// Recompose local/world matrices parents-first.
    pub fn resolve_transforms(&mut self) {
        let order = self.hierarchy_order();
        let mut seen: HashSet<Entity> = HashSet::new();
        let compute = |scene: &mut Self, e: Entity, seen: &mut HashSet<Entity>| {
            if !seen.insert(e) {
                return;
            }
            let parent = scene.hierarchy.parent(e);
            let parent_world = if parent != K_INVALID_ENTITY && scene.valid(parent) {
                match scene.get::<TransformComponent>(parent) {
                    Some(p) => p.world_matrix,
                    None => crate::math::Mat4::identity(),
                }
            } else {
                crate::math::Mat4::identity()
            };
            if let Some(t) = scene.get_mut::<TransformComponent>(e) {
                t.local_matrix = t.local.matrix();
                t.world_matrix = if parent == K_INVALID_ENTITY {
                    t.local_matrix
                } else {
                    parent_world * t.local_matrix
                };
                t.local_dirty = false;
                t.world_dirty = false;
            }
        };
        for e in &order {
            compute(self, *e, &mut seen);
        }
        for e in self.entities() {
            if !seen.contains(&e) {
                compute(self, e, &mut seen);
            }
        }
    }
    pub fn name_of(&self, entity: Entity) -> Option<&str> {
        self.get::<NameComponent>(entity).map(|n| n.name.as_str())
    }
    pub fn set_name(&mut self, entity: Entity, name: &str) -> bool {
        if let Some(n) = self.get_mut::<NameComponent>(entity) {
            n.name = name.to_string();
            true
        } else {
            self.add_component(entity, NameComponent::new(name))
        }
    }
}
