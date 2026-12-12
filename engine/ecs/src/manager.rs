//! Archetype storage ported from `engine/ecs/{include,src}/Ecs.*`.
//!
//! The C++ chunk holds one raw byte block per chunk and moves fragments with
//! `memcpy`/`memmove` plus function-pointer constructors. Here every chunk owns
//! typed columns (`Vec<T>` behind a trait object), so moving an entity between
//! archetypes moves values, not bytes, and a slot index is always relative to
//! its own chunk. There is no interior pointer into storage and no `unsafe`.

use std::any::Any;
use std::collections::HashMap;

use crate::store::ConcurrentStore;
use crate::types::{
    EntityHandle, TypeId, kDefaultChunkMemory, kInvalidIndex, kInvalidSlot,
    kMaxFragmentsPerArchetype, kMinEntitiesPerChunk,
};

/// One typed column. Implemented for `Vec<T>`; the trait exposes only whole
/// value operations, so a column can never be copied as raw bytes.
pub trait Column: Send + Sync {
    fn type_id(&self) -> TypeId;
    fn element_size(&self) -> usize;
    fn len(&self) -> usize;
    fn is_empty(&self) -> bool {
        self.len() == 0
    }
    fn push_default(&mut self);
    fn default_boxed(&mut self) -> Box<dyn Any + Send + Sync>;
    fn take(&mut self, slot: usize) -> Box<dyn Any + Send + Sync>;
    fn push_owned(&mut self, value: Box<dyn Any + Send + Sync>);
    fn swap_remove(&mut self, slot: usize);
    fn as_any(&self) -> &dyn Any;
    fn as_any_mut(&mut self) -> &mut dyn Any;
}

impl<T> Column for Vec<T>
where
    T: Default + Send + Sync + 'static,
{
    fn type_id(&self) -> TypeId {
        crate::types::type_of::<T>()
    }

    fn element_size(&self) -> usize {
        size_of::<T>()
    }

    fn len(&self) -> usize {
        Vec::len(self)
    }

    fn push_default(&mut self) {
        self.push(T::default());
    }

    fn default_boxed(&mut self) -> Box<dyn Any + Send + Sync> {
        self.push(T::default());
        Box::new(self.pop().expect("a row was just pushed"))
    }

    fn take(&mut self, slot: usize) -> Box<dyn Any + Send + Sync> {
        Box::new(std::mem::take(&mut self[slot]))
    }

    fn push_owned(&mut self, value: Box<dyn Any + Send + Sync>) {
        let value = value
            .downcast::<T>()
            .expect("column/downcast type mismatch");
        self.push(*value);
    }

    fn swap_remove(&mut self, slot: usize) {
        Vec::swap_remove(self, slot);
    }

    fn as_any(&self) -> &dyn Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }
}

/// One unique composition. Types are sorted, so `{A, B}` and `{B, A}` are the
/// same archetype, as in the C++ implementation.
pub struct Archetype {
    pub types: Vec<TypeId>,
    pub chunks: Vec<u32>,
    pub chunk_memory: u32,
    pub entities_per_chunk: u32,
}

impl Archetype {
    #[must_use]
    pub fn has(&self, ty: TypeId) -> bool {
        self.types.contains(&ty)
    }

    #[must_use]
    pub fn matches(&self, set: &[TypeId]) -> bool {
        self.types == set
    }

    fn column_index(&self, ty: TypeId) -> Option<usize> {
        self.types.iter().position(|candidate| *candidate == ty)
    }
}

/// A fixed-capacity block of one archetype. Handles and typed columns both use
/// `slot` as their index; no address from one chunk is valid in another.
pub struct Chunk {
    pub archetype_id: u32,
    pub handles: Vec<EntityHandle>,
    pub capacity: u32,
    columns: Vec<Box<dyn Column>>,
}

impl Chunk {
    #[must_use]
    pub fn count(&self) -> u32 {
        self.handles.len() as u32
    }
}

#[derive(Clone, Copy, Debug)]
struct EntityRecord {
    archetype_id: u32,
    chunk: u32,
    slot: u32,
    serial: u32,
}

type Factory = fn() -> Box<dyn Column>;

/// Storage and bookkeeping. Single-threaded by contract, matching the C++
/// `EntityManager` ("mutations run on the game thread; off-thread work defers").
pub struct EntityManager {
    archetypes: Vec<Archetype>,
    chunks: Vec<Chunk>,
    records: Vec<EntityRecord>,
    free_records: Vec<u32>,
    free_chunks: Vec<u32>,
    archetype_table_version: u32,
    archetype_count_at_change: u32,
    live_entities: u32,
    processing_depth: u32,
    is_game_thread: bool,
    handle_store: Option<ConcurrentStore>,
    /// Global component registry: id -> column factory. Registering a type
    /// never changes an archetype's composition, exactly like C++
    /// `fragment_type<T>()`, which only records size and hooks.
    factories: HashMap<TypeId, Factory>,
}

impl Default for EntityManager {
    fn default() -> Self {
        Self::new()
    }
}

impl EntityManager {
    #[must_use]
    pub fn new() -> Self {
        Self {
            archetypes: Vec::new(),
            chunks: Vec::new(),
            records: Vec::new(),
            free_records: Vec::new(),
            free_chunks: Vec::new(),
            archetype_table_version: 0,
            archetype_count_at_change: 0,
            live_entities: 0,
            processing_depth: 0,
            is_game_thread: true,
            handle_store: None,
            factories: HashMap::new(),
        }
    }

    /// Registers the column factory for `T`. Calling this twice is a no-op.
    pub fn register<T>(&mut self, _archetype: u32)
    where
        T: Default + Send + Sync + 'static,
    {
        fn factory<T: Default + Send + Sync + 'static>() -> Box<dyn Column> {
            Box::new(Vec::<T>::new())
        }
        self.factories
            .entry(crate::types::type_of::<T>())
            .or_insert(factory::<T> as Factory);
    }

    #[must_use]
    pub fn has_fragment(&self, entity: EntityHandle, ty: TypeId) -> bool {
        let (chunk, _slot) = match self.resolve(entity) {
            Some(address) => address,
            None => return false,
        };
        let layout = &self.archetypes[self.chunks[chunk as usize].archetype_id as usize];
        layout.has(ty)
    }

    #[must_use]
    pub fn is_alive(&self, entity: EntityHandle) -> bool {
        if !entity.is_valid() || entity.index as usize >= self.records.len() {
            return false;
        }
        let record = &self.records[entity.index as usize];
        record.serial == entity.serial && record.chunk != kInvalidIndex
    }

    #[must_use]
    pub fn resolve(&self, entity: EntityHandle) -> Option<(u32, u32)> {
        if !self.is_alive(entity) {
            return None;
        }
        let record = &self.records[entity.index as usize];
        Some((record.chunk, record.slot))
    }

    #[must_use]
    pub fn archetype_count(&self) -> u32 {
        self.archetypes.len() as u32
    }

    #[must_use]
    pub fn archetype(&self, id: u32) -> &Archetype {
        &self.archetypes[id as usize]
    }

    #[must_use]
    pub fn chunk_count(&self) -> u32 {
        self.chunks.len() as u32
    }

    #[must_use]
    pub fn chunk(&self, id: u32) -> &Chunk {
        &self.chunks[id as usize]
    }

    #[must_use]
    pub fn chunk_count_of_archetype(&self, id: u32) -> u32 {
        self.archetypes[id as usize].chunks.len() as u32
    }

    #[must_use]
    pub fn archetype_table_version(&self) -> u32 {
        self.archetype_table_version
    }

    #[must_use]
    pub fn archetypes_newer_than(&self, recorded: u32) -> u32 {
        self.archetype_count_at_change.saturating_sub(recorded)
    }

    #[must_use]
    pub fn live_entity_count(&self) -> u32 {
        self.live_entities
    }

    #[must_use]
    pub fn mutations_must_defer(&self) -> bool {
        self.processing_depth > 0 || !self.is_game_thread
    }

    pub fn set_game_thread(&mut self, value: bool) {
        self.is_game_thread = value;
    }

    pub fn begin_processing(&mut self) {
        self.processing_depth += 1;
    }

    pub fn end_processing(&mut self) {
        if self.processing_depth > 0 {
            self.processing_depth -= 1;
        }
    }

    #[must_use]
    pub fn processing_depth(&self) -> u32 {
        self.processing_depth
    }

    #[must_use]
    pub fn find_archetype(&self, fragments: &[TypeId]) -> u32 {
        for (index, layout) in self.archetypes.iter().enumerate() {
            if layout.matches(fragments) {
                return index as u32;
            }
        }
        kInvalidIndex
    }

    fn stride_of(&self, archetype: u32) -> u32 {
        let layout = &self.archetypes[archetype as usize];
        let bytes: u32 = layout
            .types
            .iter()
            .filter_map(|ty| self.factories.get(ty))
            .map(|factory| factory().element_size() as u32)
            .sum();
        if bytes == 0 { 1 } else { bytes }
    }

    /// Creates (or reuses) an archetype for a composition. `register` maps the
    /// composition's ids to concrete Rust column factories.
    pub fn archetype_id_for_with(
        &mut self,
        fragments: &[TypeId],
        chunk_memory: u32,
        register: impl FnOnce(&mut Self, u32),
    ) -> u32 {
        if fragments.len() > kMaxFragmentsPerArchetype {
            return kInvalidIndex;
        }
        let mut sorted = fragments.to_vec();
        sorted.sort_unstable();
        sorted.dedup();
        let existing = self.find_archetype(&sorted);
        if existing != kInvalidIndex {
            return existing;
        }
        let budget = if chunk_memory == 0 {
            kDefaultChunkMemory
        } else {
            chunk_memory
        };
        self.archetypes.push(Archetype {
            types: sorted,
            chunks: Vec::new(),
            chunk_memory: budget,
            entities_per_chunk: kMinEntitiesPerChunk,
        });
        let id = self.archetype_count() - 1;
        register(self, id);
        self.update_capacity(id, budget);
        self.archetype_table_version += 1;
        self.archetype_count_at_change = self.archetype_count();
        id
    }

    fn update_capacity(&mut self, id: u32, budget: u32) {
        let bytes_per_entity = size_of::<EntityHandle>() as u32 + self.stride_of(id);
        self.archetypes[id as usize].entities_per_chunk =
            std::cmp::max(kMinEntitiesPerChunk, budget / bytes_per_entity);
    }

    /// Creates an entity with fresh default payloads in its chunk.
    pub fn create_entity_with(
        &mut self,
        fragments: &[TypeId],
        chunk_memory: u32,
        register: impl FnOnce(&mut Self, u32),
    ) -> EntityHandle {
        let archetype_id = self.archetype_id_for_with(fragments, chunk_memory, register);
        if archetype_id == kInvalidIndex {
            return EntityHandle::default();
        }
        let chunk_id = self.last_chunk_with_room(archetype_id).unwrap_or_else(|| {
            self.allocate_chunk(archetype_id);
            self.archetypes[archetype_id as usize]
                .chunks
                .last()
                .copied()
                .unwrap_or(kInvalidIndex)
        });
        let record_index = self.allocate_record();
        if record_index == kInvalidIndex {
            return EntityHandle::default();
        }
        let serial = match &self.handle_store {
            Some(store) => store.generation_of(record_index),
            None => {
                let current = self.records[record_index as usize].serial;
                if current == 0 { 1 } else { current }
            }
        };
        if serial == 0 {
            return EntityHandle::default();
        }
        let handle = EntityHandle {
            index: record_index,
            serial,
        };
        let slot = self.chunks[chunk_id as usize].count();
        self.records[record_index as usize] = EntityRecord {
            archetype_id,
            chunk: chunk_id,
            slot,
            serial,
        };
        let chunk = &mut self.chunks[chunk_id as usize];
        chunk.handles.push(handle);
        for column in &mut chunk.columns {
            column.push_default();
        }
        self.live_entities += 1;
        handle
    }

    /// Destroys an entity. Payloads are removed with their real destructors; a
    /// moved entity's record is repaired (swap-remove).
    pub fn destroy_entity(&mut self, entity: EntityHandle) -> bool {
        if !self.is_alive(entity) {
            return false;
        }
        let (_archetype_id, chunk_id, slot) = {
            let record = &self.records[entity.index as usize];
            (record.archetype_id, record.chunk, record.slot)
        };
        let last = self.chunks[chunk_id as usize].count() - 1;
        let moved = self.chunks[chunk_id as usize].handles[last as usize];
        let chunk = &mut self.chunks[chunk_id as usize];
        for column in &mut chunk.columns {
            column.swap_remove(slot as usize);
        }
        chunk.handles.swap_remove(slot as usize);
        if slot != last && moved.index != entity.index {
            self.records[moved.index as usize].slot = slot;
        }
        let record = &mut self.records[entity.index as usize];
        record.chunk = kInvalidIndex;
        record.slot = kInvalidSlot;
        record.serial = if record.serial == u32::MAX {
            1
        } else {
            record.serial + 1
        };
        self.release_record(entity.index);
        self.live_entities -= 1;
        true
    }

    /// Moves an entity's payloads to `target_archetype`. Values are moved, not
    /// bit-copied, so an owning component never has two live owners.
    pub fn move_to_archetype(&mut self, entity: EntityHandle, target: u32) -> bool {
        if !self.is_alive(entity) || target >= self.archetype_count() {
            return false;
        }
        let (from_id, from_chunk, slot) = {
            let record = &self.records[entity.index as usize];
            (record.archetype_id, record.chunk, record.slot)
        };
        if target == from_id {
            return false;
        }
        let destination = match self.last_chunk_with_room(target) {
            Some(id) => id,
            None => {
                self.allocate_chunk(target);
                self.archetypes[target as usize]
                    .chunks
                    .last()
                    .copied()
                    .unwrap_or(kInvalidIndex)
            }
        };
        if destination == kInvalidIndex {
            return false;
        }
        let moved = self.chunks[from_chunk as usize].handles.last().copied();
        let destination_slot = self.chunks[destination as usize].count();
        let target_types = self.archetypes[target as usize].types.clone();
        let source_types = self.archetypes[from_id as usize].types.clone();
        let factories = self.factories.clone();

        // Split the chunk table so the source and destination columns can be
        // borrowed mutably at the same time, with no raw pointers.
        let (a, b) = self
            .chunks
            .split_at_mut(from_chunk.max(destination) as usize);
        let (source_chunk, destination_chunk) = if from_chunk < destination {
            // `a` ends at destination; `b` starts there.
            (&mut a[from_chunk as usize], &mut b[0])
        } else {
            // `a` ends at from_chunk; `b` starts there.
            (&mut b[0], &mut a[destination as usize])
        };

        for ty in &target_types {
            let source_index = source_types.iter().position(|candidate| candidate == ty);
            let value = match source_index {
                Some(index) => source_chunk.columns[index].take(slot as usize),
                None => {
                    let factory = factories.get(ty).unwrap_or_else(|| {
                        panic!("component column was not registered for the target archetype")
                    });
                    let mut column = factory();
                    column.default_boxed()
                }
            };
            let destination_index = target_types
                .iter()
                .position(|candidate| candidate == ty)
                .expect("target type missing from its own archetype");
            destination_chunk.columns[destination_index].push_owned(value);
        }
        for column in &mut source_chunk.columns {
            column.swap_remove(slot as usize);
        }
        source_chunk.handles.swap_remove(slot as usize);
        if let Some(moved) = moved {
            if moved.index != entity.index && slot < source_chunk.count() {
                self.records[moved.index as usize].slot = slot;
            }
        }
        destination_chunk.handles.push(entity);
        let record = &mut self.records[entity.index as usize];
        record.archetype_id = target;
        record.chunk = destination;
        record.slot = destination_slot;
        true
    }

    // ---- composition changes ----------------------------------------------

    pub fn add_fragment_with(
        &mut self,
        entity: EntityHandle,
        ty: TypeId,
        register: &dyn Fn(&mut Self, u32),
    ) -> bool {
        self.move_to_archetype_with(entity, ty, true, register)
    }

    pub fn remove_fragment_with(
        &mut self,
        entity: EntityHandle,
        ty: TypeId,
        register: &dyn Fn(&mut Self, u32),
    ) -> bool {
        self.move_to_archetype_with(entity, ty, false, register)
    }

    pub fn move_to_archetype_with(
        &mut self,
        entity: EntityHandle,
        ty: TypeId,
        adding: bool,
        register: &dyn Fn(&mut Self, u32),
    ) -> bool {
        if !self.is_alive(entity) {
            return false;
        }
        let record = &self.records[entity.index as usize];
        let mut composition = self.archetypes[record.archetype_id as usize].types.clone();
        let present = composition.contains(&ty);
        if adding == present {
            return false; // no-op composition: no move, no notification
        }
        if adding {
            composition.push(ty);
            composition.sort_unstable();
            composition.dedup();
        } else {
            composition.retain(|candidate| *candidate != ty);
        }
        let target =
            self.archetype_id_for_with(&composition, 0, |manager, id| register(manager, id));
        self.move_to_archetype(entity, target)
    }

    // ---- fragment access ---------------------------------------------------

    #[must_use]
    pub fn fragment<T>(&self, chunk: u32, slot: u32) -> Option<&T>
    where
        T: Send + Sync + 'static,
    {
        let block = self.chunks.get(chunk as usize)?;
        let _ = block.handles.get(slot as usize)?;
        let layout = self.archetypes.get(block.archetype_id as usize)?;
        let index = layout.column_index(crate::types::type_of::<T>())?;
        block.columns[index]
            .as_any()
            .downcast_ref::<Vec<T>>()
            .and_then(|column| column.get(slot as usize))
    }

    #[must_use]
    pub fn fragment_mut<T>(&mut self, chunk: u32, slot: u32) -> Option<&mut T>
    where
        T: Send + Sync + 'static,
    {
        let archetype_id = self.chunks.get(chunk as usize)?.archetype_id;
        let index =
            self.archetypes[archetype_id as usize].column_index(crate::types::type_of::<T>())?;
        self.chunks[chunk as usize].columns[index]
            .as_any_mut()
            .downcast_mut::<Vec<T>>()
            .and_then(|column| column.get_mut(slot as usize))
    }

    #[must_use]
    pub fn get<T>(&self, entity: EntityHandle) -> Option<&T>
    where
        T: Send + Sync + 'static,
    {
        self.resolve(entity)
            .and_then(|(chunk, slot)| self.fragment::<T>(chunk, slot))
    }

    #[must_use]
    pub fn get_mut<T>(&mut self, entity: EntityHandle) -> Option<&mut T>
    where
        T: Send + Sync + 'static,
    {
        match self.resolve(entity) {
            Some((chunk, slot)) => self.fragment_mut::<T>(chunk, slot),
            None => None,
        }
    }

    // ---- structural bookkeeping -------------------------------------------

    fn allocate_record(&mut self) -> u32 {
        if let Some(store) = &self.handle_store {
            let index = store.reserve();
            if index != kInvalidIndex && index as usize >= self.records.len() {
                self.records.resize(
                    index as usize + 1,
                    EntityRecord {
                        archetype_id: kInvalidIndex,
                        chunk: kInvalidIndex,
                        slot: kInvalidSlot,
                        serial: 0,
                    },
                );
            }
            return index;
        }
        if let Some(index) = self.free_records.pop() {
            return index;
        }
        let index = self.records.len() as u32;
        self.records.push(EntityRecord {
            archetype_id: kInvalidIndex,
            chunk: kInvalidIndex,
            slot: kInvalidSlot,
            serial: 0,
        });
        index
    }

    fn release_record(&mut self, index: u32) {
        if let Some(store) = &self.handle_store {
            store.release(index);
            if (index as usize) < self.records.len() {
                self.records[index as usize].serial = store.generation_of(index);
            }
        } else {
            self.free_records.push(index);
        }
    }

    pub fn enable_concurrent_handles(&mut self) {
        if self.handle_store.is_none() {
            self.handle_store = Some(ConcurrentStore::new());
        }
    }

    #[must_use]
    pub fn concurrent_handles_enabled(&self) -> bool {
        self.handle_store.is_some()
    }

    #[must_use]
    pub fn is_valid_index(&self, index: u32) -> bool {
        match &self.handle_store {
            Some(store) => store.is_valid_index(index),
            None => {
                (index as usize) < self.records.len() && self.records[index as usize].serial != 0
            }
        }
    }

    #[must_use]
    pub fn handle_generation(&self, index: u32) -> u32 {
        match &self.handle_store {
            Some(store) => store.generation_of(index),
            None => self
                .records
                .get(index as usize)
                .map_or(0, |record| record.serial),
        }
    }

    #[must_use]
    pub fn handle_store_live_count(&self) -> u32 {
        match &self.handle_store {
            Some(store) => store.live_count(),
            None => self.live_entities,
        }
    }

    fn allocate_chunk(&mut self, archetype_id: u32) {
        let capacity = self.archetypes[archetype_id as usize].entities_per_chunk;
        let types = self.archetypes[archetype_id as usize].types.clone();
        let factories = self.factories.clone();
        let columns = types
            .iter()
            .filter_map(|ty| factories.get(ty).map(|f| f()))
            .collect();
        if let Some(position) = self
            .free_chunks
            .iter()
            .enumerate()
            .min_by_key(|(_, id)| **id)
            .map(|(position, _)| position)
        {
            let id = self.free_chunks.swap_remove(position);
            let chunk = &mut self.chunks[id as usize];
            chunk.archetype_id = archetype_id;
            chunk.capacity = capacity;
            chunk.handles.clear();
            chunk.columns = columns;
            self.archetypes[archetype_id as usize].chunks.push(id);
            return;
        }
        let id = self.chunks.len() as u32;
        self.chunks.push(Chunk {
            archetype_id,
            handles: Vec::with_capacity(capacity as usize),
            capacity,
            columns,
        });
        self.archetypes[archetype_id as usize].chunks.push(id);
    }

    #[must_use]
    pub fn chunk_is_free(&self, id: u32) -> bool {
        self.free_chunks.contains(&id)
    }

    /// Parks empty chunks for reuse and returns the bytes actually released.
    pub fn release_empty_chunks(&mut self, byte_budget: u64) -> u64 {
        let mut released = 0u64;
        let strides: Vec<u32> = (0..self.archetype_count())
            .map(|id| self.stride_of(id))
            .collect();
        for (archetype_index, archetype) in self.archetypes.iter_mut().enumerate() {
            let stride = strides[archetype_index];
            let mut keep = Vec::with_capacity(archetype.chunks.len());
            for id in archetype.chunks.drain(..) {
                let bytes = self.chunks[id as usize].capacity as u64
                    * (size_of::<EntityHandle>() as u64 + u64::from(stride));
                let budget_reached = byte_budget != 0 && released >= byte_budget;
                if self.chunks[id as usize].count() == 0 && !budget_reached {
                    self.free_chunks.push(id);
                    self.chunks[id as usize].archetype_id = kInvalidIndex;
                    self.chunks[id as usize].handles = Vec::new();
                    self.chunks[id as usize].columns.clear();
                    released += bytes;
                } else {
                    keep.push(id);
                }
            }
            archetype.chunks = keep;
            if byte_budget != 0 && released >= byte_budget {
                break;
            }
        }
        released
    }

    fn last_chunk_with_room(&self, archetype: u32) -> Option<u32> {
        let layout = &self.archetypes[archetype as usize];
        let candidate = *layout.chunks.last()?;
        let chunk = &self.chunks[candidate as usize];
        if chunk.count() < chunk.capacity {
            Some(candidate)
        } else {
            None
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::{kInvalidIndex, type_of};

    #[derive(Default, Clone, Copy, Debug, PartialEq)]
    struct Position {
        x: f32,
        y: f32,
    }
    #[derive(Default, Clone, Copy, Debug, PartialEq)]
    struct Velocity(f32);

    fn register_position(manager: &mut EntityManager, archetype: u32) {
        manager.register::<Position>(archetype);
    }

    #[test]
    fn one_archetype_per_composition() {
        let mut manager = EntityManager::new();
        let first = manager.archetype_id_for_with(
            &[type_of::<Position>(), type_of::<Velocity>()],
            0,
            |manager, id| {
                manager.register::<Position>(id);
                manager.register::<Velocity>(id);
            },
        );
        let second = manager.archetype_id_for_with(
            &[type_of::<Velocity>(), type_of::<Position>()],
            0,
            |manager, id| {
                manager.register::<Position>(id);
                manager.register::<Velocity>(id);
            },
        );
        assert_eq!(first, second);
        assert_eq!(manager.archetype_count(), 1);
        assert_eq!(manager.archetype(first).types.len(), 2);
    }

    #[test]
    fn handles_carry_a_generation() {
        let mut manager = EntityManager::new();
        let fragments = [type_of::<Position>()];
        let first = manager.create_entity_with(&fragments, 0, register_position);
        let second = manager.create_entity_with(&fragments, 0, register_position);
        assert_ne!(first.index, second.index);
        assert!(manager.destroy_entity(first));
        assert!(!manager.is_alive(first));
        assert!(!manager.destroy_entity(first));
        let recycled = manager.create_entity_with(&fragments, 0, register_position);
        assert_eq!(recycled.index, first.index);
        assert_ne!(recycled.serial, first.serial);
        assert_eq!(manager.live_entity_count(), 2);
        assert!(!manager.is_alive(EntityHandle {
            index: kInvalidIndex - 2,
            serial: 1
        }));
    }

    #[test]
    fn chunks_are_fixed_budget_blocks_and_fragments_round_trip() {
        let mut manager = EntityManager::new();
        let budget = 4 * (size_of::<Position>() as u32 + size_of::<EntityHandle>() as u32);
        let fragments = [type_of::<Position>()];
        let archetype = manager.archetype_id_for_with(&fragments, budget, register_position);
        assert_eq!(manager.archetype(archetype).entities_per_chunk, 4);
        let mut handles = Vec::new();
        for index in 0..12 {
            let handle = manager.create_entity_with(&fragments, budget, register_position);
            handles.push(handle);
            let (chunk, slot) = manager.resolve(handle).unwrap();
            *manager.fragment_mut::<Position>(chunk, slot).unwrap() = Position {
                x: index as f32,
                y: 0.0,
            };
        }
        assert_eq!(manager.chunk_count_of_archetype(archetype), 3);
        for (index, handle) in handles.iter().enumerate() {
            let value = manager.get::<Position>(*handle).unwrap();
            assert_eq!(value.x, index as f32);
        }
    }

    #[test]
    fn destroy_keeps_the_rest_addressable() {
        let mut manager = EntityManager::new();
        let fragments = [type_of::<Position>()];
        let handles: Vec<_> = (0..8)
            .map(|_| manager.create_entity_with(&fragments, 0, register_position))
            .collect();
        for (index, handle) in handles.iter().enumerate() {
            let (chunk, slot) = manager.resolve(*handle).unwrap();
            manager.fragment_mut::<Position>(chunk, slot).unwrap().x = index as f32 + 1.0;
        }
        assert!(manager.destroy_entity(handles[0]));
        assert_eq!(manager.live_entity_count(), 7);
        for (index, handle) in handles.iter().enumerate().skip(1) {
            assert!(manager.is_alive(*handle));
            assert_eq!(
                manager.get::<Position>(*handle).unwrap().x,
                index as f32 + 1.0
            );
        }
    }

    #[test]
    fn move_between_archetypes_preserves_shared_payload_and_defaults_new_one() {
        let mut manager = EntityManager::new();
        let position_only = [type_of::<Position>()];
        let both = [type_of::<Position>(), type_of::<Velocity>()];
        let handle = manager.create_entity_with(&position_only, 0, register_position);
        manager.get_mut::<Position>(handle).unwrap().x = 42.0;
        let target = manager.archetype_id_for_with(&both, 0, |manager, id| {
            manager.register::<Position>(id);
            manager.register::<Velocity>(id);
        });
        assert!(manager.move_to_archetype(handle, target));
        assert_eq!(manager.get::<Position>(handle).unwrap().x, 42.0);
        assert_eq!(manager.get::<Velocity>(handle).unwrap().0, 0.0);
        assert!(manager.has_fragment(handle, type_of::<Velocity>()));
    }
}
