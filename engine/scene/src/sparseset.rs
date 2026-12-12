//! Paged sparse-set component storage, ported from `SparseSet.h`
//! (`ComponentPool<T>`): sparse cells pack `(dense_index, generation)`
//! in the Entity layout so a recycled slot cannot be mistaken for its
//! previous owner; removal is swap-and-pop with payload swap.

use crate::entity::{
    Entity, K_ENTITY_NO_INDEX, K_INVALID_ENTITY, entity_index, entity_version, pack_entity,
};

pub const K_SPARSE_PAGE_SHIFT: u32 = 12;
pub const K_SPARSE_PAGE_SIZE: usize = 1 << K_SPARSE_PAGE_SHIFT;
pub const K_SPARSE_PAGE_MASK: usize = K_SPARSE_PAGE_SIZE - 1;
pub const K_SPARSE_EMPTY_CELL: u32 = 0xFFFF_FFFF;

fn cell_dense_index(cell: u32) -> usize {
    (cell & crate::entity::K_ENTITY_INDEX_MASK) as usize
}
fn cell_version(cell: u32) -> u32 {
    entity_version(cell)
}

#[derive(Clone, Debug)]
pub struct SparseSet<T> {
    pages: Vec<Option<Box<[u32; K_SPARSE_PAGE_SIZE]>>>,
    dense: Vec<Entity>,
    payload: Vec<T>,
}
impl<T> Default for SparseSet<T> {
    fn default() -> Self {
        Self::new()
    }
}
impl<T> SparseSet<T> {
    pub fn new() -> Self {
        Self {
            pages: Vec::new(),
            dense: Vec::new(),
            payload: Vec::new(),
        }
    }
    pub fn len(&self) -> usize {
        self.dense.len()
    }
    pub fn is_empty(&self) -> bool {
        self.dense.is_empty()
    }
    pub fn entities(&self) -> &[Entity] {
        &self.dense
    }
    pub fn entity_at(&self, slot: usize) -> Entity {
        self.dense[slot]
    }
    pub fn reserve(&mut self, capacity: usize) {
        self.dense.reserve(capacity);
        self.payload.reserve(capacity);
    }
    fn cell(&self, entity_index: u32) -> Option<u32> {
        let page = entity_index as usize >> K_SPARSE_PAGE_SHIFT;
        let slot = self.pages.get(page)?.as_ref()?;
        Some(slot[entity_index as usize & K_SPARSE_PAGE_MASK])
    }
    fn cell_mut(&mut self, index: u32) -> &mut u32 {
        let page = index as usize >> K_SPARSE_PAGE_SHIFT;
        if page >= self.pages.len() {
            self.pages.resize_with(page + 1, || None);
        }
        let slot = self.pages[page]
            .get_or_insert_with(|| Box::new([K_SPARSE_EMPTY_CELL; K_SPARSE_PAGE_SIZE]));
        &mut slot[index as usize & K_SPARSE_PAGE_MASK]
    }
    pub fn contains(&self, entity: Entity) -> bool {
        if entity == K_INVALID_ENTITY || entity_version(entity) == 0 {
            return false;
        }
        match self.cell(entity_index(entity)) {
            Some(cell) => {
                cell != K_SPARSE_EMPTY_CELL
                    && cell_version(cell) == entity_version(entity)
                    && cell_dense_index(cell) < self.dense.len()
                    && self.dense[cell_dense_index(cell)] == entity
            }
            None => false,
        }
    }
    pub fn index_of(&self, entity: Entity) -> usize {
        if entity == K_INVALID_ENTITY {
            return K_ENTITY_NO_INDEX as usize;
        }
        match self.cell(entity_index(entity)) {
            Some(cell)
                if cell != K_SPARSE_EMPTY_CELL && cell_version(cell) == entity_version(entity) =>
            {
                cell_dense_index(cell)
            }
            _ => K_ENTITY_NO_INDEX as usize,
        }
    }
    pub fn index_of_opt(&self, entity: Entity) -> Option<usize> {
        let i = self.index_of(entity);
        if i == K_ENTITY_NO_INDEX as usize {
            None
        } else {
            Some(i)
        }
    }
    fn push_dense(&mut self, entity: Entity) {
        let slot = self.dense.len();
        debug_assert!(entity_version(entity) != 0);
        *self.cell_mut(entity_index(entity)) = pack_entity(slot as u32, entity_version(entity));
        self.dense.push(entity);
    }
    pub fn emplace(&mut self, entity: Entity, value: T) -> &mut T {
        debug_assert!(
            entity_version(entity) != 0,
            "cannot emplace on an invalid entity"
        );
        debug_assert!(!self.contains(entity), "component already present");
        self.push_dense(entity);
        self.payload.push(value);
        self.payload.last_mut().unwrap()
    }
    pub fn remove(&mut self, entity: Entity) -> bool {
        let Some(slot) = self.index_of_opt(entity) else {
            return false;
        };
        let last = self.dense.len() - 1;
        if slot != last {
            let moved = self.dense[last];
            self.dense[slot] = moved;
            *self.cell_mut(entity_index(moved)) = pack_entity(slot as u32, entity_version(moved));
            self.payload.swap(slot, last);
        }
        *self.cell_mut(entity_index(entity)) = K_SPARSE_EMPTY_CELL;
        self.dense.pop();
        self.payload.pop();
        true
    }
    pub fn clear(&mut self) {
        self.pages.clear();
        self.dense.clear();
        self.payload.clear();
    }
}
impl<T: Default> SparseSet<T> {
    pub fn emplace_default(&mut self, entity: Entity) -> &mut T {
        self.emplace(entity, T::default())
    }
}
impl<T> SparseSet<T> {
    pub fn get(&self, entity: Entity) -> Option<&T> {
        self.index_of_opt(entity).map(|i| &self.payload[i])
    }
    pub fn get_mut(&mut self, entity: Entity) -> Option<&mut T> {
        match self.index_of_opt(entity) {
            Some(i) => Some(&mut self.payload[i]),
            None => None,
        }
    }
    pub fn at(&self, slot: usize) -> &T {
        &self.payload[slot]
    }
    pub fn at_mut(&mut self, slot: usize) -> &mut T {
        &mut self.payload[slot]
    }
    pub fn data(&self) -> &[T] {
        &self.payload
    }
    pub fn data_mut(&mut self) -> &mut [T] {
        &mut self.payload
    }
    pub fn patch(&mut self, entity: Entity, f: impl FnOnce(&mut T)) -> bool {
        match self.get_mut(entity) {
            Some(v) => {
                f(v);
                true
            }
            None => false,
        }
    }
}

/// Tag-pool flavour: payload is `()`; mirrors `ComponentPool<Tag>` where
/// `is_tag` payloads occupy no storage (`raw_at` returns null).
pub type TagSet = SparseSet<()>;
