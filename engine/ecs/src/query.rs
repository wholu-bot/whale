//! Queries ported from `engine/ecs/{include,src}/Query.*`.
//!
//! The cache lives behind `&mut self` instead of C++ `mutable` fields; the
//! invalidation rules and chunk-atomic limiter are otherwise the same.

use crate::manager::{Archetype, EntityManager};
use crate::types::{EntityHandle, TypeId, kInvalidIndex};

/// A visitor receives the entity handle plus its archetype address.
pub type EntityVisitor<'a> = &'a mut dyn FnMut(EntityHandle, u32, u32);

/// Running budget shared across passes; a matched chunk is always finished.
#[derive(Default, Clone, Copy)]
pub struct QueryLimiter {
    pub entity_limit: u32,
    pub consumed: u32,
}

/// Inherent alias, mirroring `Query::Limiter` in the C++ header.
pub type Limiter = QueryLimiter;

#[derive(Default)]
pub struct Query {
    all: Vec<TypeId>,
    any: Vec<TypeId>,
    none: Vec<TypeId>,
    cached: Vec<u32>,
    recorded_version: u32,
    recorded_count: u32,
    requirements_dirty: bool,
    enumeration_count: u32,
}

impl Query {
    #[must_use]
    pub fn new() -> Self {
        Self {
            requirements_dirty: true,
            ..Self::default()
        }
    }

    pub fn require_all(&mut self, ty: TypeId) -> &mut Self {
        if !self.all.contains(&ty) {
            self.all.push(ty);
        }
        self.requirements_dirty = true;
        self
    }

    pub fn require_any(&mut self, types: &[TypeId]) -> &mut Self {
        for ty in types {
            if !self.any.contains(ty) {
                self.any.push(*ty);
            }
        }
        self.requirements_dirty = true;
        self
    }

    pub fn require_none(&mut self, types: &[TypeId]) -> &mut Self {
        for ty in types {
            if !self.none.contains(ty) {
                self.none.push(*ty);
            }
        }
        self.requirements_dirty = true;
        self
    }

    pub fn clear(&mut self) -> &mut Self {
        self.all.clear();
        self.any.clear();
        self.none.clear();
        self.requirements_dirty = true;
        self
    }

    #[must_use]
    pub fn matches(&self, layout: &Archetype) -> bool {
        if self.all.iter().any(|ty| !layout.has(*ty)) {
            return false;
        }
        if !self.any.is_empty() && !self.any.iter().any(|ty| layout.has(*ty)) {
            return false;
        }
        !self.none.iter().any(|ty| layout.has(*ty))
    }

    fn refresh(&mut self, manager: &EntityManager) {
        let version = manager.archetype_table_version();
        if !self.requirements_dirty && self.recorded_version == version {
            return;
        }
        let count = manager.archetype_count();
        if self.requirements_dirty || self.cached.is_empty() {
            self.cached.clear();
            for id in 0..count {
                if self.matches(manager.archetype(id)) {
                    self.cached.push(id);
                }
            }
        } else {
            let mut merged =
                Vec::with_capacity(self.cached.len() + (count - self.recorded_count) as usize);
            let mut cached_index = 0;
            for id in 0..count {
                if cached_index < self.cached.len() && self.cached[cached_index] == id {
                    merged.push(id);
                    cached_index += 1;
                } else if id >= self.recorded_count && self.matches(manager.archetype(id)) {
                    merged.push(id);
                }
            }
            self.cached = merged;
        }
        self.recorded_version = version;
        self.recorded_count = count;
        self.requirements_dirty = false;
        self.enumeration_count += 1;
    }

    #[must_use]
    pub fn is_stale(&self, manager: &EntityManager) -> bool {
        self.requirements_dirty || self.recorded_version != manager.archetype_table_version()
    }

    #[must_use]
    pub fn stale_archetype_count(&self, manager: &EntityManager) -> u32 {
        if self.requirements_dirty {
            manager.archetype_count()
        } else {
            manager.archetypes_newer_than(self.recorded_count)
        }
    }

    #[must_use]
    pub fn enumeration_count(&self) -> u32 {
        self.enumeration_count
    }

    #[must_use]
    pub fn matching_archetypes(&mut self, manager: &EntityManager) -> &[u32] {
        self.refresh(manager);
        &self.cached
    }

    #[must_use]
    pub fn matched_archetype_count(&mut self, manager: &EntityManager) -> u32 {
        self.refresh(manager);
        self.cached.len() as u32
    }

    /// Visits every matching entity in one pass over a fixed archetype list.
    #[must_use]
    pub fn for_each(&mut self, manager: &EntityManager, visitor: EntityVisitor<'_>) -> u32 {
        self.refresh(manager);
        let mut visited = 0;
        for archetype_id in &self.cached {
            for chunk_id in &manager.archetype(*archetype_id).chunks {
                let chunk = manager.chunk(*chunk_id);
                for slot in 0..chunk.count() as usize {
                    visitor(chunk.handles[slot], *chunk_id, slot as u32);
                    visited += 1;
                }
            }
        }
        visited
    }

    #[must_use]
    pub fn for_each_limited(
        &mut self,
        manager: &EntityManager,
        limiter: &mut Limiter,
        visitor: EntityVisitor<'_>,
    ) -> u32 {
        self.refresh(manager);
        let already_consumed = limiter.consumed;
        let mut visited = 0;
        let mut skipped = 0;
        for archetype_id in &self.cached {
            for chunk_id in &manager.archetype(*archetype_id).chunks {
                let chunk = manager.chunk(*chunk_id);
                let mut stop_after_chunk = false;
                for slot in 0..chunk.count() as usize {
                    if skipped < already_consumed {
                        skipped += 1;
                        continue;
                    }
                    visitor(chunk.handles[slot], *chunk_id, slot as u32);
                    visited += 1;
                    limiter.consumed += 1;
                    if limiter.consumed >= limiter.entity_limit {
                        stop_after_chunk = true;
                    }
                }
                if stop_after_chunk {
                    return visited;
                }
            }
        }
        visited
    }

    /// The job list used by the scheduler: one job per archetype chunk.
    #[must_use]
    pub fn jobs(&mut self, manager: &EntityManager) -> Vec<(u32, u32, u32)> {
        self.refresh(manager);
        let mut jobs = Vec::new();
        for archetype_id in &self.cached {
            if *archetype_id == kInvalidIndex {
                continue;
            }
            for chunk_id in &manager.archetype(*archetype_id).chunks {
                jobs.push((*archetype_id, *chunk_id, manager.chunk(*chunk_id).count()));
            }
        }
        jobs
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::manager::EntityManager;
    use crate::types::type_of;

    #[allow(dead_code)]
    #[derive(Default)]
    struct Position(f32);
    #[allow(dead_code)]
    #[derive(Default)]
    struct Velocity(f32);
    #[derive(Default)]
    struct Frozen;

    fn spawn(manager: &mut EntityManager, fragments: &[TypeId], count: u32) {
        for _ in 0..count {
            manager.create_entity_with(fragments, 0, |manager, id| {
                manager.register::<Position>(id);
                manager.register::<Velocity>(id);
                manager.register::<Frozen>(id);
            });
        }
    }

    #[test]
    fn all_any_none_and_invalidation() {
        let mut manager = EntityManager::new();
        spawn(
            &mut manager,
            &[type_of::<Position>(), type_of::<Velocity>()],
            7,
        );
        spawn(&mut manager, &[type_of::<Position>()], 5);
        spawn(&mut manager, &[type_of::<Velocity>()], 3);
        let mut query = Query::new();
        query.require_all(type_of::<Position>());
        let mut noop = |_, _, _| {};
        assert_eq!(query.for_each(&manager, &mut noop), 12);
        query.require_all(type_of::<Velocity>());
        assert_eq!(query.for_each(&manager, &mut noop), 7);
        assert_eq!(query.matched_archetype_count(&manager), 1);

        let mut any = Query::new();
        any.require_any(&[type_of::<Position>(), type_of::<Velocity>()]);
        assert_eq!(any.for_each(&manager, &mut noop), 15);
        assert_eq!(any.matched_archetype_count(&manager), 3);

        query.clear();
        query.require_all(type_of::<Position>());
        query.require_none(&[type_of::<Frozen>()]);
        assert_eq!(query.for_each(&manager, &mut noop), 12);

        let enumerations = query.enumeration_count();
        assert_eq!(query.for_each(&manager, &mut noop), 12);
        assert_eq!(query.enumeration_count(), enumerations);
        spawn(
            &mut manager,
            &[type_of::<Position>(), type_of::<Frozen>()],
            2,
        );
        assert!(query.is_stale(&manager));
        assert_eq!(query.for_each(&manager, &mut noop), 12);
        assert_eq!(query.enumeration_count(), enumerations + 1);
    }

    #[test]
    fn limiter_is_chunk_atomic() {
        let mut manager = EntityManager::new();
        let budget = 4 * (size_of::<Position>() as u32 + size_of::<EntityHandle>() as u32);
        let fragments = [type_of::<Position>()];
        for _ in 0..12 {
            manager.create_entity_with(&fragments, budget, |manager, id| {
                manager.register::<Position>(id);
            });
        }
        let mut query = Query::new();
        query.require_all(type_of::<Position>());
        let mut limiter = QueryLimiter {
            entity_limit: 6,
            consumed: 0,
        };
        let mut noop = |_, _, _| {};
        assert_eq!(query.for_each_limited(&manager, &mut limiter, &mut noop), 8);
        assert_eq!(limiter.consumed, 8);
        assert_eq!(query.for_each_limited(&manager, &mut limiter, &mut noop), 4);
        assert_eq!(limiter.consumed, 12);
    }
}
