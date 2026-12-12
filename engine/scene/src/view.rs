//! Component views, ported from `View.h`: entities owning every include
//! and no exclude. The C++ view leads iteration from the smallest include
//! pool (ties by type id) and asserts on structural change mid-iteration;
//! this port materializes the matching list plus the structural version
//! snapshot so callers can detect mutation (`is_stale`).

use crate::entity::Entity;
use crate::registry::Scene;

/// Materialized view result with the structural-version snapshot taken at
/// resolution time.
#[derive(Clone, Debug)]
pub struct View {
    entities: Vec<Entity>,
    structural_version: u64,
}
impl View {
    pub fn entities(&self) -> &[Entity] {
        &self.entities
    }
    pub fn len(&self) -> usize {
        self.entities.len()
    }
    pub fn is_empty(&self) -> bool {
        self.entities.is_empty()
    }
    pub fn structural_version(&self) -> u64 {
        self.structural_version
    }
    pub fn is_stale(&self, scene: &Scene) -> bool {
        scene.structural_version() != self.structural_version
    }
    pub fn iter(&self) -> std::slice::Iter<'_, Entity> {
        self.entities.iter()
    }
}
impl IntoIterator for View {
    type Item = Entity;
    type IntoIter = std::vec::IntoIter<Entity>;
    fn into_iter(self) -> Self::IntoIter {
        self.entities.into_iter()
    }
}
impl<'a> IntoIterator for &'a View {
    type Item = &'a Entity;
    type IntoIter = std::slice::Iter<'a, Entity>;
    fn into_iter(self) -> Self::IntoIter {
        self.entities.iter()
    }
}

impl Scene {
    /// Entities owning all `includes` (component names) and none of
    /// `excludes`, in ascending entity-index order. Unknown include names
    /// yield an empty view; unknown excludes are ignored (no pool).
    pub fn view(&self, includes: &[&str], excludes: &[&str]) -> View {
        let include_idx: Vec<Option<usize>> = includes
            .iter()
            .map(|n| self.components.find_index(n))
            .collect();
        let exclude_idx: Vec<usize> = excludes
            .iter()
            .filter_map(|n| self.components.find_index(n))
            .collect();
        let entities = if include_idx.iter().any(|i| i.is_none()) {
            Vec::new()
        } else {
            // Leader = smallest include pool ( C++ leads from it; ties by
            // registration order here), then ascending entity order for
            // determinism (our pools are hash-backed).
            let leader = include_idx
                .iter()
                .flatten()
                .min_by_key(|&&idx| self.pool_size(idx))
                .copied();
            let mut out: Vec<Entity> = match leader {
                Some(li) => self
                    .pool_entities(li)
                    .into_iter()
                    .filter(|e| {
                        include_idx
                            .iter()
                            .flatten()
                            .all(|&idx| self.has_info(idx, *e))
                            && exclude_idx.iter().all(|&idx| !self.has_info(idx, *e))
                    })
                    .collect(),
                None => Vec::new(),
            };
            out.sort_by_key(|e| crate::entity::entity_index(*e));
            out
        };
        View {
            entities,
            structural_version: self.structural_version(),
        }
    }
    /// Convenience: entities having all named components (no excludes).
    pub fn view_all(&self, includes: &[&str]) -> View {
        self.view(includes, &[])
    }
}
