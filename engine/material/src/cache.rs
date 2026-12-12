//! Strict-LRU compiled-artifact cache. Ported from `MaterialCache.h/.cpp`.

use std::collections::HashMap;

use crate::compiler::{
    MaterialCompileOptions, MaterialCompileResult, MaterialPlan, compile_material,
    material_artifact_key,
};
use crate::graph::MaterialGraph;

#[derive(Clone, Copy, Debug, Default)]
pub struct MaterialCacheStats {
    pub hits: u64,
    pub misses: u64,
    pub evictions: u64,
    pub compiles: u64,
}

struct Entry {
    plan: MaterialPlan,
    last_used: u64,
}

pub struct MaterialCache {
    capacity: usize,
    clock: u64,
    entries: HashMap<u64, Entry>,
    stats: MaterialCacheStats,
}

impl Default for MaterialCache {
    fn default() -> Self {
        Self::new(128)
    }
}

impl MaterialCache {
    #[must_use]
    pub fn new(capacity: usize) -> Self {
        Self {
            capacity,
            clock: 0,
            entries: HashMap::new(),
            stats: MaterialCacheStats::default(),
        }
    }

    #[must_use]
    pub fn contains(&self, artifact_key: u64) -> bool {
        self.entries.contains_key(&artifact_key)
    }

    #[must_use]
    pub fn size(&self) -> usize {
        self.entries.len()
    }

    #[must_use]
    pub fn capacity(&self) -> usize {
        self.capacity
    }

    #[must_use]
    pub fn stats(&self) -> &MaterialCacheStats {
        &self.stats
    }

    pub fn reset_stats(&mut self) {
        self.stats = MaterialCacheStats::default();
    }

    pub fn clear(&mut self) {
        self.entries.clear();
    }

    fn evict_if_needed(&mut self) {
        while self.entries.len() > self.capacity {
            let oldest = self
                .entries
                .iter()
                .min_by_key(|(_, entry)| entry.last_used)
                .map(|(key, _)| *key)
                .expect("entries is non-empty while over capacity");
            self.entries.remove(&oldest);
            self.stats.evictions += 1;
        }
    }

    pub fn compile(
        &mut self,
        graph: &MaterialGraph,
        options: &MaterialCompileOptions,
    ) -> MaterialCompileResult {
        let key = material_artifact_key(graph, options);
        if let Some(entry) = self.entries.get_mut(&key) {
            self.stats.hits += 1;
            self.clock += 1;
            entry.last_used = self.clock;
            let plan = entry.plan.clone();
            return MaterialCompileResult {
                success: true,
                graph_hash: plan.graph_hash,
                source_hash: plan.source_hash,
                artifact_key: plan.artifact_key,
                permutation: plan.permutation,
                plan,
                diagnostics: Vec::new(),
            };
        }
        self.stats.misses += 1;
        let result = compile_material(graph, options);
        if !result.success {
            return result;
        }
        self.stats.compiles += 1;
        if self.capacity != 0 {
            self.clock += 1;
            self.entries.insert(
                result.artifact_key,
                Entry {
                    plan: result.plan.clone(),
                    last_used: self.clock,
                },
            );
            self.evict_if_needed();
        }
        result
    }
}
