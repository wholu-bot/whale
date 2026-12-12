//! Handle-slot store ported from `engine/ecs/{include,src}/ConcurrentStore.*`.
//!
//! The C++ version publishes pages of atomics behind a mutex and a raw page
//! table. Here the same state is a `RwLock<Vec<Vec<AtomicU32>>>`: page pointers
//! cannot dangle, a reader cannot see a half-constructed page, and `reserve`
//! still publishes a generation in one atomic store. No `unsafe`.

use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
use std::sync::{Mutex, RwLock};

use crate::types::{kEntitiesPerPage, kInvalidIndex, kInvalidSlot, kMaxPages};

/// Process-wide "lowest free index first" gate, shared by the ECS and Relay
/// hosts in C++ (`whale::slot_reuse`). Kept as a plain public switch so a
/// caller can compare the two policies exactly as the C++ tests do.
pub static LOWEST_FREE_FIRST: AtomicBool = AtomicBool::new(false);

pub static REUSED_SLOTS: AtomicU64 = AtomicU64::new(0);
pub static REUSE_MISMATCHES: AtomicU64 = AtomicU64::new(0);
pub static FREE_COUNT: AtomicU32 = AtomicU32::new(0);
pub static FREE_LOWEST: AtomicU32 = AtomicU32::new(kInvalidSlot);
pub static FREE_HIGHEST: AtomicU32 = AtomicU32::new(kInvalidSlot);
pub static FREE_BACK: AtomicU32 = AtomicU32::new(kInvalidSlot);

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ReuseStats {
    pub reused_slots: u64,
    pub mismatches: u64,
    pub free_count: u32,
    pub free_lowest: u32,
    pub free_highest: u32,
    pub free_back: u32,
}

#[must_use]
pub fn reuse_stats() -> ReuseStats {
    ReuseStats {
        reused_slots: REUSED_SLOTS.load(Ordering::Relaxed),
        mismatches: REUSE_MISMATCHES.load(Ordering::Relaxed),
        free_count: FREE_COUNT.load(Ordering::Relaxed),
        free_lowest: FREE_LOWEST.load(Ordering::Relaxed),
        free_highest: FREE_HIGHEST.load(Ordering::Relaxed),
        free_back: FREE_BACK.load(Ordering::Relaxed),
    }
}

pub fn reset_reuse_stats() {
    REUSED_SLOTS.store(0, Ordering::Relaxed);
    REUSE_MISMATCHES.store(0, Ordering::Relaxed);
    FREE_COUNT.store(0, Ordering::Relaxed);
    FREE_LOWEST.store(kInvalidSlot, Ordering::Relaxed);
    FREE_HIGHEST.store(kInvalidSlot, Ordering::Relaxed);
    FREE_BACK.store(kInvalidSlot, Ordering::Relaxed);
}

fn note_shape(indices: impl Iterator<Item = u32>) {
    let mut count = 0u32;
    let mut lowest = kInvalidSlot;
    let mut highest = kInvalidSlot;
    let mut back = kInvalidSlot;
    for index in indices {
        lowest = lowest.min(index);
        highest = highest.max(index);
        back = index;
        count += 1;
    }
    FREE_COUNT.store(count, Ordering::Relaxed);
    FREE_LOWEST.store(lowest, Ordering::Relaxed);
    FREE_HIGHEST.store(highest, Ordering::Relaxed);
    FREE_BACK.store(back, Ordering::Relaxed);
}

#[derive(Clone, Copy)]
struct FreeEntry {
    index: u32,
    next_generation: u32,
}

/// Any-thread reserve/release of generation-carrying entity slots.
pub struct ConcurrentStore {
    free: Mutex<Vec<FreeEntry>>,
    generations: RwLock<Vec<Vec<AtomicU32>>>,
    next_fresh: Mutex<u32>,
    live: AtomicU32,
    released: AtomicU32,
}

impl Default for ConcurrentStore {
    fn default() -> Self {
        Self::new()
    }
}

impl ConcurrentStore {
    #[must_use]
    pub fn new() -> Self {
        Self {
            free: Mutex::new(Vec::new()),
            generations: RwLock::new(Vec::new()),
            next_fresh: Mutex::new(0),
            live: AtomicU32::new(0),
            released: AtomicU32::new(0),
        }
    }

    fn ensure_page(&self, page: u32) -> bool {
        if page >= kMaxPages {
            return false;
        }
        let mut pages = self.generations.write().expect("generation lock poisoned");
        while pages.len() <= page as usize {
            pages.push((0..kEntitiesPerPage).map(|_| AtomicU32::new(0)).collect());
        }
        true
    }

    /// Takes a free slot and publishes its generation in one atomic store.
    /// Returns `kInvalidIndex` when the fixed page table is full.
    pub fn reserve(&self) -> u32 {
        let gated = LOWEST_FREE_FIRST.load(Ordering::Relaxed);
        let mut free = self.free.lock().expect("free-list lock poisoned");
        let entry = if gated {
            let lowest = free
                .iter()
                .enumerate()
                .min_by_key(|(_, entry)| entry.index)
                .map(|(pos, _)| pos);
            lowest.map(|pos| free.swap_remove(pos))
        } else {
            free.pop()
        };
        let (index, generation) = if let Some(entry) = entry {
            if gated {
                REUSED_SLOTS.fetch_add(1, Ordering::Relaxed);
                if entry.next_generation == 0 {
                    REUSE_MISMATCHES.fetch_add(1, Ordering::Relaxed);
                }
                note_shape(free.iter().map(|entry| entry.index));
            }
            (entry.index, entry.next_generation)
        } else {
            let mut next = self.next_fresh.lock().expect("fresh-index lock poisoned");
            let index = *next;
            if index == kInvalidIndex || !self.ensure_page(index / kEntitiesPerPage) {
                return kInvalidIndex;
            }
            *next = index + 1;
            (index, 1)
        };
        if generation == 0 || index == kInvalidIndex {
            return kInvalidIndex;
        }
        self.set_generation(index, generation);
        self.live.fetch_add(1, Ordering::AcqRel);
        index
    }

    /// Returns a slot to the free list and advances its generation, so a stale
    /// handle can never resolve again. A double release is a no-op.
    pub fn release(&self, index: u32) {
        if index == kInvalidIndex {
            return;
        }
        let current = self.generation_of(index);
        if current == 0 {
            return;
        }
        let mut free = self.free.lock().expect("free-list lock poisoned");
        // Re-check under the lock: another thread may have released it between
        // the read above and here.
        if self.generation_of(index) == 0 {
            return;
        }
        self.set_generation(index, 0);
        let next_generation = if current == u32::MAX { 1 } else { current + 1 };
        free.push(FreeEntry {
            index,
            next_generation,
        });
        if LOWEST_FREE_FIRST.load(Ordering::Relaxed) {
            note_shape(free.iter().map(|entry| entry.index));
        }
        self.live.fetch_sub(1, Ordering::AcqRel);
        self.released.fetch_add(1, Ordering::AcqRel);
    }

    fn set_generation(&self, index: u32, generation: u32) {
        let pages = self.generations.read().expect("generation lock poisoned");
        let page = index / kEntitiesPerPage;
        if let Some(column) = pages.get(page as usize) {
            column[(index % kEntitiesPerPage) as usize].store(generation, Ordering::Release);
        }
    }

    #[must_use]
    pub fn generation_of(&self, index: u32) -> u32 {
        if index == kInvalidIndex {
            return 0;
        }
        let pages = self.generations.read().expect("generation lock poisoned");
        let page = index / kEntitiesPerPage;
        match pages.get(page as usize) {
            Some(column) => column[(index % kEntitiesPerPage) as usize].load(Ordering::Acquire),
            None => 0,
        }
    }

    #[must_use]
    pub fn is_valid_index(&self, index: u32) -> bool {
        self.generation_of(index) != 0
    }

    #[must_use]
    pub fn page_count(&self) -> u32 {
        self.generations
            .read()
            .expect("generation lock poisoned")
            .len() as u32
    }

    #[must_use]
    pub fn capacity(&self) -> u32 {
        self.page_count() * kEntitiesPerPage
    }

    #[must_use]
    pub fn live_count(&self) -> u32 {
        self.live.load(Ordering::Acquire)
    }

    #[must_use]
    pub fn released_count(&self) -> u32 {
        self.released.load(Ordering::Acquire)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stale_handles_cannot_resolve_after_release() {
        let store = ConcurrentStore::new();
        let index = store.reserve();
        assert_eq!(store.generation_of(index), 1);
        store.release(index);
        assert_eq!(store.generation_of(index), 0);
        assert!(!store.is_valid_index(index));
        let reused = store.reserve();
        assert_eq!(reused, index);
        assert_eq!(store.generation_of(index), 2);
        assert_eq!(store.live_count(), 1);
        assert_eq!(store.released_count(), 1);
    }

    #[test]
    fn double_release_is_a_no_op() {
        let store = ConcurrentStore::new();
        let index = store.reserve();
        store.release(index);
        store.release(index);
        assert_eq!(store.released_count(), 1);
    }

    #[test]
    fn concurrent_reserve_hands_each_index_once() {
        let store = std::sync::Arc::new(ConcurrentStore::new());
        std::thread::scope(|scope| {
            let mut handles = Vec::new();
            for _ in 0..4 {
                let store = std::sync::Arc::clone(&store);
                handles.push(
                    scope.spawn(move || (0..250).map(|_| store.reserve()).collect::<Vec<_>>()),
                );
            }
            let mut all: Vec<u32> = handles
                .into_iter()
                .flat_map(|handle| handle.join().expect("worker panicked"))
                .collect();
            assert_eq!(all.len(), 1000);
            all.sort_unstable();
            all.dedup();
            assert_eq!(all.len(), 1000);
        });
        assert_eq!(store.live_count(), 1000);
    }
}
