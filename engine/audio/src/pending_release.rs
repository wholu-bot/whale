//! Pending-release slot pool, ported from `PendingReleaseSlotPool.h`.
//! A slot freed on the control thread queues its release to the render
//! thread; with the guard on, allocate skips pending slots so a stale
//! release cannot reset a new allocation. Disabled mode behaves like
//! the old pool (immediate reuse).

#[derive(Debug)]
pub struct PendingReleaseSlotPool {
    allocated: Vec<bool>,
    busy: Vec<bool>,
    pending: Vec<bool>,
    guard: bool,
    allocated_count: u32,
    allocation_failures: u64,
    releases_completed: u64,
}

impl PendingReleaseSlotPool {
    #[must_use]
    pub fn new(capacity: u32, guard: bool) -> Self {
        Self {
            allocated: vec![false; capacity as usize],
            busy: vec![false; capacity as usize],
            pending: vec![false; capacity as usize],
            guard,
            allocated_count: 0,
            allocation_failures: 0,
            releases_completed: 0,
        }
    }

    /// Control thread: takes the first free slot. With the guard on, a
    /// slot whose release is still queued is skipped. `-1` on failure.
    pub fn allocate(&mut self) -> i32 {
        for i in 0..self.allocated.len() {
            let free = !self.allocated[i] && !self.busy[i] && (!self.guard || !self.pending[i]);
            if !free {
                continue;
            }
            self.allocated[i] = true;
            if self.guard {
                self.busy[i] = true;
            }
            self.allocated_count += 1;
            return i as i32;
        }
        self.allocation_failures += 1;
        -1
    }

    /// Control thread: marks the slot free but queues its release. The
    /// slot is not reusable until `complete_release` runs (guard on).
    pub fn free_slot(&mut self, slot: i32) {
        if !self.valid(slot) || !self.allocated[slot as usize] {
            return;
        }
        self.allocated[slot as usize] = false;
        self.allocated_count -= 1;
        if self.guard {
            self.pending[slot as usize] = true;
        } else {
            self.busy[slot as usize] = false;
        }
    }

    /// Render thread: completes a queued release. No-op when none is
    /// pending.
    pub fn complete_release(&mut self, slot: i32) {
        if !self.valid(slot) {
            return;
        }
        let index = slot as usize;
        if !self.guard {
            self.busy[index] = false;
            return;
        }
        if !self.pending[index] {
            return;
        }
        self.busy[index] = false;
        self.pending[index] = false;
        self.releases_completed += 1;
    }

    #[must_use]
    pub fn valid(&self, slot: i32) -> bool {
        slot >= 0 && (slot as usize) < self.allocated.len()
    }
    #[must_use]
    pub fn is_allocated(&self, slot: i32) -> bool {
        self.valid(slot) && self.allocated[slot as usize]
    }
    #[must_use]
    pub fn is_release_pending(&self, slot: i32) -> bool {
        self.valid(slot) && self.pending[slot as usize]
    }
    #[must_use]
    pub fn allocated_count(&self) -> u32 {
        self.allocated_count
    }
    #[must_use]
    pub fn allocation_failures(&self) -> u64 {
        self.allocation_failures
    }
    #[must_use]
    pub fn releases_completed(&self) -> u64 {
        self.releases_completed
    }
    #[must_use]
    pub fn capacity(&self) -> u32 {
        self.allocated.len() as u32
    }
    #[must_use]
    pub fn guard_enabled(&self) -> bool {
        self.guard
    }
}
