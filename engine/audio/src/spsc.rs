//! Single-producer/single-consumer bounded ring. Ported from `SpscRing.h`.
//!
//! This is the one place in the audio port that needs `unsafe`: slots are
//! `UnsafeCell`s written by the producer and read by the consumer under
//! acquire/release index ordering, exactly like the C++ header, so the audio
//! callback never locks or allocates. Everything else in the crate is safe.

use std::cell::UnsafeCell;
use std::sync::atomic::{AtomicUsize, Ordering, fence};

pub struct SpscRing<T: Copy, const CAPACITY: usize> {
    head: AtomicUsize,
    tail: AtomicUsize,
    slots: [UnsafeCell<T>; CAPACITY],
}

// SAFETY: producer and consumer each touch disjoint slots between the two
// fences below; the payload bound keeps the handoff to plain copies.
#[allow(unsafe_code)]
unsafe impl<T: Copy + Send, const CAPACITY: usize> Sync for SpscRing<T, CAPACITY> {}
#[allow(unsafe_code)]
unsafe impl<T: Copy + Send, const CAPACITY: usize> Send for SpscRing<T, CAPACITY> {}

impl<T: Copy + Default, const CAPACITY: usize> SpscRing<T, CAPACITY> {
    pub fn new() -> Self {
        assert!(
            CAPACITY > 0 && (CAPACITY & (CAPACITY - 1)) == 0,
            "SpscRing capacity must be a power of two"
        );
        Self {
            head: AtomicUsize::new(0),
            tail: AtomicUsize::new(0),
            slots: std::array::from_fn(|_| UnsafeCell::new(T::default())),
        }
    }
}

#[allow(unsafe_code)]
impl<T: Copy, const CAPACITY: usize> SpscRing<T, CAPACITY> {
    #[must_use]
    pub const fn capacity(&self) -> usize {
        CAPACITY
    }

    #[must_use]
    pub fn size(&self) -> usize {
        self.head
            .load(Ordering::Acquire)
            .wrapping_sub(self.tail.load(Ordering::Acquire))
    }

    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.size() == 0
    }

    #[must_use]
    pub fn is_full(&self) -> bool {
        self.size() == CAPACITY
    }

    /// Producer only.
    pub fn push(&self, value: T) -> bool {
        let head = self.head.load(Ordering::Relaxed);
        let tail = self.tail.load(Ordering::Acquire);
        if head.wrapping_sub(tail) >= CAPACITY {
            return false;
        }
        let slot = &self.slots[head & (CAPACITY - 1)];
        // SAFETY: the slot is free — the consumer cannot be past `tail`,
        // which is CAPACITY entries behind `head`.
        unsafe {
            *slot.get() = value;
        }
        self.head.store(head + 1, Ordering::Release);
        true
    }

    /// Consumer only.
    pub fn pop(&self) -> Option<T> {
        let tail = self.tail.load(Ordering::Relaxed);
        let head = self.head.load(Ordering::Acquire);
        if tail == head {
            return None;
        }
        let slot = &self.slots[tail & (CAPACITY - 1)];
        // SAFETY: the slot was fully written before the release store to
        // `head` that the acquire load above observed.
        let value = unsafe { *slot.get() };
        fence(Ordering::Acquire);
        self.tail.store(tail + 1, Ordering::Release);
        Some(value)
    }

    pub fn clear_consumer(&self) {
        let head = self.head.load(Ordering::Acquire);
        self.tail.store(head, Ordering::Release);
    }
}

impl<T: Copy + Default, const CAPACITY: usize> Default for SpscRing<T, CAPACITY> {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ring_wraps_and_reports_full() {
        let ring: SpscRing<u32, 4> = SpscRing::new();
        assert!(ring.push(1));
        assert!(ring.push(2));
        assert_eq!(ring.pop(), Some(1));
        assert!(ring.push(3));
        assert!(ring.push(4));
        assert!(ring.push(5));
        assert!(ring.is_full());
        assert!(!ring.push(6));
        assert_eq!(ring.pop(), Some(2));
        ring.clear_consumer();
        assert!(ring.is_empty());
    }
}
