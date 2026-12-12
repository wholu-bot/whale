//! Slot-page pool, ported from `AudioSlotPages.h`. A page is one
//! contiguous allocation carved into equal slots; when a page is
//! exhausted a new one is added and becomes the carving target.
//! Stranded tail slots are never handed out.
//!
//! Rust adaptation: C++ hands out raw slot pointers. This port hands
//! out `(page, byte_offset)` [`SlotRef`]s and borrows the slot bytes
//! through [`AudioSlotPages::slot_mut`] / `slot`.

/// A carved slot identified by page index and byte offset within it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct SlotRef {
    pub page: usize,
    pub offset: usize,
}

pub const K_MAX_SLOTS_PER_PAGE: usize = 1 << 16;

fn round_up(value: usize, alignment: usize) -> usize {
    if alignment == 0 {
        return value;
    }
    value.div_ceil(alignment) * alignment
}

#[derive(Debug)]
pub struct AudioSlotPages {
    slot_bytes: usize,
    slots_per_page: usize,
    alignment: u32,
    next_slot_in_page: usize,
    allocations: u64,
    peak_resident_bytes: usize,
    pages: Vec<Vec<u8>>,
}

impl AudioSlotPages {
    #[must_use]
    pub fn new(slot_bytes: usize, page_bytes: usize, alignment: u32) -> Self {
        let aligned = round_up(slot_bytes.max(1), alignment as usize);
        let slots_per_page = (page_bytes / aligned).clamp(1, K_MAX_SLOTS_PER_PAGE);
        Self {
            slot_bytes: aligned,
            slots_per_page,
            alignment,
            next_slot_in_page: slots_per_page, // starts "full" until a page is added
            allocations: 0,
            peak_resident_bytes: 0,
            pages: Vec::new(),
        }
    }

    #[must_use]
    pub fn alignment(&self) -> u32 {
        self.alignment
    }
    #[must_use]
    pub fn slot_bytes(&self) -> usize {
        self.slot_bytes
    }
    #[must_use]
    pub fn slots_per_page(&self) -> usize {
        self.slots_per_page
    }
    #[must_use]
    pub fn page_count(&self) -> usize {
        self.pages.len()
    }
    #[must_use]
    pub fn resident_bytes(&self) -> usize {
        self.pages.iter().map(|p| p.len()).sum()
    }
    #[must_use]
    pub fn allocation_count(&self) -> u64 {
        self.allocations
    }
    #[must_use]
    pub fn peak_resident_bytes(&self) -> usize {
        self.peak_resident_bytes
    }

    /// Adds a page; it becomes the new carving target. Rejects adding
    /// while the current page still has free slots (would strand them).
    pub fn add_page(&mut self, page: Vec<u8>) -> bool {
        if page.len() < self.slot_bytes * self.slots_per_page {
            return false;
        }
        if !self.pages.is_empty() && self.next_slot_in_page < self.slots_per_page {
            return false;
        }
        self.pages.push(page);
        self.next_slot_in_page = 0;
        self.allocations += 1;
        let resident = self.resident_bytes();
        self.peak_resident_bytes = self.peak_resident_bytes.max(resident);
        true
    }

    pub fn add_empty_page(&mut self) -> bool {
        let page = vec![0u8; self.slot_bytes * self.slots_per_page];
        self.add_page(page)
    }

    /// Carves up to `count` slots from the current page. Returns the
    /// number actually carved (fewer only when the page is exhausted).
    pub fn carve(&mut self, count: u32, out: &mut Vec<SlotRef>) -> u32 {
        out.clear();
        if self.pages.is_empty() || self.next_slot_in_page >= self.slots_per_page {
            return 0;
        }
        let page = self.pages.len() - 1;
        let available = self.slots_per_page - self.next_slot_in_page;
        let taken = (count as usize).min(available);
        for i in 0..taken {
            out.push(SlotRef {
                page,
                offset: (self.next_slot_in_page + i) * self.slot_bytes,
            });
        }
        self.next_slot_in_page += taken;
        taken as u32
    }

    /// Borrows one carved slot's bytes.
    #[must_use]
    pub fn slot(&self, slot_ref: SlotRef) -> Option<&[u8]> {
        let page = self.pages.get(slot_ref.page)?;
        page.get(slot_ref.offset..slot_ref.offset + self.slot_bytes)
    }
    pub fn slot_mut(&mut self, slot_ref: SlotRef) -> Option<&mut [u8]> {
        let page = self.pages.get_mut(slot_ref.page)?;
        page.get_mut(slot_ref.offset..slot_ref.offset + self.slot_bytes)
    }

    /// Frees residency. Cumulative allocation counters are kept so a
    /// caller can audit churn, exactly as in the C++.
    pub fn clear(&mut self) {
        self.pages.clear();
        self.next_slot_in_page = self.slots_per_page;
    }
}

impl Default for AudioSlotPages {
    fn default() -> Self {
        Self::new(64, 4096, 64)
    }
}
