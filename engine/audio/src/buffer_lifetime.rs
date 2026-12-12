//! Audio buffer lifetime guard, ported from `AudioBufferLifetime.h`.
//! When enabled, recycled rows are filled with a quiet-NaN poison
//! (`0x7FC0DEAD`) and held for one extra sweep before release, so a stale
//! pointer reads poison rather than plausible recycled audio. The v3
//! absence gate adds unwritten rows: a freshly acquired row holds no
//! samples until written and view reads route to one bounded shared
//! silence block.

use std::sync::OnceLock;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};

pub const K_AUDIO_SHARED_SILENCE_FRAMES: usize = 4096;
pub const K_POISON_BITS: u32 = 0x7FC0_DEAD;

#[must_use]
pub fn audio_poison_nan() -> f32 {
    f32::from_bits(K_POISON_BITS)
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct AudioAbsenceStats {
    pub unwritten_acquisitions: u64,
    pub silence_reads: u64,
    pub rejected_installs: u64,
    pub retired_rows: u64,
}

static ABSENCE_GUARD: AtomicBool = AtomicBool::new(false);
static UNWRITTEN_ACQUISITIONS: AtomicU64 = AtomicU64::new(0);
static SILENCE_READS: AtomicU64 = AtomicU64::new(0);
static REJECTED_INSTALLS: AtomicU64 = AtomicU64::new(0);
static RETIRED_ROWS: AtomicU64 = AtomicU64::new(0);

pub fn set_audio_buffer_absence_guard(enabled: bool) {
    ABSENCE_GUARD.store(enabled, Ordering::Release);
}
#[must_use]
pub fn audio_buffer_absence_guard_enabled() -> bool {
    ABSENCE_GUARD.load(Ordering::Acquire)
}
#[must_use]
pub fn audio_absence_stats() -> AudioAbsenceStats {
    AudioAbsenceStats {
        unwritten_acquisitions: UNWRITTEN_ACQUISITIONS.load(Ordering::Relaxed),
        silence_reads: SILENCE_READS.load(Ordering::Relaxed),
        rejected_installs: REJECTED_INSTALLS.load(Ordering::Relaxed),
        retired_rows: RETIRED_ROWS.load(Ordering::Relaxed),
    }
}
pub fn reset_audio_absence_stats() {
    UNWRITTEN_ACQUISITIONS.store(0, Ordering::Relaxed);
    SILENCE_READS.store(0, Ordering::Relaxed);
    REJECTED_INSTALLS.store(0, Ordering::Relaxed);
    RETIRED_ROWS.store(0, Ordering::Relaxed);
}
pub fn note_unwritten_acquisition() {
    UNWRITTEN_ACQUISITIONS.fetch_add(1, Ordering::Relaxed);
}
pub fn note_silence_read() {
    SILENCE_READS.fetch_add(1, Ordering::Relaxed);
}
pub fn note_rejected_install() {
    REJECTED_INSTALLS.fetch_add(1, Ordering::Relaxed);
}
pub fn note_retired_row() {
    RETIRED_ROWS.fetch_add(1, Ordering::Relaxed);
}

/// The one bounded shared-silence block for the whole process.
#[must_use]
pub fn audio_shared_silence() -> &'static [f32] {
    static BLOCK: OnceLock<Vec<f32>> = OnceLock::new();
    BLOCK.get_or_init(|| vec![0.0; K_AUDIO_SHARED_SILENCE_FRAMES])
}
#[must_use]
pub const fn bounded_silence_frames(requested: usize) -> usize {
    if requested < K_AUDIO_SHARED_SILENCE_FRAMES {
        requested
    } else {
        K_AUDIO_SHARED_SILENCE_FRAMES
    }
}

#[derive(Debug, Default)]
pub struct AudioBufferLifetimeGuard {
    enabled: bool,
    free: Vec<Vec<f32>>,
    poisoned_current: Vec<Vec<f32>>,
    poisoned_previous: Vec<Vec<f32>>,
}

impl AudioBufferLifetimeGuard {
    #[must_use]
    pub fn new(enabled: bool) -> Self {
        Self {
            enabled,
            ..Default::default()
        }
    }
    #[must_use]
    pub fn enabled(&self) -> bool {
        self.enabled
    }
    pub fn set_enabled(&mut self, enabled: bool) {
        self.enabled = enabled;
    }

    /// Recycles one block. Enabled: poison with NaN and keep for one more
    /// sweep. Disabled: plain free list, immediately reusable.
    pub fn recycle(&mut self, mut samples: Vec<f32>) {
        if !self.enabled {
            self.free.push(samples);
            return;
        }
        let poison = audio_poison_nan();
        samples.fill(poison);
        self.poisoned_current.push(samples);
    }

    /// Block boundary: rows poisoned in the previous sweep are released.
    pub fn sweep(&mut self) {
        if !self.enabled {
            return;
        }
        self.poisoned_previous.clear();
        std::mem::swap(&mut self.poisoned_previous, &mut self.poisoned_current);
    }

    /// Takes a plain free row (zero-filled), or a fresh zeroed row.
    /// Poisoned rows are never reused.
    #[must_use]
    pub fn acquire(&mut self, size: usize) -> Vec<f32> {
        if let Some(mut row) = self.free.pop() {
            row.clear();
            row.resize(size, 0.0);
            return row;
        }
        vec![0.0; size]
    }

    /// v3 accessor: identical to `acquire` while the absence gate is off,
    /// but a fresh row under the gate holds no samples and is flagged
    /// unwritten. Returns `(row, unwritten)`.
    #[must_use]
    pub fn acquire_unwritten(&mut self, size: usize) -> (Vec<f32>, bool) {
        if let Some(mut row) = self.free.pop() {
            row.clear();
            row.resize(size, 0.0);
            return (row, false);
        }
        if !audio_buffer_absence_guard_enabled() {
            return (vec![0.0; size], false);
        }
        note_unwritten_acquisition();
        (Vec::new(), true)
    }

    /// Live-sample accessor for the stale-pointer audit.
    #[must_use]
    pub fn live_samples(row: &[f32], unwritten: bool) -> Option<&[f32]> {
        if unwritten { None } else { Some(row) }
    }

    /// View read. An unwritten row routes to the shared silence block
    /// (bounded, counted); a written row returns its live samples.
    #[must_use]
    pub fn view_samples(row: &[f32], unwritten: bool, requested: usize) -> &[f32] {
        if !unwritten {
            return row;
        }
        note_silence_read();
        &audio_shared_silence()[..bounded_silence_frames(requested)]
    }

    /// Explicit legacy materialization: bounded zeros in caller storage.
    /// Does not convert the unwritten state.
    #[must_use]
    pub fn materialize_silence(requested: usize) -> Vec<f32> {
        vec![0.0; bounded_silence_frames(requested)]
    }

    #[must_use]
    pub fn free_count(&self) -> usize {
        self.free.len()
    }
    #[must_use]
    pub fn poisoned_count(&self) -> usize {
        self.poisoned_current.len() + self.poisoned_previous.len()
    }
    /// Live sample bytes still owned by the guard (free + both generations).
    #[must_use]
    pub fn held_bytes(&self) -> usize {
        let rows = |v: &[Vec<f32>]| v.iter().map(|r| r.len() * 4).sum::<usize>();
        rows(&self.free) + rows(&self.poisoned_current) + rows(&self.poisoned_previous)
    }
    /// Drops every retained row, including poisoned generations.
    pub fn release_all(&mut self) {
        self.free.clear();
        self.free.shrink_to_fit();
        self.poisoned_current.clear();
        self.poisoned_current.shrink_to_fit();
        self.poisoned_previous.clear();
        self.poisoned_previous.shrink_to_fit();
    }
}
