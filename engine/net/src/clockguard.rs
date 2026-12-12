//! NetSoak clock guard, ported from the header-only part of `NetTime.h`:
//! wrap-extended 32-bit ms clock, same-packet (rtt, server_time) pairing
//! only, silence/epoch re-bases, process-wide enable flag + epoch + stats
//! (atomics behind a OnceLock, mirroring the C++ function-local statics).

use std::sync::OnceLock;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct NetSoakClockStats {
    pub stale_refusals: u64,
    pub epoch_mismatches: u64,
    pub rebases: u64,
    pub wrap_events: u64,
    pub wrap_refusals: u64,
    pub invalid_refusals: u64,
    pub accepted_samples: u64,
    pub guard_updates: u64,
}

struct Globals {
    enabled: AtomicBool,
    epoch: AtomicU64,
    stale: AtomicU64,
    epoch_mismatch: AtomicU64,
    rebases: AtomicU64,
    wrap_events: AtomicU64,
    wrap_refusals: AtomicU64,
    invalid_refusals: AtomicU64,
    accepted: AtomicU64,
    guard_updates: AtomicU64,
}
fn globals() -> &'static Globals {
    static G: OnceLock<Globals> = OnceLock::new();
    G.get_or_init(|| Globals {
        enabled: AtomicBool::new(false),
        epoch: AtomicU64::new(0),
        stale: AtomicU64::new(0),
        epoch_mismatch: AtomicU64::new(0),
        rebases: AtomicU64::new(0),
        wrap_events: AtomicU64::new(0),
        wrap_refusals: AtomicU64::new(0),
        invalid_refusals: AtomicU64::new(0),
        accepted: AtomicU64::new(0),
        guard_updates: AtomicU64::new(0),
    })
}

pub fn net_soak_clock_guard_enabled() -> bool {
    globals().enabled.load(Ordering::Relaxed)
}
pub fn net_soak_clock_guard_epoch() -> u64 {
    globals().epoch.load(Ordering::Relaxed)
}
pub fn set_net_soak_clock_guard_enabled(value: bool) {
    let g = globals();
    let was = g.enabled.load(Ordering::Relaxed);
    if value && !was {
        g.epoch.fetch_add(1, Ordering::Relaxed);
    }
    g.enabled.store(value, Ordering::Relaxed);
}
pub fn net_soak_clock_stats() -> NetSoakClockStats {
    let g = globals();
    NetSoakClockStats {
        stale_refusals: g.stale.load(Ordering::Relaxed),
        epoch_mismatches: g.epoch_mismatch.load(Ordering::Relaxed),
        rebases: g.rebases.load(Ordering::Relaxed),
        wrap_events: g.wrap_events.load(Ordering::Relaxed),
        wrap_refusals: g.wrap_refusals.load(Ordering::Relaxed),
        invalid_refusals: g.invalid_refusals.load(Ordering::Relaxed),
        accepted_samples: g.accepted.load(Ordering::Relaxed),
        guard_updates: g.guard_updates.load(Ordering::Relaxed),
    }
}
pub fn reset_net_soak_clock_stats() {
    let g = globals();
    for a in [
        &g.stale,
        &g.epoch_mismatch,
        &g.rebases,
        &g.wrap_events,
        &g.wrap_refusals,
        &g.invalid_refusals,
        &g.accepted,
        &g.guard_updates,
    ] {
        a.store(0, Ordering::Relaxed);
    }
}

#[derive(Clone, Copy, Debug)]
struct Sample {
    elapsed_ms: u64,
    epoch: u64,
    rtt_ms: f64,
    offset_ms: f64,
}

#[derive(Clone, Debug)]
pub struct NetSoakClockGuard {
    window: Vec<Sample>,
    last_raw_ms: u64,
    extended_ms: u64,
    epoch: u64,
    last_echo_ms: u64,
    rebase_server_ms: f64,
    offset_ms: f64,
    best_rtt_ms: f64,
    have_base: bool,
    have_offset: bool,
}
impl Default for NetSoakClockGuard {
    fn default() -> Self {
        Self::new()
    }
}
impl NetSoakClockGuard {
    pub const K_WINDOW_MS: u64 = 5_000;
    pub const K_SILENCE_REBASE_MS: u64 = 5_000;
    pub const K_MAX_RTT_MS: f64 = 1_000.0;
    pub const K_EPOCH_JUMP_MS: f64 = 750.0;
    pub const K_U32_WRAP: u64 = 1 << 32;

    pub fn new() -> Self {
        Self {
            window: Vec::new(),
            last_raw_ms: 0,
            extended_ms: 0,
            epoch: 0,
            last_echo_ms: 0,
            rebase_server_ms: 0.0,
            offset_ms: 0.0,
            best_rtt_ms: 0.0,
            have_base: false,
            have_offset: false,
        }
    }
    pub fn reset(&mut self) {
        self.window.clear();
        self.last_raw_ms = 0;
        self.extended_ms = 0;
        self.epoch = 0;
        self.last_echo_ms = 0;
        self.rebase_server_ms = 0.0;
        self.offset_ms = 0.0;
        self.best_rtt_ms = 0.0;
        self.have_base = false;
        self.have_offset = false;
    }
    pub fn rebase(&mut self, now_ms: u64, server_time_ms: f64, epoch: u64) {
        self.window.clear();
        let raw = now_ms as u32 as u64;
        self.last_raw_ms = raw;
        self.extended_ms = now_ms;
        self.epoch = epoch;
        self.last_echo_ms = now_ms;
        self.rebase_server_ms = server_time_ms;
        self.have_base = true;
        globals().rebases.fetch_add(1, Ordering::Relaxed);
    }
    pub fn advance(&mut self, now_ms: u64) -> bool {
        let raw = now_ms as u32 as u64;
        let mut wrapped = false;
        if !self.have_base {
            self.last_raw_ms = raw;
            self.extended_ms = now_ms;
            self.last_echo_ms = now_ms;
            self.have_base = true;
        } else {
            if raw < self.last_raw_ms {
                globals().wrap_events.fetch_add(1, Ordering::Relaxed);
                wrapped = true;
                self.extended_ms += (Self::K_U32_WRAP - self.last_raw_ms) + raw;
            } else {
                self.extended_ms += raw - self.last_raw_ms;
            }
            self.last_raw_ms = raw;
        }
        self.prune();
        wrapped
    }
    fn prune(&mut self) {
        while let Some(front) = self.window.first() {
            if self.extended_ms > front.elapsed_ms
                && self.extended_ms - front.elapsed_ms > Self::K_WINDOW_MS
            {
                self.window.remove(0);
                globals().stale.fetch_add(1, Ordering::Relaxed);
            } else {
                break;
            }
        }
    }
    pub fn update(
        &mut self,
        now_ms: u64,
        server_time_ms: f64,
        echo_time_ms: f64,
        epoch: u64,
    ) -> bool {
        let g = globals();
        g.guard_updates.fetch_add(1, Ordering::Relaxed);
        let wrapped = self.advance(now_ms);
        if !self.have_base || epoch != self.epoch {
            self.rebase(now_ms, server_time_ms, epoch);
        }
        if echo_time_ms.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater)
            || echo_time_ms > now_ms as f64
        {
            g.invalid_refusals.fetch_add(1, Ordering::Relaxed);
            if wrapped {
                g.wrap_refusals.fetch_add(1, Ordering::Relaxed);
            }
            return false;
        }
        let rtt = now_ms as f64 - echo_time_ms;
        if !(0.0..=Self::K_MAX_RTT_MS).contains(&rtt) {
            g.invalid_refusals.fetch_add(1, Ordering::Relaxed);
            if wrapped {
                g.wrap_refusals.fetch_add(1, Ordering::Relaxed);
            }
            return false;
        }
        let silence = self.have_offset
            && self.extended_ms > self.last_echo_ms
            && self.extended_ms - self.last_echo_ms > Self::K_SILENCE_REBASE_MS;
        let epoch_jump = self.have_offset
            && (server_time_ms - (self.extended_ms as f64 + self.offset_ms)).abs()
                > Self::K_EPOCH_JUMP_MS;
        if silence || epoch_jump {
            if epoch_jump {
                g.epoch_mismatch.fetch_add(1, Ordering::Relaxed);
                g.stale.fetch_add(1, Ordering::Relaxed);
            }
            self.rebase(now_ms, server_time_ms, epoch);
        }
        let sample = Sample {
            elapsed_ms: self.extended_ms,
            epoch: self.epoch,
            rtt_ms: rtt,
            offset_ms: server_time_ms - (self.extended_ms as f64 - rtt * 0.5),
        };
        self.window.push(sample);
        let mut best: Option<Sample> = None;
        for candidate in &self.window {
            if candidate.epoch != self.epoch {
                continue;
            }
            if best.is_none() || candidate.rtt_ms <= best.unwrap().rtt_ms {
                best = Some(*candidate);
            }
        }
        let Some(best) = best else {
            g.stale.fetch_add(1, Ordering::Relaxed);
            if wrapped {
                g.wrap_refusals.fetch_add(1, Ordering::Relaxed);
            }
            return false;
        };
        self.offset_ms = best.offset_ms;
        self.best_rtt_ms = best.rtt_ms;
        self.have_offset = true;
        self.last_echo_ms = self.extended_ms;
        g.accepted.fetch_add(1, Ordering::Relaxed);
        true
    }
    pub fn offset_ms(&self) -> f64 {
        self.offset_ms
    }
    pub fn estimated_server_ms(&self) -> u64 {
        // C++ returns f64 extended+offset; callers scale to seconds.
        // Keep the fractional offset in a companion accessor below.
        (self.extended_ms as f64 + self.offset_ms) as u64
    }
    pub fn estimated_server_ms_f64(&self) -> f64 {
        self.extended_ms as f64 + self.offset_ms
    }
    pub fn best_rtt_ms(&self) -> f64 {
        self.best_rtt_ms
    }
    pub fn server_ref_ms(&self) -> f64 {
        self.rebase_server_ms
    }
    pub fn extended_ms(&self) -> u64 {
        self.extended_ms
    }
    pub fn epoch(&self) -> u64 {
        self.epoch
    }
    pub fn window_size(&self) -> usize {
        self.window.len()
    }
}
