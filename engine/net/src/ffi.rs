//! C ABI bridge for the NetSoak clock guard.
//!
//! The C++ `NetSoakClockGuard` class and the header-inline process-wide
//! accessors in NetTime.h stay the default path. This module exposes the
//! Rust guard object behind an opaque handle plus snapshot-by-value
//! access to the process-wide switch/epoch/stats for callers that link
//! the opt-in staticlib (`WHALE_NET_RUST_BRIDGE`). The reference-returning
//! C++ accessors (`net_soak_clock_stats()` etc.) are deliberately not
//! delegated: they hand out mutable references to function-local statics,
//! which cannot cross to Rust-owned atomics without changing their
//! semantics. Every entry point is wrapped in `catch_unwind`.

#![allow(unsafe_code)]

use crate::clockguard::{
    NetSoakClockGuard, net_soak_clock_guard_enabled, net_soak_clock_guard_epoch,
    net_soak_clock_stats, reset_net_soak_clock_stats, set_net_soak_clock_guard_enabled,
};
use std::ffi::c_void;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::ptr;

type Handle = *mut c_void;

fn guard_ref(handle: *const c_void) -> Option<&'static NetSoakClockGuard> {
    if handle.is_null() {
        return None;
    }
    // SAFETY: handles are only created by whale_net_clock_guard_create and
    // freed by whale_net_clock_guard_free.
    Some(unsafe { &*(handle as *const NetSoakClockGuard) })
}

fn guard_mut_ref(handle: *mut c_void) -> Option<&'static mut NetSoakClockGuard> {
    if handle.is_null() {
        return None;
    }
    // SAFETY: same handle contract as guard_ref.
    Some(unsafe { &mut *(handle as *mut NetSoakClockGuard) })
}

// ---- process-wide switch / stats snapshot ------------------------------------

#[unsafe(no_mangle)]
pub extern "C" fn whale_net_clock_guard_enabled() -> bool {
    catch_unwind(AssertUnwindSafe(net_soak_clock_guard_enabled)).unwrap_or(false)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_net_clock_guard_set_enabled(enabled: bool) {
    set_net_soak_clock_guard_enabled(enabled);
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_net_clock_guard_epoch() -> u64 {
    catch_unwind(AssertUnwindSafe(net_soak_clock_guard_epoch)).unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_net_clock_reset_stats() {
    reset_net_soak_clock_stats();
}

/// Snapshot of the process-wide guard counters, in C++ field order.
#[repr(C)]
#[derive(Clone, Copy, Default, PartialEq, Eq, Debug)]
pub struct WhaleNetSoakClockStats {
    pub stale_refusals: u64,
    pub epoch_mismatches: u64,
    pub rebases: u64,
    pub wrap_events: u64,
    pub wrap_refusals: u64,
    pub invalid_refusals: u64,
    pub accepted_samples: u64,
    pub guard_updates: u64,
}

/// Writes the current stats snapshot through `out`. Returns false without
/// touching it when `out` is null.
#[unsafe(no_mangle)]
pub extern "C" fn whale_net_clock_stats(out: *mut WhaleNetSoakClockStats) -> bool {
    fn stats_impl(out: *mut WhaleNetSoakClockStats) -> bool {
        if out.is_null() {
            return false;
        }
        let stats = net_soak_clock_stats();
        // SAFETY: the caller passes a writable stats slot.
        unsafe {
            *out = WhaleNetSoakClockStats {
                stale_refusals: stats.stale_refusals,
                epoch_mismatches: stats.epoch_mismatches,
                rebases: stats.rebases,
                wrap_events: stats.wrap_events,
                wrap_refusals: stats.wrap_refusals,
                invalid_refusals: stats.invalid_refusals,
                accepted_samples: stats.accepted_samples,
                guard_updates: stats.guard_updates,
            };
        }
        true
    }

    catch_unwind(AssertUnwindSafe(|| stats_impl(out))).unwrap_or(false)
}

// ---- guard object --------------------------------------------------------------

#[unsafe(no_mangle)]
pub extern "C" fn whale_net_clock_guard_create() -> Handle {
    catch_unwind(AssertUnwindSafe(|| {
        Box::into_raw(Box::new(NetSoakClockGuard::new())) as Handle
    }))
    .unwrap_or(ptr::null_mut())
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_net_clock_guard_free(handle: *mut c_void) {
    if !handle.is_null() {
        // SAFETY: see guard_ref.
        let drop_guard =
            AssertUnwindSafe(|| drop(unsafe { Box::from_raw(handle as *mut NetSoakClockGuard) }));
        let _ = catch_unwind(drop_guard);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_net_clock_guard_reset(handle: *mut c_void) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if let Some(guard) = guard_mut_ref(handle) {
            guard.reset();
        }
    }));
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_net_clock_guard_rebase(
    handle: *mut c_void,
    now_ms: u64,
    server_time_ms: f64,
    epoch: u64,
) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if let Some(guard) = guard_mut_ref(handle) {
            guard.rebase(now_ms, server_time_ms, epoch);
        }
    }));
}

/// Advances the wrap-extended clock; returns true when a 32-bit wrap was crossed.
#[unsafe(no_mangle)]
pub extern "C" fn whale_net_clock_guard_advance(handle: *mut c_void, now_ms: u64) -> bool {
    catch_unwind(AssertUnwindSafe(|| {
        guard_mut_ref(handle).is_some_and(|guard| guard.advance(now_ms))
    }))
    .unwrap_or(false)
}

/// Feeds one same-packet (echo, server_time) sample; true when accepted.
#[allow(clippy::too_many_arguments)]
#[unsafe(no_mangle)]
pub extern "C" fn whale_net_clock_guard_update(
    handle: *mut c_void,
    now_ms: u64,
    server_time_ms: f64,
    echo_time_ms: f64,
    epoch: u64,
) -> bool {
    catch_unwind(AssertUnwindSafe(|| {
        guard_mut_ref(handle).is_some_and(|guard| {
            guard.update(now_ms, server_time_ms, echo_time_ms, epoch)
        })
    }))
    .unwrap_or(false)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_net_clock_guard_offset_ms(handle: *const c_void) -> f64 {
    catch_unwind(AssertUnwindSafe(|| {
        guard_ref(handle).map_or(0.0, NetSoakClockGuard::offset_ms)
    }))
    .unwrap_or(0.0)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_net_clock_guard_estimated_server_ms(handle: *const c_void) -> u64 {
    catch_unwind(AssertUnwindSafe(|| {
        guard_ref(handle).map_or(0, NetSoakClockGuard::estimated_server_ms)
    }))
    .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_net_clock_guard_estimated_server_ms_f64(handle: *const c_void) -> f64 {
    catch_unwind(AssertUnwindSafe(|| {
        guard_ref(handle).map_or(0.0, NetSoakClockGuard::estimated_server_ms_f64)
    }))
    .unwrap_or(0.0)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_net_clock_guard_best_rtt_ms(handle: *const c_void) -> f64 {
    catch_unwind(AssertUnwindSafe(|| {
        guard_ref(handle).map_or(0.0, NetSoakClockGuard::best_rtt_ms)
    }))
    .unwrap_or(0.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn guard_object_lifecycle_over_the_c_abi() {
        let guard = whale_net_clock_guard_create();
        assert!(!guard.is_null());
        // Same-packet sample: rtt 100ms accepted on first update (epoch
        // mismatch against the fresh guard rebases first).
        assert!(whale_net_clock_guard_update(guard, 1000, 5000.0, 900.0, 7));
        assert_eq!(whale_net_clock_guard_offset_ms(guard), 4050.0);
        assert_eq!(whale_net_clock_guard_best_rtt_ms(guard), 100.0);
        assert_eq!(whale_net_clock_guard_estimated_server_ms(guard), 5050);
        assert_eq!(whale_net_clock_guard_estimated_server_ms_f64(guard), 5050.0);

        // Future echo is refused.
        assert!(!whale_net_clock_guard_update(
            guard, 1100, 5100.0, 1200.0, 7
        ));

        whale_net_clock_guard_reset(guard);
        assert_eq!(whale_net_clock_guard_offset_ms(guard), 0.0);

        whale_net_clock_guard_free(guard);
    }

    #[test]
    fn switch_and_stats_snapshot() {
        whale_net_clock_reset_stats();
        let mut stats = WhaleNetSoakClockStats::default();
        assert!(whale_net_clock_stats(&mut stats));
        assert_eq!(stats.guard_updates, 0);
        assert!(!whale_net_clock_stats(ptr::null_mut()));

        let guard = whale_net_clock_guard_create();
        assert!(whale_net_clock_guard_update(guard, 100, 900.0, 50.0, 1));
        assert!(whale_net_clock_stats(&mut stats));
        assert!(stats.guard_updates >= 1);
        assert!(stats.accepted_samples >= 1);
        whale_net_clock_guard_free(guard);

        whale_net_clock_guard_set_enabled(false);
        assert!(!whale_net_clock_guard_enabled());
        whale_net_clock_reset_stats();
    }

    #[test]
    fn null_handles_are_safe_defaults() {
        let null = ptr::null();
        assert_eq!(whale_net_clock_guard_offset_ms(null), 0.0);
        assert_eq!(whale_net_clock_guard_estimated_server_ms(null), 0);
        assert!(!whale_net_clock_guard_advance(ptr::null_mut(), 1));
        assert!(!whale_net_clock_guard_update(
            ptr::null_mut(),
            0,
            0.0,
            0.0,
            0
        ));
        whale_net_clock_guard_reset(ptr::null_mut());
        whale_net_clock_guard_free(ptr::null_mut());
    }
}
