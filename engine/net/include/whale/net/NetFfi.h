#pragma once

// C ABI for the Rust NetSoak clock guard (engine/net/src/ffi.rs).
//
// The C++ NetSoakClockGuard class and the header-inline process-wide
// accessors in NetTime.h stay the default path; this header is for
// callers that link whale_net built with WHALE_NET_RUST_BRIDGE=ON.
// The reference-returning C++ accessors are deliberately not delegated
// (they hand out mutable references to function-local statics); use the
// snapshot-by-value stats call here instead.

#include <cstdint>

extern "C" {

bool whale_net_clock_guard_enabled();
void whale_net_clock_guard_set_enabled(bool enabled);
std::uint64_t whale_net_clock_guard_epoch();
void whale_net_clock_reset_stats();

struct WhaleNetSoakClockStats {
    std::uint64_t stale_refusals;
    std::uint64_t epoch_mismatches;
    std::uint64_t rebases;
    std::uint64_t wrap_events;
    std::uint64_t wrap_refusals;
    std::uint64_t invalid_refusals;
    std::uint64_t accepted_samples;
    std::uint64_t guard_updates;
};

bool whale_net_clock_stats(WhaleNetSoakClockStats* out);

void* whale_net_clock_guard_create();
void whale_net_clock_guard_free(void* handle);
void whale_net_clock_guard_reset(void* handle);
void whale_net_clock_guard_rebase(void* handle, std::uint64_t now_ms, double server_time_ms,
                                  std::uint64_t epoch);
bool whale_net_clock_guard_advance(void* handle, std::uint64_t now_ms);
bool whale_net_clock_guard_update(void* handle, std::uint64_t now_ms, double server_time_ms,
                                  double echo_time_ms, std::uint64_t epoch);
double whale_net_clock_guard_offset_ms(const void* handle);
std::uint64_t whale_net_clock_guard_estimated_server_ms(const void* handle);
double whale_net_clock_guard_estimated_server_ms_f64(const void* handle);
double whale_net_clock_guard_best_rtt_ms(const void* handle);

} // extern "C"
