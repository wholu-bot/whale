// FFI smoke test for the Rust net bridge (WHALE_NET_RUST_BRIDGE): the
// NetSoak clock guard object and the process-wide switch/stats snapshot
// through the C ABI in NetFfi.h.

#include "whale/net/NetFfi.h"

#include <cstdio>

namespace {

int failures = 0;

void check(bool condition, const char* what) {
    if (!condition) {
        std::fprintf(stderr, "ffi_smoke: check failed: %s\n", what);
        ++failures;
    }
}

} // namespace

int main() {
    void* guard = whale_net_clock_guard_create();
    check(guard != nullptr, "guard created");

    // Same-packet sample: rtt 100ms accepted on first update.
    check(whale_net_clock_guard_update(guard, 1000, 5000.0, 900.0, 7), "sample accepted");
    check(whale_net_clock_guard_offset_ms(guard) == 4050.0, "offset is 4050");
    check(whale_net_clock_guard_best_rtt_ms(guard) == 100.0, "best rtt is 100");
    check(whale_net_clock_guard_estimated_server_ms(guard) == 5050, "estimate is 5050");
    check(!whale_net_clock_guard_update(guard, 1100, 5100.0, 1200.0, 7), "future echo refused");

    whale_net_clock_guard_reset(guard);
    check(whale_net_clock_guard_offset_ms(guard) == 0.0, "reset clears the offset");
    whale_net_clock_guard_free(guard);

    whale_net_clock_reset_stats();
    WhaleNetSoakClockStats stats{};
    check(whale_net_clock_stats(&stats), "stats snapshot succeeds");
    check(stats.guard_updates == 0, "stats reset to zero");
    check(!whale_net_clock_stats(nullptr), "null stats sink fails");

    const std::uint64_t epoch_before = whale_net_clock_guard_epoch();
    whale_net_clock_guard_set_enabled(true);
    check(whale_net_clock_guard_enabled(), "guard enabled");
    check(whale_net_clock_guard_epoch() == epoch_before + 1, "enable bumps the epoch");
    whale_net_clock_guard_set_enabled(true);
    check(whale_net_clock_guard_epoch() == epoch_before + 1, "re-enable keeps the epoch");
    whale_net_clock_guard_set_enabled(false);
    check(!whale_net_clock_guard_enabled(), "guard disabled again");

    check(whale_net_clock_guard_offset_ms(nullptr) == 0.0, "null guard offset is 0");
    check(!whale_net_clock_guard_advance(nullptr, 1), "null guard cannot advance");
    whale_net_clock_guard_free(nullptr);

    return failures == 0 ? 0 : 1;
}
