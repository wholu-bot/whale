// Direct coverage for two public entry points the consolidated core-feature
// cases only reach indirectly:
//  - whale::spinlock::RwSpinLock::read_lock()/write_lock() (blocking lane).
//    test_core_features.cpp exercises try_read_lock()/try_write_lock() and the
//    RAII guards single-threaded and under threads, but never names the
//    blocking calls. The cases below call them directly across threads.
//  - whale::strideview::StridedView::element_at_unchecked(), the unchecked
//    lane whose checked counterparts are at()/data_at() (fail-safe, nullptr
//    out of range) and operator[] (same precondition, same implementation).
//
// Threading cases use atomic flags plus condition waits with generous
// deadlines. The only bounded "still not acquired" observation is a short
// spin after the contender has announced (via an atomic handshake flag, and
// a try_* probe recorded from the contender thread) that it is attempting
// the lock; the pass-critical direction is always the condition wait after
// the holder releases. No sleep is ever a pass condition.

#include "whale/core/Array.h"
#include "whale/core/AtomicFile.h"

#include "test_framework.h"

#include <atomic>
#include <chrono>
#include <thread>
#include <vector>

using namespace whale;
using namespace whale::spinlock;
using namespace whale::strideview;

namespace {

// Generous bound for a condition that must become true (thread scheduling on
// a loaded machine). Expiry is a failure bound, never a pass condition.
constexpr std::chrono::milliseconds kConditionWait{2000};
// Bound on how long a holder thread keeps its lock while waiting to be told
// to release, so a failed main-thread check still unwinds (no hang).
constexpr std::chrono::milliseconds kHoldBound{5000};
// Short observation window for the negative direction only: after the
// contender's handshake, its acquired flag must stay clear for this long.
constexpr std::chrono::milliseconds kNegativeWindow{200};

[[nodiscard]] bool wait_until(const std::atomic<bool>& flag,
                              std::chrono::steady_clock::duration timeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!flag.load(std::memory_order_acquire)) {
        if (std::chrono::steady_clock::now() >= deadline) {
            return flag.load(std::memory_order_acquire);
        }
        std::this_thread::yield();
    }
    return true;
}

[[nodiscard]] bool stays_false_for(const std::atomic<bool>& flag,
                                   std::chrono::steady_clock::duration window) {
    const auto deadline = std::chrono::steady_clock::now() + window;
    while (std::chrono::steady_clock::now() < deadline) {
        if (flag.load(std::memory_order_acquire)) {
            return false;
        }
        std::this_thread::yield();
    }
    return !flag.load(std::memory_order_acquire);
}

} // namespace

// ---------------------------------------------------------------------------
// StridedView::element_at_unchecked
// ---------------------------------------------------------------------------

TEST_CASE(strideview_element_at_unchecked_matches_checked_access_at_every_index) {
    std::vector<int> values{10, 20, 30, 40};
    const auto created = StridedView<int>::try_create(sizeof(int), values.data(), values.size());
    REQUIRE(created.has_value());
    const StridedView<int>& view = *created;

    for (usize index = 0; index < view.size(); ++index) {
        // The checked accessor and operator[] must agree with the unchecked
        // lane at every valid index, in value and in address.
        REQUIRE(view.at(index) != nullptr);
        CHECK(view.element_at_unchecked(index) == values[index]);
        CHECK(view.element_at_unchecked(index) == *view.at(index));
        CHECK(view.element_at_unchecked(index) == view[index]);
        CHECK(&view.element_at_unchecked(index) == view.at(index));
        CHECK(&view.element_at_unchecked(index) == &values[index]);
        CHECK(view.is_valid_index(index));
    }
    CHECK(!view.is_valid_index(view.size()));
    CHECK(view.at(view.size()) == nullptr);

    // The unchecked lane is a mutable reference into the same storage.
    view.element_at_unchecked(1) = 21;
    CHECK(values[1] == 21);
    CHECK(*view.at(1) == 21);

    // Const view: same lane, const element type.
    const StridedView<const int> const_view = view;
    CHECK(const_view.element_at_unchecked(2) == 30);
    CHECK(&const_view.element_at_unchecked(2) == &values[2]);
    CHECK(const_view.element_at_unchecked(0) == 10);
}

TEST_CASE(strideview_element_at_unchecked_honours_stride_offset_and_zero_stride) {
    struct Record {
        int head;
        int payload;
        int tail;
    };
    std::vector<Record> records{{1, 100, 9}, {2, 200, 8}, {3, 300, 7}, {4, 400, 6}};

    // Stride > element size: project `payload` out of every record.
    const auto payloads =
        make_strided_view<int>(sizeof(Record), &records[0].payload, records.size());
    CHECK(payloads.stride_bytes() == sizeof(Record));
    for (usize index = 0; index < payloads.size(); ++index) {
        CHECK(payloads.element_at_unchecked(index) == records[index].payload);
        CHECK(&payloads.element_at_unchecked(index) == &records[index].payload);
        CHECK(&payloads.element_at_unchecked(index) == payloads.at(index));
    }

    // Offset start: indices are relative to the first element pointer.
    const auto tail_payloads =
        make_strided_view<int>(sizeof(Record), &records[1].payload, 2u);
    CHECK(tail_payloads.element_at_unchecked(0) == 200);
    CHECK(tail_payloads.element_at_unchecked(1) == 300);
    CHECK(&tail_payloads.element_at_unchecked(1) == &records[2].payload);

    // Writing through the unchecked lane lands in the projected field only.
    payloads.element_at_unchecked(2) = 333;
    CHECK(records[2].payload == 333);
    CHECK(records[2].head == 3);
    CHECK(records[2].tail == 7);

    // Stride of two ints over a flat array picks every other element.
    int flat[] = {1, 99, 2, 99, 3};
    const auto every_other = make_strided_view<int>(2 * sizeof(int), &flat[0], 3u);
    CHECK(every_other.element_at_unchecked(0) == 1);
    CHECK(every_other.element_at_unchecked(1) == 2);
    CHECK(every_other.element_at_unchecked(2) == 3);
    CHECK(&every_other.element_at_unchecked(2) == &flat[4]);

    // Zero stride: every valid index is the same element (engine rule).
    int single = 42;
    const auto duplicated = make_strided_view<int>(0, &single, 4u);
    for (usize index = 0; index < duplicated.size(); ++index) {
        CHECK(duplicated.element_at_unchecked(index) == 42);
        CHECK(&duplicated.element_at_unchecked(index) == &single);
    }
    duplicated.element_at_unchecked(3) = 7;
    CHECK(single == 7);
    CHECK(duplicated.element_at_unchecked(0) == 7);
}

// ---------------------------------------------------------------------------
// RwSpinLock blocking lane (read_lock / write_lock)
// ---------------------------------------------------------------------------

TEST_CASE(rwspinlock_blocking_read_lock_waits_for_write_unlock) {
    RwSpinLock<> lock;
    lock.write_lock();
    CHECK(lock.write_locked());

    std::atomic<bool> attempting{false};
    std::atomic<bool> probe_read{false};
    std::atomic<bool> acquired{false};
    std::atomic<bool> release_reader{false};

    std::thread reader{[&lock, &attempting, &probe_read, &acquired, &release_reader] {
        // Deterministic probe from this thread while the write hold stands:
        // a single try must fail, regardless of scheduling afterwards.
        const bool probe = lock.try_read_lock();
        if (probe) {
            lock.read_unlock();
        }
        probe_read.store(probe, std::memory_order_release);
        attempting.store(true, std::memory_order_release);

        lock.read_lock();
        acquired.store(true, std::memory_order_release);
        (void)wait_until(release_reader, kHoldBound);
        lock.read_unlock();
    }};

    CHECK(wait_until(attempting, kConditionWait));
    CHECK(!probe_read.load(std::memory_order_acquire));
    CHECK(stays_false_for(acquired, kNegativeWindow));
    CHECK(lock.write_locked());

    lock.write_unlock();

    // Pass-critical direction: once released, the blocked reader acquires.
    CHECK(wait_until(acquired, kConditionWait));
    CHECK(lock.reader_count() == 1u);
    CHECK(!lock.write_locked());

    release_reader.store(true, std::memory_order_release);
    reader.join();
    CHECK(lock.reader_count() == 0u);
    CHECK(!lock.write_locked());
}

TEST_CASE(rwspinlock_blocking_write_lock_waits_for_read_unlock) {
    RwSpinLock<> lock;
    lock.read_lock();
    CHECK(lock.reader_count() == 1u);
    CHECK(!lock.write_locked());

    std::atomic<bool> attempting{false};
    std::atomic<bool> probe_write{false};
    std::atomic<bool> acquired{false};
    std::atomic<bool> release_writer{false};

    std::thread writer{[&lock, &attempting, &probe_write, &acquired, &release_writer] {
        const bool probe = lock.try_write_lock();
        if (probe) {
            lock.write_unlock();
        }
        probe_write.store(probe, std::memory_order_release);
        attempting.store(true, std::memory_order_release);

        lock.write_lock();
        acquired.store(true, std::memory_order_release);
        (void)wait_until(release_writer, kHoldBound);
        lock.write_unlock();
    }};

    CHECK(wait_until(attempting, kConditionWait));
    CHECK(!probe_write.load(std::memory_order_acquire));
    CHECK(stays_false_for(acquired, kNegativeWindow));
    CHECK(lock.reader_count() == 1u); // main thread's read hold still stands

    lock.read_unlock();

    // Pass-critical direction: once released, the blocked writer acquires.
    CHECK(wait_until(acquired, kConditionWait));
    CHECK(lock.write_locked());
    CHECK(lock.reader_count() == 0u);

    release_writer.store(true, std::memory_order_release);
    writer.join();
    CHECK(!lock.write_locked());
    CHECK(lock.reader_count() == 0u);
}

TEST_CASE(rwspinlock_try_locks_from_another_thread_respect_the_current_hold) {
    RwSpinLock<> lock;

    // Another thread, while the main thread holds the write lock: neither
    // lane may be granted. try_* never blocks, so join is the only sync.
    lock.write_lock();
    bool read_under_write = true;
    bool write_under_write = true;
    {
        std::thread contender{[&lock, &read_under_write, &write_under_write] {
            read_under_write = lock.try_read_lock();
            if (read_under_write) {
                lock.read_unlock();
            }
            write_under_write = lock.try_write_lock();
            if (write_under_write) {
                lock.write_unlock();
            }
        }};
        contender.join();
    }
    CHECK(!read_under_write);
    CHECK(!write_under_write);
    CHECK(lock.write_locked());
    lock.write_unlock();
    CHECK(!lock.write_locked());

    // Another thread, while the main thread holds a read lock: a writer is
    // still refused, but a second reader is admitted concurrently.
    lock.read_lock();
    bool write_under_read = true;
    bool read_under_read = false;
    {
        std::thread contender{[&lock, &write_under_read, &read_under_read] {
            write_under_read = lock.try_write_lock();
            if (write_under_read) {
                lock.write_unlock();
            }
            read_under_read = lock.try_read_lock();
            if (read_under_read) {
                lock.read_unlock();
            }
        }};
        contender.join();
    }
    CHECK(!write_under_read);
    CHECK(read_under_read);
    CHECK(lock.reader_count() == 1u); // only the main thread's hold remains
    lock.read_unlock();
    CHECK(lock.reader_count() == 0u);

    // Free lock: another thread wins both lanes in turn.
    bool read_when_free = false;
    bool write_when_free = false;
    {
        std::thread contender{[&lock, &read_when_free, &write_when_free] {
            read_when_free = lock.try_read_lock();
            if (read_when_free) {
                lock.read_unlock();
            }
            write_when_free = lock.try_write_lock();
            if (write_when_free) {
                lock.write_unlock();
            }
        }};
        contender.join();
    }
    CHECK(read_when_free);
    CHECK(write_when_free);
    CHECK(lock.reader_count() == 0u);
    CHECK(!lock.write_locked());
}

TEST_CASE(rwspinlock_two_readers_hold_concurrently) {
    RwSpinLock<> lock;

    std::atomic<bool> held_a{false};
    std::atomic<bool> held_b{false};
    std::atomic<bool> release_a{false};
    std::atomic<bool> release_b{false};
    std::atomic<bool> done_a{false};
    std::atomic<bool> done_b{false};

    const auto reader = [&lock](std::atomic<bool>& held, std::atomic<bool>& release,
                                std::atomic<bool>& done) {
        lock.read_lock();
        held.store(true, std::memory_order_release);
        // Keep holding until main has observed both readers inside. This is
        // what makes the concurrency claim deterministic: reader B can only
        // report held while A is still inside its read section.
        (void)wait_until(release, kHoldBound);
        lock.read_unlock();
        done.store(true, std::memory_order_release);
    };

    std::thread thread_a{reader, std::ref(held_a), std::ref(release_a), std::ref(done_a)};
    std::thread thread_b{reader, std::ref(held_b), std::ref(release_b), std::ref(done_b)};

    CHECK(wait_until(held_a, kConditionWait));
    CHECK(wait_until(held_b, kConditionWait));

    // Both flags are set while neither release flag is: two simultaneous
    // read holds, and a writer try from here must still be refused.
    CHECK(lock.reader_count() == 2u);
    const bool write_try = lock.try_write_lock();
    if (write_try) {
        lock.write_unlock();
    }
    CHECK(!write_try);

    release_a.store(true, std::memory_order_release);
    release_b.store(true, std::memory_order_release);
    CHECK(wait_until(done_a, kConditionWait));
    CHECK(wait_until(done_b, kConditionWait));
    thread_a.join();
    thread_b.join();

    CHECK(lock.reader_count() == 0u);
    CHECK(!lock.write_locked());
}
