#pragma once

// Atomic-file helpers shared by asset, save and world-content writers. The temporary file is
// written and flushed, then published with a replace-in-place primitive:
// MoveFileExW(MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH) on Windows and fsync + rename
// elsewhere. This removes the remove-then-rename crash window and the silently-lost write that a
// buffered ofstream alone allows.

#include "whale/core/Config.h"

#include <filesystem>
#include <fstream>
#include <functional>
#include <span>
#include <string>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <limits>
#include <mutex>
#include <optional>
#include <thread>
#include <type_traits>
#include <utility>

namespace whale::core {

// long-path prefixing,
// ) is opt-in and OFF by default. With the switch off every writer keeps the historical
// `extended_path` behaviour byte-for-byte; only a host that deliberately opts in gets the rules
// implemented by the `is_filename` overload below.
void set_long_path_prefix_enabled(bool enabled) noexcept;
[[nodiscard]] bool long_path_prefix_enabled() noexcept;

// Historical path resolution, unchanged. Kept visible so the opt-in rules can be compared
// against the original output (and so the disabled path is auditable).
[[nodiscard]] std::filesystem::path extended_path(const std::filesystem::path& path);

// rules: Windows only, identity elsewhere. `is_filename` selects the 260-character
// file threshold versus the 248-character (MAX_PATH - 12) directory threshold. This helper does
// not consult the opt-in switch; the atomic writers dispatch on the switch before calling it.
[[nodiscard]] std::filesystem::path extended_path(const std::filesystem::path& path,
                                                  bool is_filename);

// `durable` (the default) flushes the temporary to storage and publishes with
// write-through semantics, so a crash loses neither the new content nor the
// new name. `durable = false` skips the durability flush: the publish is still
// a replace-in-place, so concurrent readers never see a partial file, but a
// power loss may leave the old content instead of the new one. Regenerable
// caches (thumbnails) use this so bulk generation is not I/O-bound.
[[nodiscard]] bool replace_file_atomic(const std::filesystem::path& temporary,
                                       const std::filesystem::path& destination,
                                       std::string* error, bool durable = true);

// Creates the parent directory, writes `bytes` to a sibling temporary and atomically replaces
// `path`. On failure the destination (if it existed) is left untouched and the temporary is
// removed.
[[nodiscard]] bool write_file_atomic(const std::filesystem::path& path,
                                     std::span<const u8> bytes, std::string* error,
                                     bool durable = true);

// A host-unique sibling path for callers that stream their own bytes (for example a large file
// copy). The name contains a per-process random token, so two processes on one share cannot
// collide. The caller owns the file: publish it with replace_file_atomic or remove it.
// Streaming variant for payloads that should not be materialised in one extra
// buffer (for example an image whose pixels already live in memory). `write`
// receives an open binary ofstream; returning false aborts and removes the
// temporary. The directory/temp/durability contract matches the span version.
[[nodiscard]] bool write_file_atomic(const std::filesystem::path& path,
                                     const std::function<bool(std::ofstream&)>& write,
                                     std::string* error, bool durable = true);

[[nodiscard]] std::filesystem::path unique_sibling_path(const std::filesystem::path& destination);

// True for a name produced by unique_sibling_path and for legacy `.tmp` siblings. Directory
// scanners (asset database, content browser, pak builders) use it so an interrupted write is
// never indexed or packed as content.
[[nodiscard]] bool is_atomic_temp(const std::filesystem::path& path);

} // namespace whale::core


// ==== spinlock (merged into AtomicFile.h) ====

// Spinlock: busy-wait locks for very short critical sections, in
// the spirit of the engine's FSpinLock / TRWSpinLock. Contended
// threads yield the CPU instead of sleeping, so these are only
// worth it when the held section is a handful of instructions;
// for anything longer use std::mutex instead.
//
// Memory-order contract (same as the engine versions):
//  - acquire on a successful lock, release on unlock;
//  - the inner wait loop reads relaxed and yields.
//
// RwSpinLock state word: 0 = free, 1..Max-1 = reader count,
// Max = write-locked. Read locks may recurse on one thread (the
// count simply rises); write locks never recurse.



namespace whale::spinlock {

class SpinLock {
public:
    SpinLock() = default;
    SpinLock(const SpinLock&) = delete;
    SpinLock& operator=(const SpinLock&) = delete;
    SpinLock(SpinLock&&) = delete;
    SpinLock& operator=(SpinLock&&) = delete;

    void lock() {
        while (true) {
            if (!flag_.exchange(true, std::memory_order_acquire)) {
                break;
            }
            while (flag_.load(std::memory_order_relaxed)) {
                std::this_thread::yield();
            }
        }
    }

    [[nodiscard]] bool try_lock() {
        return !flag_.exchange(true, std::memory_order_acquire);
    }

    void unlock() { flag_.store(false, std::memory_order_release); }

    [[nodiscard]] bool is_locked() const noexcept {
        return flag_.load(std::memory_order_relaxed);
    }

private:
    std::atomic<bool> flag_{false};
};

// RAII guard so SpinLock works with brace scopes (and pairs with
// std::lock_guard<SpinLock> identically).
class SpinGuard {
public:
    explicit SpinGuard(SpinLock& lock) : lock_(lock) { lock_.lock(); }
    ~SpinGuard() { lock_.unlock(); }
    SpinGuard(const SpinGuard&) = delete;
    SpinGuard& operator=(const SpinGuard&) = delete;
    SpinGuard(SpinGuard&&) = delete;
    SpinGuard& operator=(SpinGuard&&) = delete;

private:
    SpinLock& lock_;
};

template <typename SizeType = u32>
class RwSpinLock {
    static_assert(std::is_unsigned_v<SizeType>, "RwSpinLock count type must be unsigned");

    static constexpr SizeType kWriteLocked = std::numeric_limits<SizeType>::max();

public:
    RwSpinLock() = default;
    RwSpinLock(const RwSpinLock&) = delete;
    RwSpinLock& operator=(const RwSpinLock&) = delete;
    RwSpinLock(RwSpinLock&&) = delete;
    RwSpinLock& operator=(RwSpinLock&&) = delete;

    [[nodiscard]] bool try_write_lock() {
        SizeType expected = 0;
        return state_.compare_exchange_strong(expected, kWriteLocked,
                                              std::memory_order_acquire,
                                              std::memory_order_relaxed);
    }

    void write_lock() {
        while (!try_write_lock()) {
            while (state_.load(std::memory_order_relaxed) != 0) {
                std::this_thread::yield();
            }
        }
    }

    void write_unlock() { state_.store(0, std::memory_order_release); }

    [[nodiscard]] bool try_read_lock() {
        SizeType local = state_.load(std::memory_order_relaxed);
        // Refuse when write-locked or at the reader ceiling
        // (Max-1 readers; one state value stays reserved).
        if (local >= static_cast<SizeType>(kWriteLocked - 1)) {
            return false;
        }
        return state_.compare_exchange_strong(local, static_cast<SizeType>(local + 1),
                                              std::memory_order_acquire,
                                              std::memory_order_relaxed);
    }

    void read_lock() {
        while (!try_read_lock()) {
            std::this_thread::yield();
        }
    }

    void read_unlock() { state_.fetch_sub(1, std::memory_order_release); }

    // Relaxed peeks (diagnostics/tests; not a locking opinion).
    [[nodiscard]] bool write_locked() const noexcept {
        return state_.load(std::memory_order_relaxed) == kWriteLocked;
    }
    [[nodiscard]] SizeType reader_count() const noexcept {
        const SizeType value = state_.load(std::memory_order_relaxed);
        return value == kWriteLocked ? SizeType{0} : value;
    }

private:
    std::atomic<SizeType> state_{0};
};

template <typename SizeType = u32>
class RwReadGuard {
public:
    explicit RwReadGuard(RwSpinLock<SizeType>& lock) : lock_(lock) { lock_.read_lock(); }
    ~RwReadGuard() { lock_.read_unlock(); }
    RwReadGuard(const RwReadGuard&) = delete;
    RwReadGuard& operator=(const RwReadGuard&) = delete;
    RwReadGuard(RwReadGuard&&) = delete;
    RwReadGuard& operator=(RwReadGuard&&) = delete;

private:
    RwSpinLock<SizeType>& lock_;
};

template <typename SizeType = u32>
class RwWriteGuard {
public:
    explicit RwWriteGuard(RwSpinLock<SizeType>& lock) : lock_(lock) { lock_.write_lock(); }
    ~RwWriteGuard() { lock_.write_unlock(); }
    RwWriteGuard(const RwWriteGuard&) = delete;
    RwWriteGuard& operator=(const RwWriteGuard&) = delete;
    RwWriteGuard(RwWriteGuard&&) = delete;
    RwWriteGuard& operator=(RwWriteGuard&&) = delete;

private:
    RwSpinLock<SizeType>& lock_;
};

} // namespace whale::spinlock


// ==== tripbuf (merged into AtomicFile.h) ====

// Tripbuf: a lock-free triple buffer in the spirit of the
// engine's TTripleBuffer, for exchanging a value between one
// producer thread and one consumer thread running at different
// rates. Three slots rotate roles -- read, write, and a spare
// "temp" -- through a single packed atomic flags word:
//
//   bits 0-1 read index    bits 4-5 temp index
//   bits 2-3 write index   bit 6    dirty (new data waiting)
//
// Reading/writing alone never swaps roles; the swap_* calls do,
// by exchanging the active slot with temp via compare-exchange.
// swap_read_buffers() is a no-op while nothing new is dirty;
// swap_write_buffers() marks the new slot dirty. The writer can
// always run ahead into the spare slot, so neither side blocks
// or waits for the other.
//
// Threading contract (SPSC): exactly one thread uses the write
// side (write/get_write_buffer/swap_write_buffers) and exactly
// one uses the read side (read/swap_read_buffers/swap_and_read).
//
// Own deviations, documented:
//  - No ENoInit constructor: the default constructor value-
//    initializes all three slots (use the value constructor or
//    with_external_buffers() when a starting payload matters).
//  - External storage is a std::array<T, 3>& (expected layout
//    temp/write/read, starting dirty) rather than a C array.
//  - read()/write() index loads use acquire ordering and the
//    swaps use acq_rel CAS loops (the engine's interlocked CAS
//    is sequentially consistent throughout).



namespace whale::tripbuf {

template <typename T>
class TripleBuffer {
    // Flag layout (see header comment).
    static constexpr std::int32_t kReaderMask = 0x03;
    static constexpr std::int32_t kWriterMask = 0x0C;
    static constexpr std::int32_t kWriterShift = 2;
    static constexpr std::int32_t kTempMask = 0x30;
    static constexpr std::int32_t kTempShift = 4;
    static constexpr std::int32_t kDirty = 0x40;
    // temp = 0, write = 1, read = 2, dirty = false.
    static constexpr std::int32_t kInitial = 0x06;

public:
    TripleBuffer() { buffers_ = &owned_; }

    explicit TripleBuffer(const T& initial_value) : TripleBuffer() {
        (*buffers_)[0] = initial_value;
        (*buffers_)[1] = initial_value;
        (*buffers_)[2] = initial_value;
    }

    // Non-owning view over caller storage laid out temp/write/
    // read; starts dirty because the slots already hold data.
    // The caller keeps the array alive while the buffer is used.
    explicit TripleBuffer(std::array<T, 3>& external) : buffers_(&external) {
        flags_.store(static_cast<std::int32_t>(kInitial | kDirty), std::memory_order_relaxed);
    }

    TripleBuffer(const TripleBuffer&) = delete;
    TripleBuffer& operator=(const TripleBuffer&) = delete;
    TripleBuffer(TripleBuffer&&) = delete;
    TripleBuffer& operator=(TripleBuffer&&) = delete;

    [[nodiscard]] bool is_dirty() const noexcept {
        return (flags_.load(std::memory_order_acquire) & kDirty) != 0;
    }

    // Current read slot (stable for the consumer once swapped in).
    [[nodiscard]] T& read() {
        const std::int32_t flags = flags_.load(std::memory_order_acquire);
        return (*buffers_)[static_cast<usize>(flags & kReaderMask)];
    }
    [[nodiscard]] const T& read() const {
        const std::int32_t flags = flags_.load(std::memory_order_acquire);
        return (*buffers_)[static_cast<usize>(flags & kReaderMask)];
    }

    // Exchanges read <-> temp when new data is waiting (which
    // clears dirty); a no-op when nothing is dirty.
    void swap_read_buffers() {
        std::int32_t current = flags_.load(std::memory_order_acquire);
        while ((current & kDirty) != 0) {
            const std::int32_t desired = ((current & kReaderMask) << kTempShift) |
                                         ((current & kTempMask) >> kTempShift) |
                                         (current & kWriterMask);
            if (flags_.compare_exchange_weak(current, desired, std::memory_order_acq_rel,
                                             std::memory_order_acquire)) {
                return;
            }
        }
    }

    // Current write slot (the producer's scratch lane).
    [[nodiscard]] T& get_write_buffer() {
        const std::int32_t flags = flags_.load(std::memory_order_acquire);
        return (*buffers_)[static_cast<usize>((flags & kWriterMask) >> kWriterShift)];
    }

    // Exchanges write <-> temp and marks the result dirty, making
    // the just-written slot available to the reader.
    void swap_write_buffers() {
        std::int32_t current = flags_.load(std::memory_order_acquire);
        std::int32_t desired = 0;
        do {
            desired = ((current & kTempMask) >> kWriterShift) |
                      ((current & kWriterMask) << kWriterShift) |
                      (current & kReaderMask) | kDirty;
        } while (!flags_.compare_exchange_weak(current, desired, std::memory_order_acq_rel,
                                               std::memory_order_acquire));
    }

    // Assigns value into the write slot (no swap).
    void write(const T& value) { get_write_buffer() = value; }

    // Convenience: write then publish.
    void write_and_swap(const T& value) {
        write(value);
        swap_write_buffers();
    }

    // Convenience: publish-in (if dirty) then read.
    [[nodiscard]] const T& swap_and_read() {
        swap_read_buffers();
        return read();
    }

    // Restores the initial slot roles and clears dirty. Slot
    // contents are left untouched. Producer/consumer quiescence
    // required: call only when neither side is active.
    void reset() noexcept { flags_.store(kInitial, std::memory_order_release); }

    // Role peeks (diagnostics/tests), relaxed loads.
    [[nodiscard]] usize read_index() const noexcept {
        return static_cast<usize>(flags_.load(std::memory_order_relaxed) & kReaderMask);
    }
    [[nodiscard]] usize write_index() const noexcept {
        return static_cast<usize>((flags_.load(std::memory_order_relaxed) & kWriterMask) >>
                                  kWriterShift);
    }
    [[nodiscard]] usize temp_index() const noexcept {
        return static_cast<usize>((flags_.load(std::memory_order_relaxed) & kTempMask) >>
                                  kTempShift);
    }

private:
    std::array<T, 3> owned_{};
    std::array<T, 3>* buffers_ = nullptr;
    // alignas keeps the flags word on its own cache line from
    // the slots, mirroring the engine's padded layout.
    alignas(16) std::atomic<std::int32_t> flags_{kInitial};
};

} // namespace whale::tripbuf


// ==== spscqueue (merged into AtomicFile.h) ====

// Spscqueue: an unbounded, lock-free single-producer /
// single-consumer queue in the spirit of the engine's
// TSpscQueue. Nodes form a singly linked list behind a dummy
// head node: the producer appends at the tail end, the consumer
// retires the dummy and advances. Neither side ever waits on a
// lock or on the other side, and the queue is only ever as
// bounded as the producer's willingness to outrun the consumer.
//
// Threading contract: one thread calls enqueue/emplace, one
// (other) thread calls dequeue/peek and iterates. Destruction
// requires both threads to have stopped.
//
// Own deviations, documented:
//  - Nodes are freshly allocated per enqueue and the retired
//    dummy is deleted by the consumer; the engine recycles
//    consumed nodes through a producer-side cache instead.
//    Throughput-critical bounded work belongs in a fixed ring
//    (e.g. the audio SpscRing); this queue trades allocation
//    for a simpler, obviously-safe lifetime story.
//  - size() is an atomic counter maintained by both sides; like
//    the engine version it is exact from either thread's own
//    operations but may lag the other side's in-flight update.
//  - peek() is const-correct (const queue -> const element).



namespace whale::spscqueue {

template <typename T>
class SpscQueue {
    struct Node {
        std::atomic<Node*> next{nullptr};
        std::optional<T> value; // disengaged only on the dummy node
    };

public:
    using value_type = T;

    SpscQueue() : tail_(new Node), head_(tail_.load(std::memory_order_relaxed)) {}

    ~SpscQueue() {
        Node* node = tail_.load(std::memory_order_relaxed);
        while (node != nullptr) {
            Node* next = node->next.load(std::memory_order_relaxed);
            delete node;
            node = next;
        }
    }

    SpscQueue(const SpscQueue&) = delete;
    SpscQueue& operator=(const SpscQueue&) = delete;
    SpscQueue(SpscQueue&&) = delete;
    SpscQueue& operator=(SpscQueue&&) = delete;

    // Producer thread only. Never blocks and never fails for
    // capacity reasons (allocation failure aside).
    void enqueue(const T& value) { emplace(value); }
    void enqueue(T&& value) { emplace(std::move(value)); }

    template <typename... Args>
    void emplace(Args&&... args) {
        Node* node = new Node;
        node->value.emplace(std::forward<Args>(args)...);
        head_->next.store(node, std::memory_order_release);
        head_ = node;
        count_.fetch_add(1, std::memory_order_relaxed);
    }

    // Consumer thread only. Returns std::nullopt when empty.
    std::optional<T> dequeue() {
        Node* tail = tail_.load(std::memory_order_relaxed);
        Node* first = tail->next.load(std::memory_order_acquire);
        if (first == nullptr) {
            return std::nullopt;
        }
        std::optional<T> result{std::move(*first->value)};
        first->value.reset();
        tail_.store(first, std::memory_order_release);
        delete tail;
        count_.fetch_sub(1, std::memory_order_relaxed);
        return result;
    }

    // Consumer thread only; false when empty (out untouched).
    bool dequeue(T& out) {
        std::optional<T> result = dequeue();
        if (!result.has_value()) {
            return false;
        }
        out = std::move(*result);
        return true;
    }

    // Consumer thread only: the front element without removing
    // it, or nullptr when empty. Valid until the next dequeue.
    [[nodiscard]] const T* peek() const noexcept {
        const Node* tail = tail_.load(std::memory_order_relaxed);
        const Node* first = tail->next.load(std::memory_order_acquire);
        return first != nullptr ? &*first->value : nullptr;
    }
    [[nodiscard]] T* peek() noexcept {
        Node* tail = tail_.load(std::memory_order_relaxed);
        Node* first = tail->next.load(std::memory_order_acquire);
        return first != nullptr ? &*first->value : nullptr;
    }

    [[nodiscard]] bool empty() const noexcept {
        return count_.load(std::memory_order_relaxed) == 0;
    }
    [[nodiscard]] usize size() const noexcept {
        return count_.load(std::memory_order_relaxed);
    }

    // Consumer-side forward iteration over live elements. The
    // producer may keep appending while iterating; newly linked
    // elements may or may not be reached (engine semantics).
    class iterator {
    public:
        using iterator_category = std::forward_iterator_tag;
        using value_type = T;
        using difference_type = std::ptrdiff_t;
        using pointer = const T*;
        using reference = const T&;

        iterator() noexcept = default;
        explicit iterator(Node* first) noexcept : current_(first) {}

        [[nodiscard]] reference operator*() const noexcept { return *current_->value; }
        [[nodiscard]] pointer operator->() const noexcept { return &*current_->value; }
        iterator& operator++() noexcept {
            current_ = current_->next.load(std::memory_order_acquire);
            return *this;
        }
        iterator operator++(int) noexcept {
            iterator copy = *this;
            ++(*this);
            return copy;
        }
        [[nodiscard]] bool operator==(const iterator& other) const noexcept {
            return current_ == other.current_;
        }
        [[nodiscard]] bool operator==(std::default_sentinel_t) const noexcept {
            return current_ == nullptr;
        }

    private:
        Node* current_ = nullptr;
    };

    [[nodiscard]] iterator begin() const noexcept {
        const Node* tail = tail_.load(std::memory_order_relaxed);
        return iterator{tail->next.load(std::memory_order_acquire)};
    }
    [[nodiscard]] std::default_sentinel_t end() const noexcept {
        return std::default_sentinel;
    }

private:
    // Consumer-owned (stored by the consumer, read relaxed by
    // peeks and approximately by the producer-side destructor
    // path after threads join).
    alignas(64) std::atomic<Node*> tail_;
    Node* head_; // producer-private
    alignas(64) std::atomic<usize> count_{0};
};

} // namespace whale::spscqueue


// ==== mpscqueue (merged into AtomicFile.h) ====

// Mpscqueue: an unbounded, lock-free multi-producer /
// single-consumer queue in the spirit of the engine's
// TMpscQueue. Producers claim the head with an atomic exchange
// and link their node in with a release store; the single
// consumer advances the sentinel dummy node. No side locks or
// waits, so producers never stall each other or the consumer.
//
// Known transient window (inherent to the algorithm, shared
// with the engine version): between a producer's head exchange
// and its linking store, the consumer can observe the queue as
// empty even though an enqueue is in flight. empty()/dequeue()
// therefore report a momentary snapshot; retrying is the
// intended consumer loop. Once all producers have finished,
// the queue drains exactly.
//
// Threading contract: any number of threads call enqueue/
// emplace; exactly one thread calls dequeue/peek. Destruction
// requires every thread to have stopped.
//
// Own deviations, documented:
//  - peek() is const-correct (const queue -> const element).
//  - size() is maintained as an atomic counter of linked items
//    (the engine version exposes no count); during the claim
//    window above it may lag until the producer links through.
//  - No iterators: walking the list while producers exchange
//    the head is not a well-defined snapshot.
//  - Nodes are freed by the consumer as sentinels retire (no
//    node cache), as in whale::spscqueue for the same reasons.



namespace whale::mpscqueue {

template <typename T>
class MpscQueue {
    struct Node {
        std::atomic<Node*> next{nullptr};
        std::optional<T> value; // disengaged only on the sentinel
    };

public:
    using value_type = T;

    MpscQueue() : head_(new Node), tail_(head_.load(std::memory_order_relaxed)) {}

    ~MpscQueue() {
        Node* node = tail_;
        while (node != nullptr) {
            Node* next = node->next.load(std::memory_order_relaxed);
            delete node;
            node = next;
        }
    }

    MpscQueue(const MpscQueue&) = delete;
    MpscQueue& operator=(const MpscQueue&) = delete;
    MpscQueue(MpscQueue&&) = delete;
    MpscQueue& operator=(MpscQueue&&) = delete;

    // Producer threads (any number). Never blocks.
    void enqueue(const T& value) { emplace(value); }
    void enqueue(T&& value) { emplace(std::move(value)); }

    template <typename... Args>
    void emplace(Args&&... args) {
        Node* node = new Node;
        node->value.emplace(std::forward<Args>(args)...);
        Node* previous = head_.exchange(node, std::memory_order_acq_rel);
        previous->next.store(node, std::memory_order_release);
        count_.fetch_add(1, std::memory_order_relaxed);
    }

    // Consumer thread only. Returns std::nullopt when the queue
    // momentarily has no linked item (see header window note).
    std::optional<T> dequeue() {
        Node* next = tail_->next.load(std::memory_order_acquire);
        if (next == nullptr) {
            return std::nullopt;
        }
        std::optional<T> result{std::move(*next->value)};
        next->value.reset();
        Node* old_sentinel = tail_;
        tail_ = next;
        delete old_sentinel;
        count_.fetch_sub(1, std::memory_order_relaxed);
        return result;
    }

    // Consumer thread only; false when nothing is linked yet
    // (out is left untouched).
    bool dequeue(T& out) {
        std::optional<T> result = dequeue();
        if (!result.has_value()) {
            return false;
        }
        out = std::move(*result);
        return true;
    }

    // Consumer thread only: front element without removing it,
    // or nullptr when nothing is linked. Valid until dequeue.
    [[nodiscard]] const T* peek() const noexcept {
        const Node* next = tail_->next.load(std::memory_order_acquire);
        return next != nullptr ? &*next->value : nullptr;
    }
    [[nodiscard]] T* peek() noexcept {
        Node* next = tail_->next.load(std::memory_order_acquire);
        return next != nullptr ? &*next->value : nullptr;
    }

    // Consumer-view emptiness: no linked successor exists right
    // now (an in-flight, unlinked enqueue does not count).
    [[nodiscard]] bool empty() const noexcept {
        return tail_->next.load(std::memory_order_acquire) == nullptr;
    }
    [[nodiscard]] usize size() const noexcept {
        return count_.load(std::memory_order_relaxed);
    }

private:
    alignas(64) std::atomic<Node*> head_; // producers exchange here
    Node* tail_;                          // consumer-private sentinel
    alignas(64) std::atomic<usize> count_{0};
};

} // namespace whale::mpscqueue


// ==== timeout (merged into AtomicFile.h) ====

// Timeout: a deadline that starts now and expires after a duration,
// in the spirit of the engine's FTimeout. The clock is injectable
// (seconds from any monotonic source) so tests can drive time
// deterministically; the default is std::chrono::steady_clock.
//
// A zero (or negative) duration expires immediately. never()
// never expires; always_expired() always does. set_to_expired()
// flips a live timeout to expired without restarting it.



namespace whale::timeout {

// Monotonic seconds (steady_clock by default).
using ClockFn = std::function<f64()>;

[[nodiscard]] f64 steady_now_seconds();

// MonotonicSpan: a duration in seconds. Unlike Timeout it is a
// passive value type (arithmetic but no expiry behaviour), in the
// spirit of the engine's FMonotonicTimeSpan.
struct MonotonicSpan {
    f64 seconds = 0.0;

    [[nodiscard]] constexpr static MonotonicSpan zero() noexcept { return {}; }
    [[nodiscard]] constexpr static MonotonicSpan infinity() noexcept {
        return from_seconds(std::numeric_limits<f64>::infinity());
    }
    [[nodiscard]] constexpr static MonotonicSpan from_seconds(f64 value) noexcept {
        return MonotonicSpan{value};
    }
    [[nodiscard]] constexpr static MonotonicSpan from_milliseconds(f64 value) noexcept {
        return from_seconds(value * 0.001);
    }

    [[nodiscard]] constexpr f64 to_seconds() const noexcept { return seconds; }
    [[nodiscard]] constexpr f64 to_milliseconds() const noexcept { return seconds * 1000.0; }
    [[nodiscard]] constexpr bool is_zero() const noexcept { return *this == zero(); }
    [[nodiscard]] constexpr bool is_infinity() const noexcept { return *this == infinity(); }
    [[nodiscard]] bool is_nan() const noexcept { return std::isnan(seconds); }

    constexpr bool operator==(const MonotonicSpan&) const noexcept = default;
    constexpr auto operator<=>(const MonotonicSpan&) const noexcept = default;

    [[nodiscard]] constexpr MonotonicSpan operator+() const noexcept { return *this; }
    [[nodiscard]] constexpr MonotonicSpan operator-() const noexcept {
        return from_seconds(-seconds);
    }
    [[nodiscard]] constexpr MonotonicSpan operator+(MonotonicSpan other) const noexcept {
        return from_seconds(seconds + other.seconds);
    }
    [[nodiscard]] constexpr MonotonicSpan operator-(MonotonicSpan other) const noexcept {
        return from_seconds(seconds - other.seconds);
    }
    constexpr MonotonicSpan& operator+=(MonotonicSpan other) noexcept {
        seconds += other.seconds;
        return *this;
    }
    constexpr MonotonicSpan& operator-=(MonotonicSpan other) noexcept {
        seconds -= other.seconds;
        return *this;
    }
};

// MonotonicPoint: a moment in seconds since an arbitrary epoch of
// a clock that never runs backwards (steady_clock by default), in
// the spirit of the engine's FMonotonicTimePoint. Points add and
// subtract spans; point-minus-point yields the span between them.
struct MonotonicPoint {
    f64 seconds = 0.0;

    [[nodiscard]] static MonotonicPoint now();

    [[nodiscard]] constexpr static MonotonicPoint infinity() noexcept {
        return from_seconds(std::numeric_limits<f64>::infinity());
    }
    [[nodiscard]] constexpr static MonotonicPoint from_seconds(f64 value) noexcept {
        return MonotonicPoint{value};
    }

    [[nodiscard]] constexpr f64 to_seconds() const noexcept { return seconds; }
    [[nodiscard]] constexpr bool is_infinity() const noexcept { return *this == infinity(); }
    [[nodiscard]] bool is_nan() const noexcept { return std::isnan(seconds); }

    constexpr bool operator==(const MonotonicPoint&) const noexcept = default;
    constexpr auto operator<=>(const MonotonicPoint&) const noexcept = default;

    [[nodiscard]] constexpr MonotonicPoint operator+(MonotonicSpan span) const noexcept {
        return from_seconds(seconds + span.seconds);
    }
    [[nodiscard]] constexpr MonotonicPoint operator-(MonotonicSpan span) const noexcept {
        return from_seconds(seconds - span.seconds);
    }
    [[nodiscard]] constexpr MonotonicSpan operator-(MonotonicPoint other) const noexcept {
        return MonotonicSpan::from_seconds(seconds - other.seconds);
    }
    constexpr MonotonicPoint& operator+=(MonotonicSpan span) noexcept {
        seconds += span.seconds;
        return *this;
    }
    constexpr MonotonicPoint& operator-=(MonotonicSpan span) noexcept {
        seconds -= span.seconds;
        return *this;
    }
};

class Timeout {
public:
    using Clock = ClockFn;

    // Never-expire default (matches creating one from never()).
    Timeout();
    explicit Timeout(f64 timeout_seconds, Clock clock = Clock{&steady_now_seconds});
    explicit Timeout(MonotonicSpan span, Clock clock = Clock{&steady_now_seconds});
    // Same start as base, new duration.
    Timeout(const Timeout& base, f64 timeout_seconds, Clock clock = Clock{&steady_now_seconds});

    [[nodiscard]] static Timeout never(Clock clock = Clock{&steady_now_seconds});
    [[nodiscard]] static Timeout always_expired(Clock clock = Clock{&steady_now_seconds});

    [[nodiscard]] bool will_never_expire() const noexcept { return !duration_.has_value(); }
    [[nodiscard]] bool is_always_expired() const noexcept {
        return duration_.has_value() && *duration_ <= 0.0;
    }

    [[nodiscard]] bool is_expired() const { return is_expired_at(now()); }
    [[nodiscard]] bool is_expired_at(f64 now_seconds) const noexcept {
        if (will_never_expire()) {
            return false;
        }
        if (is_always_expired()) {
            return true;
        }
        return now_seconds >= start_ + *duration_;
    }

    // Seconds since creation (negative when the clock moved back).
    [[nodiscard]] f64 elapsed() const { return elapsed_at(now()); }
    [[nodiscard]] f64 elapsed_at(f64 now_seconds) const noexcept { return now_seconds - start_; }
    // Seconds left, clamped at 0 (never-expiring reads +inf).
    [[nodiscard]] f64 remaining() const { return remaining_at(now()); }
    [[nodiscard]] f64 remaining_at(f64 now_seconds) const noexcept {
        if (will_never_expire()) {
            return std::numeric_limits<f64>::infinity();
        }
        const f64 left = start_ + *duration_ - now_seconds;
        return left > 0.0 ? left : 0.0;
    }

    void set_to_expired() noexcept { duration_ = 0.0; }
    // Restarts the clock from now with a new duration.
    void reset(f64 timeout_seconds);
    void reset_never();

    [[nodiscard]] f64 start_seconds() const noexcept { return start_; }
    [[nodiscard]] f64 duration_seconds() const noexcept {
        return duration_.has_value() ? *duration_ : std::numeric_limits<f64>::infinity();
    }
    // The expiry moment as a point (infinity for a never-expiring
    // timeout).
    [[nodiscard]] MonotonicPoint deadline_point() const noexcept {
        return will_never_expire() ? MonotonicPoint::infinity()
                                   : MonotonicPoint::from_seconds(start_ + *duration_);
    }

private:
    [[nodiscard]] f64 now() const { return clock_ ? clock_() : steady_now_seconds(); }

    f64 start_ = 0.0;
    std::optional<f64> duration_; // nullopt = never expires
    Clock clock_;
};

} // namespace whale::timeout


// ==== event (merged into AtomicFile.h) ====

// Event: a signal flag for single-threaded code, in the spirit of
// the engine's fake single-thread event. It never blocks: wait()
// reports and (for auto-reset events) consumes the signal. Waiting
// on an unsignaled event returns false instead of asserting like
// the engine version, so misuse degrades gracefully in tests and
// headless tools.


namespace whale::event {

class Event {
public:
    Event() = default;
    explicit Event(bool manual_reset) : manual_reset_(manual_reset) {}
    Event(bool manual_reset, bool initially_signaled)
        : manual_reset_(manual_reset), triggered_(initially_signaled) {}

    [[nodiscard]] bool is_manual_reset() const noexcept { return manual_reset_; }
    void set_manual_reset(bool manual_reset) noexcept { manual_reset_ = manual_reset; }

    void trigger() noexcept { triggered_ = true; }
    void reset() noexcept { triggered_ = false; }

    // Non-consuming peek at the signal state.
    [[nodiscard]] bool is_signaled() const noexcept { return triggered_; }

    // Reports the signal; auto-reset events consume it (a second
    // wait fails until re-triggered), manual-reset events keep it.
    [[nodiscard]] bool wait() noexcept {
        if (!triggered_) {
            return false;
        }
        if (!manual_reset_) {
            triggered_ = false;
        }
        return true;
    }

    // Single-threaded fake: never actually waits, so the timeout
    // only documents intent — same semantics as wait().
    [[nodiscard]] bool wait_for(f64 timeout_seconds) noexcept {
        (void)timeout_seconds;
        return wait();
    }

private:
    bool manual_reset_ = false;
    bool triggered_ = false;
};

} // namespace whale::event


// ==== lazysingle (merged into AtomicFile.h) ====

// Lazysingle: a singleton that constructs lazily on first use and
// can be torn down explicitly (engine shutdown, tests), in the
// spirit of TLazySingleton. All operations are thread-safe.
//
// Own deviations from the engine version, documented:
//  - get() after tear_down() re-constructs instead of failing.
//  - try_get() never constructs (peek only); the engine's TryGet
//    constructs on first call.
//  - The instance is also destroyed at static destruction unless
//    nobody ever created it.



namespace whale::lazysingle {

template <typename T>
class LazySingleton final {
    static_assert(std::is_default_constructible_v<T>,
                  "lazysingle::LazySingleton requires a default-constructible type");

    struct Holder {
        alignas(T) unsigned char storage[sizeof(T)] = {};
        T* ptr = nullptr;
        std::mutex mutex;

        Holder() = default;
        Holder(const Holder&) = delete;
        Holder& operator=(const Holder&) = delete;
        ~Holder() { destroy(); }

        void construct() {
            if (ptr == nullptr) {
                ptr = new (storage) T;
            }
        }
        void destroy() noexcept {
            if (ptr != nullptr) {
                ptr->~T();
                ptr = nullptr;
            }
        }
    };

    [[nodiscard]] static Holder& holder() {
        static Holder instance;
        return instance;
    }

public:
    LazySingleton() = delete;

    // Returns the singleton, constructing it on first use (or again
    // after a teardown).
    static T& get() {
        Holder& h = holder();
        std::lock_guard<std::mutex> lock(h.mutex);
        h.construct();
        return *h.ptr;
    }

    // Returns the singleton without constructing it: nullptr when
    // never created or after tear_down().
    static T* try_get() {
        Holder& h = holder();
        std::lock_guard<std::mutex> lock(h.mutex);
        return h.ptr;
    }

    [[nodiscard]] static bool is_alive() {
        Holder& h = holder();
        std::lock_guard<std::mutex> lock(h.mutex);
        return h.ptr != nullptr;
    }

    // Destroys the instance if present. No thread may access the
    // singleton concurrently with this call.
    static void tear_down() {
        Holder& h = holder();
        std::lock_guard<std::mutex> lock(h.mutex);
        h.destroy();
    }
};

} // namespace whale::lazysingle

