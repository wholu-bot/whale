#pragma once

#include <cstdlib>
#include <limits>
#include <memory>
#include <new>
#include <stdexcept>
#include <utility>

#include "whale/core/Config.h"
#include <cstddef>
#include <cstring>
#include <filesystem>
#include <functional>
#include <map>
#include <optional>
#include <string_view>
#include <string>
#include <type_traits>
#include <vector>

namespace whale {

[[nodiscard]] constexpr bool is_power_of_two(usize value) noexcept {
    return value != 0 && (value & (value - 1)) == 0;
}

[[nodiscard]] constexpr usize align_up(usize value, usize alignment) noexcept {
    return (value + alignment - 1) & ~(alignment - 1);
}

// Bump allocator over a single contiguous block.
//
// - Allocation is O(1) and never frees individual objects.
// - reset() invalidates every allocation at once.
// - Intended for assets, per-frame scratch data, and short-lived tooling state.
// - Not thread-safe. One Arena belongs to one thread at a time.
class Arena {
public:
    explicit Arena(usize capacity, usize alignment = 64) : capacity_(capacity) {
        if (capacity == 0 || !is_power_of_two(alignment)) {
            throw std::invalid_argument("Arena requires non-zero capacity and power-of-two alignment");
        }
        if (capacity > std::numeric_limits<usize>::max() - alignment) {
            throw std::bad_alloc();
        }

        raw_ = std::malloc(capacity + alignment);
        if (raw_ == nullptr) {
            throw std::bad_alloc();
        }

        const auto address = reinterpret_cast<usize>(raw_);
        base_ = reinterpret_cast<std::byte*>(align_up(address, alignment));
        current_ = base_;
        end_ = base_ + capacity;
    }

    ~Arena() { std::free(raw_); }

    Arena(const Arena&) = delete;
    Arena& operator=(const Arena&) = delete;
    Arena(Arena&&) = delete;
    Arena& operator=(Arena&&) = delete;

    // Returns nullptr when the arena is exhausted. Callers that cannot continue should assert.
    [[nodiscard]] void* allocate(usize size, usize alignment = 16) noexcept {
        if (size == 0 || !is_power_of_two(alignment)) {
            return nullptr;
        }

        const auto address = reinterpret_cast<usize>(current_);
        const usize alignment_mask = alignment - 1;
        const usize padding = (alignment - (address & alignment_mask)) & alignment_mask;
        const usize available = static_cast<usize>(end_ - current_);
        if (padding > available || size > available - padding) {
            return nullptr;
        }

        auto* aligned = current_ + padding;
        current_ = aligned + size;
        return aligned;
    }

    template <typename T, typename... Args>
    [[nodiscard]] T* create(Args&&... args) {
        void* memory = allocate(sizeof(T), alignof(T));
        if (memory == nullptr) {
            return nullptr;
        }
        return ::new (memory) T(std::forward<Args>(args)...);
    }

    // Does not run destructors for objects created with create<T>().
    void reset() noexcept { current_ = base_; }

    [[nodiscard]] usize used() const noexcept {
        return static_cast<usize>(current_ - base_);
    }
    [[nodiscard]] usize capacity() const noexcept { return capacity_; }
    [[nodiscard]] usize remaining() const noexcept { return capacity_ - used(); }
    [[nodiscard]] bool owns(const void* pointer) const noexcept {
        const auto address = reinterpret_cast<usize>(pointer);
        return address >= reinterpret_cast<usize>(base_) && address < reinterpret_cast<usize>(end_);
    }

private:
    void* raw_ = nullptr;
    std::byte* base_ = nullptr;
    std::byte* current_ = nullptr;
    std::byte* end_ = nullptr;
    usize capacity_ = 0;
};

// Double-buffered arena for per-frame data.
//
// begin_frame() resets the older buffer and makes it current, so data allocated during the
// previous frame stays valid until the end of the current one. This is the minimum required
// for a render thread that consumes last frame's snapshot while the game thread writes the next.
//
// Not thread-safe. The owning thread calls begin_frame(); no other thread may allocate.
class FrameAllocator {
public:
    explicit FrameAllocator(usize per_frame_capacity, usize alignment = 64)
        : arenas_{Arena(per_frame_capacity, alignment), Arena(per_frame_capacity, alignment)} {}

    void begin_frame() noexcept {
        index_ ^= 1u;
        arenas_[index_].reset();
    }

    [[nodiscard]] void* allocate(usize size, usize alignment = 16) noexcept {
        return arenas_[index_].allocate(size, alignment);
    }

    template <typename T, typename... Args>
    [[nodiscard]] T* create(Args&&... args) {
        return arenas_[index_].create<T>(std::forward<Args>(args)...);
    }

    [[nodiscard]] usize used() const noexcept { return arenas_[index_].used(); }
    [[nodiscard]] usize capacity() const noexcept { return arenas_[index_].capacity(); }
    [[nodiscard]] Arena& current() noexcept { return arenas_[index_]; }

private:
    Arena arenas_[2];
    u32 index_ = 0;
};


// ==== alignedalloc (merged into Memory.h) ====

// Alignedalloc: heap allocation at a requested alignment, in the
// spirit of the engine memory layer's aligned malloc. Each block
// carries a 16-byte header (total allocation size + alignment)
// immediately before the returned pointer, so aligned_free needs
// no arguments. Alignment 0 means the default (16); non-power-of-
// two alignments round up to the next power of two. Allocation
// failure (including size overflow) returns nullptr, never throws.
// A zero size still returns a valid, unique pointer.



namespace alignedalloc {

inline constexpr std::size_t kDefaultAlignment = 16;

// Rounds a byte count up to a multiple of the (sanitized) alignment.
[[nodiscard]] std::size_t quantize_size(std::size_t size, std::size_t alignment) noexcept;

[[nodiscard]] void* aligned_malloc(std::size_t size, std::size_t alignment = 0) noexcept;
[[nodiscard]] void* aligned_malloc_zeroed(std::size_t size, std::size_t alignment = 0) noexcept;

void aligned_free(void* ptr) noexcept;

// Reallocates, preserving min(old, new) bytes and keeping the old
// alignment when alignment == 0. On failure returns nullptr and
// leaves the original block untouched. aligned_realloc(nullptr, ...)
// behaves like aligned_malloc. Size 0 allocations return a valid
// unique pointer (they still allocate a real block).
[[nodiscard]] void* aligned_realloc(void* ptr, std::size_t new_size,
                                    std::size_t alignment = 0) noexcept;

} // namespace whale::alignedalloc


// ==== alignedelem (merged into Memory.h) ====

// Alignedelem: forcing a larger alignment on a value stored inside
// a container (arrays, vectors of SIMD-friendly elements). General
// types wrap by composition and convert back to T; non-final class
// types inherit from T so the aligned element IS-A T. Alignment
// must be a nonzero power of two.



namespace alignedelem {

template <typename T, std::size_t Alignment>
struct AlignedElement {
    static_assert(Alignment != 0 && (Alignment & (Alignment - 1)) == 0,
                  "AlignedElement alignment must be a nonzero power of two");
    static_assert(!std::is_reference_v<T>, "AlignedElement cannot wrap a reference type");

    alignas(Alignment) T value{};

    [[nodiscard]] constexpr T& get() noexcept { return value; }
    [[nodiscard]] constexpr const T& get() const noexcept { return value; }

    constexpr AlignedElement& operator=(T&& other) {
        value = std::move(other);
        return *this;
    }
    constexpr AlignedElement& operator=(const T& other) {
        value = other;
        return *this;
    }

    constexpr operator T&&() && noexcept { return std::move(value); }
    constexpr operator const T&() const& noexcept { return value; }
    constexpr operator T&() & noexcept { return value; }
};

// Class form: inherit so the aligned element is-a T.
template <typename T, std::size_t Alignment>
    requires(std::is_class_v<T> && !std::is_final_v<T>)
struct alignas(Alignment) AlignedElement<T, Alignment> : T {
    static_assert(Alignment != 0 && (Alignment & (Alignment - 1)) == 0,
                  "AlignedElement alignment must be a nonzero power of two");

    using T::T;
    using T::operator=;

    AlignedElement(const T& other) : T(other) {}
    AlignedElement(T&& other) : T(std::move(other)) {}

    constexpr AlignedElement& operator=(T&& other) {
        T::operator=(std::move(other));
        return *this;
    }
    constexpr AlignedElement& operator=(const T& other) {
        T::operator=(other);
        return *this;
    }
};

} // namespace whale::alignedelem


// ==== memstack (merged into Memory.h) ====

// Memstack: a linear (bump) arena allocator in the spirit of the
// engine memory stack. Allocation is pointer-bumping inside chunks;
// freeing is en masse — rewind to a mark, or clear the whole arena.
// Individual frees do not exist, and objects built with emplace()
// are NOT destructed on rewind: trivially destructible payloads
// only, or call destroy() yourself inside the mark's scope.
//
// Rules and fail-safes:
//  - Alignment is rounded up to the next power of two (minimum 8,
//    or 16 for requests of 16+ bytes, like the engine's PushBytes).
//  - A request that cannot fit any chunk size gets a chunk of
//    exactly its size. Requests too large to size safely (> SIZE_MAX
//    overflow) return nullptr.
//  - Marks are RAII guards that must pop in LIFO order; popping a
//    mark after the arena was cleared is a no-op (generation check).
//  - Zero-size allocation returns a valid, unique pointer.



namespace memstack {

class Arena {
    struct Chunk {
        Chunk* next = nullptr;
        std::size_t data_capacity = 0;
        std::size_t alloc_size = 0;
        std::size_t used = 0; // bytes consumed when this chunk was retired
        u8* data() { return reinterpret_cast<u8*>(this) + header_size(); }
        const u8* data() const { return reinterpret_cast<const u8*>(this) + header_size(); }
        static constexpr std::size_t header_size() { return align_up(sizeof(Chunk), 16); }
        static constexpr std::size_t align_up(std::size_t value, std::size_t alignment) {
            return (value + (alignment - 1)) & ~(alignment - 1);
        }
    };

public:
    // Opaque snapshot of the bump position for manual rewinds.
    struct Snapshot {
        Chunk* chunk = nullptr;
        u8* top = nullptr;
        u64 generation = 0;
    };

    // RAII mark: rewinds on scope exit (or pop()). Non-copyable.
    class Mark {
    public:
        explicit Mark(Arena& arena);
        ~Mark();
        Mark(const Mark&) = delete;
        Mark& operator=(const Mark&) = delete;
        void pop();

    private:
        Arena* arena_ = nullptr;
        Snapshot saved_{};
        bool popped_ = false;
    };

    explicit Arena(std::size_t min_chunk_bytes = 64 * 1024);
    Arena(const Arena&) = delete;
    Arena& operator=(const Arena&) = delete;
    Arena(Arena&& other) noexcept;
    Arena& operator=(Arena&& other) noexcept;
    ~Arena();

    [[nodiscard]] void* push_bytes(std::size_t size, std::size_t alignment = alignof(void*));
    [[nodiscard]] void* push_bytes_zeroed(std::size_t size,
                                          std::size_t alignment = alignof(void*));

    template <typename T>
    [[nodiscard]] T* allocate(std::size_t count = 1) {
        return static_cast<T*>(push_bytes(count * sizeof(T), alignof(T)));
    }
    template <typename T>
    [[nodiscard]] T* allocate_zeroed(std::size_t count = 1) {
        return static_cast<T*>(push_bytes_zeroed(count * sizeof(T), alignof(T)));
    }
    // Placement-constructs one T in arena memory (restore by rewind;
    // destructor is the caller's responsibility — trivial types).
    template <typename T, typename... Args>
    [[nodiscard]] T* emplace(Args&&... args) {
        T* ptr = allocate<T>(1);
        if (ptr != nullptr) {
            new (ptr) T(std::forward<Args>(args)...);
        }
        return ptr;
    }
    template <typename T>
    void destroy(T* ptr) {
        if (ptr != nullptr) {
            ptr->~T();
        }
    }

    [[nodiscard]] Snapshot snapshot() const { return Snapshot{top_chunk_, top_, generation_}; }
    void rewind_to(const Snapshot& mark);
    [[nodiscard]] Mark mark() { return Mark{*this}; }

    // Frees every chunk; outstanding marks become inert.
    void clear();
    [[nodiscard]] bool empty() const { return top_chunk_ == nullptr; }
    [[nodiscard]] std::size_t byte_count() const;
    [[nodiscard]] std::size_t capacity_bytes() const;
    [[nodiscard]] bool contains_pointer(const void* ptr) const;

private:
    [[nodiscard]] static std::size_t sanitize_alignment(std::size_t alignment,
                                                        std::size_t size) noexcept;
    bool grow_chunk(std::size_t needed);
    void free_all_chunks() noexcept;

    Chunk* top_chunk_ = nullptr; // newest chunk (bump lives here)
    u8* top_ = nullptr;
    u8* end_ = nullptr;
    std::size_t min_chunk_ = 64 * 1024;
    u64 generation_ = 1;
};

} // namespace whale::memstack


// ==== pool (merged into Memory.h) ====

// Pool: a fixed-capacity shelf of reusable objects.
//
// acquire() constructs an object in the first free slot and returns a
// generation-checked Handle; release() destroys it and retires that
// handle forever (the slot's generation bumps, so a stale handle can
// never alias the slot's next occupant). get() resolves handles to
// pointers, nullptr for anything stale. Exhaustion is an empty optional,
// never a silent overwrite — callers decide what full means.
//
// The pool is not thread-safe; it is a single-threaded allocation
// primitive for effects, projectiles, and the like. T must be
// constructible from Args... on acquire and destructible on release.



namespace pool {

template <typename T>
class Pool {
public:
    struct Handle {
        u32 index = 0xFFFFFFFFu;
        u32 generation = 0;

        [[nodiscard]] bool is_valid() const { return index != 0xFFFFFFFFu; }
        bool operator==(const Handle& other) const {
            return index == other.index && generation == other.generation;
        }
        bool operator!=(const Handle& other) const { return !(*this == other); }
    };

    inline static constexpr Handle kInvalidHandle{};

    explicit Pool(usize capacity = 0) : slots_(capacity), free_(capacity) {
        for (usize i = 0; i < capacity; ++i) {
            free_[capacity - 1 - i] = static_cast<u32>(i);
        }
    }

    Pool(const Pool&) = delete;
    Pool& operator=(const Pool&) = delete;

    [[nodiscard]] usize capacity() const { return slots_.size(); }
    [[nodiscard]] usize active_count() const { return slots_.size() - free_.size(); }
    [[nodiscard]] bool empty() const { return active_count() == 0; }
    [[nodiscard]] bool full() const { return free_.empty(); }

    // Constructs a T in a free slot. nullopt when full.
    template <typename... Args>
    [[nodiscard]] std::optional<Handle> acquire(Args&&... args) {
        if (free_.empty()) {
            return std::nullopt;
        }
        const u32 index = free_.back();
        free_.pop_back();
        Slot& slot = slots_[index];
        slot.value.emplace(std::forward<Args>(args)...);
        return Handle{index, slot.generation};
    }

    // Destroys the object behind a live handle. False for stale handles.
    bool release(Handle handle) {
        Slot* slot = find_slot(handle);
        if (slot == nullptr) {
            return false;
        }
        slot->value.reset();
        ++slot->generation;
        free_.push_back(handle.index);
        return true;
    }

    [[nodiscard]] T* get(Handle handle) {
        Slot* slot = find_slot(handle);
        return slot != nullptr ? &slot->value.value() : nullptr;
    }

    [[nodiscard]] const T* get(Handle handle) const {
        const Slot* slot = find_slot(handle);
        return slot != nullptr ? &slot->value.value() : nullptr;
    }

    [[nodiscard]] bool is_active(Handle handle) const { return find_slot(handle) != nullptr; }

    // Destroys everything and retires every outstanding handle. Capacity
    // is kept for reuse.
    void clear() {
        free_.clear();
        for (usize i = 0; i < slots_.size(); ++i) {
            Slot& slot = slots_[i];
            if (slot.value.has_value()) {
                slot.value.reset();
                ++slot.generation;
            }
            free_.push_back(static_cast<u32>(slots_.size() - 1 - i));
        }
    }

private:
    struct Slot {
        std::optional<T> value;
        u32 generation = 0;
    };

    [[nodiscard]] Slot* find_slot(Handle handle) {
        if (!handle.is_valid() || handle.index >= slots_.size()) {
            return nullptr;
        }
        Slot& slot = slots_[handle.index];
        if (!slot.value.has_value() || slot.generation != handle.generation) {
            return nullptr;
        }
        return &slot;
    }

    [[nodiscard]] const Slot* find_slot(Handle handle) const {
        if (!handle.is_valid() || handle.index >= slots_.size()) {
            return nullptr;
        }
        const Slot& slot = slots_[handle.index];
        if (!slot.value.has_value() || slot.generation != handle.generation) {
            return nullptr;
        }
        return &slot;
    }

    std::vector<Slot> slots_;
    std::vector<u32> free_;
};

} // namespace whale::pool


// ==== rangealloc (merged into Memory.h) ====

// Rangealloc: sub-allocation from fixed-size chunks. Each chunk
// keeps a sorted list of free ranges (byte offset + size); allocate
// is first-fit, free() reinserts the range and coalesces it with
// neighbours. Every allocation carries a 16-byte header (range
// offset/size/magic) immediately before the returned pointer, so
// free(ptr) needs no size argument.
//
// Contract: alignments are powers of two up to 4096 (chunk bases are
// 4096-aligned; larger alignments round up to a power of two and
// then fail with nullptr if still over the cap). Sizes rounding:
// the user size is rounded up to min_alignment. Requests larger
// than a chunk return nullptr. Double-free is undefined behaviour
// (as with malloc); free(nullptr) is a no-op.



namespace rangealloc {

class RangeAllocator {
    struct FreeRange {
        std::size_t offset = 0;
        std::size_t size = 0;
    };
    struct Chunk {
        u8* base = nullptr;
        std::size_t capacity = 0;
        std::vector<FreeRange> free_ranges;
    };
    struct Header {
        u32 range_offset = 0;
        u32 range_size = 0;
        u32 magic = 0;
        u32 reserved = 0;
    };

public:
    explicit RangeAllocator(std::size_t chunk_size = 64 * 1024, std::size_t min_alignment = 16);
    RangeAllocator(const RangeAllocator&) = delete;
    RangeAllocator& operator=(const RangeAllocator&) = delete;
    RangeAllocator(RangeAllocator&& other) noexcept;
    RangeAllocator& operator=(RangeAllocator&& other) noexcept;
    ~RangeAllocator();

    [[nodiscard]] void* allocate(std::size_t size, std::size_t alignment = 0);
    [[nodiscard]] void* allocate_zeroed(std::size_t size, std::size_t alignment = 0);
    void free(void* ptr);

    void clear();
    [[nodiscard]] std::size_t chunk_count() const { return chunks_.size(); }
    [[nodiscard]] std::size_t capacity_bytes() const;
    [[nodiscard]] std::size_t free_bytes() const;
    [[nodiscard]] std::size_t used_bytes() const { return capacity_bytes() - free_bytes(); }
    [[nodiscard]] std::size_t chunk_size() const { return chunk_size_; }
    [[nodiscard]] std::size_t min_alignment() const { return min_alignment_; }

private:
    [[nodiscard]] bool try_allocate_in(Chunk& chunk, std::size_t size, std::size_t alignment,
                                       void*& out_ptr);
    bool add_chunk();
    void release(Chunk& chunk) noexcept;

    std::vector<Chunk> chunks_;
    std::size_t chunk_size_ = 64 * 1024;
    std::size_t min_alignment_ = 16;
    static constexpr u32 kMagic = 0x52414C4Cu; // 'RALC'
    static constexpr std::size_t kMaxAlignment = 4096;
    static constexpr std::size_t kHeaderSize = 16;
};

} // namespace whale::rangealloc


// ==== scratch (merged into Memory.h) ====

// Scratch: temporary files and directories with a cleanup guarantee.
//
// TempFile creates a uniquely-named empty file under a base directory
// (system temp by default) and removes it on destruction; TempDir does
// the same for a directory tree. Both are move-only: moving transfers
// the cleanup duty, release() hands the path back without deleting.
// Creation failure leaves an invalid (empty-path) object instead of
// throwing.



namespace scratch {

class TempFile {
public:
    explicit TempFile(std::filesystem::path directory = std::filesystem::temp_directory_path(),
                      std::string_view suffix = ".tmp");
    ~TempFile();

    TempFile(const TempFile&) = delete;
    TempFile& operator=(const TempFile&) = delete;
    TempFile(TempFile&& other) noexcept;
    TempFile& operator=(TempFile&& other) noexcept;

    [[nodiscard]] const std::filesystem::path& path() const { return path_; }
    [[nodiscard]] bool valid() const { return !path_.empty(); }

    // Detaches cleanup duty and returns the path (file is kept).
    std::filesystem::path release();

private:
    std::filesystem::path path_;
};

class TempDir {
public:
    explicit TempDir(std::filesystem::path parent = std::filesystem::temp_directory_path());
    ~TempDir();

    TempDir(const TempDir&) = delete;
    TempDir& operator=(const TempDir&) = delete;
    TempDir(TempDir&& other) noexcept;
    TempDir& operator=(TempDir&& other) noexcept;

    [[nodiscard]] const std::filesystem::path& path() const { return path_; }
    [[nodiscard]] bool valid() const { return !path_.empty(); }

    // Detaches cleanup duty and returns the path (tree is kept).
    std::filesystem::path release();

private:
    std::filesystem::path path_;
};

} // namespace whale::scratch


// ==== expand (merged into Memory.h) ====

// Expand: shell-style variable expansion for config/template strings.
//
//   $NAME            value of NAME (bare form)
//   ${NAME}          value of NAME
//   ${NAME:-def}     def when NAME is unset *or empty*
//   ${NAME-def}      def when NAME is unset (empty stays empty)
//   ${NAME:+alt}     alt when NAME is set and non-empty, else ""
//   ${NAME+alt}      alt when NAME is set at all, else ""
//   $$               a literal dollar sign
//
// Lookup is caller-supplied (a function returning std::optional, or a
// plain map): unset is distinguished from empty, which the :-/:+
// operators depend on. Expansion is single-pass: substituted text and
// default/alternative operands are *not* re-scanned. An unterminated
// "${" or an unsupported operator (:=, :?, /, #, ...) is copied through
// literally rather than failing. A '$' not starting a valid reference
// also stays literal.



namespace expand {

using Lookup = std::function<std::optional<std::string>(std::string_view name)>;

[[nodiscard]] std::string expand_variables(std::string_view text, const Lookup& lookup);
[[nodiscard]] std::string expand_variables(
    std::string_view text, const std::map<std::string, std::string, std::less<>>& vars);

} // namespace whale::expand


} // namespace whale
