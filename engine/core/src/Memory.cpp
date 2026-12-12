#include "whale/core/Memory.h"
#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <limits>
#include <new>
#include <random>
#include <system_error>
#include <utility>

// ==== Alignedalloc.cpp (merged into Memory) ====


namespace whale::alignedalloc {
namespace {

struct Header {
    std::size_t total_size = 0;
    std::size_t alignment = 0;
};
static_assert(sizeof(Header) == 16);

std::size_t sanitize_alignment(std::size_t alignment) noexcept {
    std::size_t want = alignment == 0 ? kDefaultAlignment : alignment;
    std::size_t result = 1;
    while (result < want && result <= (std::size_t{1} << 62)) {
        result <<= 1;
    }
    return result;
}

std::size_t align_up(std::size_t value, std::size_t alignment) noexcept {
    return (value + (alignment - 1)) & ~(alignment - 1);
}

std::size_t header_span(std::size_t alignment) noexcept { return align_up(sizeof(Header), alignment); }

void* allocate_block(std::size_t size, std::size_t alignment, bool zeroed) noexcept {
    const std::size_t effective = sanitize_alignment(alignment);
    const std::size_t user_size = std::max<std::size_t>(size, 1);
    const std::size_t span = header_span(effective);
    if (user_size > (std::numeric_limits<std::size_t>::max)() - span) {
        return nullptr;
    }
    const std::size_t total = span + user_size;
    const std::size_t block_alignment = std::max(effective, alignof(Header));
    void* base = ::operator new(total, std::align_val_t(block_alignment), std::nothrow);
    if (base == nullptr) {
        return nullptr;
    }
    Header header{total, effective};
    std::memcpy(base, &header, sizeof(Header));
    void* user = static_cast<u8*>(base) + span;
    // Mirror the alignment in the word just before the user pointer
    // so free() can locate the header without any other context.
    std::memcpy(static_cast<u8*>(user) - sizeof(std::size_t), &effective, sizeof(std::size_t));
    if (zeroed) {
        std::memset(user, 0, user_size);
    }
    return user;
}

bool read_header(const void* ptr, Header& out) noexcept {
    if (ptr == nullptr) {
        return false;
    }
    // The alignment is mirrored in the word just before the user
    // pointer; the full header lives at the block start.
    std::size_t alignment = 0;
    std::memcpy(&alignment, static_cast<const u8*>(ptr) - sizeof(std::size_t),
                sizeof(std::size_t));
    if (alignment == 0 || (alignment & (alignment - 1)) != 0) {
        return false;
    }
    const std::size_t span = header_span(alignment);
    std::memcpy(&out, static_cast<const u8*>(ptr) - span, sizeof(Header));
    return out.alignment == alignment;
}

} // namespace

std::size_t quantize_size(std::size_t size, std::size_t alignment) noexcept {
    return align_up(size, sanitize_alignment(alignment));
}

void* aligned_malloc(std::size_t size, std::size_t alignment) noexcept {
    return allocate_block(size, alignment, false);
}

void* aligned_malloc_zeroed(std::size_t size, std::size_t alignment) noexcept {
    return allocate_block(size, alignment, true);
}

void aligned_free(void* ptr) noexcept {
    if (ptr == nullptr) {
        return;
    }
    Header header{};
    if (!read_header(ptr, header)) {
        return;
    }
    const std::size_t span = header_span(header.alignment);
    void* base = static_cast<u8*>(ptr) - span;
    const std::size_t block_alignment = std::max(header.alignment, alignof(Header));
    ::operator delete(base, header.total_size, std::align_val_t(block_alignment));
}

void* aligned_realloc(void* ptr, std::size_t new_size, std::size_t alignment) noexcept {
    if (ptr == nullptr) {
        return aligned_malloc(new_size, alignment);
    }
    Header old_header{};
    if (!read_header(ptr, old_header)) {
        return nullptr;
    }
    const std::size_t effective = alignment == 0 ? old_header.alignment : alignment;
    void* replacement = allocate_block(new_size, effective, false);
    if (replacement == nullptr) {
        return nullptr;
    }
    const std::size_t old_user_size = old_header.total_size - header_span(old_header.alignment);
    const std::size_t copy_bytes = std::min(old_user_size, std::max(new_size, std::size_t{1}));
    std::memcpy(replacement, ptr, copy_bytes);
    aligned_free(ptr);
    return replacement;
}

} // namespace whale::alignedalloc

// ==== Alignedelem.cpp (merged into Memory) ====

// Header-only templates; this translation unit exists so the library
// has a source file like its siblings and so the header is compiled
// standalone in TU isolation.

// ==== Memstack.cpp (merged into Memory) ====


namespace whale::memstack {
namespace {

constexpr std::size_t kChunkAlignment = 16;

std::size_t next_power_of_two_at_least(std::size_t value) noexcept {
    std::size_t result = 1;
    while (result < value && result <= (std::size_t{1} << 62)) {
        result <<= 1;
    }
    return result;
}

u8* align_pointer(u8* ptr, std::size_t alignment) noexcept {
    const auto address = reinterpret_cast<std::uintptr_t>(ptr);
    const auto aligned = (address + (alignment - 1)) & ~(alignment - 1);
    return reinterpret_cast<u8*>(aligned);
}

} // namespace

std::size_t Arena::sanitize_alignment(std::size_t alignment, std::size_t size) noexcept {
    const std::size_t minimum = size >= 16 ? 16 : 8;
    std::size_t want = alignment == 0 ? 1 : alignment;
    if ((want & (want - 1)) != 0) {
        want = next_power_of_two_at_least(want);
    }
    return std::max(want, minimum);
}

Arena::Arena(std::size_t min_chunk_bytes)
    : min_chunk_(std::max<std::size_t>(min_chunk_bytes, 256)) {}

Arena::Arena(Arena&& other) noexcept
    : top_chunk_(other.top_chunk_), top_(other.top_), end_(other.end_),
      min_chunk_(other.min_chunk_), generation_(other.generation_) {
    other.top_chunk_ = nullptr;
    other.top_ = nullptr;
    other.end_ = nullptr;
    other.generation_++; // outstanding marks of the source go inert
}

Arena& Arena::operator=(Arena&& other) noexcept {
    if (this != &other) {
        free_all_chunks();
        top_chunk_ = other.top_chunk_;
        top_ = other.top_;
        end_ = other.end_;
        min_chunk_ = other.min_chunk_;
        generation_ = other.generation_;
        other.top_chunk_ = nullptr;
        other.top_ = nullptr;
        other.end_ = nullptr;
        other.generation_++;
    }
    return *this;
}

Arena::~Arena() { free_all_chunks(); }

void Arena::free_all_chunks() noexcept {
    Chunk* chunk = top_chunk_;
    while (chunk != nullptr) {
        Chunk* next = chunk->next;
        ::operator delete(chunk, chunk->alloc_size, std::align_val_t(kChunkAlignment));
        chunk = next;
    }
    top_chunk_ = nullptr;
    top_ = nullptr;
    end_ = nullptr;
}

bool Arena::grow_chunk(std::size_t needed) {
    if (top_chunk_ != nullptr) {
        top_chunk_->used = static_cast<std::size_t>(top_ - top_chunk_->data());
    }
    const std::size_t data_capacity = std::max(min_chunk_, needed);
    if (data_capacity > (std::numeric_limits<std::size_t>::max)() - Chunk::header_size() -
                            kChunkAlignment) {
        return false;
    }
    const std::size_t total = Chunk::header_size() + data_capacity + kChunkAlignment;
    void* memory = ::operator new(total, std::align_val_t(kChunkAlignment));
    if (memory == nullptr) {
        return false;
    }
    Chunk* chunk = static_cast<Chunk*>(memory);
    chunk->next = top_chunk_;
    chunk->data_capacity = data_capacity;
    chunk->alloc_size = total;
    top_chunk_ = chunk;
    top_ = chunk->data();
    end_ = chunk->data() + data_capacity;
    return true;
}

void* Arena::push_bytes(std::size_t size, std::size_t alignment) {
    const std::size_t effective_alignment = sanitize_alignment(alignment, size);
    if (size > (std::numeric_limits<std::size_t>::max)() - effective_alignment -
                   Chunk::header_size()) {
        return nullptr;
    }
    if (top_chunk_ != nullptr) {
        u8* aligned = align_pointer(top_, effective_alignment);
        if (aligned + size <= end_) {
            top_ = aligned + size;
            return aligned;
        }
    }
    if (!grow_chunk(size + effective_alignment)) {
        return nullptr;
    }
    u8* aligned = align_pointer(top_, effective_alignment);
    top_ = aligned + size;
    return aligned;
}

void* Arena::push_bytes_zeroed(std::size_t size, std::size_t alignment) {
    void* ptr = push_bytes(size, alignment);
    if (ptr != nullptr && size > 0) {
        std::memset(ptr, 0, size);
    }
    return ptr;
}

void Arena::rewind_to(const Snapshot& mark) {
    if (mark.generation != generation_) {
        return; // arena was cleared/moved since the snapshot
    }
    if (mark.chunk == nullptr) {
        free_all_chunks();
        return;
    }
    // Free every chunk newer than the saved one (chain is newest-first).
    bool found = false;
    for (Chunk* chunk = top_chunk_; chunk != nullptr; chunk = chunk->next) {
        if (chunk == mark.chunk) {
            found = true;
            break;
        }
    }
    if (!found) {
        return; // saved chunk already gone
    }
    while (top_chunk_ != mark.chunk) {
        Chunk* dead = top_chunk_;
        top_chunk_ = dead->next;
        ::operator delete(dead, dead->alloc_size, std::align_val_t(kChunkAlignment));
    }
    top_ = mark.top;
    end_ = mark.chunk->data() + mark.chunk->data_capacity;
}

void Arena::clear() {
    free_all_chunks();
    ++generation_;
}

std::size_t Arena::byte_count() const {
    std::size_t total = 0;
    for (const Chunk* chunk = top_chunk_; chunk != nullptr; chunk = chunk->next) {
        const u8* const data = chunk->data();
        if (chunk == top_chunk_) {
            total += static_cast<std::size_t>(top_ - data);
        } else {
            total += chunk->used;
        }
    }
    return total;
}

std::size_t Arena::capacity_bytes() const {
    std::size_t total = 0;
    for (const Chunk* chunk = top_chunk_; chunk != nullptr; chunk = chunk->next) {
        total += chunk->data_capacity;
    }
    return total;
}

bool Arena::contains_pointer(const void* ptr) const {
    if (ptr == nullptr) {
        return false;
    }
    const auto address = reinterpret_cast<std::uintptr_t>(ptr);
    for (const Chunk* chunk = top_chunk_; chunk != nullptr; chunk = chunk->next) {
        const auto begin = reinterpret_cast<std::uintptr_t>(chunk->data());
        const auto end = begin + chunk->data_capacity;
        if (address >= begin && address < end) {
            return true;
        }
    }
    return false;
}

Arena::Mark::Mark(Arena& arena) : arena_(&arena), saved_(arena.snapshot()) {}

Arena::Mark::~Mark() { pop(); }

void Arena::Mark::pop() {
    if (popped_ || arena_ == nullptr) {
        return;
    }
    popped_ = true;
    arena_->rewind_to(saved_);
}

} // namespace whale::memstack

// ==== Rangealloc.cpp (merged into Memory) ====


namespace whale::rangealloc {
namespace {

std::size_t next_power_of_two(std::size_t value) noexcept {
    std::size_t result = 1;
    while (result < value && result <= (std::size_t{1} << 62)) {
        result <<= 1;
    }
    return result;
}

std::size_t align_up(std::size_t value, std::size_t alignment) noexcept {
    return (value + (alignment - 1)) & ~(alignment - 1);
}

std::size_t align_up_addr(std::size_t address, std::size_t alignment) noexcept {
    return (address + (alignment - 1)) & ~(alignment - 1);
}

} // namespace

RangeAllocator::RangeAllocator(std::size_t chunk_size, std::size_t min_alignment)
    : min_alignment_(next_power_of_two(min_alignment == 0 ? 16 : min_alignment)) {
    std::size_t wanted = chunk_size == 0 ? 64 * 1024 : chunk_size;
    if (wanted < min_alignment_ * 16) {
        wanted = min_alignment_ * 16;
    }
    chunk_size_ = align_up(wanted, min_alignment_);
}

RangeAllocator::RangeAllocator(RangeAllocator&& other) noexcept
    : chunks_(std::move(other.chunks_)), chunk_size_(other.chunk_size_),
      min_alignment_(other.min_alignment_) {
    other.chunk_size_ = 64 * 1024;
    other.min_alignment_ = 16;
}

RangeAllocator& RangeAllocator::operator=(RangeAllocator&& other) noexcept {
    if (this != &other) {
        clear();
        chunks_ = std::move(other.chunks_);
        chunk_size_ = other.chunk_size_;
        min_alignment_ = other.min_alignment_;
        other.chunk_size_ = 64 * 1024;
        other.min_alignment_ = 16;
    }
    return *this;
}

RangeAllocator::~RangeAllocator() { clear(); }

void RangeAllocator::release(Chunk& chunk) noexcept {
    if (chunk.base != nullptr) {
        ::operator delete(chunk.base, chunk.capacity, std::align_val_t(kMaxAlignment));
        chunk.base = nullptr;
    }
}

bool RangeAllocator::add_chunk() {
    void* memory = ::operator new(chunk_size_, std::align_val_t(kMaxAlignment));
    if (memory == nullptr) {
        return false;
    }
    Chunk chunk;
    chunk.base = static_cast<u8*>(memory);
    chunk.capacity = chunk_size_;
    chunk.free_ranges.push_back(FreeRange{0, chunk_size_});
    chunks_.push_back(std::move(chunk));
    return true;
}

bool RangeAllocator::try_allocate_in(Chunk& chunk, std::size_t size, std::size_t alignment,
                                     void*& out_ptr) {
    for (std::size_t i = 0; i < chunk.free_ranges.size(); ++i) {
        const FreeRange range = chunk.free_ranges[i];
        const std::size_t range_begin = range.offset;
        const std::size_t range_end = range.offset + range.size;
        // User pointer must sit after a 16-byte header, aligned.
        const std::size_t earliest = range_begin + kHeaderSize;
        const std::size_t user_addr =
            align_up_addr(reinterpret_cast<std::size_t>(chunk.base) + earliest, alignment);
        const std::size_t user_offset = user_addr - reinterpret_cast<std::size_t>(chunk.base);
        if (user_offset + size > range_end) {
            continue;
        }
        // Allocation range: starts at the range start when the
        // leftover head fragment is too small to reuse, else at the
        // header.
        std::size_t alloc_begin = user_offset - kHeaderSize;
        if (alloc_begin - range_begin < min_alignment_) {
            alloc_begin = range_begin;
        }
        const std::size_t alloc_end = user_offset + size;
        // Split the free range into head/tail leftovers.
        std::vector<FreeRange> replacement;
        if (alloc_begin > range_begin) {
            replacement.push_back(FreeRange{range_begin, alloc_begin - range_begin});
        }
        if (alloc_end < range_end) {
            replacement.push_back(FreeRange{alloc_end, range_end - alloc_end});
        }
        chunk.free_ranges.erase(chunk.free_ranges.begin() + static_cast<std::ptrdiff_t>(i));
        chunk.free_ranges.insert(chunk.free_ranges.begin() + static_cast<std::ptrdiff_t>(i),
                                 replacement.begin(), replacement.end());

        Header header;
        header.range_offset = static_cast<u32>(alloc_begin);
        header.range_size = static_cast<u32>(alloc_end - alloc_begin);
        header.magic = kMagic;
        header.reserved = 0;
        std::memcpy(chunk.base + user_offset - kHeaderSize, &header, sizeof(Header));
        out_ptr = chunk.base + user_offset;
        return true;
    }
    return false;
}

void* RangeAllocator::allocate(std::size_t size, std::size_t alignment) {
    const std::size_t effective_alignment =
        alignment == 0 ? min_alignment_ : next_power_of_two(alignment);
    if (effective_alignment > kMaxAlignment) {
        return nullptr;
    }
    const std::size_t rounded = align_up(std::max<std::size_t>(size, 1), min_alignment_);
    if (rounded > chunk_size_ || rounded + kHeaderSize + effective_alignment > chunk_size_) {
        // Still give it a chance through the normal path when the
        // request itself fits a chunk; only truly oversized fails.
        if (rounded > chunk_size_) {
            return nullptr;
        }
    }
    void* ptr = nullptr;
    for (Chunk& chunk : chunks_) {
        if (try_allocate_in(chunk, rounded, effective_alignment, ptr)) {
            return ptr;
        }
    }
    if (add_chunk()) {
        Chunk& chunk = chunks_.back();
        if (try_allocate_in(chunk, rounded, effective_alignment, ptr)) {
            return ptr;
        }
    }
    return nullptr;
}

void* RangeAllocator::allocate_zeroed(std::size_t size, std::size_t alignment) {
    void* ptr = allocate(size, alignment);
    if (ptr != nullptr) {
        std::memset(ptr, 0, align_up(std::max<std::size_t>(size, 1), min_alignment_));
    }
    return ptr;
}

void RangeAllocator::free(void* ptr) {
    if (ptr == nullptr) {
        return;
    }
    u8* user = static_cast<u8*>(ptr);
    Header header{};
    std::memcpy(&header, user - kHeaderSize, sizeof(Header));
    if (header.magic != kMagic) {
        return;
    }
    // Locate the owning chunk by address range.
    const auto address = reinterpret_cast<std::size_t>(user);
    for (Chunk& chunk : chunks_) {
        const std::size_t begin = reinterpret_cast<std::size_t>(chunk.base);
        if (address < begin || address >= begin + chunk.capacity) {
            continue;
        }
        FreeRange freed{header.range_offset, header.range_size};
        // Insert sorted by offset, coalescing neighbours.
        auto& ranges = chunk.free_ranges;
        std::size_t insert_at = 0;
        while (insert_at < ranges.size() && ranges[insert_at].offset < freed.offset) {
            ++insert_at;
        }
        // Merge with previous.
        if (insert_at > 0 && ranges[insert_at - 1].offset + ranges[insert_at - 1].size ==
                                 freed.offset) {
            ranges[insert_at - 1].size += freed.size;
            freed = ranges[insert_at - 1];
            ranges.erase(ranges.begin() + static_cast<std::ptrdiff_t>(insert_at - 1));
            --insert_at;
        }
        // Merge with next.
        if (insert_at < ranges.size() && freed.offset + freed.size == ranges[insert_at].offset) {
            freed.size += ranges[insert_at].size;
            ranges.erase(ranges.begin() + static_cast<std::ptrdiff_t>(insert_at));
        }
        ranges.insert(ranges.begin() + static_cast<std::ptrdiff_t>(insert_at), freed);
        return;
    }
}

void RangeAllocator::clear() {
    for (Chunk& chunk : chunks_) {
        release(chunk);
    }
    chunks_.clear();
}

std::size_t RangeAllocator::capacity_bytes() const {
    std::size_t total = 0;
    for (const Chunk& chunk : chunks_) {
        total += chunk.capacity;
    }
    return total;
}

std::size_t RangeAllocator::free_bytes() const {
    std::size_t total = 0;
    for (const Chunk& chunk : chunks_) {
        for (const FreeRange& range : chunk.free_ranges) {
            total += range.size;
        }
    }
    return total;
}

} // namespace whale::rangealloc

// ==== Scratch.cpp (merged into Memory) ====


namespace whale::scratch {
namespace {

std::filesystem::path fresh_candidate(const std::filesystem::path& directory,
                                      std::string_view suffix) {
    static std::atomic<u64> counter{0};
    static thread_local std::mt19937_64 rng{std::random_device{}()};
    char buffer[32];
    std::snprintf(buffer, sizeof(buffer), "%08llx",
                  static_cast<unsigned long long>(rng() & 0xFFFFFFFFull));
    std::string name = "whale_";
    name += std::to_string(counter.fetch_add(1));
    name.push_back('_');
    name += buffer;
    name += suffix;
    return directory / name;
}

} // namespace

TempFile::TempFile(std::filesystem::path directory, std::string_view suffix) {
    std::error_code ec;
    for (int attempt = 0; attempt < 64; ++attempt) {
        std::filesystem::path candidate = fresh_candidate(directory, suffix);
        if (std::filesystem::exists(candidate, ec)) {
            continue;
        }
        std::ofstream stream(candidate, std::ios::binary | std::ios::trunc);
        if (stream) {
            path_ = std::move(candidate);
            return;
        }
    }
}

TempFile::~TempFile() {
    if (!path_.empty()) {
        std::error_code ec;
        std::filesystem::remove(path_, ec);
    }
}

TempFile::TempFile(TempFile&& other) noexcept : path_(std::move(other.path_)) {
    other.path_.clear();
}

TempFile& TempFile::operator=(TempFile&& other) noexcept {
    if (this != &other) {
        if (!path_.empty()) {
            std::error_code ec;
            std::filesystem::remove(path_, ec);
        }
        path_ = std::move(other.path_);
        other.path_.clear();
    }
    return *this;
}

std::filesystem::path TempFile::release() {
    std::filesystem::path taken = std::move(path_);
    path_.clear();
    return taken;
}

TempDir::TempDir(std::filesystem::path parent) {
    std::error_code ec;
    for (int attempt = 0; attempt < 64; ++attempt) {
        std::filesystem::path candidate = fresh_candidate(parent, "");
        if (std::filesystem::create_directory(candidate, ec)) {
            path_ = std::move(candidate);
            return;
        }
    }
}

TempDir::~TempDir() {
    if (!path_.empty()) {
        std::error_code ec;
        std::filesystem::remove_all(path_, ec);
    }
}

TempDir::TempDir(TempDir&& other) noexcept : path_(std::move(other.path_)) {
    other.path_.clear();
}

TempDir& TempDir::operator=(TempDir&& other) noexcept {
    if (this != &other) {
        if (!path_.empty()) {
            std::error_code ec;
            std::filesystem::remove_all(path_, ec);
        }
        path_ = std::move(other.path_);
        other.path_.clear();
    }
    return *this;
}

std::filesystem::path TempDir::release() {
    std::filesystem::path taken = std::move(path_);
    path_.clear();
    return taken;
}

} // namespace whale::scratch

// ==== Expand.cpp (merged into Memory) ====

namespace whale::expand {
namespace {

bool is_name_start(char c) {
    return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || c == '_';
}

bool is_name_char(char c) { return is_name_start(c) || (c >= '0' && c <= '9'); }

} // namespace

std::string expand_variables(std::string_view text, const Lookup& lookup) {
    std::string out;
    out.reserve(text.size());

    const auto resolve = [&](std::string_view name) -> std::optional<std::string> {
        return lookup ? lookup(name) : std::nullopt;
    };

    for (usize i = 0; i < text.size();) {
        if (text[i] != '$') {
            out.push_back(text[i]);
            ++i;
            continue;
        }
        if (i + 1 >= text.size()) {
            out.push_back('$');
            ++i;
            continue;
        }
        const char next = text[i + 1];
        if (next == '$') {
            out.push_back('$');
            i += 2;
            continue;
        }
        if (next == '{') {
            const usize close = text.find('}', i + 2);
            if (close == std::string_view::npos) {
                out.append(text.substr(i));
                break;
            }
            const std::string_view expr = text.substr(i + 2, close - (i + 2));
            usize name_end = 0;
            while (name_end < expr.size() && is_name_char(expr[name_end])) {
                ++name_end;
            }
            const std::string_view name = expr.substr(0, name_end);
            const std::string_view op = expr.substr(name_end);

            bool handled = true;
            if (name.empty() || !is_name_start(name.front())) {
                handled = false;
            } else if (op.empty()) {
                if (const auto value = resolve(name)) {
                    out += *value;
                }
            } else {
                const bool colon = op.size() >= 2 && op.front() == ':';
                const char code = colon ? op[1] : op.front();
                const std::string_view text_operand = op.substr(colon ? 2 : 1);
                if (code == '-') {
                    const auto value = resolve(name);
                    const bool missing = !value.has_value() || (colon && value->empty());
                    out += missing ? std::string(text_operand) : *value;
                } else if (code == '+') {
                    const auto value = resolve(name);
                    const bool present = value.has_value() && (!colon || !value->empty());
                    if (present) {
                        out += text_operand;
                    }
                } else {
                    handled = false;
                }
            }
            if (!handled) {
                out.append(text.substr(i, close - i + 1));
            }
            i = close + 1;
            continue;
        }
        if (is_name_start(next)) {
            usize end = i + 1;
            while (end < text.size() && is_name_char(text[end])) {
                ++end;
            }
            if (const auto value = resolve(text.substr(i + 1, end - (i + 1)))) {
                out += *value;
            }
            i = end;
            continue;
        }
        out.push_back('$');
        ++i;
    }
    return out;
}

std::string expand_variables(std::string_view text,
                             const std::map<std::string, std::string, std::less<>>& vars) {
    return expand_variables(text, [&vars](std::string_view name) -> std::optional<std::string> {
        const auto it = vars.find(std::string(name));
        if (it == vars.end()) {
            return std::nullopt;
        }
        return it->second;
    });
}

} // namespace whale::expand

