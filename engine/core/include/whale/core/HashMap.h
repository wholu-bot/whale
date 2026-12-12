#pragma once

#include <functional>
#include <type_traits>
#include <utility>
#include <vector>

#include "whale/core/Config.h"
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>
#include <string>

namespace whale {

// Open-addressing hash map with linear probing.
//
// - Power-of-two capacity, load factor kept below 0.7.
// - Erase leaves a tombstone; tombstones are cleared on rehash.
// - Keys and values must be default constructible, copy/move assignable (M0 constraint).
// - Iteration order is unspecified and changes on rehash.
template <typename Key,
          typename Value,
          typename Hash = std::hash<Key>,
          typename Equal = std::equal_to<Key>>
class HashMap {
public:
    explicit HashMap(usize initial_capacity = 16) { rehash(round_up_power_of_two(initial_capacity)); }

    void clear() {
        for (Slot& slot : slots_) {
            slot = Slot{};
        }
        size_ = 0;
        tombstones_ = 0;
    }

    [[nodiscard]] usize size() const noexcept { return size_; }
    [[nodiscard]] usize capacity() const noexcept { return slots_.size(); }
    [[nodiscard]] bool empty() const noexcept { return size_ == 0; }

    [[nodiscard]] bool contains(const Key& key) const { return find(key) != nullptr; }

    [[nodiscard]] Value* find(const Key& key) {
        const isize index = find_index(key);
        return index >= 0 ? &slots_[static_cast<usize>(index)].value : nullptr;
    }

    [[nodiscard]] const Value* find(const Key& key) const {
        const isize index = find_index(key);
        return index >= 0 ? &slots_[static_cast<usize>(index)].value : nullptr;
    }

    [[nodiscard]] Value& operator[](const Key& key) {
        if (Value* existing = find(key)) {
            return *existing;
        }
        ensure_capacity_for_insert();
        return insert_new(key, Value{});
    }

    void insert_or_assign(const Key& key, const Value& value) { insert_or_assign_impl(key, value); }
    void insert_or_assign(const Key& key, Value&& value) {
        insert_or_assign_impl(key, std::move(value));
    }

    bool erase(const Key& key) {
        const isize index = find_index(key);
        if (index < 0) {
            return false;
        }
        Slot& slot = slots_[static_cast<usize>(index)];
        slot.key = Key{};
        slot.value = Value{};
        slot.state = kTombstone;
        --size_;
        ++tombstones_;
        return true;
    }

    template <typename Function>
    void for_each(Function&& function) {
        for (Slot& slot : slots_) {
            if (slot.state == kUsed) {
                function(slot.key, slot.value);
            }
        }
    }

private:
    enum : u8 { kEmpty = 0, kUsed = 1, kTombstone = 2 };

    struct Slot {
        Key key{};
        Value value{};
        u8 state = kEmpty;
    };

    [[nodiscard]] static usize round_up_power_of_two(usize value) noexcept {
        usize result = 8;
        while (result < value) {
            result *= 2;
        }
        return result;
    }

    [[nodiscard]] usize home_index(const Key& key) const noexcept {
        const usize hash = static_cast<usize>(Hash{}(key));
        // fmix64-style finalizer: cheap and good enough for integer/pointer keys.
        const usize mixed = hash ^ (hash >> 33);
        return mixed & (slots_.size() - 1);
    }

    [[nodiscard]] isize find_index(const Key& key) const noexcept {
        if (slots_.empty()) {
            return -1;
        }
        const usize mask = slots_.size() - 1;
        usize index = home_index(key);
        for (usize probe = 0; probe < slots_.size(); ++probe) {
            const Slot& slot = slots_[index];
            if (slot.state == kEmpty) {
                return -1;
            }
            if (slot.state == kUsed && Equal{}(slot.key, key)) {
                return static_cast<isize>(index);
            }
            index = (index + 1) & mask;
        }
        return -1;
    }

    void ensure_capacity_for_insert() {
        if ((size_ + tombstones_ + 1) * 10 >= slots_.size() * 7) {
            rehash(slots_.size() * 2);
        }
    }

    template <typename V>
    void insert_or_assign_impl(const Key& key, V&& value) {
        if (Value* existing = find(key)) {
            *existing = std::forward<V>(value);
            return;
        }
        ensure_capacity_for_insert();
        Value& inserted = insert_new(key, std::forward<V>(value));
        (void)inserted;
    }

    template <typename V>
    Value& insert_new(const Key& key, V&& value) {
        const usize mask = slots_.size() - 1;
        usize index = home_index(key);
        isize tombstone = -1;

        for (usize probe = 0; probe < slots_.size(); ++probe) {
            Slot& slot = slots_[index];
            if (slot.state == kTombstone && tombstone < 0) {
                tombstone = static_cast<isize>(index);
            }
            if (slot.state == kEmpty) {
                const usize target = tombstone >= 0 ? static_cast<usize>(tombstone) : index;
                Slot& destination = slots_[target];
                destination.key = key;
                destination.value = std::forward<V>(value);
                destination.state = kUsed;
                ++size_;
                if (tombstone >= 0) {
                    --tombstones_;
                }
                return destination.value;
            }
            index = (index + 1) & mask;
        }

        // No empty slot (should be prevented by the load factor); grow and retry.
        rehash(slots_.size() * 2);
        return insert_new(key, std::forward<V>(value));
    }

    void rehash(usize new_capacity) {
        std::vector<Slot> old = std::move(slots_);
        slots_.clear();
        slots_.resize(new_capacity);
        size_ = 0;
        tombstones_ = 0;

        for (Slot& slot : old) {
            if (slot.state == kUsed) {
                insert_new(slot.key, std::move(slot.value));
            }
        }
    }

    std::vector<Slot> slots_;
    usize size_ = 0;
    usize tombstones_ = 0;
};


// ==== fnv (merged into HashMap.h) ====

// Fnv: Fowler-Noll-Vo hashing (FNV-1 and FNV-1a, 32- and 64-bit).
// The one-shot functions hash a whole buffer; the Hasher32/64
// classes hash incrementally and can be fed piece by piece. A seed
// replaces the offset basis (continuing a hash from an earlier
// digest is just seeding with it).
//
// append_u32/append_u64 mix integers byte-wise (little-endian) —
// handy for hashing small structs field by field.



namespace fnv {

inline constexpr u32 kOffset32 = 0x811C9DC5u;
inline constexpr u32 kPrime32 = 0x01000193u;
inline constexpr u64 kOffset64 = 0xCBF29CE484222325ull;
inline constexpr u64 kPrime64 = 0x100000001B3ull;

[[nodiscard]] constexpr u32 fnv1a32(const u8* data, std::size_t size, u32 seed = kOffset32) noexcept {
    u32 hash = seed;
    for (std::size_t i = 0; i < size; ++i) {
        hash ^= data[i];
        hash *= kPrime32;
    }
    return hash;
}
[[nodiscard]] constexpr u32 fnv1a32(std::span<const u8> data, u32 seed = kOffset32) noexcept {
    return fnv1a32(data.data(), data.size(), seed);
}
[[nodiscard]] constexpr u32 fnv1a32(std::string_view text, u32 seed = kOffset32) noexcept {
    u32 hash = seed;
    for (const char c : text) {
        hash ^= static_cast<u8>(c);
        hash *= kPrime32;
    }
    return hash;
}

[[nodiscard]] constexpr u64 fnv1a64(const u8* data, std::size_t size, u64 seed = kOffset64) noexcept {
    u64 hash = seed;
    for (std::size_t i = 0; i < size; ++i) {
        hash ^= data[i];
        hash *= kPrime64;
    }
    return hash;
}
[[nodiscard]] constexpr u64 fnv1a64(std::span<const u8> data, u64 seed = kOffset64) noexcept {
    return fnv1a64(data.data(), data.size(), seed);
}
[[nodiscard]] constexpr u64 fnv1a64(std::string_view text, u64 seed = kOffset64) noexcept {
    u64 hash = seed;
    for (const char c : text) {
        hash ^= static_cast<u8>(c);
        hash *= kPrime64;
    }
    return hash;
}

// FNV-1 (multiply first, then xor).
[[nodiscard]] constexpr u32 fnv132(const u8* data, std::size_t size, u32 seed = kOffset32) noexcept {
    u32 hash = seed;
    for (std::size_t i = 0; i < size; ++i) {
        hash *= kPrime32;
        hash ^= data[i];
    }
    return hash;
}
[[nodiscard]] constexpr u32 fnv132(std::span<const u8> data, u32 seed = kOffset32) noexcept {
    return fnv132(data.data(), data.size(), seed);
}
[[nodiscard]] constexpr u32 fnv132(std::string_view text, u32 seed = kOffset32) noexcept {
    u32 hash = seed;
    for (const char c : text) {
        hash *= kPrime32;
        hash ^= static_cast<u8>(c);
    }
    return hash;
}
[[nodiscard]] constexpr u64 fnv164(const u8* data, std::size_t size, u64 seed = kOffset64) noexcept {
    u64 hash = seed;
    for (std::size_t i = 0; i < size; ++i) {
        hash *= kPrime64;
        hash ^= data[i];
    }
    return hash;
}
[[nodiscard]] constexpr u64 fnv164(std::span<const u8> data, u64 seed = kOffset64) noexcept {
    return fnv164(data.data(), data.size(), seed);
}
[[nodiscard]] constexpr u64 fnv164(std::string_view text, u64 seed = kOffset64) noexcept {
    u64 hash = seed;
    for (const char c : text) {
        hash *= kPrime64;
        hash ^= static_cast<u8>(c);
    }
    return hash;
}

class Hasher32 {
public:
    constexpr Hasher32() = default;
    explicit constexpr Hasher32(u32 seed) : hash_(seed) {}

    void reset(u32 seed = kOffset32) noexcept { hash_ = seed; }
    void update_byte(u8 byte) noexcept {
        hash_ ^= byte;
        hash_ *= kPrime32;
    }
    void update(const u8* data, std::size_t size) noexcept {
        for (std::size_t i = 0; i < size; ++i) {
            update_byte(data[i]);
        }
    }
    void update(std::span<const u8> data) noexcept { update(data.data(), data.size()); }
    void update(std::string_view text) noexcept {
        update(reinterpret_cast<const u8*>(text.data()), text.size());
    }
    void append_u32(u32 value) noexcept {
        for (int i = 0; i < 4; ++i) {
            update_byte(static_cast<u8>(value >> (8 * i)));
        }
    }
    void append_u64(u64 value) noexcept {
        for (int i = 0; i < 8; ++i) {
            update_byte(static_cast<u8>(value >> (8 * i)));
        }
    }

    [[nodiscard]] constexpr u32 digest() const noexcept { return hash_; }
    [[nodiscard]] constexpr u32 finish() const noexcept { return hash_; }

private:
    u32 hash_ = kOffset32;
};

class Hasher64 {
public:
    constexpr Hasher64() = default;
    explicit constexpr Hasher64(u64 seed) : hash_(seed) {}

    void reset(u64 seed = kOffset64) noexcept { hash_ = seed; }
    void update_byte(u8 byte) noexcept {
        hash_ ^= byte;
        hash_ *= kPrime64;
    }
    void update(const u8* data, std::size_t size) noexcept {
        for (std::size_t i = 0; i < size; ++i) {
            update_byte(data[i]);
        }
    }
    void update(std::span<const u8> data) noexcept { update(data.data(), data.size()); }
    void update(std::string_view text) noexcept {
        update(reinterpret_cast<const u8*>(text.data()), text.size());
    }
    void append_u32(u32 value) noexcept {
        for (int i = 0; i < 4; ++i) {
            update_byte(static_cast<u8>(value >> (8 * i)));
        }
    }
    void append_u64(u64 value) noexcept {
        for (int i = 0; i < 8; ++i) {
            update_byte(static_cast<u8>(value >> (8 * i)));
        }
    }

    [[nodiscard]] constexpr u64 digest() const noexcept { return hash_; }
    [[nodiscard]] constexpr u64 finish() const noexcept { return hash_; }

private:
    u64 hash_ = kOffset64;
};

} // namespace whale::fnv


// ==== sha1 (merged into HashMap.h) ====

// Sha1: SHA-1 digests (20 bytes) for non-cryptographic integrity
// and legacy interop — the same incremental shape as the sha256
// module. Prefer sha256 for new security-sensitive uses.



namespace sha1 {

using Digest = std::array<u8, 20>;

class Sha1 {
public:
    Sha1();
    void update(const u8* data, std::size_t size);
    void update(std::span<const u8> data) { update(data.data(), data.size()); }
    void update(std::string_view text) {
        update(reinterpret_cast<const u8*>(text.data()), text.size());
    }
    // Finalizes and returns the digest; resets for reuse.
    [[nodiscard]] Digest finish();
    [[nodiscard]] std::string finish_hex();

private:
    void process_block(const u8* block);

    std::array<u32, 5> state_{};
    u8 buffer_[64] = {};
    std::size_t buffer_len_ = 0;
    u64 total_len_ = 0;
};

[[nodiscard]] Digest compute_digest(std::span<const u8> data);
[[nodiscard]] Digest compute_digest(std::string_view text);
[[nodiscard]] std::string sha1_hex(std::span<const u8> data);
[[nodiscard]] std::string sha1_hex(std::string_view text);
[[nodiscard]] std::string to_hex(const Digest& digest);

} // namespace whale::sha1


// ==== sha256 (merged into HashMap.h) ====

// Sha256: SHA-256 digests (FIPS 180-4). The round constants and
// initial hash values are derived from the fractional parts of the
// cube/square roots of the first primes at first use, so no
// hand-typed tables can drift. One-shot helpers cover buffers and
// string_views; Sha256 hashes incrementally for streaming input.
// Digests render as raw bytes or lowercase hex.



namespace sha256 {

using Digest = std::array<u8, 32>;

class Sha256 {
public:
    Sha256();
    void update(const u8* data, std::size_t size);
    void update(std::span<const u8> data) { update(data.data(), data.size()); }
    void update(std::string_view text) {
        update(reinterpret_cast<const u8*>(text.data()), text.size());
    }
    // Finalizes and returns the digest. The object resets to the
    // empty-message state afterwards.
    [[nodiscard]] Digest finish();
    [[nodiscard]] std::string finish_hex();

private:
    void process_block(const u8* block);

    std::array<u32, 8> state_{};
    u8 buffer_[64] = {};
    std::size_t buffer_len_ = 0;
    u64 total_len_ = 0;
};

[[nodiscard]] Digest compute_digest(std::span<const u8> data);
[[nodiscard]] Digest compute_digest(std::string_view text);
[[nodiscard]] std::string sha256_hex(std::span<const u8> data);
[[nodiscard]] std::string sha256_hex(std::string_view text);
[[nodiscard]] std::string to_hex(const Digest& digest);

} // namespace whale::sha256


// ==== md5 (merged into HashMap.h) ====

// Md5: MD5 digests (RFC 1321, 16 bytes) for legacy interop and
// content fingerprinting — the same incremental shape as the
// sha256/sha1 modules. The round constants are derived from
// |sin(i)| at first use. Prefer sha256 for new security uses.



namespace md5 {

using Digest = std::array<u8, 16>;

class Md5 {
public:
    Md5();
    void update(const u8* data, std::size_t size);
    void update(std::span<const u8> data) { update(data.data(), data.size()); }
    void update(std::string_view text) {
        update(reinterpret_cast<const u8*>(text.data()), text.size());
    }
    // Finalizes and returns the digest; resets for reuse.
    [[nodiscard]] Digest finish();
    [[nodiscard]] std::string finish_hex();

private:
    void process_block(const u8* block);

    std::array<u32, 4> state_{};
    u8 buffer_[64] = {};
    std::size_t buffer_len_ = 0;
    u64 total_len_ = 0;
};

[[nodiscard]] Digest compute_digest(std::span<const u8> data);
[[nodiscard]] Digest compute_digest(std::string_view text);
[[nodiscard]] std::string md5_hex(std::span<const u8> data);
[[nodiscard]] std::string md5_hex(std::string_view text);
[[nodiscard]] std::string to_hex(const Digest& digest);

} // namespace whale::md5


// ==== seal (merged into HashMap.h) ====

// Seal: checksums that tell you a payload arrived intact.
//
//  - crc32:   IEEE 802.3 CRC-32 (the zip/PNG polynomial), reflected.
//  - crc32c:  Castagnoli CRC-32C, the iSCSI/SCTP polynomial — same shape,
//             better error properties at short lengths.
//  - adler32: the zlib checksum; weak but blazing and fine for detecting
//             accidental corruption of small payloads.
//  - fnv1a64: FNV-1a 64-bit, a fast non-cryptographic hash for equality
//             fingerprints rather than integrity.
//
// The *_update forms continue a finalized checksum over more data, so
// crc32_update(crc32(a), b) == crc32(a ++ b).



namespace seal {

[[nodiscard]] u32 crc32(std::span<const u8> data);
[[nodiscard]] u32 crc32_update(u32 crc, std::span<const u8> data);

[[nodiscard]] u32 crc32c(std::span<const u8> data);
[[nodiscard]] u32 crc32c_update(u32 crc, std::span<const u8> data);

[[nodiscard]] u32 adler32(std::span<const u8> data);
[[nodiscard]] u64 fnv1a64(std::span<const u8> data);

} // namespace whale::seal


// ==== hashcomb (merged into HashMap.h) ====

// Hashcomb: mixing and combining integer hashes. Two families:
//
//  - The legacy Jenkins-style combine (hash_combine32): stable by
//    contract for anything serialized — do not change its output.
//  - The Murmur3-style fast path (murmur_step32 +
//    murmur_finalize32): fold cheap steps over many values and
//    avalanche once at the end with combine_fast32. Intermediate
//    step outputs are NOT well mixed on their own — always pass
//    the accumulator through a finalizer before using it as a hash,
//    except the documented combine_fast32 shorthand which does both.
//
// Everything is constexpr and non-commutative.



namespace hashcomb {

// One Murmur3 mixing round: folds `element` into `hash`.
[[nodiscard]] constexpr u32 murmur_step32(u32 hash, u32 element) noexcept {
    element *= 0xCC9E2D51u;
    element = (element << 15u) | (element >> 17u);
    element *= 0x1B873593u;
    hash ^= element;
    hash = (hash << 13u) | (hash >> 19u);
    return hash * 5u + 0xE6546B64u;
}

// MurmurHash3 fmix32 avalanche.
[[nodiscard]] constexpr u32 murmur_finalize32(u32 hash) noexcept {
    hash ^= hash >> 16u;
    hash *= 0x85EBCA6Bu;
    hash ^= hash >> 13u;
    hash *= 0xC2B2AE35u;
    hash ^= hash >> 16u;
    return hash;
}

// MurmurHash3 fmix64 avalanche.
[[nodiscard]] constexpr u64 murmur_finalize64(u64 hash) noexcept {
    hash ^= hash >> 33u;
    hash *= 0xFF51AFD7ED558CCDull;
    hash ^= hash >> 33u;
    hash *= 0xC4CEB9FE1A85EC53ull;
    hash ^= hash >> 33u;
    return hash;
}

// Legacy stable combine (Jenkins-style, fixed by compatibility).
[[nodiscard]] constexpr u32 hash_combine32(u32 a, u32 c) noexcept {
    u32 b = 0x9E3779B9u;
    a += b;
    a -= b;
    a -= c;
    a ^= (c >> 13u);
    b -= c;
    b -= a;
    b ^= (a << 8u);
    c -= a;
    c -= b;
    c ^= (b >> 13u);
    a -= b;
    a -= c;
    a ^= (c >> 12u);
    b -= c;
    b -= a;
    b ^= (a << 16u);
    c -= a;
    c -= b;
    c ^= (b >> 5u);
    a -= b;
    a -= c;
    a ^= (c >> 3u);
    b -= c;
    b -= a;
    b ^= (a << 10u);
    c -= a;
    c -= b;
    c ^= (b >> 15u);
    return c;
}

// Variadic legacy combine: folds pairwise from the right, like the
// engine's template (HashCombine(A, HashCombine(rest...))).
template <typename... Types>
    requires((std::is_convertible_v<Types, u32> && ...))
[[nodiscard]] constexpr u32 hash_combine32(u32 a, Types... values) noexcept {
    if constexpr (sizeof...(Types) == 0) {
        return a;
    } else {
        const u32 pack[] = {static_cast<u32>(values)...};
        u32 combined = pack[sizeof...(Types) - 1];
        for (int i = static_cast<int>(sizeof...(Types)) - 2; i >= 0; --i) {
            combined = hash_combine32(pack[i], combined);
        }
        return hash_combine32(a, combined);
    }
}

// Step-then-finalize shorthand for two values.
[[nodiscard]] constexpr u32 combine_fast32(u32 a, u32 b) noexcept {
    return murmur_finalize32(murmur_step32(a, b));
}

// Folds every value with the cheap step, avalanches once at the end.
template <typename... Types>
    requires(std::is_convertible_v<Types, u32> && ...)
[[nodiscard]] constexpr u32 combine_fast32(u32 a, Types... values) noexcept {
    u32 hash = a;
    ((hash = murmur_step32(hash, static_cast<u32>(values))), ...);
    return murmur_finalize32(hash);
}

// 64-bit combine: boost-style seed scramble through the Murmur
// finalizer (own recipe; stable within this engine's hashes).
[[nodiscard]] constexpr u64 hash_combine64(u64 a, u64 b) noexcept {
    u64 seed = a + 0x9E3779B97F4A7C15ull + (b << 6u) + (a >> 2u);
    seed ^= b + 0x9E3779B97F4A7C15ull + (seed << 6u) + (seed >> 2u);
    return murmur_finalize64(seed);
}

// Hashes a span of u32 words: fold steps, then one finalizer.
[[nodiscard]] constexpr u32 hash_array32(std::span<const u32> values, u32 seed = 0) noexcept {
    u32 hash = seed;
    for (const u32 value : values) {
        hash = murmur_step32(hash, value);
    }
    return murmur_finalize32(hash);
}

// Hashes the words of any trivially-copyable span (little-endian
// word reads via memcpy-free byte assembly).
[[nodiscard]] inline u32 hash_bytes32(std::span<const u8> bytes, u32 seed = 0) noexcept {
    u32 hash = seed;
    std::size_t i = 0;
    while (i + 4 <= bytes.size()) {
        const u32 word = static_cast<u32>(bytes[i]) | (static_cast<u32>(bytes[i + 1]) << 8u) |
                         (static_cast<u32>(bytes[i + 2]) << 16u) |
                         (static_cast<u32>(bytes[i + 3]) << 24u);
        hash = murmur_step32(hash, word);
        i += 4;
    }
    u32 tail = 0;
    for (std::size_t shift = 0; i < bytes.size(); ++i, shift += 8) {
        tail |= static_cast<u32>(bytes[i]) << shift;
    }
    if (i > 0 && bytes.size() % 4 != 0) {
        hash = murmur_step32(hash, tail);
    }
    return murmur_finalize32(hash);
}

// Well-mixed hash for pointer values (full address avalanched, so
// aligned addresses still spread across buckets).
[[nodiscard]] inline u32 pointer_hash(const void* ptr) noexcept {
    const auto address = reinterpret_cast<std::uintptr_t>(ptr);
    return static_cast<u32>(murmur_finalize64(static_cast<u64>(address)));
}

// Full 64-bit hash reduced to 32 bits (avalanche then truncate).
[[nodiscard]] constexpr u32 hash64_to_32(u64 value) noexcept {
    return static_cast<u32>(murmur_finalize64(value));
}

} // namespace whale::hashcomb

// ==== aes (merged into HashMap.h) ====

// Aes: AES-256 block cipher (FIPS-197) with the three modes the
// engine's crypto surface needs.
//
//  - encrypt_ecb / decrypt_ecb: raw block transform over whole
//    16-byte blocks, in place. ECB exposes plaintext structure
//    (equal blocks encrypt equally); kept for data-format
//    compatibility, not for new designs. Following the reference
//    surface, an all-zero key is rejected here.
//  - ctr_crypt: full 128-bit big-endian counter keystream XOR.
//    Encrypt and decrypt are the same operation. Never reuse a
//    (key, IV) pair for different plaintexts.
//  - gcm_encrypt / gcm_decrypt: authenticated encryption with
//    arbitrary-length IVs (12-byte IVs take the fast concatenation
//    path) and optional additional authenticated data. Decrypt
//    verifies the tag before touching the data and leaves the
//    buffer untouched on failure. The *_fixed_iv forms require
//    the standard 96-bit IV.
//
// Keys are 256-bit (32 bytes). Every entry point fails safe: on a
// bad argument it returns false and leaves the caller's buffer
// unchanged, instead of asserting. An empty GCM tag is refused
// outright rather than treated as a vacuous verification pass.
// Software implementation only; results are identical on every
// platform, there is no hardware dispatch to tune.

namespace aes {

inline constexpr usize kBlockSize = 16;
inline constexpr usize kKeySize = 32;
inline constexpr usize kCtrIvSize = 16;
inline constexpr usize kGcmIvSize = 12;
inline constexpr usize kGcmTagSize = 16;

struct Key {
    std::array<u8, kKeySize> bytes{};

    void reset() noexcept { bytes.fill(0); }

    // True when any key byte is non-zero (the all-zero key reads invalid,
    // matching the ECB surface's key check).
    [[nodiscard]] bool valid() const noexcept {
        u8 any = 0;
        for (const u8 byte : bytes) {
            any = static_cast<u8>(any | byte);
        }
        return any != 0;
    }

    friend bool operator==(const Key& lhs, const Key& rhs) noexcept { return lhs.bytes == rhs.bytes; }
};

// Copies exactly kKeySize bytes; false (out untouched) on any other length.
[[nodiscard]] inline bool key_from_bytes(const u8* data, usize num_bytes, Key& out) noexcept {
    if (data == nullptr || num_bytes != kKeySize) {
        return false;
    }
    for (usize index = 0; index < kKeySize; ++index) {
        out.bytes[index] = data[index];
    }
    return true;
}

// Single-block primitives. Any 32-byte key is accepted, including all-zero.
[[nodiscard]] bool encrypt_block(const Key& key, const std::array<u8, kBlockSize>& input,
                                 std::array<u8, kBlockSize>& output) noexcept;
[[nodiscard]] bool decrypt_block(const Key& key, const std::array<u8, kBlockSize>& input,
                                 std::array<u8, kBlockSize>& output) noexcept;

[[nodiscard]] bool encrypt_ecb(u8* data, usize num_bytes, const Key& key) noexcept;
[[nodiscard]] bool decrypt_ecb(u8* data, usize num_bytes, const Key& key) noexcept;

[[nodiscard]] inline bool encrypt_ecb(std::span<u8> data, const Key& key) noexcept {
    return encrypt_ecb(data.data(), data.size(), key);
}
[[nodiscard]] inline bool decrypt_ecb(std::span<u8> data, const Key& key) noexcept {
    return decrypt_ecb(data.data(), data.size(), key);
}

// Standalone CTR: the counter is the full 16-byte IV, advanced by a
// 128-bit big-endian increment after each block. In place; partial
// final blocks XOR a prefix of the keystream block.
[[nodiscard]] bool ctr_crypt(u8* data, usize num_bytes, const Key& key,
                             const std::array<u8, kCtrIvSize>& initial_counter) noexcept;
[[nodiscard]] inline bool ctr_crypt(std::span<u8> data, const Key& key,
                                    const std::array<u8, kCtrIvSize>& initial_counter) noexcept {
    return ctr_crypt(data.data(), data.size(), key, initial_counter);
}

// GCM: encrypts in place and writes min(out_tag_num_bytes, 16) tag
// bytes. Decrypt authenticates first; on mismatch it returns false
// with the buffer untouched. Tags longer than 16 bytes are compared
// and written over their first 16 bytes only.
[[nodiscard]] bool gcm_encrypt(u8* data, usize num_bytes, const Key& key, const u8* iv,
                               usize iv_num_bytes, u8* out_tag, usize out_tag_num_bytes,
                               const u8* aad = nullptr, usize aad_num_bytes = 0) noexcept;
[[nodiscard]] bool gcm_decrypt(u8* data, usize num_bytes, const Key& key, const u8* iv,
                               usize iv_num_bytes, const u8* auth_tag, usize auth_tag_num_bytes,
                               const u8* aad = nullptr, usize aad_num_bytes = 0) noexcept;
[[nodiscard]] bool gcm_encrypt_fixed_iv(u8* data, usize num_bytes, const Key& key,
                                        const std::array<u8, kGcmIvSize>& iv, u8* out_tag,
                                        usize out_tag_num_bytes, const u8* aad = nullptr,
                                        usize aad_num_bytes = 0) noexcept;
[[nodiscard]] bool gcm_decrypt_fixed_iv(u8* data, usize num_bytes, const Key& key,
                                        const std::array<u8, kGcmIvSize>& iv, const u8* auth_tag,
                                        usize auth_tag_num_bytes, const u8* aad = nullptr,
                                        usize aad_num_bytes = 0) noexcept;

} // namespace whale::aes


} // namespace whale
