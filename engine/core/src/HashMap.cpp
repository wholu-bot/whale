#include "whale/core/HashMap.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>

// ==== Fnv.cpp (merged into HashMap) ====

// Header-only implementations; this translation unit exists so the
// library has a source file like its siblings and so the header is
// compiled standalone in TU isolation.

// ==== Sha1.cpp (merged into HashMap) ====


namespace whale::sha1 {
namespace {

constexpr std::size_t kBlockSize = 64;

u32 rotl(u32 x, int shift) noexcept { return (x << shift) | (x >> (32 - shift)); }

u32 read_u32_be(const u8* data) noexcept {
    return (static_cast<u32>(data[0]) << 24u) | (static_cast<u32>(data[1]) << 16u) |
           (static_cast<u32>(data[2]) << 8u) | static_cast<u32>(data[3]);
}

void write_u32_be(u8* data, u32 value) noexcept {
    data[0] = static_cast<u8>(value >> 24u);
    data[1] = static_cast<u8>(value >> 16u);
    data[2] = static_cast<u8>(value >> 8u);
    data[3] = static_cast<u8>(value);
}

} // namespace

Sha1::Sha1() : state_{0x67452301u, 0xEFCDAB89u, 0x98BADCFEu, 0x10325476u, 0xC3D2E1F0u} {}

void Sha1::process_block(const u8* block) {
    u32 w[80];
    for (int i = 0; i < 16; ++i) {
        w[i] = read_u32_be(block + i * 4);
    }
    for (int i = 16; i < 80; ++i) {
        w[i] = rotl(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
    }
    u32 a = state_[0];
    u32 b = state_[1];
    u32 c = state_[2];
    u32 d = state_[3];
    u32 e = state_[4];
    for (int i = 0; i < 80; ++i) {
        u32 f = 0;
        u32 k = 0;
        if (i < 20) {
            f = (b & c) | (~b & d);
            k = 0x5A827999u;
        } else if (i < 40) {
            f = b ^ c ^ d;
            k = 0x6ED9EBA1u;
        } else if (i < 60) {
            f = (b & c) | (b & d) | (c & d);
            k = 0x8F1BBCDCu;
        } else {
            f = b ^ c ^ d;
            k = 0xCA62C1D6u;
        }
        const u32 temp = rotl(a, 5) + f + e + k + w[i];
        e = d;
        d = c;
        c = rotl(b, 30);
        b = a;
        a = temp;
    }
    state_[0] += a;
    state_[1] += b;
    state_[2] += c;
    state_[3] += d;
    state_[4] += e;
}

void Sha1::update(const u8* data, std::size_t size) {
    if (size == 0) {
        return;
    }
    total_len_ += size;
    while (size > 0) {
        const std::size_t take = std::min(size, kBlockSize - buffer_len_);
        std::memcpy(buffer_ + buffer_len_, data, take);
        buffer_len_ += take;
        data += take;
        size -= take;
        if (buffer_len_ == kBlockSize) {
            process_block(buffer_);
            buffer_len_ = 0;
        }
    }
}

Digest Sha1::finish() {
    const u64 bit_length = total_len_ * 8;
    buffer_[buffer_len_++] = 0x80;
    if (buffer_len_ > 56) {
        while (buffer_len_ < kBlockSize) {
            buffer_[buffer_len_++] = 0;
        }
        process_block(buffer_);
        buffer_len_ = 0;
    }
    while (buffer_len_ < 56) {
        buffer_[buffer_len_++] = 0;
    }
    for (int shift = 56; shift >= 0; shift -= 8) {
        buffer_[buffer_len_++] = static_cast<u8>(bit_length >> shift);
    }
    process_block(buffer_);

    Digest out{};
    for (int i = 0; i < 5; ++i) {
        write_u32_be(out.data() + i * 4, state_[static_cast<std::size_t>(i)]);
    }
    *this = Sha1{};
    return out;
}

std::string Sha1::finish_hex() { return to_hex(finish()); }

Digest compute_digest(std::span<const u8> data) {
    Sha1 hasher;
    hasher.update(data);
    return hasher.finish();
}

Digest compute_digest(std::string_view text) {
    Sha1 hasher;
    hasher.update(text);
    return hasher.finish();
}

std::string sha1_hex(std::span<const u8> data) { return to_hex(compute_digest(data)); }
std::string sha1_hex(std::string_view text) { return to_hex(compute_digest(text)); }

std::string to_hex(const Digest& digest) {
    static constexpr char kDigits[] = "0123456789abcdef";
    std::string out;
    out.resize(digest.size() * 2);
    for (std::size_t i = 0; i < digest.size(); ++i) {
        out[2 * i] = kDigits[digest[i] >> 4];
        out[2 * i + 1] = kDigits[digest[i] & 0xF];
    }
    return out;
}

} // namespace whale::sha1

// ==== Sha256.cpp (merged into HashMap) ====


namespace whale::sha256 {
namespace {

constexpr std::size_t kBlockSize = 64;

u32 rotr(u32 x, int shift) noexcept { return (x >> shift) | (x << (32 - shift)); }

// First 64 primes by trial division (tiny, run once).
const std::array<u32, 64>& round_constants() {
    static const std::array<u32, 64> constants = [] {
        std::array<u32, 64> primes{};
        int found = 0;
        for (u32 candidate = 2; found < 64; ++candidate) {
            bool prime = true;
            for (u32 divisor = 2; divisor * divisor <= candidate; ++divisor) {
                if (candidate % divisor == 0) {
                    prime = false;
                    break;
                }
            }
            if (prime) {
                primes[static_cast<std::size_t>(found++)] = candidate;
            }
        }
        std::array<u32, 64> out{};
        for (int i = 0; i < 64; ++i) {
            const long double root =
                std::cbrt(static_cast<long double>(primes[static_cast<std::size_t>(i)]));
            const long double frac = root - std::floor(root);
            out[static_cast<std::size_t>(i)] =
                static_cast<u32>(frac * 4294967296.0L);
        }
        return out;
    }();
    return constants;
}

const std::array<u32, 8>& initial_state() {
    static const std::array<u32, 8> state = [] {
        const u32 primes[8] = {2, 3, 5, 7, 11, 13, 17, 19};
        std::array<u32, 8> out{};
        for (int i = 0; i < 8; ++i) {
            const long double root = std::sqrt(static_cast<long double>(primes[i]));
            const long double frac = root - std::floor(root);
            out[static_cast<std::size_t>(i)] = static_cast<u32>(frac * 4294967296.0L);
        }
        return out;
    }();
    return state;
}

u32 read_u32_be(const u8* data) noexcept {
    return (static_cast<u32>(data[0]) << 24u) | (static_cast<u32>(data[1]) << 16u) |
           (static_cast<u32>(data[2]) << 8u) | static_cast<u32>(data[3]);
}

void write_u32_be(u8* data, u32 value) noexcept {
    data[0] = static_cast<u8>(value >> 24u);
    data[1] = static_cast<u8>(value >> 16u);
    data[2] = static_cast<u8>(value >> 8u);
    data[3] = static_cast<u8>(value);
}

} // namespace

Sha256::Sha256() : state_(initial_state()) {}

void Sha256::process_block(const u8* block) {
    const std::array<u32, 64>& k = round_constants();
    u32 w[64];
    for (int i = 0; i < 16; ++i) {
        w[i] = read_u32_be(block + i * 4);
    }
    for (int i = 16; i < 64; ++i) {
        const u32 s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
        const u32 s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
        w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }
    u32 a = state_[0];
    u32 b = state_[1];
    u32 c = state_[2];
    u32 d = state_[3];
    u32 e = state_[4];
    u32 f = state_[5];
    u32 g = state_[6];
    u32 h = state_[7];
    for (int i = 0; i < 64; ++i) {
        const u32 big_s1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
        const u32 ch = (e & f) ^ (~e & g);
        const u32 temp1 = h + big_s1 + ch + k[static_cast<std::size_t>(i)] + w[i];
        const u32 big_s0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
        const u32 maj = (a & b) ^ (a & c) ^ (b & c);
        const u32 temp2 = big_s0 + maj;
        h = g;
        g = f;
        f = e;
        e = d + temp1;
        d = c;
        c = b;
        b = a;
        a = temp1 + temp2;
    }
    state_[0] += a;
    state_[1] += b;
    state_[2] += c;
    state_[3] += d;
    state_[4] += e;
    state_[5] += f;
    state_[6] += g;
    state_[7] += h;
}

void Sha256::update(const u8* data, std::size_t size) {
    if (size == 0) {
        return;
    }
    total_len_ += size;
    while (size > 0) {
        const std::size_t take = std::min(size, kBlockSize - buffer_len_);
        std::memcpy(buffer_ + buffer_len_, data, take);
        buffer_len_ += take;
        data += take;
        size -= take;
        if (buffer_len_ == kBlockSize) {
            process_block(buffer_);
            buffer_len_ = 0;
        }
    }
}

Digest Sha256::finish() {
    const u64 bit_length = total_len_ * 8;
    // Padding: 1 bit, zeros, then the 64-bit big-endian bit length.
    buffer_[buffer_len_++] = 0x80;
    if (buffer_len_ > 56) {
        while (buffer_len_ < kBlockSize) {
            buffer_[buffer_len_++] = 0;
        }
        process_block(buffer_);
        buffer_len_ = 0;
    }
    while (buffer_len_ < 56) {
        buffer_[buffer_len_++] = 0;
    }
    for (int shift = 56; shift >= 0; shift -= 8) {
        buffer_[buffer_len_++] = static_cast<u8>(bit_length >> shift);
    }
    process_block(buffer_);

    Digest out{};
    for (int i = 0; i < 8; ++i) {
        write_u32_be(out.data() + i * 4, state_[static_cast<std::size_t>(i)]);
    }
    // Reset for reuse.
    *this = Sha256{};
    return out;
}

std::string Sha256::finish_hex() { return to_hex(finish()); }

Digest compute_digest(std::span<const u8> data) {
    Sha256 hasher;
    hasher.update(data);
    return hasher.finish();
}

Digest compute_digest(std::string_view text) {
    Sha256 hasher;
    hasher.update(text);
    return hasher.finish();
}

std::string sha256_hex(std::span<const u8> data) { return to_hex(compute_digest(data)); }
std::string sha256_hex(std::string_view text) { return to_hex(compute_digest(text)); }

std::string to_hex(const Digest& digest) {
    static constexpr char kDigits[] = "0123456789abcdef";
    std::string out;
    out.resize(digest.size() * 2);
    for (std::size_t i = 0; i < digest.size(); ++i) {
        out[2 * i] = kDigits[digest[i] >> 4];
        out[2 * i + 1] = kDigits[digest[i] & 0xF];
    }
    return out;
}

} // namespace whale::sha256

// ==== Md5.cpp (merged into HashMap) ====


namespace whale::md5 {
namespace {

constexpr std::size_t kBlockSize = 64;

// Per-round left-rotate amounts (RFC 1321 section 3.4).
constexpr std::array<int, 64> kShifts = {
    7, 12, 17, 22, 7, 12, 17, 22, 7, 12, 17, 22, 7, 12, 17, 22,
    5, 9, 14, 20, 5, 9, 14, 20, 5, 9, 14, 20, 5, 9, 14, 20,
    4, 11, 16, 23, 4, 11, 16, 23, 4, 11, 16, 23, 4, 11, 16, 23,
    6, 10, 15, 21, 6, 10, 15, 21, 6, 10, 15, 21, 6, 10, 15, 21,
};

// K[i] = floor(abs(sin(i + 1)) * 2^32), derived rather than tabled.
const std::array<u32, 64>& round_constants() {
    static const std::array<u32, 64> constants = [] {
        std::array<u32, 64> out{};
        for (int i = 0; i < 64; ++i) {
            const long double sine =
                std::sin(static_cast<long double>(i + 1));
            const long double magnitude = sine < 0 ? -sine : sine;
            out[static_cast<std::size_t>(i)] =
                static_cast<u32>(magnitude * 4294967296.0L);
        }
        return out;
    }();
    return constants;
}

u32 rotl(u32 x, int shift) noexcept { return (x << shift) | (x >> (32 - shift)); }

u32 read_u32_le(const u8* data) noexcept {
    return static_cast<u32>(data[0]) | (static_cast<u32>(data[1]) << 8u) |
           (static_cast<u32>(data[2]) << 16u) | (static_cast<u32>(data[3]) << 24u);
}

void write_u32_le(u8* data, u32 value) noexcept {
    data[0] = static_cast<u8>(value);
    data[1] = static_cast<u8>(value >> 8u);
    data[2] = static_cast<u8>(value >> 16u);
    data[3] = static_cast<u8>(value >> 24u);
}

} // namespace

Md5::Md5() : state_{0x67452301u, 0xEFCDAB89u, 0x98BADCFEu, 0x10325476u} {}

void Md5::process_block(const u8* block) {
    const std::array<u32, 64>& k = round_constants();
    u32 m[16];
    for (int i = 0; i < 16; ++i) {
        m[i] = read_u32_le(block + i * 4);
    }
    u32 a = state_[0];
    u32 b = state_[1];
    u32 c = state_[2];
    u32 d = state_[3];
    for (int i = 0; i < 64; ++i) {
        u32 f = 0;
        int g = 0;
        if (i < 16) {
            f = (b & c) | (~b & d);
            g = i;
        } else if (i < 32) {
            f = (d & b) | (~d & c);
            g = (5 * i + 1) % 16;
        } else if (i < 48) {
            f = b ^ c ^ d;
            g = (3 * i + 5) % 16;
        } else {
            f = c ^ (b | ~d);
            g = (7 * i) % 16;
        }
        f = f + a + k[static_cast<std::size_t>(i)] + m[g];
        a = d;
        d = c;
        c = b;
        b = b + rotl(f, kShifts[static_cast<std::size_t>(i)]);
    }
    state_[0] += a;
    state_[1] += b;
    state_[2] += c;
    state_[3] += d;
}

void Md5::update(const u8* data, std::size_t size) {
    if (size == 0) {
        return;
    }
    total_len_ += size;
    while (size > 0) {
        const std::size_t take = std::min(size, kBlockSize - buffer_len_);
        std::memcpy(buffer_ + buffer_len_, data, take);
        buffer_len_ += take;
        data += take;
        size -= take;
        if (buffer_len_ == kBlockSize) {
            process_block(buffer_);
            buffer_len_ = 0;
        }
    }
}

Digest Md5::finish() {
    const u64 bit_length = total_len_ * 8;
    buffer_[buffer_len_++] = 0x80;
    if (buffer_len_ > 56) {
        while (buffer_len_ < kBlockSize) {
            buffer_[buffer_len_++] = 0;
        }
        process_block(buffer_);
        buffer_len_ = 0;
    }
    while (buffer_len_ < 56) {
        buffer_[buffer_len_++] = 0;
    }
    for (int shift = 0; shift < 64; shift += 8) {
        buffer_[buffer_len_++] = static_cast<u8>(bit_length >> shift);
    }
    process_block(buffer_);

    Digest out{};
    for (int i = 0; i < 4; ++i) {
        write_u32_le(out.data() + i * 4, state_[static_cast<std::size_t>(i)]);
    }
    *this = Md5{};
    return out;
}

std::string Md5::finish_hex() { return to_hex(finish()); }

Digest compute_digest(std::span<const u8> data) {
    Md5 hasher;
    hasher.update(data);
    return hasher.finish();
}

Digest compute_digest(std::string_view text) {
    Md5 hasher;
    hasher.update(text);
    return hasher.finish();
}

std::string md5_hex(std::span<const u8> data) { return to_hex(compute_digest(data)); }
std::string md5_hex(std::string_view text) { return to_hex(compute_digest(text)); }

std::string to_hex(const Digest& digest) {
    static constexpr char kDigits[] = "0123456789abcdef";
    std::string out;
    out.resize(digest.size() * 2);
    for (std::size_t i = 0; i < digest.size(); ++i) {
        out[2 * i] = kDigits[digest[i] >> 4];
        out[2 * i + 1] = kDigits[digest[i] & 0xF];
    }
    return out;
}

} // namespace whale::md5

// ==== Seal.cpp (merged into HashMap) ====


namespace whale::seal {
namespace {

template <u32 Polynomial>
consteval std::array<u32, 256> make_table() {
    std::array<u32, 256> table{};
    for (u32 i = 0; i < 256; ++i) {
        u32 crc = i;
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc & 1u) != 0 ? (crc >> 1) ^ Polynomial : crc >> 1;
        }
        table[i] = crc;
    }
    return table;
}

constexpr std::array<u32, 256> kCrc32Table = make_table<0xEDB88320u>();
constexpr std::array<u32, 256> kCrc32cTable = make_table<0x82F63B78u>();

u32 crc_update_impl(u32 crc, std::span<const u8> data, const std::array<u32, 256>& table) {
    u32 state = crc ^ 0xFFFFFFFFu;
    for (const u8 byte : data) {
        state = table[(state ^ byte) & 0xFFu] ^ (state >> 8);
    }
    return state ^ 0xFFFFFFFFu;
}

} // namespace

u32 crc32(std::span<const u8> data) { return crc_update_impl(0, data, kCrc32Table); }

u32 crc32_update(u32 crc, std::span<const u8> data) {
    return crc_update_impl(crc, data, kCrc32Table);
}

u32 crc32c(std::span<const u8> data) { return crc_update_impl(0, data, kCrc32cTable); }

u32 crc32c_update(u32 crc, std::span<const u8> data) {
    return crc_update_impl(crc, data, kCrc32cTable);
}

u32 adler32(std::span<const u8> data) {
    constexpr u32 kMod = 65521u;
    u32 a = 1;
    u32 b = 0;
    for (const u8 byte : data) {
        a = (a + byte) % kMod;
        b = (b + a) % kMod;
    }
    return (b << 16) | a;
}

u64 fnv1a64(std::span<const u8> data) {
    u64 hash = 14695981039346656037ull;
    for (const u8 byte : data) {
        hash ^= byte;
        hash *= 1099511628211ull;
    }
    return hash;
}

} // namespace whale::seal

// ==== Hashcomb.cpp (merged into HashMap) ====

// Header-only implementations; this translation unit exists so the
// library has a source file like its siblings and so the header is
// compiled standalone in TU isolation.

// ==== Aes.cpp (merged into HashMap) ====

namespace whale::aes {
namespace {

inline constexpr usize kRounds = 14;

// GF(2^8) multiplication modulo x^8 + x^4 + x^3 + x + 1.
[[nodiscard]] constexpr u8 gf_mul(u8 a, u8 b) noexcept {
    u32 result = 0;
    u32 multiplicand = a;
    u32 factor = b;
    while (factor != 0) {
        if ((factor & 1u) != 0) {
            result ^= multiplicand;
        }
        multiplicand <<= 1;
        if ((multiplicand & 0x100u) != 0) {
            multiplicand ^= 0x11bu;
        }
        factor >>= 1;
    }
    return static_cast<u8>(result);
}

[[nodiscard]] constexpr u8 gf_xtime(u8 a) noexcept {
    return static_cast<u8>((a << 1) ^ ((a & 0x80u) != 0 ? 0x1bu : 0u));
}

[[nodiscard]] constexpr u8 rotl8(u8 value, u32 count) noexcept {
    return static_cast<u8>((value << count) | (value >> (8u - count)));
}

struct Sboxes {
    std::array<u8, 256> sub{};
    std::array<u8, 256> inv_sub{};
};

// The S-box is the multiplicative inverse in GF(2^8) followed by the
// affine transform s = inv ^ rotl(inv,1..4) ^ 0x63; generated here so
// no literal table has to be trusted. The inverse is a^254 by Fermat
// (the multiplicative group of GF(2^8) has order 255).
consteval Sboxes make_sboxes() {
    Sboxes boxes;
    for (u32 value = 0; value < 256; ++value) {
        u8 inverse = 0;
        if (value != 0) {
            u8 base = static_cast<u8>(value);
            u32 exponent = 254;
            u8 power = 1;
            while (exponent > 0) {
                if ((exponent & 1u) != 0) {
                    power = gf_mul(power, base);
                }
                base = gf_mul(base, base);
                exponent >>= 1;
            }
            inverse = power;
        }
        const u8 substituted = static_cast<u8>(inverse ^ rotl8(inverse, 1) ^ rotl8(inverse, 2) ^
                                               rotl8(inverse, 3) ^ rotl8(inverse, 4) ^ 0x63u);
        boxes.sub[value] = substituted;
        boxes.inv_sub[substituted] = static_cast<u8>(value);
    }
    return boxes;
}

inline constexpr Sboxes kSboxes = make_sboxes();

using Word = std::array<u8, 4>;
using Block = std::array<u8, kBlockSize>;
// Nk = 8 key words expanded to 4 * (Nr + 1) = 60 round-key words.
using ExpandedKey = std::array<Word, 60>;

[[nodiscard]] ExpandedKey expand_key(const Key& key) noexcept {
    ExpandedKey words{};
    for (usize i = 0; i < 8; ++i) {
        for (usize j = 0; j < 4; ++j) {
            words[i][j] = key.bytes[4 * i + j];
        }
    }
    u8 rcon = 1;
    for (usize i = 8; i < 60; ++i) {
        Word temp = words[i - 1];
        if (i % 8 == 0) {
            temp = {kSboxes.sub[temp[1]], kSboxes.sub[temp[2]], kSboxes.sub[temp[3]],
                    kSboxes.sub[temp[0]]};
            temp[0] = static_cast<u8>(temp[0] ^ rcon);
            rcon = gf_xtime(rcon);
        } else if (i % 8 == 4) {
            for (u8& byte : temp) {
                byte = kSboxes.sub[byte];
            }
        }
        for (usize j = 0; j < 4; ++j) {
            words[i][j] = static_cast<u8>(words[i - 8][j] ^ temp[j]);
        }
    }
    return words;
}

void add_round_key(Block& state, const ExpandedKey& words, usize round) noexcept {
    for (usize column = 0; column < 4; ++column) {
        for (usize row = 0; row < 4; ++row) {
            state[column * 4 + row] = static_cast<u8>(state[column * 4 + row] ^
                                                      words[round * 4 + column][row]);
        }
    }
}

void sub_bytes(Block& state) noexcept {
    for (u8& byte : state) {
        byte = kSboxes.sub[byte];
    }
}
void inv_sub_bytes(Block& state) noexcept {
    for (u8& byte : state) {
        byte = kSboxes.inv_sub[byte];
    }
}

// State index is column * 4 + row; row r rotates left by r columns.
void shift_rows(Block& state) noexcept {
    const Block before = state;
    for (usize row = 0; row < 4; ++row) {
        for (usize column = 0; column < 4; ++column) {
            state[column * 4 + row] = before[((column + row) % 4) * 4 + row];
        }
    }
}
void inv_shift_rows(Block& state) noexcept {
    const Block before = state;
    for (usize row = 0; row < 4; ++row) {
        for (usize column = 0; column < 4; ++column) {
            state[column * 4 + row] = before[((column + 4 - row) % 4) * 4 + row];
        }
    }
}

void mix_columns(Block& state) noexcept {
    for (usize column = 0; column < 4; ++column) {
        u8* const bytes = &state[column * 4];
        const u8 a0 = bytes[0];
        const u8 a1 = bytes[1];
        const u8 a2 = bytes[2];
        const u8 a3 = bytes[3];
        const u8 x0 = gf_xtime(a0);
        const u8 x1 = gf_xtime(a1);
        const u8 x2 = gf_xtime(a2);
        const u8 x3 = gf_xtime(a3);
        bytes[0] = static_cast<u8>(x0 ^ (x1 ^ a1) ^ a2 ^ a3);
        bytes[1] = static_cast<u8>(a0 ^ x1 ^ (x2 ^ a2) ^ a3);
        bytes[2] = static_cast<u8>(a0 ^ a1 ^ x2 ^ (x3 ^ a3));
        bytes[3] = static_cast<u8>((x0 ^ a0) ^ a1 ^ a2 ^ x3);
    }
}

void inv_mix_columns(Block& state) noexcept {
    for (usize column = 0; column < 4; ++column) {
        u8* const bytes = &state[column * 4];
        const u8 a0 = bytes[0];
        const u8 a1 = bytes[1];
        const u8 a2 = bytes[2];
        const u8 a3 = bytes[3];
        bytes[0] = gf_mul(a0, 0x0e) ^ gf_mul(a1, 0x0b) ^ gf_mul(a2, 0x0d) ^ gf_mul(a3, 0x09);
        bytes[1] = gf_mul(a0, 0x09) ^ gf_mul(a1, 0x0e) ^ gf_mul(a2, 0x0b) ^ gf_mul(a3, 0x0d);
        bytes[2] = gf_mul(a0, 0x0d) ^ gf_mul(a1, 0x09) ^ gf_mul(a2, 0x0e) ^ gf_mul(a3, 0x0b);
        bytes[3] = gf_mul(a0, 0x0b) ^ gf_mul(a1, 0x0d) ^ gf_mul(a2, 0x09) ^ gf_mul(a3, 0x0e);
    }
}

void encrypt_block_expanded(const ExpandedKey& words, const Block& input, Block& output) noexcept {
    Block state = input;
    add_round_key(state, words, 0);
    for (usize round = 1; round < kRounds; ++round) {
        sub_bytes(state);
        shift_rows(state);
        mix_columns(state);
        add_round_key(state, words, round);
    }
    sub_bytes(state);
    shift_rows(state);
    add_round_key(state, words, kRounds);
    output = state;
}

void decrypt_block_expanded(const ExpandedKey& words, const Block& input, Block& output) noexcept {
    Block state = input;
    add_round_key(state, words, kRounds);
    for (usize round = kRounds; round-- > 1;) {
        inv_shift_rows(state);
        inv_sub_bytes(state);
        add_round_key(state, words, round);
        inv_mix_columns(state);
    }
    inv_shift_rows(state);
    inv_sub_bytes(state);
    add_round_key(state, words, 0);
    output = state;
}

// Full 128-bit big-endian counter increment (standalone CTR advance).
void increment_counter128(Block& counter) noexcept {
    for (usize index = kBlockSize; index-- > 0;) {
        if (++counter[index] != 0) {
            break;
        }
    }
}

// Low 32 bits big-endian increment (GCM GCTR advance).
void increment_counter32(Block& counter) noexcept {
    u32 value = (static_cast<u32>(counter[12]) << 24) | (static_cast<u32>(counter[13]) << 16) |
                (static_cast<u32>(counter[14]) << 8) | static_cast<u32>(counter[15]);
    ++value;
    counter[12] = static_cast<u8>(value >> 24);
    counter[13] = static_cast<u8>(value >> 16);
    counter[14] = static_cast<u8>(value >> 8);
    counter[15] = static_cast<u8>(value);
}

// Keystream XOR: encrypt the counter, XOR, advance. The caller picks
// the increment policy (full 128-bit for CTR, low 32-bit for GCM).
template <typename Increment>
void ctr_xor(const ExpandedKey& words, u8* data, usize num_bytes, Block counter,
             Increment increment) noexcept {
    usize offset = 0;
    while (offset < num_bytes) {
        Block stream{};
        encrypt_block_expanded(words, counter, stream);
        increment(counter);
        const usize chunk = (num_bytes - offset < kBlockSize) ? (num_bytes - offset) : kBlockSize;
        for (usize index = 0; index < chunk; ++index) {
            data[offset + index] = static_cast<u8>(data[offset + index] ^ stream[index]);
        }
        offset += chunk;
    }
}

// GF(2^128) multiply for GHASH: x * y with the GCM polynomial
// (reduction constant 0xE1 in the top byte after the right shift).
[[nodiscard]] Block gf128_mul(const Block& x, const Block& y) noexcept {
    Block product{};
    Block multiplicand = y;
    for (usize bit = 0; bit < 128; ++bit) {
        const bool take = ((x[bit / 8] >> (7u - (bit % 8))) & 1u) != 0;
        if (take) {
            for (usize index = 0; index < kBlockSize; ++index) {
                product[index] = static_cast<u8>(product[index] ^ multiplicand[index]);
            }
        }
        const bool reduce = (multiplicand[kBlockSize - 1] & 1u) != 0;
        for (usize index = kBlockSize - 1; index > 0; --index) {
            multiplicand[index] = static_cast<u8>((multiplicand[index] >> 1) |
                                                  (multiplicand[index - 1] << 7));
        }
        multiplicand[0] = static_cast<u8>(multiplicand[0] >> 1);
        if (reduce) {
            multiplicand[0] = static_cast<u8>(multiplicand[0] ^ 0xe1u);
        }
    }
    return product;
}

// Folds data blocks (the final one zero-padded) into the running
// GHASH accumulator: Y <- (Y ^ block) * H per block.
void ghash_accumulate(Block& accumulator, const Block& hash_subkey, const u8* data,
                      usize num_bytes) noexcept {
    for (usize offset = 0; offset < num_bytes; offset += kBlockSize) {
        const usize chunk =
            (num_bytes - offset < kBlockSize) ? (num_bytes - offset) : kBlockSize;
        for (usize index = 0; index < chunk; ++index) {
            accumulator[index] = static_cast<u8>(accumulator[index] ^ data[offset + index]);
        }
        accumulator = gf128_mul(accumulator, hash_subkey);
    }
}

// Pre-counter block J0: IV || 0x00000001 for 96-bit IVs, otherwise
// GHASH_H(IV || pad || 0^64 || [len(IV) in bits]_64).
[[nodiscard]] Block derive_pre_counter(const Block& hash_subkey, const u8* iv,
                                       usize iv_num_bytes) noexcept {
    Block pre_counter{};
    if (iv_num_bytes == kGcmIvSize) {
        for (usize index = 0; index < kGcmIvSize; ++index) {
            pre_counter[index] = iv[index];
        }
        pre_counter[kBlockSize - 1] = 1;
        return pre_counter;
    }
    Block accumulator{};
    ghash_accumulate(accumulator, hash_subkey, iv, iv_num_bytes);
    Block length_block{};
    const u64 iv_bits = static_cast<u64>(iv_num_bytes) * 8u;
    for (usize index = 0; index < 8; ++index) {
        length_block[kBlockSize - 1 - index] = static_cast<u8>(iv_bits >> (8u * index));
    }
    ghash_accumulate(accumulator, hash_subkey, length_block.data(), kBlockSize);
    return accumulator;
}

[[nodiscard]] Block compute_gcm_tag(const ExpandedKey& words, const Block& hash_subkey,
                                    const Block& pre_counter, const u8* aad,
                                    usize aad_num_bytes, const u8* ciphertext,
                                    usize cipher_num_bytes) noexcept {
    Block accumulator{};
    ghash_accumulate(accumulator, hash_subkey, aad, aad_num_bytes);
    ghash_accumulate(accumulator, hash_subkey, ciphertext, cipher_num_bytes);
    Block length_block{};
    const u64 aad_bits = static_cast<u64>(aad_num_bytes) * 8u;
    const u64 cipher_bits = static_cast<u64>(cipher_num_bytes) * 8u;
    for (usize index = 0; index < 8; ++index) {
        length_block[7 - index] = static_cast<u8>(aad_bits >> (8u * index));
        length_block[kBlockSize - 1 - index] = static_cast<u8>(cipher_bits >> (8u * index));
    }
    ghash_accumulate(accumulator, hash_subkey, length_block.data(), kBlockSize);
    Block mask{};
    encrypt_block_expanded(words, pre_counter, mask);
    for (usize index = 0; index < kBlockSize; ++index) {
        accumulator[index] = static_cast<u8>(accumulator[index] ^ mask[index]);
    }
    return accumulator;
}

[[nodiscard]] bool constant_time_equal(const u8* lhs, const u8* rhs, usize num_bytes) noexcept {
    u8 difference = 0;
    for (usize index = 0; index < num_bytes; ++index) {
        difference = static_cast<u8>(difference | (lhs[index] ^ rhs[index]));
    }
    return difference == 0;
}

[[nodiscard]] bool gcm_arguments_ok(const u8* data, usize num_bytes, const u8* iv,
                                    usize iv_num_bytes, const u8* tag, usize tag_num_bytes,
                                    const u8* aad, usize aad_num_bytes) noexcept {
    if (num_bytes > 0 && data == nullptr) {
        return false;
    }
    if (iv_num_bytes > 0 && iv == nullptr) {
        return false;
    }
    if (aad_num_bytes > 0 && aad == nullptr) {
        return false;
    }
    if (tag_num_bytes == 0 || tag == nullptr) {
        return false;
    }
    return true;
}

} // namespace

bool encrypt_block(const Key& key, const Block& input, Block& output) noexcept {
    encrypt_block_expanded(expand_key(key), input, output);
    return true;
}

bool decrypt_block(const Key& key, const Block& input, Block& output) noexcept {
    decrypt_block_expanded(expand_key(key), input, output);
    return true;
}

bool encrypt_ecb(u8* data, usize num_bytes, const Key& key) noexcept {
    if (!key.valid() || (num_bytes % kBlockSize) != 0 || (num_bytes > 0 && data == nullptr)) {
        return false;
    }
    const ExpandedKey words = expand_key(key);
    for (usize offset = 0; offset < num_bytes; offset += kBlockSize) {
        Block block{};
        for (usize index = 0; index < kBlockSize; ++index) {
            block[index] = data[offset + index];
        }
        encrypt_block_expanded(words, block, block);
        for (usize index = 0; index < kBlockSize; ++index) {
            data[offset + index] = block[index];
        }
    }
    return true;
}

bool decrypt_ecb(u8* data, usize num_bytes, const Key& key) noexcept {
    if (!key.valid() || (num_bytes % kBlockSize) != 0 || (num_bytes > 0 && data == nullptr)) {
        return false;
    }
    const ExpandedKey words = expand_key(key);
    for (usize offset = 0; offset < num_bytes; offset += kBlockSize) {
        Block block{};
        for (usize index = 0; index < kBlockSize; ++index) {
            block[index] = data[offset + index];
        }
        decrypt_block_expanded(words, block, block);
        for (usize index = 0; index < kBlockSize; ++index) {
            data[offset + index] = block[index];
        }
    }
    return true;
}

bool ctr_crypt(u8* data, usize num_bytes, const Key& key, const Block& initial_counter) noexcept {
    if (num_bytes > 0 && data == nullptr) {
        return false;
    }
    ctr_xor(expand_key(key), data, num_bytes, initial_counter, &increment_counter128);
    return true;
}

bool gcm_encrypt(u8* data, usize num_bytes, const Key& key, const u8* iv, usize iv_num_bytes,
                 u8* out_tag, usize out_tag_num_bytes, const u8* aad,
                 usize aad_num_bytes) noexcept {
    if (!gcm_arguments_ok(data, num_bytes, iv, iv_num_bytes, out_tag, out_tag_num_bytes, aad,
                          aad_num_bytes)) {
        return false;
    }
    const ExpandedKey words = expand_key(key);
    const Block zero{};
    Block hash_subkey{};
    encrypt_block_expanded(words, zero, hash_subkey);
    const Block pre_counter = derive_pre_counter(hash_subkey, iv, iv_num_bytes);
    Block counter = pre_counter;
    increment_counter32(counter);
    ctr_xor(words, data, num_bytes, counter, &increment_counter32);
    const Block tag = compute_gcm_tag(words, hash_subkey, pre_counter, aad, aad_num_bytes, data,
                                      num_bytes);
    const usize copy_length =
        out_tag_num_bytes < kGcmTagSize ? out_tag_num_bytes : kGcmTagSize;
    for (usize index = 0; index < copy_length; ++index) {
        out_tag[index] = tag[index];
    }
    return true;
}

bool gcm_decrypt(u8* data, usize num_bytes, const Key& key, const u8* iv, usize iv_num_bytes,
                 const u8* auth_tag, usize auth_tag_num_bytes, const u8* aad,
                 usize aad_num_bytes) noexcept {
    if (!gcm_arguments_ok(data, num_bytes, iv, iv_num_bytes, auth_tag, auth_tag_num_bytes, aad,
                          aad_num_bytes)) {
        return false;
    }
    const ExpandedKey words = expand_key(key);
    const Block zero{};
    Block hash_subkey{};
    encrypt_block_expanded(words, zero, hash_subkey);
    const Block pre_counter = derive_pre_counter(hash_subkey, iv, iv_num_bytes);
    const Block expected = compute_gcm_tag(words, hash_subkey, pre_counter, aad, aad_num_bytes,
                                           data, num_bytes);
    const usize compare_length =
        auth_tag_num_bytes < kGcmTagSize ? auth_tag_num_bytes : kGcmTagSize;
    if (!constant_time_equal(expected.data(), auth_tag, compare_length)) {
        return false;
    }
    Block counter = pre_counter;
    increment_counter32(counter);
    ctr_xor(words, data, num_bytes, counter, &increment_counter32);
    return true;
}

bool gcm_encrypt_fixed_iv(u8* data, usize num_bytes, const Key& key, const std::array<u8, kGcmIvSize>& iv,
                          u8* out_tag, usize out_tag_num_bytes, const u8* aad,
                          usize aad_num_bytes) noexcept {
    return gcm_encrypt(data, num_bytes, key, iv.data(), kGcmIvSize, out_tag, out_tag_num_bytes,
                       aad, aad_num_bytes);
}

bool gcm_decrypt_fixed_iv(u8* data, usize num_bytes, const Key& key, const std::array<u8, kGcmIvSize>& iv,
                          const u8* auth_tag, usize auth_tag_num_bytes, const u8* aad,
                          usize aad_num_bytes) noexcept {
    return gcm_decrypt(data, num_bytes, key, iv.data(), kGcmIvSize, auth_tag, auth_tag_num_bytes,
                       aad, aad_num_bytes);
}

} // namespace whale::aes

