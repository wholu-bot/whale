#include "whale/asset/Hash.h"
#include "test_framework.h"

#include <array>
#include <cstddef>
#include <span>
#include <vector>

namespace {

using namespace whale;

// Expected digests are FNV-1a 128 (offset basis 0x6c62272e07bb0142_62b821756295c58d,
// prime 2^88 + 0x13B, arithmetic modulo 2^128) computed with an independent
// big-integer oracle, not by running whale::asset::Hasher. The header documents
// this construction as the portable on-disk hash, so these vectors pin both the
// algorithm and the little-endian byte order of the integer updates: asset IDs,
// source stamps and manifest digests must not change silently.
asset::Hash128 expected(u64 hi, u64 lo) {
    return asset::Hash128{hi, lo};
}

asset::Hash128 hash_of_u32(u32 value) {
    asset::Hasher hasher;
    hasher.update_u32(value);
    return hasher.finish();
}

asset::Hash128 hash_of_u64(u64 value) {
    asset::Hasher hasher;
    hasher.update_u64(value);
    return hasher.finish();
}

asset::Hash128 hash_of_hash(const asset::Hash128& value) {
    asset::Hasher hasher;
    hasher.update_hash(value);
    return hasher.finish();
}

std::array<u8, 4> le32(u32 value) {
    return std::array<u8, 4>{
        static_cast<u8>(value),
        static_cast<u8>(value >> 8),
        static_cast<u8>(value >> 16),
        static_cast<u8>(value >> 24),
    };
}

std::array<u8, 8> le64(u64 value) {
    std::array<u8, 8> bytes{};
    for (usize index = 0; index < bytes.size(); ++index) {
        bytes[index] = static_cast<u8>(value >> (index * 8));
    }
    return bytes;
}

} // namespace

TEST_CASE(asset_hash_empty_is_the_fnv_offset_basis) {
    const asset::Hasher hasher;
    const asset::Hash128 empty = hasher.finish();
    CHECK(empty == expected(0x6c62272e07bb0142ULL, 0x62b821756295c58dULL));
    CHECK(empty.hex() == "6c62272e07bb014262b821756295c58d");
    // finish() is const and repeatable: peeking must not advance the state.
    CHECK(hasher.finish() == empty);
}

TEST_CASE(asset_hash_update_u32_matches_fnv1a128_vectors) {
    CHECK(hash_of_u32(0u) == expected(0x66ad387c16757277ULL, 0xb806e89d2e80f03dULL));
    CHECK(hash_of_u32(1u) == expected(0x66a5c4c70a757277ULL, 0xb806e89ae3a8feccULL));
    CHECK(hash_of_u32(0xDEADBEEFu) == expected(0x656ad654e8757277ULL, 0xb806e839cfda7b93ULL));
    CHECK(hash_of_u32(0xFFFFFFFFu) == expected(0x65e60e0ee0757277ULL, 0xb806e8601f8e48c9ULL));
    CHECK(hash_of_u32(1u).hex() == "66a5c4c70a757277b806e89ae3a8fecc");

    // Zero bytes are still fed through the multiply, so they change the digest.
    CHECK(hash_of_u32(0u) != asset::Hasher{}.finish());
    CHECK(hash_of_u32(1u) != hash_of_u32(2u));
    // The byte position of a set bit matters, not only the value's popcount.
    CHECK(hash_of_u32(0x00000001u) != hash_of_u32(0x01000000u));
}

TEST_CASE(asset_hash_update_u32_is_a_little_endian_byte_update) {
    const u32 value = 0x01020304u;
    const std::array<u8, 4> little = le32(value);
    const std::array<u8, 4> big{0x01, 0x02, 0x03, 0x04};

    CHECK(hash_of_u32(value) == asset::hash128(std::span<const u8>(little)));
    CHECK(hash_of_u32(value) == expected(0x668f5c0c72757277ULL, 0xb806e893fd8d6b1dULL));
    // Big-endian feeding is a different digest; a byte-order flip must fail here.
    CHECK(hash_of_u32(value) != asset::hash128(std::span<const u8>(big)));

    // Feeding the same bytes one at a time lands on the same digest.
    asset::Hasher byte_by_byte;
    for (const u8 byte : little) {
        const std::array<u8, 1> single{byte};
        byte_by_byte.update(std::span<const u8>(single));
    }
    CHECK(byte_by_byte.finish() == hash_of_u32(value));

    // Sequences keep their order and match the concatenated byte stream.
    asset::Hasher forward;
    forward.update_u32(1u);
    forward.update_u32(2u);
    CHECK(forward.finish() == expected(0x59c67af504659956ULL, 0xa33c86e2207a66eeULL));

    asset::Hasher reversed;
    reversed.update_u32(2u);
    reversed.update_u32(1u);
    CHECK(reversed.finish() == expected(0x241bab1ba8659966ULL, 0x6700815d8a7e6e3eULL));
    CHECK(reversed.finish() != forward.finish());

    std::vector<u8> concatenated;
    for (const u32 word : {1u, 2u}) {
        const std::array<u8, 4> bytes = le32(word);
        concatenated.insert(concatenated.end(), bytes.begin(), bytes.end());
    }
    CHECK(forward.finish() == asset::hash128(std::span<const u8>(concatenated)));
}

TEST_CASE(asset_hash_update_u64_matches_fnv1a128_vectors) {
    CHECK(hash_of_u64(0ULL) == expected(0x9d30c1f78465995bULL, 0xe47dda5e4e4e77edULL));
    CHECK(hash_of_u64(1ULL) == expected(0x59b7938aec659956ULL, 0xa33c86dd8aca840cULL));
    CHECK(hash_of_u64(0x0123456789ABCDEFULL) ==
          expected(0x0619098f38659878ULL, 0xf047fc4523abfdfdULL));
    CHECK(hash_of_u64(0xFFFFFFFFFFFFFFFFULL) ==
          expected(0x1f1206bf386598cfULL, 0xecc541ed53713e45ULL));
    CHECK(hash_of_u64(0x89ABCDEF01234567ULL) ==
          expected(0x35fe2bde18659b43ULL, 0x7aab6515166ac5bdULL));

    CHECK(hash_of_u64(0ULL) != asset::Hasher{}.finish());
    // Eight bytes are not four: the u64 zero differs from the u32 zero.
    CHECK(hash_of_u64(0ULL) != hash_of_u32(0u));
}

TEST_CASE(asset_hash_update_u64_is_two_little_endian_u32_updates) {
    const u64 values[] = {0ULL, 1ULL, 0x0123456789ABCDEFULL, 0x89ABCDEF01234567ULL,
                          0xFFFFFFFFFFFFFFFFULL, 0x0102030405060708ULL};
    for (const u64 value : values) {
        asset::Hasher split;
        split.update_u32(static_cast<u32>(value));
        split.update_u32(static_cast<u32>(value >> 32));
        CHECK(split.finish() == hash_of_u64(value));

        const std::array<u8, 8> little = le64(value);
        CHECK(asset::hash128(std::span<const u8>(little)) == hash_of_u64(value));
    }

    // Pin the byte order with an asymmetric value, against both the independent
    // vector and the big-endian byte stream.
    const u64 value = 0x0102030405060708ULL;
    CHECK(hash_of_u64(value) == expected(0x2a4ea0c77c659931ULL, 0xbca31da17c0fe02dULL));
    const std::array<u8, 8> big{0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08};
    CHECK(hash_of_u64(value) != asset::hash128(std::span<const u8>(big)));

    // finish() in the middle is a peek, not a reset or a commit.
    asset::Hasher peeked;
    peeked.update_u64(1ULL);
    CHECK(peeked.finish() == hash_of_u64(1ULL));
    peeked.update_u32(2u);
    asset::Hasher straight;
    straight.update_u64(1ULL);
    straight.update_u32(2u);
    CHECK(peeked.finish() == straight.finish());
    CHECK(straight.finish() == expected(0x70202948bf9ee376ULL, 0x6c7139cfdd77782eULL));
}

TEST_CASE(asset_hash_update_hash_matches_fnv1a128_vectors) {
    CHECK(hash_of_hash(expected(0ULL, 0ULL)) ==
          expected(0xf1f90b7bf705b5efULL, 0x1517163834145e4dULL));
    CHECK(hash_of_hash(expected(1ULL, 2ULL)) ==
          expected(0x3fe294c76df524c9ULL, 0xd3edacad74815a4eULL));
    CHECK(hash_of_hash(expected(0x6c62272e07bb0142ULL, 0x62b821756295c58dULL)) ==
          expected(0xbb5d23b6324fc4a7ULL, 0x4a54f190bcb4db2eULL));

    // Even the all-zero hash is sixteen bytes of input, not a no-op.
    CHECK(hash_of_hash(expected(0ULL, 0ULL)) != asset::Hasher{}.finish());
}

TEST_CASE(asset_hash_update_hash_is_hi_then_lo_as_u64_updates) {
    const asset::Hash128 cases[] = {
        expected(0ULL, 0ULL),
        expected(1ULL, 2ULL),
        expected(0x0123456789ABCDEFULL, 0xFEDCBA9876543210ULL),
        expected(0x6c62272e07bb0142ULL, 0x62b821756295c58dULL),
    };
    for (const asset::Hash128& value : cases) {
        asset::Hasher sequential;
        sequential.update_u64(value.hi);
        sequential.update_u64(value.lo);
        CHECK(sequential.finish() == hash_of_hash(value));

        std::array<u8, 16> bytes{};
        const std::array<u8, 8> hi = le64(value.hi);
        const std::array<u8, 8> lo = le64(value.lo);
        for (usize index = 0; index < hi.size(); ++index) {
            bytes[index] = hi[index];
            bytes[index + 8] = lo[index];
        }
        CHECK(asset::hash128(std::span<const u8>(bytes)) == hash_of_hash(value));
    }

    // High word first: swapping the words is a different input stream.
    CHECK(hash_of_hash(expected(1ULL, 2ULL)) != hash_of_hash(expected(2ULL, 1ULL)));
    CHECK(hash_of_hash(expected(1ULL, 2ULL)) != hash_of_u64(1ULL));
    CHECK(hash_of_hash(expected(1ULL, 2ULL)) != hash_of_u64(2ULL));

    // Position in a longer stream matters: prefix bytes come first.
    asset::Hasher prefixed;
    prefixed.update(std::span<const u8>(std::array<u8, 1>{u8{'x'}}));
    prefixed.update_hash(expected(1ULL, 2ULL));
    CHECK(prefixed.finish() == expected(0xd3d935614009a44cULL, 0x981f3e8588765734ULL));

    asset::Hasher suffixed;
    suffixed.update_hash(expected(1ULL, 2ULL));
    suffixed.update(std::span<const u8>(std::array<u8, 1>{u8{'x'}}));
    CHECK(suffixed.finish() == expected(0x494192be82a44457ULL, 0xc573796e5b2a0072ULL));
    CHECK(suffixed.finish() != prefixed.finish());

    // hash_combine is exactly this sequence applied to basis then value.
    const asset::Hash128 basis = expected(1ULL, 2ULL);
    const asset::Hash128 value = expected(3ULL, 4ULL);
    asset::Hasher combined;
    combined.update_hash(basis);
    combined.update_hash(value);
    CHECK(asset::hash_combine(basis, value) == combined.finish());
}
