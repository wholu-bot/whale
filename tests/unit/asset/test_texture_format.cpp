#include "whale/asset/CookedTexture.h"
#include "test_framework.h"

#include <cstring>
#include <limits>

namespace {

using namespace whale;

// Oracle for the format table, taken from the format definitions rather than
// from texture_format_info itself:
//   * RGBA8 is one uncompressed 4-byte texel (CookedTexture.h documents the
//     row pitch as width * 4 for RGBA8, and CookedTextureHeader defaults to a
//     1x1 block of 4 bytes for the default Rgba8 format).
//   * BC7 and BC5 are 4x4 blocks of 16 bytes: the cooker encoders size their
//     output as blocks_x * blocks_y * 16 for both, and BC5 is two BC4 halves
//     of 8 bytes (CookedTexture.h: "BC4 red + BC4 green").
//   * ASTC blocks are always 16 bytes whatever the footprint (the cooker
//     sizes ASTC output as blocks * 16 with a 4x4 or 6x6 footprint, and
//     VirtualTexture.h states both page codecs use 4x4 blocks of 16 bytes).
// The enum numeric values are the on-disk vocabulary (CookedTextureHeader
// stores the format as u32, and .kvtex mirrors Bc7 = 2 and Astc4x4 = 4), so
// they are pinned alongside the layout.
struct ExpectedFormat {
    asset::TextureFormat format;
    u32 block_width;
    u32 block_height;
    u32 bytes_per_block;
    bool block_compressed;
    const char* name;
};

constexpr ExpectedFormat kExpectedFormats[] = {
    {asset::TextureFormat::Rgba8, 1, 1, 4, false, "rgba8"},
    {asset::TextureFormat::Bc7, 4, 4, 16, true, "bc7"},
    {asset::TextureFormat::Bc5, 4, 4, 16, true, "bc5"},
    {asset::TextureFormat::Astc4x4, 4, 4, 16, true, "astc4x4"},
    {asset::TextureFormat::Astc6x6, 6, 6, 16, true, "astc6x6"},
};

asset::TextureFormat format_from_raw(u32 raw) {
    return static_cast<asset::TextureFormat>(raw);
}

bool name_equals(const char* actual, const char* expected) {
    return actual != nullptr && std::strcmp(actual, expected) == 0;
}

} // namespace

TEST_CASE(texture_format_is_valid_accepts_exactly_the_five_enumerators) {
    // The enumerators, in on-disk order: renumbering one would silently
    // reinterpret every cooked texture ever written.
    CHECK(static_cast<u32>(asset::TextureFormat::Rgba8) == 1u);
    CHECK(static_cast<u32>(asset::TextureFormat::Bc7) == 2u);
    CHECK(static_cast<u32>(asset::TextureFormat::Bc5) == 3u);
    CHECK(static_cast<u32>(asset::TextureFormat::Astc4x4) == 4u);
    CHECK(static_cast<u32>(asset::TextureFormat::Astc6x6) == 5u);

    for (const ExpectedFormat& expected : kExpectedFormats) {
        CHECK(asset::texture_format_is_valid(expected.format));
    }

    // Sweep the neighbourhood of the valid band plus the extremes: validity
    // must be exactly 1..5, with no hole and no trailing accepted value.
    const u32 raw_values[] = {0u, 1u, 2u, 3u, 4u, 5u, 6u, 7u, 8u, 16u, 255u, 0x80000000u,
                              std::numeric_limits<u32>::max()};
    for (const u32 raw : raw_values) {
        const bool expected_valid = raw >= 1u && raw <= 5u;
        CHECK(asset::texture_format_is_valid(format_from_raw(raw)) == expected_valid);
        // The two entry points must agree: a valid format never reports the
        // "invalid" fallback name, and an invalid one always does. Encoders
        // and parsers gate on is_valid and then trust info, so a disagreement
        // here would let a bogus format through with a real layout (or a
        // real format through with the fallback layout).
        CHECK(name_equals(asset::texture_format_info(format_from_raw(raw)).name, "invalid") ==
              !expected_valid);
    }
}

TEST_CASE(texture_format_info_matches_the_block_layout_table) {
    for (const ExpectedFormat& expected : kExpectedFormats) {
        const asset::TextureFormatInfo info = asset::texture_format_info(expected.format);
        CHECK(info.block_width == expected.block_width);
        CHECK(info.block_height == expected.block_height);
        CHECK(info.bytes_per_block == expected.bytes_per_block);
        CHECK(info.block_compressed == expected.block_compressed);
        CHECK(name_equals(info.name, expected.name));
        CHECK(name_equals(asset::texture_format_name(expected.format), expected.name));

        // Invariants of the table itself: compressed formats here are
        // square-footprint 16-byte blocks, the one uncompressed format is a
        // single 4-byte texel. A half-edited row (e.g. Astc6x6 keeping a
        // 4x4 footprint or BC5 shrinking to one BC4 half) breaks these.
        CHECK(info.block_compressed == (info.block_width > 1u));
        CHECK(info.block_width == info.block_height);
        if (info.block_compressed) {
            CHECK(info.bytes_per_block == 16u);
        } else {
            CHECK(info.bytes_per_block == 4u);
            CHECK(info.block_width == 1u && info.block_height == 1u);
        }

        // The layout the reader validates against (CookedTextureHeader block
        // fields vs texture_format_info) and the byte counts the encoder
        // writes must agree with the same oracle: one block costs exactly
        // bytes_per_block, and partial edge blocks still cost a whole block.
        u64 size = 0;
        REQUIRE(asset::texture_mip_size(expected.format, expected.block_width,
                                        expected.block_height, size));
        CHECK(size == expected.bytes_per_block);
        REQUIRE(asset::texture_mip_size(expected.format, 2u * expected.block_width,
                                        3u * expected.block_height, size));
        CHECK(size == 6ull * expected.bytes_per_block);
        CHECK(asset::texture_row_pitch(expected.format, expected.block_width) ==
              expected.bytes_per_block);
        CHECK(asset::texture_row_pitch(expected.format, expected.block_width + 1u) ==
              (expected.block_compressed ? 2ull * expected.bytes_per_block
                                         : static_cast<u64>(expected.block_width + 1u) *
                                               expected.bytes_per_block));
    }

    // Names are the strings logs and tools print; two formats sharing one
    // would make diagnostics lie, so require them pairwise distinct.
    for (usize left = 0; left < sizeof(kExpectedFormats) / sizeof(kExpectedFormats[0]); ++left) {
        CHECK(kExpectedFormats[left].name[0] != '\0');
        for (usize right = left + 1; right < sizeof(kExpectedFormats) / sizeof(kExpectedFormats[0]);
             ++right) {
            CHECK(std::strcmp(kExpectedFormats[left].name, kExpectedFormats[right].name) != 0);
        }
    }

    // The default header describes the default format: Rgba8 at 1x1/4 bytes.
    // parse_cooked_texture rejects a file whose header block layout disagrees
    // with texture_format_info, so the defaults must match the Rgba8 row.
    const asset::CookedTextureHeader header;
    const asset::TextureFormatInfo rgba8 = asset::texture_format_info(asset::TextureFormat::Rgba8);
    CHECK(header.format == static_cast<u32>(asset::TextureFormat::Rgba8));
    CHECK(header.block_width == rgba8.block_width);
    CHECK(header.block_height == rgba8.block_height);
    CHECK(header.bytes_per_block == rgba8.bytes_per_block);
}

TEST_CASE(texture_format_info_fallback_for_out_of_domain_values) {
    // Out-of-domain formats get the defensive fallback layout: the
    // uncompressed 1x1/4-byte shape under the name "invalid". Callers are
    // expected to gate on texture_format_is_valid first (encode and parse
    // both do); this pins the fallback so changing it is a conscious act,
    // because row-pitch math on an unchecked format lands here.
    const u32 raw_values[] = {0u, 6u, 7u, 255u, std::numeric_limits<u32>::max()};
    const asset::TextureFormatInfo rgba8 = asset::texture_format_info(asset::TextureFormat::Rgba8);
    for (const u32 raw : raw_values) {
        const asset::TextureFormat format = format_from_raw(raw);
        CHECK(!asset::texture_format_is_valid(format));

        const asset::TextureFormatInfo info = asset::texture_format_info(format);
        CHECK(info.block_width == 1u);
        CHECK(info.block_height == 1u);
        CHECK(info.bytes_per_block == 4u);
        CHECK(!info.block_compressed);
        CHECK(name_equals(info.name, "invalid"));
        CHECK(name_equals(asset::texture_format_name(format), "invalid"));
        // Same defensive shape as Rgba8, differing only in the name.
        CHECK(info.block_width == rgba8.block_width);
        CHECK(info.block_height == rgba8.block_height);
        CHECK(info.bytes_per_block == rgba8.bytes_per_block);
        CHECK(info.block_compressed == rgba8.block_compressed);

        // The consumer that trusts is_valid: an invalid format has no mip
        // size, and the out parameter is reset rather than left stale.
        u64 size = 12345ull;
        CHECK(!asset::texture_mip_size(format, 8u, 8u, size));
        CHECK(size == 0ull);
    }
}
