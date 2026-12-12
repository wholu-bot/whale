#include "whale/asset/CookedTexture.h"
#include "whale/asset/Manifest.h"
#include "whale/asset/Pak.h"
#include "whale/asset/VirtualTexture.h"
#include "test_framework.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace {

using namespace whale;

asset::CookedTexture make_compressed_texture(u32 width, u32 height, asset::TextureFormat format) {
    asset::CookedTexture texture;
    texture.format = format;
    texture.width = width;
    texture.height = height;
    texture.flags = asset::kTextureFlagSrgb;
    texture.alpha_mode = asset::TextureAlphaMode::Opaque;
    const u32 mips = asset::texture_mip_count(width, height);
    u32 seed = 0x12345678u;
    for (u32 level = 0; level < mips; ++level) {
        const u32 mip_width = std::max(1u, width >> level);
        const u32 mip_height = std::max(1u, height >> level);
        asset::CookedTextureMip mip;
        mip.width = mip_width;
        mip.height = mip_height;
        u64 size = 0;
        if (!asset::texture_mip_size(format, mip_width, mip_height, size)) {
            CHECK(false);
            return texture;
        }
        mip.row_pitch = static_cast<u32>(asset::texture_row_pitch(format, mip_width));
        mip.bytes.resize(static_cast<usize>(size));
        for (usize index = 0; index < mip.bytes.size(); ++index) {
            seed = seed * 1664525u + 1013904223u;
            mip.bytes[index] = static_cast<u8>(seed >> 24);
        }
        texture.mips.push_back(std::move(mip));
    }
    return texture;
}

asset::CookedTexture make_bc7_texture(u32 width, u32 height) {
    return make_compressed_texture(width, height, asset::TextureFormat::Bc7);
}

asset::VtexBuildResult build(u32 width, u32 height) {
    const asset::CookedTexture source = make_bc7_texture(width, height);
    asset::VtexBuildResult result;
    std::string error;
    if (!asset::build_virtual_texture(source, result, &error)) {
        CHECK(false);
    }
    return result;
}

asset::VtexBuildResult build_astc(u32 width, u32 height) {
    const asset::CookedTexture source =
        make_compressed_texture(width, height, asset::TextureFormat::Astc4x4);
    asset::VtexBuildResult result;
    std::string error;
    if (!asset::build_virtual_texture(source, result, &error)) {
        CHECK(false);
    }
    return result;
}

} // namespace

TEST_CASE(vtex_4k_page_table_math) {
    const asset::VtexBuildResult result = build(4096, 4096);
    const asset::VirtualTextureAsset& asset = result.asset;
    REQUIRE(asset.valid());
    CHECK(asset.mip_count == 13u);
    CHECK(asset.tail_mip == 6u);
    CHECK(asset.page_count == 1366u);
    CHECK(asset.virtual_page_count == 1372u);
    CHECK(asset.max_pages_x == 32u);
    CHECK(asset.max_pages_y == 32u);
    CHECK(asset.pages.size() == 1366u);
    CHECK(asset.page_table.size() == 1372u);

    const u32 expected_pages[] = {1024, 256, 64, 16, 4, 1};
    for (u32 mip = 0; mip < 6; ++mip) {
        CHECK(asset.mips[mip].pages_x * asset.mips[mip].pages_y == expected_pages[mip]);
        CHECK(asset.mips[mip].tail == false);
    }
    for (u32 mip = 6; mip < 13; ++mip) {
        CHECK(asset.mips[mip].tail == true);
        CHECK(asset.page_table[asset.page_table_index(mip, 0, 0)] == 1365u);
    }
    // The tail packs the largest level first at the page origin; the 1x1 level
    // wraps into the row below it.
    CHECK(asset.mips[6].tail_x == 0u);
    CHECK(asset.mips[6].tail_y == 0u);
    CHECK(asset.mips[12].tail_x == 0u);
    CHECK(asset.mips[12].tail_y == 16u * 4u); // stored in texels
    CHECK(asset.page_table[asset.page_table_index(0, 31, 31)] == 1023u);
    CHECK(asset.page_table[asset.page_table_index(5, 0, 0)] == 1364u);
    CHECK(result.bytes.size() == asset.data.size());
}

TEST_CASE(vtex_cook_is_deterministic_and_round_trips) {
    asset::CookedTexture source = make_bc7_texture(512, 512);
    asset::VtexBuildResult first;
    asset::VtexBuildResult second;
    std::string error;
    REQUIRE(asset::build_virtual_texture(source, first, &error));
    REQUIRE(asset::build_virtual_texture(source, second, &error));
    CHECK(first.bytes == second.bytes);

    asset::VirtualTextureAsset parsed;
    REQUIRE(asset::parse_virtual_texture(first.bytes, parsed, &error));
    CHECK(parsed.width == 512u);
    CHECK(parsed.height == 512u);
    CHECK(parsed.page_count == first.asset.page_count);
    CHECK(parsed.page_table == first.asset.page_table);
    CHECK(parsed.data == first.bytes);
    CHECK(parsed.page_bytes(0).size() == asset::kVtexPageBytes);

    std::vector<u8> corrupt = first.bytes;
    corrupt[corrupt.size() / 2] ^= 0x40;
    CHECK(!asset::parse_virtual_texture(corrupt, parsed, &error));
    corrupt = first.bytes;
    corrupt.resize(first.bytes.size() - 1);
    CHECK(!asset::parse_virtual_texture(corrupt, parsed, &error));
    corrupt = first.bytes;
    corrupt[asset::kVtexHeaderSize + 8] ^= 0x01; // mip table, protected by the manifest hash
    CHECK(!asset::parse_virtual_texture(corrupt, parsed, &error));
}

TEST_CASE(vtex_pak_round_trip) {
    const asset::VtexBuildResult built = build(256, 256);
    asset::PakBuildEntry entry;
    entry.path = "vtex/floor.kvtex";
    entry.id = asset::make_asset_id("floor");
    entry.kind = asset::ProductKind::VirtualTexture;
    entry.sub = 0;
    entry.bytes = built.bytes;
    std::string error;
    const asset::PakBuildResult pak =
        asset::build_pak(std::span<const asset::PakBuildEntry>(&entry, 1), {}, &error);
    REQUIRE(!pak.bytes.empty());

    asset::PakReader reader;
    REQUIRE(reader.open(pak.bytes, &error));
    const asset::PakEntry* found =
        reader.find(asset::make_asset_id("floor"), asset::ProductKind::VirtualTexture, 0);
    REQUIRE(found != nullptr);
    std::vector<u8> bytes;
    REQUIRE(reader.read(*found, bytes, &error));
    CHECK(bytes == built.bytes);
    asset::VirtualTextureAsset parsed;
    REQUIRE(asset::parse_virtual_texture(bytes, parsed, &error));
    CHECK(parsed.page_table == built.asset.page_table);
}

TEST_CASE(vtex_residency_mip_fallback) {
    const asset::VtexBuildResult built = build(512, 512);
    asset::VtexResidency residency;
    asset::VtexResidencyConfig config;
    config.atlas_slots = 4;
    config.budget_bytes = 4ull * asset::kVtexPageBytes;
    std::string error;
    REQUIRE(residency.create(built.asset, config, &error));

    // Start with only the packed tail resident.
    const u32 tail_index = built.asset.page_table_index(built.asset.tail_mip, 0, 0);
    REQUIRE(residency.ingest_feedback(std::span<const u32>(&tail_index, 1), 0) == 1u);
    std::vector<asset::VtexUpload> uploads;
    REQUIRE(residency.schedule(0, uploads));
    REQUIRE(uploads.size() == 1u);

    asset::VtexPageTableEntry entry;
    REQUIRE(residency.resolve(built.asset.page_table_index(0, 0, 0), entry));
    CHECK((entry.flags & asset::kVtexEntryValid) != 0);
    CHECK((entry.flags & asset::kVtexEntryDirect) == 0);
    CHECK(entry.source_mip == built.asset.tail_mip);
    const u32 level_width = built.asset.mips[built.asset.tail_mip].width;
    CHECK(entry.region_x == level_width / 4u);
    CHECK(entry.offset_x == built.asset.mips[built.asset.tail_mip].tail_x);
    CHECK(entry.offset_y == built.asset.mips[built.asset.tail_mip].tail_y);

    // A resident parent page maps a child page into one quarter of its region.
    const u32 parent_index = built.asset.page_table_index(1, 0, 0);
    REQUIRE(residency.ingest_feedback(std::span<const u32>(&parent_index, 1), 1) == 1u);
    REQUIRE(residency.schedule(1, uploads));
    REQUIRE(uploads.size() == 1u);
    REQUIRE(residency.resolve(built.asset.page_table_index(0, 1, 1), entry));
    CHECK(entry.source_mip == 1u);
    CHECK(entry.region_x == 64u);
    CHECK(entry.offset_x == 64u);
    CHECK(entry.offset_y == 64u);

    // No resident ancestor: the shader falls back to the .ktex product.
    asset::VtexResidency empty;
    REQUIRE(empty.create(built.asset, config, &error));
    CHECK(!empty.resolve(built.asset.page_table_index(0, 0, 0), entry));
}

TEST_CASE(vtex_residency_byte_budgeted_upload_plan) {
    const asset::VtexBuildResult built = build(512, 512);
    const u32 pages[4] = {
        built.asset.page_table_index(1, 0, 0), built.asset.page_table_index(1, 1, 0),
        built.asset.page_table_index(1, 0, 1), built.asset.page_table_index(1, 1, 1),
    };

    asset::VtexResidencyConfig config;
    config.atlas_slots = 8u;
    config.budget_bytes = 8ull * asset::kVtexPageBytes;
    config.max_uploads_per_frame = 8u;
    config.upload_byte_budget = static_cast<usize>(asset::kVtexPageBytes);

    asset::VtexResidency budgeted;
    std::string error;
    REQUIRE(budgeted.create(built.asset, config, &error));
    REQUIRE(budgeted.ingest_feedback(std::span<const u32>(pages, 4u), 0) == 4u);

    std::vector<asset::VtexUpload> uploads;
    REQUIRE(budgeted.schedule(0, uploads));
    CHECK(uploads.size() == 1u);
    CHECK(budgeted.upload_stats().planned == 1u);
    CHECK(budgeted.upload_stats().planned_bytes == static_cast<usize>(asset::kVtexPageBytes));
    CHECK(budgeted.upload_stats().pending_items == 3u);

    REQUIRE(budgeted.schedule(1, uploads));
    CHECK(uploads.size() == 1u);
    CHECK(budgeted.upload_stats().pending_items == 2u);

    // Default-off path keeps the v1 count-only behavior.
    config.upload_byte_budget = 0u;
    asset::VtexResidency legacy;
    REQUIRE(legacy.create(built.asset, config, &error));
    REQUIRE(legacy.ingest_feedback(std::span<const u32>(pages, 4u), 0) == 4u);
    REQUIRE(legacy.schedule(0, uploads));
    CHECK(uploads.size() == 4u);
    CHECK(legacy.upload_stats().planned == 0u);
}

TEST_CASE(vtex_residency_lru_and_budget) {
    const asset::VtexBuildResult built = build(512, 512);
    asset::VtexResidency residency;
    asset::VtexResidencyConfig config;
    config.atlas_slots = 2;
    config.budget_bytes = 2ull * asset::kVtexPageBytes;
    std::string error;
    REQUIRE(residency.create(built.asset, config, &error));
    CHECK(residency.stats().atlas_slots == 2u);

    const u32 page_a = built.asset.page_table_index(1, 0, 0);
    const u32 page_b = built.asset.page_table_index(1, 1, 0);
    const u32 page_c = built.asset.page_table_index(1, 0, 1);
    std::vector<asset::VtexUpload> uploads;

    REQUIRE(residency.ingest_feedback(std::span<const u32>(&page_a, 1), 0) == 1u);
    REQUIRE(residency.schedule(0, uploads));
    REQUIRE(uploads.size() == 1u);
    REQUIRE(residency.ingest_feedback(std::span<const u32>(&page_b, 1), 1) == 1u);
    REQUIRE(residency.schedule(1, uploads));
    REQUIRE(uploads.size() == 1u);
    CHECK(residency.stats().resident_pages == 2u);

    // Touch A, then request C. B is the least recently used page.
    REQUIRE(residency.ingest_feedback(std::span<const u32>(&page_a, 1), 2) == 1u);
    REQUIRE(residency.ingest_feedback(std::span<const u32>(&page_c, 1), 2) == 1u);
    REQUIRE(residency.schedule(2, uploads));
    REQUIRE(uploads.size() == 1u);
    CHECK(residency.resident(page_a));
    CHECK(!residency.resident(page_b));
    CHECK(residency.resident(page_c));
    CHECK(residency.stats().resident_pages == 2u);
    CHECK(residency.stats().resident_bytes == 2ull * asset::kVtexPageBytes);
    CHECK(residency.stats().evictions == 1u);
    CHECK(residency.stats().resident_bytes <= config.budget_bytes);
}

TEST_CASE(vtex_feedback_dedup_and_budget_cap) {
    const asset::VtexBuildResult built = build(512, 512);
    asset::VtexResidency residency;
    asset::VtexResidencyConfig config;
    config.atlas_slots = 4;
    config.budget_bytes = 2ull * asset::kVtexPageBytes;
    config.max_uploads_per_frame = 1;
    std::string error;
    REQUIRE(residency.create(built.asset, config, &error));
    CHECK(residency.stats().atlas_slots == 2u); // budget caps the requested atlas

    const u32 pages[] = {1, 1, 2, 2, 1};
    CHECK(residency.ingest_feedback(pages, 0) == 2u);
    CHECK(residency.stats().feedback_requests == 5u);
    CHECK(residency.stats().feedback_accepted == 2u);

    std::vector<asset::VtexUpload> uploads;
    REQUIRE(residency.schedule(0, uploads));
    CHECK(uploads.size() == 1u); // max_uploads_per_frame
    REQUIRE(residency.schedule(1, uploads));
    CHECK(uploads.size() == 1u);
    CHECK(residency.stats().resident_pages == 2u);
    // The budget is the hard limit even though more pages were requested.
    REQUIRE(residency.schedule(2, uploads));
    CHECK(uploads.empty());
    CHECK(residency.stats().resident_bytes <= config.budget_bytes);
}

TEST_CASE(vtex_page_table_entry_packing) {
    asset::VtexPageTableEntry valid;
    valid.slot = 0x1234;
    valid.offset_x = 64;
    valid.offset_y = 32;
    valid.region_x = 64;
    valid.region_y = 32;
    valid.flags = asset::kVtexEntryValid;
    u8 packed[8]{};
    asset::pack_vtex_page_table_entry(valid, packed);
    CHECK(packed[0] == 0x34u);
    CHECK(packed[1] == 0x12u);
    CHECK(packed[2] == 64u);
    CHECK(packed[3] == 32u);
    CHECK(packed[4] == 64u);
    CHECK(packed[5] == 32u);
    CHECK(packed[6] == asset::kVtexEntryValid);
    CHECK(packed[7] == 0u);

    // An invalid entry still carries the fallback region, but the slot is
    // clamped to the no-slot sentinel so a stale atlas page can never be read.
    asset::VtexPageTableEntry missing;
    missing.slot = 7;
    missing.region_x = 8;
    missing.region_y = 8;
    asset::pack_vtex_page_table_entry(missing, packed);
    CHECK(packed[0] == 0xFFu);
    CHECK(packed[1] == 0xFFu);
    CHECK(packed[6] == 0u);
}

TEST_CASE(vtex_tail_preload_covers_every_page) {
    const asset::VtexBuildResult built = build(512, 512);
    asset::VtexResidency residency;
    asset::VtexResidencyConfig config;
    config.atlas_slots = 1;
    config.budget_bytes = asset::kVtexPageBytes;
    std::string error;
    REQUIRE(residency.create(built.asset, config, &error));

    const u32 tail_index = built.asset.page_table_index(built.asset.tail_mip, 0, 0);
    REQUIRE(residency.ingest_feedback(std::span<const u32>(&tail_index, 1), 0) == 1u);
    std::vector<asset::VtexUpload> uploads;
    REQUIRE(residency.schedule(0, uploads));
    REQUIRE(uploads.size() == 1u);

    asset::VtexPageTableEntry entry;
    for (u32 index = 0; index < built.asset.virtual_page_count; ++index) {
        REQUIRE(residency.resolve(index, entry));
        // Every virtual page maps into the packed tail page.
        CHECK(entry.source_mip >= built.asset.tail_mip);
        CHECK((entry.flags & asset::kVtexEntryValid) != 0);
    }
    CHECK(residency.stats().resident_pages == 1u);
    CHECK(residency.stats().resident_bytes == asset::kVtexPageBytes);
}

TEST_CASE(vtex_cpu_sampler_matches_shader_math) {
    const asset::VtexBuildResult built = build(512, 512);
    asset::VtexResidency residency;
    asset::VtexResidencyConfig config;
    config.atlas_slots = 4;
    config.budget_bytes = 4ull * asset::kVtexPageBytes;
    config.atlas_pages_x = 2;
    std::string error;
    REQUIRE(residency.create(built.asset, config, &error));

    const u32 parent = built.asset.page_table_index(1, 0, 0);
    REQUIRE(residency.ingest_feedback(std::span<const u32>(&parent, 1), 0) == 1u);
    std::vector<asset::VtexUpload> uploads;
    REQUIRE(residency.schedule(0, uploads));

    const asset::VtexResidency::CpuSample sample =
        residency.sample_cpu(0.30f, 0.30f, 1.0f / 512.0f, 0.0f, 0.0f, 1.0f / 512.0f, 0.0f);
    REQUIRE(sample.valid);
    CHECK(sample.direct == false);
    CHECK(sample.mip_level == 0.0f);
    CHECK(sample.entry.source_mip == 1u);
    CHECK(sample.entry.region_x == 64u);
    // Page (1,1) of mip 0 maps to the lower-right quarter of parent (0,0).
    CHECK(sample.entry.offset_x == 64u);
    CHECK(sample.entry.offset_y == 64u);
    const u32 slot = residency.slot_for(parent);
    const f32 expected_x = static_cast<f32>((slot % 2u) * 128u + 64u) + (0.30f * 4.0f - 1.0f) * 64.0f;
    const f32 expected_y = static_cast<f32>((slot / 2u) * 128u + 64u) + (0.30f * 4.0f - 1.0f) * 64.0f;
    CHECK_NEAR(sample.physical_x, expected_x, 1.0e-3);
    CHECK_NEAR(sample.physical_y, expected_y, 1.0e-3);

    // Anisotropy clamp: a non-zero clamp limits how far the level may fall
    // below the major axis, so it can only select a finer (or equal) mip than
    // the unclamped reduction.
    const asset::VtexResidency::CpuSample no_clamp =
        residency.sample_cpu(0.5f, 0.5f, 1.0f / 64.0f, 0.0f, 0.0f, 1.0f / 4096.0f, 0.0f);
    const asset::VtexResidency::CpuSample clamped =
        residency.sample_cpu(0.5f, 0.5f, 1.0f / 64.0f, 0.0f, 0.0f, 1.0f / 4096.0f, 3.0f);
    CHECK(clamped.mip_level <= no_clamp.mip_level);

    // Exact page/texel math for a resident page with no fallback.
    asset::VtexResidency direct;
    REQUIRE(direct.create(built.asset, config, &error));
    const u32 direct_page = built.asset.page_table_index(0, 2, 3);
    REQUIRE(direct.ingest_feedback(std::span<const u32>(&direct_page, 1), 0) == 1u);
    REQUIRE(direct.schedule(0, uploads));
    const asset::VtexResidency::CpuSample exact =
        direct.sample_cpu(0.55f, 0.80f, 1.0f / 512.0f, 0.0f, 0.0f, 1.0f / 512.0f, 0.0f);
    REQUIRE(exact.valid);
    CHECK(exact.direct);
    CHECK(exact.entry.region_x == 128u);
    const u32 direct_slot = direct.slot_for(direct_page);
    CHECK_NEAR(exact.physical_x, static_cast<f32>((direct_slot % 2u) * 128u) + (0.55f * 4.0f - 2.0f) * 128.0f,
               1.0e-3);
    CHECK_NEAR(exact.physical_y, static_cast<f32>((direct_slot / 2u) * 128u) + (0.80f * 4.0f - 3.0f) * 128.0f,
               1.0e-3);
}

TEST_CASE(vtex_anisotropy_ratio_and_tap_count) {
    const asset::VtexBuildResult built = build(256, 256);
    asset::VtexResidency residency;
    asset::VtexResidencyConfig config;
    config.atlas_slots = 8;
    config.budget_bytes = 8ull * asset::kVtexPageBytes;
    std::string error;
    REQUIRE(residency.create(built.asset, config, &error));

    const u32 tail = built.asset.page_table_index(built.asset.tail_mip, 0, 0);
    REQUIRE(residency.ingest_feedback(std::span<const u32>(&tail, 1), 0) == 1u);
    std::vector<asset::VtexUpload> uploads;
    REQUIRE(residency.schedule(0, uploads));

    const f32 one = 1.0f / 256.0f;
    // A 1:1 footprint takes one tap and lands on the isotropic path.
    const auto iso = residency.sample_cpu_aniso(0.3f, 0.3f, one, 0.0f, 0.0f, one, 3.0f, 8, true);
    CHECK(iso.tap_count == 1u);
    CHECK(!iso.enabled);
    CHECK_NEAR(iso.ratio, 1.0f, 1.0e-4);

    // 4:1 and 8:1 footprints take 4 and 8 taps.
    const auto four = residency.sample_cpu_aniso(0.3f, 0.3f, one, 0.0f, 0.0f, 4.0f * one, 3.0f, 8, true);
    CHECK(four.tap_count == 4u);
    CHECK(four.enabled);
    CHECK_NEAR(four.ratio, 4.0f, 1.0e-4);
    CHECK_NEAR(four.aniso_ratio, 4.0f, 1.0e-4);

    const auto eight = residency.sample_cpu_aniso(0.3f, 0.3f, one, 0.0f, 0.0f, 8.0f * one, 3.0f, 8, true);
    CHECK(eight.tap_count == 8u);
    CHECK_NEAR(eight.ratio, 8.0f, 1.0e-4);

    // The tap clamp: a 32:1 footprint with a 4-tap budget reports 4x.
    const auto clamped = residency.sample_cpu_aniso(0.3f, 0.3f, one, 0.0f, 0.0f, 32.0f * one, 2.0f, 4, true);
    CHECK(clamped.tap_count == 4u);
    CHECK_NEAR(clamped.ratio, 32.0f, 1.0e-3);
    CHECK_NEAR(clamped.aniso_ratio, 4.0f, 1.0e-4);
    CHECK_NEAR(clamped.lod, 3.0f, 1.0e-4); // major 5 - clamp 2
}

TEST_CASE(vtex_anisotropy_mip_pair_weights_and_disabled_parity) {
    const asset::VtexBuildResult built = build(256, 256);
    asset::VtexResidency residency;
    asset::VtexResidencyConfig config;
    config.atlas_slots = 8;
    config.budget_bytes = 8ull * asset::kVtexPageBytes;
    std::string error;
    REQUIRE(residency.create(built.asset, config, &error));

    const u32 pages[] = {built.asset.page_table_index(1, 0, 0),
                         built.asset.page_table_index(built.asset.tail_mip, 0, 0)};
    REQUIRE(residency.ingest_feedback(pages, 0) == 2u);
    std::vector<asset::VtexUpload> uploads;
    REQUIRE(residency.schedule(0, uploads));

    // major = 2^2.5 texels, minor = 2^0.5 texels: ratio 4, LOD 0.5 after the
    // 4x anisotropy offset. Both mips resolve through the resident parent/tail.
    const f32 major = std::exp2(2.5f) / 256.0f;
    const f32 minor = std::exp2(0.5f) / 256.0f;
    const auto sample =
        residency.sample_cpu_aniso(0.3f, 0.3f, major, 0.0f, 0.0f, minor, 3.0f, 8, true);
    REQUIRE(sample.valid);
    CHECK(sample.tap_count == 4u);
    CHECK(sample.mip_lower == 0u);
    CHECK(sample.mip_upper == 1u);
    CHECK_NEAR(sample.lod, 0.5f, 1.0e-4);
    CHECK_NEAR(sample.weight, 0.5f, 1.0e-4);
    for (u32 tap = 0; tap < sample.tap_count; ++tap) {
        CHECK(sample.taps[tap].lower.valid);
        CHECK(sample.taps[tap].upper.valid);
    }
    // The outer taps land on different texels than the centre taps, which is
    // what makes the multi-tap footprint anisotropic rather than a copy.
    CHECK(sample.taps[0].lower.physical_x != sample.taps[3].lower.physical_x);

    // Disabled parity: the anisotropic entry point returns exactly the
    // trilinear reference when the tap budget is one or enabled is false.
    const auto trilinear =
        residency.sample_cpu_trilinear(0.3f, 0.3f, major, 0.0f, 0.0f, minor, 3.0f);
    for (const bool enabled : {false, true}) {
        const auto off =
            residency.sample_cpu_aniso(0.3f, 0.3f, major, 0.0f, 0.0f, minor, 3.0f, 1, enabled);
        CHECK(off.tap_count == 1u);
        CHECK(off.lod == trilinear.lod);
        CHECK(off.mip_lower == trilinear.mip_lower);
        CHECK(off.mip_upper == trilinear.mip_upper);
        CHECK(off.weight == trilinear.weight);
        CHECK(off.taps[0].lower.page_index == trilinear.lower.page_index);
        CHECK(off.taps[0].upper.page_index == trilinear.upper.page_index);
    }
}

TEST_CASE(vtex_heat_map_colour_mapping) {
    const asset::VtexHeatColor missing = asset::vtex_heat_color(0u, 255u);
    CHECK(missing.r > missing.g);
    CHECK(missing.r > missing.b);

    const asset::VtexHeatColor fresh_direct =
        asset::vtex_heat_color(asset::kVtexEntryValid | asset::kVtexEntryDirect, 255u);
    const asset::VtexHeatColor stale_direct =
        asset::vtex_heat_color(asset::kVtexEntryValid | asset::kVtexEntryDirect, 0u);
    CHECK(fresh_direct.g > fresh_direct.r);
    CHECK(fresh_direct.g > stale_direct.g);
    CHECK(fresh_direct.b >= stale_direct.b);

    const asset::VtexHeatColor ancestor = asset::vtex_heat_color(asset::kVtexEntryValid, 200u);
    CHECK(ancestor.r > ancestor.g);
    CHECK(ancestor.g > ancestor.b);

    // Recency round-trips through the second page-table texel's alpha.
    asset::VtexPageTableEntry entry;
    entry.slot = 3;
    entry.region_x = 64;
    entry.region_y = 64;
    entry.flags = asset::kVtexEntryValid | asset::kVtexEntryDirect;
    entry.recency = 200;
    u8 packed[8]{};
    asset::pack_vtex_page_table_entry(entry, packed);
    CHECK(packed[7] == 200u);
}

TEST_CASE(vtex_astc_cook_and_validation) {
    const asset::CookedTexture astc_source =
        make_compressed_texture(256, 256, asset::TextureFormat::Astc4x4);
    asset::VtexBuildResult astc;
    std::string error;
    REQUIRE(asset::build_virtual_texture(astc_source, astc, &error));
    CHECK(astc.asset.format == asset::kVtexFormatAstc4x4);
    CHECK(astc.asset.valid());
    CHECK(asset::vtex_format_name(astc.asset.format) == std::string("astc4x4"));
    CHECK(astc.asset.page_count == build(256, 256).asset.page_count);
    CHECK(astc.bytes.size() == build(256, 256).bytes.size());
    CHECK(astc.asset.page_bytes(0).size() == asset::kVtexPageBytes);

    // Both codecs are accepted by the reader; anything else is rejected.
    asset::VirtualTextureAsset parsed;
    REQUIRE(asset::parse_virtual_texture(astc.bytes, parsed, &error));
    CHECK(parsed.format == asset::kVtexFormatAstc4x4);
    CHECK(parsed.page_table == astc.asset.page_table);

    CHECK(asset::vtex_format_valid(asset::kVtexFormatBc7));
    CHECK(asset::vtex_format_valid(asset::kVtexFormatAstc4x4));
    CHECK(!asset::vtex_format_valid(asset::kVtexFormatAstc4x4 + 1u));

    // ASTC 6x6 blocks do not tile a 128 px page; the builder must reject it.
    const asset::CookedTexture astc6 =
        make_compressed_texture(256, 256, asset::TextureFormat::Astc6x6);
    asset::VtexBuildResult rejected;
    CHECK(!asset::build_virtual_texture(astc6, rejected, &error));
}

TEST_CASE(vtex_astc_4k_cook_matches_bc7_layout) {
    const asset::VtexBuildResult bc7 = build(4096, 4096);
    const asset::VtexBuildResult astc = build_astc(4096, 4096);

    REQUIRE(bc7.asset.valid());
    REQUIRE(astc.asset.valid());
    CHECK(astc.asset.format == asset::kVtexFormatAstc4x4);
    CHECK(astc.asset.width == 4096u);
    CHECK(astc.asset.height == 4096u);
    CHECK(astc.asset.page_count == 1366u);
    CHECK(astc.asset.virtual_page_count == 1372u);
    CHECK(astc.asset.mip_count == 13u);
    CHECK(astc.asset.tail_mip == 6u);
    CHECK(astc.asset.page_size == 128u);
    // Both codecs use 4x4/16-byte blocks, so the container layout and every
    // page-table entry are identical; only the header format differs.
    CHECK(astc.bytes.size() == bc7.bytes.size());
    CHECK(astc.asset.page_table == bc7.asset.page_table);
    CHECK(astc.asset.pages.size() == bc7.asset.pages.size());

    asset::VirtualTextureAsset parsed;
    std::string error;
    REQUIRE(asset::parse_virtual_texture(astc.bytes, parsed, &error));
    CHECK(parsed.format == asset::kVtexFormatAstc4x4);
    CHECK(parsed.page_bytes(0).size() == asset::kVtexPageBytes);
    CHECK(parsed.pages.front().size == asset::kVtexPageBytes);
    CHECK(parsed.pages.front().offset % 64u == 0u);
    CHECK(parsed.pages.back().offset + parsed.pages.back().size == astc.bytes.size());

    // The tail page covers mip 6..12 and every level maps into it.
    const u32 tail_page = astc.asset.page_count - 1;
    for (u32 mip = astc.asset.tail_mip; mip < astc.asset.mip_count; ++mip) {
        CHECK(astc.asset.mips[mip].tail);
        CHECK(astc.asset.mips[mip].tail_page == tail_page);
        CHECK(astc.asset.page_table[astc.asset.page_table_index(mip, 0, 0)] == tail_page);
    }
    CHECK(astc.asset.pages[tail_page].tail == 1u);
}

TEST_CASE(vtex_manifest_prefers_astc_only_when_supported) {
    asset::ManifestAsset asset;
    asset::ProductInfo bc7_product;
    bc7_product.kind = asset::ProductKind::VirtualTexture;
    bc7_product.sub = asset::kVtexProductSubBc7;
    bc7_product.path = "vtex/demo.kvtex";
    asset.products.push_back(bc7_product);
    asset::ProductInfo astc_product;
    astc_product.kind = asset::ProductKind::VirtualTexture;
    astc_product.sub = asset::kVtexProductSubAstc4x4;
    astc_product.path = "vtex/demo.astc.kvtex";
    asset.products.push_back(astc_product);

    const asset::ProductInfo* capable = asset::find_virtual_texture_product(asset, true);
    REQUIRE(capable != nullptr);
    CHECK(capable->path == "vtex/demo.astc.kvtex");
    const asset::ProductInfo* fallback = asset::find_virtual_texture_product(asset, false);
    REQUIRE(fallback != nullptr);
    CHECK(fallback->path == "vtex/demo.kvtex");

    // An ASTC-only asset is still returned so the loader can report the codec
    // mismatch and try its own sibling fallback.
    asset.products.erase(asset.products.begin());
    const asset::ProductInfo* astc_only = asset::find_virtual_texture_product(asset, false);
    REQUIRE(astc_only != nullptr);
    CHECK(astc_only->path == "vtex/demo.astc.kvtex");

    asset.products.clear();
    CHECK(asset::find_virtual_texture_product(asset, false) == nullptr);
}

namespace {

// ---------------------------------------------------------------------------
// Direct oracles for the pure page-table / tail / stats helpers, derived from
// the layout documented in VirtualTexture.h rather than from the functions
// under test:
//   * The virtual page table is "flattened by mip then row then column"
//     (VirtualTextureAsset::page_table), so the slice for mip `m` starts at
//     the sum of pages_x*pages_y over all finer mips and the entry inside the
//     slice is y*pages_x + x. Pages are 128x128 texels, so a mip of W x H
//     texels spans ceil(W/128) x ceil(H/128) pages (the cooker grids).
//   * The mip tail packs levels [tail_mip, mip_count) into one 128x128 page
//     in block space: 128/4 = 32 blocks per side, level sizes halving from
//     max(1, dim >> level), each level costing ceil(dim/4) blocks per side.
//     Levels are laid out left-to-right on shelves; a level that would cross
//     the right edge starts a new shelf below the tallest level of the row
//     above, and the packing fails when a level or a shelf crossing exceeds
//     the 32x32 block page.
//   * VtexStats::direct_hit_rate is direct_hits over the resolved total
//     (resolved_hits + resolved_misses), and 0 when that total is 0.
//     VtexStats::hit_rate is the same quotient with resolved_hits as the
//     numerator (direct or fallback both count as resolved), also 0 when
//     the resolved total is 0.
// ---------------------------------------------------------------------------

using PageLevels = std::vector<std::pair<u32, u32>>; // per mip: (pages_x, pages_y)

constexpr u32 kOracleNoPage = 0xFFFFFFFFu;
constexpr u32 kOracleTexelsPerPage = 128;
constexpr u32 kOracleBlocksPerPageSide = 128 / 4; // 32

u64 oracle_prefix(const PageLevels& levels, u32 mip) {
    u64 sum = 0;
    const u32 bound = std::min(mip, static_cast<u32>(levels.size()));
    for (u32 level = 0; level < bound; ++level) {
        sum += static_cast<u64>(levels[level].first) * levels[level].second;
    }
    return sum;
}

u32 oracle_page_index(const PageLevels& levels, u32 mip, u32 x, u32 y) {
    if (mip >= levels.size()) {
        return kOracleNoPage;
    }
    const u32 pages_x = levels[mip].first;
    const u32 pages_y = levels[mip].second;
    if (x >= pages_x || y >= pages_y) {
        return kOracleNoPage;
    }
    return static_cast<u32>(oracle_prefix(levels, mip) + static_cast<u64>(y) * pages_x + x);
}

bool oracle_decode(const PageLevels& levels, u32 index, u32& mip, u32& x, u32& y) {
    u64 base = 0;
    for (u32 level = 0; level < levels.size(); ++level) {
        const u64 count = static_cast<u64>(levels[level].first) * levels[level].second;
        if (static_cast<u64>(index) >= base && static_cast<u64>(index) < base + count) {
            const u64 local = static_cast<u64>(index) - base;
            mip = level;
            x = static_cast<u32>(local % levels[level].first);
            y = static_cast<u32>(local / levels[level].first);
            return true;
        }
        base += count;
    }
    return false;
}

// Only the fields the three pure functions read are populated: the mip page
// grids (mips[].pages_x/y) and a page_table sized to the total entry count,
// which is the bound decode_page_index checks against. Entry *values* are
// irrelevant to the index arithmetic and stay zero.
asset::VirtualTextureAsset make_synthetic_asset(const PageLevels& levels) {
    asset::VirtualTextureAsset asset;
    asset.mip_count = static_cast<u32>(levels.size());
    for (const auto& [pages_x, pages_y] : levels) {
        asset::VtexMip mip;
        mip.pages_x = pages_x;
        mip.pages_y = pages_y;
        asset.mips.push_back(mip);
    }
    const u64 total = oracle_prefix(levels, static_cast<u32>(levels.size()));
    asset.virtual_page_count = static_cast<u32>(total);
    asset.page_table.assign(static_cast<usize>(total), 0u);
    return asset;
}

void check_page_table_against_oracle(const asset::VirtualTextureAsset& asset, const PageLevels& levels) {
    const u32 total = static_cast<u32>(oracle_prefix(levels, static_cast<u32>(levels.size())));
    CHECK(asset.page_table_index(0, 0, 0) == oracle_page_index(levels, 0, 0, 0));

    std::vector<u32> seen;
    seen.reserve(total);
    for (u32 mip = 0; mip < levels.size(); ++mip) {
        const u32 pages_x = levels[mip].first;
        const u32 pages_y = levels[mip].second;
        CHECK(asset.page_table_offset(mip) ==
              static_cast<u32>(oracle_prefix(levels, mip)));
        for (u32 y = 0; y < pages_y; ++y) {
            for (u32 x = 0; x < pages_x; ++x) {
                const u32 expected = oracle_page_index(levels, mip, x, y);
                const u32 actual = asset.page_table_index(mip, x, y);
                CHECK(actual == expected);
                CHECK(actual != kOracleNoPage);

                u32 dec_mip = 0xAAAAAAAAu;
                u32 dec_x = 0xAAAAAAAAu;
                u32 dec_y = 0xAAAAAAAAu;
                REQUIRE(asset.decode_page_index(actual, dec_mip, dec_x, dec_y));
                CHECK(dec_mip == mip);
                CHECK(dec_x == x);
                CHECK(dec_y == y);
                seen.push_back(actual);
            }
        }
        // One step past each edge of the grid is the no-page sentinel.
        CHECK(asset.page_table_index(mip, pages_x, 0) == kOracleNoPage);
        CHECK(asset.page_table_index(mip, 0, pages_y) == kOracleNoPage);
        CHECK(asset.page_table_index(mip, pages_x, pages_y) == kOracleNoPage);
    }

    // Decode is the inverse on the whole flat range, and encoding is injective.
    for (u32 index = 0; index < total; ++index) {
        u32 exp_mip = 0;
        u32 exp_x = 0;
        u32 exp_y = 0;
        REQUIRE(oracle_decode(levels, index, exp_mip, exp_x, exp_y));
        u32 dec_mip = 0xAAAAAAAAu;
        u32 dec_x = 0xAAAAAAAAu;
        u32 dec_y = 0xAAAAAAAAu;
        REQUIRE(asset.decode_page_index(index, dec_mip, dec_x, dec_y));
        CHECK(dec_mip == exp_mip);
        CHECK(dec_x == exp_x);
        CHECK(dec_y == exp_y);
        CHECK(asset.page_table_index(dec_mip, dec_x, dec_y) == index);
    }
    REQUIRE(seen.size() == total);
    std::sort(seen.begin(), seen.end());
    CHECK(std::adjacent_find(seen.begin(), seen.end()) == seen.end());
}

u32 oracle_level_dim(u32 dimension, u32 level) {
    if (level >= 32) {
        return 1;
    }
    return std::max(1u, dimension >> level);
}

std::pair<u32, u32> oracle_level_blocks(u32 width, u32 height, u32 level) {
    const u32 dim_x = oracle_level_dim(width, level);
    const u32 dim_y = oracle_level_dim(height, level);
    return {(dim_x + 3u) / 4u, (dim_y + 3u) / 4u};
}

struct TailOracle {
    bool fits = false;
    std::vector<asset::VtexTailSlot> slots;
};

TailOracle oracle_tail_slots(u32 width, u32 height, u32 mip_count, u32 tail_mip) {
    TailOracle result;
    if (mip_count == 0 || tail_mip >= mip_count) {
        return result;
    }
    u32 pen_x = 0;
    u32 pen_y = 0;
    u32 shelf_height = 0;
    for (u32 level = tail_mip; level < mip_count; ++level) {
        const auto [blocks_x, blocks_y] = oracle_level_blocks(width, height, level);
        if (blocks_x > kOracleBlocksPerPageSide || blocks_y > kOracleBlocksPerPageSide) {
            return result;
        }
        if (pen_x + blocks_x > kOracleBlocksPerPageSide) {
            pen_x = 0;
            pen_y += shelf_height;
            shelf_height = 0;
        }
        if (pen_y + blocks_y > kOracleBlocksPerPageSide) {
            return result;
        }
        result.slots.push_back(asset::VtexTailSlot{pen_x, pen_y});
        pen_x += blocks_x;
        shelf_height = std::max(shelf_height, blocks_y);
    }
    result.fits = !result.slots.empty();
    if (!result.fits) {
        result.slots.clear();
    }
    return result;
}

bool slots_overlap(const asset::VtexTailSlot& a, const std::pair<u32, u32>& a_size,
                   const asset::VtexTailSlot& b, const std::pair<u32, u32>& b_size) {
    return a.x < b.x + b_size.first && b.x < a.x + a_size.first && a.y < b.y + b_size.second &&
           b.y < a.y + a_size.second;
}

void check_tail_slots_against_oracle(u32 width, u32 height, u32 mip_count, u32 tail_mip) {
    const TailOracle expected = oracle_tail_slots(width, height, mip_count, tail_mip);
    // Pre-fill with junk: the call must overwrite (on success) or clear (on the
    // mip_count/tail_mip guards) the output vector.
    std::vector<asset::VtexTailSlot> slots{{999u, 888u}, {777u, 666u}};
    const bool fits = asset::vtex_compute_tail_slots(width, height, mip_count, tail_mip, slots);
    CHECK(fits == expected.fits);
    if (mip_count == 0 || tail_mip >= mip_count) {
        CHECK(slots.empty());
    }
    if (!fits) {
        return;
    }
    REQUIRE(slots.size() == expected.slots.size());
    REQUIRE(slots.size() == mip_count - tail_mip);
    for (usize i = 0; i < slots.size(); ++i) {
        CHECK(slots[i].x == expected.slots[i].x);
        CHECK(slots[i].y == expected.slots[i].y);
        const auto size = oracle_level_blocks(width, height, tail_mip + static_cast<u32>(i));
        CHECK(slots[i].x + size.first <= kOracleBlocksPerPageSide);
        CHECK(slots[i].y + size.second <= kOracleBlocksPerPageSide);
        for (usize j = i + 1; j < slots.size(); ++j) {
            const auto other_size =
                oracle_level_blocks(width, height, tail_mip + static_cast<u32>(j));
            CHECK(!slots_overlap(slots[i], size, slots[j], other_size));
        }
    }
}

void check_tail_slots_exact(u32 width, u32 height, u32 mip_count, u32 tail_mip,
                            const std::vector<std::pair<u32, u32>>& expected) {
    std::vector<asset::VtexTailSlot> slots{{999u, 888u}};
    REQUIRE(asset::vtex_compute_tail_slots(width, height, mip_count, tail_mip, slots));
    REQUIRE(slots.size() == expected.size());
    for (usize i = 0; i < expected.size(); ++i) {
        CHECK(slots[i].x == expected[i].first);
        CHECK(slots[i].y == expected[i].second);
    }
}

// Full mip chain length by halving until 1x1, written independently of
// asset::texture_mip_count but expected to agree with it.
u32 oracle_mip_chain_count(u32 width, u32 height) {
    u32 limit = std::max(width, height);
    u32 count = 1;
    while (limit > 1) {
        limit >>= 1;
        ++count;
    }
    return count;
}

f64 oracle_direct_hit_rate(u64 direct_hits, u64 resolved_hits, u64 resolved_misses) {
    const u64 total = resolved_hits + resolved_misses;
    return total == 0 ? 0.0 : static_cast<f64>(direct_hits) / static_cast<f64>(total);
}

f64 oracle_hit_rate(u64 resolved_hits, u64 resolved_misses) {
    const u64 total = resolved_hits + resolved_misses;
    return total == 0 ? 0.0 : static_cast<f64>(resolved_hits) / static_cast<f64>(total);
}

} // namespace

TEST_CASE(vtex_page_table_offset_index_decode_against_oracle) {
    CHECK(asset::kVtexNoPage == kOracleNoPage);

    // Rectangular grids with a 1x1 tail-like last level, a single page, and
    // asymmetric tall/wide levels (which would expose an x/y swap).
    const PageLevels grids[] = {
        {{4, 3}, {2, 2}, {1, 1}},
        {{1, 1}},
        {{1, 5}, {5, 1}, {3, 2}},
        {{7, 1}, {1, 7}, {2, 3}, {1, 1}},
    };
    for (const PageLevels& levels : grids) {
        const asset::VirtualTextureAsset asset = make_synthetic_asset(levels);
        // Hand anchors for the first grid: slices at 0, 12, 16, total 17.
        check_page_table_against_oracle(asset, levels);
        const u32 level_count = static_cast<u32>(levels.size());
        const u32 total = static_cast<u32>(oracle_prefix(levels, level_count));
        CHECK(asset.page_table_offset(0) == 0u);
        CHECK(asset.page_table_offset(level_count) == total);
        CHECK(asset.page_table_index(0, 0, 0) == 0u);
        // The very last entry is the bottom-right page of the last level.
        CHECK(asset.page_table_index(level_count - 1, levels.back().first - 1,
                                     levels.back().second - 1) == total - 1);
    }

    // Explicit hand-computed anchors on {{4,3},{2,2},{1,1}} (offsets 0,12,16):
    // row-major inside a slice, slices concatenated in mip order.
    const asset::VirtualTextureAsset fig = make_synthetic_asset({{4, 3}, {2, 2}, {1, 1}});
    CHECK(fig.page_table_offset(1) == 12u);
    CHECK(fig.page_table_offset(2) == 16u);
    CHECK(fig.page_table_index(0, 3, 0) == 3u);
    CHECK(fig.page_table_index(0, 0, 1) == 4u);
    CHECK(fig.page_table_index(1, 1, 1) == 12u + 3u);
    CHECK(fig.page_table_index(2, 0, 0) == 16u);
}

TEST_CASE(vtex_page_table_large_grid_and_extreme_indices) {
    // 512x128 pages in mip 0 (65536 entries) plus a 1x1 tail level: the last
    // valid flat index is 65536 and the offsets sit at the format page cap.
    const PageLevels levels{{512, 128}, {1, 1}};
    const asset::VirtualTextureAsset asset = make_synthetic_asset(levels);
    CHECK(asset.page_table_offset(1) == 65536u);
    CHECK(asset.page_table_offset(2) == 65537u);
    CHECK(asset.page_table_index(0, 511, 127) == 65535u);
    CHECK(asset.page_table_index(1, 0, 0) == 65536u);
    check_page_table_against_oracle(asset, levels);

    u32 mip = 0;
    u32 x = 0;
    u32 y = 0;
    REQUIRE(asset.decode_page_index(65536u, mip, x, y));
    CHECK(mip == 1u);
    CHECK(x == 0u);
    CHECK(y == 0u);
    REQUIRE(asset.decode_page_index(65535u, mip, x, y));
    CHECK(mip == 0u);
    CHECK(x == 511u);
    CHECK(y == 127u);
}

TEST_CASE(vtex_page_table_index_out_of_range_is_no_page) {
    const PageLevels levels{{4, 3}, {2, 2}, {1, 1}};
    const asset::VirtualTextureAsset asset = make_synthetic_asset(levels);
    const u32 max_u32 = std::numeric_limits<u32>::max();

    // Mip coordinate out of range, including the extreme value. The offset of
    // an out-of-range mip is the clamped prefix sum, i.e. the total count.
    CHECK(asset.page_table_index(3, 0, 0) == kOracleNoPage);
    CHECK(asset.page_table_index(max_u32, 0, 0) == kOracleNoPage);
    CHECK(asset.page_table_offset(3) == 17u);
    CHECK(asset.page_table_offset(4) == 17u);
    CHECK(asset.page_table_offset(max_u32) == 17u);

    // Page coordinates at and beyond each edge, and the u32 extremes.
    CHECK(asset.page_table_index(0, 4, 0) == kOracleNoPage);
    CHECK(asset.page_table_index(0, 0, 3) == kOracleNoPage);
    CHECK(asset.page_table_index(0, 3, 3) == kOracleNoPage);
    CHECK(asset.page_table_index(1, 2, 1) == kOracleNoPage);
    CHECK(asset.page_table_index(1, 1, 2) == kOracleNoPage);
    CHECK(asset.page_table_index(2, 1, 0) == kOracleNoPage);
    CHECK(asset.page_table_index(2, 0, 1) == kOracleNoPage);
    CHECK(asset.page_table_index(0, max_u32, 0) == kOracleNoPage);
    CHECK(asset.page_table_index(0, 0, max_u32) == kOracleNoPage);
    CHECK(asset.page_table_index(0, max_u32, max_u32) == kOracleNoPage);

    // Just inside the edges still resolves.
    CHECK(asset.page_table_index(0, 3, 2) == 11u);
    CHECK(asset.page_table_index(1, 1, 1) == 15u);
    CHECK(asset.page_table_index(2, 0, 0) == 16u);
}

TEST_CASE(vtex_decode_page_index_bounds) {
    const PageLevels levels{{4, 3}, {2, 2}, {1, 1}};
    const asset::VirtualTextureAsset asset = make_synthetic_asset(levels);
    const u32 max_u32 = std::numeric_limits<u32>::max();
    u32 mip = 0;
    u32 x = 0;
    u32 y = 0;

    // First and last valid flat indices.
    REQUIRE(asset.decode_page_index(0, mip, x, y));
    CHECK(mip == 0u);
    CHECK(x == 0u);
    CHECK(y == 0u);
    REQUIRE(asset.decode_page_index(16, mip, x, y));
    CHECK(mip == 2u);
    CHECK(x == 0u);
    CHECK(y == 0u);
    // Slice boundaries land on the next level's first page.
    REQUIRE(asset.decode_page_index(11, mip, x, y));
    CHECK(mip == 0u);
    CHECK(x == 3u);
    CHECK(y == 2u);
    REQUIRE(asset.decode_page_index(12, mip, x, y));
    CHECK(mip == 1u);
    CHECK(x == 0u);
    CHECK(y == 0u);

    // At/past the total, the no-page sentinel index, and the u32 extreme.
    CHECK(!asset.decode_page_index(17, mip, x, y));
    CHECK(!asset.decode_page_index(18, mip, x, y));
    CHECK(!asset.decode_page_index(kOracleNoPage, mip, x, y));
    CHECK(!asset.decode_page_index(max_u32, mip, x, y));

    // An asset with no mips and an empty page table rejects every index and
    // encodes nothing, at both 0 and the extreme mip.
    const asset::VirtualTextureAsset empty{};
    CHECK(empty.page_table_offset(0) == 0u);
    CHECK(empty.page_table_offset(max_u32) == 0u);
    CHECK(empty.page_table_index(0, 0, 0) == kOracleNoPage);
    CHECK(empty.page_table_index(max_u32, 0, 0) == kOracleNoPage);
    CHECK(!empty.decode_page_index(0, mip, x, y));
    CHECK(!empty.decode_page_index(max_u32, mip, x, y));
}

TEST_CASE(vtex_page_table_matches_cooked_non_multiple_asset) {
    // 300x200 is neither a page multiple nor square: page grids must be the
    // ceil(width/128) x ceil(height/128) oracle at every mip, and the flat
    // encode/decode round-trip must cover the cooked asset itself.
    for (const auto& [width, height] : {std::pair{300u, 200u}, std::pair{512u, 512u}}) {
        const asset::VtexBuildResult built = build(width, height);
        const asset::VirtualTextureAsset& cooked = built.asset;
        REQUIRE(cooked.valid());

        PageLevels levels;
        for (const asset::VtexMip& mip : cooked.mips) {
            const u32 pages_x = (mip.width + kOracleTexelsPerPage - 1) / kOracleTexelsPerPage;
            const u32 pages_y = (mip.height + kOracleTexelsPerPage - 1) / kOracleTexelsPerPage;
            CHECK(mip.pages_x == pages_x);
            CHECK(mip.pages_y == pages_y);
            levels.emplace_back(pages_x, pages_y);
        }
        const u32 total = static_cast<u32>(oracle_prefix(levels, static_cast<u32>(levels.size())));
        CHECK(cooked.virtual_page_count == total);
        CHECK(cooked.page_table.size() == total);
        check_page_table_against_oracle(cooked, levels);
    }
}

TEST_CASE(vtex_compute_tail_slots_exact_packing) {
    CHECK(asset::kVtexBlocksPerPage == kOracleBlocksPerPageSide);

    // One level exactly filling the page (128 texels = 32 blocks a side).
    check_tail_slots_exact(128, 128, 1, 0, {{0, 0}});
    // The canonical 4k tail (mip 6 = 64px): 16+8+4+2+1+1 blocks fill the
    // first shelf exactly, so the 1x1 level wraps below the 16-block row.
    check_tail_slots_exact(4096, 4096, 13, 6,
                           {{0, 0}, {16, 0}, {24, 0}, {28, 0}, {30, 0}, {31, 0}, {0, 16}});
    // Same shelf shape when the tail starts at a 64px level of smaller chains.
    check_tail_slots_exact(256, 256, 9, 2,
                           {{0, 0}, {16, 0}, {24, 0}, {28, 0}, {30, 0}, {31, 0}, {0, 16}});
    check_tail_slots_exact(512, 512, 10, 3,
                           {{0, 0}, {16, 0}, {24, 0}, {28, 0}, {30, 0}, {31, 0}, {0, 16}});
    // Non-multiple texel sizes round up to whole blocks: 25px -> 7 blocks.
    check_tail_slots_exact(100, 100, 7, 2, {{0, 0}, {7, 0}, {10, 0}, {12, 0}, {13, 0}});
    // The wrap drops by the tallest level of the finished shelf (8 blocks
    // from the 65x31 level), not by the last level placed on it (1 block).
    check_tail_slots_exact(130, 63, 8, 1,
                           {{0, 0}, {17, 0}, {25, 0}, {29, 0}, {31, 0}, {0, 8}, {1, 8}});
    // A three-level tail that stays on one shelf.
    check_tail_slots_exact(64, 64, 3, 0, {{0, 0}, {16, 0}, {24, 0}});

    // The cooked 512x512 asset stores these block slots in texels (x4) on its
    // tail mips, starting at its tail_mip.
    const asset::VtexBuildResult built = build(512, 512);
    REQUIRE(built.asset.valid());
    CHECK(built.asset.tail_mip == 3u);
    std::vector<asset::VtexTailSlot> slots;
    REQUIRE(asset::vtex_compute_tail_slots(512, 512, built.asset.mip_count, built.asset.tail_mip, slots));
    REQUIRE(slots.size() == built.asset.mip_count - built.asset.tail_mip);
    for (u32 mip = built.asset.tail_mip; mip < built.asset.mip_count; ++mip) {
        const asset::VtexTailSlot& slot = slots[mip - built.asset.tail_mip];
        CHECK(built.asset.mips[mip].tail_x == slot.x * 4u);
        CHECK(built.asset.mips[mip].tail_y == slot.y * 4u);
    }
}

TEST_CASE(vtex_compute_tail_slots_rejects_oversize_and_guards) {
    std::vector<asset::VtexTailSlot> slots;

    // A single level wider/taller than the 32-block page side: 132px needs
    // 33 blocks. The other axis is a non-multiple that still fits (128px).
    CHECK(!asset::vtex_compute_tail_slots(132, 128, 1, 0, slots));
    CHECK(!asset::vtex_compute_tail_slots(128, 132, 1, 0, slots));
    // 129px rounds up to 33 blocks as well.
    CHECK(!asset::vtex_compute_tail_slots(129, 64, 1, 0, slots));

    // A full-page first level pushes the next level onto a shelf starting at
    // block row 32, which no longer fits vertically.
    CHECK(!asset::vtex_compute_tail_slots(128, 128, 8, 0, slots));
    CHECK(!asset::vtex_compute_tail_slots(256, 256, 9, 1, slots));
    // Tail starting at mip 0 of a chain whose first level alone exceeds a page.
    CHECK(!asset::vtex_compute_tail_slots(512, 512, 10, 0, slots));

    // Guards: no levels at all, tail at/past the end of the chain. The output
    // vector is cleared even when it held previous results.
    slots = {{5u, 6u}, {7u, 8u}};
    CHECK(!asset::vtex_compute_tail_slots(512, 512, 0, 0, slots));
    CHECK(slots.empty());
    slots = {{5u, 6u}};
    CHECK(!asset::vtex_compute_tail_slots(512, 512, 10, 10, slots));
    CHECK(slots.empty());
    slots = {{5u, 6u}};
    CHECK(!asset::vtex_compute_tail_slots(512, 512, 10, 11, slots));
    CHECK(slots.empty());
    slots = {{5u, 6u}};
    CHECK(!asset::vtex_compute_tail_slots(512, 512, 0, 5, slots));
    CHECK(slots.empty());

    // The smallest possible tail: the last level of a 1x1 chain.
    check_tail_slots_exact(1, 1, 1, 0, {{0, 0}});
}

TEST_CASE(vtex_compute_tail_slots_matches_shelf_oracle_sweep) {
    const std::pair<u32, u32> sizes[] = {
        {1, 1},     {2, 3},    {5, 7},    {16, 16},  {63, 65},   {100, 100}, {127, 128},
        {129, 129}, {255, 255}, {256, 256}, {128, 1024}, {1024, 128}, {300, 200},
        {512, 512}, {4096, 4096},
    };
    for (const auto& [width, height] : sizes) {
        const u32 mip_count = oracle_mip_chain_count(width, height);
        CHECK(mip_count == asset::texture_mip_count(width, height));
        // Every tail start in the full chain, plus the at-the-end guard.
        for (u32 tail_mip = 0; tail_mip <= mip_count; ++tail_mip) {
            check_tail_slots_against_oracle(width, height, mip_count, tail_mip);
        }
        // Truncated chains the function accepts as plain level ranges.
        check_tail_slots_against_oracle(width, height, 1, 0);
        check_tail_slots_against_oracle(width, height, 2, 1);
        check_tail_slots_against_oracle(width, height, 3, 1);
        check_tail_slots_against_oracle(width, height, 3, 3);
    }
}

TEST_CASE(vtex_direct_hit_rate_against_oracle) {
    struct Case {
        u64 direct_hits;
        u64 resolved_hits;
        u64 resolved_misses;
        u64 fallback_hits;
    };
    const Case cases[] = {
        {0, 0, 0, 0},          // no resolved requests: the div-by-zero guard
        {5, 0, 0, 999},        // guard precedes the numerator entirely
        {0, 10, 0, 0},         // extremum 0 with hits but no direct hits
        {0, 0, 10, 3},         // extremum 0 with only misses
        {10, 10, 0, 7},        // extremum 1: fallback counter must not dilute it
        {1, 3, 1, 100},        // 1/4
        {2, 3, 1, 0},          // 1/2
        {3, 3, 1, 0},          // 3/4
        {4, 4, 6, 6},          // 2/5: denominator is hits+misses, not +fallback
        {1, 2, 1, 0},          // 1/3, non-binary fraction
        {123, 1000, 3000, 55}, // 123/4000
        {1ull << 62, 1ull << 62, 1ull << 62, 0}, // large counters, exact 1/2
        {std::numeric_limits<u64>::max(), std::numeric_limits<u64>::max(), 0, 0}, // extremum 1 at u64 max
    };
    for (const Case& test_case : cases) {
        asset::VtexStats stats;
        stats.direct_hits = test_case.direct_hits;
        stats.resolved_hits = test_case.resolved_hits;
        stats.resolved_misses = test_case.resolved_misses;
        stats.fallback_hits = test_case.fallback_hits;
        // Neighbouring counters are not part of the rate definition.
        stats.feedback_requests = 999;
        stats.feedback_accepted = 888;
        stats.evictions = 77;
        const f64 expected =
            oracle_direct_hit_rate(test_case.direct_hits, test_case.resolved_hits, test_case.resolved_misses);
        CHECK_NEAR(stats.direct_hit_rate(), expected, 1e-12);
    }

    // Exact anchors, including both extrema and the guarded zero denominator.
    asset::VtexStats stats;
    CHECK(stats.direct_hit_rate() == 0.0);
    stats.resolved_hits = 10;
    stats.direct_hits = 10;
    CHECK(stats.direct_hit_rate() == 1.0);
    stats.resolved_misses = 10;
    stats.direct_hits = 0;
    CHECK(stats.direct_hit_rate() == 0.0);
    stats.resolved_hits = 3;
    stats.resolved_misses = 1;
    stats.direct_hits = 1;
    CHECK(stats.direct_hit_rate() == 0.25);
    stats.direct_hits = 2;
    CHECK(stats.direct_hit_rate() == 0.5);
    stats.direct_hits = 3;
    CHECK(stats.direct_hit_rate() == 0.75);
}

// hit_rate(): resolved_hits over the resolved total
// (resolved_hits + resolved_misses), and 0 when that total is 0. Unlike
// direct_hit_rate() -- covered above -- the numerator counts fallback hits
// too, so the split between direct and fallback hits must not move the
// result. The table keeps the residency invariant
// resolved_hits == direct_hits + fallback_hits that ingest_feedback()
// maintains, and pins hit_rate - direct_hit_rate == fallback/total.
TEST_CASE(vtex_hit_rate_against_oracle) {
    struct Case {
        u64 direct_hits;
        u64 fallback_hits;
        u64 resolved_hits;
        u64 resolved_misses;
    };
    const Case cases[] = {
        {0, 0, 0, 0},                    // no resolved requests: the div-by-zero guard
        {0, 0, 0, 10},                   // extremum 0 with only misses
        {0, 10, 10, 0},                  // extremum 1 from fallback hits alone (direct_hit_rate is 0)
        {10, 0, 10, 0},                  // extremum 1 from direct hits alone
        {1, 2, 3, 1},                    // 3/4; the direct share alone would be 1/4
        {3, 0, 3, 1},                    // same 3/4 with the direct/fallback split moved
        {1, 0, 1, 3},                    // 1/4
        {2, 0, 2, 2},                    // 1/2
        {1, 1, 2, 1},                    // 2/3, non-binary fraction
        {123, 877, 1000, 3000},          // 1000/4000 = 1/4 (direct share is 123/4000)
        {1ull << 62, 0, 1ull << 62, 1ull << 62}, // large counters, exact 1/2
        {std::numeric_limits<u64>::max(), 0, std::numeric_limits<u64>::max(), 0}, // extremum 1 at u64 max
    };
    for (const Case& test_case : cases) {
        asset::VtexStats stats;
        stats.direct_hits = test_case.direct_hits;
        stats.fallback_hits = test_case.fallback_hits;
        stats.resolved_hits = test_case.resolved_hits;
        stats.resolved_misses = test_case.resolved_misses;
        // Neighbouring counters are not part of the rate definition.
        stats.feedback_requests = 999;
        stats.feedback_accepted = 888;
        stats.evictions = 77;
        const f64 expected = oracle_hit_rate(test_case.resolved_hits, test_case.resolved_misses);
        CHECK_NEAR(stats.hit_rate(), expected, 1e-12);
        // With the residency invariant in force, hit_rate splits exactly
        // into the direct and fallback shares of the same total.
        const u64 total = test_case.resolved_hits + test_case.resolved_misses;
        const f64 fallback_share =
            total == 0 ? 0.0 : static_cast<f64>(test_case.fallback_hits) / static_cast<f64>(total);
        CHECK_NEAR(stats.hit_rate() - stats.direct_hit_rate(), fallback_share, 1e-12);
    }

    // Exact anchors, including both extrema and the guarded zero denominator.
    asset::VtexStats stats;
    CHECK(stats.hit_rate() == 0.0);
    stats.resolved_hits = 10;
    CHECK(stats.hit_rate() == 1.0);
    stats.resolved_misses = 10;
    stats.resolved_hits = 0;
    CHECK(stats.hit_rate() == 0.0);
    stats.resolved_hits = 1;
    stats.resolved_misses = 3;
    CHECK(stats.hit_rate() == 0.25);
    stats.resolved_hits = 2;
    stats.resolved_misses = 2;
    CHECK(stats.hit_rate() == 0.5);
    stats.resolved_hits = 3;
    stats.resolved_misses = 1;
    CHECK(stats.hit_rate() == 0.75);
}
