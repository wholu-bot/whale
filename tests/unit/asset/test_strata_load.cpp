#include "test_framework.h"
#include "test_paths.h"
#include "whale/asset/StrataFormat.h"

#include <atomic>
#include <filesystem>
#include <fstream>
#include <span>
#include <string>
#include <vector>

namespace {

using namespace whale;

// One unique directory under the OS temp root per test case. The destructor
// remove_all()s it, so cleanup runs even when REQUIRE returns early from the
// middle of a case.
struct TemporaryDirectory {
    std::filesystem::path path;

    explicit TemporaryDirectory(const char* label) {
        static std::atomic<unsigned long long> counter{0};
        std::error_code code;
        path = std::filesystem::temp_directory_path(code) /
               ("whale_strata_load_" + std::to_string(test::process_id()) + "_" +
                std::to_string(++counter) + "_" + label);
        std::filesystem::remove_all(path, code);
        std::filesystem::create_directories(path, code);
    }
    ~TemporaryDirectory() {
        std::error_code code;
        std::filesystem::remove_all(path, code);
    }
    TemporaryDirectory(const TemporaryDirectory&) = delete;
    TemporaryDirectory& operator=(const TemporaryDirectory&) = delete;
};

// Smallest asset parse_strata() accepts without a geometry tier, built by
// hand for finalize_strata_pages()/encode_strata() rather than by the mesh
// cluster builder: one leaf cluster (level 0) under one root (level 1),
// one cluster per page so the product has two pages. triangle_count is the
// root total (1); root_count is 1.
asset::StrataAsset make_minimal_strata() {
    asset::StrataAsset asset;
    asset.clusters_per_page = 1;
    asset.bounds_min[0] = 0.0f;
    asset.bounds_min[1] = -1.0f;
    asset.bounds_min[2] = 0.0f;
    asset.bounds_max[0] = 1.0f;
    asset.bounds_max[1] = 2.0f;
    asset.bounds_max[2] = 3.0f;
    asset.triangle_count = 1;
    asset.root_count = 1;

    asset::StrataCluster leaf;
    leaf.first_index = 0;
    leaf.index_count = 3;
    leaf.level = 0;
    leaf.center = {0.25f, 0.25f, 0.25f};
    leaf.radius = 0.5f;
    leaf.error = 0.0f;
    leaf.bounds_min = {0.0f, 0.0f, 0.0f};
    leaf.bounds_max = {0.5f, 0.5f, 0.5f};
    leaf.vertex_count = 3;
    leaf.parent = 1;
    asset.clusters.push_back(leaf);

    asset::StrataCluster root;
    root.first_index = 0;
    root.index_count = 3;
    root.level = 1;
    root.center = {0.5f, 0.5f, 0.5f};
    root.radius = 1.0f;
    root.error = 0.1f;
    root.bounds_min = {0.0f, 0.0f, 0.0f};
    root.bounds_max = {1.0f, 1.0f, 1.0f};
    root.vertex_count = 3;
    root.child_offset = 0;
    root.child_count = 1;
    // parent stays kStrataNoParent (the StrataCluster default).
    asset.clusters.push_back(root);

    asset.cluster_children = {0};
    return asset;
}

bool write_bytes(const std::filesystem::path& path, std::span<const u8> bytes) {
    std::ofstream file(path, std::ios::binary | std::ios::trunc);
    if (!file) {
        return false;
    }
    if (!bytes.empty()) {
        file.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
    }
    file.flush();
    return static_cast<bool>(file);
}

} // namespace

TEST_CASE(strata_load_round_trips_through_file) {
    TemporaryDirectory temp("round_trip");
    asset::StrataAsset built = make_minimal_strata();
    std::string error;
    REQUIRE(asset::finalize_strata_pages(built, &error));
    REQUIRE(built.pages.size() == 2u);
    REQUIRE(!built.has_geometry());

    const std::vector<u8> bytes = asset::encode_strata(built);
    REQUIRE(bytes.size() >= asset::kStrataHeaderSize);
    const std::filesystem::path path = temp.path / "minimal.kstrata";
    REQUIRE(write_bytes(path, bytes));

    asset::StrataAsset loaded;
    error = "untouched";
    REQUIRE(asset::load_strata(path, loaded, &error));
    // A successful parse leaves the caller's error string alone.
    CHECK(error == "untouched");
    CHECK(loaded.valid());
    CHECK(!loaded.has_geometry());

    CHECK(loaded.version_major == asset::kStrataMajor);
    CHECK(loaded.version_minor == asset::kStrataMinor);
    CHECK(loaded.flags == 0u);
    CHECK(loaded.max_triangles == built.max_triangles);
    CHECK(loaded.max_vertices == built.max_vertices);
    CHECK(loaded.clusters_per_page == 1u);
    CHECK(loaded.triangle_count == 1u);
    CHECK(loaded.root_count == 1u);
    for (u32 axis = 0; axis < 3; ++axis) {
        CHECK_NEAR(loaded.bounds_min[axis], built.bounds_min[axis], 1.0e-6f);
        CHECK_NEAR(loaded.bounds_max[axis], built.bounds_max[axis], 1.0e-6f);
    }

    REQUIRE(loaded.clusters.size() == built.clusters.size());
    for (usize index = 0; index < built.clusters.size(); ++index) {
        const asset::StrataCluster& expected = built.clusters[index];
        const asset::StrataCluster& actual = loaded.clusters[index];
        CHECK(actual.first_index == expected.first_index);
        CHECK(actual.index_count == expected.index_count);
        CHECK(actual.level == expected.level);
        CHECK(actual.page == expected.page);
        CHECK(actual.parent == expected.parent);
        CHECK(actual.child_offset == expected.child_offset);
        CHECK(actual.child_count == expected.child_count);
        CHECK(actual.vertex_count == expected.vertex_count);
        CHECK(actual.material_index == expected.material_index);
        CHECK_NEAR(actual.radius, expected.radius, 1.0e-6f);
        CHECK_NEAR(actual.error, expected.error, 1.0e-6f);
        for (u32 axis = 0; axis < 3; ++axis) {
            CHECK_NEAR(actual.center[axis], expected.center[axis], 1.0e-6f);
            CHECK_NEAR(actual.bounds_min[axis], expected.bounds_min[axis], 1.0e-6f);
            CHECK_NEAR(actual.bounds_max[axis], expected.bounds_max[axis], 1.0e-6f);
        }
    }
    // The leaf keeps its parent link (index 1) and the root its child slice.
    CHECK(loaded.clusters[0].parent == 1u);
    CHECK(loaded.clusters[1].parent == asset::kStrataNoParent);
    CHECK(loaded.cluster_children == built.cluster_children);

    REQUIRE(loaded.pages.size() == built.pages.size());
    for (usize page_index = 0; page_index < built.pages.size(); ++page_index) {
        const asset::StrataPage& expected = built.pages[page_index];
        const asset::StrataPage& actual = loaded.pages[page_index];
        CHECK(actual.page_id == static_cast<u32>(page_index));
        CHECK(actual.first_cluster == expected.first_cluster);
        CHECK(actual.cluster_count == expected.cluster_count);
        CHECK(actual.level == expected.level);
        CHECK(actual.first_index == expected.first_index);
        CHECK(actual.index_count == expected.index_count);
        CHECK(actual.material_first == expected.material_first);
        CHECK(actual.material_count == expected.material_count);
        CHECK(actual.page_stride == asset::strata_page_stride(1));
        CHECK(actual.page_offset == expected.page_offset);
        CHECK(actual.page_capacity == 1u);
        CHECK(actual.content_hash == expected.content_hash);
        CHECK(actual.content_hash != 0u);
        CHECK_NEAR(actual.max_error, expected.max_error, 1.0e-6f);
        for (u32 axis = 0; axis < 3; ++axis) {
            CHECK_NEAR(actual.bounds_min[axis], expected.bounds_min[axis], 1.0e-6f);
            CHECK_NEAR(actual.bounds_max[axis], expected.bounds_max[axis], 1.0e-6f);
        }
    }
    // Page 0 holds the leaf (not a root); page 1 holds the root cluster.
    CHECK((loaded.pages[0].flags & asset::kStrataPageFlagRoot) == 0u);
    CHECK((loaded.pages[1].flags & asset::kStrataPageFlagRoot) != 0u);
    CHECK(loaded.page_data == built.page_data);
    CHECK(loaded.geometry_pages.empty());
    CHECK(loaded.geometry_data.empty());
    CHECK(loaded.geometry_cluster_offsets.empty());

    // Byte-exact re-encode is the strongest round-trip oracle available.
    CHECK(asset::encode_strata(loaded) == bytes);

    // The error pointer is optional on the load path too.
    asset::StrataAsset reloaded;
    CHECK(asset::load_strata(path, reloaded, nullptr));
    CHECK(asset::encode_strata(reloaded) == bytes);
}

TEST_CASE(strata_load_rejects_missing_and_empty_files) {
    TemporaryDirectory temp("missing_empty");
    asset::StrataAsset built = make_minimal_strata();
    std::string error;
    REQUIRE(asset::finalize_strata_pages(built, &error));

    // load_strata() opens the file before parse_strata() runs (StrataFormat.cpp
    // load_strata), so a missing file reports the open itself and leaves the
    // caller's asset untouched.
    const std::filesystem::path missing = temp.path / "does_not_exist.kstrata";
    asset::StrataAsset sentinel;
    sentinel.clusters.resize(1);
    CHECK(!asset::load_strata(missing, sentinel, &error));
    CHECK(error == "failed to open Strata product " + missing.string());
    CHECK(sentinel.clusters.size() == 1u);
    CHECK(!asset::load_strata(missing, sentinel, nullptr));

    // An existing zero-byte file reaches parse_strata() with an empty span and
    // stops at its first size gate.
    const std::filesystem::path empty = temp.path / "empty.kstrata";
    REQUIRE(write_bytes(empty, {}));
    asset::StrataAsset loaded;
    CHECK(!asset::load_strata(empty, loaded, &error));
    CHECK(error == "Strata product is smaller than its header");
}

TEST_CASE(strata_load_rejects_truncated_and_corrupt_header_files) {
    TemporaryDirectory temp("truncated_corrupt");
    asset::StrataAsset built = make_minimal_strata();
    std::string error;
    REQUIRE(asset::finalize_strata_pages(built, &error));
    const std::vector<u8> bytes = asset::encode_strata(built);
    REQUIRE(bytes.size() > asset::kStrataHeaderSize * 2u);

    const auto expect_load_error = [&temp](const std::vector<u8>& file_bytes, const char* filename,
                                           const std::string& expected) {
        const std::filesystem::path path = temp.path / filename;
        REQUIRE(write_bytes(path, file_bytes));
        asset::StrataAsset loaded;
        std::string load_error;
        CHECK(!asset::load_strata(path, loaded, &load_error));
        CHECK(load_error == expected);
    };

    // Truncated inside the 128-byte header: the size gate fires before any
    // header field is read.
    {
        std::vector<u8> truncated = bytes;
        truncated.resize(asset::kStrataHeaderSize / 2u);
        expect_load_error(truncated, "truncated_header.kstrata", "Strata product is smaller than its header");
    }
    // Truncated in the payload with the header intact: the header's file_size
    // no longer matches the span, which is checked before any section range.
    {
        std::vector<u8> truncated = bytes;
        truncated.resize(bytes.size() / 2u);
        expect_load_error(truncated, "truncated_payload.kstrata", "Strata file size mismatch");
    }
    // One magic byte (offset 0): validate_cooked_header's magic compare is the
    // first header-field check in parse_strata().
    {
        std::vector<u8> corrupt = bytes;
        corrupt[0] ^= 0xFFu;
        expect_load_error(corrupt, "bad_magic.kstrata", "Strata magic mismatch");
    }
    // StrataHeader layout: magic u32 at 0, major u16 at 4, minor u16 at 6
    // (little-endian target). One byte each, low byte only.
    {
        std::vector<u8> corrupt = bytes;
        corrupt[4] ^= 0x03u; // major 1 -> 2
        expect_load_error(corrupt, "bad_major.kstrata", "unsupported Strata major version 2");
    }
    {
        std::vector<u8> corrupt = bytes;
        corrupt[6] ^= 0x01u; // minor 2 -> 3 (newer than supported)
        expect_load_error(corrupt, "newer_minor.kstrata", "unsupported Strata minor version 3");
    }
    {
        std::vector<u8> corrupt = bytes;
        corrupt[6] ^= 0x03u; // minor 2 -> 1: older minors pass the shared check
                             // and hit Strata's own legacy rejection.
        expect_load_error(corrupt, "legacy_minor.kstrata",
                          "legacy Strata product; recook to write geometry pages");
    }
}
