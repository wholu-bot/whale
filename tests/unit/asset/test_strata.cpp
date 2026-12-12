#include "test_framework.h"
#include "whale/asset/CookedProductHeader.h"
#include "whale/asset/Strata.h"
#include "whale/asset/StrataFormat.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

namespace {

using namespace whale;

void write_u32_at(std::vector<u8>& bytes, usize offset, u32 value) {
    if (offset + 4 > bytes.size()) {
        return;
    }
    for (u32 index = 0; index < 4; ++index) {
        bytes[offset + index] = static_cast<u8>(value >> (index * 8));
    }
}

void write_u64_at(std::vector<u8>& bytes, usize offset, u64 value) {
    if (offset + 8 > bytes.size()) {
        return;
    }
    for (u32 index = 0; index < 8; ++index) {
        bytes[offset + index] = static_cast<u8>(value >> (index * 8));
    }
}

void write_f32_at(std::vector<u8>& bytes, usize offset, f32 value) {
    write_u32_at(bytes, offset, std::bit_cast<u32>(value));
}

u32 read_u32_at(const std::vector<u8>& bytes, usize offset) {
    u32 value = 0;
    if (offset + 4 > bytes.size()) {
        return value;
    }
    for (u32 index = 0; index < 4; ++index) {
        value |= static_cast<u32>(bytes[offset + index]) << (index * 8);
    }
    return value;
}

u64 read_u64_at(const std::vector<u8>& bytes, usize offset) {
    u64 value = 0;
    if (offset + 8 > bytes.size()) {
        return value;
    }
    for (u32 index = 0; index < 8; ++index) {
        value |= static_cast<u64>(bytes[offset + index]) << (index * 8);
    }
    return value;
}

void write_u16_at(std::vector<u8>& bytes, usize offset, u16 value) {
    if (offset + 2 > bytes.size()) {
        return;
    }
    bytes[offset + 0] = static_cast<u8>(value & 0xFFu);
    bytes[offset + 1] = static_cast<u8>(value >> 8);
}

usize align_up(usize value, usize alignment) {
    return (value + alignment - 1) & ~(alignment - 1);
}

void refresh_strata_hash(std::vector<u8>& bytes);

// Rewrites one page's blob hash, its directory mirror and the page-record
// mirror, then the whole-file hash. Used to test semantic skin checks that sit
// behind the three hash validations.
bool refresh_geometry_page_hash(std::vector<u8>& bytes, u32 page_id) {
    constexpr usize kPageOffsetField = 80;
    constexpr usize kPageCountField = 32;
    constexpr usize kGeometryOffsetField = 120;
    constexpr usize kGeometryDirectoryBytes = 80;
    constexpr usize kPageRecordBytes = 128;
    constexpr usize kGeometryHashField = 52;
    constexpr usize kPageGeometryHashField = 112;
    constexpr usize kBlobHashField = 48;
    const u64 geometry_offset = read_u64_at(bytes, kGeometryOffsetField);
    const u32 page_count = read_u32_at(bytes, kPageCountField);
    if (geometry_offset == 0u || page_id >= page_count) {
        return false;
    }
    const usize directory =
        static_cast<usize>(geometry_offset) + static_cast<usize>(page_id) * kGeometryDirectoryBytes;
    const u64 data_offset = read_u64_at(bytes, directory + 40u);
    const u32 data_bytes = read_u32_at(bytes, directory + 48u);
    const usize geometry_data = align_up(
        static_cast<usize>(geometry_offset) + static_cast<usize>(page_count) * kGeometryDirectoryBytes, 16);
    const usize blob = geometry_data + static_cast<usize>(data_offset);
    if (blob + data_bytes > bytes.size() || data_bytes < asset::kStrataGeometryHeaderSize) {
        return false;
    }
    write_u32_at(bytes, blob + kBlobHashField, 0u);
    asset::Hasher hasher;
    hasher.update(std::span<const u8>(bytes.data() + blob, data_bytes));
    const asset::Hash128 hash = hasher.finish();
    const u32 content_hash = static_cast<u32>(hash.lo ^ (hash.hi >> 32));
    write_u32_at(bytes, blob + kBlobHashField, content_hash);
    write_u32_at(bytes, directory + kGeometryHashField, content_hash);
    const usize page_record = static_cast<usize>(read_u64_at(bytes, kPageOffsetField)) +
                              static_cast<usize>(page_id) * kPageRecordBytes;
    write_u32_at(bytes, page_record + kPageGeometryHashField, content_hash);
    refresh_strata_hash(bytes);
    return true;
}

usize strata_page_data_offset(const std::vector<u8>& bytes) {
    constexpr usize kChildOffsetField = 88;
    constexpr usize kChildCountField = 36;
    return align_up(static_cast<usize>(read_u64_at(bytes, kChildOffsetField)) +
                        static_cast<usize>(read_u32_at(bytes, kChildCountField)) * 4,
                    16);
}

// Recomputes the whole-image hash with the hash fields zeroed, so a test can
// change one header field and still exercise the semantic check behind it.
void refresh_strata_hash(std::vector<u8>& bytes) {
    constexpr usize kHashOffset = 96;
    constexpr usize kHashSize = 16;
    if (bytes.size() < kHashOffset + kHashSize) {
        return;
    }
    for (usize index = 0; index < kHashSize; ++index) {
        bytes[kHashOffset + index] = 0;
    }
    const asset::Hash128 hash = asset::hash128(bytes);
    write_u64_at(bytes, kHashOffset, hash.hi);
    write_u64_at(bytes, kHashOffset + 8, hash.lo);
}

// Appends a resolution x resolution quad grid in the XY plane and returns the
// new LOD covering only those arrays.
asset::CookedMeshLod append_grid(asset::CookedMesh& mesh, u32 resolution, f32 error, f32 screen_size) {
    const u32 first_vertex = static_cast<u32>(mesh.vertices.size());
    const u32 first_index = static_cast<u32>(mesh.indices.size());
    const u32 first_submesh = static_cast<u32>(mesh.submeshes.size());
    for (u32 y = 0; y <= resolution; ++y) {
        for (u32 x = 0; x <= resolution; ++x) {
            asset::MeshVertex vertex;
            vertex.position = {static_cast<f32>(x) / static_cast<f32>(resolution),
                               static_cast<f32>(y) / static_cast<f32>(resolution), 0.0f};
            vertex.normal = {0.0f, 0.0f, 1.0f};
            vertex.uv = {static_cast<f32>(x) / static_cast<f32>(resolution),
                         static_cast<f32>(y) / static_cast<f32>(resolution)};
            mesh.vertices.push_back(vertex);
        }
    }
    const u32 stride = resolution + 1;
    for (u32 y = 0; y < resolution; ++y) {
        for (u32 x = 0; x < resolution; ++x) {
            const u32 v0 = first_vertex + y * stride + x;
            const u32 v1 = v0 + 1;
            const u32 v2 = v0 + stride;
            const u32 v3 = v2 + 1;
            mesh.indices.insert(mesh.indices.end(), {v0, v2, v1, v1, v2, v3});
        }
    }
    mesh.submeshes.push_back(
        asset::CookedSubmesh{first_index, static_cast<u32>(mesh.indices.size()) - first_index, 0, 0});

    asset::CookedMeshLod lod;
    lod.first_vertex = first_vertex;
    lod.vertex_count = static_cast<u32>(mesh.vertices.size()) - first_vertex;
    lod.first_index = first_index;
    lod.index_count = static_cast<u32>(mesh.indices.size()) - first_index;
    lod.first_submesh = first_submesh;
    lod.submesh_count = 1;
    lod.screen_size = screen_size;
    lod.geometric_error = error;
    mesh.lods.push_back(lod);
    return lod;
}

asset::CookedMesh make_lod_grid() {
    asset::CookedMesh mesh;
    append_grid(mesh, 16, 0.0f, 1.0f);
    append_grid(mesh, 8, 0.005f, 0.5f);
    append_grid(mesh, 4, 0.02f, 0.25f);
    append_grid(mesh, 2, 0.08f, 0.125f);
    append_grid(mesh, 1, 0.20f, 0.0625f);
    mesh.bounds_min = {0.0f, 0.0f, 0.0f};
    mesh.bounds_max = {1.0f, 1.0f, 0.0f};
    return mesh;
}

asset::CookedMesh make_skinned_grid() {
    asset::CookedMesh mesh = make_lod_grid();
    mesh.skinned = true;
    for (usize index = 0; index < mesh.vertices.size(); ++index) {
        asset::MeshVertex& vertex = mesh.vertices[index];
        vertex.joints = {0.0f, 1.0f, 2.0f, 3.0f};
        // A deterministic blend that quantizes to a non-trivial set of bytes.
        vertex.weights = index == 0u ? Vec4{0.0f, 0.0f, 0.0f, 0.0f} : Vec4{0.4f, 0.3f, 0.2f, 0.1f};
    }
    return mesh;
}

asset::StrataView make_view(f32 error_px) {
    asset::StrataView view;
    const Vec3 eye{0.5f, 0.5f, 3.0f};
    const Vec3 target{0.5f, 0.5f, 0.0f};
    view.view_projection = Mat4::perspective_rh_zo(1.0471976f, 1.0f, 0.1f, 100.0f) *
                           Mat4::look_at_rh(eye, target, Vec3{0.0f, 1.0f, 0.0f});
    view.eye = eye;
    view.forward = normalize(target - eye);
    view.viewport_height = 720.0f;
    view.tan_half_fov_y = std::tan(1.0471976f * 0.5f);
    view.near_plane = 0.1f;
    view.error_px = error_px;
    return view;
}

} // namespace

TEST_CASE(strata_cluster_partition_is_deterministic_and_bounded) {
    const asset::CookedMesh mesh = make_lod_grid();
    asset::StrataAsset first;
    std::string error;
    REQUIRE(asset::build_cluster_hierarchy(mesh, first, {}, &error));

    asset::StrataAsset second;
    REQUIRE(asset::build_cluster_hierarchy(mesh, second, {}, &error));
    CHECK(asset::encode_strata(first) == asset::encode_strata(second));

    REQUIRE(!first.clusters.empty());
    CHECK(first.pages.size() ==
          (first.clusters.size() + asset::kStrataMaxClustersPerPage - 1) / asset::kStrataMaxClustersPerPage);
    for (const asset::StrataCluster& cluster : first.clusters) {
        CHECK(cluster.index_count > 0);
        CHECK(cluster.index_count <= asset::kStrataMaxClusterTriangles * 3);
        CHECK(cluster.vertex_count <= asset::kStrataMaxClusterVertices);
        CHECK(cluster.index_count % 3 == 0);
        CHECK(cluster.page < first.pages.size());
    }
    for (const asset::StrataPage& page : first.pages) {
        CHECK(page.cluster_count <= asset::kStrataMaxClustersPerPage);
        CHECK(page.max_error >= 0.0f);
        CHECK(page.page_stride == asset::strata_page_stride(first.clusters_per_page));
        CHECK(page.page_capacity == first.clusters_per_page);
    }
    CHECK(first.page_data.size() == first.pages.size() * asset::strata_page_stride(first.clusters_per_page));
    CHECK(asset::validate_strata_for_mesh(mesh, first, &error));
}

TEST_CASE(strata_animation_bounds_margin_expands_and_defaults_off) {
    const asset::CookedMesh mesh = make_lod_grid();
    asset::StrataAsset plain;
    asset::StrataAsset expanded;
    std::string error;
    REQUIRE(asset::build_cluster_hierarchy(mesh, plain, {}, &error));

    asset::StrataBuildOptions options;
    options.animation_bounds_margin = 0.25f;
    REQUIRE(asset::build_cluster_hierarchy(mesh, expanded, options, &error));
    REQUIRE(plain.clusters.size() == expanded.clusters.size());
    CHECK(asset::encode_strata(plain) != asset::encode_strata(expanded));

    bool changed = false;
    for (usize index = 0; index < plain.clusters.size(); ++index) {
        const asset::StrataCluster& a = plain.clusters[index];
        const asset::StrataCluster& b = expanded.clusters[index];
        CHECK(b.bounds_min[0] <= a.bounds_min[0] - 0.24f);
        CHECK(b.bounds_max[0] >= a.bounds_max[0] + 0.24f);
        CHECK(b.radius >= a.radius - 1.0e-4f);
        if (std::abs(b.bounds_min[0] - a.bounds_min[0]) > 1.0e-4f) {
            changed = true;
        }
    }
    CHECK(changed);
}

TEST_CASE(strata_page_payload_round_trips_and_ids_are_deterministic) {
    const asset::CookedMesh mesh = make_lod_grid();
    asset::StrataAsset first;
    std::string error;
    REQUIRE(asset::build_cluster_hierarchy(mesh, first, {}, &error));
    asset::StrataAsset second;
    REQUIRE(asset::build_cluster_hierarchy(mesh, second, {}, &error));

    CHECK(first.pages.size() == second.pages.size());
    REQUIRE(first.page_data.size() == second.page_data.size());
    CHECK(std::memcmp(first.pages.data(), second.pages.data(),
                      first.pages.size() * sizeof(asset::StrataPage)) == 0);
    CHECK(first.page_data == second.page_data);
    CHECK(asset::encode_strata(first) == asset::encode_strata(second));

    const u32 stride = asset::strata_page_stride(first.clusters_per_page);
    CHECK(stride >= sizeof(asset::StrataPageHeader));
    CHECK(stride % asset::kStrataPageSlotAlignment == 0);
    CHECK(first.page_data.size() == first.pages.size() * stride);
    CHECK(!first.page_data.empty());

    u32 root_pages = 0;
    for (u32 page_index = 0; page_index < first.pages.size(); ++page_index) {
        const asset::StrataPage& page = first.pages[page_index];
        CHECK(page.page_id == page_index);
        CHECK(page.page_stride == stride);
        CHECK(page.page_offset == static_cast<u64>(page_index) * stride);
        CHECK(page.page_capacity == first.clusters_per_page);
        CHECK(page.material_count >= 1);
        CHECK(page.index_count > 0);
        CHECK(page.bounds_min[0] <= page.bounds_max[0]);
        CHECK(page.bounds_min[1] <= page.bounds_max[1]);
        CHECK(page.bounds_min[2] <= page.bounds_max[2]);
        CHECK(page.content_hash != 0);
        if ((page.flags & asset::kStrataPageFlagRoot) != 0) {
            ++root_pages;
        }

        asset::StrataPageHeader header;
        std::memcpy(&header, first.page_data.data() + page.page_offset, sizeof(header));
        CHECK(header.page_id == page.page_id);
        CHECK(header.first_cluster == page.first_cluster);
        CHECK(header.cluster_count == page.cluster_count);
        for (u32 local = 0; local < page.cluster_count; ++local) {
            asset::StrataCluster cluster;
            std::memcpy(&cluster,
                        first.page_data.data() + page.page_offset + sizeof(header) +
                            static_cast<usize>(local) * sizeof(asset::StrataCluster),
                        sizeof(cluster));
            REQUIRE(page.first_cluster + local < first.clusters.size());
            CHECK(std::memcmp(&cluster, &first.clusters[page.first_cluster + local], sizeof(cluster)) == 0);
            CHECK(cluster.page == page_index);
        }
    }
    CHECK(root_pages > 0);
    for (const asset::StrataCluster& cluster : first.clusters) {
        bool root = cluster.parent == asset::kStrataNoParent;
        const asset::StrataPage& page = first.pages[cluster.page];
        CHECK((page.flags & asset::kStrataPageFlagRoot) != 0 || !root);
    }

    const std::vector<u8> bytes = asset::encode_strata(first);
    asset::StrataAsset parsed;
    REQUIRE(asset::parse_strata(bytes, parsed, &error));
    CHECK(parsed.pages.size() == first.pages.size());
    CHECK(parsed.page_data == first.page_data);
    CHECK(asset::encode_strata(parsed) == bytes);

    // A corrupted page record and a corrupted payload both fail the payload
    // hash or the record cross-check, after the file hash is refreshed.
    constexpr usize kPageOffsetField = 80;
    const usize page_section = static_cast<usize>(read_u64_at(bytes, kPageOffsetField));
    std::vector<u8> corrupt = bytes;
    write_u32_at(corrupt, page_section + 60u, 0x7FFFFFFFu); // page_id
    refresh_strata_hash(corrupt);
    CHECK(!asset::parse_strata(corrupt, parsed, &error));

    const usize page_data = strata_page_data_offset(bytes);
    corrupt = bytes;
    corrupt[page_data + sizeof(asset::StrataPageHeader) + 4u] ^= 0x80u;
    refresh_strata_hash(corrupt);
    CHECK(!asset::parse_strata(corrupt, parsed, &error));
    CHECK(error.find("page") != std::string::npos);
}

TEST_CASE(strata_page_headers_cover_cluster_index_and_material_ranges) {
    const asset::CookedMesh mesh = make_lod_grid();
    asset::StrataAsset strata;
    std::string error;
    REQUIRE(asset::build_cluster_hierarchy(mesh, strata, {}, &error));

    std::vector<u32> cluster_pages(strata.clusters.size(), asset::kStrataNoParent);
    for (const asset::StrataPage& page : strata.pages) {
        REQUIRE(page.cluster_count > 0);
        u32 first_index = std::numeric_limits<u32>::max();
        u32 last_index = 0;
        u32 material_first = std::numeric_limits<u32>::max();
        u32 material_last = 0;
        u32 level = 0;
        f32 max_error = 0.0f;
        for (u32 local = 0; local < page.cluster_count; ++local) {
            REQUIRE(page.first_cluster + local < strata.clusters.size());
            const asset::StrataCluster& cluster = strata.clusters[page.first_cluster + local];
            CHECK(cluster_pages[page.first_cluster + local] == asset::kStrataNoParent);
            cluster_pages[page.first_cluster + local] = page.page_id;
            first_index = std::min(first_index, cluster.first_index);
            last_index = std::max(last_index, cluster.first_index + cluster.index_count);
            material_first = std::min(material_first, cluster.material_index);
            material_last = std::max(material_last, cluster.material_index);
            level = std::max(level, cluster.level);
            max_error = std::max(max_error, cluster.error);
        }
        CHECK(page.first_index == first_index);
        CHECK(page.index_count == last_index - first_index);
        CHECK(page.material_first == material_first);
        CHECK(page.material_count == material_last - material_first + 1u);
        CHECK(page.level == level);
        CHECK_NEAR(page.max_error, max_error, 1.0e-6f);
    }
    for (const u32 page_id : cluster_pages) {
        CHECK(page_id != asset::kStrataNoParent);
        CHECK(page_id < strata.pages.size());
    }
}

TEST_CASE(strata_geometry_pages_round_trip_and_are_aligned) {
    const asset::CookedMesh mesh = make_lod_grid();
    asset::StrataAsset built;
    std::string error;
    REQUIRE(asset::build_cluster_hierarchy(mesh, built, {}, &error));
    REQUIRE(built.has_geometry());
    CHECK(built.geometry_pages.size() == built.pages.size());
    CHECK(built.geometry_cluster_offsets.size() == built.clusters.size());
    CHECK(!built.geometry_data.empty());

    u64 expected_offset = 0;
    for (u32 page_id = 0; page_id < built.geometry_pages.size(); ++page_id) {
        const asset::StrataGeometryPage& page = built.geometry_pages[page_id];
        const asset::StrataPage& resident = built.pages[page_id];
        CHECK(page.page_id == page_id);
        CHECK(page.first_cluster == resident.first_cluster);
        CHECK(page.cluster_count == resident.cluster_count);
        CHECK(page.data_offset == expected_offset);
        CHECK(page.data_offset % 16u == 0u);
        CHECK(page.data_bytes % 16u == 0u);
        CHECK(page.data_offset + page.data_bytes <= built.geometry_data.size());
        CHECK(resident.geometry_offset == page.data_offset);
        CHECK(resident.geometry_bytes == page.data_bytes);
        CHECK(resident.geometry_alignment == 16u);
        CHECK(page.content_hash != 0u);
        CHECK(page.vertex_stride == asset::kStrataGeometryVertexStride16);
        CHECK(page.index_width == 2u);

        asset::StrataGeometryPageHeader header;
        std::memcpy(&header, built.geometry_data.data() + page.data_offset, sizeof(header));
        CHECK(header.page_id == page_id);
        CHECK(header.vertex_count == page.vertex_count);
        CHECK(header.index_count == page.index_count);
        CHECK(header.vertex_offset ==
              ((asset::kStrataGeometryHeaderSize + page.cluster_count * 4u + 15u) & ~15u));
        CHECK(header.index_offset % 4u == 0u);
        CHECK(header.vertex_offset + page.vertex_count * page.vertex_stride <= page.data_bytes);
        CHECK(header.index_offset + page.index_count * page.index_width <= page.data_bytes);
        CHECK(header.content_hash == page.content_hash);
        CHECK(asset::strata_geometry_blob_bytes(page.cluster_count, page.vertex_count, page.index_count,
                                                page.vertex_stride, page.index_width) == page.data_bytes);
        expected_offset += page.data_bytes;
    }
    CHECK(expected_offset == built.geometry_data.size());

    // The exact file tail is the end of the geometry data section.
    const std::vector<u8> bytes = asset::encode_strata(built);
    asset::StrataAsset parsed;
    REQUIRE(asset::parse_strata(bytes, parsed, &error));
    CHECK(parsed.version_minor == asset::kStrataMinor);
    CHECK(parsed.geometry_pages.size() == built.geometry_pages.size());
    CHECK(parsed.geometry_data == built.geometry_data);
    CHECK(parsed.geometry_cluster_offsets == built.geometry_cluster_offsets);
    CHECK(asset::encode_strata(parsed) == bytes);
    CHECK((parsed.flags & asset::kStrataFlagGeometryPages) != 0u);

    // A corrupted geometry byte (with a refreshed whole-file hash) fails the
    // per-page geometry hash.
    std::vector<u8> corrupt = bytes;
    const usize geometry_tail = corrupt.size() - built.geometry_data.size();
    corrupt[geometry_tail + 12u] ^= 0x10u;
    refresh_strata_hash(corrupt);
    CHECK(!asset::parse_strata(corrupt, parsed, &error));
    CHECK(error.find("geometry") != std::string::npos);

    // Truncating the geometry tail is rejected.
    corrupt = bytes;
    corrupt.resize(bytes.size() - 1u);
    CHECK(!asset::parse_strata(corrupt, parsed, &error));
}

TEST_CASE(strata_geometry_decode_matches_source_within_quantization_bounds) {
    const asset::CookedMesh mesh = make_lod_grid();
    asset::StrataAsset strata;
    std::string error;
    REQUIRE(asset::build_cluster_hierarchy(mesh, strata, {}, &error));

    u32 decoded_page_vertices = 0;
    u32 checked_indices = 0;
    for (u32 page_id = 0; page_id < strata.geometry_pages.size(); ++page_id) {
        const asset::StrataGeometryPage& page = strata.geometry_pages[page_id];
        std::vector<asset::StrataDecodedVertex> decoded;
        REQUIRE(asset::decode_strata_geometry_page(strata, page_id, decoded, &error));
        REQUIRE(decoded.size() == page.vertex_count);
        decoded_page_vertices += static_cast<u32>(decoded.size());

        asset::StrataGeometryPageHeader header;
        std::memcpy(&header, strata.geometry_data.data() + page.data_offset, sizeof(header));
        const u8* blob = strata.geometry_data.data() + page.data_offset;
        const f32 step[3] = {(header.bounds_max[0] - header.bounds_min[0]) / 65535.0f,
                             (header.bounds_max[1] - header.bounds_min[1]) / 65535.0f,
                             (header.bounds_max[2] - header.bounds_min[2]) / 65535.0f};
        const f32 uv_step[2] = {(header.uv_max[0] - header.uv_min[0]) / 65535.0f,
                                (header.uv_max[1] - header.uv_min[1]) / 65535.0f};
        for (u32 cluster_local = 0; cluster_local < page.cluster_count; ++cluster_local) {
            const asset::StrataCluster& cluster = strata.clusters[page.first_cluster + cluster_local];
            const u32 base = strata.geometry_cluster_offsets[page.first_cluster + cluster_local];
            for (u32 offset = 0; offset < cluster.index_count; ++offset) {
                u32 local_index = 0;
                if (page.index_width == 2u) {
                    u16 narrow = 0;
                    std::memcpy(&narrow, blob + header.index_offset + static_cast<usize>(base + offset) * 2u,
                                sizeof(narrow));
                    local_index = narrow;
                } else {
                    std::memcpy(&local_index,
                                blob + header.index_offset + static_cast<usize>(base + offset) * 4u,
                                sizeof(local_index));
                }
                REQUIRE(local_index < decoded.size());
                const asset::StrataDecodedVertex& vertex = decoded[local_index];
                const asset::MeshVertex& source = mesh.vertices[mesh.indices[cluster.first_index + offset]];
                if (page.quantization == asset::kStrataGeometryPositionUnorm16) {
                    CHECK(std::abs(vertex.position.x - source.position.x) <= step[0] * 0.5f + 1.0e-6f);
                    CHECK(std::abs(vertex.position.y - source.position.y) <= step[1] * 0.5f + 1.0e-6f);
                    CHECK(std::abs(vertex.position.z - source.position.z) <= step[2] * 0.5f + 1.0e-6f);
                } else {
                    CHECK_NEAR(vertex.position.x, source.position.x, 1.0e-6f);
                    CHECK_NEAR(vertex.position.y, source.position.y, 1.0e-6f);
                    CHECK_NEAR(vertex.position.z, source.position.z, 1.0e-6f);
                }
                CHECK(dot(vertex.normal, source.normal) >= 0.9994f); // < ~2 degrees
                CHECK(std::abs(vertex.uv.x - source.uv.x) <= uv_step[0] * 0.5f + 1.0e-6f);
                CHECK(std::abs(vertex.uv.y - source.uv.y) <= uv_step[1] * 0.5f + 1.0e-6f);
                CHECK_NEAR(vertex.tangent_sign, source.tangent.w >= 0.0f ? 1.0f : -1.0f, 1.0e-6f);
                ++checked_indices;
            }
        }
    }
    CHECK(decoded_page_vertices > 0u);
    CHECK(checked_indices > 0u);
}

TEST_CASE(strata_geometry_index_width_selection_is_per_page) {
    const asset::CookedMesh mesh = make_lod_grid();
    asset::StrataBuildOptions options;
    options.force_geometry_index32 = true;
    asset::StrataAsset wide;
    std::string error;
    REQUIRE(asset::build_cluster_hierarchy(mesh, wide, options, &error));
    REQUIRE(wide.has_geometry());
    for (const asset::StrataGeometryPage& page : wide.geometry_pages) {
        CHECK(page.index_width == 4u);
        CHECK((page.flags & asset::kStrataGeometryFlagIndex32) != 0u);
    }

    asset::StrataBuildOptions narrow_options;
    asset::StrataAsset narrow;
    REQUIRE(asset::build_cluster_hierarchy(mesh, narrow, narrow_options, &error));
    for (const asset::StrataGeometryPage& page : narrow.geometry_pages) {
        CHECK(page.index_width == 2u);
        CHECK((page.flags & asset::kStrataGeometryFlagIndex32) == 0u);
        CHECK(page.vertex_count <= asset::kStrataGeometryMaxIndex16Vertices);
    }

    // The wide page still decodes and round-trips through the file.
    const std::vector<u8> bytes = asset::encode_strata(wide);
    asset::StrataAsset parsed;
    REQUIRE(asset::parse_strata(bytes, parsed, &error));
    CHECK(parsed.geometry_pages.size() == wide.geometry_pages.size());
    CHECK(parsed.geometry_data == wide.geometry_data);

    // Force the wide position encoding too: the stride and quantization follow.
    asset::StrataBuildOptions position_options;
    position_options.force_geometry_position32 = true;
    asset::StrataAsset position32;
    REQUIRE(asset::build_cluster_hierarchy(mesh, position32, position_options, &error));
    for (const asset::StrataGeometryPage& page : position32.geometry_pages) {
        CHECK(page.vertex_stride == asset::kStrataGeometryVertexStride32);
        CHECK(page.quantization == asset::kStrataGeometryPositionFloat32);
        CHECK((page.flags & asset::kStrataGeometryFlagPosition32) != 0u);
    }
}

TEST_CASE(strata_dag_links_are_monotonic_and_cover_the_mesh) {
    const asset::CookedMesh mesh = make_lod_grid();
    asset::StrataAsset strata;
    std::string error;
    REQUIRE(asset::build_cluster_hierarchy(mesh, strata, {}, &error));

    u32 roots = 0;
    std::vector<u32> child_counts(strata.clusters.size(), 0);
    for (u32 index = 0; index < strata.clusters.size(); ++index) {
        const asset::StrataCluster& cluster = strata.clusters[index];
        if (cluster.parent == asset::kStrataNoParent) {
            ++roots;
            CHECK(cluster.level + 1 == mesh.lods.size());
        } else {
            REQUIRE(cluster.parent < strata.clusters.size());
            const asset::StrataCluster& parent = strata.clusters[cluster.parent];
            CHECK(parent.level == cluster.level + 1);
            CHECK(parent.material_index == cluster.material_index);
            CHECK(parent.error >= cluster.error);
            for (u32 axis = 0; axis < 3; ++axis) {
                CHECK(parent.bounds_min[axis] <= cluster.bounds_min[axis] + 1.0e-5f);
                CHECK(parent.bounds_max[axis] + 1.0e-5f >= cluster.bounds_max[axis]);
            }
        }
        for (u32 child = 0; child < cluster.child_count; ++child) {
            REQUIRE(cluster.child_offset + child < strata.cluster_children.size());
            const u32 child_index = strata.cluster_children[cluster.child_offset + child];
            REQUIRE(child_index < strata.clusters.size());
            CHECK(strata.clusters[child_index].parent == index);
            CHECK(strata.clusters[child_index].level + 1 == cluster.level);
            ++child_counts[child_index];
        }
    }
    CHECK(roots == strata.root_count);
    CHECK(roots > 0);
    for (const u32 count : child_counts) {
        CHECK(count <= 1);
    }
}

TEST_CASE(strata_product_round_trips_and_rejects_corruption) {
    const asset::CookedMesh mesh = make_lod_grid();
    asset::StrataAsset built;
    std::string error;
    REQUIRE(asset::build_cluster_hierarchy(mesh, built, {}, &error));

    const std::vector<u8> bytes = asset::encode_strata(built);
    REQUIRE(!bytes.empty());
    asset::StrataAsset parsed;
    REQUIRE(asset::parse_strata(bytes, parsed, &error));
    CHECK(parsed.clusters.size() == built.clusters.size());
    CHECK(parsed.pages.size() == built.pages.size());
    CHECK(parsed.cluster_children == built.cluster_children);
    CHECK(parsed.root_count == built.root_count);
    CHECK(asset::encode_strata(parsed) == bytes);
    CHECK(asset::validate_strata_for_mesh(mesh, parsed, &error));

    std::vector<u8> corrupt = bytes;
    corrupt[corrupt.size() / 2] ^= 0x40;
    CHECK(!asset::parse_strata(corrupt, parsed, &error));

    corrupt = bytes;
    corrupt.resize(bytes.size() - 1);
    CHECK(!asset::parse_strata(corrupt, parsed, &error));
}

TEST_CASE(strata_cut_error_is_monotonic) {
    const asset::CookedMesh mesh = make_lod_grid();
    asset::StrataAsset strata;
    std::string error;
    REQUIRE(asset::build_cluster_hierarchy(mesh, strata, {}, &error));

    const f32 thresholds[] = {0.05f, 0.5f, 2.0f, 8.0f, 32.0f, 1000.0f};
    std::vector<asset::StrataCut> cuts;
    for (const f32 threshold : thresholds) {
        asset::StrataCut cut;
        REQUIRE(asset::cut_clusters(strata, make_view(threshold), cut, &error));
        cuts.push_back(cut);
    }

    for (usize index = 1; index < cuts.size(); ++index) {
        CHECK(cuts[index].max_error_px >= cuts[index - 1].max_error_px - 1.0e-4f);
        CHECK(cuts[index].triangle_count <= cuts[index - 1].triangle_count);
    }
    CHECK(cuts.front().triangle_count >= cuts.back().triangle_count);
    CHECK(cuts.back().triangle_count > 0);
    CHECK(!cuts.front().clusters.empty());
}

TEST_CASE(strata_cut_skips_clusters_outside_the_frustum) {
    const asset::CookedMesh mesh = make_lod_grid();
    asset::StrataAsset strata;
    std::string error;
    REQUIRE(asset::build_cluster_hierarchy(mesh, strata, {}, &error));

    asset::StrataView behind = make_view(1000.0f);
    behind.eye = {0.5f, 0.5f, -3.0f};
    behind.forward = {0.0f, 0.0f, -1.0f};
    behind.view_projection = Mat4::perspective_rh_zo(1.0471976f, 1.0f, 0.1f, 100.0f) *
                             Mat4::look_at_rh(behind.eye, Vec3{0.5f, 0.5f, -6.0f}, Vec3{0.0f, 1.0f, 0.0f});
    asset::StrataCut cut;
    REQUIRE(asset::cut_clusters(strata, behind, cut, &error));
    CHECK(cut.clusters.empty());
    CHECK(cut.triangle_count == 0u);
}

TEST_CASE(strata_cut_keeps_clusters_the_eye_is_inside) {

    // near plane, because "the sphere is always culled even though the camera may still be inside the
    // volume". The cluster cull has the same defect: the eye walks into the mesh, so the nearest
    // clusters' centres sit at a depth behind the near plane and their radius does not reach back to
    // it, and the frustum test alone drops every one of them - the mesh disappears as the camera
    // enters it. cut_clusters() now keeps a cluster whose world sphere contains the eye.
    const asset::CookedMesh mesh = make_lod_grid();
    asset::StrataAsset strata;
    std::string error;
    REQUIRE(asset::build_cluster_hierarchy(mesh, strata, {}, &error));

    asset::StrataView inside = make_view(0.05f); // fine enough to descend to the leaf clusters
    // The grid lies in the z = 0 plane, and the eye sits 0.02 in front of it - inside the leaf
    // clusters' bounding spheres. The near plane is set past them (2.0 against radii of ~0.5), which
    // is the case the reference engine's fix addresses: the depth rejection culls a sphere that
    // crosses the near plane even though the camera may still be inside the volume.
    inside.eye = {0.5f, 0.5f, 0.02f};
    inside.forward = {0.0f, 0.0f, -1.0f};
    inside.near_plane = 2.0f;
    inside.view_projection = Mat4::perspective_rh_zo(1.0471976f, 1.0f, 2.0f, 100.0f) *
                             Mat4::look_at_rh(inside.eye, Vec3{0.5f, 0.5f, 0.0f}, Vec3{0.0f, 1.0f, 0.0f});
    asset::StrataCut cut;
    REQUIRE(asset::cut_clusters(strata, inside, cut, &error));
    CHECK(!cut.clusters.empty());

    // Every *leaf* whose sphere contains the eye is kept. The eye is on the grid plane, so those
    // leaves' centres sit at a depth behind the near plane and their radius does not reach back to it:
    // without the eye-inside keep they are dropped one by one, while the coarse ancestors (whose
    // radius is large enough to span the near plane) still pass, which is why the coarse-only
    // assertion would not catch the defect.
    const auto contains_eye = [&inside](const asset::StrataCluster& cluster) {
        const Vec3 center{cluster.center[0], cluster.center[1], cluster.center[2]};
        return distance(center, inside.eye) <= std::max(cluster.radius, 1.0e-4f);
    };
    u32 expected_leaves = 0u;
    for (const asset::StrataCluster& cluster : strata.clusters) {
        if (cluster.child_count == 0u && contains_eye(cluster)) {
            ++expected_leaves;
        }
    }
    CHECK(expected_leaves > 0u);
    u32 kept_leaves = 0u;
    for (const u32 index : cut.clusters) {
        if (strata.clusters[index].child_count == 0u && contains_eye(strata.clusters[index])) {
            ++kept_leaves;
        }
    }
    CHECK(kept_leaves == expected_leaves);
}

TEST_CASE(strata_product_rejects_bad_bounds_and_totals) {
    const asset::CookedMesh mesh = make_lod_grid();
    asset::StrataAsset built;
    std::string error;
    REQUIRE(asset::build_cluster_hierarchy(mesh, built, {}, &error));
    const std::vector<u8> bytes = asset::encode_strata(built);

    constexpr usize kRootCount = 40;
    constexpr usize kBoundsMin = 44;
    constexpr usize kBoundsMax = 56;
    constexpr usize kTriangleCount = 68;
    constexpr usize kClusterCount = 28;
    constexpr usize kClusterOffset = 72;

    asset::StrataAsset parsed;
    std::vector<u8> corrupt = bytes;
    write_f32_at(corrupt, kBoundsMin, std::numeric_limits<f32>::quiet_NaN());
    refresh_strata_hash(corrupt);
    CHECK(!asset::parse_strata(corrupt, parsed, &error));
    CHECK(error.find("bounds") != std::string::npos);

    corrupt = bytes;
    write_f32_at(corrupt, kBoundsMin, 100.0f);
    refresh_strata_hash(corrupt);
    CHECK(!asset::parse_strata(corrupt, parsed, &error));

    corrupt = bytes;
    write_f32_at(corrupt, kBoundsMax, std::numeric_limits<f32>::infinity());
    refresh_strata_hash(corrupt);
    CHECK(!asset::parse_strata(corrupt, parsed, &error));

    // The header triangle total must equal the sum of the root clusters.
    corrupt = bytes;
    write_u32_at(corrupt, kTriangleCount, built.triangle_count + 1);
    refresh_strata_hash(corrupt);
    CHECK(!asset::parse_strata(corrupt, parsed, &error));
    CHECK(error.find("triangle total") != std::string::npos);

    corrupt = bytes;
    write_u32_at(corrupt, kRootCount, 0);
    refresh_strata_hash(corrupt);
    CHECK(!asset::parse_strata(corrupt, parsed, &error));
    CHECK(error.find("root count") != std::string::npos);

    // Declared counts and offsets are checked against the real file size; a
    // huge count must fail before any allocation.
    corrupt = bytes;
    write_u32_at(corrupt, kClusterCount, 0xFFFFFFFFu);
    refresh_strata_hash(corrupt);
    CHECK(!asset::parse_strata(corrupt, parsed, &error));

    corrupt = bytes;
    write_u64_at(corrupt, kClusterOffset, 0xFFFFFFF0ull);
    refresh_strata_hash(corrupt);
    CHECK(!asset::parse_strata(corrupt, parsed, &error));
}

// A static mesh keeps the pre-skin byte layout even when its vertex records
// happen to carry non-default joint/weight values: the builder takes the
// CookedMesh::skinned hint, not the attributes.
TEST_CASE(strata_static_geometry_bytes_ignore_skin_attributes) {
    asset::CookedMesh plain = make_lod_grid();
    asset::CookedMesh dirty = make_lod_grid();
    dirty.skinned = false;
    for (asset::MeshVertex& vertex : dirty.vertices) {
        vertex.joints = {3.0f, 2.0f, 1.0f, 0.0f};
        vertex.weights = {0.25f, 0.25f, 0.25f, 0.25f};
    }

    asset::StrataAsset plain_product;
    asset::StrataAsset dirty_product;
    std::string error;
    REQUIRE(asset::build_cluster_hierarchy(plain, plain_product, {}, &error));
    REQUIRE(asset::build_cluster_hierarchy(dirty, dirty_product, {}, &error));
    CHECK(!plain_product.has_skin());
    CHECK(!dirty_product.has_skin());
    CHECK(plain_product.geometry_data == dirty_product.geometry_data);
    CHECK(asset::encode_strata(plain_product) == asset::encode_strata(dirty_product));

    for (const asset::StrataGeometryPage& page : dirty_product.geometry_pages) {
        CHECK((page.flags & asset::kStrataGeometryFlagSkinned) == 0u);
        asset::StrataGeometryPageHeader header;
        std::memcpy(&header, dirty_product.geometry_data.data() + page.data_offset, sizeof(header));
        CHECK(header.skin_offset == 0u);
        CHECK(header.index_offset ==
              ((header.vertex_offset + page.vertex_count * page.vertex_stride + 3u) & ~3u));
        CHECK(asset::strata_geometry_blob_bytes(page.cluster_count, page.vertex_count, page.index_count,
                                                page.vertex_stride, page.index_width,
                                                false) == page.data_bytes);
    }
}

TEST_CASE(strata_skinned_geometry_quantizes_and_round_trips_the_joint_stream) {
    const asset::CookedMesh mesh = make_skinned_grid();
    asset::StrataAsset product;
    std::string error;
    REQUIRE(asset::build_cluster_hierarchy(mesh, product, {}, &error));
    REQUIRE(product.has_geometry());
    REQUIRE(product.has_skin());

    u32 zero_weight_records = 0;
    u32 decoded_records = 0;
    for (const asset::StrataGeometryPage& page : product.geometry_pages) {
        CHECK((page.flags & asset::kStrataGeometryFlagSkinned) != 0u);
        CHECK(page.vertex_stride == asset::kStrataGeometryVertexStride16);
        CHECK(page.data_bytes == asset::strata_geometry_blob_bytes(page.cluster_count, page.vertex_count,
                                                                   page.index_count, page.vertex_stride,
                                                                   page.index_width, true));
        asset::StrataGeometryPageHeader header;
        std::memcpy(&header, product.geometry_data.data() + page.data_offset, sizeof(header));
        CHECK(header.skin_offset != 0u);
        CHECK(header.skin_offset % 4u == 0u);
        CHECK(header.skin_offset >= header.vertex_offset + page.vertex_count * page.vertex_stride);
        CHECK(header.skin_offset + page.vertex_count * asset::kStrataGeometrySkinStride <=
              header.index_offset);
        const u8* blob = product.geometry_data.data() + page.data_offset;
        for (u32 vertex = 0; vertex < page.vertex_count; ++vertex) {
            asset::StrataDecodedSkin decoded;
            REQUIRE(asset::decode_strata_skin(
                header, blob + header.skin_offset + vertex * asset::kStrataGeometrySkinStride, decoded));
            ++decoded_records;
            const f32 sum = decoded.weight_sum();
            if (sum <= 1.0e-6f) {
                ++zero_weight_records;
                for (const f32 weight : decoded.weights) {
                    CHECK_NEAR(weight, 0.0f, 1.0e-7f);
                }
                continue;
            }
            CHECK_NEAR(sum, 1.0f, 1.0e-6f);
            for (u32 influence = 0; influence < asset::kStrataGeometrySkinInfluences; ++influence) {
                CHECK(decoded.joints[influence] < asset::kStrataMaxSkinJoints);
                CHECK(decoded.weights[influence] >= 0.0f);
                CHECK(decoded.weights[influence] <= 1.0f);
            }
            // The source blend is 0.4/0.3/0.2/0.1; largest-remainder UNORM8
            // stays within one byte step of each weight.
            CHECK(std::abs(decoded.weights[0] - 0.4f) <= 1.0f / 255.0f + 1.0e-6f);
            CHECK(std::abs(decoded.weights[1] - 0.3f) <= 1.0f / 255.0f + 1.0e-6f);
            CHECK(std::abs(decoded.weights[2] - 0.2f) <= 1.0f / 255.0f + 1.0e-6f);
            CHECK(std::abs(decoded.weights[3] - 0.1f) <= 1.0f / 255.0f + 1.0e-6f);
        }
    }
    CHECK(decoded_records > 0u);
    CHECK(zero_weight_records == 1u);

    // The section is inside the per-page content hash, so a byte flip in the
    // skin records is rejected before the decoder sees it.
    const std::vector<u8> bytes = asset::encode_strata(product);
    std::vector<u8> corrupt = bytes;
    const asset::StrataGeometryPage& first = product.geometry_pages.front();
    const usize geometry_tail = corrupt.size() - product.geometry_data.size();
    const u32 skin_offset = read_u32_at(corrupt, geometry_tail + first.data_offset + 92u);
    REQUIRE(skin_offset != 0u);
    corrupt[geometry_tail + first.data_offset + skin_offset + 0u] ^= 0x01u;
    // Refresh only the whole-file hash: the per-page blob hash must still catch
    // the skin byte before the joint decoder sees it.
    refresh_strata_hash(corrupt);
    asset::StrataAsset parsed;
    CHECK(!asset::parse_strata(corrupt, parsed, &error));
    CHECK(error.find("geometry blob hash") != std::string::npos);
}

TEST_CASE(strata_skinned_geometry_rejects_joint_indices_outside_the_palette) {
    asset::CookedMesh bad = make_skinned_grid();
    bad.vertices[0].weights = {1.0f, 0.0f, 0.0f, 0.0f};
    bad.vertices[0].joints = {200.0f, 0.0f, 0.0f, 0.0f};
    asset::StrataAsset product;
    std::string error;
    CHECK(!asset::build_cluster_hierarchy(bad, product, {}, &error));
    CHECK(error.find("joint") != std::string::npos);

    // A corrupt parsed record is rejected even when all three hashes agree.
    const asset::CookedMesh mesh = make_skinned_grid();
    REQUIRE(asset::build_cluster_hierarchy(mesh, product, {}, &error));
    CHECK((product.flags & asset::kStrataFlagSkinPages) != 0u);
    std::vector<u8> bytes = asset::encode_strata(product);
    {
        asset::StrataAsset parsed;
        REQUIRE(asset::parse_strata(bytes, parsed, &error));
        CHECK((parsed.flags & asset::kStrataFlagSkinPages) != 0u);
        CHECK(parsed.has_skin());
    }
    const asset::StrataGeometryPage& first = product.geometry_pages.front();
    const usize geometry_tail = bytes.size() - product.geometry_data.size();
    const usize blob = geometry_tail + first.data_offset;
    asset::StrataGeometryPageHeader header;
    std::memcpy(&header, bytes.data() + blob, sizeof(header));
    usize bad_record = 0;
    while (bad_record < first.vertex_count &&
           bytes[blob + header.skin_offset + bad_record * asset::kStrataGeometrySkinStride + 8u] == 0u) {
        ++bad_record;
    }
    REQUIRE(bad_record < first.vertex_count);
    write_u16_at(bytes, blob + header.skin_offset + bad_record * asset::kStrataGeometrySkinStride, 200u);
    REQUIRE(refresh_geometry_page_hash(bytes, 0u));
    asset::StrataAsset parsed;
    CHECK(!asset::parse_strata(bytes, parsed, &error));
    CHECK(error.find("joint") != std::string::npos);

    // A skin flag with a zero section offset is a layout mismatch.
    bytes = asset::encode_strata(product);
    std::memcpy(&header, bytes.data() + blob, sizeof(header));
    write_u32_at(bytes, blob + 92u, 0u);
    // Zeroing the offset changes the blob bytes, so rebuild all mirror hashes.
    REQUIRE(refresh_geometry_page_hash(bytes, 0u));
    CHECK(!asset::parse_strata(bytes, parsed, &error));
    CHECK(error.find("skin") != std::string::npos);

    // The header skin flag and the page flags must agree.
    bytes = asset::encode_strata(product);
    const u32 flags = read_u32_at(bytes, 12u);
    write_u32_at(bytes, 12u, flags & ~asset::kStrataFlagSkinPages);
    refresh_strata_hash(bytes);
    CHECK(!asset::parse_strata(bytes, parsed, &error));
    CHECK(error.find("skin header flag") != std::string::npos);
}

// The shared cooked-product header prologue. Every parser in this module used to spell out its own
// copy of the same six checks; these gates pin the shared one, because a mistake here is shared by
// every parser that calls it: the message each caller would have written is unchanged, and the
// checks stay in the original order (too small, over budget, magic, major, minor newer, header size).

TEST_CASE(cooked_header_shared_prologue_accepts_a_matching_header) {
    // A span the size of the header, with every field equal to the rule's, passes and leaves the
    // error string untouched (a caller only reports it on failure).
    const asset::CookedHeaderRule rule{"demo", 0x44454D4Fu, {}, 3u, 7u, 64u, 4096u};
    const std::vector<u8> bytes(64u, 0u);
    std::vector<u8> mutable_bytes = bytes;
    asset::CookedHeaderValues values;
    values.magic = 0x44454D4Fu;
    values.major = 3u;
    values.minor = 7u;
    values.header_size = 64u;
    values.file_size = 64u;
    std::string error = "untouched";
    CHECK(asset::validate_cooked_header(mutable_bytes, rule, values, error));
    CHECK(error == "untouched");

    // An older minor is accepted here (three parsers accept it; only Strata rejects it, at its own
    // call site), and a zero budget means "no cap", so a 4096-byte product passes.
    values.minor = 2u;
    CHECK(asset::validate_cooked_header(mutable_bytes, rule, values, error));
    asset::CookedHeaderRule uncapped = rule;
    uncapped.max_bytes = 0u;
    CHECK(asset::validate_cooked_header(mutable_bytes, uncapped, values, error));
}

TEST_CASE(cooked_header_shared_prologue_reports_each_failure_in_order) {
    asset::CookedHeaderRule rule{"demo", 0x44454D4Fu, {}, 3u, 7u, 64u, 4096u};
    asset::CookedHeaderValues good;
    good.magic = 0x44454D4Fu;
    good.major = 3u;
    good.minor = 7u;
    good.header_size = 64u;
    good.file_size = 64u;
    std::string error;

    // Too small is reported before anything else is even read.
    std::vector<u8> short_bytes(32u, 0u);
    CHECK(!asset::validate_cooked_header(short_bytes, rule, good, error));
    CHECK(error == "demo is smaller than its header");

    // Over budget comes next, and only when the rule sets one.
    std::vector<u8> over(5000u, 0u);
    CHECK(!asset::validate_cooked_header(over, rule, good, error));
    CHECK(error == "demo exceeds the size budget");
    rule.max_bytes = 0u; // the rest of this case exercises the field checks, so drop the cap
    std::vector<u8> big(5000u, 0u);
    CHECK(asset::validate_cooked_header(big, rule, good, error));

    // Each remaining failure names the field and the value the caller wrote.
    asset::CookedHeaderValues values = good;
    values.magic = 0x12345678u;
    CHECK(!asset::validate_cooked_header(big, rule, values, error));
    CHECK(error == "demo magic mismatch");

    values = good;
    values.major = 9u;
    CHECK(!asset::validate_cooked_header(big, rule, values, error));
    CHECK(error == "unsupported demo major version 9");

    values = good;
    values.minor = 12u;
    CHECK(!asset::validate_cooked_header(big, rule, values, error));
    CHECK(error == "unsupported demo minor version 12");

    values = good;
    values.header_size = 32u;
    CHECK(!asset::validate_cooked_header(big, rule, values, error));
    CHECK(error == "demo header size mismatch");

    // A byte-array magic is compared as bytes, not as a word: the same value written as a u64 magic
    // must not pass, and the eight literal bytes must.
    const std::vector<u8> bloom{0x42, 0x4Cu, 0x4Fu, 0x4Fu, 0x4Du, 0x00u, 0x00u, 0x00u};
    asset::CookedHeaderRule bytes_rule = rule;
    bytes_rule.magic_bytes = std::span<const u8>(bloom);
    std::vector<u8> with_bytes = big;
    std::copy(bloom.begin(), bloom.end(), with_bytes.begin());
    values = good;
    values.magic = 0;
    CHECK(asset::validate_cooked_header(with_bytes, bytes_rule, values, error));
    std::vector<u8> wrong_bytes = with_bytes;
    wrong_bytes[1] = 0x58u;
    CHECK(!asset::validate_cooked_header(wrong_bytes, bytes_rule, values, error));
    CHECK(error == "demo magic mismatch");
}

// frustum_planes(): the six planes are {left, right, bottom, top, near, far}
// in that order, normalised, with the inside of the frustum on the
// non-negative side (the convention sphere_visible() consumes). The identity
// view-projection is the box -1<=x<=1, -1<=y<=1, 0<=z<=1, so every plane
// vector is known exactly.
TEST_CASE(strata_frustum_planes_identity_matrix) {
    const std::array<Vec4, 6> planes = asset::frustum_planes(Mat4::identity());
    const std::array<Vec4, 6> expected = {Vec4{1.0f, 0.0f, 0.0f, 1.0f}, Vec4{-1.0f, 0.0f, 0.0f, 1.0f},
                                          Vec4{0.0f, 1.0f, 0.0f, 1.0f}, Vec4{0.0f, -1.0f, 0.0f, 1.0f},
                                          Vec4{0.0f, 0.0f, 1.0f, 0.0f}, Vec4{0.0f, 0.0f, -1.0f, 1.0f}};
    for (usize index = 0; index < planes.size(); ++index) {
        CHECK_NEAR(planes[index].x, expected[index].x, 1.0e-6f);
        CHECK_NEAR(planes[index].y, expected[index].y, 1.0e-6f);
        CHECK_NEAR(planes[index].z, expected[index].z, 1.0e-6f);
        CHECK_NEAR(planes[index].w, expected[index].w, 1.0e-6f);
    }

    const auto plane_distance = [](const Vec4& plane, const Vec3& point) {
        return plane.x * point.x + plane.y * point.y + plane.z * point.z + plane.w;
    };
    const Vec3 inside{0.0f, 0.0f, 0.5f};
    for (const Vec4& plane : planes) {
        CHECK(plane_distance(plane, inside) >= 0.0f);
    }
    // One point past each face, paired with the plane index it must violate:
    // 0 left, 1 right, 2 bottom, 3 top, 4 near, 5 far.
    const std::array<Vec3, 6> outside = {Vec3{-2.0f, 0.0f, 0.5f}, Vec3{2.0f, 0.0f, 0.5f},
                                         Vec3{0.0f, -2.0f, 0.5f}, Vec3{0.0f, 2.0f, 0.5f},
                                         Vec3{0.0f, 0.0f, -0.5f}, Vec3{0.0f, 0.0f, 2.0f}};
    for (usize index = 0; index < outside.size(); ++index) {
        CHECK(plane_distance(planes[index], outside[index]) < 0.0f);
    }
}

// The same contract through a real perspective matrix: fov 90 degrees
// (half-width equals depth), aspect 1, near 0.5, far 10, eye at (0,0,5)
// looking down -Z. At depth d the frustum spans x and y in +/-d around the
// axis, and the near/far planes pass through z = 4.5 and z = -5.
TEST_CASE(strata_frustum_planes_perspective_look_at) {
    const Vec3 eye{0.0f, 0.0f, 5.0f};
    const Mat4 view_projection = Mat4::perspective_rh_zo(1.5707963f, 1.0f, 0.5f, 10.0f) *
                                 Mat4::look_at_rh(eye, Vec3{0.0f, 0.0f, 0.0f}, Vec3{0.0f, 1.0f, 0.0f});
    const std::array<Vec4, 6> planes = asset::frustum_planes(view_projection);
    for (const Vec4& plane : planes) {
        const f32 length = std::sqrt(plane.x * plane.x + plane.y * plane.y + plane.z * plane.z);
        CHECK_NEAR(length, 1.0f, 1.0e-5f);
    }
    const auto plane_distance = [](const Vec4& plane, const Vec3& point) {
        return plane.x * point.x + plane.y * point.y + plane.z * point.z + plane.w;
    };
    // The near plane contains the point 0.5 in front of the eye and the far
    // plane the point 10 in front of it.
    CHECK_NEAR(plane_distance(planes[4], Vec3{0.0f, 0.0f, 4.5f}), 0.0f, 2.0e-3f);
    CHECK_NEAR(plane_distance(planes[5], Vec3{0.0f, 0.0f, -5.0f}), 0.0f, 2.0e-3f);

    const auto inside_all = [&planes](const Vec3& point) {
        for (const Vec4& plane : planes) {
            if (plane.x * point.x + plane.y * point.y + plane.z * point.z + plane.w < -1.0e-4f) {
                return false;
            }
        }
        return true;
    };
    CHECK(inside_all(Vec3{0.0f, 0.0f, 0.0f}));
    CHECK(inside_all(Vec3{0.0f, 0.0f, 4.0f}));
    CHECK(inside_all(Vec3{4.0f, 0.0f, 0.0f}));
    CHECK(inside_all(Vec3{-4.0f, 3.0f, 0.0f}));

    const auto violates = [&planes](usize index, const Vec3& point) {
        const Vec4& plane = planes[index];
        return plane.x * point.x + plane.y * point.y + plane.z * point.z + plane.w < 0.0f;
    };
    CHECK(violates(1u, Vec3{6.0f, 0.0f, 0.0f}));   // right of the frustum at depth 5
    CHECK(violates(0u, Vec3{-6.0f, 0.0f, 0.0f}));  // left
    CHECK(violates(3u, Vec3{0.0f, 6.0f, 0.0f}));   // top
    CHECK(violates(2u, Vec3{0.0f, -6.0f, 0.0f}));  // bottom
    CHECK(violates(4u, Vec3{0.0f, 0.0f, 4.9f}));   // closer than the near plane
    CHECK(violates(4u, Vec3{0.0f, 0.0f, 6.0f}));   // behind the eye
    CHECK(violates(5u, Vec3{0.0f, 0.0f, -20.0f})); // past the far plane
}

// sphere_visible(): visible iff every frustum plane's signed distance to
// the centre is >= -radius (the strict "< -radius" rejection makes an
// exactly tangent sphere visible). The oracle below is priced from the hand
// planes of the identity view-projection -- the box -1<=x<=1, -1<=y<=1,
// 0<=z<=1 already pinned by strata_frustum_planes_identity_matrix -- not by
// calling frustum_planes() again. Distances: left x+1, right 1-x, bottom
// y+1, top 1-y, near z, far 1-z.
TEST_CASE(strata_sphere_visible_identity_box_against_hand_planes) {
    const std::array<Vec4, 6> hand_planes = {Vec4{1.0f, 0.0f, 0.0f, 1.0f}, Vec4{-1.0f, 0.0f, 0.0f, 1.0f},
                                             Vec4{0.0f, 1.0f, 0.0f, 1.0f}, Vec4{0.0f, -1.0f, 0.0f, 1.0f},
                                             Vec4{0.0f, 0.0f, 1.0f, 0.0f}, Vec4{0.0f, 0.0f, -1.0f, 1.0f}};
    const auto oracle_visible = [&hand_planes](const Vec3& center, f32 radius) {
        for (const Vec4& plane : hand_planes) {
            if (plane.x * center.x + plane.y * center.y + plane.z * center.z + plane.w < -radius) {
                return false;
            }
        }
        return true;
    };

    struct Case {
        Vec3 center;
        f32 radius;
        bool expected;
    };
    const Case cases[] = {
        {{0.0f, 0.0f, 0.5f}, 0.0f, true},     // point strictly inside
        {{1.0f, 1.0f, 1.0f}, 0.0f, true},     // corner point: three distances exactly 0
        {{-1.5f, 0.0f, 0.5f}, 0.4f, false},   // left distance -0.5 misses by 0.1
        {{-1.5f, 0.0f, 0.5f}, 0.5f, true},    // exactly tangent to the left plane
        {{-1.5f, 0.0f, 0.5f}, 0.6f, true},    // overlaps through the left plane
        {{2.0f, 0.0f, 0.5f}, 1.0f, true},     // exactly tangent to the right plane
        {{2.0f, 0.0f, 0.5f}, 0.999f, false},  // 0.001 short of the right plane
        {{-2.0f, 0.0f, 0.5f}, 0.0f, false},   // point past the left face
        {{2.0f, 0.0f, 0.5f}, 0.0f, false},    // point past the right face
        {{0.0f, -2.0f, 0.5f}, 0.0f, false},   // point past the bottom face
        {{0.0f, 2.0f, 0.5f}, 0.0f, false},    // point past the top face
        {{0.0f, 0.0f, -0.5f}, 0.0f, false},   // point before the near plane
        {{0.0f, 0.0f, 2.0f}, 0.0f, false},    // point past the far plane
        {{0.0f, 0.0f, -0.25f}, 0.25f, true},  // exactly tangent to the near plane
        {{0.0f, 0.0f, 1.25f}, 0.25f, true},   // exactly tangent to the far plane
        // Centre outside two faces at once (left and bottom distances both
        // -0.5): the per-plane rule -- a conservative culling test, not an
        // exact sphere/box intersection -- still reports visible at r=0.6.
        {{-1.5f, -1.5f, 0.5f}, 0.6f, true},
        {{10.0f, 10.0f, 10.0f}, 1.0f, false}, // far outside several faces
        {{0.0f, 0.0f, 0.5f}, 10.0f, true},    // huge sphere covers every plane
    };
    for (const Case& test_case : cases) {
        CHECK(oracle_visible(test_case.center, test_case.radius) == test_case.expected);
        CHECK(asset::sphere_visible(Mat4::identity(), test_case.center, test_case.radius) ==
              test_case.expected);
    }

    // Sweep: the hand-plane oracle and the function must agree everywhere,
    // not only at the hand-picked anchors above.
    const f32 coords[] = {-2.0f, -1.5f, -1.0f, -0.5f, 0.0f, 0.5f, 1.0f, 1.5f, 2.0f};
    const f32 radii[] = {0.0f, 0.25f, 0.5f, 1.0f, 2.0f};
    for (const f32 x : coords) {
        for (const f32 y : coords) {
            for (const f32 z : {-0.5f, 0.0f, 0.5f, 1.0f, 1.5f}) {
                for (const f32 radius : radii) {
                    const Vec3 center{x, y, z};
                    CHECK(asset::sphere_visible(Mat4::identity(), center, radius) ==
                          oracle_visible(center, radius));
                }
            }
        }
    }
}

// The same rule through the perspective matrix of
// strata_frustum_planes_perspective_look_at (eye (0,0,5) looking down -Z,
// fov 90, near 0.5, far 10): at depth d=5-z the side planes sit at
// x,y in +/-d, the near plane passes through z=4.5 (distance 4.5-z) and
// the far plane through z=-5 (distance z+5). Side distances are normalised
// by 1/sqrt(2), so x=6 at z=0 is 1/sqrt(2) past the right plane.
TEST_CASE(strata_sphere_visible_perspective_look_at) {
    const Vec3 eye{0.0f, 0.0f, 5.0f};
    const Mat4 view_projection = Mat4::perspective_rh_zo(1.5707963f, 1.0f, 0.5f, 10.0f) *
                                 Mat4::look_at_rh(eye, Vec3{0.0f, 0.0f, 0.0f}, Vec3{0.0f, 1.0f, 0.0f});
    struct Case {
        Vec3 center;
        f32 radius;
        bool expected;
    };
    const Case cases[] = {
        {{0.0f, 0.0f, 0.0f}, 0.0f, true},     // on the axis, well inside
        {{0.0f, 0.0f, 4.5f}, 0.0f, true},     // point exactly on the near plane
        {{0.0f, 0.0f, 4.6f}, 0.0f, false},    // between eye and near plane (distance -0.1)
        {{0.0f, 0.0f, 4.6f}, 0.2f, true},     // sphere crosses the near plane
        // On the far plane in exact pi/2 geometry; the truncated fov
        // constant leaves the point ~4e-6 past it, so a 0.01 sphere is the
        // honest tangency probe here (the near plane above is exact).
        {{0.0f, 0.0f, -5.0f}, 0.01f, true},
        {{0.0f, 0.0f, -6.0f}, 0.0f, false},   // point past the far plane (distance -1)
        {{0.0f, 0.0f, -6.0f}, 2.0f, true},    // sphere crosses the far plane
        {{5.0f, 0.0f, 0.0f}, 0.01f, true},    // on the right plane at depth 5 (same epsilon caveat)
        {{6.0f, 0.0f, 0.0f}, 0.5f, false},    // right distance -1/sqrt(2) ~ -0.707 < -0.5
        {{6.0f, 0.0f, 0.0f}, 1.0f, true},     // sphere crosses the right plane
        {{-6.0f, 0.0f, 0.0f}, 1.0f, true},    // symmetric, through the left plane
        {{0.0f, 6.0f, 0.0f}, 1.0f, true},     // through the top plane
        {{0.0f, -6.0f, 0.0f}, 0.5f, false},   // short of the bottom plane
        {{0.0f, 0.0f, 6.0f}, 1.0f, false},    // behind the eye: near distance -1.5
    };
    for (const Case& test_case : cases) {
        CHECK(asset::sphere_visible(view_projection, test_case.center, test_case.radius) ==
              test_case.expected);
    }
}

// Degenerate view-projection: the zero matrix. No header contract covers it
// (a genuine view-projection yields normalised planes), but the
// implementation defines the outcome -- frustum_planes() skips the
// normalisation when the normal's length squared is not > 1e-20, leaving
// the zero rows untouched -- so pin exactly that behaviour.
TEST_CASE(strata_frustum_planes_zero_matrix_degenerate) {
    const std::array<Vec4, 6> planes = asset::frustum_planes(Mat4::zero());
    for (const Vec4& plane : planes) {
        CHECK(plane.x == 0.0f);
        CHECK(plane.y == 0.0f);
        CHECK(plane.z == 0.0f);
        CHECK(plane.w == 0.0f);
    }
    // Every zero plane has distance 0, which is never < -radius for a
    // non-negative radius, so no centre is culled by a zero matrix.
    CHECK(asset::sphere_visible(Mat4::zero(), Vec3{1000.0f, 0.0f, 1000.0f}, 0.1f));
    CHECK(asset::sphere_visible(Mat4::zero(), Vec3{}, 0.0f));
}

// projected_cluster_error_px(): error_px = (error * scale) *
// (viewport_height / (2 * tan_half_fov_y)) / max(depth - radius * scale,
// max(near * 0.5, 1e-4)), where depth is the forward-axis distance from the
// eye to the model-transformed centre and scale is the largest model column
// length. Every case below is priced by hand from that definition.
TEST_CASE(strata_projected_cluster_error_px_matches_hand_projection) {
    asset::StrataCluster cluster;
    cluster.center = {0.0f, 0.0f, -10.0f};
    cluster.radius = 1.0f;
    cluster.error = 0.2f;
    // Identity model: depth 10, denominator 10 - 1 = 9, pixels-per-unit
    // 720 / (2 * 0.5) = 720, so 0.2 * 720 / 9 = 16 px.
    f32 world_radius = -1.0f;
    CHECK_NEAR(asset::projected_cluster_error_px(cluster, Vec3{0.0f, 0.0f, 0.0f}, Vec3{0.0f, 0.0f, -1.0f},
                                                  720.0f, 0.5f, 0.1f, Mat4::identity(), &world_radius),
               16.0f, 1.0e-4f);
    CHECK_NEAR(world_radius, 1.0f, 1.0e-6f);
    CHECK_NEAR(asset::projected_cluster_error_px(cluster, Vec3{0.0f, 0.0f, 0.0f}, Vec3{0.0f, 0.0f, -1.0f},
                                                  720.0f, 0.5f, 0.1f),
               16.0f, 1.0e-4f);
    // Depth is the component along forward, not the Euclidean distance: a
    // centre 100 units to the side at the same forward depth prices the same.
    cluster.center = {100.0f, 0.0f, -10.0f};
    CHECK_NEAR(asset::projected_cluster_error_px(cluster, Vec3{0.0f, 0.0f, 0.0f}, Vec3{0.0f, 0.0f, -1.0f},
                                                  720.0f, 0.5f, 0.1f),
               16.0f, 1.0e-4f);
    // A non-unit forward is normalised before the depth projection.
    CHECK_NEAR(asset::projected_cluster_error_px(cluster, Vec3{0.0f, 0.0f, 0.0f}, Vec3{0.0f, 0.0f, -2.5f},
                                                  720.0f, 0.5f, 0.1f),
               16.0f, 1.0e-4f);
    // The tan floor: tan_half_fov_y below 1e-4 prices exactly like 1e-4.
    const f32 floored = asset::projected_cluster_error_px(cluster, Vec3{0.0f, 0.0f, 0.0f},
                                                           Vec3{0.0f, 0.0f, -1.0f}, 720.0f, 0.0f, 0.1f);
    const f32 at_floor = asset::projected_cluster_error_px(cluster, Vec3{0.0f, 0.0f, 0.0f},
                                                            Vec3{0.0f, 0.0f, -1.0f}, 720.0f, 1.0e-4f, 0.1f);
    CHECK(floored == at_floor);

    // Zero geometric error projects to zero pixels wherever the cluster sits.
    cluster.error = 0.0f;
    CHECK(asset::projected_cluster_error_px(cluster, Vec3{0.0f, 0.0f, 0.0f}, Vec3{0.0f, 0.0f, -1.0f}, 720.0f,
                                             0.5f, 0.1f) == 0.0f);
    cluster.error = 0.2f;

    // Behind the eye the depth clamps to 0, the radius-behind-eye denominator
    // goes negative and the near-plane floor (near * 0.5) takes over:
    // 0.2 * 720 / 0.05 = 2880 px. With near = 0 the 1e-4 floor governs
    // instead, identical to near = 0.0002 (whose half is exactly 1e-4).
    cluster.center = {0.0f, 0.0f, 5.0f};
    CHECK_NEAR(asset::projected_cluster_error_px(cluster, Vec3{0.0f, 0.0f, 0.0f}, Vec3{0.0f, 0.0f, -1.0f},
                                                  720.0f, 0.5f, 0.1f),
               2880.0f, 1.0e-3f);
    const f32 absolute_floor = asset::projected_cluster_error_px(cluster, Vec3{0.0f, 0.0f, 0.0f},
                                                                  Vec3{0.0f, 0.0f, -1.0f}, 720.0f, 0.5f, 0.0f);
    const f32 half_at_floor = asset::projected_cluster_error_px(cluster, Vec3{0.0f, 0.0f, 0.0f},
                                                                 Vec3{0.0f, 0.0f, -1.0f}, 720.0f, 0.5f, 0.0002f);
    CHECK(absolute_floor == half_at_floor);
    CHECK(absolute_floor > 100.0f * 2880.0f);

    // Model scale/translation: scale (2,3,4) under translation (1,2,3) has
    // column lengths 2, 3, 4 so the scale is 4 (the largest column, not the
    // first); the centre (0,0,0) lands at (1,2,3). Eye at (1,2,13): depth
    // 10, world radius 2 * 4 = 8, denominator 2, pixels-per-unit
    // 1000 / (2 * 0.5) = 1000, error 0.1 * 4 = 0.4, so 0.4 * 1000 / 2 = 200.
    cluster.center = {0.0f, 0.0f, 0.0f};
    cluster.radius = 2.0f;
    cluster.error = 0.1f;
    const Mat4 model = Mat4::translation(Vec3{1.0f, 2.0f, 3.0f}) * Mat4::scale(Vec3{2.0f, 3.0f, 4.0f});
    world_radius = -1.0f;
    CHECK_NEAR(asset::projected_cluster_error_px(cluster, Vec3{1.0f, 2.0f, 13.0f}, Vec3{0.0f, 0.0f, -1.0f},
                                                  1000.0f, 0.5f, 0.1f, model, &world_radius),
               200.0f, 1.0e-3f);
    CHECK_NEAR(world_radius, 8.0f, 1.0e-6f);
}

// affected_triangles(): the total over root clusters only (parent ==
// kStrataNoParent), each contributing index_count / 3 with integer
// truncation. Children carry the same triangles as their ancestors, so
// counting them would multiply-count the mesh.
TEST_CASE(strata_affected_triangles_counts_roots_only) {
    asset::StrataAsset product;
    CHECK(product.affected_triangles() == 0u);

    const auto add_cluster = [&product](u32 parent, u32 index_count) {
        asset::StrataCluster cluster;
        cluster.parent = parent;
        cluster.index_count = index_count;
        product.clusters.push_back(cluster);
    };
    add_cluster(asset::kStrataNoParent, 9u);  // root: 3
    add_cluster(0u, 12u);                     // child of 0: ignored
    add_cluster(asset::kStrataNoParent, 1u);  // root: 0 (truncation)
    add_cluster(asset::kStrataNoParent, 7u);  // root: 2 (truncation)
    add_cluster(2u, 6u);                      // child of 2: ignored
    CHECK(product.affected_triangles() == 5u);

    asset::StrataAsset children_only;
    asset::StrataCluster child;
    child.parent = 0u;
    child.index_count = 30u;
    children_only.clusters.push_back(child);
    CHECK(children_only.affected_triangles() == 0u);
}

// decode_strata_vertex(): hand-packed records priced from the documented
// byte layout (Strata.cpp, encode_strata_vertex) rather than through the
// builder/parse round-trip the geometry-page cases above already cover.
// UNORM16 (16 B): pos u16 x3 at 0, octahedral normal i16 x2 at 6, uv u16 x2
// at 10, tangent-sign byte at 14. FLOAT32 (24 B): pos f32 x3 at 0, normal
// at 12, uv at 16, tangent-sign byte at 20.
TEST_CASE(strata_decode_vertex_handpacked_unorm16_float32_and_rejects) {
    asset::StrataGeometryPageHeader header;
    header.bounds_min[0] = -1.0f;
    header.bounds_min[1] = -2.0f;
    header.bounds_min[2] = 3.0f;
    header.bounds_max[0] = 1.0f;
    header.bounds_max[1] = 2.0f;
    header.bounds_max[2] = 5.0f;
    header.uv_min[0] = 10.0f;
    header.uv_min[1] = 20.0f;
    header.uv_max[0] = 11.0f;
    header.uv_max[1] = 22.0f;

    std::vector<u8> record(16u, 0u);
    write_u16_at(record, 0u, 0u);      // x -> bounds_min
    write_u16_at(record, 2u, 65535u);  // y -> bounds_max
    write_u16_at(record, 4u, 0u);      // z -> bounds_min
    write_u16_at(record, 10u, 0u);     // uv.x -> uv_min
    write_u16_at(record, 12u, 65535u); // uv.y -> uv_max
    record[14] = 1u;                   // tangent sign +
    asset::StrataDecodedVertex decoded;
    REQUIRE(asset::decode_strata_vertex(header, record.data(), decoded));
    CHECK_NEAR(decoded.position.x, -1.0f, 1.0e-6f);
    CHECK_NEAR(decoded.position.y, 2.0f, 1.0e-6f);
    CHECK_NEAR(decoded.position.z, 3.0f, 1.0e-6f);
    CHECK_NEAR(decoded.normal.x, 0.0f, 1.0e-6f);
    CHECK_NEAR(decoded.normal.y, 0.0f, 1.0e-6f);
    CHECK_NEAR(decoded.normal.z, 1.0f, 1.0e-6f);
    CHECK_NEAR(decoded.uv.x, 10.0f, 1.0e-6f);
    CHECK_NEAR(decoded.uv.y, 22.0f, 1.0e-6f);
    CHECK_NEAR(decoded.tangent_sign, 1.0f, 1.0e-6f);

    // Mid-range position code interpolates linearly; normal (32767, 0)
    // decodes to +X; a zero tangent byte is the -1 sign.
    std::vector<u8> record_x(16u, 0u);
    write_u16_at(record_x, 0u, 65535u);
    write_u16_at(record_x, 2u, 0u);
    write_u16_at(record_x, 4u, 32767u);
    write_u16_at(record_x, 6u, std::bit_cast<u16>(static_cast<i16>(32767)));
    write_u16_at(record_x, 10u, 65535u);
    write_u16_at(record_x, 12u, 0u);
    record_x[14] = 0u;
    REQUIRE(asset::decode_strata_vertex(header, record_x.data(), decoded));
    CHECK_NEAR(decoded.position.x, 1.0f, 1.0e-6f);
    CHECK_NEAR(decoded.position.y, -2.0f, 1.0e-6f);
    CHECK_NEAR(decoded.position.z, 3.0f + (32767.0f / 65535.0f) * 2.0f, 1.0e-5f);
    CHECK_NEAR(decoded.normal.x, 1.0f, 1.0e-6f);
    CHECK_NEAR(decoded.normal.y, 0.0f, 1.0e-6f);
    CHECK_NEAR(decoded.normal.z, 0.0f, 1.0e-6f);
    CHECK_NEAR(decoded.uv.x, 11.0f, 1.0e-6f);
    CHECK_NEAR(decoded.uv.y, 20.0f, 1.0e-6f);
    CHECK_NEAR(decoded.tangent_sign, -1.0f, 1.0e-6f);

    // Octahedral (-1, -1) folds to (0, 0, -1); any non-zero sign byte is +.
    std::vector<u8> record_back(16u, 0u);
    write_u16_at(record_back, 6u, std::bit_cast<u16>(static_cast<i16>(-32767)));
    write_u16_at(record_back, 8u, std::bit_cast<u16>(static_cast<i16>(-32767)));
    record_back[14] = 7u;
    REQUIRE(asset::decode_strata_vertex(header, record_back.data(), decoded));
    CHECK_NEAR(decoded.normal.x, 0.0f, 1.0e-4f);
    CHECK_NEAR(decoded.normal.y, 0.0f, 1.0e-4f);
    CHECK_NEAR(decoded.normal.z, -1.0f, 1.0e-4f);
    CHECK_NEAR(decoded.tangent_sign, 1.0f, 1.0e-6f);

    // FLOAT32 layout: positions are stored verbatim, the rest follows suit.
    header.quantization = asset::kStrataGeometryPositionFloat32;
    header.vertex_stride = asset::kStrataGeometryVertexStride32;
    std::vector<u8> wide(24u, 0u);
    write_f32_at(wide, 0u, -1.5f);
    write_f32_at(wide, 4u, 2.25f);
    write_f32_at(wide, 8u, 3.75f);
    write_u16_at(wide, 16u, 0u);
    write_u16_at(wide, 18u, 65535u);
    wide[20] = 0u;
    REQUIRE(asset::decode_strata_vertex(header, wide.data(), decoded));
    CHECK_NEAR(decoded.position.x, -1.5f, 1.0e-6f);
    CHECK_NEAR(decoded.position.y, 2.25f, 1.0e-6f);
    CHECK_NEAR(decoded.position.z, 3.75f, 1.0e-6f);
    CHECK_NEAR(decoded.normal.z, 1.0f, 1.0e-6f);
    CHECK_NEAR(decoded.uv.x, 10.0f, 1.0e-6f);
    CHECK_NEAR(decoded.uv.y, 22.0f, 1.0e-6f);
    CHECK_NEAR(decoded.tangent_sign, -1.0f, 1.0e-6f);

    // Rejections leave the output record untouched: null record, stride that
    // disagrees with the quantization, and an unknown quantization value.
    const auto rejects = [](const asset::StrataGeometryPageHeader& bad_header, const u8* bad_record) {
        asset::StrataDecodedVertex sentinel;
        sentinel.position = {9.0f, 9.0f, 9.0f};
        if (asset::decode_strata_vertex(bad_header, bad_record, sentinel)) {
            return false;
        }
        return sentinel.position.x == 9.0f && sentinel.position.y == 9.0f && sentinel.position.z == 9.0f;
    };
    asset::StrataGeometryPageHeader unorm = header;
    unorm.quantization = asset::kStrataGeometryPositionUnorm16;
    unorm.vertex_stride = asset::kStrataGeometryVertexStride16;
    CHECK(rejects(unorm, nullptr));
    asset::StrataGeometryPageHeader wrong_stride = unorm;
    wrong_stride.vertex_stride = asset::kStrataGeometryVertexStride32;
    CHECK(rejects(wrong_stride, record.data()));
    wrong_stride = header;
    wrong_stride.vertex_stride = asset::kStrataGeometryVertexStride16;
    CHECK(rejects(wrong_stride, wide.data()));
    asset::StrataGeometryPageHeader unknown = unorm;
    unknown.quantization = 99u;
    CHECK(rejects(unknown, record.data()));
    unknown.vertex_stride = asset::kStrataGeometryVertexStride32;
    CHECK(rejects(unknown, wide.data()));
}
