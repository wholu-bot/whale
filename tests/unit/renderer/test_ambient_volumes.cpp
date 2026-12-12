// AmbientVolume CPU contract tests. The math mirrors shaders/glsl/include/ambient_volume.glsl
// statement for statement, so a change on either side fails here. All tests are device-free.
//
//   .\build\windows-x64\bin\whale_tests.exe --filter ambient

#include "whale/renderer/AmbientVolume.h"
#include "whale/renderer/DeferredLighting.h"
#include "test_framework.h"
#include "test_paths.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

using namespace whale;
using namespace whale::renderer;

namespace {

bool near(f32 a, f32 b, f32 tolerance = 1.0e-4f) {
    return std::abs(a - b) <= tolerance;
}

AmbientVolume box_volume() {
    AmbientVolume volume;
    volume.shape = AmbientVolumeShape::Box;
    volume.center = {0.0f, 0.0f, 0.0f};
    volume.half_extent = {2.0f, 1.0f, 3.0f};
    volume.soft_transition = 1.0f;
    return volume;
}

AmbientVolume sphere_volume() {
    AmbientVolume volume;
    volume.shape = AmbientVolumeShape::Sphere;
    volume.center = {0.0f, 0.0f, 0.0f};
    volume.half_extent = {2.0f, 2.0f, 2.0f};
    volume.soft_transition = 1.0f;
    return volume;
}

std::filesystem::path write_temp(const std::string& name, const std::string& contents) {
    const std::filesystem::path path =
        test::process_temp_directory("whale_ambient_volumes") / name;
    std::ofstream file(path, std::ios::binary | std::ios::trunc);
    file << contents;
    return path;
}

struct FrameFixture {
    AmbientVolumeFrame frame;
};

FrameFixture make_frame(std::span<const AmbientVolume> volumes, const Vec3& camera = {0.0f, 0.0f, 10.0f},
                        std::array<u32, 3> resolution = {8, 8, 8}, u32 per_voxel = 4) {
    FrameFixture fixture;
    prepare_ambient_volumes(volumes, camera, resolution, per_voxel, fixture.frame);
    return fixture;
}

} // namespace

TEST_CASE(ambient_volume_contract) {
    CHECK(kMaxAmbientVolumes == 64);
    CHECK(kAmbientVolumeRecordVec4 == 7);
    CHECK(kAmbientVolumeRecordBytes == 112);
    CHECK(sizeof(AmbientVolumeGpuRecord) == 112);
    CHECK(sizeof(AmbientVolumeParams) == 64 + 64 * 112);
    CHECK(offsetof(AmbientVolumeParams, records) == 64);
    CHECK(DeferredLightingPass::Bindings::kAmbientSet == 8);
    CHECK(DeferredLightingPass::kDescriptorSetCount == 9);

    const AmbientVolumeGpuRecord record = pack_ambient_volume(box_volume(), 1.0f);
    CHECK_NEAR(record.falloff_flags.x, 2.0f, 1.0e-6f);
    CHECK_NEAR(record.falloff_flags.y, 1.0f, 1.0e-6f);
    CHECK_NEAR(record.falloff_flags.z, 3.0f, 1.0e-6f);
    CHECK(static_cast<u32>(record.falloff_flags.w + 0.5f) == 0u);
    CHECK_NEAR(record.diffuse_tint_fade.w, 1.0f, 1.0e-6f);

    AmbientVolume sphere = sphere_volume();
    sphere.blend = AmbientVolumeBlend::Alpha;
    sphere.use_radiance = true;
    const AmbientVolumeGpuRecord sphere_record = pack_ambient_volume(sphere, 0.5f);
    const u32 flags = static_cast<u32>(sphere_record.falloff_flags.w + 0.5f);
    CHECK((flags & kAmbientVolumeFlagSphere) != 0u);
    CHECK((flags & kAmbientVolumeFlagAlphaBlend) != 0u);
    CHECK((flags & kAmbientVolumeFlagRadiance) != 0u);
    CHECK_NEAR(sphere_record.diffuse_tint_fade.w, 0.5f, 1.0e-6f);
}

TEST_CASE(ambient_volume_box_coverage_and_falloff_monotonicity) {
    const AmbientVolume volume = box_volume();
    const AmbientVolumeGpuRecord record = pack_ambient_volume(volume, 1.0f);

    CHECK_NEAR(ambient_volume_coverage(record, {0.0f, 0.0f, 0.0f}), 1.0f, 1.0e-6f);
    // The y half extent and soft are both 1, so moving half a metre toward the y face halves the
    // coverage. The x face is the limiting axis from x = 1.5 outward.
    CHECK_NEAR(ambient_volume_coverage(record, {0.0f, 0.5f, 0.0f}), 0.5f, 1.0e-5f);
    CHECK_NEAR(ambient_volume_coverage(record, {1.5f, 0.0f, 0.0f}), 0.5f, 1.0e-5f);
    CHECK_NEAR(ambient_volume_coverage(record, {2.0f, 0.0f, 0.0f}), 0.0f, 1.0e-5f);
    CHECK_NEAR(ambient_volume_coverage(record, {2.1f, 0.0f, 0.0f}), 0.0f, 1.0e-5f);

    // Monotone decreasing along +x from the centre (the ramp is measured from the inset
    // surface, so it rises to 1 at the centre and falls to 0 at the volume surface).
    f32 last = ambient_volume_coverage(record, {0.0f, 0.0f, 0.0f});
    for (u32 step = 1; step <= 32; ++step) {
        const f32 x = 2.2f * static_cast<f32>(step) / 32.0f;
        const f32 coverage = ambient_volume_coverage(record, {x, 0.0f, 0.0f});
        CHECK(coverage <= last + 1.0e-5f);
        last = coverage;
    }

    // A larger soft transition lowers coverage at the same point but still reaches 0 at the
    // surface; the clamp keeps the value in [0, 1].
    AmbientVolume wide = volume;
    wide.soft_transition = 2.0f;
    const AmbientVolumeGpuRecord wide_record = pack_ambient_volume(wide, 1.0f);
    CHECK(ambient_volume_coverage(wide_record, {1.5f, 0.0f, 0.0f}) <
          ambient_volume_coverage(record, {1.5f, 0.0f, 0.0f}));
    CHECK_NEAR(ambient_volume_coverage(wide_record, {2.0f, 0.0f, 0.0f}), 0.0f, 1.0e-5f);
}

TEST_CASE(ambient_volume_sphere_coverage_and_soft_transition) {
    AmbientVolume volume = sphere_volume();
    const AmbientVolumeGpuRecord record = pack_ambient_volume(volume, 1.0f);

    CHECK_NEAR(ambient_volume_coverage(record, {0.0f, 0.0f, 0.0f}), 1.0f, 1.0e-5f);
    CHECK_NEAR(ambient_volume_coverage(record, {1.0f, 0.0f, 0.0f}), 1.0f, 1.0e-5f);
    CHECK_NEAR(ambient_volume_coverage(record, {1.5f, 0.0f, 0.0f}), 0.5f, 1.0e-5f);
    CHECK_NEAR(ambient_volume_coverage(record, {2.0f, 0.0f, 0.0f}), 0.0f, 1.0e-5f);

    f32 last = 2.0f;
    for (u32 step = 0; step <= 40; ++step) {
        const f32 radius = 2.2f * static_cast<f32>(step) / 40.0f;
        // Diagonal direction exercises the ellipsoid radial scaling.
        const Vec3 point = normalize(Vec3{1.0f, 1.0f, 1.0f}) * radius;
        const f32 coverage = ambient_volume_coverage(record, point);
        CHECK(coverage <= last + 1.0e-5f);
        CHECK(coverage >= -1.0e-6f && coverage <= 1.0f + 1.0e-6f);
        last = coverage;
    }

    volume.soft_transition = 4.0f;
    const AmbientVolumeGpuRecord soft = pack_ambient_volume(volume, 1.0f);
    CHECK(ambient_volume_coverage(soft, {1.5f, 0.0f, 0.0f}) <
          ambient_volume_coverage(record, {1.5f, 0.0f, 0.0f}));
    CHECK_NEAR(ambient_volume_coverage(soft, {2.0f, 0.0f, 0.0f}), 0.0f, 1.0e-5f);
}

TEST_CASE(ambient_volume_priority_resolve) {
    AmbientVolume low;
    low.shape = AmbientVolumeShape::Box;
    low.half_extent = {3.0f, 3.0f, 3.0f};
    low.soft_transition = 3.0f;
    low.diffuse_tint = {0.5f, 1.0f, 1.0f};
    low.specular_tint = {0.5f, 1.0f, 1.0f};
    low.priority = 1.0f;

    AmbientVolume high = low;
    high.diffuse_tint = {1.0f, 0.5f, 1.0f};
    high.specular_tint = {1.0f, 0.5f, 1.0f};
    high.priority = 9.0f;

    const std::array<AmbientVolume, 2> volumes{low, high};
    const FrameFixture fixture = make_frame(volumes);
    CHECK(fixture.frame.enabled);
    CHECK(fixture.frame.volume_count == 2u);
    const AmbientVolumeSample sample = sample_ambient_volumes(fixture.frame, {0.0f, 0.0f, 0.0f});
    CHECK(sample.inside_grid);
    // Both multiply, applied low first then high, so the product carries both channels.
    CHECK_NEAR(sample.diffuse_tint.x, 0.5f, 1.0e-5f);
    CHECK_NEAR(sample.diffuse_tint.y, 0.5f, 1.0e-5f);
    CHECK_NEAR(sample.diffuse_tint.z, 1.0f, 1.0e-5f);
    // The sorted record 0 is the high-priority volume.
    CHECK(sample.volume == 0u);

    // Alpha blend on the highest priority replaces the lower tint at full coverage.
    AmbientVolume alpha = high;
    alpha.blend = AmbientVolumeBlend::Alpha;
    const std::array<AmbientVolume, 2> alpha_volumes{low, alpha};
    const FrameFixture alpha_fixture = make_frame(alpha_volumes);
    const AmbientVolumeSample alpha_sample =
        sample_ambient_volumes(alpha_fixture.frame, {0.0f, 0.0f, 0.0f});
    CHECK_NEAR(alpha_sample.diffuse_tint.x, 1.0f, 1.0e-5f);
    CHECK_NEAR(alpha_sample.diffuse_tint.y, 0.5f, 1.0e-5f);
    CHECK_NEAR(alpha_sample.diffuse_tint.z, 1.0f, 1.0e-5f);
    CHECK(alpha_sample.volume == 0u);

    // Deterministic order: equal priorities fall back to view distance, then authored index.
    AmbientVolume a = low;
    AmbientVolume b = high;
    b.priority = a.priority;
    a.center = {-4.0f, 0.0f, 0.0f};
    b.center = {0.0f, 0.0f, 0.0f};
    const std::array<AmbientVolume, 2> tie_volumes{a, b};
    const FrameFixture tie_fixture = make_frame(tie_volumes, {0.0f, 0.0f, 10.0f});
    const AmbientVolumeSample tie_sample =
        sample_ambient_volumes(tie_fixture.frame, {0.0f, 0.0f, 0.0f});
    CHECK(tie_sample.considered == 2u);
    CHECK(tie_sample.volume == 0u); // the nearer volume (b) sorts first

    // Repeating the prepare yields the identical grid (no hash/float-order drift).
    AmbientVolumeFrame repeat;
    prepare_ambient_volumes(tie_volumes, {0.0f, 0.0f, 10.0f}, {8, 8, 8}, 4, repeat);
    CHECK(repeat.grid == tie_fixture.frame.grid);
}

TEST_CASE(ambient_volume_cull_distance_and_fade) {
    AmbientVolume volume = box_volume();
    volume.center = {0.0f, 0.0f, 0.0f};
    volume.cull_distance = 10.0f;
    volume.cull_fade_range = 4.0f;
    const std::array<AmbientVolume, 1> volumes{volume};

    // Camera inside the fade band: distance 8 -> fade (10 - 8) / 4 = 0.5.
    const FrameFixture faded = make_frame(volumes, {0.0f, 0.0f, 8.0f});
    CHECK(faded.frame.enabled);
    const AmbientVolumeSample faded_sample =
        sample_ambient_volumes(faded.frame, {0.0f, 0.0f, 0.0f});
    CHECK_NEAR(faded_sample.coverage, 0.5f, 1.0e-5f);

    // Distance 9 -> fade 0.25, monotonically smaller.
    const FrameFixture further = make_frame(volumes, {0.0f, 0.0f, 9.0f});
    const AmbientVolumeSample further_sample =
        sample_ambient_volumes(further.frame, {0.0f, 0.0f, 0.0f});
    CHECK(further_sample.coverage < faded_sample.coverage);

    // Outside cull distance: the volume is dropped entirely and the fallback is the identity.
    const FrameFixture culled = make_frame(volumes, {0.0f, 0.0f, 10.5f});
    CHECK(!culled.frame.enabled);
    CHECK(culled.frame.volume_count == 0u);
    const AmbientVolumeSample culled_sample =
        sample_ambient_volumes(culled.frame, {0.0f, 0.0f, 0.0f});
    CHECK_NEAR(culled_sample.diffuse_tint.x, 1.0f, 0.0f);
    CHECK_NEAR(culled_sample.radiance_weight, 0.0f, 0.0f);

    // Hard cut (fade range 0) inside the distance.
    volume.cull_fade_range = 0.0f;
    const std::array<AmbientVolume, 1> hard{volume};
    const FrameFixture hard_frame = make_frame(hard, {0.0f, 0.0f, 9.0f});
    CHECK_NEAR(sample_ambient_volumes(hard_frame.frame, {0.0f, 0.0f, 0.0f}).coverage, 1.0f,
               1.0e-5f);
}

TEST_CASE(ambient_volume_grid_voxel_clamp) {
    const std::array<AmbientVolume, 1> volumes{box_volume()};
    const FrameFixture fixture = make_frame(volumes, {0.0f, 0.0f, 10.0f}, {8, 4, 6}, 2);
    const AmbientVolumeFrame& frame = fixture.frame;
    CHECK(frame.grid_resolution[0] == 8u);
    CHECK(frame.grid_resolution[1] == 4u);
    CHECK(frame.grid_resolution[2] == 6u);
    CHECK(frame.grid.size() == static_cast<usize>(8 * 4 * 6) * 3u);

    const Vec3 minimum = frame.bounds_min;
    const Vec3 maximum = frame.bounds_max;
    // Outside the grid on every axis clamps to the nearest border voxel.
    const std::array<u32, 3> low = frame.voxel_for({minimum.x - 100.0f, minimum.y - 100.0f,
                                                    minimum.z - 100.0f});
    CHECK(low[0] == 0u && low[1] == 0u && low[2] == 0u);
    const std::array<u32, 3> high = frame.voxel_for({maximum.x + 100.0f, maximum.y + 100.0f,
                                                     maximum.z + 100.0f});
    CHECK(high[0] == 7u && high[1] == 3u && high[2] == 5u);
    CHECK(high[0] < frame.grid_resolution[0]);
    CHECK(high[1] < frame.grid_resolution[1]);
    CHECK(high[2] < frame.grid_resolution[2]);
    CHECK(frame.voxel_entry_count(99u, 99u, 99u) == frame.voxel_entry_count(7u, 3u, 5u));

    // A point outside the AABB grid is the identity sample even though the voxel clamps.
    const AmbientVolumeSample outside =
        sample_ambient_volumes(frame, {maximum.x + 1.0f, 0.0f, 0.0f});
    CHECK(!outside.inside_grid);
    CHECK_NEAR(outside.diffuse_tint.x, 1.0f, 0.0f);
    CHECK(outside.considered == 0u);

    // A point on the clamped border reports the border entry count (the volume touches it).
    const u32 border = frame.voxel_entry_count(7u, 3u, 5u);
    const AmbientVolumeSample clamped =
        sample_ambient_volumes(frame, {maximum.x + 0.5f, maximum.y - 0.01f, maximum.z - 0.01f});
    CHECK(!clamped.inside_grid);
    CHECK(border <= frame.max_per_voxel);
}

TEST_CASE(ambient_volume_missing_and_empty_fallback) {
    AmbientVolumeFrame frame;
    prepare_ambient_volumes(std::span<const AmbientVolume>{}, Vec3{0.0f, 0.0f, 0.0f}, {8, 8, 8}, 4, frame);
    CHECK(!frame.enabled);
    CHECK(frame.volume_count == 0u);
    CHECK(frame.grid.empty());
    const AmbientVolumeSample sample = sample_ambient_volumes(frame, {0.0f, 0.0f, 0.0f});
    CHECK_NEAR(sample.diffuse_tint.x, 1.0f, 0.0f);
    CHECK_NEAR(sample.specular_tint.z, 1.0f, 0.0f);
    CHECK_NEAR(sample.radiance_weight, 0.0f, 0.0f);
    CHECK(!sample.inside_grid);

    AmbientVolumeFile missing;
    std::string error;
    CHECK(!load_ambient_volumes(
        std::filesystem::temp_directory_path() / "whale_ambient_does_not_exist_12345.txt", missing,
        &error));
    CHECK(!error.empty());
    CHECK(missing.volumes.empty());

    const std::filesystem::path empty_path = write_temp("whale_ambient_empty.txt", "# nothing\n");
    AmbientVolumeFile empty;
    CHECK(load_ambient_volumes(empty_path, empty, &error));
    CHECK(empty.volumes.empty());
    CHECK(empty.grid_resolution[0] == kAmbientVolumeDefaultGridX);
    CHECK(empty.max_per_voxel == kAmbientVolumeDefaultMaxPerVoxel);
    std::filesystem::remove(empty_path);
}

TEST_CASE(ambient_volume_energy_bounds) {
    AmbientVolume volume = sphere_volume();
    volume.diffuse_tint = {1.4f, 0.4f, 0.9f};
    volume.specular_tint = {0.9f, 1.2f, 0.6f};
    volume.radiance = {0.3f, 0.4f, 0.5f};
    volume.use_radiance = true;
    volume.blend = AmbientVolumeBlend::Alpha;
    const std::array<AmbientVolume, 1> volumes{volume};
    const FrameFixture fixture = make_frame(volumes, {0.0f, 0.0f, 10.0f}, {16, 16, 16}, 4);

    for (u32 z = 0; z < 17; ++z) {
        for (u32 y = 0; y < 17; ++y) {
            for (u32 x = 0; x < 17; ++x) {
                const Vec3 point{-2.4f + 4.8f * static_cast<f32>(x) / 16.0f,
                                 -2.4f + 4.8f * static_cast<f32>(y) / 16.0f,
                                 -2.4f + 4.8f * static_cast<f32>(z) / 16.0f};
                const AmbientVolumeSample sample = sample_ambient_volumes(fixture.frame, point);
                CHECK(std::isfinite(sample.diffuse_tint.x));
                CHECK(std::isfinite(sample.specular_tint.y));
                CHECK(sample.coverage >= 0.0f && sample.coverage <= 1.0f);
                CHECK(sample.radiance_weight >= 0.0f && sample.radiance_weight <= 1.0f);
                CHECK(sample.diffuse_tint.x >= 0.0f && sample.diffuse_tint.x <= 1.4f + 1.0e-5f);
                CHECK(sample.diffuse_tint.y >= 0.0f && sample.diffuse_tint.y <= 1.4f + 1.0e-5f);
                CHECK(sample.specular_tint.y >= 0.0f && sample.specular_tint.y <= 1.2f + 1.0e-5f);
            }
        }
    }

    // Off-path parity: the identity sample is exact, so a disabled frame leaves the ink unchanged.
    AmbientVolumeFrame disabled;
    prepare_ambient_volumes(std::span<const AmbientVolume>{}, Vec3{}, {8, 8, 8}, 4, disabled);
    const AmbientVolumeSample identity = sample_ambient_volumes(disabled, {1.0f, 2.0f, 3.0f});
    CHECK(identity.diffuse_tint.x == 1.0f && identity.diffuse_tint.y == 1.0f &&
          identity.diffuse_tint.z == 1.0f);
    CHECK(identity.specular_tint.x == 1.0f && identity.specular_tint.y == 1.0f &&
          identity.specular_tint.z == 1.0f);
    CHECK(identity.radiance_weight == 0.0f);

    // A Layer that is fully inside a multiply volume with tint 1 is an exact identity too.
    AmbientVolume neutral;
    neutral = box_volume();
    neutral.diffuse_tint = Vec3::one();
    neutral.specular_tint = Vec3::one();
    neutral.soft_transition = 8.0f;
    const std::array<AmbientVolume, 1> neutral_volumes{neutral};
    const FrameFixture neutral_frame = make_frame(neutral_volumes);
    const AmbientVolumeSample neutral_sample =
        sample_ambient_volumes(neutral_frame.frame, {0.0f, 0.0f, 0.0f});
    CHECK(neutral_sample.diffuse_tint.x == 1.0f);
    CHECK(neutral_sample.specular_tint.x == 1.0f);
}

TEST_CASE(ambient_volume_loader_round_trip) {
    const std::string text =
        "# whale ambient volumes v1\n"
        "grid 16 8 12\n"
        "max_per_voxel 3\n"
        "volume\n"
        "  shape box\n"
        "  center 1 2 3\n"
        "  half_extent 4 5 6\n"
        "  rotation 0 0.5 0\n"
        "  diffuse_tint 1.1 0.9 0.7\n"
        "  specular_tint 0.8 0.85 0.95\n"
        "  radiance 0.2 0.3 0.4\n"
        "  use_radiance 1\n"
        "  blend alpha\n"
        "  soft_transition 2.5\n"
        "  priority -3\n"
        "  cull_distance 80\n"
        "  cull_fade_range 10\n"
        "end\n"
        "volume\n"
        "  shape sphere\n"
        "  center -2 0 0\n"
        "  half_extent 2 2 2\n"
        "end\n";
    const std::filesystem::path path = write_temp("whale_ambient_loader.txt", text);
    AmbientVolumeFile file;
    std::string error;
    REQUIRE(load_ambient_volumes(path, file, &error));
    CHECK(file.volumes.size() == 2u);
    CHECK(file.grid_resolution[0] == 16u && file.grid_resolution[1] == 8u &&
          file.grid_resolution[2] == 12u);
    CHECK(file.max_per_voxel == 3u);
    CHECK(file.volumes[0].shape == AmbientVolumeShape::Box);
    CHECK(near(file.volumes[0].center.x, 1.0f));
    CHECK(near(file.volumes[0].half_extent.z, 6.0f));
    CHECK(file.volumes[0].blend == AmbientVolumeBlend::Alpha);
    CHECK(file.volumes[0].use_radiance);
    CHECK(near(file.volumes[0].priority, -3.0f));
    CHECK(near(file.volumes[0].cull_distance, 80.0f));
    CHECK(file.volumes[1].shape == AmbientVolumeShape::Sphere);
    std::filesystem::remove(path);

    const std::filesystem::path bad = write_temp("whale_ambient_bad.txt",
                                                 "volume\n  shape pyramid\nend\n");
    AmbientVolumeFile bad_file;
    CHECK(!load_ambient_volumes(bad, bad_file, &error));
    CHECK(error.find("line 2") != std::string::npos);
    std::filesystem::remove(bad);
}

TEST_CASE(ambient_volume_demo_scene_is_deterministic) {
    const std::vector<AmbientVolume> first = ambient_volume_demo_scene();
    const std::vector<AmbientVolume> second = ambient_volume_demo_scene();
    REQUIRE(first.size() == 2u);
    CHECK(first[0].shape == AmbientVolumeShape::Box);
    CHECK(first[1].shape == AmbientVolumeShape::Sphere);
    CHECK(first[0].priority < first[1].priority);
    CHECK(first[1].use_radiance);
    for (u32 index = 0; index < first.size(); ++index) {
        CHECK(first[index].center.x == second[index].center.x);
        CHECK(first[index].center.y == second[index].center.y);
        CHECK(first[index].center.z == second[index].center.z);
        CHECK(first[index].soft_transition == second[index].soft_transition);
    }
    // The two demo volumes overlap around the courtyard origin.
    const FrameFixture fixture = make_frame(first, {10.0f, 4.0f, 22.0f}, {32, 16, 32}, 4);
    CHECK(fixture.frame.enabled);
    CHECK(fixture.frame.volume_count == 2u);
    const AmbientVolumeSample overlap =
        sample_ambient_volumes(fixture.frame, {0.0f, 2.0f, 0.0f});
    CHECK(overlap.considered == 2u);
    CHECK(overlap.radiance_weight > 0.0f);
}

// --- Voxel index / bounds / unit position / distance fade contract -------------------------------
// Frame and volumes below are built by hand (no prepare_ambient_volumes) where the contract
// under test is pure frame math, so expectations stay derivable from the header alone:
// voxel_for clamps to the nearest border voxel, voxel_index_for flattens x-major
// (x + y * res_x + z * res_x * res_y), and ambient_volume_bounds is the conservative
// world AABB (centre +/- extent, extent from the rotated half extents).

TEST_CASE(ambient_volume_voxel_index_round_trip) {
    AmbientVolumeFrame frame;
    frame.bounds_min = {-2.0f, -3.0f, 0.0f};
    frame.bounds_max = {6.0f, 5.0f, 16.0f}; // extent (8, 8, 16)
    frame.grid_resolution = {8, 4, 8};
    frame.max_per_voxel = 2;
    CHECK(frame.voxel_count() == 256u);

    const std::array<u32, 3> resolution = frame.grid_resolution;
    std::vector<char> seen(frame.voxel_count(), 0);
    for (u32 z = 0; z < resolution[2]; ++z) {
        for (u32 y = 0; y < resolution[1]; ++y) {
            for (u32 x = 0; x < resolution[0]; ++x) {
                const Vec3 centre{frame.bounds_min.x +
                                      8.0f * (static_cast<f32>(x) + 0.5f) /
                                          static_cast<f32>(resolution[0]),
                                  frame.bounds_min.y +
                                      8.0f * (static_cast<f32>(y) + 0.5f) /
                                          static_cast<f32>(resolution[1]),
                                  frame.bounds_min.z +
                                      16.0f * (static_cast<f32>(z) + 0.5f) /
                                          static_cast<f32>(resolution[2])};
                const std::array<u32, 3> coord{x, y, z};
                CHECK(frame.voxel_for(centre) == coord);
                const u32 expected = x + y * resolution[0] + z * resolution[0] * resolution[1];
                CHECK(frame.voxel_index_for(centre) == expected);
                CHECK(expected < frame.voxel_count());
                seen[expected] = 1;
            }
        }
    }
    for (u32 index = 0; index < frame.voxel_count(); ++index) {
        CHECK(seen[index] != 0); // every linear index is hit exactly once (x-major flattening)
    }

    // Same round trip through a prepared frame: box_volume spans (-2,-1,-3)..(2,1,3) on an
    // 8x4x6 grid, so the centre lands in voxel (4,2,3) = index 4 + 2*8 + 3*32 = 116.
    const std::array<AmbientVolume, 1> volumes{box_volume()};
    const FrameFixture fixture = make_frame(volumes, {0.0f, 0.0f, 10.0f}, {8, 4, 6}, 2);
    const std::array<u32, 3> centre_coord{4, 2, 3};
    CHECK(fixture.frame.voxel_for({0.0f, 0.0f, 0.0f}) == centre_coord);
    CHECK(fixture.frame.voxel_index_for({0.0f, 0.0f, 0.0f}) == 116u);
}

TEST_CASE(ambient_volume_voxel_index_clamp_and_boundaries) {
    AmbientVolumeFrame frame;
    frame.bounds_min = {-2.0f, -3.0f, 0.0f};
    frame.bounds_max = {6.0f, 5.0f, 16.0f};
    frame.grid_resolution = {8, 4, 8};
    frame.max_per_voxel = 2;

    const std::array<u32, 3> first{0, 0, 0};
    const std::array<u32, 3> last{7, 3, 7};
    CHECK(frame.voxel_for(frame.bounds_min) == first);
    CHECK(frame.voxel_index_for(frame.bounds_min) == 0u);
    // The max corner itself belongs to the last voxel (uv clamped below 1, then res-1).
    CHECK(frame.voxel_for(frame.bounds_max) == last);
    CHECK(frame.voxel_index_for(frame.bounds_max) == frame.voxel_count() - 1u);
    CHECK(frame.voxel_for({5.999f, 4.999f, 15.999f}) == last);
    CHECK(frame.voxel_index_for({5.999f, 4.999f, 15.999f}) == 255u);

    // Far outside on every axis clamps to the nearest border voxel, per axis independently.
    CHECK(frame.voxel_index_for({-1000.0f, -1000.0f, -1000.0f}) == 0u);
    CHECK(frame.voxel_for({1000.0f, 1000.0f, 1000.0f}) == last);
    CHECK(frame.voxel_index_for({1000.0f, 1000.0f, 1000.0f}) == 255u);
    const std::array<u32, 3> mixed{0, 2, 7}; // y = 1 is the centre of voxel row 2
    CHECK(frame.voxel_for({-100.0f, 1.0f, 100.0f}) == mixed);
    CHECK(frame.voxel_index_for({-100.0f, 1.0f, 100.0f}) == 240u); // 0 + 2*8 + 7*32

    // Cell boundary: x = bounds_min + extent/res is the first point of voxel 1.
    CHECK(frame.voxel_index_for({-1.0f, -3.0f, 0.0f}) == 1u);
    CHECK(frame.voxel_index_for({-1.0f - 1.0e-4f, -3.0f, 0.0f}) == 0u);

    // A 1x1x1 grid maps every position (inside or outside) to its only voxel.
    AmbientVolumeFrame single;
    single.bounds_min = {0.0f, 0.0f, 0.0f};
    single.bounds_max = {2.0f, 2.0f, 2.0f};
    single.grid_resolution = {1, 1, 1};
    CHECK(single.voxel_index_for({0.0f, 0.0f, 0.0f}) == 0u);
    CHECK(single.voxel_index_for({100.0f, -50.0f, 3.0f}) == 0u);
    CHECK(single.voxel_count() == 1u);

    // Default frame geometry (no prepare): bounds (0,0,0)..(1,1,1) on a 32x16x32 grid.
    const AmbientVolumeFrame fallback;
    const std::array<u32, 3> middle{16, 8, 16};
    const std::array<u32, 3> far_corner{31, 15, 31};
    CHECK(fallback.voxel_for({0.5f, 0.5f, 0.5f}) == middle);
    CHECK(fallback.voxel_index_for({0.5f, 0.5f, 0.5f}) == 8464u); // 16 + 8*32 + 16*512
    CHECK(fallback.voxel_for({1.0f, 1.0f, 1.0f}) == far_corner);
    CHECK(fallback.voxel_index_for({1.0f, 1.0f, 1.0f}) == 16383u);

    // Degenerate zero-extent frame: the single bounds point is still voxel (0,0,0).
    AmbientVolumeFrame point;
    point.bounds_min = {2.0f, 2.0f, 2.0f};
    point.bounds_max = {2.0f, 2.0f, 2.0f};
    point.grid_resolution = {4, 4, 4};
    CHECK(point.voxel_for({2.0f, 2.0f, 2.0f}) == first);
    CHECK(point.voxel_index_for({2.0f, 2.0f, 2.0f}) == 0u);
}

TEST_CASE(ambient_volume_grid_stride_and_voxel_count) {
    const AmbientVolumeFrame fallback;
    CHECK(fallback.grid_stride() == kAmbientVolumeDefaultMaxPerVoxel + 1u);
    CHECK(fallback.grid_stride() == 5u);
    CHECK(fallback.voxel_count() == 32u * 16u * 32u);

    AmbientVolumeFrame frame;
    frame.grid_resolution = {8, 4, 6};
    frame.max_per_voxel = 2;
    CHECK(frame.grid_stride() == 3u); // layout: slot 0 count + max_per_voxel entries
    CHECK(frame.voxel_count() == 192u);
    frame.max_per_voxel = 0;
    CHECK(frame.grid_stride() == 1u);
    frame.grid_resolution = {64, 64, 64};
    CHECK(frame.voxel_count() == 262144u);
    frame.grid_resolution = {3, 5, 7};
    frame.max_per_voxel = 7;
    CHECK(frame.voxel_count() == 105u);
    CHECK(frame.grid_stride() == 8u);

    // Prepared grid storage is exactly voxel_count * grid_stride entries.
    const std::array<AmbientVolume, 1> volumes{box_volume()};
    const FrameFixture fixture = make_frame(volumes, {0.0f, 0.0f, 10.0f}, {8, 4, 6}, 2);
    CHECK(fixture.frame.grid.size() ==
          static_cast<usize>(fixture.frame.voxel_count() * fixture.frame.grid_stride()));
}

TEST_CASE(ambient_volume_voxel_entry_count_clamp) {
    AmbientVolumeFrame frame;
    frame.grid_resolution = {3, 1, 2};
    frame.max_per_voxel = 2; // stride 3, six voxels
    frame.grid.assign(frame.voxel_count() * frame.grid_stride(), 0u);
    const auto set_count = [&frame](u32 voxel, u32 count) {
        frame.grid[static_cast<usize>(voxel) * frame.grid_stride()] = count;
    };
    set_count(0, 1);
    set_count(1, 99); // corrupt/oversized stored count: reported clamped to max_per_voxel
    set_count(2, 0);
    set_count(3, 2);
    set_count(4, 2);
    set_count(5, 1);

    CHECK(frame.voxel_entry_count(0, 0, 0) == 1u);
    CHECK(frame.voxel_entry_count(1, 0, 0) == 2u);
    CHECK(frame.voxel_entry_count(2, 0, 0) == 0u);
    CHECK(frame.voxel_entry_count(0, 0, 1) == 2u); // voxel 3 (z-major stride of 3)
    CHECK(frame.voxel_entry_count(2, 0, 1) == 1u); // voxel 5

    // Coordinates outside the grid clamp to the nearest voxel on each axis.
    CHECK(frame.voxel_entry_count(1000, 1000, 1000) == 1u);
    CHECK(frame.voxel_entry_count(1000, 1000, 1000) == frame.voxel_entry_count(2, 0, 1));
    CHECK(frame.voxel_entry_count(0, 1000, 0) == 1u);

    // Empty grid storage, and a zero max_per_voxel, both report zero entries.
    AmbientVolumeFrame empty = frame;
    empty.grid.clear();
    CHECK(empty.voxel_entry_count(0, 0, 0) == 0u);
    CHECK(empty.voxel_entry_count(2, 0, 1) == 0u);
    AmbientVolumeFrame zero_cap = frame;
    zero_cap.max_per_voxel = 0;
    CHECK(zero_cap.voxel_entry_count(0, 0, 0) == 0u);

    // Through prepare: the voxel holding the volume centre lists the volume, and an
    // out-of-range coordinate reads back the clamped border voxel.
    const std::array<AmbientVolume, 1> volumes{box_volume()};
    const FrameFixture fixture = make_frame(volumes, {0.0f, 0.0f, 10.0f}, {8, 4, 6}, 2);
    const std::array<u32, 3> centre = fixture.frame.voxel_for({0.0f, 0.0f, 0.0f});
    const u32 centre_entries = fixture.frame.voxel_entry_count(centre[0], centre[1], centre[2]);
    CHECK(centre_entries >= 1u);
    CHECK(centre_entries <= fixture.frame.max_per_voxel);
    CHECK(fixture.frame.voxel_entry_count(999, 999, 999) ==
          fixture.frame.voxel_entry_count(7, 3, 5));
}

TEST_CASE(ambient_volume_bounds_axis_aligned_and_degenerate) {
    Vec3 out_min{999.0f, 999.0f, 999.0f};
    Vec3 out_max{-999.0f, -999.0f, -999.0f};

    // Default volume: centre origin, half extent 1.
    ambient_volume_bounds(AmbientVolume{}, out_min, out_max);
    CHECK_NEAR(out_min.x, -1.0f, 1.0e-6f);
    CHECK_NEAR(out_min.y, -1.0f, 1.0e-6f);
    CHECK_NEAR(out_min.z, -1.0f, 1.0e-6f);
    CHECK_NEAR(out_max.x, 1.0f, 1.0e-6f);
    CHECK_NEAR(out_max.y, 1.0f, 1.0e-6f);
    CHECK_NEAR(out_max.z, 1.0f, 1.0e-6f);

    // Axis-aligned box: the AABB is exactly centre +/- half_extent.
    AmbientVolume volume = box_volume(); // half (2,1,3) at the origin
    ambient_volume_bounds(volume, out_min, out_max);
    CHECK_NEAR(out_min.x, -2.0f, 1.0e-6f);
    CHECK_NEAR(out_min.y, -1.0f, 1.0e-6f);
    CHECK_NEAR(out_min.z, -3.0f, 1.0e-6f);
    CHECK_NEAR(out_max.x, 2.0f, 1.0e-6f);
    CHECK_NEAR(out_max.y, 1.0f, 1.0e-6f);
    CHECK_NEAR(out_max.z, 3.0f, 1.0e-6f);

    volume.center = {1.0f, 2.0f, 3.0f};
    volume.half_extent = {0.5f, 2.0f, 1.0f};
    ambient_volume_bounds(volume, out_min, out_max);
    CHECK_NEAR(out_min.x, 0.5f, 1.0e-6f);
    CHECK_NEAR(out_min.y, 0.0f, 1.0e-6f);
    CHECK_NEAR(out_min.z, 2.0f, 1.0e-6f);
    CHECK_NEAR(out_max.x, 1.5f, 1.0e-6f);
    CHECK_NEAR(out_max.y, 4.0f, 1.0e-6f);
    CHECK_NEAR(out_max.z, 4.0f, 1.0e-6f);

    // Sphere shape axis-aligned: the ellipsoid reaches exactly +/- half_extent per axis.
    ambient_volume_bounds(sphere_volume(), out_min, out_max); // half (2,2,2) at the origin
    CHECK_NEAR(out_min.x, -2.0f, 1.0e-6f);
    CHECK_NEAR(out_min.y, -2.0f, 1.0e-6f);
    CHECK_NEAR(out_min.z, -2.0f, 1.0e-6f);
    CHECK_NEAR(out_max.x, 2.0f, 1.0e-6f);
    CHECK_NEAR(out_max.y, 2.0f, 1.0e-6f);
    CHECK_NEAR(out_max.z, 2.0f, 1.0e-6f);

    // Degenerate sizes collapse the AABB onto the centre (per axis).
    volume.half_extent = {0.0f, 0.0f, 0.0f};
    volume.center = {4.0f, 5.0f, 6.0f};
    ambient_volume_bounds(volume, out_min, out_max);
    CHECK_NEAR(out_min.x, 4.0f, 1.0e-6f);
    CHECK_NEAR(out_min.y, 5.0f, 1.0e-6f);
    CHECK_NEAR(out_min.z, 6.0f, 1.0e-6f);
    CHECK_NEAR(out_max.x, 4.0f, 1.0e-6f);
    CHECK_NEAR(out_max.y, 5.0f, 1.0e-6f);
    CHECK_NEAR(out_max.z, 6.0f, 1.0e-6f);

    volume.half_extent = {0.0f, 2.0f, 3.0f};
    volume.center = {1.0f, 1.0f, 1.0f};
    ambient_volume_bounds(volume, out_min, out_max);
    CHECK_NEAR(out_min.x, 1.0f, 1.0e-6f);
    CHECK_NEAR(out_min.y, -1.0f, 1.0e-6f);
    CHECK_NEAR(out_min.z, -2.0f, 1.0e-6f);
    CHECK_NEAR(out_max.x, 1.0f, 1.0e-6f);
    CHECK_NEAR(out_max.y, 3.0f, 1.0e-6f);
    CHECK_NEAR(out_max.z, 4.0f, 1.0e-6f);

    // The AABB stays centred on the volume for any rotation (min + max == 2 * centre).
    volume.center = {1.0f, -2.0f, 3.0f};
    volume.half_extent = {2.0f, 1.0f, 3.0f};
    volume.rotation_euler = {0.3f, -0.2f, 0.5f};
    ambient_volume_bounds(volume, out_min, out_max);
    CHECK_NEAR(out_min.x + out_max.x, 2.0f, 1.0e-5f);
    CHECK_NEAR(out_min.y + out_max.y, -4.0f, 1.0e-5f);
    CHECK_NEAR(out_min.z + out_max.z, 6.0f, 1.0e-5f);
    CHECK(out_min.x <= volume.center.x && volume.center.x <= out_max.x);
    CHECK(out_min.y <= volume.center.y && volume.center.y <= out_max.y);
    CHECK(out_min.z <= volume.center.z && volume.center.z <= out_max.z);
}

TEST_CASE(ambient_volume_bounds_rotated_contains_corners) {
    Vec3 out_min{};
    Vec3 out_max{};

    // Rz(theta) with theta = 0.6: the AABB extent along x is cos*hx + sin*hy (and swapped
    // for y), which is also the exact AABB of the eight rotated corners computed below.
    AmbientVolume volume;
    volume.center = {1.0f, 2.0f, 3.0f};
    volume.half_extent = {2.0f, 1.0f, 3.0f};
    volume.rotation_euler = {0.0f, 0.0f, 0.6f};
    ambient_volume_bounds(volume, out_min, out_max);

    const f32 c = std::cos(0.6f);
    const f32 s = std::sin(0.6f);
    const f32 extent_x = c * 2.0f + s * 1.0f;
    const f32 extent_y = s * 2.0f + c * 1.0f;
    CHECK_NEAR(out_min.x, 1.0f - extent_x, 1.0e-4f);
    CHECK_NEAR(out_max.x, 1.0f + extent_x, 1.0e-4f);
    CHECK_NEAR(out_min.y, 2.0f - extent_y, 1.0e-4f);
    CHECK_NEAR(out_max.y, 2.0f + extent_y, 1.0e-4f);
    CHECK_NEAR(out_min.z, 0.0f, 1.0e-4f);
    CHECK_NEAR(out_max.z, 6.0f, 1.0e-4f);

    Vec3 corner_min{std::numeric_limits<f32>::max(), std::numeric_limits<f32>::max(),
                    std::numeric_limits<f32>::max()};
    Vec3 corner_max{-std::numeric_limits<f32>::max(), -std::numeric_limits<f32>::max(),
                    -std::numeric_limits<f32>::max()};
    for (const f32 sign_x : {-1.0f, 1.0f}) {
        for (const f32 sign_y : {-1.0f, 1.0f}) {
            for (const f32 sign_z : {-1.0f, 1.0f}) {
                const f32 lx = sign_x * 2.0f;
                const f32 ly = sign_y * 1.0f;
                const f32 lz = sign_z * 3.0f;
                const Vec3 corner{1.0f + c * lx - s * ly, 2.0f + s * lx + c * ly, 3.0f + lz};
                CHECK(corner.x >= out_min.x - 1.0e-5f && corner.x <= out_max.x + 1.0e-5f);
                CHECK(corner.y >= out_min.y - 1.0e-5f && corner.y <= out_max.y + 1.0e-5f);
                CHECK(corner.z >= out_min.z - 1.0e-5f && corner.z <= out_max.z + 1.0e-5f);
                corner_min.x = std::min(corner_min.x, corner.x);
                corner_min.y = std::min(corner_min.y, corner.y);
                corner_min.z = std::min(corner_min.z, corner.z);
                corner_max.x = std::max(corner_max.x, corner.x);
                corner_max.y = std::max(corner_max.y, corner.y);
                corner_max.z = std::max(corner_max.z, corner.z);
            }
        }
    }
    CHECK_NEAR(out_min.x, corner_min.x, 1.0e-4f);
    CHECK_NEAR(out_min.y, corner_min.y, 1.0e-4f);
    CHECK_NEAR(out_min.z, corner_min.z, 1.0e-4f);
    CHECK_NEAR(out_max.x, corner_max.x, 1.0e-4f);
    CHECK_NEAR(out_max.y, corner_max.y, 1.0e-4f);
    CHECK_NEAR(out_max.z, corner_max.z, 1.0e-4f);

    // Quarter turns swap the in-plane extents: Rz(90deg) -> x extent hy, y extent hx;
    // Rx(90deg) -> y extent hz, z extent hy (Rx maps +Y to +Z, +Z to -Y).
    volume.rotation_euler = {0.0f, 0.0f, 1.570796326795f};
    ambient_volume_bounds(volume, out_min, out_max);
    CHECK_NEAR(out_min.x, 0.0f, 1.0e-4f);  // 1 - hy
    CHECK_NEAR(out_max.x, 2.0f, 1.0e-4f);  // 1 + hy
    CHECK_NEAR(out_min.y, 0.0f, 1.0e-4f);  // 2 - hx
    CHECK_NEAR(out_max.y, 4.0f, 1.0e-4f);  // 2 + hx
    CHECK_NEAR(out_min.z, 0.0f, 1.0e-4f);
    CHECK_NEAR(out_max.z, 6.0f, 1.0e-4f);

    volume.rotation_euler = {1.570796326795f, 0.0f, 0.0f};
    ambient_volume_bounds(volume, out_min, out_max);
    CHECK_NEAR(out_min.x, -1.0f, 1.0e-4f); // 1 - hx
    CHECK_NEAR(out_max.x, 3.0f, 1.0e-4f);  // 1 + hx
    CHECK_NEAR(out_min.y, -1.0f, 1.0e-4f); // 2 - hz
    CHECK_NEAR(out_max.y, 5.0f, 1.0e-4f);  // 2 + hz
    CHECK_NEAR(out_min.z, 2.0f, 1.0e-4f);  // 3 - hy
    CHECK_NEAR(out_max.z, 4.0f, 1.0e-4f);  // 3 + hy
}

TEST_CASE(ambient_volume_bounds_frame_union_contains_voxels) {
    AmbientVolume a;
    a.center = {-5.0f, 0.0f, 0.0f};
    a.half_extent = {1.0f, 2.0f, 3.0f};
    AmbientVolume b;
    b.center = {5.0f, 1.0f, 0.0f};
    b.half_extent = {2.0f, 1.0f, 1.0f};
    const std::array<AmbientVolume, 2> volumes{a, b};

    const FrameFixture fixture = make_frame(volumes, {0.0f, 0.0f, 10.0f}, {4, 3, 5}, 2);
    const AmbientVolumeFrame& frame = fixture.frame;
    CHECK(frame.enabled);

    // The frame AABB is the union of the per-volume AABBs.
    CHECK_NEAR(frame.bounds_min.x, -6.0f, 1.0e-6f);
    CHECK_NEAR(frame.bounds_min.y, -2.0f, 1.0e-6f);
    CHECK_NEAR(frame.bounds_min.z, -3.0f, 1.0e-6f);
    CHECK_NEAR(frame.bounds_max.x, 7.0f, 1.0e-6f);
    CHECK_NEAR(frame.bounds_max.y, 2.0f, 1.0e-6f);
    CHECK_NEAR(frame.bounds_max.z, 3.0f, 1.0e-6f);

    for (const AmbientVolume& volume : volumes) {
        Vec3 volume_min{};
        Vec3 volume_max{};
        ambient_volume_bounds(volume, volume_min, volume_max);
        CHECK(volume_min.x >= frame.bounds_min.x && volume_max.x <= frame.bounds_max.x);
        CHECK(volume_min.y >= frame.bounds_min.y && volume_max.y <= frame.bounds_max.y);
        CHECK(volume_min.z >= frame.bounds_min.z && volume_max.z <= frame.bounds_max.z);
    }

    // Every voxel centre lies inside the frame bounds and maps back to its own voxel.
    const Vec3 extent = frame.bounds_max - frame.bounds_min;
    for (u32 z = 0; z < frame.grid_resolution[2]; ++z) {
        for (u32 y = 0; y < frame.grid_resolution[1]; ++y) {
            for (u32 x = 0; x < frame.grid_resolution[0]; ++x) {
                const Vec3 centre{frame.bounds_min.x +
                                      extent.x * (static_cast<f32>(x) + 0.5f) /
                                          static_cast<f32>(frame.grid_resolution[0]),
                                  frame.bounds_min.y +
                                      extent.y * (static_cast<f32>(y) + 0.5f) /
                                          static_cast<f32>(frame.grid_resolution[1]),
                                  frame.bounds_min.z +
                                      extent.z * (static_cast<f32>(z) + 0.5f) /
                                          static_cast<f32>(frame.grid_resolution[2])};
                CHECK(centre.x >= frame.bounds_min.x && centre.x <= frame.bounds_max.x);
                CHECK(centre.y >= frame.bounds_min.y && centre.y <= frame.bounds_max.y);
                CHECK(centre.z >= frame.bounds_min.z && centre.z <= frame.bounds_max.z);
                const std::array<u32, 3> coord{x, y, z};
                CHECK(frame.voxel_for(centre) == coord);
                CHECK(frame.voxel_index_for(centre) < frame.voxel_count());
            }
        }
    }
}

TEST_CASE(ambient_volume_unit_position_axis_aligned) {
    AmbientVolume volume;
    volume.center = {1.0f, 2.0f, 3.0f};
    volume.half_extent = {2.0f, 1.0f, 4.0f};
    const AmbientVolumeGpuRecord record = pack_ambient_volume(volume, 1.0f);

    const auto check_unit = [&record](const Vec3& world, const Vec3& expected) {
        const Vec3 unit = ambient_volume_unit_position(record, world);
        CHECK_NEAR(unit.x, expected.x, 1.0e-6f);
        CHECK_NEAR(unit.y, expected.y, 1.0e-6f);
        CHECK_NEAR(unit.z, expected.z, 1.0e-6f);
    };

    check_unit({1.0f, 2.0f, 3.0f}, {0.0f, 0.0f, 0.0f});          // centre
    check_unit({3.0f, 2.0f, 3.0f}, {1.0f, 0.0f, 0.0f});          // +x face centre
    check_unit({1.0f, 1.0f, 3.0f}, {0.0f, -1.0f, 0.0f});         // -y face centre
    check_unit({0.0f, 2.0f, 7.0f}, {-0.5f, 0.0f, 1.0f});         // mixed offsets
    check_unit({2.0f, 2.5f, 1.0f}, {0.5f, 0.5f, -0.5f});         // half-way offsets
    check_unit({1.0f, 2.0f, 11.0f}, {0.0f, 0.0f, 2.0f});         // affine: no clamp outside
    check_unit({2.0f, 4.0f, 6.0f}, {0.5f, 2.0f, 0.75f});         // centre + (1,2,3)
    check_unit({0.0f, 0.0f, 0.0f}, {-0.5f, -2.0f, -0.75f});      // centre - (1,2,3): negated

    // Degenerate zero half extent: the centre still maps to the unit origin.
    AmbientVolume flat;
    flat.center = {5.0f, 5.0f, 5.0f};
    flat.half_extent = {0.0f, 0.0f, 0.0f};
    const AmbientVolumeGpuRecord flat_record = pack_ambient_volume(flat, 1.0f);
    const Vec3 flat_unit = ambient_volume_unit_position(flat_record, flat.center);
    CHECK_NEAR(flat_unit.x, 0.0f, 1.0e-6f);
    CHECK_NEAR(flat_unit.y, 0.0f, 1.0e-6f);
    CHECK_NEAR(flat_unit.z, 0.0f, 1.0e-6f);
}

TEST_CASE(ambient_volume_unit_position_rotated_properties) {
    // Properties every correct world->unit map must keep under rotation: the centre maps
    // to 0, opposite offsets negate, doubling the offset doubles the unit position, and a
    // face-centre offset lands at unit length 1 on a single axis.
    AmbientVolume volume;
    volume.center = {10.0f, 0.0f, -2.0f};
    volume.half_extent = {2.0f, 1.0f, 3.0f};
    volume.rotation_euler = {0.3f, -0.5f, 0.9f};
    AmbientVolumeGpuRecord record = pack_ambient_volume(volume, 1.0f);

    const Vec3 centre_unit = ambient_volume_unit_position(record, volume.center);
    CHECK_NEAR(centre_unit.x, 0.0f, 1.0e-5f);
    CHECK_NEAR(centre_unit.y, 0.0f, 1.0e-5f);
    CHECK_NEAR(centre_unit.z, 0.0f, 1.0e-5f);

    const Vec3 plus = ambient_volume_unit_position(record, {11.0f, 2.0f, 1.0f}); // centre + (1,2,3)
    const Vec3 minus = ambient_volume_unit_position(record, {9.0f, -2.0f, -5.0f}); // centre - (1,2,3)
    CHECK_NEAR(plus.x, -minus.x, 1.0e-5f);
    CHECK_NEAR(plus.y, -minus.y, 1.0e-5f);
    CHECK_NEAR(plus.z, -minus.z, 1.0e-5f);
    const Vec3 doubled =
        ambient_volume_unit_position(record, {12.0f, 4.0f, 4.0f}); // centre + 2*(1,2,3)
    CHECK_NEAR(doubled.x, 2.0f * plus.x, 1.0e-5f);
    CHECK_NEAR(doubled.y, 2.0f * plus.y, 1.0e-5f);
    CHECK_NEAR(doubled.z, 2.0f * plus.z, 1.0e-5f);

    // Rz(90deg): offsets along the rotated face normals have unit length 1.
    volume.rotation_euler = {0.0f, 0.0f, 1.570796326795f};
    record = pack_ambient_volume(volume, 1.0f);
    const auto check_unit_length = [&record](const Vec3& world) {
        const Vec3 unit = ambient_volume_unit_position(record, world);
        CHECK_NEAR(length(unit), 1.0f, 1.0e-4f);
        CHECK_NEAR(std::fabs(unit.x) + std::fabs(unit.y) + std::fabs(unit.z), 1.0f, 1.0e-4f);
    };
    check_unit_length({10.0f, 2.0f, -2.0f});  // centre + hx along world Y (local X face)
    check_unit_length({11.0f, 0.0f, -2.0f});  // centre + hy along world X (local Y face)
    check_unit_length({10.0f, 0.0f, 1.0f});   // centre + hz along world Z (local Z face)
}

TEST_CASE(ambient_volume_unit_position_rotated_direction) {
    // Header contract: rotation_euler is XYZ with R = Rz * Ry * Rx defining the local
    // axes, and Mat4 maps local to world. So for Rz(+90deg) the local X axis points along
    // world +Y and the local Y axis along world -X: the face centres below must read back
    // as +X / +Y / +Z in unit space.
    AmbientVolume volume;
    volume.center = {10.0f, 0.0f, -2.0f};
    volume.half_extent = {2.0f, 1.0f, 3.0f};
    volume.rotation_euler = {0.0f, 0.0f, 1.570796326795f};
    const AmbientVolumeGpuRecord record = pack_ambient_volume(volume, 1.0f);

    const Vec3 along_y = ambient_volume_unit_position(record, {10.0f, 2.0f, -2.0f});
    CHECK_NEAR(along_y.x, 1.0f, 1.0e-4f);
    CHECK_NEAR(along_y.y, 0.0f, 1.0e-4f);
    CHECK_NEAR(along_y.z, 0.0f, 1.0e-4f);

    const Vec3 along_minus_x = ambient_volume_unit_position(record, {9.0f, 0.0f, -2.0f});
    CHECK_NEAR(along_minus_x.x, 0.0f, 1.0e-4f);
    CHECK_NEAR(along_minus_x.y, 1.0f, 1.0e-4f);
    CHECK_NEAR(along_minus_x.z, 0.0f, 1.0e-4f);

    const Vec3 along_z = ambient_volume_unit_position(record, {10.0f, 0.0f, 1.0f});
    CHECK_NEAR(along_z.x, 0.0f, 1.0e-4f);
    CHECK_NEAR(along_z.y, 0.0f, 1.0e-4f);
    CHECK_NEAR(along_z.z, 1.0f, 1.0e-4f);
}

TEST_CASE(ambient_volume_distance_fade_boundaries) {
    const auto fade_at = [](const AmbientVolume& volume, const Vec3& camera) {
        return ambient_volume_distance_fade(volume, camera);
    };

    AmbientVolume volume = box_volume(); // centre at the origin

    // cull_distance == 0 disables distance culling entirely, fade range or not.
    volume.cull_distance = 0.0f;
    volume.cull_fade_range = 0.0f;
    CHECK_NEAR(fade_at(volume, {1000.0f, 0.0f, 0.0f}), 1.0f, 0.0f);
    volume.cull_fade_range = 4.0f;
    CHECK_NEAR(fade_at(volume, {1000.0f, 0.0f, 0.0f}), 1.0f, 0.0f);

    // Hard cut (fade range 0): inside and exactly at cull_distance stay 1, beyond is 0.
    volume.cull_distance = 10.0f;
    volume.cull_fade_range = 0.0f;
    CHECK_NEAR(fade_at(volume, {0.0f, 0.0f, 9.0f}), 1.0f, 0.0f);
    CHECK_NEAR(fade_at(volume, {0.0f, 0.0f, 10.0f}), 1.0f, 0.0f);
    CHECK_NEAR(fade_at(volume, {0.0f, 0.0f, 10.5f}), 0.0f, 0.0f);
    CHECK_NEAR(fade_at(volume, {0.0f, 0.0f, 11.0f}), 0.0f, 0.0f);

    // Fade band [cull - range, cull]: linear down to 0 at cull_distance, clamped at 1 above.
    volume.cull_fade_range = 4.0f;
    CHECK_NEAR(fade_at(volume, {0.0f, 0.0f, 0.0f}), 1.0f, 0.0f);  // (10-0)/4 saturates to 1
    CHECK_NEAR(fade_at(volume, {0.0f, 0.0f, 6.0f}), 1.0f, 1.0e-6f);
    CHECK_NEAR(fade_at(volume, {0.0f, 0.0f, 7.0f}), 0.75f, 1.0e-6f);
    CHECK_NEAR(fade_at(volume, {0.0f, 0.0f, 8.0f}), 0.5f, 1.0e-6f);
    CHECK_NEAR(fade_at(volume, {0.0f, 0.0f, 10.0f}), 0.0f, 1.0e-6f);
    CHECK_NEAR(fade_at(volume, {0.0f, 0.0f, 12.0f}), 0.0f, 0.0f);

    // Distance is Euclidean centre-to-camera: (3,4,0) to the origin is 5.
    volume.center = {3.0f, 4.0f, 0.0f};
    volume.cull_distance = 10.0f;
    volume.cull_fade_range = 10.0f;
    CHECK_NEAR(fade_at(volume, {0.0f, 0.0f, 0.0f}), 0.5f, 1.0e-6f);
    CHECK_NEAR(fade_at(volume, volume.center), 1.0f, 0.0f);

    // Monotone non-increasing as the camera recedes through and past the fade band.
    volume.center = {0.0f, 0.0f, 0.0f};
    volume.cull_fade_range = 4.0f;
    f32 previous = 2.0f;
    for (u32 step = 0; step <= 12; ++step) {
        const f32 fade = fade_at(volume, {0.0f, 0.0f, static_cast<f32>(step)});
        CHECK(fade <= previous + 1.0e-6f);
        CHECK(fade >= 0.0f && fade <= 1.0f);
        previous = fade;
    }
}

TEST_CASE(ambient_volume_frame_defaults_and_degenerate_prepare) {
    // A default-constructed frame is the disabled identity configuration.
    const AmbientVolumeFrame fallback;
    CHECK(!fallback.enabled);
    CHECK(fallback.volume_count == 0u);
    CHECK(fallback.grid.empty());
    const std::array<u32, 3> default_resolution{kAmbientVolumeDefaultGridX,
                                                kAmbientVolumeDefaultGridY,
                                                kAmbientVolumeDefaultGridZ};
    CHECK(fallback.grid_resolution == default_resolution);
    CHECK(fallback.max_per_voxel == kAmbientVolumeDefaultMaxPerVoxel);
    CHECK_NEAR(fallback.bounds_min.x, 0.0f, 0.0f);
    CHECK_NEAR(fallback.bounds_min.y, 0.0f, 0.0f);
    CHECK_NEAR(fallback.bounds_min.z, 0.0f, 0.0f);
    CHECK_NEAR(fallback.bounds_max.x, 1.0f, 0.0f);
    CHECK_NEAR(fallback.bounds_max.y, 1.0f, 0.0f);
    CHECK_NEAR(fallback.bounds_max.z, 1.0f, 0.0f);
    CHECK(fallback.voxel_entry_count(0, 0, 0) == 0u);
    CHECK(fallback.voxel_entry_count(5, 5, 5) == 0u);
    const AmbientVolumeSample fallback_sample = sample_ambient_volumes(fallback, {0.5f, 0.5f, 0.5f});
    CHECK(!fallback_sample.inside_grid);
    CHECK(fallback_sample.volume == kAmbientVolumeInvalidIndex);
    CHECK(fallback_sample.considered == 0u);
    CHECK_NEAR(fallback_sample.coverage, 0.0f, 0.0f);

    // Empty input: prepare clamps the grid config into [1, kAmbientVolumeMaxGridAxis] per
    // axis and max_per_voxel into [1, kAmbientVolumeMaxPerVoxelLimit], then stays disabled
    // with the default bounds and no grid storage.
    AmbientVolumeFrame empty;
    prepare_ambient_volumes(std::span<const AmbientVolume>{}, {0.0f, 0.0f, 0.0f}, {0, 1000, 4}, 0,
                            empty);
    CHECK(!empty.enabled);
    CHECK(empty.volume_count == 0u);
    CHECK(empty.grid.empty());
    const std::array<u32, 3> clamped{1, 64, 4};
    CHECK(empty.grid_resolution == clamped);
    CHECK(empty.max_per_voxel == 1u);
    CHECK(empty.params.counts.z == 1u);
    CHECK(empty.params.counts.w == 2u); // grid stride = max_per_voxel + 1
    CHECK_NEAR(empty.bounds_min.x, 0.0f, 0.0f);
    CHECK_NEAR(empty.bounds_max.x, 1.0f, 0.0f);

    // max_per_voxel above the hard cap clamps to kAmbientVolumeMaxPerVoxelLimit.
    AmbientVolumeFrame capped;
    const std::array<AmbientVolume, 1> volumes{box_volume()};
    prepare_ambient_volumes(volumes, {0.0f, 0.0f, 10.0f}, {2, 2, 2}, 999, capped);
    CHECK(capped.enabled);
    CHECK(capped.max_per_voxel == kAmbientVolumeMaxPerVoxelLimit);
    CHECK(capped.grid_stride() == kAmbientVolumeMaxPerVoxelLimit + 1u);
    CHECK(capped.grid.size() == static_cast<usize>(8) * 9u);

    // Invisible and zero-extent volumes never enable the frame.
    AmbientVolume invisible = box_volume();
    invisible.visible = false;
    AmbientVolume flat = box_volume();
    flat.half_extent = {0.0f, 1.0f, 1.0f};
    const std::array<AmbientVolume, 2> skipped{invisible, flat};
    AmbientVolumeFrame skipped_frame;
    prepare_ambient_volumes(skipped, {0.0f, 0.0f, 10.0f}, {4, 4, 4}, 4, skipped_frame);
    CHECK(!skipped_frame.enabled);
    CHECK(skipped_frame.volume_count == 0u);
    CHECK(skipped_frame.grid.empty());
}
