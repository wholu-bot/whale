// Direct oracles for the pure ImportSettings helpers named in
// ImportSettings.h: classify_import_kind, import_kind_name,
// texture_format_name / parse_texture_format, mesh_up_axis_name /
// parse_mesh_up_axis, material_class_name / parse_material_class,
// conflict_policy_name / parse_conflict_policy, cook_state_name /
// parse_cook_state, and canonical_import_options.
//
// No ImportPipeline/Scene is involved: classify_import_kind only reads the
// final extension of a path and canonical_import_options only serializes an
// ImportOptions value. The classification table and the canonical goldens
// are hand-built from the header contracts (the accepted source kinds and
// the "deterministic serialization used for the options hash" note at
// ImportSettings.h:118-120) and the struct defaults at
// ImportSettings.h:58-103, not by running a pipeline import. The canonical
// string matters byte-for-byte because ImportPipeline::options_hash hashes
// it; a silent format change would spuriously reimport every asset.
#include "whale/editor/ImportSettings.h"
#include "test_framework.h"

#include <array>
#include <functional>
#include <string>
#include <string_view>
#include <vector>

using namespace whale;
using namespace whale::editor;

namespace {

struct ClassifyCase {
    std::string_view path;
    ImportKind expected;
};

struct MutationCase {
    usize line;
    std::string_view expected_line;
    std::function<void(ImportOptions&)> apply;
};

std::vector<std::string> canonical_lines(const ImportOptions& options) {
    const std::string text = canonical_import_options(options);
    std::vector<std::string> lines;
    usize begin = 0;
    while (begin < text.size()) {
        const usize end = text.find('\n', begin);
        if (end == std::string::npos) {
            lines.push_back(text.substr(begin));
            break;
        }
        lines.push_back(text.substr(begin, end - begin));
        begin = end + 1;
    }
    return lines;
}

constexpr char kDefaultGolden[] =
    "texture.srgb=1\n"
    "texture.format=auto\n"
    "texture.mips=0\n"
    "texture.normal_map=0\n"
    "texture.alpha_cutoff=0.500000\n"
    "mesh.scale=1.000000\n"
    "mesh.up_axis=y\n"
    "mesh.normals=1\n"
    "mesh.tangents=1\n"
    "mesh.lod_bias=0.000000\n"
    "material.class=surface\n"
    "material.base_color=0.820000,0.840000,0.880000,1.000000\n"
    "material.metallic=0.000000\n"
    "material.roughness=0.450000\n"
    "material.emissive=0.000000\n";

} // namespace

TEST_CASE(import_settings_classify_table_case_and_last_suffix) {
    // Accepted sets, by hand: textures png/jpg/jpeg/tga/hdr, meshes
    // gltf/glb, materials mat; everything else is Unknown (the pipeline
    // rejects Unknown sources as unsupported). Extension matching is
    // case-insensitive and only the final suffix of the path counts.
    constexpr std::array<ClassifyCase, 31> kCases = {{
        {"assets/checker.png", ImportKind::Texture},
        {"assets/photo.jpg", ImportKind::Texture},
        {"assets/photo.jpeg", ImportKind::Texture},
        {"assets/skin.tga", ImportKind::Texture},
        {"assets/studio.hdr", ImportKind::Texture},
        {"assets/cube.gltf", ImportKind::Mesh},
        {"assets/cube.glb", ImportKind::Mesh},
        {"assets/hero.mat", ImportKind::Material},
        {"Assets/Checker.PNG", ImportKind::Texture},
        {"photo.JpEg", ImportKind::Texture},
        {"scene.GLB", ImportKind::Mesh},
        {"skin.MaT", ImportKind::Material},
        {"env.HDR", ImportKind::Texture},
        {"tex.png.gltf", ImportKind::Mesh},
        {"mesh.gltf.png", ImportKind::Texture},
        {"mat.mat.glb", ImportKind::Mesh},
        {"a.b.c.tga", ImportKind::Texture},
        {"C:\\Art\\hero.GLB", ImportKind::Mesh},
        {"C:\\Art\\tex.png.txt", ImportKind::Unknown},
        {"assets.v2/readme", ImportKind::Unknown},
        {"folder.png/noext", ImportKind::Unknown},
        {"C:\\Art.v2\\hero", ImportKind::Unknown},
        {"", ImportKind::Unknown},
        {"README", ImportKind::Unknown},
        {"file.", ImportKind::Unknown},
        {"tex.png.", ImportKind::Unknown},
        {"archive.zip", ImportKind::Unknown},
        {"model.fbx", ImportKind::Unknown},
        {"tex.bmp", ImportKind::Unknown},
        {"tex.webp", ImportKind::Unknown},
        {"tex.gif", ImportKind::Unknown},
    }};
    for (const ClassifyCase& test_case : kCases) {
        CHECK(classify_import_kind(test_case.path) == test_case.expected);
    }
}

TEST_CASE(import_settings_enum_names_exhaustive_and_invalid_fallback) {
    CHECK(import_kind_name(ImportKind::Texture) == "Texture");
    CHECK(import_kind_name(ImportKind::Mesh) == "Mesh");
    CHECK(import_kind_name(ImportKind::Material) == "Material");
    CHECK(import_kind_name(ImportKind::Unknown) == "Unknown");

    CHECK(texture_format_name(TextureFormat::Auto) == "auto");
    CHECK(texture_format_name(TextureFormat::Rgba8) == "rgba8");
    CHECK(texture_format_name(TextureFormat::Bc7) == "bc7");
    CHECK(texture_format_name(TextureFormat::Bc5) == "bc5");
    CHECK(texture_format_name(TextureFormat::Astc4x4) == "astc4x4");

    CHECK(mesh_up_axis_name(MeshUpAxis::Y) == "y");
    CHECK(mesh_up_axis_name(MeshUpAxis::Z) == "z");

    CHECK(material_class_name(MaterialClass::Surface) == "surface");
    CHECK(material_class_name(MaterialClass::Masked) == "masked");
    CHECK(material_class_name(MaterialClass::Translucent) == "translucent");
    CHECK(material_class_name(MaterialClass::Unlit) == "unlit");

    CHECK(conflict_policy_name(ConflictPolicy::Replace) == "replace");
    CHECK(conflict_policy_name(ConflictPolicy::KeepBoth) == "keep_both");
    CHECK(conflict_policy_name(ConflictPolicy::Fail) == "fail");

    CHECK(cook_state_name(CookState::NotCooked) == "not_cooked");
    CHECK(cook_state_name(CookState::Current) == "current");
    CHECK(cook_state_name(CookState::Stale) == "stale");
    CHECK(cook_state_name(CookState::Error) == "error");

    // Out-of-range enumerators degrade to the default token of each table
    // instead of an empty string, so canonical serialization stays total
    // even if a caller manufactures an invalid enum value.
    CHECK(import_kind_name(static_cast<ImportKind>(99)) == "Unknown");
    CHECK(texture_format_name(static_cast<TextureFormat>(99)) == "auto");
    CHECK(mesh_up_axis_name(static_cast<MeshUpAxis>(99)) == "y");
    CHECK(material_class_name(static_cast<MaterialClass>(99)) == "surface");
    CHECK(conflict_policy_name(static_cast<ConflictPolicy>(99)) == "replace");
    CHECK(cook_state_name(static_cast<CookState>(99)) == "not_cooked");
}

TEST_CASE(import_settings_parse_roundtrips_aliases_and_rejections) {
    // name -> parse roundtrips for every parseable enumerator. AssetMeta
    // serialization writes these tokens and its parser reads them back, so
    // a token that does not roundtrip would corrupt stored sidecars.
    struct FormatCase {
        TextureFormat format;
        std::string_view token;
    };
    constexpr std::array<FormatCase, 5> kFormats = {{
        {TextureFormat::Auto, "auto"},
        {TextureFormat::Rgba8, "rgba8"},
        {TextureFormat::Bc7, "bc7"},
        {TextureFormat::Bc5, "bc5"},
        {TextureFormat::Astc4x4, "astc4x4"},
    }};
    for (const FormatCase& test_case : kFormats) {
        TextureFormat parsed = TextureFormat::Bc5;
        REQUIRE(parse_texture_format(test_case.token, parsed));
        CHECK(parsed == test_case.format);
        CHECK(texture_format_name(parsed) == test_case.token);
    }

    struct ClassCase {
        MaterialClass material_class;
        std::string_view token;
    };
    constexpr std::array<ClassCase, 4> kClasses = {{
        {MaterialClass::Surface, "surface"},
        {MaterialClass::Masked, "masked"},
        {MaterialClass::Translucent, "translucent"},
        {MaterialClass::Unlit, "unlit"},
    }};
    for (const ClassCase& test_case : kClasses) {
        MaterialClass parsed = MaterialClass::Unlit;
        REQUIRE(parse_material_class(test_case.token, parsed));
        CHECK(parsed == test_case.material_class);
        CHECK(material_class_name(parsed) == test_case.token);
    }

    struct CookCase {
        CookState state;
        std::string_view token;
    };
    constexpr std::array<CookCase, 4> kCookStates = {{
        {CookState::NotCooked, "not_cooked"},
        {CookState::Current, "current"},
        {CookState::Stale, "stale"},
        {CookState::Error, "error"},
    }};
    for (const CookCase& test_case : kCookStates) {
        CookState parsed = CookState::Error;
        REQUIRE(parse_cook_state(test_case.token, parsed));
        CHECK(parsed == test_case.state);
        CHECK(cook_state_name(parsed) == test_case.token);
    }

    struct PolicyCase {
        ConflictPolicy policy;
        std::string_view token;
    };
    constexpr std::array<PolicyCase, 3> kPolicies = {{
        {ConflictPolicy::Replace, "replace"},
        {ConflictPolicy::KeepBoth, "keep_both"},
        {ConflictPolicy::Fail, "fail"},
    }};
    for (const PolicyCase& test_case : kPolicies) {
        ConflictPolicy parsed = ConflictPolicy::Fail;
        REQUIRE(parse_conflict_policy(test_case.token, parsed));
        CHECK(parsed == test_case.policy);
        CHECK(conflict_policy_name(parsed) == test_case.token);
    }

    // Documented aliases: the up-axis parser also accepts upper case, and
    // the conflict parser also accepts the hyphenated spelling. Both alias
    // spellings canonicalize back to the name() token.
    MeshUpAxis axis = MeshUpAxis::Z;
    REQUIRE(parse_mesh_up_axis("Y", axis));
    CHECK(axis == MeshUpAxis::Y);
    CHECK(mesh_up_axis_name(axis) == "y");
    REQUIRE(parse_mesh_up_axis("Z", axis));
    CHECK(axis == MeshUpAxis::Z);
    CHECK(mesh_up_axis_name(axis) == "z");
    REQUIRE(parse_mesh_up_axis("y", axis));
    CHECK(axis == MeshUpAxis::Y);
    REQUIRE(parse_mesh_up_axis("z", axis));
    CHECK(axis == MeshUpAxis::Z);

    ConflictPolicy policy = ConflictPolicy::Replace;
    REQUIRE(parse_conflict_policy("keep-both", policy));
    CHECK(policy == ConflictPolicy::KeepBoth);
    CHECK(conflict_policy_name(policy) == "keep_both");

    // Rejections: wrong case, padding and near-miss tokens fail and leave
    // the caller's out-parameter untouched (sentinel value preserved).
    TextureFormat format = TextureFormat::Bc5;
    for (const std::string_view bad : {"BC7", "AUTO", "", " bc7", "bc7 ", "bc", "bc77", "astc6x6"}) {
        CHECK(!parse_texture_format(bad, format));
        CHECK(format == TextureFormat::Bc5);
    }

    MeshUpAxis axis_sentinel = MeshUpAxis::Z;
    for (const std::string_view bad : {"x", "yy", "", "Y ", " y", "1", "up"}) {
        CHECK(!parse_mesh_up_axis(bad, axis_sentinel));
        CHECK(axis_sentinel == MeshUpAxis::Z);
    }

    MaterialClass class_sentinel = MaterialClass::Unlit;
    for (const std::string_view bad : {"Surface", "SURFACE", "", "surf", "masked ", "lit"}) {
        CHECK(!parse_material_class(bad, class_sentinel));
        CHECK(class_sentinel == MaterialClass::Unlit);
    }

    ConflictPolicy policy_sentinel = ConflictPolicy::Fail;
    for (const std::string_view bad : {"FAIL", "keepboth", "keep_both ", "", "reject", "Replace"}) {
        CHECK(!parse_conflict_policy(bad, policy_sentinel));
        CHECK(policy_sentinel == ConflictPolicy::Fail);
    }

    CookState state_sentinel = CookState::Error;
    for (const std::string_view bad : {"Current", "not-cooked", "not_cooked ", "", "done", "NOT_COOKED"}) {
        CHECK(!parse_cook_state(bad, state_sentinel));
        CHECK(state_sentinel == CookState::Error);
    }
}

TEST_CASE(import_settings_canonical_default_golden_is_hash_stable) {
    const ImportOptions options;
    // Hand-built from the header defaults and the documented fixed order /
    // six-digit float precision. This string is hashed into stored
    // options_hash values, so any drift here is a reimport-visible break.
    CHECK(canonical_import_options(options) == kDefaultGolden);

    const std::vector<std::string> lines = canonical_lines(options);
    REQUIRE(lines.size() == 15);
    CHECK(!canonical_import_options(options).empty());
    CHECK(canonical_import_options(options).back() == '\n');

    // Two independently built default values serialize identically.
    const ImportOptions again;
    CHECK(options == again);
    CHECK(canonical_import_options(again) == kDefaultGolden);
}

TEST_CASE(import_settings_canonical_each_field_changes_only_its_line) {
    const ImportOptions base;
    const std::vector<std::string> base_lines = canonical_lines(base);
    REQUIRE(base_lines.size() == 15);

    // One mutation per canonical line, in the documented fixed order:
    // each change must alter exactly its own line and leave the other
    // fourteen byte-identical, so an options change reimports for one
    // reason only and never reshuffles unrelated fields.
    const std::array<MutationCase, 15> kMutations = {{
        {0, "texture.srgb=0", [](ImportOptions& o) { o.texture.srgb = false; }},
        {1, "texture.format=bc7", [](ImportOptions& o) { o.texture.format = TextureFormat::Bc7; }},
        {2, "texture.mips=4", [](ImportOptions& o) { o.texture.mips = 4; }},
        {3, "texture.normal_map=1", [](ImportOptions& o) { o.texture.normal_map = true; }},
        {4, "texture.alpha_cutoff=0.250000", [](ImportOptions& o) { o.texture.alpha_cutoff = 0.25f; }},
        {5, "mesh.scale=2.500000", [](ImportOptions& o) { o.mesh.scale = 2.5f; }},
        {6, "mesh.up_axis=z", [](ImportOptions& o) { o.mesh.up_axis = MeshUpAxis::Z; }},
        {7, "mesh.normals=0", [](ImportOptions& o) { o.mesh.import_normals = false; }},
        {8, "mesh.tangents=0", [](ImportOptions& o) { o.mesh.import_tangents = false; }},
        {9, "mesh.lod_bias=-0.250000", [](ImportOptions& o) { o.mesh.lod_bias = -0.25f; }},
        {10, "material.class=masked", [](ImportOptions& o) { o.material.material_class = MaterialClass::Masked; }},
        {11, "material.base_color=0.250000,0.500000,0.750000,0.125000",
         [](ImportOptions& o) { o.material.base_color = Vec4{0.25f, 0.5f, 0.75f, 0.125f}; }},
        {12, "material.metallic=0.750000", [](ImportOptions& o) { o.material.metallic = 0.75f; }},
        {13, "material.roughness=0.125000", [](ImportOptions& o) { o.material.roughness = 0.125f; }},
        {14, "material.emissive=2.500000", [](ImportOptions& o) { o.material.emissive_strength = 2.5f; }},
    }};
    for (const MutationCase& mutation : kMutations) {
        ImportOptions changed = base;
        mutation.apply(changed);
        CHECK(changed != base);
        CHECK(canonical_import_options(changed) != canonical_import_options(base));
        const std::vector<std::string> lines = canonical_lines(changed);
        REQUIRE(lines.size() == 15);
        CHECK(lines[mutation.line] == mutation.expected_line);
        for (usize index = 0; index < lines.size(); ++index) {
            if (index != mutation.line) {
                CHECK(lines[index] == base_lines[index]);
            }
        }
    }
}

TEST_CASE(import_settings_canonical_precision_rounding_and_custom_golden) {
    // Fixed six-digit precision rounds half-way cases by the usual
    // decimal rounding: the seventh digit decides.
    ImportOptions rounded_up;
    rounded_up.texture.alpha_cutoff = 0.1234567f;
    CHECK(canonical_lines(rounded_up)[4] == "texture.alpha_cutoff=0.123457");

    ImportOptions rounded_down;
    rounded_down.texture.alpha_cutoff = 0.1234564f;
    CHECK(canonical_lines(rounded_down)[4] == "texture.alpha_cutoff=0.123456");

    // Sub-precision differences canonicalize away: options that compare
    // unequal as structs still hash-stabilize to the same string when
    // they differ below the sixth decimal.
    ImportOptions coarse;
    ImportOptions fine = coarse;
    fine.texture.alpha_cutoff = 0.5000001f;
    CHECK(fine != coarse);
    CHECK(canonical_import_options(fine) == canonical_import_options(coarse));

    ImportOptions custom;
    custom.texture.srgb = false;
    custom.texture.format = TextureFormat::Astc4x4;
    custom.texture.mips = 7;
    custom.texture.normal_map = true;
    custom.texture.alpha_cutoff = 0.25f;
    custom.mesh.scale = 2.5f;
    custom.mesh.up_axis = MeshUpAxis::Z;
    custom.mesh.import_normals = false;
    custom.mesh.import_tangents = false;
    custom.mesh.lod_bias = -1.5f;
    custom.material.material_class = MaterialClass::Translucent;
    custom.material.base_color = Vec4{0.1f, 0.2f, 0.3f, 0.4f};
    custom.material.metallic = 0.75f;
    custom.material.roughness = 0.125f;
    custom.material.emissive_strength = 2.5f;

    const std::string expected =
        "texture.srgb=0\n"
        "texture.format=astc4x4\n"
        "texture.mips=7\n"
        "texture.normal_map=1\n"
        "texture.alpha_cutoff=0.250000\n"
        "mesh.scale=2.500000\n"
        "mesh.up_axis=z\n"
        "mesh.normals=0\n"
        "mesh.tangents=0\n"
        "mesh.lod_bias=-1.500000\n"
        "material.class=translucent\n"
        "material.base_color=0.100000,0.200000,0.300000,0.400000\n"
        "material.metallic=0.750000\n"
        "material.roughness=0.125000\n"
        "material.emissive=2.500000\n";
    CHECK(canonical_import_options(custom) == expected);
}
