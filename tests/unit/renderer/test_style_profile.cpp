#include "whale/renderer/Material.h"
#include "whale/renderer/StyleProfile.h"
#include "test_framework.h"
#include "test_paths.h"

#include <array>
#include <cstring>
#include <filesystem>
#include <limits>
#include <string>

using namespace whale;

namespace {

[[nodiscard]] const renderer::StyleProfile& builtin(const char* name) {
    const renderer::StyleProfile* profile = renderer::find_builtin_style_profile(name);
    CHECK(profile != nullptr);
    static const renderer::StyleProfile fallback;
    return profile != nullptr ? *profile : fallback;
}

[[nodiscard]] bool contains(const std::string& text, const char* needle) {
    return text.find(needle) != std::string::npos;
}

} // namespace

TEST_CASE(style_profile_round_trip) {
    for (const renderer::StyleProfile& profile : renderer::builtin_style_profiles()) {
        const std::string serialized = renderer::serialize_style_profile(profile);
        renderer::StyleProfile parsed;
        std::string error;
        REQUIRE(renderer::parse_style_profile(serialized, parsed, &error));
        CHECK(error.empty());
        CHECK(parsed.name == profile.name);
        CHECK(parsed.shading_model == profile.shading_model);
        CHECK(parsed.tonemap == profile.tonemap);
        CHECK(parsed.material_features == profile.material_features);
        CHECK(parsed.outline_enabled == profile.outline_enabled);
        CHECK(renderer::serialize_style_profile(parsed) == serialized);
        for (usize index = 0; index < profile.toon_ramp.size(); ++index) {
            CHECK_NEAR(parsed.toon_ramp[index], profile.toon_ramp[index], 1.0e-6);
        }
    }
}

TEST_CASE(style_profile_file_round_trip) {
    const std::filesystem::path path =
        test::process_temp_directory("whale_style_profile_round_trip") / "style.whalestyle";
    const renderer::StyleProfile& hybrid = builtin("hybrid");
    std::string error;
    REQUIRE(renderer::save_style_profile(path, hybrid, &error));
    renderer::StyleProfile loaded;
    REQUIRE(renderer::load_style_profile(path, loaded, &error));
    CHECK(renderer::serialize_style_profile(loaded) == renderer::serialize_style_profile(hybrid));
    std::error_code ignored;
    std::filesystem::remove(path, ignored);

    renderer::StyleProfile by_name;
    REQUIRE(renderer::load_style_profile_or_builtin("anime", by_name, &error));
    CHECK(by_name.name == "anime");
}

TEST_CASE(style_profile_version_rejection) {
    renderer::StyleProfile profile;
    std::string error;
    CHECK(!renderer::parse_style_profile("version=3\nname=future\n", profile, &error));
    CHECK(contains(error, "version"));

    error.clear();
    CHECK(!renderer::parse_style_profile("name=missing_version\n", profile, &error));
    CHECK(contains(error, "version"));
}

TEST_CASE(style_profile_range_rejection) {
    renderer::StyleProfile profile;
    std::string error;
    CHECK(!renderer::parse_style_profile("version=1\noutline_width=999\n", profile, &error));
    CHECK(contains(error, "outline_width"));

    error.clear();
    CHECK(!renderer::parse_style_profile("version=1\nshading_model=toon\n", profile, &error));
    CHECK(contains(error, "material_features"));

    error.clear();
    CHECK(!renderer::parse_style_profile("version=1\nbogus_key=1\n", profile, &error));
    CHECK(contains(error, "unknown key"));

    error.clear();
    CHECK(!renderer::parse_style_profile("version=1\nname=a\nname=b\n", profile, &error));
    CHECK(contains(error, "duplicate"));
}

TEST_CASE(style_profile_ramp_monotonicity) {
    renderer::StyleProfile profile;
    std::string error;
    const char* plateau = "version=1\nramp=0.10,0.10,0.30,0.30,0.55,0.80,0.80,1.00\n";
    CHECK(renderer::parse_style_profile(plateau, profile, &error));

    error.clear();
    const char* reversed = "version=1\nramp=0.10,0.40,0.30,0.30,0.55,0.80,0.80,1.00\n";
    CHECK(!renderer::parse_style_profile(reversed, profile, &error));
    CHECK(contains(error, "monotonic"));
}

TEST_CASE(style_profile_anime_vs_realistic_resolve) {
    const renderer::StyleProfile& anime = builtin("anime");
    const renderer::StyleProfile& realistic = builtin("realistic");
    const renderer::StyleProfileUniforms anime_uniforms = renderer::resolve_style_profile(anime);
    const renderer::StyleProfileUniforms realistic_uniforms = renderer::resolve_style_profile(realistic);

    CHECK(anime_uniforms.shading_model == renderer::ShadingModel::Toon);
    CHECK(realistic_uniforms.shading_model == renderer::ShadingModel::Pbr);
    CHECK(anime_uniforms.tonemap != realistic_uniforms.tonemap);
    CHECK(anime_uniforms.outline_enabled);
    CHECK(!realistic_uniforms.outline_enabled);
    CHECK(anime_uniforms.outline_width != realistic_uniforms.outline_width);
    CHECK(anime_uniforms.toon_ramp[2] != realistic_uniforms.toon_ramp[2]);
    CHECK(anime_uniforms.hash != realistic_uniforms.hash);
}

TEST_CASE(style_profile_hybrid_combines_ramp_and_specular) {
    const renderer::StyleProfileUniforms hybrid = renderer::resolve_style_profile(builtin("hybrid"));
    CHECK(hybrid.shading_model == renderer::ShadingModel::Hybrid);
    CHECK(hybrid.material_flags == (static_cast<u32>(renderer::StyleMaterialToon) |
                                    static_cast<u32>(renderer::StyleMaterialPbrSpecular)));
    CHECK((hybrid.material_flags & static_cast<u32>(renderer::StyleMaterialToon)) != 0u);
    CHECK((hybrid.material_flags & static_cast<u32>(renderer::StyleMaterialPbrSpecular)) != 0u);
    CHECK(hybrid.outline_enabled);

    // The profile mask is directly usable as MaterialUniforms::flags.
    CHECK(static_cast<u32>(renderer::StyleMaterialToon) == renderer::MaterialFlagToon);
    CHECK(static_cast<u32>(renderer::StyleMaterialPbrSpecular) == renderer::MaterialFlagToonPbrSpecular);
    CHECK(static_cast<u32>(renderer::StyleMaterialHair) == renderer::MaterialFlagHair);
    CHECK(static_cast<u32>(renderer::StyleMaterialSkin) == renderer::MaterialFlagSkin);
    CHECK(static_cast<u32>(renderer::StyleMaterialEye) == renderer::MaterialFlagEye);
}

TEST_CASE(style_profile_hash_stability) {
    const renderer::StyleProfile& anime = builtin("anime");
    const u32 first = renderer::style_profile_hash(anime);
    CHECK(first == renderer::style_profile_hash(anime));

    renderer::StyleProfile parsed;
    std::string error;
    REQUIRE(renderer::parse_style_profile(renderer::serialize_style_profile(anime), parsed, &error));
    CHECK(renderer::style_profile_hash(parsed) == first);

    CHECK(first != renderer::style_profile_hash(builtin("hybrid")));
    CHECK(renderer::resolve_style_profile(anime).hash == first);
}

TEST_CASE(style_profile_toggle_changes_only_owned_uniforms) {
    renderer::StyleProfile anime = builtin("anime");
    const renderer::StyleProfileUniforms before = renderer::resolve_style_profile(anime);

    anime.outline_enabled = false;
    anime.outline_width = 1.0f;
    anime.outline_depth_threshold = 0.20f;
    anime.outline_normal_threshold = 0.70f;
    const renderer::StyleProfileUniforms after = renderer::resolve_style_profile(anime);

    CHECK(before.outline_enabled);
    CHECK(!after.outline_enabled);
    CHECK(before.outline_width != after.outline_width);
    CHECK(before.outline_depth_threshold != after.outline_depth_threshold);
    CHECK(before.outline_normal_threshold != after.outline_normal_threshold);

    // Everything outside the outline block is untouched.
    CHECK(before.tonemap == after.tonemap);
    CHECK_NEAR(before.exposure, after.exposure, 0.0);
    CHECK_NEAR(before.white_point, after.white_point, 0.0);
    CHECK_NEAR(before.grade_saturation, after.grade_saturation, 0.0);
    CHECK(before.shading_model == after.shading_model);
    CHECK(before.material_flags == after.material_flags);
    CHECK(before.toon_ramp == after.toon_ramp);
    CHECK(before.hash != after.hash);
}

TEST_CASE(style_profile_controller_rejects_invalid) {
    renderer::StyleProfileController controller;
    renderer::StyleProfile invalid = builtin("anime");
    invalid.outline_width = 1000.0f;
    std::string error;
    CHECK(!controller.set(invalid, &error));
    CHECK(!error.empty());
    CHECK(!controller.active());

    CHECK(controller.set_builtin("hybrid", &error));
    CHECK(controller.active());
    CHECK(controller.profile().name == "hybrid");
    CHECK(controller.uniforms().hash == renderer::style_profile_hash(controller.profile()));
}

// ---- Direct name <-> parse round-trips and validate_style_profile ----
// These four enum pairs are the .whalestyle file-format keys. The parsers are
// exact-match only (no trim, no case folding, no aliases) and leave `out`
// untouched on failure; the name functions have distinct out-of-domain
// fallbacks, pinned below.

TEST_CASE(style_profile_shading_model_name_parse_round_trip) {
    const struct {
        renderer::ShadingModel model;
        const char* text;
    } cases[] = {
        {renderer::ShadingModel::Pbr, "pbr"},
        {renderer::ShadingModel::Toon, "toon"},
        {renderer::ShadingModel::Hybrid, "hybrid"},
    };
    for (const auto& entry : cases) {
        CHECK(renderer::shading_model_name(entry.model) == entry.text);
        renderer::ShadingModel parsed = renderer::ShadingModel::Pbr;
        REQUIRE(renderer::parse_shading_model(entry.text, parsed));
        CHECK(parsed == entry.model);
        renderer::ShadingModel round_tripped = renderer::ShadingModel::Pbr;
        REQUIRE(renderer::parse_shading_model(renderer::shading_model_name(entry.model), round_tripped));
        CHECK(round_tripped == entry.model);
    }
    // No aliases, no case folding, no surrounding whitespace.
    for (const char* bad : {"", "PBR", "Pbr", "TOON", "unknown", "pbr ", " pbr", "pb", "physical", "pbr\n"}) {
        renderer::ShadingModel out = renderer::ShadingModel::Hybrid;
        CHECK(!renderer::parse_shading_model(bad, out));
        CHECK(out == renderer::ShadingModel::Hybrid);
    }
    CHECK(renderer::shading_model_name(static_cast<renderer::ShadingModel>(99)) == "unknown");
    renderer::ShadingModel out = renderer::ShadingModel::Pbr;
    CHECK(!renderer::parse_shading_model(renderer::shading_model_name(static_cast<renderer::ShadingModel>(99)), out));
}

TEST_CASE(style_profile_tonemap_key_parse_round_trip) {
    const struct {
        renderer::color::TonemapOperator op;
        const char* text;
    } cases[] = {
        {renderer::color::TonemapOperator::Aces, "aces"},
        {renderer::color::TonemapOperator::Agx, "agx"},
        {renderer::color::TonemapOperator::Neutral, "neutral"},
    };
    for (const auto& entry : cases) {
        CHECK(renderer::style_tonemap_key(entry.op) == entry.text);
        renderer::color::TonemapOperator parsed = renderer::color::TonemapOperator::Aces;
        REQUIRE(renderer::parse_style_tonemap(entry.text, parsed));
        CHECK(parsed == entry.op);
        renderer::color::TonemapOperator round_tripped = renderer::color::TonemapOperator::Aces;
        REQUIRE(renderer::parse_style_tonemap(renderer::style_tonemap_key(entry.op), round_tripped));
        CHECK(round_tripped == entry.op);
    }
    for (const char* bad : {"", "ACES", "Aces", "filmic", "unknown", "aces ", " aces", "ace"}) {
        renderer::color::TonemapOperator out = renderer::color::TonemapOperator::Neutral;
        CHECK(!renderer::parse_style_tonemap(bad, out));
        CHECK(out == renderer::color::TonemapOperator::Neutral);
    }
    // Out-of-domain fallback is "aces" (unlike shading_model_name's "unknown").
    CHECK(renderer::style_tonemap_key(static_cast<renderer::color::TonemapOperator>(99)) == "aces");
}

TEST_CASE(style_profile_hair_mode_name_parse_round_trip) {
    const struct {
        renderer::StyleHairMode mode;
        const char* text;
    } cases[] = {
        {renderer::StyleHairMode::Off, "off"},
        {renderer::StyleHairMode::Strand, "strand"},
        {renderer::StyleHairMode::Card, "card"},
    };
    for (const auto& entry : cases) {
        CHECK(renderer::style_hair_mode_name(entry.mode) == entry.text);
        renderer::StyleHairMode parsed = renderer::StyleHairMode::Strand;
        REQUIRE(renderer::parse_style_hair_mode(entry.text, parsed));
        CHECK(parsed == entry.mode);
        renderer::StyleHairMode round_tripped = renderer::StyleHairMode::Strand;
        REQUIRE(renderer::parse_style_hair_mode(renderer::style_hair_mode_name(entry.mode), round_tripped));
        CHECK(round_tripped == entry.mode);
    }
    for (const char* bad : {"", "OFF", "Off", "cards", "hair", "parallax", "strand ", " strand"}) {
        renderer::StyleHairMode out = renderer::StyleHairMode::Card;
        CHECK(!renderer::parse_style_hair_mode(bad, out));
        CHECK(out == renderer::StyleHairMode::Card);
    }
    CHECK(renderer::style_hair_mode_name(static_cast<renderer::StyleHairMode>(99)) == "off");
}

TEST_CASE(style_profile_eye_mode_name_parse_round_trip) {
    const struct {
        renderer::StyleEyeMode mode;
        const char* text;
    } cases[] = {
        {renderer::StyleEyeMode::Off, "off"},
        // The file key is "parallax", not the enumerator spelling.
        {renderer::StyleEyeMode::ParallaxIris, "parallax"},
    };
    for (const auto& entry : cases) {
        CHECK(renderer::style_eye_mode_name(entry.mode) == entry.text);
        renderer::StyleEyeMode parsed = renderer::StyleEyeMode::ParallaxIris;
        REQUIRE(renderer::parse_style_eye_mode(entry.text, parsed));
        CHECK(parsed == entry.mode);
        renderer::StyleEyeMode round_tripped = renderer::StyleEyeMode::Off;
        REQUIRE(renderer::parse_style_eye_mode(renderer::style_eye_mode_name(entry.mode), round_tripped));
        CHECK(round_tripped == entry.mode);
    }
    for (const char* bad : {"", "OFF", "parallax_iris", "parallaxiris", "iris", "strand", "parallax ", " parallax"}) {
        renderer::StyleEyeMode out = renderer::StyleEyeMode::Off;
        CHECK(!renderer::parse_style_eye_mode(bad, out));
        CHECK(out == renderer::StyleEyeMode::Off);
    }
    CHECK(renderer::style_eye_mode_name(static_cast<renderer::StyleEyeMode>(99)) == "off");
}

TEST_CASE(style_profile_validate_version_and_name) {
    std::string error;
    const renderer::StyleProfile defaults;
    CHECK(renderer::validate_style_profile(defaults, &error));
    CHECK(error.empty());
    CHECK(renderer::validate_style_profile(defaults, nullptr));
    for (const renderer::StyleProfile& profile : renderer::builtin_style_profiles()) {
        CHECK(renderer::validate_style_profile(profile, &error));
    }

    for (const u32 version : {0u, 3u, 100u}) {
        renderer::StyleProfile profile;
        profile.version = version;
        error.clear();
        CHECK(!renderer::validate_style_profile(profile, &error));
        CHECK(contains(error, "version"));
        CHECK(!renderer::validate_style_profile(profile, nullptr));
    }
    for (const u32 version : {renderer::kStyleProfileMinVersion, renderer::kStyleProfileVersion}) {
        renderer::StyleProfile profile;
        profile.version = version;
        CHECK(renderer::validate_style_profile(profile, &error));
    }

    const auto name_rejected = [&error](const std::string& name) {
        renderer::StyleProfile profile;
        profile.name = name;
        error.clear();
        return !renderer::validate_style_profile(profile, &error) && contains(error, "name");
    };
    CHECK(name_rejected(""));
    CHECK(name_rejected(std::string(65, 'a')));
    CHECK(name_rejected("bad name"));
    CHECK(name_rejected("bad/name"));
    CHECK(name_rejected("bad\\name"));
    CHECK(name_rejected("bad:name"));
    CHECK(name_rejected("bad,name"));

    const auto name_accepted = [&error](const std::string& name) {
        renderer::StyleProfile profile;
        profile.name = name;
        return renderer::validate_style_profile(profile, &error);
    };
    CHECK(name_accepted(std::string(64, 'a')));
    CHECK(name_accepted("ok_name-1.2"));
    CHECK(name_accepted("UPPER_ok-9.x"));
}

TEST_CASE(style_profile_validate_scalar_and_vec_ranges) {
    const struct {
        const char* key;
        f32 renderer::StyleProfile::*field;
        f32 low;
        f32 high;
    } cases[] = {
        {"exposure", &renderer::StyleProfile::exposure, 0.01f, 16.0f},
        {"white_point", &renderer::StyleProfile::white_point, 0.01f, 64.0f},
        {"grade_exposure", &renderer::StyleProfile::grade_exposure, 0.01f, 16.0f},
        {"grade_contrast", &renderer::StyleProfile::grade_contrast, 0.0f, 4.0f},
        {"grade_saturation", &renderer::StyleProfile::grade_saturation, 0.0f, 4.0f},
        {"grade_gamma", &renderer::StyleProfile::grade_gamma, 0.1f, 4.0f},
        {"grade_gain", &renderer::StyleProfile::grade_gain, 0.0f, 8.0f},
        {"outline_width", &renderer::StyleProfile::outline_width, 0.0f, 64.0f},
        {"outline_depth_threshold", &renderer::StyleProfile::outline_depth_threshold, 0.0f, 10.0f},
        {"outline_normal_threshold", &renderer::StyleProfile::outline_normal_threshold, 0.0f, 10.0f},
        {"shadow_banding", &renderer::StyleProfile::shadow_banding, 0.0f, 1.0f},
        {"sss_scale", &renderer::StyleProfile::sss_scale, 0.0f, 2.0f},
    };
    std::string error;
    for (const auto& entry : cases) {
        // Bounds are inclusive on both ends.
        renderer::StyleProfile profile;
        profile.*entry.field = entry.low;
        CHECK(renderer::validate_style_profile(profile, &error));
        profile.*entry.field = entry.high;
        CHECK(renderer::validate_style_profile(profile, &error));

        const f32 step = (entry.high - entry.low) * 0.01f + 0.001f;
        profile.*entry.field = entry.low - step;
        error.clear();
        CHECK(!renderer::validate_style_profile(profile, &error));
        CHECK(contains(error, entry.key));
        profile.*entry.field = entry.high + step;
        error.clear();
        CHECK(!renderer::validate_style_profile(profile, &error));
        CHECK(contains(error, entry.key));
    }

    // Non-finite values are outside every range.
    {
        renderer::StyleProfile profile;
        profile.exposure = std::numeric_limits<f32>::quiet_NaN();
        error.clear();
        CHECK(!renderer::validate_style_profile(profile, &error));
        CHECK(contains(error, "exposure"));
        profile.exposure = std::numeric_limits<f32>::infinity();
        CHECK(!renderer::validate_style_profile(profile, &error));
        profile.grade_gamma = std::numeric_limits<f32>::quiet_NaN();
        profile.exposure = 1.0f;
        error.clear();
        CHECK(!renderer::validate_style_profile(profile, &error));
        CHECK(contains(error, "grade_gamma"));
    }

    // Vec3 ranges apply per component.
    {
        renderer::StyleProfile profile;
        profile.grade_tint = {4.0f, 0.0f, 4.0f};
        CHECK(renderer::validate_style_profile(profile, &error));
        profile.grade_tint = {1.0f, -0.1f, 1.0f};
        error.clear();
        CHECK(!renderer::validate_style_profile(profile, &error));
        CHECK(contains(error, "grade_tint"));
        profile.grade_tint = {1.0f, 1.0f, 4.1f};
        CHECK(!renderer::validate_style_profile(profile, &error));
    }
    {
        renderer::StyleProfile profile;
        profile.outline_color = {1.0f, 1.0f, 1.0f};
        CHECK(renderer::validate_style_profile(profile, &error));
        profile.outline_color = {1.1f, 0.0f, 0.0f};
        error.clear();
        CHECK(!renderer::validate_style_profile(profile, &error));
        CHECK(contains(error, "outline_color"));
        profile.outline_color = {0.0f, 0.0f, -0.1f};
        CHECK(!renderer::validate_style_profile(profile, &error));
    }
    {
        renderer::StyleProfile profile;
        profile.shadow_tint = {0.0f, 1.0f, 0.5f};
        CHECK(renderer::validate_style_profile(profile, &error));
        profile.shadow_tint = {0.0f, 1.1f, 0.5f};
        error.clear();
        CHECK(!renderer::validate_style_profile(profile, &error));
        CHECK(contains(error, "shadow_tint"));
    }
}

TEST_CASE(style_profile_validate_enum_and_outline_consistency) {
    std::string error;
    {
        renderer::StyleProfile profile;
        profile.shading_model = static_cast<renderer::ShadingModel>(99);
        error.clear();
        CHECK(!renderer::validate_style_profile(profile, &error));
        CHECK(contains(error, "shading_model"));
    }
    {
        renderer::StyleProfile profile;
        profile.tonemap = static_cast<renderer::color::TonemapOperator>(99);
        error.clear();
        CHECK(!renderer::validate_style_profile(profile, &error));
        CHECK(contains(error, "tonemap"));
    }
    {
        renderer::StyleProfile profile;
        profile.hair_mode = static_cast<renderer::StyleHairMode>(99);
        error.clear();
        CHECK(!renderer::validate_style_profile(profile, &error));
        CHECK(contains(error, "hair_mode"));
    }
    {
        renderer::StyleProfile profile;
        profile.eye_mode = static_cast<renderer::StyleEyeMode>(99);
        error.clear();
        CHECK(!renderer::validate_style_profile(profile, &error));
        CHECK(contains(error, "eye_mode"));
    }
    {
        renderer::StyleProfile profile;
        profile.outline_mode = static_cast<renderer::OutlineMode>(99);
        error.clear();
        CHECK(!renderer::validate_style_profile(profile, &error));
        CHECK(contains(error, "outline_mode"));
    }

    // outline_enabled and outline_mode must agree.
    for (const renderer::OutlineMode mode :
         {renderer::OutlineMode::Depth, renderer::OutlineMode::Stencil, renderer::OutlineMode::Both}) {
        renderer::StyleProfile on;
        on.outline_enabled = true;
        on.outline_mode = mode;
        CHECK(renderer::validate_style_profile(on, &error));

        renderer::StyleProfile off_with_mode;
        off_with_mode.outline_enabled = false;
        off_with_mode.outline_mode = mode;
        error.clear();
        CHECK(!renderer::validate_style_profile(off_with_mode, &error));
        CHECK(contains(error, "outline=off requires outline_mode=off"));
    }
    {
        renderer::StyleProfile profile;
        profile.outline_enabled = true;
        profile.outline_mode = renderer::OutlineMode::Off;
        error.clear();
        CHECK(!renderer::validate_style_profile(profile, &error));
        CHECK(contains(error, "outline=on requires outline_mode"));
    }
}

TEST_CASE(style_profile_validate_ramp) {
    std::string error;
    const auto with_ramp = [&error](const std::array<f32, renderer::kStyleRampStops>& ramp) {
        renderer::StyleProfile profile;
        profile.toon_ramp = ramp;
        error.clear();
        return renderer::validate_style_profile(profile, &error);
    };
    CHECK(with_ramp({0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}));
    CHECK(with_ramp({1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f}));
    // Plateaus are intentional hard bands.
    CHECK(with_ramp({0.1f, 0.1f, 0.3f, 0.3f, 0.55f, 0.8f, 0.8f, 1.0f}));
    // A decrease within the 1e-6 monotonicity epsilon is tolerated.
    CHECK(with_ramp({0.5f, 0.5f, 0.4999995f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f}));

    CHECK(!with_ramp({0.0f, 0.14f, 0.29f, 0.43f, 0.57f, 0.71f, 1.1f, 1.0f}));
    CHECK(contains(error, "ramp[6]"));
    CHECK(!with_ramp({0.0f, 0.14f, -0.01f, 0.43f, 0.57f, 0.71f, 0.86f, 1.0f}));
    CHECK(!with_ramp({0.0f, 0.4f, 0.39f, 0.43f, 0.57f, 0.71f, 0.86f, 1.0f}));
    CHECK(contains(error, "monotonic"));
    CHECK(!with_ramp({0.0f, 0.14f, 0.29f, 0.43f, 0.57f, 0.71f, 0.86f, 0.85f}));
}

TEST_CASE(style_profile_validate_material_feature_contradictions) {
    std::string error;
    const u32 toon = static_cast<u32>(renderer::StyleMaterialToon);
    const u32 specular = static_cast<u32>(renderer::StyleMaterialPbrSpecular);
    const u32 hair = static_cast<u32>(renderer::StyleMaterialHair);
    const u32 skin = static_cast<u32>(renderer::StyleMaterialSkin);
    const u32 eye = static_cast<u32>(renderer::StyleMaterialEye);

    const auto check = [&error](renderer::ShadingModel model, u32 features) {
        renderer::StyleProfile profile;
        profile.shading_model = model;
        profile.material_features = features;
        error.clear();
        return renderer::validate_style_profile(profile, &error);
    };

    // Unknown bits are rejected regardless of shading model.
    CHECK(!check(renderer::ShadingModel::Pbr, 1u << 0));
    CHECK(contains(error, "material_features"));
    CHECK(!check(renderer::ShadingModel::Hybrid, toon | specular | (1u << 9)));
    CHECK(!check(renderer::ShadingModel::Pbr, 1u << 31));

    // Pbr: neither toon bit, but the other feature bits are fine.
    CHECK(check(renderer::ShadingModel::Pbr, 0));
    CHECK(check(renderer::ShadingModel::Pbr, hair | skin | eye));
    CHECK(!check(renderer::ShadingModel::Pbr, toon));
    CHECK(contains(error, "pbr shading_model cannot"));
    CHECK(!check(renderer::ShadingModel::Pbr, specular));
    CHECK(!check(renderer::ShadingModel::Pbr, toon | specular));

    // Toon: exactly the toon bit among the two toon bits.
    CHECK(check(renderer::ShadingModel::Toon, toon));
    CHECK(check(renderer::ShadingModel::Toon, toon | hair | skin | eye));
    CHECK(!check(renderer::ShadingModel::Toon, 0));
    CHECK(contains(error, "toon shading_model requires"));
    CHECK(!check(renderer::ShadingModel::Toon, specular));
    CHECK(!check(renderer::ShadingModel::Toon, toon | specular));
    CHECK(!check(renderer::ShadingModel::Toon, hair));

    // Hybrid: both toon bits.
    CHECK(check(renderer::ShadingModel::Hybrid, toon | specular));
    CHECK(check(renderer::ShadingModel::Hybrid, renderer::kStyleMaterialFeatureAll));
    CHECK(!check(renderer::ShadingModel::Hybrid, toon));
    CHECK(contains(error, "hybrid shading_model requires"));
    CHECK(!check(renderer::ShadingModel::Hybrid, specular));
    CHECK(!check(renderer::ShadingModel::Hybrid, 0));
}
