#include "whale/renderer/QualityPreset.h"
#include "test_framework.h"

#include <array>
#include <string>
#include <string_view>
#include <utility>

using namespace whale;
using namespace whale::renderer;

namespace {

[[nodiscard]] QualityResolved resolve_ok(std::string_view name, const QualityOverrides& overrides = {}) {
    QualityResolved out;
    std::string error;
    CHECK(resolve_quality_preset(name, overrides, out, &error));
    CHECK(error.empty());
    return out;
}

} // namespace

TEST_CASE(quality_preset_builtins_are_monotonic) {
    const std::array<std::string_view, 4> names{"low", "medium", "high", "ultra"};
    const std::array<QualityLevel, 4> levels{QualityLevel::Low, QualityLevel::Medium, QualityLevel::High,
                                             QualityLevel::Ultra};
    const auto presets = builtin_quality_presets();
    REQUIRE(presets.size() == names.size());

    for (usize index = 0; index < presets.size(); ++index) {
        CHECK(presets[index].name == names[index]);
        CHECK(presets[index].level == levels[index]);
        CHECK(presets[index].shadows);
    }

    for (usize index = 1; index < presets.size(); ++index) {
        const QualityPreset& previous = presets[index - 1];
        const QualityPreset& current = presets[index];
        CHECK(quality_cost_score(current) > quality_cost_score(previous));
        CHECK(current.shadow_cascades >= previous.shadow_cascades);
        CHECK(current.shadow_resolution >= previous.shadow_resolution);
        CHECK(current.taa || current.rivet);
        CHECK(static_cast<u32>(current.rivet) >= static_cast<u32>(previous.rivet));
        CHECK(current.glint_rays >= previous.glint_rays);
        CHECK(current.glint_probe_budget >= previous.glint_probe_budget);
        CHECK(current.umbra_pages >= previous.umbra_pages);
        CHECK(current.ember_light_budget >= previous.ember_light_budget);
        CHECK(current.strata_error_px <= previous.strata_error_px);
        CHECK(current.render_scale >= previous.render_scale);
    }

    CHECK(quality_cost_score(presets[0]) < quality_cost_score(presets[1]));
    CHECK(quality_cost_score(presets[1]) < quality_cost_score(presets[2]));
    CHECK(quality_cost_score(presets[2]) < quality_cost_score(presets[3]));
}

TEST_CASE(quality_preset_unknown_name_is_rejected) {
    QualityResolved out;
    std::string error;
    CHECK(!resolve_quality_preset("cinematic", {}, out, &error));
    CHECK(error.find("unknown preset") != std::string::npos);
    CHECK(find_builtin_quality_preset("cinematic") == nullptr);
    CHECK(find_builtin_quality_preset("") == nullptr);
}

TEST_CASE(quality_preset_explicit_override_wins) {
    QualityOverrides overrides;
    overrides.shadow_resolution = 1024u;
    overrides.taa = true;
    const QualityResolved resolved = resolve_ok("high", overrides);

    CHECK(resolved.preset.shadow_resolution == 1024u);
    CHECK(resolved.preset.taa);
    // Everything else is still inherited from high.
    CHECK(resolved.preset.shadow_cascades == 4u);
    CHECK(resolved.preset.glint);
    CHECK(resolved.preset.umbra);
    CHECK(resolved.preset.shadow_resolution != find_builtin_quality_preset("high")->shadow_resolution);
    CHECK(resolved.hash != resolve_ok("high").hash);
}

TEST_CASE(quality_preset_hash_is_stable) {
    const QualityResolved first = resolve_ok("ultra");
    const QualityResolved second = resolve_ok("ultra");
    CHECK(first.hash == second.hash);
    CHECK(first.hash == quality_preset_hash(first.preset));
    CHECK(first.hash != resolve_ok("high").hash);
    CHECK(first.hash != resolve_ok("low").hash);

    QualityOverrides overrides;
    overrides.render_scale = 0.5f;
    const QualityResolved changed = resolve_ok("ultra", overrides);
    CHECK(changed.hash != first.hash);
    CHECK(changed.preset.render_scale == 0.5f);
}

TEST_CASE(quality_preset_custom_copies_base_and_applies_overrides) {
    QualityOverrides overrides;
    overrides.base = QualityLevel::High;
    const QualityResolved inherited = resolve_ok("custom", overrides);

    CHECK(inherited.preset.name == "custom");
    CHECK(inherited.preset.level == QualityLevel::Custom);
    CHECK(inherited.preset.shadow_cascades == 4u);
    CHECK(inherited.preset.shadow_resolution == 2048u);
    CHECK(inherited.preset.glint);
    CHECK(inherited.preset.umbra);
    CHECK(inherited.preset.ember_light_budget == 32u);
    CHECK(inherited.preset.rivet);
    CHECK(inherited.preset.deferred);

    overrides.shadow_resolution = 1024u;
    overrides.taa = false;
    overrides.ember = true;
    const QualityResolved changed = resolve_ok("custom", overrides);
    CHECK(changed.preset.shadow_resolution == 1024u);
    CHECK(!changed.preset.taa);
    CHECK(changed.preset.ember);
    CHECK(changed.preset.shadow_cascades == 4u);
    CHECK(changed.preset.glint);
    CHECK(changed.hash != inherited.hash);

    // Custom without a base inherits Medium.
    const QualityResolved default_base = resolve_ok("custom");
    CHECK(default_base.preset.shadow_cascades == 2u);
    CHECK(default_base.preset.shadow_resolution == 1024u);
    CHECK(default_base.preset.bloom);
    CHECK(!default_base.preset.glint);
}

TEST_CASE(quality_preset_every_knob_resolves_to_a_legal_value) {
    for (const QualityPreset& builtin : builtin_quality_presets()) {
        std::string error;
        REQUIRE(validate_quality_preset(builtin, &error));
        CHECK(error.empty());

        CHECK(builtin.version == kQualityPresetVersion);
        CHECK(builtin.name.size() >= 1 && builtin.name.size() <= 64);
        CHECK(builtin.shadow_cascades >= 1 && builtin.shadow_cascades <= 4);
        CHECK(builtin.shadow_resolution >= 256 && builtin.shadow_resolution <= 4096);
        CHECK(builtin.rivet_scale >= 1.0f && builtin.rivet_scale <= 4.0f);
        CHECK(builtin.glint_rays >= 8 && builtin.glint_rays <= 256);
        CHECK(builtin.glint_probe_budget >= 1 && builtin.glint_probe_budget <= 65536);
        CHECK(builtin.strata_error_px >= 0.01f && builtin.strata_error_px <= 64.0f);
        CHECK(builtin.umbra_pages >= 64 && builtin.umbra_pages <= 4096);
        CHECK(builtin.ember_light_budget <= 1024);
        CHECK(builtin.render_scale >= 0.25f && builtin.render_scale <= 1.0f);

        const QualityResolved resolved = resolve_ok(builtin.name);
        CHECK(resolved.preset.name == builtin.name);
        CHECK(resolved.hash == quality_preset_hash(builtin));
    }
}

TEST_CASE(quality_preset_validation_rejects_illegal_ranges) {
    QualityPreset preset = *find_builtin_quality_preset("medium");
    std::string error;

    preset.shadow_resolution = 0;
    CHECK(!validate_quality_preset(preset, &error));
    CHECK(error.find("shadow_resolution") != std::string::npos);

    preset = *find_builtin_quality_preset("medium");
    preset.shadow_cascades = 9;
    CHECK(!validate_quality_preset(preset, &error));
    CHECK(error.find("shadow_cascades") != std::string::npos);

    preset = *find_builtin_quality_preset("medium");
    preset.rivet_scale = 0.5f;
    CHECK(!validate_quality_preset(preset, &error));
    CHECK(error.find("rivet_scale") != std::string::npos);

    preset = *find_builtin_quality_preset("medium");
    preset.render_scale = 2.0f;
    CHECK(!validate_quality_preset(preset, &error));
    CHECK(error.find("render_scale") != std::string::npos);

    preset = *find_builtin_quality_preset("medium");
    preset.name = "bad name";
    CHECK(!validate_quality_preset(preset, &error));
    CHECK(error.find("name") != std::string::npos);

    preset = *find_builtin_quality_preset("medium");
    preset.version = 2;
    CHECK(!validate_quality_preset(preset, &error));
    CHECK(error.find("version") != std::string::npos);
}

// Hand-listed from the QualityLevel enumerators (QualityPreset.h:22-28) and the
// author-facing ids documented there ("low/medium/high/ultra", Custom is "custom").
TEST_CASE(quality_level_name_parse_round_trip_full_domain) {
    const std::array<std::pair<QualityLevel, std::string_view>, 5> table{{
        {QualityLevel::Low, "low"},
        {QualityLevel::Medium, "medium"},
        {QualityLevel::High, "high"},
        {QualityLevel::Ultra, "ultra"},
        {QualityLevel::Custom, "custom"},
    }};

    for (const auto& [level, text] : table) {
        CHECK(quality_level_name(level) == text);

        // Start from a different level so a parse that forgot to write `out` fails.
        QualityLevel parsed = level == QualityLevel::Low ? QualityLevel::Ultra : QualityLevel::Low;
        REQUIRE(parse_quality_level(text, parsed));
        CHECK(parsed == level);

        // The name of a parsed level parses back to the same level.
        QualityLevel round_tripped = QualityLevel::Custom;
        REQUIRE(parse_quality_level(quality_level_name(level), round_tripped));
        CHECK(round_tripped == level);
    }

    // Distinct levels have distinct names, and every name is accepted exactly once.
    for (const auto& [level, text] : table) {
        for (const auto& [other_level, other_text] : table) {
            if (level != other_level) {
                CHECK(text != other_text);
            }
        }
    }
}

TEST_CASE(quality_level_parse_rejects_and_preserves_out) {
    // Wrong case, surrounding padding, truncations, extensions, numerics and
    // look-alikes are all rejected; parse is exact-match only.
    const std::array<std::string_view, 18> rejected{
        "",        "LOW",      "Low",    "ULTRA",    "Custom",  "CUSTOM", " low",  "low ",
        "lows",    "low-med",  "med",    "medium1",  "hig",     "ultr",   "customm", "custo",
        "0",       "4",
    };
    for (const std::string_view text : rejected) {
        QualityLevel out = QualityLevel::High; // sentinel
        CHECK(!parse_quality_level(text, out));
        CHECK(out == QualityLevel::High);
    }

    // An embedded NUL is content, not a terminator: "low\0" is not "low".
    {
        QualityLevel out = QualityLevel::Low;
        CHECK(!parse_quality_level(std::string_view("low\0", 4), out));
        CHECK(out == QualityLevel::Low);
    }

    // Out-of-domain enumerators fall back to the "custom" name (QualityPreset.cpp
    // quality_level_name default arm), which then parses to Custom.
    for (const u32 raw : {5u, 6u, 999u}) {
        const QualityLevel bogus = static_cast<QualityLevel>(raw);
        CHECK(quality_level_name(bogus) == "custom");
        QualityLevel parsed = QualityLevel::Low;
        REQUIRE(parse_quality_level(quality_level_name(bogus), parsed));
        CHECK(parsed == QualityLevel::Custom);
    }
}

TEST_CASE(quality_preset_base_by_level_and_fallbacks) {
    const auto same_fields = [](const QualityPreset& a, const QualityPreset& b) {
        return a.version == b.version && a.name == b.name && a.level == b.level &&
               a.shadows == b.shadows && a.shadow_cascades == b.shadow_cascades &&
               a.shadow_resolution == b.shadow_resolution && a.taa == b.taa &&
               a.rivet == b.rivet && a.rivet_scale == b.rivet_scale && a.glint == b.glint &&
               a.glint_rays == b.glint_rays && a.glint_probe_budget == b.glint_probe_budget &&
               a.strata == b.strata && a.strata_error_px == b.strata_error_px &&
               a.umbra == b.umbra && a.umbra_pages == b.umbra_pages && a.ember == b.ember &&
               a.ember_light_budget == b.ember_light_budget && a.bloom == b.bloom &&
               a.ssao == b.ssao && a.ssr == b.ssr && a.volumetric_fog == b.volumetric_fog &&
               a.deferred == b.deferred && a.render_scale == b.render_scale;
    };

    // Hand-pinned distinguishing knobs per built-in level (transcribed from the
    // preset definitions, independent of the lookup path under test).
    struct Expected {
        QualityLevel level;
        std::string_view name;
        u32 shadow_cascades;
        u32 shadow_resolution;
        f32 rivet_scale;
        u32 glint_rays;
        u32 glint_probe_budget;
        f32 strata_error_px;
        u32 umbra_pages;
        u32 ember_light_budget;
        bool bloom;
        bool ssao;
        bool deferred;
    };
    const std::array<Expected, 4> expected{{
        {QualityLevel::Low, "low", 1, 512, 2.0f, 8, 32, 8.0f, 128, 0, false, false, false},
        {QualityLevel::Medium, "medium", 2, 1024, 1.5f, 16, 64, 4.0f, 256, 16, true, false, false},
        {QualityLevel::High, "high", 4, 2048, 1.25f, 32, 128, 2.0f, 512, 32, true, true, true},
        {QualityLevel::Ultra, "ultra", 4, 4096, 1.0f, 32, 128, 1.0f, 1024, 64, true, true, true},
    }};

    for (const Expected& row : expected) {
        const QualityPreset base = quality_preset_base(row.level);
        CHECK(base.level == row.level);
        CHECK(base.name == row.name);
        CHECK(base.shadow_cascades == row.shadow_cascades);
        CHECK(base.shadow_resolution == row.shadow_resolution);
        CHECK(base.rivet_scale == row.rivet_scale);
        CHECK(base.glint_rays == row.glint_rays);
        CHECK(base.glint_probe_budget == row.glint_probe_budget);
        CHECK(base.strata_error_px == row.strata_error_px);
        CHECK(base.umbra_pages == row.umbra_pages);
        CHECK(base.ember_light_budget == row.ember_light_budget);
        CHECK(base.bloom == row.bloom);
        CHECK(base.ssao == row.ssao);
        CHECK(base.deferred == row.deferred);
        // And it is a verbatim copy of the registered built-in for that level.
        const QualityPreset* builtin = find_builtin_quality_preset(row.name);
        REQUIRE(builtin != nullptr);
        CHECK(same_fields(base, *builtin));
    }

    // Custom has no built-in row: quality_preset_base(Custom) is the Medium copy,
    // still named/levelled "medium" (callers rename it; resolve does, base does not).
    const QualityPreset custom_base = quality_preset_base(QualityLevel::Custom);
    CHECK(custom_base.name == "medium");
    CHECK(custom_base.level == QualityLevel::Medium);
    CHECK(same_fields(custom_base, quality_preset_base(QualityLevel::Medium)));

    // Out-of-domain levels fall back to the Medium copy as well.
    for (const u32 raw : {5u, 6u, 999u}) {
        const QualityPreset fallback = quality_preset_base(static_cast<QualityLevel>(raw));
        CHECK(fallback.name == "medium");
        CHECK(fallback.level == QualityLevel::Medium);
        CHECK(same_fields(fallback, custom_base));
    }

    // The result is a copy: mutating it must not disturb the built-in table.
    QualityPreset mutated = quality_preset_base(QualityLevel::High);
    mutated.shadow_resolution = 999u;
    mutated.name = "mutated";
    const QualityPreset* high = find_builtin_quality_preset("high");
    REQUIRE(high != nullptr);
    CHECK(high->shadow_resolution == 2048u);
    CHECK(high->name == "high");
    CHECK(quality_preset_base(QualityLevel::High).shadow_resolution == 2048u);
}
