#include "test_framework.h"
#include "whale/material/MaterialInstance.h"
#include "whale/material/MaterialParameterCollection.h"
#include "whale/material/MaterialPermutation.h"

#include <algorithm>
#include <string>
#include <unordered_map>
#include <vector>

using namespace whale;
using namespace whale::material;

// The shared framework intentionally exposes only CHECK/REQUIRE; negative checks read better here.
#define CHECK_FALSE(expression) CHECK(!(expression))

namespace {

// Smallest graph that satisfies the MaterialInstance/MaterialPermutation header contracts:
// one parameter of each kind the find_* overrides distinguish (two vectors and two textures so
// name lookup has a second entry to miss), plus three static switches declared out of sorted
// order. Declared switch defaults: alpha_switch=false, mid_switch=true, zeta_switch=false.
MaterialGraph make_graph() {
    MaterialGraph graph;

    const NodeId roughness = graph.add_node(NodeKind::ScalarParameter, 1, "RoughnessScale");
    graph.find_node(roughness)->value = Vec4{0.5f, 0.0f, 0.0f, 0.0f};

    const NodeId tint = graph.add_node(NodeKind::VectorParameter, 2, "Tint");
    graph.find_node(tint)->value = Vec4{1.0f, 0.0f, 0.0f, 1.0f};
    graph.find_node(tint)->value_type = ValueType::Vector4;

    const NodeId accent = graph.add_node(NodeKind::VectorParameter, 3, "Accent");
    graph.find_node(accent)->value = Vec4{0.0f, 1.0f, 0.0f, 1.0f};
    graph.find_node(accent)->value_type = ValueType::Vector3;

    graph.add_node(NodeKind::TextureParameter, 4, "BaseColorMap");
    graph.add_node(NodeKind::TextureParameter, 5, "DetailMap");

    const NodeId zeta = graph.add_node(NodeKind::StaticSwitch, 10, "zeta_switch");
    graph.find_node(zeta)->boolean = false;
    const NodeId alpha = graph.add_node(NodeKind::StaticSwitch, 11, "alpha_switch");
    graph.find_node(alpha)->boolean = false;
    const NodeId mid = graph.add_node(NodeKind::StaticSwitch, 12, "mid_switch");
    graph.find_node(mid)->boolean = true;
    return graph;
}

// Oracles are derived from the header contracts, not from implementation constants: bits are
// assigned in sorted-name order (MaterialPermutation.h:14-16,30-31), overrides resolve
// nearest-first and a disabled override keeps its stored value (MaterialInstance.h:104-105),
// names are unique across both collection kinds (MaterialParameterCollection.h:62-63), and the
// manifest generation changes whenever the switch set or an authored default changes
// (MaterialPermutation.h:15-16,46-47). The expected bit table below is computed by sorting the
// declared names here, independently of SwitchManifest.

} // namespace

// find_vector_override/find_texture_override (MaterialInstance.h:132-133) look up this
// instance's own override of the matching kind by exact name: a declared parameter with an
// authored default, an ancestor's override, a parameter of another kind, and an unknown name
// are all "not found" (nullptr), while a set override is returned with its stored value.
TEST_CASE(material_instance_find_override_found_missing_kind_and_own_scope) {
    const MaterialGraph graph = make_graph();
    MaterialDefinition definition("Toon", graph);
    MaterialInstance parent("Parent", definition);
    MaterialInstance child("Child", parent);

    REQUIRE(parent.set_vector("Tint", Vec4{0.11f, 0.22f, 0.33f, 0.44f}));
    REQUIRE(parent.set_texture("BaseColorMap", 7));

    // Nothing set on the child yet: neither the authored defaults nor the parent's overrides
    // count as the child's own override, and unknown/empty names miss.
    CHECK(child.find_vector_override("Tint") == nullptr);
    CHECK(child.find_texture_override("BaseColorMap") == nullptr);
    CHECK(child.find_vector_override("Missing") == nullptr);
    CHECK(child.find_texture_override("Missing") == nullptr);
    CHECK(child.find_vector_override("") == nullptr);
    CHECK(child.find_texture_override("") == nullptr);

    // The parent finds exactly its own entries, with the stored payloads.
    const VectorOverride* parent_vector = parent.find_vector_override("Tint");
    REQUIRE(parent_vector != nullptr);
    CHECK(parent_vector->name == "Tint");
    CHECK(parent_vector->enabled);
    CHECK_NEAR(parent_vector->value.x, 0.11f, 1.0e-6f);
    CHECK_NEAR(parent_vector->value.y, 0.22f, 1.0e-6f);
    CHECK_NEAR(parent_vector->value.z, 0.33f, 1.0e-6f);
    CHECK_NEAR(parent_vector->value.w, 0.44f, 1.0e-6f);
    const TextureOverride* parent_texture = parent.find_texture_override("BaseColorMap");
    REQUIRE(parent_texture != nullptr);
    CHECK(parent_texture->name == "BaseColorMap");
    CHECK(parent_texture->enabled);
    CHECK(parent_texture->texture == 7u);

    // The child now sets its own entries; find returns the child's, not the parent's.
    REQUIRE(child.set_vector("Tint", Vec4{0.55f, 0.66f, 0.77f, 0.88f}));
    REQUIRE(child.set_texture("BaseColorMap", 9));
    const VectorOverride* child_vector = child.find_vector_override("Tint");
    REQUIRE(child_vector != nullptr);
    CHECK_NEAR(child_vector->value.x, 0.55f, 1.0e-6f);
    CHECK_NEAR(child_vector->value.w, 0.88f, 1.0e-6f);
    CHECK(child_vector != parent_vector);
    const TextureOverride* child_texture = child.find_texture_override("BaseColorMap");
    REQUIRE(child_texture != nullptr);
    CHECK(child_texture->texture == 9u);
    CHECK(child_texture != parent_texture);

    // Kind separation: a name declared/set as one kind is invisible to the other finders.
    CHECK(child.find_vector_override("RoughnessScale") == nullptr);
    CHECK(child.find_vector_override("BaseColorMap") == nullptr);
    CHECK(child.find_texture_override("Tint") == nullptr);
    CHECK(child.find_texture_override("RoughnessScale") == nullptr);
    CHECK(child.find_vector_override("DetailMap") == nullptr);
    CHECK(child.find_texture_override("Accent") == nullptr);

    // A second entry of the same kind is found independently of the first.
    REQUIRE(child.set_vector("Accent", Vec4{0.2f, 0.4f, 0.6f, 0.8f}));
    REQUIRE(child.set_texture("DetailMap", 42));
    const VectorOverride* accent = child.find_vector_override("Accent");
    REQUIRE(accent != nullptr);
    CHECK_NEAR(accent->value.z, 0.6f, 1.0e-6f);
    const TextureOverride* detail = child.find_texture_override("DetailMap");
    REQUIRE(detail != nullptr);
    CHECK(detail->texture == 42u);
    // The first entries are undisturbed by the later sets.
    CHECK(child.vector_overrides().size() == 2u);
    CHECK(child.texture_overrides().size() == 2u);
    CHECK_NEAR(child.find_vector_override("Tint")->value.x, 0.55f, 1.0e-6f);
    CHECK(child.find_texture_override("BaseColorMap")->texture == 9u);
}

// Setting the same name twice replaces the single stored override (latest value wins, re-enabled),
// and disabling an override keeps the entry findable with its stored value (the value is simply
// inherited past instead; MaterialInstance.h:105). Mistyped or unknown sets create no entry.
TEST_CASE(material_instance_find_override_upsert_disabled_and_mistyped_sets) {
    const MaterialGraph graph = make_graph();
    MaterialDefinition definition("Toon", graph);
    MaterialInstance instance("Instance", definition);

    REQUIRE(instance.set_vector("Tint", Vec4{1.0f, 2.0f, 3.0f, 4.0f}));
    REQUIRE(instance.set_texture("DetailMap", 5));

    // Duplicate set: still one entry per kind, holding the latest value.
    REQUIRE(instance.set_vector("Tint", Vec4{9.0f, 8.0f, 7.0f, 6.0f}));
    REQUIRE(instance.set_texture("DetailMap", 6));
    CHECK(instance.vector_overrides().size() == 1u);
    CHECK(instance.texture_overrides().size() == 1u);
    const VectorOverride* vector = instance.find_vector_override("Tint");
    REQUIRE(vector != nullptr);
    CHECK_NEAR(vector->value.x, 9.0f, 1.0e-6f);
    CHECK_NEAR(vector->value.y, 8.0f, 1.0e-6f);
    CHECK_NEAR(vector->value.z, 7.0f, 1.0e-6f);
    CHECK_NEAR(vector->value.w, 6.0f, 1.0e-6f);
    CHECK(instance.find_texture_override("DetailMap")->texture == 6u);

    // Disabled overrides remain stored and findable, value intact, enabled flag cleared.
    REQUIRE(instance.set_override_enabled("Tint", false));
    const VectorOverride* disabled_vector = instance.find_vector_override("Tint");
    REQUIRE(disabled_vector != nullptr);
    CHECK_FALSE(disabled_vector->enabled);
    CHECK_NEAR(disabled_vector->value.x, 9.0f, 1.0e-6f);
    REQUIRE(instance.set_override_enabled("DetailMap", false));
    const TextureOverride* disabled_texture = instance.find_texture_override("DetailMap");
    REQUIRE(disabled_texture != nullptr);
    CHECK_FALSE(disabled_texture->enabled);
    CHECK(disabled_texture->texture == 6u);

    // Setting a disabled override again stores the new value and re-enables it.
    REQUIRE(instance.set_vector("Tint", Vec4{0.25f, 0.5f, 0.75f, 1.0f}));
    const VectorOverride* re_enabled = instance.find_vector_override("Tint");
    REQUIRE(re_enabled != nullptr);
    CHECK(re_enabled->enabled);
    CHECK_NEAR(re_enabled->value.y, 0.5f, 1.0e-6f);
    CHECK(instance.vector_overrides().size() == 1u);

    // Rejected sets (unknown name, or a name declared as another kind) leave no entry behind.
    CHECK_FALSE(instance.set_vector("Missing", Vec4{}));
    CHECK_FALSE(instance.set_vector("RoughnessScale", Vec4{}));
    CHECK_FALSE(instance.set_vector("BaseColorMap", Vec4{}));
    CHECK_FALSE(instance.set_texture("Missing", 1));
    CHECK_FALSE(instance.set_texture("Tint", 1));
    CHECK_FALSE(instance.set_texture("RoughnessScale", 1));
    CHECK(instance.find_vector_override("Missing") == nullptr);
    CHECK(instance.find_texture_override("Missing") == nullptr);
    CHECK(instance.vector_overrides().size() == 1u);
    CHECK(instance.texture_overrides().size() == 1u);
}

// SwitchManifest::bit_for (MaterialPermutation.h:38) returns the bit assigned by sorted name
// (MaterialPermutation.h:14-16,30-31): identical redeclarations unify into one entry, and any
// name not in the manifest — unknown, empty, wrong case, or merely a non-switch node — yields
// the -1 sentinel an int return exists to express.
TEST_CASE(material_switch_manifest_bit_for_sorted_table_and_unknown_names) {
    MaterialGraph graph;
    // Declared out of order on purpose; alpha_switch is declared twice with the same default,
    // which the header says unifies into a single manifest entry.
    const NodeId zeta = graph.add_node(NodeKind::StaticSwitch, 1, "zeta_switch");
    graph.find_node(zeta)->boolean = true;
    const NodeId alpha = graph.add_node(NodeKind::StaticSwitch, 2, "alpha_switch");
    graph.find_node(alpha)->boolean = false;
    const NodeId mid = graph.add_node(NodeKind::StaticSwitch, 3, "mid_switch");
    graph.find_node(mid)->boolean = true;
    const NodeId alpha_again = graph.add_node(NodeKind::StaticSwitch, 4, "alpha_switch");
    graph.find_node(alpha_again)->boolean = false;
    // A non-switch node sharing the graph must not enter the manifest.
    graph.add_node(NodeKind::Constant, 5, "decoy_switch");
    graph.add_node(NodeKind::ScalarParameter, 6, "alpha_switch");

    std::vector<MaterialDiagnostic> diagnostics;
    const SwitchManifest manifest = SwitchManifest::from_graph(graph, &diagnostics);
    CHECK(diagnostics.empty());
    REQUIRE(manifest.switches().size() == 3u);
    CHECK_FALSE(manifest.empty());

    // Independent oracle: sort the declared names here and expect rank = bit.
    std::vector<std::string> sorted_names{"alpha_switch", "mid_switch", "zeta_switch"};
    std::sort(sorted_names.begin(), sorted_names.end());
    for (usize index = 0; index < sorted_names.size(); ++index) {
        const std::string& name = sorted_names[index];
        CHECK(manifest.bit_for(name) == static_cast<int>(index));
        const StaticSwitch* entry = manifest.find(name);
        REQUIRE(entry != nullptr);
        CHECK(entry->name == name);
        CHECK(static_cast<int>(entry->bit) == static_cast<int>(index));
    }
    // The same table spelled out, plus the authored defaults travelling with their names.
    CHECK(manifest.bit_for("alpha_switch") == 0);
    CHECK(manifest.bit_for("mid_switch") == 1);
    CHECK(manifest.bit_for("zeta_switch") == 2);
    CHECK_FALSE(manifest.find("alpha_switch")->default_value);
    CHECK(manifest.find("mid_switch")->default_value);
    CHECK(manifest.find("zeta_switch")->default_value);

    // Unknown names: missing, empty, case-mismatched, and names that exist only as other
    // node kinds all report -1 and find nothing.
    CHECK(manifest.bit_for("missing_switch") == -1);
    CHECK(manifest.bit_for("") == -1);
    CHECK(manifest.bit_for("ALPHA_SWITCH") == -1);
    CHECK(manifest.bit_for("decoy_switch") == -1);
    CHECK(manifest.find("missing_switch") == nullptr);
    CHECK(manifest.find("") == nullptr);

    // bit_for positions are the key positions: with alpha absent (default false), mid
    // overridden off its true default, and zeta overridden on, only zeta's bit is set.
    const std::unordered_map<std::string, bool> overrides{{"mid_switch", false}, {"zeta_switch", true}};
    CHECK(manifest.key(overrides) == (1ull << manifest.bit_for("zeta_switch")));
    CHECK(manifest.key(overrides) == 4ull);

    // A default-constructed manifest knows no names at all.
    const SwitchManifest empty_manifest;
    CHECK(empty_manifest.empty());
    CHECK(empty_manifest.bit_for("alpha_switch") == -1);
    CHECK(empty_manifest.find("alpha_switch") == nullptr);
}

// refresh_switch_manifest (MaterialInstance.h:76) rebuilds the definition's cached manifest
// from the graph as it currently stands: graph edits alone leave the stale manifest in place,
// after a refresh the switch set, sorted bits, and authored defaults match the edited graph,
// the generation moves exactly when the set or a default changes (MaterialPermutation.h:15-16),
// and refreshing an unchanged graph is a no-op.
TEST_CASE(material_definition_refresh_switch_manifest_rebuilds_from_current_graph) {
    MaterialGraph graph;
    const NodeId beta = graph.add_node(NodeKind::StaticSwitch, 20, "beta_switch");
    graph.find_node(beta)->boolean = false;
    const NodeId alpha = graph.add_node(NodeKind::StaticSwitch, 21, "alpha_switch");
    graph.find_node(alpha)->boolean = true;

    MaterialDefinition definition("Refreshable", graph);
    const SwitchManifest& initial = definition.switch_manifest();
    REQUIRE(initial.switches().size() == 2u);
    CHECK(definition.switch_manifest().bit_for("alpha_switch") == 0);
    CHECK(definition.switch_manifest().bit_for("beta_switch") == 1);
    const u32 initial_generation = definition.switch_manifest().generation();

    // Edit the definition's own graph three ways (through its mutable accessor, which is
    // what refresh reads): add a switch that sorts first, flip beta's authored default,
    // and remove alpha entirely.
    definition.graph().add_node(NodeKind::StaticSwitch, 23, "aardvark_switch");
    definition.graph().find_node(23)->boolean = true;
    definition.graph().find_node(20)->boolean = true;
    REQUIRE(definition.graph().remove_node(21));

    // Before refresh the cached manifest is untouched by the edits.
    CHECK(definition.switch_manifest().switches().size() == 2u);
    CHECK(definition.switch_manifest().bit_for("alpha_switch") == 0);
    CHECK(definition.switch_manifest().bit_for("beta_switch") == 1);
    CHECK(definition.switch_manifest().bit_for("aardvark_switch") == -1);
    CHECK(definition.switch_manifest().generation() == initial_generation);

    definition.refresh_switch_manifest();

    // After refresh: aardvark_switch (bit 0, default true) and beta_switch (bit 1, default
    // now true); alpha_switch is gone and the generation has moved.
    const SwitchManifest& refreshed = definition.switch_manifest();
    REQUIRE(refreshed.switches().size() == 2u);
    CHECK(refreshed.switches()[0].name == "aardvark_switch");
    CHECK(refreshed.switches()[1].name == "beta_switch");
    CHECK(refreshed.bit_for("aardvark_switch") == 0);
    CHECK(refreshed.bit_for("beta_switch") == 1);
    CHECK(refreshed.bit_for("alpha_switch") == -1);
    CHECK(refreshed.find("alpha_switch") == nullptr);
    CHECK(refreshed.find("aardvark_switch")->default_value);
    CHECK(refreshed.find("beta_switch")->default_value);
    CHECK(refreshed.generation() != initial_generation);
    const u32 refreshed_generation = refreshed.generation();

    // Refreshing with no further graph change reproduces the identical manifest.
    definition.refresh_switch_manifest();
    const SwitchManifest& again = definition.switch_manifest();
    REQUIRE(again.switches().size() == 2u);
    CHECK(again.switches()[0].name == "aardvark_switch");
    CHECK(again.switches()[0].bit == 0u);
    CHECK(again.switches()[1].name == "beta_switch");
    CHECK(again.switches()[1].bit == 1u);
    CHECK(again.generation() == refreshed_generation);

    // Changing only an authored default keeps names and bits but moves the generation.
    definition.graph().find_node(23)->boolean = false;
    definition.refresh_switch_manifest();
    CHECK(definition.switch_manifest().bit_for("aardvark_switch") == 0);
    CHECK_FALSE(definition.switch_manifest().find("aardvark_switch")->default_value);
    CHECK(definition.switch_manifest().generation() != refreshed_generation);

    // Removing every switch node and refreshing empties the manifest.
    REQUIRE(definition.graph().remove_node(20));
    REQUIRE(definition.graph().remove_node(23));
    definition.refresh_switch_manifest();
    CHECK(definition.switch_manifest().empty());
    CHECK(definition.switch_manifest().switches().empty());
    CHECK(definition.switch_manifest().bit_for("beta_switch") == -1);
    CHECK(definition.switch_manifest().bit_for("aardvark_switch") == -1);
}

// gather_static_switch_overrides (MaterialInstance.h:146) accumulates the override chain into
// the caller's map ancestor-first, so the nearest instance wins each name (the walk order of
// MaterialInstance.h:105 applied across the chain), overrides from unrelated branches never
// leak in, authored defaults are not materialised, and unrelated pre-existing map entries are
// left alone.
TEST_CASE(material_instance_gather_static_switch_overrides_merges_chain_nearest_first) {
    const MaterialGraph graph = make_graph();
    MaterialDefinition definition("Toon", graph);
    MaterialInstance root("Root", definition);
    MaterialInstance parent("Parent", root);
    MaterialInstance child("Child", parent);
    MaterialInstance sibling("Sibling", parent);

    // An instance chain with no overrides gathers an empty map: declared switches with
    // authored defaults (alpha/mid/zeta in this graph) do not appear.
    MaterialInstance untouched("Untouched", definition);
    std::unordered_map<std::string, bool> empty_values;
    untouched.gather_static_switch_overrides(empty_values);
    CHECK(empty_values.empty());

    REQUIRE(root.set_static_switch("zeta_switch", false));
    REQUIRE(parent.set_static_switch("alpha_switch", false));
    REQUIRE(parent.set_static_switch("mid_switch", true));
    REQUIRE(child.set_static_switch("mid_switch", false));
    REQUIRE(child.set_static_switch("zeta_switch", true));
    REQUIRE(sibling.set_static_switch("alpha_switch", true));
    REQUIRE(sibling.set_static_switch("zeta_switch", false));

    // Root (depth 1): only its own override.
    std::unordered_map<std::string, bool> root_values;
    root.gather_static_switch_overrides(root_values);
    REQUIRE(root_values.size() == 1u);
    CHECK(root_values.at("zeta_switch") == false);
    CHECK(root_values.find("alpha_switch") == root_values.end());
    CHECK(root_values.find("mid_switch") == root_values.end());

    // Parent inherits root's zeta and adds its own alpha/mid.
    std::unordered_map<std::string, bool> parent_values;
    parent.gather_static_switch_overrides(parent_values);
    REQUIRE(parent_values.size() == 3u);
    CHECK(parent_values.at("alpha_switch") == false);
    CHECK(parent_values.at("mid_switch") == true);
    CHECK(parent_values.at("zeta_switch") == false);

    // Child: nearest wins — its mid=false beats parent's true, its zeta=true beats root's
    // false; alpha comes from the parent. The sibling's overrides (alpha=true, zeta=false)
    // must not leak into the child's chain.
    std::unordered_map<std::string, bool> child_values;
    child.gather_static_switch_overrides(child_values);
    REQUIRE(child_values.size() == 3u);
    CHECK(child_values.at("alpha_switch") == false);
    CHECK(child_values.at("mid_switch") == false);
    CHECK(child_values.at("zeta_switch") == true);

    // Sibling sees its own alpha/zeta over the shared parent chain, and the parent's mid.
    std::unordered_map<std::string, bool> sibling_values;
    sibling.gather_static_switch_overrides(sibling_values);
    REQUIRE(sibling_values.size() == 3u);
    CHECK(sibling_values.at("alpha_switch") == true);
    CHECK(sibling_values.at("mid_switch") == true);
    CHECK(sibling_values.at("zeta_switch") == false);

    // Gathering into a pre-populated map merges: unrelated keys survive, keys the chain
    // overrides are replaced, and keys it does not override keep their preset value.
    std::unordered_map<std::string, bool> merged{{"unrelated_switch", true}, {"mid_switch", true}};
    root.gather_static_switch_overrides(merged);
    CHECK(merged.size() == 3u);
    CHECK(merged.at("unrelated_switch") == true);
    CHECK(merged.at("zeta_switch") == false);
    CHECK(merged.at("mid_switch") == true);
    child.gather_static_switch_overrides(merged);
    CHECK(merged.size() == 4u);
    CHECK(merged.at("unrelated_switch") == true);
    CHECK(merged.at("alpha_switch") == false);
    CHECK(merged.at("mid_switch") == false);
    CHECK(merged.at("zeta_switch") == true);
}

// ParameterCollection::remove_vector (MaterialParameterCollection.h:67) erases exactly the
// named vector: other vectors keep their relative order (indices shift only past the gap),
// scalars are untouched (names are unique across kinds, MaterialParameterCollection.h:62-63),
// a successful removal is a layout-changing edit that bumps version and layout generation
// (MaterialParameterCollection.h:14-15), and removing an absent, scalar, or empty name is a
// no-op that changes nothing.
TEST_CASE(material_parameter_collection_remove_vector_erases_only_named_vector) {
    ParameterCollection collection("Weather", 7);
    REQUIRE(collection.add_scalar("Wetness", 0.25f));
    REQUIRE(collection.add_scalar("SnowCoverage", 0.5f));
    REQUIRE(collection.add_vector("SeasonTint", Vec4{0.1f, 0.2f, 0.3f, 1.0f}));
    REQUIRE(collection.add_vector("StormTint", Vec4{0.4f, 0.5f, 0.6f, 0.9f}));
    REQUIRE(collection.add_vector("HeatTint", Vec4{0.7f, 0.8f, 0.9f, 0.75f}));
    REQUIRE(collection.vectors().size() == 3u);
    CHECK(collection.vector_index("SeasonTint") == 0);
    CHECK(collection.vector_index("StormTint") == 1);
    CHECK(collection.vector_index("HeatTint") == 2);

    const u32 version_before = collection.version();
    const u32 layout_before = collection.layout_generation();
    const u64 hash_before = collection.content_hash();

    // Remove the middle vector.
    CHECK(collection.remove_vector("StormTint"));
    REQUIRE(collection.vectors().size() == 2u);
    CHECK(collection.vectors()[0].name == "SeasonTint");
    CHECK(collection.vectors()[1].name == "HeatTint");
    CHECK(collection.find_vector("StormTint") == nullptr);
    CHECK(collection.vector_index("StormTint") == -1);
    CHECK(collection.vector_index("SeasonTint") == 0);
    CHECK(collection.vector_index("HeatTint") == 1);
    // Survivors keep their stored values verbatim.
    CHECK_NEAR(collection.find_vector("SeasonTint")->value.z, 0.3f, 1.0e-6f);
    CHECK_NEAR(collection.find_vector("HeatTint")->value.x, 0.7f, 1.0e-6f);
    CHECK_NEAR(collection.find_vector("HeatTint")->value.w, 0.75f, 1.0e-6f);
    // Scalars are untouched by a vector removal.
    REQUIRE(collection.scalars().size() == 2u);
    CHECK(collection.scalar_index("Wetness") == 0);
    CHECK(collection.scalar_index("SnowCoverage") == 1);
    CHECK_NEAR(collection.find_scalar("Wetness")->value.x, 0.25f, 1.0e-6f);
    // The removal counts as an edit: version and layout generation each advance by one and
    // the content hash moves.
    CHECK(collection.version() == version_before + 1u);
    CHECK(collection.layout_generation() == layout_before + 1u);
    CHECK(collection.content_hash() != hash_before);

    // No-op removals: already removed, a scalar's name, unknown, and empty. Nothing changes —
    // not the vectors, not the scalars, not the version/layout/hash.
    const u32 version_after = collection.version();
    const u32 layout_after = collection.layout_generation();
    const u64 hash_after = collection.content_hash();
    CHECK_FALSE(collection.remove_vector("StormTint"));
    CHECK_FALSE(collection.remove_vector("Wetness"));
    CHECK_FALSE(collection.remove_vector("Missing"));
    CHECK_FALSE(collection.remove_vector(""));
    CHECK(collection.vectors().size() == 2u);
    CHECK(collection.scalars().size() == 2u);
    CHECK(collection.find_scalar("Wetness") != nullptr);
    CHECK(collection.find_vector("SeasonTint") != nullptr);
    CHECK(collection.version() == version_after);
    CHECK(collection.layout_generation() == layout_after);
    CHECK(collection.content_hash() == hash_after);

    // Removing the first, then the only remaining, vector works the same way.
    CHECK(collection.remove_vector("SeasonTint"));
    REQUIRE(collection.vectors().size() == 1u);
    CHECK(collection.vectors()[0].name == "HeatTint");
    CHECK(collection.vector_index("HeatTint") == 0);
    CHECK(collection.remove_vector("HeatTint"));
    CHECK(collection.vectors().empty());
    CHECK(collection.layout().vector_count == 0u);
    CHECK(collection.scalars().size() == 2u);

    // The freed name may be declared again, and is a vector name again (a scalar of the same
    // name is then a cross-kind duplicate).
    REQUIRE(collection.add_vector("HeatTint", Vec4{1.0f, 1.0f, 1.0f, 1.0f}));
    CHECK(collection.vector_index("HeatTint") == 0);
    CHECK_FALSE(collection.add_scalar("HeatTint", 0.0f));
}
