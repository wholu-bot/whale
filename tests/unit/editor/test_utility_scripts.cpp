#include "whale/editor/EntityFolders.h"
#include "whale/editor/EntityTags.h"
#include "whale/editor/Selection.h"
#include "whale/editor/UndoStack.h"
#include "whale/editor/UtilityScripts.h"
#include "whale/scene/Components.h"
#include "whale/scene/Registry.h"
#include "whale/scene/Scene.h"
#include "test_framework.h"

#include <string>

using namespace whale;
using namespace whale::editor;

TEST_CASE(utility_scripts_register_and_run) {
    Scene scene;
    Selection selection;
    UndoStack undo;
    UtilityScriptContext context{scene, selection, undo, [](std::string_view) {}};

    UtilityScriptRegistry registry;
    CHECK(!registry.register_script("", "no name", [](UtilityScriptContext&) { return std::string{}; }));
    CHECK(!registry.register_script("x", "no fn", {}));

    CHECK(registry.register_script(
        "select-roots", "Select every root entity",
        [](UtilityScriptContext& script) {
            script.selection.clear();
            usize count = 0;
            for (Entity entity : script.scene.registry().entities()) {
                if (script.scene.hierarchy().parent(entity) == kInvalidEntity) {
                    script.selection.add(entity);
                    ++count;
                }
            }
            return "Selected " + std::to_string(count) + " roots";
        }));
    CHECK(!registry.register_script("select-roots", "duplicate",
                                    [](UtilityScriptContext&) { return std::string{}; }));
    CHECK(registry.size() == 1);
    CHECK(registry.has("select-roots"));
    CHECK(registry.description_of("select-roots") == "Select every root entity");

    const Entity root = scene.create_with_transform();
    const Entity child = scene.create_with_transform();
    REQUIRE(scene.set_parent(child, root));

    std::string result;
    REQUIRE(registry.run("select-roots", context, &result));
    CHECK(result == "Selected 1 roots");
    CHECK(selection.size() == 1);
    CHECK(selection.active() == root);

    CHECK(!registry.run("missing", context, &result));
    CHECK(result == "Selected 1 roots"); // untouched on miss
}

TEST_CASE(utility_scripts_select_by_tag_presence) {
    Scene scene;
    Selection selection;
    UndoStack undo;
    EntityTags tags;
    const Entity tagged = scene.create_with_transform();
    const Entity plain_a = scene.create_with_transform();
    const Entity plain_b = scene.create_with_transform();
    REQUIRE(tags.add_tag(tagged, "hero"));

    UtilityScriptRegistry registry;
    register_tag_selection_scripts(registry);
    CHECK(registry.has("select-tagged"));
    CHECK(registry.has("select-untagged"));

    UtilityScriptContext context{scene, selection, undo, [](std::string_view) {}, &tags};
    std::string result;
    REQUIRE(registry.run("select-tagged", context, &result));
    CHECK(result == "Selected 1 tagged entities");
    CHECK(selection.size() == 1);
    CHECK(selection.active() == tagged);

    REQUIRE(registry.run("select-untagged", context, &result));
    CHECK(result == "Selected 2 untagged entities");
    CHECK(selection.size() == 2);
    CHECK(selection.contains(plain_a));
    CHECK(selection.contains(plain_b));

    UtilityScriptContext hero_context{scene, selection, undo, [](std::string_view) {}, &tags,
                                      nullptr, "hero"};
    REQUIRE(registry.run("select-by-tag", hero_context, &result));
    CHECK(result == "Selected 1 entities tagged 'hero'");
    CHECK(selection.size() == 1);
    CHECK(selection.active() == tagged);

    // Missing argument: reported, selection untouched.
    REQUIRE(registry.run("select-by-tag", context, &result));
    CHECK(result == "select-by-tag needs a tag argument");
    CHECK(selection.size() == 1);

    REQUIRE(registry.run("list-tags", context, &result));
    CHECK(result == "tags: hero=1");

    REQUIRE(registry.run("clear-tags", context, &result));
    CHECK(result == "Cleared tags from 1 entities");
    CHECK(tags.all_tags().empty());

    // add-tag/remove-tag operate on the current selection (the tagged
    // entity left selected by the runs above).
    UtilityScriptContext hero_argument{scene, selection, undo, [](std::string_view) {}, &tags,
                                       nullptr, "hero"};
    REQUIRE(registry.run("add-tag", hero_argument, &result));
    CHECK(result == "Tagged 1 entities with 'hero'");
    CHECK(tags.has_tag(tagged, "hero"));
    REQUIRE(registry.run("remove-tag", hero_argument, &result));
    CHECK(result == "Removed tag 'hero' from 1 entities");
    CHECK(tags.all_tags().empty());
    REQUIRE(registry.run("add-tag", context, &result));
    CHECK(result == "add-tag needs a tag argument");

    // Without a bound tag store the scripts report that instead of crashing.
    UtilityScriptContext unbound{scene, selection, undo, [](std::string_view) {}};
    REQUIRE(registry.run("select-tagged", unbound, &result));
    CHECK(result == "no tag store bound to this script context");
}

TEST_CASE(utility_scripts_select_by_folder_presence) {
    Scene scene;
    Selection selection;
    UndoStack undo;
    EntityFolders folders;
    const Entity folded = scene.create_with_transform();
    const Entity plain_a = scene.create_with_transform();
    const Entity plain_b = scene.create_with_transform();
    folders.set_folder(folded, "Characters");

    UtilityScriptRegistry registry;
    register_folder_selection_scripts(registry);
    CHECK(registry.has("select-folded"));
    CHECK(registry.has("select-unfolded"));

    UtilityScriptContext context{scene, selection, undo, [](std::string_view) {}, nullptr,
                                 &folders};
    std::string result;
    REQUIRE(registry.run("select-folded", context, &result));
    CHECK(result == "Selected 1 folded entities");
    CHECK(selection.size() == 1);
    CHECK(selection.active() == folded);

    REQUIRE(registry.run("select-unfolded", context, &result));
    CHECK(result == "Selected 2 unfolded entities");
    CHECK(selection.size() == 2);
    CHECK(selection.contains(plain_a));
    CHECK(selection.contains(plain_b));

    UtilityScriptContext named_context{scene, selection, undo, [](std::string_view) {}, nullptr,
                                       &folders, "Characters"};
    REQUIRE(registry.run("select-by-folder", named_context, &result));
    CHECK(result == "Selected 1 entities in folder 'Characters'");
    CHECK(selection.size() == 1);
    CHECK(selection.active() == folded);

    // Missing argument: reported, selection untouched.
    REQUIRE(registry.run("select-by-folder", context, &result));
    CHECK(result == "select-by-folder needs a folder name argument");
    CHECK(selection.size() == 1);

    REQUIRE(registry.run("list-folders", context, &result));
    CHECK(result == "folders: Characters=1");

    REQUIRE(registry.run("clear-folders", context, &result));
    CHECK(result == "Cleared folders from 1 entities");
    CHECK(folders.folders().empty());

    // assign-folder/unassign-folders operate on the current selection (the
    // folded entity left selected by the select-by-folder run above).
    UtilityScriptContext chars_context{scene, selection, undo, [](std::string_view) {}, nullptr,
                                       &folders, "Characters"};
    REQUIRE(registry.run("assign-folder", chars_context, &result));
    CHECK(result == "Assigned 1 entities to folder 'Characters'");
    CHECK(folders.folder_of(folded) == "Characters");
    // Re-assigning the same folder changes nothing.
    REQUIRE(registry.run("assign-folder", chars_context, &result));
    CHECK(result == "Assigned 0 entities to folder 'Characters'");
    REQUIRE(registry.run("unassign-folders", context, &result));
    CHECK(result == "Removed 1 entities from folders");
    CHECK(folders.folders().empty());
    REQUIRE(registry.run("assign-folder", context, &result));
    CHECK(result == "assign-folder needs a folder name argument");

    // Without a bound folder store the scripts report that instead of crashing.
    UtilityScriptContext unbound{scene, selection, undo, [](std::string_view) {}};
    REQUIRE(registry.run("select-folded", unbound, &result));
    CHECK(result == "no folder store bound to this script context");
}

TEST_CASE(utility_scripts_select_matching_by_name_argument) {
    Scene scene;
    Selection selection;
    UndoStack undo;
    const Entity alpha = scene.create();
    const Entity beta = scene.create();
    scene.registry().emplace<NameComponent>(alpha, NameComponent{"Alpha"});
    scene.registry().emplace<NameComponent>(beta, NameComponent{"Beta"});

    UtilityScriptRegistry registry;
    register_name_selection_scripts(registry);
    CHECK(registry.has("select-matching"));

    UtilityScriptContext context{scene, selection, undo, [](std::string_view) {}, nullptr,
                                 nullptr, "alp"};
    std::string result;
    REQUIRE(registry.run("select-matching", context, &result));
    CHECK(result == "Selected 1 matching entities");
    CHECK(selection.size() == 1);
    CHECK(selection.active() == alpha);

    // No argument: reported, selection untouched.
    UtilityScriptContext no_argument{scene, selection, undo, [](std::string_view) {}};
    REQUIRE(registry.run("select-matching", no_argument, &result));
    CHECK(result == "select-matching needs a name fragment argument");
    CHECK(selection.size() == 1);
    CHECK(selection.active() == alpha);
}
