#include "whale/editor/EntityFolders.h"
#include "whale/scene/Scene.h"
#include "test_framework.h"

#include <string>
#include <vector>

using namespace whale;
using namespace whale::editor;

TEST_CASE(entity_folders_assign_and_list) {
    Scene scene;
    const Entity a = scene.create();
    const Entity b = scene.create();
    const Entity c = scene.create();

    EntityFolders folders;
    CHECK(folders.folder_of(a).empty());
    CHECK(!folders.has_folder(a));

    folders.set_folder(a, "Characters");
    folders.set_folder(b, "Characters");
    folders.set_folder(c, "  Props  "); // trimmed on assignment
    CHECK(folders.folder_of(a) == "Characters");
    CHECK(folders.folder_of(c) == "Props");
    CHECK(folders.folder_count() == 3);

    const std::vector<std::string> names = folders.folders();
    REQUIRE(names.size() == 2);
    CHECK(names[0] == "Characters");
    CHECK(names[1] == "Props");

    const std::vector<Entity> in_characters = folders.entities_in("Characters");
    REQUIRE(in_characters.size() == 2);
    CHECK(in_characters[0] == a);
    CHECK(in_characters[1] == b);

    folders.set_folder(a, ""); // blank clears the entry
    CHECK(!folders.has_folder(a));
    CHECK(folders.folder_count() == 2);

    folders.clear_folder(b);
    folders.forget(c);
    CHECK(folders.folder_count() == 0);
    CHECK(folders.folders().empty());
}

TEST_CASE(entity_folders_serialize_round_trip) {
    Scene scene;
    const Entity a = scene.create();
    const Entity b = scene.create();
    const Entity c = scene.create();

    EntityFolders folders;
    folders.set_folder(a, "Characters");
    folders.set_folder(b, "Props");
    folders.set_folder(c, "Tab\tName"); // tab is sanitized to '_'

    const auto to_serial = [](Entity entity) { return static_cast<u32>(entity) + 100u; };
    const auto from_serial = [a, b, c](u32 serial) -> Entity {
        if (serial == static_cast<u32>(a) + 100u) {
            return a;
        }
        if (serial == static_cast<u32>(b) + 100u) {
            return b;
        }
        if (serial == static_cast<u32>(c) + 100u) {
            return c;
        }
        return kInvalidEntity;
    };
    const std::string text = folders.serialize(to_serial);
    CHECK(text.find("Characters") != std::string::npos);
    CHECK(text.find("Tab_Name") != std::string::npos);

    EntityFolders restored;
    std::string error;
    REQUIRE(restored.deserialize(text, from_serial, &error));
    CHECK(restored.folder_of(a) == "Characters");
    CHECK(restored.folder_of(b) == "Props");
    CHECK(restored.folder_of(c) == "Tab_Name");

    // Malformed input fails and leaves the previous state untouched.
    CHECK(!restored.deserialize("not-a-line\n", from_serial, &error));
    CHECK(restored.folder_of(a) == "Characters");
    CHECK(!restored.deserialize("999999\tX\n", from_serial, &error));
    CHECK(restored.folder_of(a) == "Characters");
}
