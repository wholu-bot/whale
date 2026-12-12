#include "test_framework.h"
#include "whale/editor/EntityTags.h"
#include "whale/scene/Scene.h"

#include <string>
#include <vector>

using namespace whale;
using namespace whale::editor;

TEST_CASE(entity_tags_assign_and_list) {
    Scene scene;
    const Entity a = scene.create();
    const Entity b = scene.create();
    const Entity c = scene.create();

    EntityTags tags;
    CHECK(tags.tags_of(a).empty());
    CHECK(!tags.has_tag(a, "hero"));

    CHECK(tags.add_tag(a, "hero"));
    CHECK(tags.add_tag(a, "  interactable  ")); // trimmed on assignment
    CHECK(!tags.add_tag(a, "hero"));            // duplicate collapses
    CHECK(!tags.add_tag(a, "   "));             // blank is dropped
    CHECK(tags.add_tag(b, "hero"));
    CHECK(tags.add_tag(c, "props"));
    CHECK(tags.tagged_count() == 3);

    const std::vector<std::string> hero_tags = tags.tags_of(a);
    REQUIRE(hero_tags.size() == 2);
    CHECK(hero_tags[0] == "hero");
    CHECK(hero_tags[1] == "interactable");
    CHECK(tags.has_tag(a, "hero"));
    CHECK(!tags.has_tag(b, "interactable"));

    const std::vector<std::string> all = tags.all_tags();
    REQUIRE(all.size() == 3);
    CHECK(all[0] == "hero");
    CHECK(all[1] == "interactable");
    CHECK(all[2] == "props");

    const std::vector<Entity> heroes = tags.entities_with_tag("hero");
    REQUIRE(heroes.size() == 2);
    CHECK(heroes[0] == a);
    CHECK(heroes[1] == b);

    CHECK(tags.remove_tag(a, "hero"));
    CHECK(!tags.remove_tag(a, "hero"));
    CHECK(tags.tags_of(a).size() == 1);

    tags.set_tags(b, {"one", "one", "two", " "}); // deduped, blanks dropped
    REQUIRE(tags.tags_of(b).size() == 2);
    CHECK(tags.tags_of(b)[0] == "one");
    CHECK(tags.tags_of(b)[1] == "two");

    tags.clear_tags(a);
    tags.forget(c);
    CHECK(tags.tagged_count() == 1);
}

TEST_CASE(entity_tags_serialize_round_trip) {
    Scene scene;
    const Entity a = scene.create();
    const Entity b = scene.create();
    const Entity c = scene.create();

    EntityTags tags;
    tags.set_tags(a, {"hero", "interactable"});
    tags.set_tags(b, {"props"});
    tags.set_tags(c, {"tab\tname", "com,ma"}); // separators sanitize to '_'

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
    const std::string text = tags.serialize(to_serial);
    CHECK(text.find("hero,interactable") != std::string::npos);
    CHECK(text.find("tab_name,com_ma") != std::string::npos);

    EntityTags restored;
    std::string error;
    REQUIRE(restored.deserialize(text, from_serial, &error));
    REQUIRE(restored.tags_of(a).size() == 2);
    CHECK(restored.tags_of(a)[0] == "hero");
    CHECK(restored.tags_of(a)[1] == "interactable");
    CHECK(restored.tags_of(c)[0] == "tab_name");
    CHECK(restored.tags_of(c)[1] == "com_ma");

    // Malformed input fails and leaves the previous state untouched.
    CHECK(!restored.deserialize("not-a-line\n", from_serial, &error));
    CHECK(restored.has_tag(a, "hero"));
    CHECK(!restored.deserialize("999999\tx\n", from_serial, &error));
    CHECK(restored.has_tag(a, "hero"));
}
