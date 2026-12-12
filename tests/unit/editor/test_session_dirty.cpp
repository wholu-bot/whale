#include "whale/editor/SessionDirty.h"
#include "test_framework.h"

using namespace whale::editor;

TEST_CASE(session_dirty_tracker_marks_and_clears) {
    SessionDirtyTracker tracker;
    CHECK(!tracker.any_dirty());
    CHECK(tracker.dirty_ids().empty());

    tracker.mark_dirty("scene");
    tracker.mark_dirty("material");
    tracker.mark_dirty("scene"); // duplicate mark is idempotent
    CHECK(tracker.any_dirty());
    CHECK(tracker.dirty_count() == 2);
    CHECK(tracker.is_dirty("scene"));
    CHECK(!tracker.is_dirty("blueprint"));

    const std::vector<std::string> ids = tracker.dirty_ids();
    REQUIRE(ids.size() == 2);
    CHECK(ids[0] == "material"); // sorted order
    CHECK(ids[1] == "scene");

    tracker.mark_clean("scene");
    CHECK(!tracker.is_dirty("scene"));
    CHECK(tracker.dirty_count() == 1);

    tracker.clear();
    CHECK(!tracker.any_dirty());
}

TEST_CASE(session_dirty_tracker_syncs_live_flags) {
    SessionDirtyTracker tracker;
    tracker.sync("sequence", true);
    tracker.sync("blueprint", false);
    CHECK(tracker.is_dirty("sequence"));
    CHECK(!tracker.is_dirty("blueprint"));

    tracker.sync("sequence", false);
    CHECK(!tracker.any_dirty());

    tracker.mark_dirty(""); // empty id is ignored
    CHECK(!tracker.any_dirty());
}
