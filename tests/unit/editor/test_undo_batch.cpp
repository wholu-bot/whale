#include <string>
#include <vector>

#include "whale/editor/UndoStack.h"
#include "test_framework.h"

using namespace whale;
using namespace whale::editor;

namespace {

struct Recorder {
    std::vector<std::string> events;
    void record(UndoStack& stack, const std::string& name, std::span<const u64> ids = {}) {
        events.push_back("do:" + name);
        stack.record_affected(name, [this, name]() { events.push_back("undo:" + name); },
                              [this, name]() { events.push_back("redo:" + name); }, ids);
    }
};

} // namespace

TEST_CASE(undo_batch_commits_as_one_entry) {
    UndoStack stack;
    Recorder rec;
    CHECK(stack.begin_batch("drag"));
    CHECK(stack.in_batch());
    CHECK(stack.batch_label() == "drag");
    CHECK(!stack.begin_batch("nested")); // batches do not nest
    const u64 ids1[] = {1, 2};
    const u64 ids2[] = {2, 3};
    rec.record(stack, "a", ids1);
    rec.record(stack, "b", ids2);
    rec.record(stack, "c");
    CHECK(stack.batch_size() == 3);
    CHECK(!stack.undo()); // refused while the batch is open
    CHECK(stack.end_batch());
    CHECK(!stack.in_batch());
    CHECK(stack.undo_size() == 1);
    CHECK(stack.undo_name() == "drag");

    rec.events.clear();
    CHECK(stack.undo());
    CHECK(rec.events.size() == 3);
    CHECK(rec.events[0] == "undo:c");
    CHECK(rec.events[1] == "undo:b");
    CHECK(rec.events[2] == "undo:a");
    CHECK(stack.redo_size() == 1);

    rec.events.clear();
    CHECK(stack.redo());
    CHECK(rec.events.size() == 3);
    CHECK(rec.events[0] == "redo:a");
    CHECK(rec.events[2] == "redo:c");
}

TEST_CASE(undo_batch_affected_ids_union_first_seen) {
    UndoStack stack;
    std::vector<u64> observed;
    stack.set_completion_observer(
        [&observed](UndoStack::CompletionDirection, std::span<const u64> ids) {
            observed.assign(ids.begin(), ids.end());
        });
    CHECK(stack.begin_batch("multi"));
    const u64 a[] = {7, 9};
    const u64 b[] = {9, 4, 7};
    stack.record_affected("x", []() {}, []() {}, a);
    stack.record_affected("y", []() {}, []() {}, b);
    CHECK(stack.end_batch());
    CHECK(stack.undo());
    CHECK(observed.size() == 3);
    CHECK(observed[0] == 7 && observed[1] == 9 && observed[2] == 4);
}

TEST_CASE(undo_batch_abort_rolls_back) {
    UndoStack stack;
    Recorder rec;
    CHECK(stack.begin_batch("scratch"));
    rec.record(stack, "a");
    rec.record(stack, "b");
    rec.events.clear();
    CHECK(stack.abort_batch());
    CHECK(rec.events.size() == 2);
    CHECK(rec.events[0] == "undo:b");
    CHECK(rec.events[1] == "undo:a");
    CHECK(stack.undo_size() == 0);
    CHECK(!stack.in_batch());
    CHECK(!stack.abort_batch()); // no open batch
}

TEST_CASE(undo_batch_scoped_guard_commits_on_scope_exit) {
    UndoStack stack;
    Recorder rec;
    {
        ScopedEditBatch batch(stack, "gesture");
        CHECK(batch.active());
        rec.record(stack, "a");
        rec.record(stack, "b");
    } // destructor commits
    CHECK(!stack.in_batch());
    CHECK(stack.undo_size() == 1);
    CHECK(stack.undo_name() == "gesture");

    {
        ScopedEditBatch batch(stack, "discard");
        rec.record(stack, "c");
        CHECK(batch.abort());
    }
    CHECK(stack.undo_size() == 1);
}
