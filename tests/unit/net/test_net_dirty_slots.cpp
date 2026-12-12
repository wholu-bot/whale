#include "test_framework.h"
#include "whale/net/NetDirtySlots.h"

#include <array>
#include <map>
#include <span>
#include <utility>
#include <vector>

namespace {

using namespace whale;
using namespace whale::net;

// Expected collected marks keyed by (slot, generation). Tests build the
// expectation from the marks they posted, never from tracker internals, so a
// wrong generation, a leaked bit, or a missing/extra entry all fail here.
using ExpectedMarks = std::map<std::pair<u32, u32>, NetDirtySlots::Bits>;

ExpectedMarks as_expected(const std::vector<NetDirtySlots::CollectedMark>& marks) {
    ExpectedMarks expected;
    for (const NetDirtySlots::CollectedMark& mark : marks) {
        CHECK(expected.try_emplace({mark.id.slot, mark.id.generation}, mark.bits).second);
    }
    return expected;
}

bool all_slot_dirty(const std::vector<NetDirtySlots::CollectedMark>& marks) {
    for (const NetDirtySlots::CollectedMark& mark : marks) {
        if (!mark.slot_dirty) {
            return false;
        }
    }
    return true;
}

} // namespace

TEST_CASE(net_dirty_slots_subscriber_lifecycle) {
    NetDirtySlots tracker;
    CHECK(tracker.subscriber_count() == 0u);
    CHECK(!tracker.has_subscriber(7u));
    CHECK(!tracker.has_subscriber(9u));

    tracker.add_subscriber(7u);
    tracker.add_subscriber(9u);
    CHECK(tracker.subscriber_count() == 2u);
    CHECK(tracker.has_subscriber(7u));
    CHECK(tracker.has_subscriber(9u));
    CHECK(!tracker.has_subscriber(8u));

    // Re-adding a live subscriber is a no-op, not a second inbox.
    tracker.add_subscriber(7u);
    CHECK(tracker.subscriber_count() == 2u);
    CHECK(tracker.has_subscriber(7u));

    tracker.remove_subscriber(7u);
    CHECK(tracker.subscriber_count() == 1u);
    CHECK(!tracker.has_subscriber(7u));
    CHECK(tracker.has_subscriber(9u));

    // Removing twice, and removing an id that was never added, changes
    // nothing and affects no remaining subscriber.
    tracker.remove_subscriber(7u);
    tracker.remove_subscriber(42u);
    CHECK(tracker.subscriber_count() == 1u);
    CHECK(tracker.has_subscriber(9u));

    tracker.remove_subscriber(9u);
    CHECK(tracker.subscriber_count() == 0u);
    CHECK(!tracker.has_subscriber(9u));
    tracker.remove_subscriber(9u);
    CHECK(tracker.subscriber_count() == 0u);
}

TEST_CASE(net_dirty_slots_duplicate_add_preserves_pending_marks) {
    NetDirtySlots tracker;
    tracker.add_subscriber(1u);

    const NetId id{21u, 3u};
    REQUIRE(tracker.assign_slot(id));
    REQUIRE(tracker.mark(id, 0x11u));

    // A duplicate registration must not reset the existing inbox.
    tracker.add_subscriber(1u);
    tracker.add_subscriber(1u);
    CHECK(tracker.subscriber_count() == 1u);

    const auto marks = tracker.collect(1u);
    REQUIRE(marks.size() == 1u);
    CHECK((as_expected(marks) == ExpectedMarks{{{21u, 3u}, 0x11u}}));
    CHECK(all_slot_dirty(marks));
    CHECK(tracker.collect(1u).empty());
    CHECK(tracker.collected_marks() == 1u);
    CHECK(tracker.stale_mark_rejections() == 0u);
    CHECK(tracker.lost_marks() == 0u);
}

TEST_CASE(net_dirty_slots_remove_discards_only_that_subscribers_pending) {
    NetDirtySlots tracker;
    tracker.add_subscriber(1u);
    tracker.add_subscriber(2u);

    const NetId first{31u, 5u};
    const NetId second{32u, 5u};
    REQUIRE(tracker.assign_slot(first));
    REQUIRE(tracker.assign_slot(second));
    REQUIRE(tracker.mark(first, 0x21u));
    REQUIRE(tracker.mark(second, 0x02u));

    tracker.remove_subscriber(1u);
    CHECK(tracker.subscriber_count() == 1u);
    CHECK(!tracker.has_subscriber(1u));
    CHECK(tracker.has_subscriber(2u));
    // Dropping a subscriber does not release its slots.
    CHECK(tracker.has_slot(first));
    CHECK(tracker.has_slot(second));

    // The removed subscriber drains nothing and its visitor never runs.
    usize visits = 0u;
    const usize removed = tracker.collect(
        1u, [&visits](const NetDirtySlots::CollectedMark&) { ++visits; });
    CHECK(removed == 0u);
    CHECK(visits == 0u);
    CHECK(tracker.collect(1u).empty());

    // The surviving subscriber still holds its own complete copy.
    const auto marks = tracker.collect(2u);
    REQUIRE(marks.size() == 2u);
    CHECK((as_expected(marks) == ExpectedMarks{{{31u, 5u}, 0x21u}, {{32u, 5u}, 0x02u}}));
    CHECK(all_slot_dirty(marks));
    CHECK(tracker.collected_marks() == 2u);
    CHECK(tracker.stale_mark_rejections() == 0u);
    CHECK(tracker.lost_marks() == 0u);
}

TEST_CASE(net_dirty_slots_remove_then_readd_starts_empty) {
    NetDirtySlots tracker;
    tracker.add_subscriber(1u);

    const NetId id{41u, 2u};
    REQUIRE(tracker.assign_slot(id));
    REQUIRE(tracker.mark(id, 0x10u));

    tracker.remove_subscriber(1u);
    CHECK(!tracker.has_subscriber(1u));
    CHECK(tracker.subscriber_count() == 0u);

    // The slot is live, so with nobody to refuse it the mark is accepted;
    // it is not delivered retroactively to a later subscriber.
    CHECK(tracker.mark(id, 0x20u));
    CHECK(tracker.stale_mark_rejections() == 0u);

    tracker.add_subscriber(1u);
    CHECK(tracker.has_subscriber(1u));
    CHECK(tracker.subscriber_count() == 1u);
    // Neither the pre-removal mark nor the while-absent mark reappears.
    CHECK(tracker.collect(1u).empty());
    CHECK(tracker.collected_marks() == 0u);

    REQUIRE(tracker.mark(id, 0x04u));
    const auto marks = tracker.collect(1u);
    REQUIRE(marks.size() == 1u);
    CHECK((as_expected(marks) == ExpectedMarks{{{41u, 2u}, 0x04u}}));
    CHECK(all_slot_dirty(marks));
    CHECK(tracker.collected_marks() == 1u);
}

TEST_CASE(net_dirty_slots_drain_empty_and_unknown_subscriber) {
    NetDirtySlots tracker;

    // An unknown subscriber drains nothing, with or without a visitor.
    usize visits = 0u;
    CHECK(tracker.collect(99u, [&visits](const NetDirtySlots::CollectedMark&) { ++visits; }) == 0u);
    CHECK(visits == 0u);
    CHECK(tracker.collect(99u).empty());

    tracker.add_subscriber(3u);
    const NetId id{71u, 6u};
    REQUIRE(tracker.assign_slot(id));

    // Draining a live but unmarked inbox is an empty, visit-free no-op.
    CHECK(tracker.collect(3u, [&visits](const NetDirtySlots::CollectedMark&) { ++visits; }) == 0u);
    CHECK(visits == 0u);
    CHECK(tracker.collect(3u).empty());

    REQUIRE(tracker.mark(id, 0x31u));

    // Collecting as a stranger must not consume subscriber 3's copy.
    CHECK(tracker.collect(99u).empty());

    std::vector<NetDirtySlots::CollectedMark> seen;
    const usize drained = tracker.collect(
        3u, [&seen](const NetDirtySlots::CollectedMark& mark) { seen.push_back(mark); });
    CHECK(drained == 1u);
    REQUIRE(seen.size() == 1u);
    CHECK((as_expected(seen) == ExpectedMarks{{{71u, 6u}, 0x31u}}));
    CHECK(all_slot_dirty(seen));

    // A second drain with no new marks yields nothing.
    CHECK(tracker.collect(3u, [&visits](const NetDirtySlots::CollectedMark&) { ++visits; }) == 0u);
    CHECK(visits == 0u);
    CHECK(tracker.collect(3u).empty());
    CHECK(tracker.collected_marks() == 1u);
    CHECK(tracker.stale_mark_rejections() == 0u);
    CHECK(tracker.lost_marks() == 0u);
}

TEST_CASE(net_dirty_slots_refresh_same_generation_keeps_new_generation_clears) {
    NetDirtySlots tracker;
    tracker.add_subscriber(1u);

    const NetId old_id{51u, 1u};
    REQUIRE(tracker.assign_slot(old_id));
    REQUIRE(tracker.mark(old_id, 0x08u));

    // Same generation: refresh reports success and is a no-op, so the
    // pending mark survives it untouched.
    REQUIRE(tracker.refresh_slot(old_id));
    CHECK(tracker.has_slot(old_id));
    const auto kept = tracker.collect(1u);
    REQUIRE(kept.size() == 1u);
    CHECK((as_expected(kept) == ExpectedMarks{{{51u, 1u}, 0x08u}}));

    REQUIRE(tracker.mark(old_id, 0x10u));

    // New generation on the same slot: pending marks are cleared before
    // re-binding and must never surface under the new id.
    const NetId fresh_id{51u, 2u};
    REQUIRE(tracker.refresh_slot(fresh_id));
    CHECK(!tracker.has_slot(old_id));
    CHECK(tracker.has_slot(fresh_id));
    CHECK(tracker.collect(1u).empty());

    CHECK(!tracker.mark(old_id, 0x20u));
    CHECK(tracker.stale_mark_rejections() == 1u);

    REQUIRE(tracker.mark(fresh_id, 0x20u));
    const auto marks = tracker.collect(1u);
    REQUIRE(marks.size() == 1u);
    CHECK((as_expected(marks) == ExpectedMarks{{{51u, 2u}, 0x20u}}));
    CHECK(all_slot_dirty(marks));
    CHECK(tracker.collected_marks() == 2u);
    CHECK(tracker.lost_marks() == 0u);
}

TEST_CASE(net_dirty_slots_refresh_and_has_slot_invalid_and_unknown) {
    NetDirtySlots tracker;
    tracker.add_subscriber(1u);

    // Unknown slots have no slot; refreshing one assigns it.
    CHECK(!tracker.has_slot(NetId{81u, 4u}));
    REQUIRE(tracker.refresh_slot(NetId{81u, 4u}));
    CHECK(tracker.has_slot(NetId{81u, 4u}));
    CHECK(!tracker.has_slot(NetId{81u, 5u}));
    CHECK(!tracker.has_slot(NetId{82u, 4u}));

    REQUIRE(tracker.mark(NetId{81u, 4u}, 0x02u));
    const auto marks = tracker.collect(1u);
    REQUIRE(marks.size() == 1u);
    CHECK((as_expected(marks) == ExpectedMarks{{{81u, 4u}, 0x02u}}));

    // Invalid ids are refused by assign/refresh/has alike and are not
    // counted as stale marks (no mark was ever posted).
    CHECK(!tracker.has_slot(NetId{}));
    CHECK(!tracker.has_slot(NetId{0u, 1u}));
    CHECK(!tracker.has_slot(NetId{83u, 0u}));
    CHECK(!tracker.assign_slot(NetId{}));
    CHECK(!tracker.assign_slot(NetId{0u, 1u}));
    CHECK(!tracker.assign_slot(NetId{83u, 0u}));
    CHECK(!tracker.refresh_slot(NetId{}));
    CHECK(!tracker.refresh_slot(NetId{0u, 1u}));
    CHECK(!tracker.refresh_slot(NetId{83u, 0u}));
    CHECK(!tracker.has_slot(NetId{}));
    CHECK(!tracker.has_slot(NetId{83u, 0u}));
    CHECK(tracker.stale_mark_rejections() == 0u);

    // After release the slot is gone for its generation; refreshing into
    // the next generation rebinds it and the old id stays stale.
    REQUIRE(tracker.release_slot(NetId{81u, 4u}));
    CHECK(!tracker.has_slot(NetId{81u, 4u}));
    CHECK(!tracker.mark(NetId{81u, 4u}, 0x40u));
    CHECK(tracker.stale_mark_rejections() == 1u);

    REQUIRE(tracker.refresh_slot(NetId{81u, 5u}));
    CHECK(!tracker.has_slot(NetId{81u, 4u}));
    CHECK(tracker.has_slot(NetId{81u, 5u}));
    REQUIRE(tracker.mark(NetId{81u, 5u}, 0x40u));
    const auto rebound = tracker.collect(1u);
    REQUIRE(rebound.size() == 1u);
    CHECK((as_expected(rebound) == ExpectedMarks{{{81u, 5u}, 0x40u}}));
    CHECK(tracker.collected_marks() == 2u);
}

TEST_CASE(net_dirty_slots_packed_collect_removed_subscriber) {
    NetDirtySlots tracker;
    tracker.add_subscriber(1u);

    const NetId id{91u, 7u};
    REQUIRE(tracker.assign_slot(id));
    REQUIRE(tracker.mark(id, 0x01u));

    std::array<NetDirtySlots::CollectedMark, 4> marks{};
    std::array<NetDirtySlots::Cell*, 4> cells{};
    std::array<NetDirtySlots::PackedBucket, 4> buckets{};
    NetDirtySlots::PackedBatch batch{std::span<NetDirtySlots::CollectedMark>(marks.data(), marks.size()),
                                     std::span<NetDirtySlots::Cell*>(cells.data(), cells.size()),
                                     std::span<NetDirtySlots::PackedBucket>(buckets.data(), buckets.size())};

    tracker.remove_subscriber(1u);

    // The packed path drains a removed subscriber exactly like collect():
    // nothing delivered, no visit, no overflow fallback needed.
    usize visits = 0u;
    usize seen = 0u;
    const usize removed = tracker.collect_into(
        1u, batch, [&visits, &seen](std::span<const NetDirtySlots::CollectedMark> batch_marks) {
            ++visits;
            seen += batch_marks.size();
        });
    CHECK(removed == 0u);
    CHECK(visits == 0u);
    CHECK(seen == 0u);
    CHECK(batch.marks_delivered == 0u);
    CHECK(batch.entries == 0u);
    CHECK(!batch.overflowed);
    CHECK(tracker.collected_marks() == 0u);

    // Re-added, the fresh inbox is empty until a new mark lands in it.
    tracker.add_subscriber(1u);
    const usize empty = tracker.collect_into(
        1u, batch, [&visits, &seen](std::span<const NetDirtySlots::CollectedMark> batch_marks) {
            ++visits;
            seen += batch_marks.size();
        });
    CHECK(empty == 0u);
    CHECK(visits == 0u);
    CHECK(seen == 0u);
    CHECK(batch.entries == 0u);
    CHECK(!batch.overflowed);

    REQUIRE(tracker.mark(id, 0x02u));
    const usize delivered = tracker.collect_into(
        1u, batch, [&visits, &seen, &id](std::span<const NetDirtySlots::CollectedMark> batch_marks) {
            ++visits;
            seen += batch_marks.size();
            CHECK(batch_marks.size() == 1u);
            if (batch_marks.size() == 1u) {
                CHECK(batch_marks[0].id == id);
                CHECK(batch_marks[0].bits == 0x02u);
                CHECK(batch_marks[0].slot_dirty);
            }
        });
    CHECK(delivered == 1u);
    CHECK(visits == 1u);
    CHECK(seen == 1u);
    CHECK(batch.marks_delivered == 1u);
    CHECK(tracker.collected_marks() == 1u);
    CHECK(tracker.stale_mark_rejections() == 0u);
    CHECK(tracker.lost_marks() == 0u);
}
