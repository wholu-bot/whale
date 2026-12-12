#include "whale/asset/FileWatcher.h"
#include "test_framework.h"
#include "test_paths.h"

#include <atomic>
#include <filesystem>
#include <fstream>
#include <string>
#include <string_view>
#include <vector>

namespace {

using namespace whale;

// One unique directory under the OS temp root per test case. The destructor
// remove_all()s it, so cleanup runs even when REQUIRE returns early from the
// middle of a case.
struct TemporaryDirectory {
    std::filesystem::path path;

    explicit TemporaryDirectory(const char* label) {
        static std::atomic<unsigned long long> counter{0};
        std::error_code code;
        path = std::filesystem::temp_directory_path(code) /
               ("whale_file_watcher_" + std::to_string(test::process_id()) + "_" +
                std::to_string(++counter) + "_" + label);
        std::filesystem::remove_all(path, code);
        std::filesystem::create_directories(path, code);
    }
    ~TemporaryDirectory() {
        std::error_code code;
        std::filesystem::remove_all(path, code);
    }
    TemporaryDirectory(const TemporaryDirectory&) = delete;
    TemporaryDirectory& operator=(const TemporaryDirectory&) = delete;
};

// Restores the previous working directory even on an early REQUIRE return.
struct ScopedCurrentDirectory {
    std::filesystem::path previous;
    explicit ScopedCurrentDirectory(const std::filesystem::path& directory) {
        std::error_code code;
        previous = std::filesystem::current_path(code);
        std::filesystem::current_path(directory, code);
    }
    ~ScopedCurrentDirectory() {
        std::error_code code;
        std::filesystem::current_path(previous, code);
    }
    ScopedCurrentDirectory(const ScopedCurrentDirectory&) = delete;
    ScopedCurrentDirectory& operator=(const ScopedCurrentDirectory&) = delete;
};

bool write_text(const std::filesystem::path& path, std::string_view text) {
    std::error_code code;
    if (path.has_parent_path()) {
        std::filesystem::create_directories(path.parent_path(), code);
        if (code) {
            return false;
        }
    }
    std::ofstream file(path, std::ios::binary | std::ios::trunc);
    if (!file) {
        return false;
    }
    file.write(text.data(), static_cast<std::streamsize>(text.size()));
    return static_cast<bool>(file);
}

asset::Hash128 hash_of(std::string_view text) {
    return asset::hash128(text);
}

// The single change poll() reported for `filename`, or nullptr when absent or
// reported more than once (poll coalesces to at most one entry per path).
const asset::FileChange* only_change_for(const std::vector<asset::FileChange>& changes,
                                         const char* filename) {
    const asset::FileChange* found = nullptr;
    for (const asset::FileChange& change : changes) {
        if (change.path.filename() == filename) {
            if (found != nullptr) {
                return nullptr;
            }
            found = &change;
        }
    }
    return found;
}

std::string normalized_generic(const std::filesystem::path& path) {
    std::error_code code;
    return std::filesystem::absolute(path, code).lexically_normal().generic_string();
}

} // namespace

TEST_CASE(file_watcher_unwatch_and_count_track_the_entry_map) {
    TemporaryDirectory temp("count");
    const std::filesystem::path a = temp.path / "a.txt";
    const std::filesystem::path b = temp.path / "b.txt";
    REQUIRE(write_text(a, "alpha v1"));
    REQUIRE(write_text(b, "bravo v1"));

    asset::FileWatcher watcher;
    CHECK(watcher.watched_count() == 0u);
    CHECK(!watcher.watching(a));
    CHECK(watcher.poll().empty());

    // Unwatching a never-watched path, and clearing an empty watcher, are no-ops.
    watcher.unwatch(a);
    watcher.clear();
    CHECK(watcher.watched_count() == 0u);

    watcher.watch(a);
    watcher.watch(b);
    CHECK(watcher.watched_count() == 2u);
    CHECK(watcher.watching(a));
    CHECK(watcher.watching(b));
    CHECK(!watcher.watching(temp.path / "never-watched.txt"));

    // Re-watching an already watched path does not add a second entry.
    watcher.watch(a);
    CHECK(watcher.watched_count() == 2u);

    // Watched files seed their baseline in watch(), so the first poll is quiet.
    CHECK(watcher.poll().empty());

    watcher.unwatch(a);
    CHECK(watcher.watched_count() == 1u);
    CHECK(!watcher.watching(a));
    CHECK(watcher.watching(b));

    // A second unwatch of the same path changes nothing.
    watcher.unwatch(a);
    CHECK(watcher.watched_count() == 1u);

    // The unwatched file goes silent; the watched one still reports Modified
    // with the hash of its new content.
    REQUIRE(write_text(a, "alpha v2 -- longer"));
    REQUIRE(write_text(b, "bravo v2 -- longer"));
    const std::vector<asset::FileChange> changes = watcher.poll();
    REQUIRE(changes.size() == 1u);
    const asset::FileChange* change = only_change_for(changes, "b.txt");
    REQUIRE(change != nullptr);
    CHECK(change->kind == asset::FileChangeKind::Modified);
    CHECK(change->hash == hash_of("bravo v2 -- longer"));
    CHECK(change->path.generic_string() == normalized_generic(b));

    watcher.unwatch(b);
    CHECK(watcher.watched_count() == 0u);
    REQUIRE(write_text(b, "bravo v3 -- even longer"));
    CHECK(watcher.poll().empty());
}

TEST_CASE(file_watcher_unwatch_matches_path_spelling_variants) {
    TemporaryDirectory temp("spelling");
    const std::filesystem::path a = temp.path / "a.txt";
    REQUIRE(write_text(a, "spelling content"));

    asset::FileWatcher watcher;
    watcher.watch(a);
    CHECK(watcher.watched_count() == 1u);

    // normalize() is absolute + lexically_normal, so "." and "sub/.." spellings
    // of the same file address the same entry ("sub" need not exist: the
    // collapse is lexical, not a filesystem walk).
    const std::filesystem::path dotted = temp.path / "." / "a.txt";
    const std::filesystem::path detoured = temp.path / "sub" / ".." / "a.txt";
    CHECK(watcher.watching(dotted));
    CHECK(watcher.watching(detoured));
    CHECK(watcher.watched_count() == 1u);

    watcher.unwatch(detoured);
    CHECK(watcher.watched_count() == 0u);
    CHECK(!watcher.watching(a));
    CHECK(!watcher.watching(dotted));

    // A relative spelling resolves against the current directory to the same
    // entry as the absolute path, in both directions.
    {
        ScopedCurrentDirectory cwd(temp.path);
        watcher.watch(std::filesystem::path("a.txt"));
        CHECK(watcher.watched_count() == 1u);
        CHECK(watcher.watching(a));
        CHECK(watcher.poll().empty());
        watcher.unwatch(a);
        CHECK(watcher.watched_count() == 0u);
        CHECK(!watcher.watching(std::filesystem::path("a.txt")));
    }
}

TEST_CASE(file_watcher_unwatch_stops_reports_and_rewatch_reseeds) {
    TemporaryDirectory temp("reseed");
    const std::filesystem::path a = temp.path / "a.txt";
    REQUIRE(write_text(a, "version one"));

    asset::FileWatcher watcher;
    watcher.watch(a);
    CHECK(watcher.watched_count() == 1u);
    CHECK(watcher.poll().empty());

    watcher.unwatch(a);
    CHECK(watcher.watched_count() == 0u);

    // A change made while unwatched is never reported.
    REQUIRE(write_text(a, "version two -- longer"));
    CHECK(watcher.poll().empty());

    // Re-watching seeds a fresh baseline from the current content: the change
    // made while unwatched does not surface as Added or Modified...
    watcher.watch(a);
    CHECK(watcher.watched_count() == 1u);
    CHECK(watcher.poll().empty());

    // ...and the next change is Modified (the file was present at re-watch),
    // not Added.
    REQUIRE(write_text(a, "version three -- even longer"));
    const std::vector<asset::FileChange> changes = watcher.poll();
    REQUIRE(changes.size() == 1u);
    CHECK(changes[0].kind == asset::FileChangeKind::Modified);
    CHECK(changes[0].hash == hash_of("version three -- even longer"));

    // Same cycle through a deletion: unwatch, remove, re-watch the missing
    // file (counted, still quiet), then create it -> Added.
    watcher.unwatch(a);
    std::error_code code;
    REQUIRE(std::filesystem::remove(a, code));
    watcher.watch(a);
    CHECK(watcher.watched_count() == 1u);
    CHECK(watcher.poll().empty());
    REQUIRE(write_text(a, "recreated content"));
    const std::vector<asset::FileChange> added = watcher.poll();
    REQUIRE(added.size() == 1u);
    CHECK(added[0].kind == asset::FileChangeKind::Added);
    CHECK(added[0].hash == hash_of("recreated content"));
    CHECK(watcher.watched_count() == 1u);
}

TEST_CASE(file_watcher_rewatch_keeps_pending_change_and_missing_seed) {
    TemporaryDirectory temp("rewatch");
    const std::filesystem::path a = temp.path / "a.txt";
    const std::filesystem::path missing = temp.path / "missing.txt";
    REQUIRE(write_text(a, "original bytes"));

    asset::FileWatcher watcher;
    watcher.watch(a);

    // try_emplace in watch() keeps the existing baseline: re-watching after a
    // modification that has not been polled yet must not hide that change.
    REQUIRE(write_text(a, "original bytes, modified and longer"));
    watcher.watch(a);
    CHECK(watcher.watched_count() == 1u);
    const std::vector<asset::FileChange> changes = watcher.poll();
    REQUIRE(changes.size() == 1u);
    CHECK(changes[0].kind == asset::FileChangeKind::Modified);
    CHECK(changes[0].hash == hash_of("original bytes, modified and longer"));

    // A missing file is watched and counted, stays quiet while missing, and
    // reports Added exactly once when it appears.
    watcher.watch(missing);
    CHECK(watcher.watched_count() == 2u);
    CHECK(watcher.poll().empty());
    CHECK(watcher.poll().empty());
    REQUIRE(write_text(missing, "now it exists"));
    const std::vector<asset::FileChange> added = watcher.poll();
    REQUIRE(added.size() == 1u);
    const asset::FileChange* change = only_change_for(added, "missing.txt");
    REQUIRE(change != nullptr);
    CHECK(change->kind == asset::FileChangeKind::Added);
    CHECK(change->hash == hash_of("now it exists"));
    CHECK(watcher.poll().empty());

    // Deleting a watched file reports Removed with a zero hash, the entry
    // (and the count) survives, and a later recreation reports Added again.
    std::error_code code;
    REQUIRE(std::filesystem::remove(missing, code));
    const std::vector<asset::FileChange> removed = watcher.poll();
    REQUIRE(removed.size() == 1u);
    CHECK(removed[0].kind == asset::FileChangeKind::Removed);
    CHECK(removed[0].hash == asset::Hash128{});
    CHECK(watcher.watched_count() == 2u);
    CHECK(watcher.poll().empty());
}

TEST_CASE(file_watcher_unwatch_before_poll_discards_pending_events) {
    TemporaryDirectory temp("discard");
    const std::filesystem::path a = temp.path / "a.txt";
    const std::filesystem::path b = temp.path / "b.txt";
    REQUIRE(write_text(a, "a before"));
    REQUIRE(write_text(b, "b before"));

    asset::FileWatcher watcher;
    watcher.watch(a);
    watcher.watch(b);
    CHECK(watcher.watched_count() == 2u);

    // Queue a Modified for a and a Removed for b, then unwatch b: its pending
    // event is discarded with the entry, a's is still reported.
    REQUIRE(write_text(a, "a after -- longer"));
    std::error_code code;
    REQUIRE(std::filesystem::remove(b, code));
    watcher.unwatch(b);
    CHECK(watcher.watched_count() == 1u);
    const std::vector<asset::FileChange> changes = watcher.poll();
    REQUIRE(changes.size() == 1u);
    const asset::FileChange* change = only_change_for(changes, "a.txt");
    REQUIRE(change != nullptr);
    CHECK(change->kind == asset::FileChangeKind::Modified);
    CHECK(change->hash == hash_of("a after -- longer"));

    // Unwatching a file with an unpolled modification leaves poll() empty...
    REQUIRE(write_text(a, "a again -- even longer"));
    watcher.unwatch(a);
    CHECK(watcher.watched_count() == 0u);
    CHECK(watcher.poll().empty());

    // ...and clear() drops every entry at once, so watched_count() falls to
    // zero and later writes to any of them stay silent.
    watcher.watch(a);
    REQUIRE(write_text(b, "b recreated"));
    watcher.watch(b);
    REQUIRE(watcher.watched_count() == 2u);
    watcher.clear();
    CHECK(watcher.watched_count() == 0u);
    CHECK(!watcher.watching(a));
    CHECK(!watcher.watching(b));
    REQUIRE(write_text(a, "a after clear -- longer"));
    REQUIRE(write_text(b, "b after clear -- longer"));
    CHECK(watcher.poll().empty());
}

TEST_CASE(file_watcher_hash_every_poll_detects_same_size_writes_across_unwatch) {
    TemporaryDirectory temp("hashpath");
    const std::filesystem::path a = temp.path / "a.txt";
    REQUIRE(write_text(a, "same-size-AAAA"));

    asset::FileWatcherConfig config;
    config.hash_every_poll = true;
    asset::FileWatcher watcher(config);
    watcher.watch(a);
    CHECK(watcher.watched_count() == 1u);
    CHECK(watcher.poll().empty());

    // Same-size content change: only the hash path can see it.
    REQUIRE(write_text(a, "same-size-BBBB"));
    std::vector<asset::FileChange> changes = watcher.poll();
    REQUIRE(changes.size() == 1u);
    CHECK(changes[0].kind == asset::FileChangeKind::Modified);
    CHECK(changes[0].hash == hash_of("same-size-BBBB"));

    // Rewriting identical bytes is suppressed by the hash comparison even
    // though every poll re-reads the file.
    REQUIRE(write_text(a, "same-size-BBBB"));
    CHECK(watcher.poll().empty());

    // While unwatched, a same-size change is invisible; re-watching reseeds
    // the hash baseline, so the next same-size change reports against it.
    watcher.unwatch(a);
    CHECK(watcher.watched_count() == 0u);
    REQUIRE(write_text(a, "same-size-CCCC"));
    CHECK(watcher.poll().empty());
    watcher.watch(a);
    CHECK(watcher.watched_count() == 1u);
    CHECK(watcher.poll().empty());
    REQUIRE(write_text(a, "same-size-DDDD"));
    changes = watcher.poll();
    REQUIRE(changes.size() == 1u);
    CHECK(changes[0].kind == asset::FileChangeKind::Modified);
    CHECK(changes[0].hash == hash_of("same-size-DDDD"));
}
