#pragma once

#include "whale/core/Config.h"

#include <set>
#include <string>
#include <string_view>
#include <vector>

namespace whale::editor {

// Tracks which authoring documents in the current editor session are dirty
// (edited since their last successful save). This is Whale's own session-wide
// dirty registry: each document owner (scene document, material editor,
// blueprint session, sequencer) mirrors its own dirty flag into one entry
// here, so a single "save all" pass can report and clear everything without
// reaching into every subsystem.
//
// Ids are short stable keys ("scene", "material", "blueprint", "sequence").
// The tracker is deliberately dumb: it stores no content and performs no I/O.
// Main-thread only, like the rest of the editor core.
class SessionDirtyTracker {
public:
    void mark_dirty(std::string_view id);
    void mark_clean(std::string_view id);

    // Mirrors a document's live dirty flag into its entry in one call.
    void sync(std::string_view id, bool dirty);

    void clear() {
        dirty_.clear();
    }

    [[nodiscard]] bool is_dirty(std::string_view id) const {
        return dirty_.contains(std::string(id));
    }
    [[nodiscard]] bool any_dirty() const noexcept {
        return !dirty_.empty();
    }
    [[nodiscard]] usize dirty_count() const noexcept {
        return dirty_.size();
    }
    // Dirty ids in sorted order (deterministic for logs and tests).
    [[nodiscard]] std::vector<std::string> dirty_ids() const;

private:
    std::set<std::string> dirty_;
};

} // namespace whale::editor
