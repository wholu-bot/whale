#include "whale/editor/SessionDirty.h"

namespace whale::editor {

void SessionDirtyTracker::mark_dirty(std::string_view id) {
    if (!id.empty()) {
        dirty_.emplace(id);
    }
}

void SessionDirtyTracker::mark_clean(std::string_view id) {
    dirty_.erase(std::string(id));
}

void SessionDirtyTracker::sync(std::string_view id, bool dirty) {
    if (dirty) {
        mark_dirty(id);
    } else {
        mark_clean(id);
    }
}

std::vector<std::string> SessionDirtyTracker::dirty_ids() const {
    return {dirty_.begin(), dirty_.end()};
}

} // namespace whale::editor
