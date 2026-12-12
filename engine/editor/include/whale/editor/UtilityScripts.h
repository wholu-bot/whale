#pragma once

#include "whale/core/Config.h"

#include <functional>
#include <string>
#include <string_view>
#include <vector>

namespace whale {
class Scene;
}

namespace whale::editor {

class EntityFolders;
class EntityTags;
class Selection;
class UndoStack;

// Everything an editor utility script may touch. Scripts are named, registered
// editor actions (Whale's own utility-script design, in the spirit of editor
// utility widgets in other engines): the shell owns the registry, scripts
// receive this context per invocation, and the result string is reported back
// to the user as the status line.
struct UtilityScriptContext {
    Scene& scene;
    Selection& selection;
    UndoStack& undo;
    // Reports progress through the editor log (category "editor.script").
    std::function<void(std::string_view)> log;
    // Editor user-tag store, when the host binds one. Null in hosts/tests
    // that do not own a tag store; tag scripts report that instead of
    // dereferencing it.
    EntityTags* tags = nullptr;
    // Editor folder store, when the host binds one (same contract as tags).
    EntityFolders* folders = nullptr;
    // Text after the script name on the console `run` line (trimmed,
    // empty when the invocation carries no argument). Views into the
    // caller's buffer; valid only for the duration of the run() call.
    std::string_view argument {};
};

class UtilityScriptRegistry {
public:
    using ScriptFn = std::function<std::string(UtilityScriptContext& context)>;

    // Returns false for an empty name, an empty function, or a duplicate name.
    bool register_script(std::string name, std::string description, ScriptFn fn);

    [[nodiscard]] bool has(std::string_view name) const;
    // Registered names in registration order.
    [[nodiscard]] std::vector<std::string> names() const;
    [[nodiscard]] std::string_view description_of(std::string_view name) const;
    [[nodiscard]] usize size() const noexcept {
        return entries_.size();
    }

    // Runs the named script. Returns false (leaving *result untouched) when no
    // such script is registered; otherwise stores its returned status text.
    bool run(std::string_view name, UtilityScriptContext& context, std::string* result) const;

private:
    struct Entry {
        std::string name;
        std::string description;
        ScriptFn fn;
    };

    std::vector<Entry> entries_;
};

// Registers the tag-selection scripts ("select-tagged", "select-untagged")
// on a registry. Split out of the shell init so tests can register the same
// scripts onto a scratch registry with a bound EntityTags store.
void register_tag_selection_scripts(UtilityScriptRegistry& registry);

// Registers the folder-selection scripts ("select-folded", "select-unfolded")
// on a registry. Same split-out rationale as the tag scripts above.
void register_folder_selection_scripts(UtilityScriptRegistry& registry);

// Registers the name-selection script ("select-matching"): selects every
// entity whose NameComponent contains the run argument (case-insensitive).
void register_name_selection_scripts(UtilityScriptRegistry& registry);

} // namespace whale::editor
