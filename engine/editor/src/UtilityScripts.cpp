#include "whale/editor/UtilityScripts.h"

#include "whale/editor/EntityFolders.h"
#include "whale/editor/EntityTags.h"
#include "whale/editor/Selection.h"
#include "whale/scene/Components.h"
#include "whale/scene/Scene.h"

#include <utility>

namespace whale::editor {
namespace {

std::string select_by_tag_presence(UtilityScriptContext& script, bool want_tagged) {
    if (script.tags == nullptr) {
        return "no tag store bound to this script context";
    }
    script.selection.clear();
    usize count = 0;
    for (Entity entity : script.scene.registry().entities()) {
        const bool tagged = !script.tags->tags_of(entity).empty();
        if (tagged == want_tagged) {
            script.selection.add(entity);
            ++count;
        }
    }
    return "Selected " + std::to_string(count) +
           (want_tagged ? " tagged entities" : " untagged entities");
}

std::string select_by_folder_presence(UtilityScriptContext& script, bool want_folded) {
    if (script.folders == nullptr) {
        return "no folder store bound to this script context";
    }
    script.selection.clear();
    usize count = 0;
    for (Entity entity : script.scene.registry().entities()) {
        const bool folded = script.folders->has_folder(entity);
        if (folded == want_folded) {
            script.selection.add(entity);
            ++count;
        }
    }
    return "Selected " + std::to_string(count) +
           (want_folded ? " folded entities" : " unfolded entities");
}

} // namespace

bool UtilityScriptRegistry::register_script(std::string name, std::string description, ScriptFn fn) {
    if (name.empty() || !fn) {
        return false;
    }
    for (const Entry& entry : entries_) {
        if (entry.name == name) {
            return false;
        }
    }
    entries_.push_back(Entry{std::move(name), std::move(description), std::move(fn)});
    return true;
}

bool UtilityScriptRegistry::has(std::string_view name) const {
    for (const Entry& entry : entries_) {
        if (entry.name == name) {
            return true;
        }
    }
    return false;
}

std::vector<std::string> UtilityScriptRegistry::names() const {
    std::vector<std::string> out;
    out.reserve(entries_.size());
    for (const Entry& entry : entries_) {
        out.push_back(entry.name);
    }
    return out;
}

std::string_view UtilityScriptRegistry::description_of(std::string_view name) const {
    for (const Entry& entry : entries_) {
        if (entry.name == name) {
            return entry.description;
        }
    }
    return {};
}

bool UtilityScriptRegistry::run(std::string_view name, UtilityScriptContext& context,
                                std::string* result) const {
    for (const Entry& entry : entries_) {
        if (entry.name == name) {
            std::string text = entry.fn(context);
            if (result != nullptr) {
                *result = std::move(text);
            }
            return true;
        }
    }
    return false;
}

void register_tag_selection_scripts(UtilityScriptRegistry& registry) {
    registry.register_script(
        "select-tagged", "Select every entity carrying at least one user tag",
        [](UtilityScriptContext& script) { return select_by_tag_presence(script, true); });
    registry.register_script(
        "select-untagged", "Select every entity with no user tags",
        [](UtilityScriptContext& script) { return select_by_tag_presence(script, false); });
    registry.register_script(
        "clear-tags", "Remove every user tag from every entity",
        [](UtilityScriptContext& script) {
            if (script.tags == nullptr) {
                return std::string("no tag store bound to this script context");
            }
            const usize cleared = script.tags->tagged_count();
            script.tags->clear();
            return "Cleared tags from " + std::to_string(cleared) + " entities";
        });
    registry.register_script(
        "list-tags", "Report every user tag in use with its entity count",
        [](UtilityScriptContext& script) {
            if (script.tags == nullptr) {
                return std::string("no tag store bound to this script context");
            }
            const std::vector<std::string> all = script.tags->all_tags();
            if (all.empty()) {
                return std::string("no tags in use");
            }
            std::string out = "tags: ";
            bool first = true;
            for (const std::string& tag : all) {
                if (!first) {
                    out += ", ";
                }
                first = false;
                out += tag;
                out += "=" + std::to_string(script.tags->entities_with_tag(tag).size());
            }
            return out;
        });
    registry.register_script(
        "select-by-tag", "Select every entity carrying the tag named by the argument",
        [](UtilityScriptContext& script) {
            if (script.tags == nullptr) {
                return std::string("no tag store bound to this script context");
            }
            if (script.argument.empty()) {
                return std::string("select-by-tag needs a tag argument");
            }
            script.selection.clear();
            usize count = 0;
            for (Entity entity : script.tags->entities_with_tag(script.argument)) {
                script.selection.add(entity);
                ++count;
            }
            return "Selected " + std::to_string(count) + " entities tagged '" +
                   std::string(script.argument) + "'";
        });
    registry.register_script(
        "add-tag", "Add the argument tag to every selected entity",
        [](UtilityScriptContext& script) {
            if (script.tags == nullptr) {
                return std::string("no tag store bound to this script context");
            }
            if (script.argument.empty()) {
                return std::string("add-tag needs a tag argument");
            }
            usize changed = 0;
            for (Entity entity : script.selection.entities()) {
                if (script.tags->add_tag(entity, script.argument)) {
                    ++changed;
                }
            }
            return "Tagged " + std::to_string(changed) + " entities with '" +
                   std::string(script.argument) + "'";
        });
    registry.register_script(
        "remove-tag", "Remove the argument tag from every selected entity",
        [](UtilityScriptContext& script) {
            if (script.tags == nullptr) {
                return std::string("no tag store bound to this script context");
            }
            if (script.argument.empty()) {
                return std::string("remove-tag needs a tag argument");
            }
            usize changed = 0;
            for (Entity entity : script.selection.entities()) {
                if (script.tags->remove_tag(entity, script.argument)) {
                    ++changed;
                }
            }
            return "Removed tag '" + std::string(script.argument) + "' from " +
                   std::to_string(changed) + " entities";
        });
}

void register_folder_selection_scripts(UtilityScriptRegistry& registry) {
    registry.register_script(
        "select-by-folder", "Select every entity assigned to the folder named by the argument",
        [](UtilityScriptContext& script) {
            if (script.folders == nullptr) {
                return std::string("no folder store bound to this script context");
            }
            if (script.argument.empty()) {
                return std::string("select-by-folder needs a folder name argument");
            }
            script.selection.clear();
            usize count = 0;
            for (Entity entity : script.folders->entities_in(script.argument)) {
                script.selection.add(entity);
                ++count;
            }
            return "Selected " + std::to_string(count) + " entities in folder '" +
                   std::string(script.argument) + "'";
        });
    registry.register_script(
        "select-folded", "Select every entity assigned to a folder",
        [](UtilityScriptContext& script) { return select_by_folder_presence(script, true); });
    registry.register_script(
        "clear-folders", "Remove every entity from its folder",
        [](UtilityScriptContext& script) {
            if (script.folders == nullptr) {
                return std::string("no folder store bound to this script context");
            }
            const usize cleared = script.folders->folder_count();
            script.folders->clear();
            return "Cleared folders from " + std::to_string(cleared) + " entities";
        });
    registry.register_script(
        "list-folders", "Report every folder in use with its entity count",
        [](UtilityScriptContext& script) {
            if (script.folders == nullptr) {
                return std::string("no folder store bound to this script context");
            }
            const std::vector<std::string> all = script.folders->folders();
            if (all.empty()) {
                return std::string("no folders in use");
            }
            std::string out = "folders: ";
            bool first = true;
            for (const std::string& folder : all) {
                if (!first) {
                    out += ", ";
                }
                first = false;
                out += folder;
                out += "=" + std::to_string(script.folders->entities_in(folder).size());
            }
            return out;
        });
    registry.register_script(
        "select-unfolded", "Select every entity with no folder",
        [](UtilityScriptContext& script) { return select_by_folder_presence(script, false); });
    registry.register_script(
        "assign-folder", "Assign the argument folder to every selected entity",
        [](UtilityScriptContext& script) {
            if (script.folders == nullptr) {
                return std::string("no folder store bound to this script context");
            }
            if (script.argument.empty()) {
                return std::string("assign-folder needs a folder name argument");
            }
            usize changed = 0;
            for (Entity entity : script.selection.entities()) {
                const std::string_view before = script.folders->folder_of(entity);
                script.folders->set_folder(entity, script.argument);
                if (script.folders->folder_of(entity) != before) {
                    ++changed;
                }
            }
            return "Assigned " + std::to_string(changed) + " entities to folder '" +
                   std::string(script.argument) + "'";
        });
    registry.register_script(
        "unassign-folders", "Remove every selected entity from its folder",
        [](UtilityScriptContext& script) {
            if (script.folders == nullptr) {
                return std::string("no folder store bound to this script context");
            }
            usize changed = 0;
            for (Entity entity : script.selection.entities()) {
                if (script.folders->has_folder(entity)) {
                    script.folders->clear_folder(entity);
                    ++changed;
                }
            }
            return "Removed " + std::to_string(changed) + " entities from folders";
        });
}

void register_name_selection_scripts(UtilityScriptRegistry& registry) {
    registry.register_script(
        "select-matching", "Select entities whose name contains the run argument",
        [](UtilityScriptContext& script) {
            if (script.argument.empty()) {
                return std::string("select-matching needs a name fragment argument");
            }
            const auto lower = [](char c) {
                return (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c;
            };
            const std::string_view query = script.argument;
            script.selection.clear();
            usize count = 0;
            for (Entity entity : script.scene.registry().entities()) {
                const NameComponent* name =
                    script.scene.registry().try_get<NameComponent>(entity);
                if (name == nullptr) {
                    continue;
                }
                const std::string_view label = name->name;
                bool found = false;
                for (usize start = 0; start + query.size() <= label.size() && !found; ++start) {
                    bool equal = true;
                    for (usize offset = 0; offset < query.size(); ++offset) {
                        if (lower(label[start + offset]) != lower(query[offset])) {
                            equal = false;
                            break;
                        }
                    }
                    found = equal;
                }
                if (found) {
                    script.selection.add(entity);
                    ++count;
                }
            }
            return "Selected " + std::to_string(count) + " matching entities";
        });
}

} // namespace whale::editor
