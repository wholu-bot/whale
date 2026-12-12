#pragma once

#include "whale/core/Config.h"
#include "whale/scene/Entity.h"

#include <functional>
#include <map>
#include <string>
#include <string_view>
#include <vector>

namespace whale::editor {

// Editor-side organisation of entities into named folders, shown as an
// extra grouping/filter dimension in the hierarchy panel. This is Whale's
// own folder model (not a scene-graph concept): folders are lightweight
// editor metadata keyed by stable entity id, they never affect the scene
// itself, and an entity with no entry lives at the root.
//
// Folder names are trimmed; an empty/blank name means "no folder" and clears
// the entity's entry. Session-scoped for now: persistence into the scene
// document is a follow-up item in the completion index.
class SceneDocument;

class EntityFolders {
public:
    void set_folder(Entity entity, std::string_view folder);
    void clear_folder(Entity entity) {
        by_entity_.erase(entity);
    }
    void forget(Entity entity) {
        by_entity_.erase(entity);
    }

    [[nodiscard]] bool has_folder(Entity entity) const {
        return by_entity_.contains(entity);
    }
    [[nodiscard]] std::string_view folder_of(Entity entity) const {
        const auto found = by_entity_.find(entity);
        return found == by_entity_.end() ? std::string_view{} : std::string_view(found->second);
    }

    // Entities assigned to exactly this folder, in entity order.
    [[nodiscard]] std::vector<Entity> entities_in(std::string_view folder) const;
    // Distinct folder names currently in use, sorted.
    [[nodiscard]] std::vector<std::string> folders() const;
    [[nodiscard]] usize folder_count() const {
        return by_entity_.size();
    }
    void clear() {
        by_entity_.clear();
    }

    // ---- Scene document persistence (text extension "entity_folders") ----
    // Format: one "<serial>\t<folder>" line per entry, in entity order.
    // Folder names may not contain tabs/newlines (set_folder replaces them
    // with '_'), so the format stays unambiguous.
    [[nodiscard]] std::string serialize(const std::function<u32(Entity)>& to_serial) const;
    bool deserialize(std::string_view text, const std::function<Entity(u32)>& from_serial,
                     std::string* error = nullptr);
    void register_document(SceneDocument& document);
    void unregister_document(SceneDocument& document);

private:
    std::map<Entity, std::string> by_entity_;
};

} // namespace whale::editor
