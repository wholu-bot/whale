#pragma once

#include "whale/core/Config.h"
#include "whale/scene/Entity.h"

#include <functional>
#include <map>
#include <string>
#include <string_view>
#include <vector>

namespace whale::editor {

// Editor-side free-form user tags per entity ("hero", "interactable", ...),
// shown in the inspector and matched by hierarchy search. Whale's own tag
// model: tags are lightweight editor metadata keyed by entity, they never
// affect the scene itself, and an entity with no entry is untagged.
//
// Tag names are trimmed; blank names are dropped, duplicates collapse
// (first occurrence wins), and '\t', '\n', '\r' and ',' become '_' so the
// persistence format below stays unambiguous.

class SceneDocument;

class EntityTags {
public:
    // Adds one tag. Returns false when the normalized tag is empty or the
    // entity already carries it.
    bool add_tag(Entity entity, std::string_view tag);
    // Removes one tag. Returns false when the entity did not carry it.
    bool remove_tag(Entity entity, std::string_view tag);
    // Replaces the entity's tag set with the normalized input (deduped,
    // order preserved); an empty result clears the entry.
    void set_tags(Entity entity, const std::vector<std::string>& tags);
    void clear_tags(Entity entity) { by_entity_.erase(entity); }
    void forget(Entity entity) { by_entity_.erase(entity); }

    [[nodiscard]] bool has_tag(Entity entity, std::string_view tag) const;
    [[nodiscard]] const std::vector<std::string>& tags_of(Entity entity) const;
    // Entities carrying exactly this tag, in entity order.
    [[nodiscard]] std::vector<Entity> entities_with_tag(std::string_view tag) const;
    // Distinct tags currently in use, sorted.
    [[nodiscard]] std::vector<std::string> all_tags() const;
    [[nodiscard]] usize tagged_count() const { return by_entity_.size(); }
    void clear() { by_entity_.clear(); }

    // ---- Scene document persistence (text extension "entity_tags") ------
    // Format: one "<serial>\t<tag1,tag2,...>" line per tagged entity, in
    // entity order.
    [[nodiscard]] std::string serialize(const std::function<u32(Entity)>& to_serial) const;
    bool deserialize(std::string_view text, const std::function<Entity(u32)>& from_serial,
                     std::string* error = nullptr);
    void register_document(SceneDocument& document);
    void unregister_document(SceneDocument& document);

private:
    std::map<Entity, std::vector<std::string>> by_entity_;
};

} // namespace whale::editor
