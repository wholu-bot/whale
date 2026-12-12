#include "whale/editor/EntityTags.h"

#include "whale/editor/SceneDocument.h"
#include "whale/scene/ComponentRegistry.h"
#include "whale/scene/SceneSerialization.h"

#include <algorithm>
#include <set>

namespace whale::editor {
namespace {

std::string_view trim(std::string_view value) {
    while (!value.empty() && (value.front() == ' ' || value.front() == '\t')) {
        value.remove_prefix(1);
    }
    while (!value.empty() && (value.back() == ' ' || value.back() == '\t')) {
        value.remove_suffix(1);
    }
    return value;
}

// Stored form of one tag: trimmed, with the persistence separators and
// line breaks flattened to '_' so serialize() stays one line per entity.
std::string normalize_tag(std::string_view tag) {
    std::string stored(trim(tag));
    for (char& c : stored) {
        if (c == '\t' || c == '\n' || c == '\r' || c == ',') {
            c = '_';
        }
    }
    return stored;
}

} // namespace

bool EntityTags::add_tag(Entity entity, std::string_view tag) {
    const std::string stored = normalize_tag(tag);
    if (stored.empty()) {
        return false;
    }
    std::vector<std::string>& tags = by_entity_[entity];
    if (std::find(tags.begin(), tags.end(), stored) != tags.end()) {
        return false;
    }
    tags.push_back(stored);
    return true;
}

bool EntityTags::remove_tag(Entity entity, std::string_view tag) {
    const std::string stored = normalize_tag(tag);
    const auto found = by_entity_.find(entity);
    if (found == by_entity_.end()) {
        return false;
    }
    std::vector<std::string>& tags = found->second;
    const auto it = std::find(tags.begin(), tags.end(), stored);
    if (it == tags.end()) {
        return false;
    }
    tags.erase(it);
    if (tags.empty()) {
        by_entity_.erase(found);
    }
    return true;
}

void EntityTags::set_tags(Entity entity, const std::vector<std::string>& tags) {
    std::vector<std::string> normalized;
    for (const std::string& tag : tags) {
        std::string stored = normalize_tag(tag);
        if (!stored.empty() && std::find(normalized.begin(), normalized.end(), stored) == normalized.end()) {
            normalized.push_back(std::move(stored));
        }
    }
    if (normalized.empty()) {
        by_entity_.erase(entity);
        return;
    }
    by_entity_[entity] = std::move(normalized);
}

bool EntityTags::has_tag(Entity entity, std::string_view tag) const {
    const std::string stored = normalize_tag(tag);
    if (stored.empty()) {
        return false;
    }
    const auto found = by_entity_.find(entity);
    if (found == by_entity_.end()) {
        return false;
    }
    return std::find(found->second.begin(), found->second.end(), stored) != found->second.end();
}

const std::vector<std::string>& EntityTags::tags_of(Entity entity) const {
    static const std::vector<std::string> kEmpty;
    const auto found = by_entity_.find(entity);
    return found == by_entity_.end() ? kEmpty : found->second;
}

std::vector<Entity> EntityTags::entities_with_tag(std::string_view tag) const {
    std::vector<Entity> out;
    const std::string stored = normalize_tag(tag);
    if (stored.empty()) {
        return out;
    }
    for (const auto& [entity, tags] : by_entity_) {
        if (std::find(tags.begin(), tags.end(), stored) != tags.end()) {
            out.push_back(entity);
        }
    }
    return out;
}

std::vector<std::string> EntityTags::all_tags() const {
    std::set<std::string> names;
    for (const auto& entry : by_entity_) {
        names.insert(entry.second.begin(), entry.second.end());
    }
    return {names.begin(), names.end()};
}

std::string EntityTags::serialize(const std::function<u32(Entity)>& to_serial) const {
    std::string out;
    for (const auto& [entity, tags] : by_entity_) {
        const u32 serial = to_serial(entity);
        if (serial == kInvalidSerialEntity) {
            continue;
        }
        out += std::to_string(serial);
        out.push_back('\t');
        bool first = true;
        for (const std::string& tag : tags) {
            if (!first) {
                out.push_back(',');
            }
            first = false;
            out += tag;
        }
        out.push_back('\n');
    }
    return out;
}

bool EntityTags::deserialize(std::string_view text, const std::function<Entity(u32)>& from_serial,
                             std::string* error) {
    EntityTags parsed;
    usize pos = 0;
    while (pos < text.size()) {
        const usize newline = text.find('\n', pos);
        const std::string_view line =
            text.substr(pos, newline == std::string_view::npos ? std::string_view::npos : newline - pos);
        pos = newline == std::string_view::npos ? text.size() : newline + 1;
        if (line.empty()) {
            continue;
        }
        const usize tab = line.find('\t');
        if (tab == std::string_view::npos) {
            if (error != nullptr) {
                *error = "entity_tags: malformed line (expected <serial>\t<tag,...>)";
            }
            return false;
        }
        u32 serial = 0;
        const std::string_view digits = line.substr(0, tab);
        bool digits_ok = !digits.empty();
        for (char c : digits) {
            if (c < '0' || c > '9') {
                digits_ok = false;
                break;
            }
            serial = serial * 10u + static_cast<u32>(c - '0');
        }
        if (!digits_ok) {
            if (error != nullptr) {
                *error = "entity_tags: malformed serial id";
            }
            return false;
        }
        const Entity entity = from_serial(serial);
        if (entity == kInvalidEntity) {
            if (error != nullptr) {
                *error = "entity_tags: unknown serial id " + std::to_string(serial);
            }
            return false;
        }
        std::vector<std::string> tags;
        std::string_view rest = line.substr(tab + 1);
        while (!rest.empty()) {
            const usize comma = rest.find(',');
            const std::string_view part = comma == std::string_view::npos ? rest : rest.substr(0, comma);
            tags.emplace_back(part);
            if (comma == std::string_view::npos) {
                break;
            }
            rest.remove_prefix(comma + 1);
        }
        parsed.set_tags(entity, tags);
    }
    by_entity_ = std::move(parsed.by_entity_);
    return true;
}

void EntityTags::register_document(SceneDocument& document) {
    SceneTextExtension extension;
    extension.name = "entity_tags";
    extension.version = 1;
    extension.save = [this](const SceneSerializationContext& context, std::string& text) {
        if (by_entity_.empty()) {
            return false;
        }
        text = serialize(context.to_serial);
        return !text.empty();
    };
    extension.load = [this](u32 version, std::string_view text, const SceneSerializationContext& context,
                            std::string* error) {
        if (version > 1) {
            if (error != nullptr) {
                *error = "unsupported entity_tags version " + std::to_string(version);
            }
            return false;
        }
        return deserialize(text, context.from_serial, error);
    };
    extension.reset = [this]() { clear(); };
    document.add_extension(std::move(extension));
}

void EntityTags::unregister_document(SceneDocument& document) {
    document.remove_extension("entity_tags");
}

} // namespace whale::editor
