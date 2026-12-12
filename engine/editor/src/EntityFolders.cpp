#include "whale/editor/EntityFolders.h"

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

} // namespace

void EntityFolders::set_folder(Entity entity, std::string_view folder) {
    const std::string_view trimmed = trim(folder);
    if (trimmed.empty()) {
        by_entity_.erase(entity);
        return;
    }
    std::string stored(trimmed);
    for (char& c : stored) {
        if (c == '\t' || c == '\n' || c == '\r') {
            c = '_';
        }
    }
    by_entity_[entity] = std::move(stored);
}

std::vector<Entity> EntityFolders::entities_in(std::string_view folder) const {
    std::vector<Entity> out;
    for (const auto& [entity, name] : by_entity_) {
        if (name == folder) {
            out.push_back(entity);
        }
    }
    return out;
}

std::vector<std::string> EntityFolders::folders() const {
    std::set<std::string> names;
    for (const auto& entry : by_entity_) {
        names.insert(entry.second);
    }
    return {names.begin(), names.end()};
}

std::string EntityFolders::serialize(const std::function<u32(Entity)>& to_serial) const {
    std::string out;
    for (const auto& [entity, folder] : by_entity_) {
        const u32 serial = to_serial(entity);
        if (serial == kInvalidSerialEntity) {
            continue;
        }
        out += std::to_string(serial);
        out.push_back('\t');
        out += folder;
        out.push_back('\n');
    }
    return out;
}

bool EntityFolders::deserialize(std::string_view text, const std::function<Entity(u32)>& from_serial,
                                std::string* error) {
    EntityFolders parsed;
    usize pos = 0;
    while (pos < text.size()) {
        const usize newline = text.find('\n', pos);
        const std::string_view line =
            text.substr(pos, newline == std::string_view::npos ? std::string_view::npos
                                                               : newline - pos);
        pos = newline == std::string_view::npos ? text.size() : newline + 1;
        if (line.empty()) {
            continue;
        }
        const usize tab = line.find('\t');
        if (tab == std::string_view::npos) {
            if (error != nullptr) {
                *error = "entity_folders: malformed line (expected <serial>\t<folder>)";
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
                *error = "entity_folders: malformed serial id";
            }
            return false;
        }
        const Entity entity = from_serial(serial);
        if (entity == kInvalidEntity) {
            if (error != nullptr) {
                *error = "entity_folders: unknown serial id " + std::to_string(serial);
            }
            return false;
        }
        parsed.set_folder(entity, line.substr(tab + 1));
    }
    by_entity_ = std::move(parsed.by_entity_);
    return true;
}

void EntityFolders::register_document(SceneDocument& document) {
    SceneTextExtension extension;
    extension.name = "entity_folders";
    extension.version = 1;
    extension.save = [this](const SceneSerializationContext& context, std::string& text) {
        if (by_entity_.empty()) {
            return false;
        }
        text = serialize(context.to_serial);
        return !text.empty();
    };
    extension.load = [this](u32 version, std::string_view text,
                            const SceneSerializationContext& context, std::string* error) {
        if (version > 1) {
            if (error != nullptr) {
                *error = "unsupported entity_folders version " + std::to_string(version);
            }
            return false;
        }
        return deserialize(text, context.from_serial, error);
    };
    extension.reset = [this]() { clear(); };
    document.add_extension(std::move(extension));
}

void EntityFolders::unregister_document(SceneDocument& document) {
    document.remove_extension("entity_folders");
}

} // namespace whale::editor
