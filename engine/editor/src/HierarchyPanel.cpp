#include "whale/editor/EditorContext.h"
#include "whale/editor/EntityFolders.h"
#include "whale/editor/EntityTags.h"

#include "whale/core/Log.h"
#include "whale/editor/EditorComponents.h"
#include "whale/editor/EditorScene.h"
#include "whale/editor/Prefab.h"
#include "whale/editor/SceneEdit.h"
#include "whale/scene/Components.h"
#include "whale/scene/Registry.h"

#include "imgui.h"

#include <algorithm>
#include <cfloat>
#include <cstdio>
#include <cstring>
#include <string>
#include <string_view>
#include <vector>

namespace whale::editor {
namespace {

constexpr char kEntityPayloadType[] = "WHALE_ENTITY";

const char* entity_label(EditorContext& context, Entity entity) {
    const NameComponent* name = context.scene.registry().try_get<NameComponent>(entity);
    if (name != nullptr && !name->name.empty()) {
        return name->name.c_str();
    }
    return "<unnamed>";
}

bool label_contains_query(std::string_view label, std::string_view query) {
    if (query.empty()) {
        return true;
    }
    const auto lower = [](char c) {
        return (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c;
    };
    for (usize start = 0; start + query.size() <= label.size(); ++start) {
        bool equal = true;
        for (usize offset = 0; offset < query.size(); ++offset) {
            if (lower(label[start + offset]) != lower(query[offset])) {
                equal = false;
                break;
            }
        }
        if (equal) {
            return true;
        }
    }
    return false;
}

// True when the entity's label matches the query or any descendant does, so a
// filtered tree keeps the ancestor chain of every hit visible.
bool subtree_matches_search(EditorContext& context, Entity entity, std::string_view query) {
    if (query.empty() || label_contains_query(entity_label(context, entity), query)) {
        return true;
    }
    if (context.tags != nullptr) {
        for (const std::string& tag : context.tags->tags_of(entity)) {
            if (label_contains_query(tag, query)) {
                return true;
            }
        }
    }
    if (context.folders != nullptr && label_contains_query(context.folders->folder_of(entity), query)) {
        return true;
    }
    for (Entity child = context.scene.hierarchy().first_child(entity); child != kInvalidEntity;
         child = context.scene.hierarchy().next_sibling(child)) {
        if (subtree_matches_search(context, child, query)) {
            return true;
        }
    }
    return false;
}

bool subtree_in_folder(EditorContext& context, Entity entity, std::string_view folder) {
    if (context.folders == nullptr || folder.empty()) {
        return true;
    }
    if (context.folders->folder_of(entity) == folder) {
        return true;
    }
    for (Entity child = context.scene.hierarchy().first_child(entity); child != kInvalidEntity;
         child = context.scene.hierarchy().next_sibling(child)) {
        if (subtree_in_folder(context, child, folder)) {
            return true;
        }
    }
    return false;
}

std::vector<Entity> sorted_children(EditorContext& context, Entity parent) {
    std::vector<Entity> children;
    for (Entity child = context.scene.hierarchy().first_child(parent); child != kInvalidEntity;
         child = context.scene.hierarchy().next_sibling(child)) {
        children.push_back(child);
    }
    std::sort(children.begin(), children.end(), [&context](Entity a, Entity b) {
        return std::strcmp(entity_label(context, a), entity_label(context, b)) < 0;
    });
    return children;
}

// Opt-in funnel adapter. A host must call set_entity_duplicate_guard(true) before
// any veto is consulted, so legacy hosts keep the byte-identical original flow.
bool duplication_allowed(EditorContext& context, Entity source, std::string* reason) {
    if (!entity_duplicate_guard_enabled()) {
        return true;
    }
    DuplicateGuardOptions options;
    options.enabled = true;
    // Whale has no read-only package; the panel supplies no predicate. Hosts that do
    // model read-only state can pass one directly to can_duplicate_entity().
    if (context.prefabs != nullptr) {
        return can_duplicate_entity(context.scene, *context.prefabs, source, reason, options);
    }
    if (PrefabScene* configured = entity_duplicate_guard_scene()) {
        return can_duplicate_entity(context.scene, *configured, source, reason, options);
    }
    // Headless hosts may enable the gate without a prefab ledger; an empty one still
    // applies the invalid/root checks.
    const PrefabScene empty(context.scene);
    return can_duplicate_entity(context.scene, empty, source, reason, options);
}

Entity duplicate_entity(EditorContext& context, Entity source) {
    // Defense in depth: a caller that skips duplicate_selected's pre-history veto
    // still cannot create an entity from a refused source.
    std::string reason;
    if (!duplication_allowed(context, source, &reason)) {
        return kInvalidEntity;
    }
    // Copy logic lives in SceneEdit.cpp so panels and headless tests share it.
    return duplicate_entity_basic(context.scene, source, " Copy");
}

class HierarchyPanel final : public Panel {
public:
    const char* name() const override { return hierarchy_panel_name(); }

    void draw(EditorContext& context) override {
        if (!context.panels.hierarchy) {
            return;
        }
        if (!ImGui::Begin(name(), &context.panels.hierarchy)) {
            ImGui::End();
            return;
        }

        // Ctrl+A selects every entity and Ctrl+I inverts the selection
        // (unless a text field is being edited, where the keystroke
        // belongs to the field).
        if (!ImGui::IsAnyItemActive() && ImGui::GetIO().KeyCtrl &&
            ImGui::IsKeyPressed(ImGuiKey_A, false)) {
            context.selection.clear();
            for (Entity entity : context.scene.registry().entities()) {
                context.selection.add(entity);
            }
            context.status = "Selected " + std::to_string(context.selection.size()) +
                             (context.selection.size() == 1 ? " entity" : " entities");
        } else if (!ImGui::IsAnyItemActive() && ImGui::GetIO().KeyCtrl &&
                   ImGui::IsKeyPressed(ImGuiKey_I, false)) {
            std::vector<Entity> inverted;
            for (Entity entity : context.scene.registry().entities()) {
                if (!context.selection.contains(entity)) {
                    inverted.push_back(entity);
                }
            }
            context.selection.clear();
            for (Entity entity : inverted) {
                context.selection.add(entity);
            }
            context.status = "Selected " + std::to_string(context.selection.size()) +
                             (context.selection.size() == 1 ? " entity" : " entities");
        }

        ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(4.0f, 3.0f));
        if (ImGui::Button("Create")) {
            create_entity(context);
        }
        ImGui::SameLine();
        const bool has_active = context.selection.active() != kInvalidEntity;
        ImGui::BeginDisabled(!has_active);
        if (ImGui::Button("Clone") && has_active) {
            duplicate_selected(context);
        }
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
            ImGui::SetTooltip("Duplicate the selected entity");
        }
        ImGui::SetCursorPosX(8.0f);
        ImGui::SetCursorPosY(ImGui::GetCursorPosY() + ImGui::GetFrameHeightWithSpacing());
        if (ImGui::Button("Delete", ImVec2(-FLT_MIN, 0.0f)) && has_active) {
            context.request_delete(context.selection.active());
        }
        ImGui::EndDisabled();
        ImGui::PopStyleVar();
        const bool filtering = search_[0] != '\0';
        ImGui::SetNextItemWidth(-FLT_MIN);
        ImGui::InputTextWithHint("##hierarchy_search", "Search hierarchy...", search_, sizeof(search_));
        if (context.folders != nullptr) {
            ImGui::SameLine();
            draw_folder_combo(context);
        }
        ImGui::Separator();

        if (ImGui::BeginChild("##hierarchy_tree", ImVec2(0.0f, 0.0f), ImGuiChildFlags_None)) {
            std::vector<Entity> roots;
            for (Entity entity : context.scene.registry().entities()) {
                if (context.scene.hierarchy().parent(entity) == kInvalidEntity) {
                    roots.push_back(entity);
                }
            }
            std::sort(roots.begin(), roots.end(), [&context](Entity a, Entity b) {
                return std::strcmp(entity_label(context, a), entity_label(context, b)) < 0;
            });
            for (Entity root : roots) {
                const bool search_ok = !filtering || subtree_matches_search(context, root, search_);
                const bool folder_ok =
                    folder_filter_.empty() || subtree_in_folder(context, root, folder_filter_);
                if (search_ok && folder_ok) {
                    draw_node(context, root);
                }
            }
        }
        ImGui::EndChild();
        ImGui::End();
    }

private:
    char search_[128] = {};
    std::string folder_filter_;

    void draw_folder_combo(EditorContext& context) {
        const std::vector<std::string> folders = context.folders->folders();
        ImGui::SetNextItemWidth(150.0f);
        const char* preview = folder_filter_.empty() ? "All Folders" : folder_filter_.c_str();
        if (ImGui::BeginCombo("##folder_filter", preview)) {
            if (ImGui::Selectable("All Folders", folder_filter_.empty())) {
                folder_filter_.clear();
            }
            for (const std::string& folder : folders) {
                if (ImGui::Selectable(folder.c_str(), folder == folder_filter_)) {
                    folder_filter_ = folder;
                }
            }
            ImGui::EndCombo();
        }
    }
    Entity renaming_ = kInvalidEntity;
    char rename_buf_[128] = {};
    bool rename_focus_pending_ = false;

    void begin_rename(EditorContext& context, Entity entity) {
        renaming_ = entity;
        const NameComponent* name = context.scene.registry().try_get<NameComponent>(entity);
        std::snprintf(rename_buf_, sizeof(rename_buf_), "%s",
                      name != nullptr ? name->name.c_str() : "");
        rename_focus_pending_ = true;
    }

    void cancel_rename() {
        renaming_ = kInvalidEntity;
        rename_focus_pending_ = false;
    }

    void commit_rename(EditorContext& context, Entity entity) {
        const NameComponent* component = context.scene.registry().try_get<NameComponent>(entity);
        const bool had_name = component != nullptr;
        const std::string before = had_name ? component->name : std::string{};
        const std::string after = rename_buf_;
        renaming_ = kInvalidEntity;
        rename_focus_pending_ = false;
        if (after == before) {
            return;
        }
        const auto apply_name = [&context, entity](bool had_value, const std::string& value) {
            if (had_value) {
                if (NameComponent* target = context.scene.registry().try_get<NameComponent>(entity)) {
                    target->name = value;
                } else {
                    context.scene.registry().emplace<NameComponent>(entity, NameComponent{value});
                }
            } else {
                (void)context.scene.registry().remove<NameComponent>(entity);
            }
        };
        apply_name(true, after);
        context.undo.record(
            "Rename", [had_name, before, apply_name]() { apply_name(had_name, before); },
            [apply_name, after]() { apply_name(true, after); });
        context.document.mark_dirty();
        context.status = "Renamed entity";
    }

    void draw_rename_editor(EditorContext& context, Entity entity) {
        ImGui::SameLine();
        ImGui::SetNextItemWidth(180.0f);
        if (rename_focus_pending_) {
            ImGui::SetKeyboardFocusHere();
            rename_focus_pending_ = false;
        }
        const bool submitted = ImGui::InputText("##hierarchy_rename", rename_buf_, sizeof(rename_buf_),
                                                ImGuiInputTextFlags_EnterReturnsTrue |
                                                    ImGuiInputTextFlags_AutoSelectAll);
        if (submitted) {
            commit_rename(context, entity);
            return;
        }
        if (ImGui::IsKeyPressed(ImGuiKey_Escape) || ImGui::IsItemDeactivated()) {
            cancel_rename();
        }
    }

    void create_entity(EditorContext& context) {
        context.history.begin("Create Entity");
        const Entity entity = context.editor_scene.create_entity(
            "Entity", {0.0f, 0.75f, 0.0f}, 1, {0.55f, 0.62f, 0.78f, 1.0f});
        if (entity == kInvalidEntity) {
            context.history.cancel();
            return;
        }
        (void)context.history.commit();
        context.document.mark_dirty();
        context.selection.set(entity);
        context.status = "Created entity";
    }

    void duplicate_selected(EditorContext& context) {
        // Veto BEFORE any history, dirty, selection, or status work: a refusal is a
        // true no-op. The guard is only consulted when the host opted in. Every
        // selected entity is checked up front so a refusal halfway through the
        // set cannot leave a partial duplication behind.
        const std::vector<Entity>& selected = context.selection.entities();
        if (selected.empty()) {
            return;
        }
        std::string reason;
        for (const Entity entity : selected) {
            if (!duplication_allowed(context, entity, &reason)) {
                return;
            }
        }
        context.history.begin("Duplicate Entity");
        Entity created = kInvalidEntity;
        usize count = 0;
        for (const Entity entity : selected) {
            created = duplicate_entity(context, entity);
            if (created == kInvalidEntity) {
                context.history.cancel();
                return;
            }
            ++count;
        }
        (void)context.history.commit();
        context.document.mark_dirty();
        context.selection.set(created);
        context.status =
            count == 1 ? "Duplicated entity" : "Duplicated " + std::to_string(count) + " entities";
    }

    void draw_node(EditorContext& context, Entity entity) {
        if (search_[0] != '\0' && !subtree_matches_search(context, entity, search_)) {
            return;
        }
        if (!folder_filter_.empty() && !subtree_in_folder(context, entity, folder_filter_)) {
            return;
        }
        ImGui::PushID(static_cast<int>(entity));
        const std::vector<Entity> children = sorted_children(context, entity);
        ImGuiTreeNodeFlags flags = ImGuiTreeNodeFlags_OpenOnArrow |
                                   ImGuiTreeNodeFlags_SpanAvailWidth | ImGuiTreeNodeFlags_DefaultOpen;
        if (context.selection.contains(entity)) {
            flags |= ImGuiTreeNodeFlags_Selected;
        }
        if (children.empty()) {
            flags |= ImGuiTreeNodeFlags_Leaf | ImGuiTreeNodeFlags_NoTreePushOnOpen;
        }

        const bool renaming = renaming_ == entity;
        const bool open =
            ImGui::TreeNodeEx("entity", flags, "%s", renaming ? "" : entity_label(context, entity));

        if (ImGui::IsItemClicked(ImGuiMouseButton_Left) && !ImGui::IsItemToggledOpen()) {
            const ImGuiIO& io = ImGui::GetIO();
            if (io.KeyCtrl) {
                context.selection.toggle(entity);
            } else if (io.KeyShift) {
                context.selection.add(entity);
            } else {
                context.selection.set(entity);
            }
        }

        if (ImGui::IsItemHovered() && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)) {
            begin_rename(context, entity);
        }

        if (renaming) {
            draw_rename_editor(context, entity);
        } else if (ImGui::BeginDragDropSource()) {
            ImGui::SetDragDropPayload(kEntityPayloadType, &entity, sizeof(entity));
            ImGui::TextUnformatted(entity_label(context, entity));
            ImGui::EndDragDropSource();
        }
        if (ImGui::BeginDragDropTarget()) {
            if (const ImGuiPayload* payload = ImGui::AcceptDragDropPayload(kEntityPayloadType)) {
                Entity child = kInvalidEntity;
                std::memcpy(&child, payload->Data, sizeof(child));
                if (child != entity) {
                    context.history.begin("Reparent Entity");
                    if (context.scene.set_parent_preserve_world(child, entity)) {
                        if (context.history.commit()) {
                            context.document.mark_dirty();
                            context.status = "Reparented entity";
                        }
                        WHALE_LOG_INFO("editor", "reparented entity {} under {}", child, entity);
                    } else {
                        context.history.cancel();
                    }
                }
            }
            ImGui::EndDragDropTarget();
        }

        if (ImGui::BeginPopupContextItem("##context")) {
            if (context.folders != nullptr && ImGui::BeginMenu("Folder")) {
                const std::string_view current = context.folders->folder_of(entity);
                // Right-clicking inside a multi-selection folders the whole
                // selection; otherwise just the clicked entity.
                const bool apply_to_selection =
                    context.selection.size() > 1 && context.selection.contains(entity);
                const auto apply_folder = [&](std::string_view folder) {
                    if (apply_to_selection) {
                        for (Entity selected : context.selection.entities()) {
                            if (folder.empty()) {
                                context.folders->clear_folder(selected);
                            } else {
                                context.folders->set_folder(selected, folder);
                            }
                        }
                    } else if (folder.empty()) {
                        context.folders->clear_folder(entity);
                    } else {
                        context.folders->set_folder(entity, folder);
                    }
                };
                const auto selection_note =
                    [&]() { return apply_to_selection ? "selection" : "entity"; };
                if (ImGui::MenuItem("No Folder", nullptr, current.empty())) {
                    apply_folder({});
                    context.status = std::string("Removed ") + selection_note() + " from folder";
                }
                for (const std::string& folder : context.folders->folders()) {
                    if (ImGui::MenuItem(folder.c_str(), nullptr, current == folder)) {
                        apply_folder(folder);
                        context.status =
                            std::string("Moved ") + selection_note() + " to folder " + folder;
                    }
                }
                ImGui::EndMenu();
            }
            if (ImGui::MenuItem("Select Descendants")) {
                context.selection.clear();
                std::vector<Entity> stack{entity};
                usize selected = 0;
                while (!stack.empty()) {
                    const Entity node = stack.back();
                    stack.pop_back();
                    context.selection.add(node);
                    ++selected;
                    const std::vector<Entity> children = sorted_children(context, node);
                    for (auto it = children.rbegin(); it != children.rend(); ++it) {
                        stack.push_back(*it);
                    }
                }
                context.status = "Selected " + std::to_string(selected) +
                                 (selected == 1 ? " entity" : " entities") + " in subtree";
            }
            if (ImGui::MenuItem("Select Children")) {
                context.selection.clear();
                context.selection.add(entity);
                usize selected = 1;
                for (Entity child : sorted_children(context, entity)) {
                    context.selection.add(child);
                    ++selected;
                }
                context.status = "Selected " + std::to_string(selected) +
                                 (selected == 1 ? " entity" : " entities") + " with direct children";
            }
            if (ImGui::MenuItem("Select Siblings")) {
                context.selection.clear();
                const Entity parent = context.scene.hierarchy().parent(entity);
                std::vector<Entity> siblings;
                if (parent != kInvalidEntity) {
                    siblings = sorted_children(context, parent);
                } else {
                    for (Entity candidate : context.scene.registry().entities()) {
                        if (context.scene.hierarchy().parent(candidate) == kInvalidEntity) {
                            siblings.push_back(candidate);
                        }
                    }
                    std::sort(siblings.begin(), siblings.end(),
                              [&context](Entity a, Entity b) {
                                  return std::strcmp(entity_label(context, a),
                                                     entity_label(context, b)) < 0;
                              });
                }
                for (Entity sibling : siblings) {
                    context.selection.add(sibling);
                }
                context.status = "Selected " + std::to_string(siblings.size()) +
                                 (siblings.size() == 1 ? " sibling" : " siblings");
            }
            const Entity parent = context.scene.hierarchy().parent(entity);
            if (ImGui::MenuItem("Select Parent", nullptr, false, parent != kInvalidEntity)) {
                context.selection.set(parent);
                context.status = "Selected parent";
            }
            if (ImGui::MenuItem("Select Root", nullptr, false, parent != kInvalidEntity)) {
                Entity root = entity;
                while (context.scene.hierarchy().parent(root) != kInvalidEntity) {
                    root = context.scene.hierarchy().parent(root);
                }
                context.selection.set(root);
                context.status = "Selected root";
            }
            if (ImGui::MenuItem("Rename")) {
                context.selection.set(entity);
                begin_rename(context, entity);
            }
            if (ImGui::MenuItem("Duplicate")) {
                context.selection.set(entity);
                duplicate_selected(context);
            }
            if (ImGui::MenuItem("Delete")) {
                context.request_delete(entity);
            }
            if (context.prefabs != nullptr && context.prefabs->is_instance_root(entity) &&
                context.request_unpack_prefab &&
                ImGui::MenuItem("Unpack Prefab")) {
                context.request_unpack_prefab(entity);
            }
            const bool detach_selection =
                context.selection.size() > 1 && context.selection.contains(entity);
            bool any_detachable = context.scene.hierarchy().parent(entity) != kInvalidEntity;
            if (detach_selection) {
                any_detachable = false;
                for (Entity selected : context.selection.entities()) {
                    if (context.scene.hierarchy().parent(selected) != kInvalidEntity) {
                        any_detachable = true;
                        break;
                    }
                }
            }
            if (ImGui::MenuItem("Detach from parent", nullptr, false, any_detachable)) {
                context.history.begin("Detach Entity");
                usize detached = 0;
                if (detach_selection) {
                    for (Entity selected : context.selection.entities()) {
                        if (context.scene.hierarchy().parent(selected) != kInvalidEntity &&
                            context.scene.detach(selected)) {
                            ++detached;
                        }
                    }
                } else if (context.scene.detach(entity)) {
                    detached = 1;
                }
                if (detached > 0 && context.history.commit()) {
                    context.document.mark_dirty();
                    context.status = detached == 1
                                         ? "Detached entity"
                                         : "Detached " + std::to_string(detached) + " entities";
                } else {
                    context.history.cancel();
                }
            }
            ImGui::EndPopup();
        }

        if (open) {
            for (Entity child : children) {
                draw_node(context, child);
            }
            if (!(flags & ImGuiTreeNodeFlags_NoTreePushOnOpen)) {
                ImGui::TreePop();
            }
        }
        ImGui::PopID();
    }
};

} // namespace

std::unique_ptr<Panel> make_hierarchy_panel() {
    return std::make_unique<HierarchyPanel>();
}

} // namespace whale::editor