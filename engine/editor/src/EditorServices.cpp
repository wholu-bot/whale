#include "whale/editor/EditorServices.h"

#include "whale/editor/BlueprintSession.h"
#include "whale/editor/ContentBrowser.h"
#include "whale/editor/ImportPipeline.h"
#include "whale/editor/Landscape.h"
#include "whale/editor/MaterialEditor.h"
#include "whale/editor/PlaySession.h"
#include "whale/editor/Prefab.h"
#include "whale/editor/SceneDocument.h"
#include "whale/editor/Selection.h"
#include "whale/editor/Sequencer.h"
#include "whale/editor/ThumbnailCache.h"

#include <utility>

namespace whale::editor {

EditorServiceRegistry::~EditorServiceRegistry() {
    shutdown_all();
}

void ThumbnailCacheService::initialize(EditorServiceRegistry&) {}
void ThumbnailCacheService::deinitialize() noexcept {
    cache_.clear_memory();
}
void ContentBrowserService::initialize(EditorServiceRegistry&) {}
void ContentBrowserService::deinitialize() noexcept {}

bool register_builtin_editor_services(EditorServiceRegistry& registry, ThumbnailCache& thumbnails,
                                      ContentBrowserState& browser) {
    if (!registry.register_service(std::make_unique<ThumbnailCacheService>(thumbnails))) {
        return false;
    }
    if (!registry.register_service(std::make_unique<ContentBrowserService>(browser))) {
        return false;
    }
    return true;
}

bool EditorServiceRegistry::register_service(std::unique_ptr<EditorService> service) {
    if (service == nullptr || initialized_ || shut_down_) {
        return false;
    }
    std::string_view name = service->service_name();
    if (name.empty() || by_name_.contains(std::string(name))) {
        return false;
    }
    Entry entry;
    entry.service = std::move(service);
    entries_.push_back(std::move(entry));
    const usize index = entries_.size() - 1;
    by_name_.emplace(std::string(entries_[index].service->service_name()), index);
    return true;
}

void EditorServiceRegistry::initialize_entry(Entry& entry) {
    if (entry.initialized || entry.skipped || entry.initializing) {
        return;
    }
    if (!entry.service->should_create()) {
        entry.skipped = true;
        ++skipped_count_;
        return;
    }
    entry.initializing = true;
    entry.service->initialize(*this);
    entry.initializing = false;
    entry.initialized = true;
}

void EditorServiceRegistry::initialize_all() {
    if (initialized_ || shut_down_) {
        return;
    }
    initialized_ = true;
    for (Entry& entry : entries_) {
        initialize_entry(entry);
    }
}

void EditorServiceRegistry::shutdown_all() noexcept {
    if (shut_down_) {
        return;
    }
    shut_down_ = true;
    for (auto it = entries_.rbegin(); it != entries_.rend(); ++it) {
        if (it->initialized && it->service != nullptr) {
            it->service->deinitialize();
            it->initialized = false;
        }
    }
}

EditorService* EditorServiceRegistry::require_service(std::string_view name) {
    if (shut_down_) {
        ++missed_lookups_;
        return nullptr;
    }
    auto found = by_name_.find(std::string(name));
    if (found == by_name_.end()) {
        ++missed_lookups_;
        return nullptr;
    }
    Entry& entry = entries_[found->second];
    initialize_entry(entry);
    if (!entry.initialized) {
        ++missed_lookups_;
        return nullptr;
    }
    return entry.service.get();
}

EditorService* EditorServiceRegistry::find_raw(std::type_index type) noexcept {
    for (Entry& entry : entries_) {
        EditorService* candidate = entry.service.get();
        if (candidate != nullptr && entry.initialized &&
            std::type_index(typeid(*candidate)) == type) {
            return entry.service.get();
        }
    }
    ++missed_lookups_;
    return nullptr;
}

std::vector<std::string> EditorServiceRegistry::registered_names() const {
    std::vector<std::string> names;
    names.reserve(entries_.size());
    for (const Entry& entry : entries_) {
        names.emplace_back(entry.service->service_name());
    }
    return names;
}

void SequencerService::initialize(EditorServiceRegistry&) {}
void SequencerService::deinitialize() noexcept {
    if (sequencer_.active()) {
        sequencer_.stop();
    }
    if (sequencer_.pie_active()) {
        sequencer_.end_pie();
    }
}

void ImportPipelineService::initialize(EditorServiceRegistry&) {}
void ImportPipelineService::deinitialize() noexcept {
    importer_.set_cook_hook(nullptr);
}

bool register_session_editor_services(EditorServiceRegistry& registry, Sequencer& sequencer,
                                      ImportPipeline& importer) {
    if (!registry.register_service(std::make_unique<SequencerService>(sequencer))) {
        return false;
    }
    if (!registry.register_service(std::make_unique<ImportPipelineService>(importer))) {
        return false;
    }
    return true;
}

void PlaySessionService::initialize(EditorServiceRegistry&) {}
void PlaySessionService::deinitialize() noexcept {
    if (session_.active()) {
        session_.stop();
    }
}

bool register_play_editor_services(EditorServiceRegistry& registry, PlaySession& session) {
    return registry.register_service(std::make_unique<PlaySessionService>(session));
}

void BlueprintSessionService::initialize(EditorServiceRegistry&) {}
void BlueprintSessionService::deinitialize() noexcept {
    session_.reset_runtime_state();
}

bool register_blueprint_editor_services(EditorServiceRegistry& registry, BlueprintSession& session) {
    return registry.register_service(std::make_unique<BlueprintSessionService>(session));
}

void MaterialEditorService::initialize(EditorServiceRegistry&) {
    state_.start_worker();
}
void MaterialEditorService::deinitialize() noexcept {
    state_.stop_worker();
}

bool register_material_editor_services(EditorServiceRegistry& registry, MaterialEditorState& state) {
    return registry.register_service(std::make_unique<MaterialEditorService>(state));
}

void PrefabSceneService::initialize(EditorServiceRegistry&) {
    scene_.register_document(document_);
    scene_.set_selection(&selection_);
}
void PrefabSceneService::deinitialize() noexcept {
    scene_.unregister_document(document_);
    scene_.set_selection(nullptr);
    scene_.clear();
}

bool register_prefab_editor_services(EditorServiceRegistry& registry, PrefabScene& scene,
                                     SceneDocument& document, Selection& selection) {
    return registry.register_service(
        std::make_unique<PrefabSceneService>(scene, document, selection));
}

void LandscapeEditorService::initialize(EditorServiceRegistry&) {}
void LandscapeEditorService::deinitialize() noexcept {
    if (editor_.stroke_active()) {
        editor_.cancel_stroke();
    }
    editor_.set_editing(false);
}

bool register_landscape_editor_services(EditorServiceRegistry& registry, LandscapeEditor& editor) {
    return registry.register_service(std::make_unique<LandscapeEditorService>(editor));
}

} // namespace whale::editor
