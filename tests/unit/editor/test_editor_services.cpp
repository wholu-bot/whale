#include <memory>
#include <string>
#include <vector>

#include "whale/editor/BlueprintSession.h"
#include "whale/editor/ContentBrowser.h"
#include "whale/editor/EditorServices.h"
#include "whale/editor/ImportPipeline.h"
#include "whale/editor/Landscape.h"
#include "whale/editor/MaterialEditor.h"
#include "whale/editor/PlaySession.h"
#include "whale/editor/Prefab.h"
#include "whale/editor/SceneDocument.h"
#include "whale/editor/Selection.h"
#include "whale/editor/Sequencer.h"
#include "whale/editor/ThumbnailCache.h"
#include "whale/editor/UndoStack.h"
#include "whale/scene/Scene.h"
#include "test_framework.h"

using namespace whale;
using namespace whale::editor;

namespace {

std::vector<std::string>& event_log() {
    static std::vector<std::string> log;
    return log;
}

class RecordingService : public EditorService {
public:
    explicit RecordingService(std::string name, bool create = true)
        : name_(std::move(name)), create_(create) {}

    [[nodiscard]] std::string_view service_name() const noexcept override {
        return name_;
    }
    [[nodiscard]] bool should_create() const noexcept override {
        return create_;
    }
    void initialize(EditorServiceRegistry& registry) override {
        event_log().push_back("init:" + name_);
        if (!dependency_.empty()) {
            EditorService* dep = registry.require_service(dependency_);
            CHECK(dep != nullptr);
        }
    }
    void deinitialize() noexcept override {
        event_log().push_back("down:" + name_);
    }

    void depends_on(std::string dependency) {
        dependency_ = std::move(dependency);
    }

private:
    std::string name_;
    std::string dependency_;
    bool create_ = true;
};

class AlphaService : public RecordingService {
public:
    AlphaService() : RecordingService("alpha") {}
};

class BetaService : public RecordingService {
public:
    BetaService() : RecordingService("beta") {}
};

} // namespace

TEST_CASE(editor_services_initialize_in_dependency_order) {
    event_log().clear();
    EditorServiceRegistry registry;
    auto beta = std::make_unique<BetaService>();
    beta->depends_on("alpha");
    CHECK(registry.register_service(std::move(beta)));
    CHECK(registry.register_service(std::make_unique<AlphaService>()));
    CHECK(!registry.register_service(std::make_unique<AlphaService>())); // duplicate name

    registry.initialize_all();
    CHECK(registry.initialized());
    // Beta was registered first but pulled alpha up during its initialize().
    CHECK(event_log().size() >= 2);
    CHECK(event_log()[0] == "init:beta");
    CHECK(event_log()[1] == "init:alpha");

    CHECK(registry.find_typed<AlphaService>() != nullptr);
    CHECK(registry.require_service("beta") != nullptr);
    CHECK(registry.require_service("missing") == nullptr);
    CHECK(registry.missed_lookups() >= 1);

    registry.shutdown_all();
    CHECK(registry.shut_down());
    // Reverse registration order teardown: alpha (registered second) goes
    // down first, beta (registered first) goes down last.
    CHECK(event_log().size() >= 4);
    CHECK(event_log()[2] == "down:alpha");
    CHECK(event_log().back() == "down:beta");
    CHECK(registry.require_service("alpha") == nullptr);
}

TEST_CASE(editor_services_skip_when_should_create_is_false) {
    event_log().clear();
    EditorServiceRegistry registry;
    CHECK(registry.register_service(std::make_unique<RecordingService>("ghost", false)));
    CHECK(registry.register_service(std::make_unique<RecordingService>("alive")));

    registry.initialize_all();
    CHECK(registry.skipped_count() == 1);
    CHECK(registry.require_service("ghost") == nullptr);
    CHECK(registry.require_service("alive") != nullptr);
    for (const std::string& entry : event_log()) {
        CHECK(entry != "init:ghost");
    }
    registry.shutdown_all();
}

TEST_CASE(editor_services_builtin_wiring) {
    ThumbnailCache thumbnails(std::filesystem::path(".whale") / "test-thumbs");
    ContentBrowserState browser;
    EditorServiceRegistry registry;
    CHECK(register_builtin_editor_services(registry, thumbnails, browser));
    CHECK(!register_builtin_editor_services(registry, thumbnails, browser)); // duplicates
    CHECK(registry.service_count() == 2);

    registry.initialize_all();
    auto* thumb_service = registry.find_typed<ThumbnailCacheService>();
    CHECK(thumb_service != nullptr);
    CHECK(&thumb_service->cache() == &thumbnails);
    auto* browser_service = registry.find_typed<ContentBrowserService>();
    CHECK(browser_service != nullptr);
    CHECK(&browser_service->state() == &browser);
    CHECK(registry.require_service("thumbnails") == thumb_service);
    CHECK(registry.require_service("content-browser") == browser_service);

    registry.shutdown_all();
    CHECK(registry.find_typed<ThumbnailCacheService>() == nullptr);
}

TEST_CASE(editor_services_session_wiring) {
    Scene scene;
    UndoStack undo;
    Sequencer sequencer(scene, undo);
    ImportPipeline importer;
    EditorServiceRegistry registry;
    CHECK(register_session_editor_services(registry, sequencer, importer));
    CHECK(!register_session_editor_services(registry, sequencer, importer)); // duplicates
    CHECK(registry.service_count() == 2);

    registry.initialize_all();
    auto* seq_service = registry.find_typed<SequencerService>();
    CHECK(seq_service != nullptr);
    CHECK(&seq_service->sequencer() == &sequencer);
    auto* imp_service = registry.find_typed<ImportPipelineService>();
    CHECK(imp_service != nullptr);
    CHECK(&imp_service->importer() == &importer);
    CHECK(registry.require_service("sequencer") == seq_service);
    CHECK(registry.require_service("importer") == imp_service);

    registry.shutdown_all();
    CHECK(registry.find_typed<SequencerService>() == nullptr);
}

TEST_CASE(editor_services_play_session_wiring) {
    Scene scene;
    PlayState play_state;
    UndoStack undo;
    PlaySession session(scene, play_state);
    EditorServiceRegistry registry;
    CHECK(register_play_editor_services(registry, session));
    CHECK(!register_play_editor_services(registry, session)); // duplicate name

    registry.initialize_all();
    auto* service = registry.find_typed<PlaySessionService>();
    CHECK(service != nullptr);
    CHECK(&service->session() == &session);
    CHECK(registry.require_service("play-session") == service);
    CHECK(!session.active());

    registry.shutdown_all();
    CHECK(registry.find_typed<PlaySessionService>() == nullptr);
}

TEST_CASE(editor_services_blueprint_session_wiring) {
    BlueprintSession session;
    EditorServiceRegistry registry;
    CHECK(register_blueprint_editor_services(registry, session));
    CHECK(!register_blueprint_editor_services(registry, session)); // duplicate name

    registry.initialize_all();
    auto* service = registry.find_typed<BlueprintSessionService>();
    CHECK(service != nullptr);
    CHECK(&service->session() == &session);
    CHECK(registry.require_service("blueprint-session") == service);

    registry.shutdown_all();
    CHECK(registry.find_typed<BlueprintSessionService>() == nullptr);
}

TEST_CASE(editor_services_material_editor_wiring) {
    MaterialEditorState state;
    EditorServiceRegistry registry;
    CHECK(register_material_editor_services(registry, state));
    CHECK(!register_material_editor_services(registry, state)); // duplicate name

    registry.initialize_all(); // starts the compile worker
    auto* service = registry.find_typed<MaterialEditorService>();
    CHECK(service != nullptr);
    CHECK(&service->state() == &state);
    CHECK(registry.require_service("material-editor") == service);

    registry.shutdown_all(); // stops and joins the worker
    CHECK(registry.find_typed<MaterialEditorService>() == nullptr);
}

TEST_CASE(editor_services_prefab_scene_wiring) {
    Scene scene;
    SceneDocument document(scene);
    Selection selection;
    PrefabScene prefab_scene(scene);
    EditorServiceRegistry registry;
    CHECK(register_prefab_editor_services(registry, prefab_scene, document, selection));
    CHECK(!register_prefab_editor_services(registry, prefab_scene, document, selection));

    registry.initialize_all();
    auto* service = registry.find_typed<PrefabSceneService>();
    CHECK(service != nullptr);
    CHECK(&service->scene() == &prefab_scene);
    CHECK(registry.require_service("prefabs") == service);

    registry.shutdown_all();
    CHECK(registry.find_typed<PrefabSceneService>() == nullptr);
}

TEST_CASE(editor_services_landscape_wiring) {
    Scene scene;
    UndoStack undo;
    SceneDocument document(scene);
    LandscapeEditor landscape(scene, undo, document);
    EditorServiceRegistry registry;
    CHECK(register_landscape_editor_services(registry, landscape));
    CHECK(!register_landscape_editor_services(registry, landscape)); // duplicate name

    registry.initialize_all();
    auto* service = registry.find_typed<LandscapeEditorService>();
    CHECK(service != nullptr);
    CHECK(&service->editor() == &landscape);
    CHECK(registry.require_service("landscape") == service);

    landscape.set_editing(true);
    registry.shutdown_all(); // leaves editing mode
    CHECK(!landscape.editing());
    CHECK(registry.find_typed<LandscapeEditorService>() == nullptr);
}
