#pragma once

#include "whale/core/Config.h"

#include <memory>
#include <string>
#include <string_view>
#include <typeindex>
#include <unordered_map>
#include <vector>

namespace whale {
class LandscapeEditor;
}

namespace whale::editor {

struct ContentBrowserState;
class EditorServiceRegistry;
class BlueprintSession;
class ImportPipeline;
class MaterialEditorState;
class PlaySession;
class PrefabScene;
class SceneDocument;
class Selection;
class PrefabScene;
class Sequencer;
class ThumbnailCache;

// One long-lived editor capability owned by the shell. Services register with
// an EditorServiceRegistry, are brought up in dependency order when the shell
// starts, and are torn down in reverse order at shutdown. Panels reach them
// through EditorContext::services instead of owning singletons of their own.
//
// This is Whale's own service-lifetime design for the editor workshop: a
// service declares whether it should be created at all for the current shell
// (should_create), pulls its dependencies up-front from inside initialize()
// via registry.require_service(name), and must be able to deinitialize()
// without the shell or the scene being alive anymore.
class EditorService {
public:
    virtual ~EditorService() = default;

    // Stable registration name. Duplicate names are rejected by the registry.
    [[nodiscard]] virtual std::string_view service_name() const noexcept = 0;

    // Gate evaluated once per initialize_all() pass, before initialize(). A
    // service that returns false is skipped for this pass: initialize() is
    // not called and lookups return nullptr.
    [[nodiscard]] virtual bool should_create() const noexcept {
        return true;
    }

    // Bring the service up. Dependencies are obtained lazily through
    // registry.require_service() so initialization order follows the
    // dependency graph rather than the registration order.
    virtual void initialize(EditorServiceRegistry& registry) = 0;

    // Tear down in reverse initialization order. Must not touch the scene or
    // other services that have already been deinitialized.
    virtual void deinitialize() noexcept = 0;
};

// Owns every registered EditorService for one editor shell instance.
// Main-thread only, like the rest of the editor core.
class EditorServiceRegistry {
public:
    EditorServiceRegistry() = default;
    // Tears down any still-initialized services in reverse order.
    ~EditorServiceRegistry();
    EditorServiceRegistry(const EditorServiceRegistry&) = delete;
    EditorServiceRegistry& operator=(const EditorServiceRegistry&) = delete;

    // Takes ownership of `service`. Returns false (and drops it) when the
    // name is empty or already registered, or the registry has started
    // initializing. Registration order is the fallback initialization order.
    bool register_service(std::unique_ptr<EditorService> service);

    // Creates and initializes every registered service that should_create().
    // Each service is initialized at most once; a second call is a no-op.
    // Services may pull dependencies with require_service() while their own
    // initialize() runs.
    void initialize_all();

    // Tears down initialized services in reverse registration order and marks
    // the registry shut down. Safe to call more than once.
    void shutdown_all() noexcept;

    [[nodiscard]] bool initialized() const noexcept {
        return initialized_;
    }
    [[nodiscard]] bool shut_down() const noexcept {
        return shut_down_;
    }
    [[nodiscard]] usize service_count() const noexcept {
        return entries_.size();
    }
    // Number of require_service()/find_typed() lookups that missed.
    [[nodiscard]] u64 missed_lookups() const noexcept {
        return missed_lookups_;
    }
    // Number of services skipped because should_create() returned false.
    [[nodiscard]] usize skipped_count() const noexcept {
        return skipped_count_;
    }

    // Returns the named service after ensuring it is initialized, or nullptr
    // when no such service is registered, it was skipped, or the registry is
    // shut down. The only sanctioned way to reach a dependency from inside
    // another service's initialize().
    EditorService* require_service(std::string_view name);

    // Typed lookup by concrete service type. Returns the first registered
    // service of type T that is initialized, or nullptr (counted as a miss).
    // Template-free callers use require_service(name) and cast.
    EditorService* find_raw(std::type_index type) noexcept;

    template <typename T>
    [[nodiscard]] T* find_typed() noexcept {
        return static_cast<T*>(find_raw(std::type_index(typeid(T))));
    }

    template <typename T>
    [[nodiscard]] T* require_typed() noexcept {
        T* service = find_typed<T>();
        if (service == nullptr) {
            // Ensure the concrete type is up even when registration order put
            // it behind the caller.
            for (Entry& entry : entries_) {
                EditorService* candidate = entry.service.get();
                if (candidate != nullptr && std::type_index(typeid(*candidate)) == std::type_index(typeid(T))) {
                    initialize_entry(entry);
                    break;
                }
            }
            service = find_typed<T>();
        }
        return service;
    }

    // Registration names in registration order (diagnostics and tests).
    [[nodiscard]] std::vector<std::string> registered_names() const;

private:
    struct Entry {
        std::unique_ptr<EditorService> service;
        bool initialized = false;
        bool skipped = false;
        bool initializing = false;
    };

    void initialize_entry(Entry& entry);

    std::vector<Entry> entries_;
    // Indices (not pointers): entries_ may reallocate as services register.
    std::unordered_map<std::string, usize> by_name_;
    bool initialized_ = false;
    bool shut_down_ = false;
    u64 missed_lookups_ = 0;
    usize skipped_count_ = 0;
};

// Built-in service exposing the shell's ThumbnailCache through the registry.
// initialize() is intentionally passive (the cache is ready as constructed);
// deinitialize() drops decoded thumbnails from memory at shell shutdown.
class ThumbnailCacheService final : public EditorService {
public:
    explicit ThumbnailCacheService(ThumbnailCache& cache) noexcept : cache_(cache) {}
    [[nodiscard]] std::string_view service_name() const noexcept override {
        return "thumbnails";
    }
    void initialize(EditorServiceRegistry& registry) override;
    void deinitialize() noexcept override;
    [[nodiscard]] ThumbnailCache& cache() noexcept {
        return cache_;
    }

private:
    ThumbnailCache& cache_;
};

// Built-in service exposing the content-browser query state. The state itself
// stays owned by the shell/panel; this service only gives it a stable
// registry identity and lifecycle.
class ContentBrowserService final : public EditorService {
public:
    explicit ContentBrowserService(ContentBrowserState& state) noexcept : state_(state) {}
    [[nodiscard]] std::string_view service_name() const noexcept override {
        return "content-browser";
    }
    void initialize(EditorServiceRegistry& registry) override;
    void deinitialize() noexcept override;
    [[nodiscard]] ContentBrowserState& state() noexcept {
        return state_;
    }

private:
    ContentBrowserState& state_;
};

// Registers the shell's built-in editor-core services (thumbnails first, then
// content browser) in registration order. Returns false when either
// registration is refused (duplicate name or registry already started).
bool register_builtin_editor_services(EditorServiceRegistry& registry, ThumbnailCache& thumbnails,
                                      ContentBrowserState& browser);

// Service exposing the sequencer session. deinitialize() stops edit-world
// playback and ends PIE so a shell shutdown cannot leave a clone running.
class SequencerService final : public EditorService {
public:
    explicit SequencerService(Sequencer& sequencer) noexcept : sequencer_(sequencer) {}
    [[nodiscard]] std::string_view service_name() const noexcept override {
        return "sequencer";
    }
    void initialize(EditorServiceRegistry& registry) override;
    void deinitialize() noexcept override;
    [[nodiscard]] Sequencer& sequencer() noexcept {
        return sequencer_;
    }

private:
    Sequencer& sequencer_;
};

// Service exposing the import pipeline. deinitialize() drops the cook hook so
// a dying shell cannot fire imports during teardown.
class ImportPipelineService final : public EditorService {
public:
    explicit ImportPipelineService(ImportPipeline& importer) noexcept : importer_(importer) {}
    [[nodiscard]] std::string_view service_name() const noexcept override {
        return "importer";
    }
    void initialize(EditorServiceRegistry& registry) override;
    void deinitialize() noexcept override;
    [[nodiscard]] ImportPipeline& importer() noexcept {
        return importer_;
    }

private:
    ImportPipeline& importer_;
};

// Registers the session-level services (sequencer, then importer). Call before
// initialize_all(), alongside register_builtin_editor_services().
bool register_session_editor_services(EditorServiceRegistry& registry, Sequencer& sequencer,
                                      ImportPipeline& importer);

// Service exposing the play-in-editor session. deinitialize() stops an active
// session (restoring the edit world) while the cloned play world is still
// alive, so script runtimes holding it can release through before_stop.
class PlaySessionService final : public EditorService {
public:
    explicit PlaySessionService(PlaySession& session) noexcept : session_(session) {}
    [[nodiscard]] std::string_view service_name() const noexcept override {
        return "play-session";
    }
    void initialize(EditorServiceRegistry& registry) override;
    void deinitialize() noexcept override;
    [[nodiscard]] PlaySession& session() noexcept {
        return session_;
    }

private:
    PlaySession& session_;
};

// Registers the play-session service. Call before initialize_all().
bool register_play_editor_services(EditorServiceRegistry& registry, PlaySession& session);

// Service exposing the blueprint authoring session. deinitialize() resets its
// runtime state so a shell shutdown cannot leave a blueprint mid-tick.
class BlueprintSessionService final : public EditorService {
public:
    explicit BlueprintSessionService(BlueprintSession& session) noexcept : session_(session) {}
    [[nodiscard]] std::string_view service_name() const noexcept override {
        return "blueprint-session";
    }
    void initialize(EditorServiceRegistry& registry) override;
    void deinitialize() noexcept override;
    [[nodiscard]] BlueprintSession& session() noexcept {
        return session_;
    }

private:
    BlueprintSession& session_;
};

// Registers the blueprint-session service. Call before initialize_all().
bool register_blueprint_editor_services(EditorServiceRegistry& registry, BlueprintSession& session);

// Service owning the material editor's compile-worker lifecycle: initialize()
// starts the worker, deinitialize() stops and joins it.
class MaterialEditorService final : public EditorService {
public:
    explicit MaterialEditorService(MaterialEditorState& state) noexcept : state_(state) {}
    [[nodiscard]] std::string_view service_name() const noexcept override {
        return "material-editor";
    }
    void initialize(EditorServiceRegistry& registry) override;
    void deinitialize() noexcept override;
    [[nodiscard]] MaterialEditorState& state() noexcept {
        return state_;
    }

private:
    MaterialEditorState& state_;
};

// Registers the material-editor service. Call before initialize_all().
bool register_material_editor_services(EditorServiceRegistry& registry, MaterialEditorState& state);

// Service owning the prefab scene's shell wiring: initialize() registers the
// scene document extension and binds the selection host; deinitialize()
// unregisters both and drops instance/override records.
class PrefabSceneService final : public EditorService {
public:
    PrefabSceneService(PrefabScene& scene, SceneDocument& document, Selection& selection) noexcept
        : scene_(scene), document_(document), selection_(selection) {}
    [[nodiscard]] std::string_view service_name() const noexcept override {
        return "prefabs";
    }
    void initialize(EditorServiceRegistry& registry) override;
    void deinitialize() noexcept override;
    [[nodiscard]] PrefabScene& scene() noexcept {
        return scene_;
    }

private:
    PrefabScene& scene_;
    SceneDocument& document_;
    Selection& selection_;
};

// Registers the prefab-scene service. Call before initialize_all().
bool register_prefab_editor_services(EditorServiceRegistry& registry, PrefabScene& scene,
                                     SceneDocument& document, Selection& selection);

// Service owning the landscape session's shell lifecycle: deinitialize()
// cancels any in-progress stroke (restoring its snapshot) and leaves
// landscape editing mode, so a shutdown cannot strand a half-applied stroke.
class LandscapeEditorService final : public EditorService {
public:
    explicit LandscapeEditorService(LandscapeEditor& editor) noexcept : editor_(editor) {}
    [[nodiscard]] std::string_view service_name() const noexcept override {
        return "landscape";
    }
    void initialize(EditorServiceRegistry& registry) override;
    void deinitialize() noexcept override;
    [[nodiscard]] LandscapeEditor& editor() noexcept {
        return editor_;
    }

private:
    LandscapeEditor& editor_;
};

// Registers the landscape-editor service. Call before initialize_all().
bool register_landscape_editor_services(EditorServiceRegistry& registry, LandscapeEditor& editor);

} // namespace whale::editor
