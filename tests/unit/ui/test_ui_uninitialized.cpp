// CPU-only contracts of engine/ui: the uninitialized guards of ImGuiLayer and
// UiRenderer, FacetPainter's texture registry and pre-initialize text fallback,
// and the editor theme rescaling from its saved base style. None of these need
// a window or a GPU device: a bare ImGui context (no platform/renderer backend)
// is enough to drive paint() and observe the registered texture ids in the
// foreground draw list. The paths that need a real Window/Device (initialize,
// add_texture after init, UiRenderer::create/render) stay out of scope here.

#include "imgui.h"
#include "test_framework.h"
#include "whale/facet/DrawList.h"
#include "whale/facet/Text.h"
#include "whale/rhi/Resources.h"
#include "whale/ui/FacetPainter.h"
#include "whale/ui/ImGuiLayer.h"
#include "whale/ui/UiRenderer.h"
#include "whale/ui/UiTheme.h"

#include <cstdint>

using namespace whale;
using namespace whale::ui;

namespace {

// Leaves no ImGui context current for the scope, restoring the previous one.
struct ScopedNoContext {
    ScopedNoContext() : saved_(ImGui::GetCurrentContext()) { ImGui::SetCurrentContext(nullptr); }
    ~ScopedNoContext() { ImGui::SetCurrentContext(saved_); }

    ScopedNoContext(const ScopedNoContext&) = delete;
    ScopedNoContext& operator=(const ScopedNoContext&) = delete;

private:
    ImGuiContext* saved_;
};

// A bare ImGui context: CPU-only, no SDL/Vulkan backend, no atlas upload.
struct ScopedTestContext {
    ScopedTestContext() : saved_(ImGui::GetCurrentContext()) {
        ImGui::CreateContext();
        ImGuiIO& io = ImGui::GetIO();
        io.DisplaySize = ImVec2(800.0f, 600.0f);
        io.IniFilename = nullptr; // DestroyContext must not write imgui.ini.
    }
    ~ScopedTestContext() {
        ImGui::DestroyContext();
        ImGui::SetCurrentContext(saved_);
    }

    ScopedTestContext(const ScopedTestContext&) = delete;
    ScopedTestContext& operator=(const ScopedTestContext&) = delete;

private:
    ImGuiContext* saved_;
};

ImTextureID fake_texture_id(std::uintptr_t value) {
    return static_cast<ImTextureID>(value);
}

// GetTexID() asserts on the font-atlas texture because no backend uploaded
// it; read the same TexRef fields without the assert instead.
ImTextureID tex_id_of(const ImDrawCmd& command) {
    const ImTextureRef& ref = command.TexRef;
    return ref._TexData != nullptr ? ref._TexData->TexID : ref._TexID;
}

bool foreground_uses(const ImTextureID wanted) {
    const ImDrawList* list = ImGui::GetForegroundDrawList();
    for (int index = 0; index < list->CmdBuffer.Size; ++index) {
        if (tex_id_of(list->CmdBuffer[index]) == wanted) {
            return true;
        }
    }
    return false;
}

u32 foreground_elem_count() {
    const ImDrawList* list = ImGui::GetForegroundDrawList();
    u32 total = 0;
    for (int index = 0; index < list->CmdBuffer.Size; ++index) {
        total += list->CmdBuffer[index].ElemCount;
    }
    return total;
}

struct PaintProbe {
    bool uses_a = false;
    bool uses_b = false;
    u32 elems = 0;
};

constexpr std::uintptr_t kTexAValue = 0xA1100000ull;
constexpr std::uintptr_t kTexBValue = 0xB2200000ull;

} // namespace

TEST_CASE(ui_facet_painter_without_context_stays_uninitialized) {
    ScopedNoContext guard;
    FacetPainter painter;
    CHECK(!painter.valid());
    CHECK(!painter.initialize()); // Contract: no ImGui context, no baked faces.
    CHECK(!painter.valid());
    painter.shutdown();
    CHECK(!painter.valid());
}

TEST_CASE(ui_facet_painter_measurer_falls_back_before_initialize) {
    // Before initialize() every baked font slot is null, so the painter's
    // measurer must defer to the deterministic MonospaceTextMeasurer.
    FacetPainter painter;
    const facet::TextMeasurer& measurer = painter.text_measurer();

    CHECK_NEAR(measurer.line_height("body", 16.0f), 20.0f, 1.0e-4); // max(1, 16 * 1.25)

    const facet::TextMetrics hello = measurer.measure("body", 16.0f, "hello");
    CHECK_NEAR(hello.size.x, 38.08, 1.0e-3); // (0.58 + 0.58 + 0.32 + 0.32 + 0.58) * 16
    CHECK_NEAR(hello.size.y, 20.0, 1.0e-4);
    CHECK_NEAR(hello.line_height, 20.0, 1.0e-4);
    CHECK_NEAR(hello.baseline, 15.2, 1.0e-4); // 16 * 0.95

    CHECK_NEAR(measurer.measure("body", 16.0f, "ii").size.x, 10.24, 1.0e-3);  // narrow advances
    CHECK_NEAR(measurer.measure("body", 16.0f, "a b").size.x, 23.84, 1.0e-3); // space = 0.33 * 16

    const facet::TextMetrics empty = measurer.measure("body", 16.0f, "");
    CHECK_NEAR(empty.size.x, 0.0, 1.0e-6);
    CHECK_NEAR(empty.size.y, 20.0, 1.0e-4); // one (empty) line

    const facet::TextMetrics two_lines = measurer.measure("body", 16.0f, "a\nbb");
    CHECK_NEAR(two_lines.size.x, 18.56, 1.0e-3); // widest line: 2 * 0.58 * 16
    CHECK_NEAR(two_lines.size.y, 40.0, 1.0e-3);

    CHECK_NEAR(measurer.line_height("body", 0.0f), 1.0, 1.0e-6); // floor of 1
    CHECK_NEAR(measurer.measure("body", 0.0f, "hello").size.x, 0.0, 1.0e-6);

    // The font name is ignored by the fallback.
    CHECK_NEAR(measurer.measure("other", 16.0f, "hello").size.x, hello.size.x, 1.0e-6);

    // Exact agreement with the fallback oracle itself.
    const facet::MonospaceTextMeasurer oracle;
    for (const char* text : {"hello", "a b c", "\n", "WW ii", ""}) {
        const facet::TextMetrics actual = measurer.measure("body", 16.0f, text);
        const facet::TextMetrics expected = oracle.measure("body", 16.0f, text);
        CHECK_NEAR(actual.size.x, expected.size.x, 1.0e-6);
        CHECK_NEAR(actual.size.y, expected.size.y, 1.0e-6);
        CHECK_NEAR(actual.baseline, expected.baseline, 1.0e-6);
        CHECK_NEAR(actual.line_height, expected.line_height, 1.0e-6);
    }
}

TEST_CASE(ui_facet_painter_texture_registry_controls_paint) {
    ScopedTestContext context;
    FacetPainter painter;
    REQUIRE(painter.initialize());
    CHECK(painter.valid());
    CHECK(painter.initialize()); // Idempotent once initialized.
    CHECK(painter.text_measurer().measure("body", 16.0f, "hello").size.x > 0.0f);
    CHECK(painter.text_measurer().line_height("body", 16.0f) > 0.0f);

    const ImTextureID tex_a = fake_texture_id(kTexAValue);
    const ImTextureID tex_b = fake_texture_id(kTexBValue);
    const auto paint_once = [&painter, tex_a, tex_b](u64 handle) {
        ImGui::NewFrame();
        facet::DrawList draw_list;
        draw_list.add_brush(facet::Rect(10.0f, 10.0f, 120.0f, 60.0f),
                            facet::Brush::textured(handle, Vec2(64.0f, 64.0f)));
        painter.paint(draw_list, 1.0f);
        PaintProbe probe;
        probe.uses_a = foreground_uses(tex_a);
        probe.uses_b = foreground_uses(tex_b);
        probe.elems = foreground_elem_count();
        ImGui::Render();
        return probe;
    };

    painter.register_texture(42, reinterpret_cast<void*>(kTexAValue));
    PaintProbe registered = paint_once(42);
    CHECK(registered.uses_a);
    CHECK(registered.elems > 0u);

    painter.register_texture(42, reinterpret_cast<void*>(kTexBValue)); // Overwrite.
    PaintProbe overwritten = paint_once(42);
    CHECK(overwritten.uses_b);
    CHECK(!overwritten.uses_a);

    painter.unregister_texture(42);
    PaintProbe unregistered = paint_once(42);
    CHECK(!unregistered.uses_b);
    CHECK(unregistered.elems > 0u); // Untextured fallback rect still paints.

    painter.unregister_texture(42); // Erasing twice is a no-op.
    painter.register_texture(7, reinterpret_cast<void*>(kTexAValue));
    painter.register_texture(9, reinterpret_cast<void*>(kTexBValue));
    painter.clear_textures();
    CHECK(!paint_once(7).uses_a);
    CHECK(!paint_once(9).uses_b);

    painter.register_texture(7, reinterpret_cast<void*>(kTexAValue));
    painter.unregister_texture(999); // Unknown id leaves other entries alone.
    CHECK(paint_once(7).uses_a);

    painter.shutdown();
    CHECK(!painter.valid());
    CHECK(paint_once(7).elems == 0u); // Invalid painter paints nothing.
    // Shutdown cleared the baked fonts, so measurement falls back again.
    CHECK_NEAR(painter.text_measurer().measure("body", 16.0f, "ii").size.x, 10.24, 1.0e-3);
}

TEST_CASE(ui_imgui_layer_uninitialized_state_and_guards) {
    ImGuiLayer layer;
    CHECK(!layer.initialized());
    CHECK(!layer.wants_keyboard());
    CHECK(!layer.wants_mouse());
    CHECK(layer.draw_data() == nullptr);
    CHECK(layer.font_name() == "default");

    CHECK_NEAR(layer.font_spec().size_px, 16.0, 1.0e-6);
    CHECK(layer.font_spec().primary_path.empty());
    CHECK(layer.font_spec().fallback_path.empty());
    CHECK(layer.font_spec().cjk_ranges);
    CHECK(layer.font_spec().vietnamese_ranges);

    FontSpec spec;
    spec.size_px = 20.0f;
    spec.primary_path = "primary.ttf";
    spec.fallback_path = "fallback.ttf";
    spec.cjk_ranges = false;
    spec.vietnamese_ranges = false;
    layer.set_font_spec(spec);
    CHECK_NEAR(layer.font_spec().size_px, 20.0, 1.0e-6);
    CHECK(layer.font_spec().primary_path == "primary.ttf");
    CHECK(layer.font_spec().fallback_path == "fallback.ttf");
    CHECK(!layer.font_spec().cjk_ranges);
    CHECK(!layer.font_spec().vietnamese_ranges);
    CHECK(layer.font_name() == "default"); // Nothing was built yet.

    platform::Event event;
    event.type = platform::EventType::KeyDown;
    layer.on_event(event);
    int dummy_native = 0;
    event.native = &dummy_native; // Guard precedes the SDL backend: never dereferenced.
    layer.on_event(event);
    CHECK(!layer.wants_keyboard());
    CHECK(!layer.wants_mouse());

    rhi::Texture texture;
    CHECK(layer.add_texture(texture) == 0); // Uninitialized guard returns no texture id.
    layer.remove_texture(0);
    layer.remove_texture(fake_texture_id(0xBAD0ull));

    layer.sync_display_size();
    layer.save_layout();
    layer.begin_frame();
    layer.end_frame();
    layer.set_frame_scale_override(1.5f);
    layer.set_frame_scale_override(0.0f);

    CHECK(!layer.initialized());
    CHECK(layer.draw_data() == nullptr);

    layer.shutdown();
    layer.shutdown(); // Idempotent before initialize.
    CHECK(!layer.initialized());
}

TEST_CASE(ui_editor_theme_rescales_from_saved_base) {
    ScopedTestContext context;

    apply_editor_theme(1.0f);
    ImGuiStyle& style = ImGui::GetStyle();
    CHECK_NEAR(style.WindowRounding, 4.0, 1.0e-4);
    CHECK_NEAR(style.WindowPadding.x, 8.0, 1.0e-4);
    CHECK_NEAR(style.WindowPadding.y, 8.0, 1.0e-4);
    CHECK_NEAR(style.FramePadding.x, 6.0, 1.0e-4);
    CHECK_NEAR(style.FramePadding.y, 3.0, 1.0e-4);
    CHECK_NEAR(style.ItemSpacing.x, 6.0, 1.0e-4);
    CHECK_NEAR(style.ItemSpacing.y, 4.0, 1.0e-4);
    CHECK_NEAR(style.WindowBorderSize, 1.0, 1.0e-4);
    CHECK_NEAR(style.FrameBorderSize, 0.0, 1.0e-6);
    CHECK_NEAR(style.FontScaleDpi, 1.0, 1.0e-4);
    CHECK_NEAR(style.Colors[ImGuiCol_WindowBg].x, 28.0 / 255.0, 1.0e-4);
    CHECK_NEAR(style.Colors[ImGuiCol_WindowBg].y, 30.0 / 255.0, 1.0e-4);
    CHECK_NEAR(style.Colors[ImGuiCol_WindowBg].z, 34.0 / 255.0, 1.0e-4);
    CHECK_NEAR(style.Colors[ImGuiCol_WindowBg].w, 1.0, 1.0e-4);
    CHECK_NEAR(style.Colors[ImGuiCol_Text].x, 222.0 / 255.0, 1.0e-4);

    apply_editor_theme(2.0f);
    CHECK_NEAR(style.WindowRounding, 8.0, 1.0e-4);
    CHECK_NEAR(style.WindowPadding.x, 16.0, 1.0e-4);
    CHECK_NEAR(style.ItemSpacing.x, 12.0, 1.0e-4);
    CHECK_NEAR(style.ItemSpacing.y, 8.0, 1.0e-4);
    CHECK_NEAR(style.FontScaleDpi, 2.0, 1.0e-4);
    CHECK_NEAR(style.Colors[ImGuiCol_WindowBg].x, 28.0 / 255.0, 1.0e-4); // Colours do not scale.

    // Rescaling starts from the saved base each time, so it never accumulates.
    apply_editor_theme(1.0f);
    CHECK_NEAR(style.WindowRounding, 4.0, 1.0e-4);
    CHECK_NEAR(style.WindowPadding.x, 8.0, 1.0e-4);
    apply_editor_theme(4.0f);
    CHECK_NEAR(style.WindowRounding, 16.0, 1.0e-4);
    apply_editor_theme(1.0f);
    CHECK_NEAR(style.WindowRounding, 4.0, 1.0e-4);

    // Scales below 0.5 are clamped.
    apply_editor_theme(0.1f);
    CHECK_NEAR(style.FontScaleDpi, 0.5, 1.0e-4);
    CHECK_NEAR(style.WindowRounding, 2.0, 1.0e-4);
    apply_editor_theme(0.0f);
    CHECK_NEAR(style.FontScaleDpi, 0.5, 1.0e-4);
    apply_editor_theme(-3.0f);
    CHECK_NEAR(style.FontScaleDpi, 0.5, 1.0e-4);

    apply_editor_theme(1.0f);
}

TEST_CASE(ui_renderer_flip_y_before_create_is_safe) {
    UiRenderer renderer;
    CHECK(!renderer.valid());
    CHECK(renderer.target() == nullptr);

    // flip_y_ has no getter and upload_params() no-ops without a buffer, so
    // the observable pre-create contract is that nothing becomes valid.
    renderer.set_flip_y(true);
    renderer.set_flip_y(false);
    renderer.set_flip_y(true);
    CHECK(!renderer.valid());
    CHECK(renderer.target() == nullptr);

    renderer.destroy();
    CHECK(!renderer.valid());
    renderer.set_flip_y(false);
    CHECK(!renderer.valid());
    CHECK(renderer.target() == nullptr);
}
