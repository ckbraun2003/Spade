// The sandbox's one UI theme and the helpers every panel is built from: the
// editor design's §13 "Look and feel" (EDT-021), after the user's direction of
// 2026-10-06 for a sleek, consolidated, Unity/Unreal-style UI.
//
// THE ONLY FILE IN sandbox/ THAT SETS STYLE. Colours, style variables and
// fonts are set here and nowhere else; tests/test_sandbox_ui_conventions.cpp
// scans for it. A panel is built from:
//   - section(): a collapsing header, instead of a boxed group or separator;
//   - begin_properties() / property_row() / end_properties(): aligned
//     label/value rows, the label in a fixed left column;
//   - list_row(): a selectable row, the accent marking the selection;
//   - status_text(): a refusal or a state, in the warning colour.
// The panels dock (build_layout()); the HUD is the one floating window.
//
// Needs an ImGui context; not part of spade_tests (it draws). It is compiled
// only into the window (gl_target_sink.cpp).

#pragma once

#include <algorithm>
#include <cstdarg>
#include <filesystem>
#include <initializer_list>
#include <string>
#include <string_view>
#include <system_error>

#include <imgui.h>
#include <imgui_internal.h>

#include "text_fit.hpp"

namespace spade::sandbox::ui {

// ---- the scales ----
inline constexpr float kBase = 4.0f;          // every gap is a multiple of this
inline constexpr float kFontPixels = 15.0f;   // one size for body text and headers
inline constexpr float kLabelWidth = 30.0f * kBase;  // the property label column

// ---- the panels, by window name (DockBuilder docks them by name) ----
inline constexpr const char* kHierarchy = "Hierarchy";
inline constexpr const char* kInspector = "Inspector";
inline constexpr const char* kDrone = "Drone";
inline constexpr const char* kToolbar = "Toolbar";
inline constexpr const char* kDockspace = "spade dockspace";  // its ID: the view is its central node
inline constexpr const char* kLibrary = "Library";

// ---- the fonts ----
inline constexpr std::string_view kFontRegular = "Inter-Regular.ttf";
inline constexpr std::string_view kFontSemiBold = "Inter-SemiBold.ttf";

struct Fonts {
    ImFont* body = nullptr;
    ImFont* heading = nullptr;
    std::string missing;  // what could not be loaded, for the announcement; empty when loaded
};

[[nodiscard]] inline Fonts& fonts() {
    static Fonts f;
    return f;
}

// Adds the UI font from `dir` to the current context's atlas. Call after
// CreateContext() and before the first frame. On failure records what is
// missing and leaves ImGui's built-in font, which the caller must announce
// (L6): never a silent fallback.
inline bool load_fonts(const std::filesystem::path& dir) {
    Fonts& f = fonts();
    const std::filesystem::path regular = dir / kFontRegular;
    const std::filesystem::path semibold = dir / kFontSemiBold;
    std::error_code ec;
    // Checked first: AddFontFromFileTTF() asserts on a missing file in a debug build.
    if (!std::filesystem::is_regular_file(regular, ec) || !std::filesystem::is_regular_file(semibold, ec)) {
        f.missing = "the UI font is missing from " + dir.string() + " (" + std::string(kFontRegular) + ", " +
                    std::string(kFontSemiBold) + "); rebuild spade_sandbox, which copies assets/fonts beside it";
        return false;
    }
    ImGuiIO& io = ImGui::GetIO();
    ImFontConfig config;
    config.OversampleH = 2;
    config.OversampleV = 1;
    f.body = io.Fonts->AddFontFromFileTTF(regular.string().c_str(), kFontPixels, &config);
    f.heading = io.Fonts->AddFontFromFileTTF(semibold.string().c_str(), kFontPixels, &config);
    if (f.body == nullptr || f.heading == nullptr) {
        f.missing = "the UI font in " + dir.string() + " could not be read; rebuild spade_sandbox";
        f.body = f.heading = nullptr;
        return false;
    }
    io.FontDefault = f.body;
    f.missing.clear();
    return true;
}

// ---- the palette: neutral greys, one accent, one warning ----
inline constexpr ImVec4 kAccent{0.29f, 0.56f, 0.89f, 1.00f};
inline constexpr ImVec4 kWarning{0.95f, 0.71f, 0.29f, 1.00f};

// The gizmo's axes in the colours every 3D tool gives them (x red, y green,
// z blue, the accent); the handle under the cursor or dragged in the warning
// colour, as Unity marks it.
[[nodiscard]] inline ImU32 axis_colour(int axis, bool hot) {
    // 3: an airflow region's box (editor_airflow.hpp's kRegionLine), a pale grey; 4: a contact shape's wireframe
    // (editor_shapes.hpp's kShapeLine), a cyan; 5: the selection's box (editor_selection_box.hpp's kSelectionLine), a warm yellow.
    static constexpr ImVec4 kAxes[6] = {{0.89f, 0.32f, 0.29f, 1.00f},
                                        {0.45f, 0.78f, 0.33f, 1.00f},
                                        kAccent,
                                        {0.80f, 0.82f, 0.86f, 0.85f},
                                        {0.30f, 0.82f, 0.88f, 0.95f},
                                        {0.98f, 0.86f, 0.42f, 0.95f}};
    return ImGui::ColorConvertFloat4ToU32(hot ? kWarning : kAxes[axis < 0 || axis > 5 ? 0 : axis]);
}

inline void apply_theme() {
    ImGuiStyle& s = ImGui::GetStyle();
    s = ImGuiStyle();
    ImGui::StyleColorsDark(&s);

    s.WindowPadding = ImVec2(2.0f * kBase, 2.0f * kBase);
    s.FramePadding = ImVec2(1.5f * kBase, kBase);
    s.ItemSpacing = ImVec2(2.0f * kBase, 1.5f * kBase);
    s.ItemInnerSpacing = ImVec2(1.5f * kBase, kBase);
    s.CellPadding = ImVec2(kBase, 0.75f * kBase);
    s.IndentSpacing = 3.0f * kBase;
    s.ScrollbarSize = 2.5f * kBase;
    s.GrabMinSize = 2.0f * kBase;

    s.WindowRounding = 0.0f;
    s.ChildRounding = 0.0f;
    s.FrameRounding = 3.0f;
    s.PopupRounding = 3.0f;
    s.ScrollbarRounding = 3.0f;
    s.GrabRounding = 3.0f;
    s.TabRounding = 3.0f;

    s.WindowBorderSize = 0.0f;
    s.ChildBorderSize = 0.0f;
    s.FrameBorderSize = 0.0f;
    s.PopupBorderSize = 1.0f;  // a popup floats over a panel and needs an edge
    s.TabBorderSize = 0.0f;
    s.TabBarBorderSize = 0.0f;
    s.TabBarOverlineSize = 0.0f;
    s.DockingSeparatorSize = 2.0f;

    s.WindowTitleAlign = ImVec2(0.0f, 0.5f);
    s.WindowMenuButtonPosition = ImGuiDir_None;

    ImVec4* c = s.Colors;
    const ImVec4 bg{0.125f, 0.130f, 0.140f, 1.00f};
    const ImVec4 bg_dark{0.100f, 0.104f, 0.112f, 1.00f};
    const ImVec4 frame{0.175f, 0.180f, 0.195f, 1.00f};
    const ImVec4 frame_hover{0.215f, 0.222f, 0.240f, 1.00f};
    const ImVec4 frame_active{0.245f, 0.253f, 0.273f, 1.00f};
    const ImVec4 line{0.200f, 0.206f, 0.222f, 1.00f};
    const ImVec4 accent_soft{kAccent.x, kAccent.y, kAccent.z, 0.35f};

    c[ImGuiCol_Text] = ImVec4(0.870f, 0.875f, 0.890f, 1.00f);
    c[ImGuiCol_TextDisabled] = ImVec4(0.520f, 0.530f, 0.560f, 1.00f);
    c[ImGuiCol_WindowBg] = bg;
    c[ImGuiCol_ChildBg] = ImVec4(0.0f, 0.0f, 0.0f, 0.0f);
    c[ImGuiCol_PopupBg] = bg_dark;
    c[ImGuiCol_Border] = line;
    c[ImGuiCol_BorderShadow] = ImVec4(0.0f, 0.0f, 0.0f, 0.0f);
    c[ImGuiCol_FrameBg] = frame;
    c[ImGuiCol_FrameBgHovered] = frame_hover;
    c[ImGuiCol_FrameBgActive] = frame_active;
    c[ImGuiCol_TitleBg] = bg_dark;
    c[ImGuiCol_TitleBgActive] = bg_dark;
    c[ImGuiCol_TitleBgCollapsed] = bg_dark;
    c[ImGuiCol_MenuBarBg] = bg_dark;
    c[ImGuiCol_ScrollbarBg] = ImVec4(0.0f, 0.0f, 0.0f, 0.0f);
    c[ImGuiCol_ScrollbarGrab] = frame_hover;
    c[ImGuiCol_ScrollbarGrabHovered] = frame_active;
    c[ImGuiCol_ScrollbarGrabActive] = kAccent;
    c[ImGuiCol_CheckMark] = kAccent;
    c[ImGuiCol_SliderGrab] = ImVec4(0.420f, 0.430f, 0.460f, 1.00f);
    c[ImGuiCol_SliderGrabActive] = kAccent;
    c[ImGuiCol_Button] = frame;
    c[ImGuiCol_ButtonHovered] = frame_hover;
    c[ImGuiCol_ButtonActive] = accent_soft;
    // Header* paints collapsing headers AND selected rows; the headers stay
    // neutral here and list_row() lends the accent to a selection.
    c[ImGuiCol_Header] = ImVec4(0.155f, 0.160f, 0.172f, 1.00f);
    c[ImGuiCol_HeaderHovered] = frame_hover;
    c[ImGuiCol_HeaderActive] = frame_active;
    c[ImGuiCol_Separator] = line;
    c[ImGuiCol_SeparatorHovered] = accent_soft;
    c[ImGuiCol_SeparatorActive] = kAccent;
    c[ImGuiCol_ResizeGrip] = ImVec4(0.0f, 0.0f, 0.0f, 0.0f);
    c[ImGuiCol_ResizeGripHovered] = accent_soft;
    c[ImGuiCol_ResizeGripActive] = kAccent;
    c[ImGuiCol_Tab] = bg_dark;
    c[ImGuiCol_TabHovered] = frame_hover;
    c[ImGuiCol_TabSelected] = bg;
    c[ImGuiCol_TabSelectedOverline] = kAccent;
    c[ImGuiCol_TabDimmed] = bg_dark;
    c[ImGuiCol_TabDimmedSelected] = bg;
    c[ImGuiCol_TabDimmedSelectedOverline] = ImVec4(0.0f, 0.0f, 0.0f, 0.0f);
    c[ImGuiCol_DockingPreview] = accent_soft;
    c[ImGuiCol_DockingEmptyBg] = ImVec4(0.0f, 0.0f, 0.0f, 0.0f);
    c[ImGuiCol_TableHeaderBg] = bg_dark;
    c[ImGuiCol_TableBorderStrong] = line;
    c[ImGuiCol_TableBorderLight] = line;
    c[ImGuiCol_TableRowBg] = ImVec4(0.0f, 0.0f, 0.0f, 0.0f);
    c[ImGuiCol_TableRowBgAlt] = ImVec4(0.0f, 0.0f, 0.0f, 0.0f);
    c[ImGuiCol_TextSelectedBg] = accent_soft;
    c[ImGuiCol_NavCursor] = kAccent;
}

// ---- building panels ----

// A collapsing section, its title in the semibold face. `open` sets only the
// first-seen state: common sections open, advanced ones folded (§13).
inline bool section(const char* label, bool open) {
    if (fonts().heading != nullptr) ImGui::PushFont(fonts().heading);
    const bool shown = ImGui::CollapsingHeader(label, open ? ImGuiTreeNodeFlags_DefaultOpen : ImGuiTreeNodeFlags_None);
    if (fonts().heading != nullptr) ImGui::PopFont();
    return shown;
}

// The selection's name at the top of the inspector, in the semibold face.
inline void title(const char* text) {
    if (fonts().heading != nullptr) ImGui::PushFont(fonts().heading);
    ImGui::TextUnformatted(text);
    if (fonts().heading != nullptr) ImGui::PopFont();
}

// Two columns, no borders: the label column fixed, the value column the rest.
// The HUD's short labels take kHudLabelWidth.
inline constexpr float kHudLabelWidth = 16.0f * kBase;

inline bool begin_properties(const char* id, float label_width = kLabelWidth) {
    if (!ImGui::BeginTable(id, 2, ImGuiTableFlags_SizingStretchProp)) return false;
    ImGui::TableSetupColumn("label", ImGuiTableColumnFlags_WidthFixed, label_width);
    ImGui::TableSetupColumn("value", ImGuiTableColumnFlags_WidthStretch);
    return true;
}

inline void end_properties() { ImGui::EndTable(); }

// Graded rows (INT-14): the label, its grade in a fixed column so a long
// value never pushes it out of view, then the value. Ended by end_properties().
inline constexpr float kGradeWidth = 20.0f * kBase;

inline bool begin_graded_properties(const char* id) {
    if (!ImGui::BeginTable(id, 3, ImGuiTableFlags_SizingStretchProp)) return false;
    ImGui::TableSetupColumn("label", ImGuiTableColumnFlags_WidthFixed, kLabelWidth);
    ImGui::TableSetupColumn("grade", ImGuiTableColumnFlags_WidthFixed, kGradeWidth);
    ImGui::TableSetupColumn("value", ImGuiTableColumnFlags_WidthStretch);
    return true;
}

// A table cell's text, placed as ImGui::Text places it but ended with an
// ellipsis at the cell's right edge, or the panel's when that comes first,
// so it never runs past its panel (the lead, 2026-10-22, after the part
// inspector's values ran off it). Every property table's cell text goes
// through here (UiConventions). Dim for a label or a grade, warning for an
// assumed one. The caller shows the whole text on hover when it matters.
// `max_width` ends it sooner, for text that must leave room after it on a
// line (the toolbar's band and legend).
enum class Tone { normal, dim, warning };

inline void cell_text(std::string_view text, Tone tone = Tone::normal, float max_width = FLT_MAX) {
    ImGuiWindow* window = ImGui::GetCurrentWindow();
    if (window->SkipItems) return;
    const char* begin = text.data();
    const char* end = text.data() + text.size();
    const ImVec2 size = ImGui::CalcTextSize(begin, end);
    const ImVec2 at(window->DC.CursorPos.x, window->DC.CursorPos.y + window->DC.CurrLineTextBaseOffset);
    const float right = std::min(window->DC.CursorPos.x + std::max(std::min(ImGui::GetContentRegionAvail().x, max_width), 0.0f),
                                 window->InnerClipRect.Max.x);
    const float width = std::max(std::min(size.x, right - at.x), 0.0f);
    const ImRect box(at, ImVec2(at.x + width, at.y + size.y));
    ImGui::ItemSize(ImVec2(width, size.y), 0.0f);
    if (!ImGui::ItemAdd(box, 0)) return;
    if (tone != Tone::normal) {
        ImGui::PushStyleColor(ImGuiCol_Text, tone == Tone::warning ? kWarning
                                                                     : ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
    }
    ImGui::RenderTextEllipsis(window->DrawList, at, ImVec2(right, at.y + size.y), right, right, begin, end, &size);
    if (tone != Tone::normal) ImGui::PopStyleColor();
}

// cell_text(), cut from the LEFT instead (text_fit.hpp's left_cut()): ImGui's
// ellipsis first, then the longest tail that fits, for a field path whose
// end tells rows apart ("...0].hub.position.x"; the lead, 2026-10-26). The
// caller shows the whole on hover.
inline void cell_path(std::string_view text, Tone tone = Tone::normal) {
    ImGuiWindow* window = ImGui::GetCurrentWindow();
    if (window->SkipItems) return;
    const ImVec2 at(window->DC.CursorPos.x, window->DC.CursorPos.y + window->DC.CurrLineTextBaseOffset);
    const float right =
        std::min(window->DC.CursorPos.x + std::max(ImGui::GetContentRegionAvail().x, 0.0f), window->InnerClipRect.Max.x);
    ImFont* font = ImGui::GetFont();
    const float scale = ImGui::GetFontSize() / font->FontSize;
    const float ellipsis = font->EllipsisWidth * scale;
    const auto measure = [](std::string_view s) { return ImGui::CalcTextSize(s.data(), s.data() + s.size()).x; };
    const std::size_t cut = left_cut(text, std::max(right - at.x, 0.0f), ellipsis, measure);
    const std::string_view tail = text.substr(cut);
    const float tail_at = at.x + (cut > 0 ? ellipsis : 0.0f);
    const ImVec2 size(std::min(tail_at - at.x + measure(tail), std::max(right - at.x, 0.0f)), ImGui::GetTextLineHeight());
    ImGui::ItemSize(size, 0.0f);
    if (!ImGui::ItemAdd(ImRect(at, ImVec2(at.x + size.x, at.y + size.y)), 0)) return;
    if (tone != Tone::normal) {
        ImGui::PushStyleColor(ImGuiCol_Text, tone == Tone::warning ? kWarning
                                                                     : ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
    }
    if (cut > 0) {
        ImVec2 dot = at;
        for (int i = 0; i < font->EllipsisCharCount; ++i, dot.x += font->EllipsisCharStep * scale) {
            font->RenderChar(window->DrawList, ImGui::GetFontSize(), dot, ImGui::GetColorU32(ImGuiCol_Text),
                             font->EllipsisChar);
        }
    }
    ImGui::RenderTextClipped(ImVec2(tail_at, at.y), ImVec2(right, at.y + size.y), tail.data(), tail.data() + tail.size(),
                             nullptr, ImVec2(0.0f, 0.0f));
    if (tone != Tone::normal) ImGui::PopStyleColor();
}

// A caption drawn into `draw` at `at`, ended with cell_text()'s ellipsis at
// `width` (a library tile's name under its image; the lead, 2026-10-22). Dim
// for an item that isn't placed. The caller shows the whole of it on hover.
inline void caption(ImDrawList* draw, ImVec2 at, float width, std::string_view text, bool dim) {
    const float right = at.x + std::max(width, 0.0f);
    if (dim) ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
    ImGui::RenderTextEllipsis(draw, at, ImVec2(right, at.y + ImGui::GetTextLineHeight()), right, right, text.data(),
                              text.data() + text.size(), nullptr);
    if (dim) ImGui::PopStyleColor();
}

// Starts a row: the label on the left, then the next widget fills the value
// column. Give that widget a hidden label ("##wind").
inline void property_row(const char* label) {
    ImGui::TableNextRow();
    ImGui::TableSetColumnIndex(0);
    ImGui::AlignTextToFramePadding();
    cell_text(label, Tone::dim);
    ImGui::TableSetColumnIndex(1);
    ImGui::SetNextItemWidth(-FLT_MIN);
}

// A read-only row: the label, then formatted text, elided as cell_text().
inline void value_row(const char* label, const char* format, ...) IM_FMTARGS(2);
inline void value_row(const char* label, const char* format, ...) {
    property_row(label);
    char text[512];
    va_list args;
    va_start(args, format);
    ImFormatStringV(text, sizeof text, format, args);
    va_end(args);
    cell_text(text);
}

// A list row; a selected row takes the accent.
inline bool list_row(const char* label, bool selected) {
    if (selected) {
        ImGui::PushStyleColor(ImGuiCol_Header, ImVec4(kAccent.x, kAccent.y, kAccent.z, 0.45f));
        ImGui::PushStyleColor(ImGuiCol_HeaderHovered, ImVec4(kAccent.x, kAccent.y, kAccent.z, 0.55f));
    }
    const bool clicked = ImGui::Selectable(label, selected);
    if (selected) ImGui::PopStyleColor(2);
    return clicked;
}

// A refusal or a state the user must see (INT-2), wrapped, in the warning colour.
inline void status_text(std::string_view text) {
    ImGui::PushStyleColor(ImGuiCol_Text, kWarning);
    ImGui::PushTextWrapPos(0.0f);
    ImGui::TextUnformatted(text.data(), text.data() + text.size());
    ImGui::PopTextWrapPos();
    ImGui::PopStyleColor();
}

// A value's grade (INT-14): an assumed one in the warning colour, so it is
// never shown as measured; any other dimmed.
inline void grade_text(std::string_view text, bool assumed) { cell_text(text, assumed ? Tone::warning : Tone::dim); }

// Vertical room between groups, instead of a separator.
inline void gap() { ImGui::Dummy(ImVec2(0.0f, kBase)); }

// The separator between items on one line: a middle dot, spelled in UTF-8
// bytes because the sources are not compiled as UTF-8.
inline constexpr const char* kDot = "  \xC2\xB7  ";

[[nodiscard]] inline std::string joined(std::initializer_list<std::string_view> items) {
    std::string out;
    for (const std::string_view item : items) {
        if (!out.empty()) out += kDot;
        out += item;
    }
    return out;
}

// ---- the docked layout ----

enum class Layout { none, drone, editor };

// The default layout for the scene on screen: the drone's panel on the right.
// The editor's is §13's: the toolbar along the top, the hierarchy and the
// inspector full height at the sides, and the library under the viewport.
// The centre is the viewport, which lets the scene show and take input through.
inline void build_layout(ImGuiID dockspace, Layout layout) {
    const ImGuiViewport* viewport = ImGui::GetMainViewport();
    ImGui::DockBuilderRemoveNode(dockspace);
    // Two enums (one private), so combined as ints: mixing enum types in a
    // bitwise operation is deprecated in C++20, and gcc refuses it.
    ImGuiDockNodeFlags flags = ImGuiDockNodeFlags_DockSpace;
    flags |= ImGuiDockNodeFlags_PassthruCentralNode;
    ImGui::DockBuilderAddNode(dockspace, flags);
    ImGui::DockBuilderSetNodeSize(dockspace, viewport->WorkSize);
    ImGuiID centre = dockspace;
    if (layout == Layout::drone) {
        const ImGuiID right = ImGui::DockBuilderSplitNode(centre, ImGuiDir_Right, 0.30f, nullptr, &centre);
        ImGui::DockBuilderDockWindow(kDrone, right);
    } else if (layout == Layout::editor) {
        // A toolbar one row high, with no tab: it is a bar, not a panel.
        const float bar = (kFontPixels + 4.0f * kBase) / std::max(viewport->WorkSize.y, 1.0f);
        const ImGuiID top = ImGui::DockBuilderSplitNode(centre, ImGuiDir_Up, bar, nullptr, &centre);
        const ImGuiID left = ImGui::DockBuilderSplitNode(centre, ImGuiDir_Left, 0.18f, nullptr, &centre);
        const ImGuiID right = ImGui::DockBuilderSplitNode(centre, ImGuiDir_Right, 0.30f, nullptr, &centre);
        // The library's strip: a category, a 96-pixel tile and its name (N14b).
        const ImGuiID bottom = ImGui::DockBuilderSplitNode(centre, ImGuiDir_Down, 0.30f, nullptr, &centre);
        if (ImGuiDockNode* node = ImGui::DockBuilderGetNode(top)) {
            ImGuiDockNodeFlags bar_flags = node->LocalFlags;
            bar_flags |= ImGuiDockNodeFlags_NoTabBar;
            bar_flags |= ImGuiDockNodeFlags_NoResize;
            node->LocalFlags = bar_flags;
        }
        ImGui::DockBuilderDockWindow(kToolbar, top);
        ImGui::DockBuilderDockWindow(kHierarchy, left);
        ImGui::DockBuilderDockWindow(kInspector, right);
        ImGui::DockBuilderDockWindow(kLibrary, bottom);
    }
    ImGui::DockBuilderFinish(dockspace);
}

// The viewport: the dockspace's central node, or the whole work area.
inline void viewport_rect(ImGuiID dockspace, ImVec2& pos, ImVec2& size) {
    if (const ImGuiDockNode* centre = ImGui::DockBuilderGetCentralNode(dockspace)) {
        pos = centre->Pos;
        size = centre->Size;
        return;
    }
    const ImGuiViewport* viewport = ImGui::GetMainViewport();
    pos = viewport->WorkPos;
    size = viewport->WorkSize;
}

// The panels' window flags: docked, no collapse arrow.
inline constexpr ImGuiWindowFlags kPanelFlags = ImGuiWindowFlags_NoCollapse;

// The HUD: the one floating window, translucent, out of the way.
inline constexpr ImGuiWindowFlags kHudFlags = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_AlwaysAutoResize |
                                              ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing |
                                              ImGuiWindowFlags_NoNav | ImGuiWindowFlags_NoDocking |
                                              ImGuiWindowFlags_NoMove;
inline constexpr float kHudAlpha = 0.72f;

}  // namespace spade::sandbox::ui
