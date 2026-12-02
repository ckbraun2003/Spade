// The editor's docked panels (editor spec §13; plan Task 10). See the header.
//
// Every panel is flat: sections fold, properties are aligned rows, lists are
// rows on the panel (§13, checked by test_sandbox_ui_conventions.cpp). Style
// lives in ui_theme.hpp alone.

#include "editor_panels_ui.hpp"

#if SPADE_SANDBOX_HAS_GL

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include "drone_sim.hpp"
#include "editor_library.hpp"
#include "editor_display.hpp"
#include "editor_model_params.hpp"
#include "editor_airflow.hpp"
#include "editor_panels.hpp"
#include "editor_shown_file.hpp"
#include "ui_theme.hpp"

namespace spade::sandbox {

namespace {

namespace ed = editor;
using Element = vehicles::ModelIssue::Element;

constexpr float kRadToDeg = 57.2957795f;

// ---- widgets that report once, on release (INT-2) -------------------------
//
// While a widget is held, the panel shows its own copy of the value, so a
// drag moves smoothly even though the document has not changed yet; the edit
// is queued once, when the widget is let go.
struct Held {
    ImGuiID id = 0;
    float v[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    uint32_t u = 0;
    std::string text;
};

Held& held() {
    static Held h;
    return h;
}

bool drag_floats(const char* id, const float* current, int n, float speed, float* out, const char* format = "%.3f") {
    Held& h = held();
    const ImGuiID key = ImGui::GetID(id);
    // Shown as it prints: a value that rounds to zero shows as 0, never -0.
    const int decimals = ed::decimals_of(format);
    float v[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    for (int i = 0; i < n; ++i) v[i] = h.id == key ? h.v[i] : ed::shown(current[i], decimals);
    ImGui::SetNextItemWidth(-FLT_MIN);
    ImGui::DragScalarN(id, ImGuiDataType_Float, v, n, speed, nullptr, nullptr, format);
    if (ImGui::IsItemActive()) {
        h.id = key;
        std::copy(v, v + n, h.v);
    }
    const bool done = ImGui::IsItemDeactivatedAfterEdit();
    if (done) std::copy(v, v + n, out);
    if (!ImGui::IsItemActive() && h.id == key) h.id = 0;
    return done;
}

bool drag_u32(const char* id, uint32_t current, uint32_t& out) {
    Held& h = held();
    const ImGuiID key = ImGui::GetID(id);
    uint32_t v = h.id == key ? h.u : current;
    ImGui::SetNextItemWidth(-FLT_MIN);
    ImGui::DragScalar(id, ImGuiDataType_U32, &v, 0.2f);
    if (ImGui::IsItemActive()) {
        h.id = key;
        h.u = v;
    }
    const bool done = ImGui::IsItemDeactivatedAfterEdit();
    if (done) out = v;
    if (!ImGui::IsItemActive() && h.id == key) h.id = 0;
    return done;
}

bool edit_text(const char* id, const std::string& current, std::string& out) {
    Held& h = held();
    const ImGuiID key = ImGui::GetID(id);
    char buf[256] = {};
    const std::string& shown = h.id == key ? h.text : current;
    std::snprintf(buf, sizeof buf, "%s", shown.c_str());
    ImGui::SetNextItemWidth(-FLT_MIN);
    ImGui::InputText(id, buf, sizeof buf);
    if (ImGui::IsItemActive()) {
        h.id = key;
        h.text = buf;
    }
    const bool done = ImGui::IsItemDeactivatedAfterEdit();
    if (done) out = buf;
    if (!ImGui::IsItemActive() && h.id == key) h.id = 0;
    return done;
}

// Yaw, pitch and roll in degrees, in the drone readouts' order (Y, Z, X).
bool drag_attitude(const char* id, const glm::quat& current, glm::quat& out) {
    const AttitudeTarget a = attitude_from_quat(current);
    const float deg[3] = {a.yaw * kRadToDeg, a.pitch * kRadToDeg, a.roll * kRadToDeg};
    float next[3];
    if (!drag_floats(id, deg, 3, 0.5f, next, "%.1f")) return false;
    out = attitude_quat(AttitudeTarget{next[0] / kRadToDeg, next[1] / kRadToDeg, next[2] / kRadToDeg});
    return true;
}

bool vec3_row(const char* label, const char* id, const glm::vec3& current, float speed, glm::vec3& out,
              const char* format = "%.3f") {
    ui::property_row(label);
    float next[3];
    if (!drag_floats(id, &current.x, 3, speed, next, format)) return false;
    out = glm::vec3(next[0], next[1], next[2]);
    return true;
}

bool float_row(const char* label, const char* id, float current, float speed, float& out, const char* format = "%.3f") {
    ui::property_row(label);
    return drag_floats(id, &current, 1, speed, &out, format);
}

// A colour as three channels and a swatch, held like a drag. No picker popup:
// its edits would not arrive as one release.
bool colour_row(const char* label, const char* id, const glm::vec3& current, glm::vec3& out) {
    ui::property_row(label);
    Held& h = held();
    const ImGuiID key = ImGui::GetID(id);
    float c[3] = {current.r, current.g, current.b};
    if (h.id == key) std::copy(h.v, h.v + 3, c);
    ImGui::ColorEdit3(id, c, ImGuiColorEditFlags_Float | ImGuiColorEditFlags_NoPicker);
    if (ImGui::IsItemActive()) {
        h.id = key;
        std::copy(c, c + 3, h.v);
    }
    const bool done = ImGui::IsItemDeactivatedAfterEdit();
    if (done) out = glm::vec3(c[0], c[1], c[2]);
    if (!ImGui::IsItemActive() && h.id == key) h.id = 0;
    return done;
}

// ---- the toolbar ------------------------------------------------------------

void toolbar(ed::EditorPanels& p) {
    if (!ImGui::Begin(ui::kToolbar, nullptr, ui::kPanelFlags | ImGuiWindowFlags_NoScrollbar)) {
        ImGui::End();
        return;
    }
    const auto press = [&p](const char* label, ed::Command c, bool enabled = true) {
        ImGui::BeginDisabled(!enabled);
        if (ImGui::Button(label)) p.commands.push_back(c);
        ImGui::EndDisabled();
        ImGui::SameLine();
    };
    press(p.running ? "Stop" : "Run", p.running ? ed::Command::stop : ed::Command::run);
    press("Run air", ed::Command::run_air, !p.running);
    press(p.paused ? "Resume" : "Pause", p.paused ? ed::Command::resume : ed::Command::pause, p.running && !p.air);
    press("Step", ed::Command::step, p.running && !p.air);
    // The bar keeps to one line with Save, File and the scene's name on it
    // (the lead, 2026-10-27): Run air's band sheds the run's kind first when
    // short (band_shown()), then is elided at its end, never below its speed
    // and its backend's name (band_floor()), whole on hover. The
    // flow layers' legends are in the view's corner (flow_legend()). The
    // middle (Undo through the base's legend) is last frame's width.
    static float middle = 0.0f;
    const ImGuiStyle& style = ImGui::GetStyle();
    const auto button_width = [&style](const char* label) { return ImGui::CalcTextSize(label).x + 2.0f * style.FramePadding.x; };
    const float trailing = 4.0f * ui::kBase + button_width("Save") + style.ItemSpacing.x + button_width("File") +
                           style.ItemSpacing.x + button_width("Help") + 6.0f * ui::kBase + ImGui::CalcTextSize(p.title.c_str()).x;
    ImGui::AlignTextToFramePadding();
    if (p.air_band.empty()) {
        ImGui::TextDisabled("tick %llu", static_cast<unsigned long long>(p.tick));
    } else {
        const std::string floor = ed::band_floor(p.air_band);
        const float least = ImGui::CalcTextSize(floor.c_str()).x + ImGui::CalcTextSize("...").x;
        const float room = ImGui::GetContentRegionAvail().x - 6.0f * ui::kBase - middle - trailing;
        const std::string shown = ed::band_shown(p.air_band, room, [](std::string_view t) {
            return ImGui::CalcTextSize(t.data(), t.data() + t.size()).x;
        });
        ui::cell_text(shown, ui::Tone::dim, std::max(room, least));
        if (ImGui::BeginItemTooltip()) {
            ImGui::TextUnformatted(p.air_band.c_str());
            ImGui::EndTooltip();
        }
    }
    ImGui::SameLine(0.0f, 6.0f * ui::kBase);
    const float middle_from = ImGui::GetCursorPosX();
    press("Undo", ed::Command::undo, p.can_undo);
    press("Redo", ed::Command::redo, p.can_redo);
    ImGui::SameLine(0.0f, 4.0f * ui::kBase);
    // The gizmo: its tool (W, E, R) and snapping (Ctrl flips it while held).
    if (ImGui::RadioButton("Move", p.tool == ed::GizmoTool::move)) p.tool = ed::GizmoTool::move;
    ImGui::SameLine();
    if (ImGui::RadioButton("Rotate", p.tool == ed::GizmoTool::rotate)) p.tool = ed::GizmoTool::rotate;
    ImGui::SameLine();
    if (ImGui::RadioButton("Scale", p.tool == ed::GizmoTool::scale)) p.tool = ed::GizmoTool::scale;
    ImGui::SameLine();
    ImGui::Checkbox("Snap", &p.snap);
    ImGui::SameLine();
    // The input mode (BLD-401/406): the button names the mode the keys are in and switches it; the key is the keymap's.
    const std::string mode_label = "Mode: " + p.input_mode;
    p.drawn.mode_button = mode_label;
    if (ImGui::Button(mode_label.c_str())) p.mode_toggle = true;
    if (ImGui::BeginItemTooltip()) {
        ImGui::TextUnformatted(p.mode_key.empty() ? "Switches between World (build) and Scene (fly)"
                                                  : ("Switches between World (build) and Scene (fly): " + p.mode_key).c_str());
        ImGui::EndTooltip();
    }
    ImGui::SameLine(0.0f, 4.0f * ui::kBase);
    // The view's mode (N19): every base, a kind this view can't draw shown
    // disabled with supports()' reason beside it, never drawn blank.
    {
        const char* shown = "shaded";
        for (const ed::ModeEntry& m : p.modes) {
            if (m.current) shown = m.name.c_str();
        }
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted("View");
        ImGui::SameLine();
        ImGui::SetNextItemWidth(ImGui::CalcTextSize("wireframe").x + 2.0f * ImGui::GetFrameHeight());
        if (ImGui::BeginCombo("##view", shown)) {
            for (const ed::ModeEntry& m : p.modes) {
                ImGui::BeginDisabled(!m.drawable);
                if (ImGui::Selectable(m.name.c_str(), m.current)) p.mode_request = m.base;
                ImGui::EndDisabled();
                if (!m.drawable) {
                    ImGui::SameLine();
                    ImGui::TextDisabled("%s", m.why_not.c_str());
                }
            }
            ImGui::EndCombo();
        }
        ImGui::SameLine();
        if (!p.view_note.empty()) {
            ImGui::TextDisabled("%s", p.view_note.c_str());
            ImGui::SameLine();
        }
        // The base's legend: a depth view's range, the normals' key, each
        // segmentation label's colour (in a tooltip, so the toolbar stays one
        // line; a clash is named on the line itself).
        const render::BaseLegend& legend = p.base_legend;
        if (legend.base == render::ViewBase::depth) {
            ImGui::TextDisabled("%s %.1f to %.1f %s", legend.quantity.c_str(), static_cast<double>(legend.range.min),
                                static_cast<double>(legend.range.max), legend.unit.c_str());
            ImGui::SameLine();
        } else if (legend.base == render::ViewBase::segmentation) {
            const render::SegmentLegend& seg = legend.segments;
            ImGui::TextDisabled("%s: %zu labels, %u unlabelled", legend.quantity.c_str(), seg.entries.size(),
                                seg.unlabelled_items);
            if (ImGui::BeginItemTooltip()) {
                ImGui::TextUnformatted(legend.key.c_str());
                for (const render::SegmentEntry& e : seg.entries) {
                    const ImVec4 c(e.colour[0] / 255.0f, e.colour[1] / 255.0f, e.colour[2] / 255.0f, 1.0f);
                    ImGui::ColorButton(e.name.c_str(), c, ImGuiColorEditFlags_NoTooltip, ImVec2(ui::kBase, ui::kBase));
                    ImGui::SameLine();
                    ImGui::TextUnformatted(e.name.c_str());
                }
                ImGui::EndTooltip();
            }
            ImGui::SameLine();
            for (const render::SegmentClash& c : seg.clashes) {
                ImGui::TextDisabled("'%s' and '%s' look alike", c.a.c_str(), c.b.c_str());
                ImGui::SameLine();
            }
        } else if (!legend.key.empty()) {
            ImGui::TextDisabled("%s: %s", legend.quantity.c_str(), legend.key.c_str());
            ImGui::SameLine();
        }
        middle = ImGui::GetCursorPosX() - middle_from;
    }
    ImGui::SameLine(0.0f, 4.0f * ui::kBase);
    press("Save", ed::Command::save);
    // The live smoke opens and closes the menu by request, as a click would.
    const bool open_request = p.file_menu.has_value() && *p.file_menu;
    const bool close_request = p.file_menu.has_value() && !*p.file_menu;
    p.file_menu.reset();
    if (ImGui::Button("File") || open_request) ImGui::OpenPopup("file");
    if (ImGui::BeginPopup("file")) {
        if (close_request) ImGui::CloseCurrentPopup();
        // The scene picker (SL13): the built-in scenes, then the saved ones.
        if (!p.sources.empty()) {
            ImGui::TextDisabled("Scenes");
            for (std::size_t i = 0; i < p.sources.size(); ++i) {
                const ed::SceneSource& source = p.sources[i];
                ImGui::PushID(static_cast<int>(i));
                const std::string label =
                    source.name + (source.kind == ed::SceneSource::Kind::saved ? "  (saved)" : "");
                if (ImGui::Selectable(label.c_str())) {
                    p.path = source.file.string();
                    p.commands.push_back(ed::Command::open);
                }
                ImGui::PopID();
            }
            ui::gap();
        }
        ImGui::TextDisabled("Scene file");
        p.drawn.scene_file_field = true;
        std::string path = p.path;
        if (edit_text("##path", p.path, path)) p.path = path;
        if (ImGui::Button("Open")) {
            p.commands.push_back(ed::Command::open);
            ImGui::CloseCurrentPopup();
        }
        ImGui::SameLine();
        if (ImGui::Button("Save As")) {
            p.commands.push_back(ed::Command::save_as);
            ImGui::CloseCurrentPopup();
        }
        ImGui::EndPopup();
    }
    // Help (L73a): the User Guide in the browser, and About. A button with a popup, as File is: the toolbar has no
    // menu bar.
    ImGui::SameLine();
    if (ImGui::Button("Help")) ImGui::OpenPopup("help");
    bool open_about = std::exchange(p.about_request, false);
    if (ImGui::BeginPopup("help")) {
        if (ImGui::Selectable("User Guide")) p.user_guide_request = true;
        if (ImGui::Selectable("About Spade Editor")) open_about = true;
        ImGui::EndPopup();
    }
    if (open_about) ImGui::OpenPopup("About Spade Editor");
    if (ImGui::BeginPopupModal("About Spade Editor", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        ImGui::TextUnformatted(p.about.c_str());
        ui::gap();
        if (std::exchange(p.about_dismiss, false)) ImGui::CloseCurrentPopup();
        if (ImGui::Button("Close")) ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
    }
    // Esc or the window's close button with unsaved changes (L73a): ask first. Only the interactive editor window
    // sets close_prompt; the tour and the automated runs never do.
    if (!p.close_prompt.empty()) ImGui::OpenPopup("Unsaved changes");
    if (ImGui::BeginPopupModal("Unsaved changes", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        if (p.close_prompt.empty()) ImGui::CloseCurrentPopup();  // answered, or Esc again
        ImGui::Text("Save changes to %s?", p.close_prompt.c_str());
        ui::gap();
        if (ImGui::Button("Save")) p.close_choice = ed::CloseChoice::save;
        ImGui::SameLine();
        if (ImGui::Button("Don't Save")) p.close_choice = ed::CloseChoice::discard;
        ImGui::SameLine();
        if (ImGui::Button("Cancel")) p.close_choice = ed::CloseChoice::cancel;
        ImGui::EndPopup();
    }
    ImGui::SameLine(0.0f, 6.0f * ui::kBase);
    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted(p.title.c_str());
    ImGui::End();
}

// ---- the hierarchy ----------------------------------------------------------

void hierarchy(ed::EditorPanels& p) {
    if (!ImGui::Begin(ui::kHierarchy, nullptr, ui::kPanelFlags)) {
        ImGui::End();
        return;
    }
    for (std::size_t i = 0; i < p.hierarchy.size(); ++i) {
        const ed::HierarchyRow& row = p.hierarchy[i];
        ImGui::PushID(static_cast<int>(i));
        // The scene and the world are headings of a kind: their settings, not objects.
        const std::string label = row.target.kind == ed::Selection::Kind::scene   ? "Scene  " + row.label
                                  : row.target.kind == ed::Selection::Kind::world ? "World  " + row.label
                                                                                  : "    " + row.label;
        if (ui::list_row(label.c_str(), p.selection == row.target)) p.selection = row.target;
        ImGui::PopID();
    }
    ImGui::End();
}

// ---- the inspector ----------------------------------------------------------

// Which of a part's rows to draw: the common ones, or the model's Advanced
// fold (its internals, and its principal axes as a raw quaternion).
enum class Rows { common, advanced };

void model_param_rows(ed::EditorPanels& p, const std::string& vehicle, const vehicles::ModelType& m, Element element,
                      std::size_t index, Rows rows) {
    for (const ed::ModelParam& param : ed::model_params()) {
        if (param.element != element) continue;
        const ed::ParamDisplay display = ed::param_display(element, param.field);
        // An orientation reads as angles; the model's own also as a raw
        // quaternion, in Advanced, for whoever needs the exact numbers.
        const bool raw_quaternion =
            rows == Rows::advanced && param.kind == ed::ParamKind::quat && element == Element::model;
        if (rows == Rows::common && display.advanced) continue;
        if (rows == Rows::advanced && !display.advanced && !raw_quaternion) continue;
        const Result<ed::ParamValue> value = ed::get_model_param(m, element, index, param.field);
        if (!value) continue;
        const std::string field(param.field);
        const std::string id = "##" + field + (raw_quaternion ? "-raw" : "");
        std::string label = display.label;
        if (param.kind == ed::ParamKind::quat) label += raw_quaternion ? " (w x y z)" : " (\xC2\xB0)";
        ImGui::PushID(static_cast<int>(index));
        ui::property_row(label.c_str());
        const auto queue = [&](ed::ParamValue v) {
            p.pending.push_back(ed::SetModelParam{vehicle, element, index, field, std::move(v)});
        };
        switch (param.kind) {
            case ed::ParamKind::scalar: {
                float out = 0.0f;
                if (drag_floats(id.c_str(), &std::get<float>(*value), 1, 0.001f, &out, "%.5g")) queue(out);
                break;
            }
            case ed::ParamKind::count: {
                uint32_t out = 0;
                if (drag_u32(id.c_str(), std::get<uint32_t>(*value), out)) queue(out);
                break;
            }
            case ed::ParamKind::vec3: {
                const glm::vec3& v = std::get<glm::vec3>(*value);
                float out[3];
                if (drag_floats(id.c_str(), &v.x, 3, 0.001f, out, "%.4g")) queue(glm::vec3(out[0], out[1], out[2]));
                break;
            }
            case ed::ParamKind::quat: {
                const glm::quat& q = std::get<glm::quat>(*value);
                if (raw_quaternion) {
                    const float wxyz[4] = {q.w, q.x, q.y, q.z};
                    float out[4];
                    if (drag_floats(id.c_str(), wxyz, 4, 0.001f, out, "%.3f")) {
                        queue(glm::quat(out[0], out[1], out[2], out[3]));
                    }
                } else {
                    glm::quat out;
                    if (drag_attitude(id.c_str(), q, out)) queue(out);
                }
                break;
            }
            case ed::ParamKind::text: {
                std::string out;
                if (edit_text(id.c_str(), std::get<std::string>(*value), out)) queue(out);
                break;
            }
        }
        ImGui::PopID();
    }
}

// L82: the model's contact shape (L68). The shape lives on the MODEL, so the section edits the model this vehicle flies (a
// model another vehicle shares is copied for this one first, EDT-019). Every change is one ed::SetModelShape; what the engine
// or the editor refuses (a box on a turned design frame, a hull of more than 16 points) comes back in the status line.
const char* shape_kind_name(physics::ShapeKind k) {
    switch (k) {
        case physics::ShapeKind::none: return "none";
        case physics::ShapeKind::sphere: return "sphere";
        case physics::ShapeKind::capsule: return "capsule";
        case physics::ShapeKind::box: return "box";
        case physics::ShapeKind::hull: return "hull";
    }
    return "none";
}

void collision_section(ed::EditorPanels& p, const std::string& vehicle, const vehicles::ModelType& m) {
    using Kind = physics::ShapeKind;
    if (!ui::section("Collision shape", false)) return;
    ImGui::PushID("collision");
    const Kind kind = m.shape ? m.shape->kind : Kind::none;
    const auto queue = [&](std::optional<physics::ShapeDesc> s) {
        p.pending.push_back(ed::SetModelShape{vehicle, std::move(s)});
    };
    const auto pick = [&](Kind k) {
        if (k == Kind::none) {
            queue(std::nullopt);
        } else if (Result<physics::ShapeDesc> s = ed::shape_for_kind(m, k); s) {
            queue(*s);
        } else {
            p.status = s.error().context;
        }
    };
    if (ui::begin_properties("collision-kind")) {
        ui::property_row("Shape");
        ImGui::SetNextItemWidth(-FLT_MIN);
        if (ImGui::BeginCombo("##kind", shape_kind_name(kind))) {
            for (const Kind k : {Kind::none, Kind::sphere, Kind::capsule, Kind::box, Kind::hull}) {
                if (ImGui::Selectable(shape_kind_name(k), k == kind) && k != kind) pick(k);
            }
            ImGui::EndCombo();
        }
        ui::end_properties();
    }
    if (m.shape && kind != Kind::none) {
        physics::ShapeDesc s = *m.shape;
        bool changed = false;
        float out[3] = {0.0f, 0.0f, 0.0f};
        if (ui::begin_properties("collision-shape")) {
            const auto number = [&](const char* label, const char* id, const float* now, int n, float* into,
                                    const char* format) {
                ui::property_row(label);
                if (drag_floats(id, now, n, 0.001f, out, format)) {
                    std::copy(out, out + n, into);
                    changed = true;
                }
            };
            switch (kind) {
                case Kind::sphere: number("Radius (m)", "##radius", &m.shape->radius, 1, &s.radius, "%.4g"); break;
                case Kind::capsule:
                    number("End A (m)", "##a", &m.shape->a.x, 3, &s.a.x, "%.4g");
                    number("End B (m)", "##b", &m.shape->b.x, 3, &s.b.x, "%.4g");
                    number("Radius (m)", "##radius", &m.shape->radius, 1, &s.radius, "%.4g");
                    break;
                case Kind::box:
                    number("Half extents (m)", "##half", &m.shape->half_extents.x, 3, &s.half_extents.x, "%.4g");
                    number("Skin (m)", "##skin", &m.shape->radius, 1, &s.radius, "%.4g");
                    break;
                case Kind::hull:
                    ui::property_row("Points");
                    ImGui::AlignTextToFramePadding();
                    {
                        char points[64];
                        std::snprintf(points, sizeof points, "%zu, of at most %u", m.shape->points.size(),
                                      static_cast<unsigned>(physics::kShapeMaxPoints));
                        ui::cell_text(points, ui::Tone::dim);
                    }
                    number("Skin (m)", "##skin", &m.shape->radius, 1, &s.radius, "%.4g");
                    break;
                case Kind::none: break;
            }
            // Friction and restitution: blank is the world's (the engine's negative sentinel), a number is this shape's.
            const auto material = [&](const char* label, const char* id, float now, float& into, float fallback) {
                ui::property_row(label);
                ImGui::PushID(id);
                bool world = now < 0.0f;
                if (ImGui::Checkbox("the world's", &world)) {
                    into = world ? -1.0f : fallback;
                    changed = true;
                }
                if (!world) {
                    ImGui::SameLine();
                    float value = 0.0f;
                    if (drag_floats("##value", &now, 1, 0.01f, &value, "%.3g")) {
                        into = value;
                        changed = true;
                    }
                }
                ImGui::PopID();
            };
            material("Friction", "friction", m.shape->friction, s.friction, 0.5f);
            material("Restitution", "restitution", m.shape->restitution, s.restitution, 0.2f);
            ui::property_row("Iterations");
            uint32_t iterations = 0;
            if (drag_u32("##iterations", m.shape->iterations, iterations)) {
                s.iterations = iterations;
                changed = true;
            }
            ui::end_properties();
        }
        ImGui::PushID("collision-advanced");  // its own ids: the model's Advanced section has the same label
        if (ui::section("Advanced", false) && ui::begin_properties("collision-advanced")) {
            ui::property_row("Rest speed (m/s)");
            if (drag_floats("##rest", &m.shape->rest_speed, 1, 0.001f, out, "%.4g")) {
                s.rest_speed = out[0];
                changed = true;
            }
            ui::end_properties();
        }
        ImGui::PopID();
        if (kind == Kind::hull && ImGui::Button("Hull from model")) pick(Kind::hull);
        if (const std::optional<glm::vec3> inertia = ed::inertia_from_box(m)) {
            if (ImGui::Button("Inertia from box")) {
                p.pending.push_back(ed::SetModelParam{vehicle, Element::model, 0, "body.inertia_diag", *inertia});
            }
        }
        if (changed) queue(std::move(s));
    }
    ImGui::PushTextWrapPos(0.0f);
    ImGui::TextDisabled("Applies to this vehicle's model; another vehicle that flies the same model keeps its own.");
    ImGui::TextDisabled("Shapes collide with the world, not yet with each other.");
    ImGui::PopTextWrapPos();
    ImGui::PopID();
}

void inspect_vehicle(ed::EditorPanels& p, const scene::SceneVehicle& v) {
    const vehicles::ModelType* model = nullptr;
    for (const vehicles::ModelType& m : p.scene->models) {
        if (m.name == v.model) model = &m;
    }
    ui::title(v.name.c_str());
    if (model != nullptr) ImGui::TextDisabled("%s  flying %s", ed::vehicle_kind_of(*model).c_str(), model->name.c_str());
    if (ui::section("Start", true) && ui::begin_properties("start")) {
        VehicleSpawn next = v.start;
        bool changed = vec3_row("Position (m)", "##pos", v.start.pos, 0.01f, next.pos);
        ui::property_row("Attitude (\xC2\xB0)");
        changed |= drag_attitude("##att", v.start.orient, next.orient);
        changed |= vec3_row("Velocity (m/s)", "##vel", v.start.vel, 0.01f, next.vel, "%.2f");
        changed |= float_row("Rotor speed", "##rotor", v.start.rotor_omega, 1.0f, next.rotor_omega, "%.0f rad/s");
        if (changed) p.pending.push_back(ed::SetVehicleStart{v.name, next});
        ui::end_properties();
    }
    // The editor's airflow run (INT-15, T1): the drone's follow region, its
    // resolved grid at the session's physics level or the refusal, and Add
    // or Remove.
    if (ui::section("Airflow", true)) {
        const scene::SceneAirflowRegion* region = nullptr;
        for (const scene::SceneAirflowRegion& r : p.scene->airflow) {
            if (r.kind == scene::AirflowKind::follow && r.follows == v.name) region = &r;
        }
        if (region == nullptr) {
            if (ImGui::Button("Add airflow region")) p.pending.push_back(ed::AddAirflowRegion{v.name});
        } else {
            ImGui::TextUnformatted(region->name.c_str());
            // D10: the session's physics level, what Run air resolves; not
            // while the air runs.
            ImGui::BeginDisabled(p.air);
            if (ImGui::BeginCombo("Physics", ed::air_level_name(p.air_level))) {
                for (const ed::AirLevel level : ed::kAirLevels) {
                    if (ImGui::Selectable(ed::air_level_name(level), level == p.air_level)) p.air_level = level;
                }
                ImGui::EndCombo();
            }
            ImGui::EndDisabled();
            ImGui::PushTextWrapPos(0.0f);  // the level's cost, a sentence (L13 (4))
            ImGui::TextDisabled("%s", ed::air_level_cost(p.air_level));
            ImGui::PopTextWrapPos();
            const ed::AirLineCache& line =
                ed::air_line(p.air_line, p.scene_opened, p.scene_serial, *p.scene, *region, p.air_level);
            if (line.refused) {
                ui::status_text(line.text);
            } else {
                ImGui::TextDisabled("%s", line.text.c_str());
            }
            // The air's subgrid turbulence (Smagorinsky's term at Cs 0.17, L52), folded as Advanced: GPU only, so a run
            // on the CPU says it is off; not while the air runs.
            ImGui::PushID("airflow-advanced");  // its own ids: the model's Advanced section has the same label
            if (p.advanced_open) ImGui::SetNextItemOpen(*p.advanced_open, ImGuiCond_Always);
            if (ui::section("Advanced", false) && ui::begin_properties("airflow-advanced")) {
                ImGui::BeginDisabled(p.air);
                ui::property_row("Subgrid turbulence");
                ImGui::Checkbox("##turbulence", &p.air_turbulence);
                p.turbulence_row_visible = ImGui::IsItemVisible();
                if (p.advanced_open.value_or(false)) ImGui::SetScrollHereY(0.5f);  // the guide's still: the row in view
                if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
                    ImGui::SetTooltip("Smagorinsky's subgrid eddy viscosity, Cs 0.17, on the GPU's fluid only: a run on "
                                      "the CPU flies without it and says so.");
                }
                ImGui::EndDisabled();
                ui::end_properties();
            }
            ImGui::PopID();
            if (!p.turbulence_line.empty()) {
                ImGui::PushTextWrapPos(0.0f);
                ImGui::TextDisabled("%s", p.turbulence_line.c_str());
                ImGui::PopTextWrapPos();
            }
            if (ImGui::Button("Remove airflow region")) p.pending.push_back(ed::RemoveAirflowRegion{region->name});
        }
    }
    if (model == nullptr) return;
    if (ui::section("Model", true) && ui::begin_properties("model")) {
        model_param_rows(p, v.name, *model, Element::model, 0, Rows::common);
        ui::end_properties();
    }
    collision_section(p, v.name, *model);
    // The parts and the IMU's noise are advanced, folded (§13).
    for (const Element e : {Element::rotor, Element::drag_body, Element::imu_mount}) {
        const std::size_t n = ed::detail::part_count(*model, e);
        if (n == 0) continue;
        const std::string heading = std::string(ed::detail::parts_word(e)) + " (" + std::to_string(n) + ")";
        if (!ui::section(heading.c_str(), false)) continue;
        for (std::size_t i = 0; i < n; ++i) {
            ImGui::TextDisabled("%s", ed::part_name(e, i).c_str());
            const std::string table = heading + std::to_string(i);
            if (ui::begin_properties(table.c_str())) {
                model_param_rows(p, v.name, *model, e, i, Rows::common);
                ui::end_properties();
            }
        }
    }
    // N15: the parts imported from a glTF, open, each saying what it is and
    // is not (D4); its role, min_feature and mount are its rows.
    std::size_t imported = 0;
    for (const vehicles::PartDesc& part : model->parts) imported += ed::is_imported_part(part) ? 1u : 0u;
    const std::string heading = "Imported parts (" + std::to_string(imported) + ")";
    if (imported > 0 && ui::section(heading.c_str(), true)) {
        for (std::size_t i = 0; i < model->parts.size(); ++i) {
            const vehicles::PartDesc& part = model->parts[i];
            if (!ed::is_imported_part(part)) continue;
            ImGui::PushID(static_cast<int>(i));
            ImGui::TextUnformatted(part.name.c_str());
            ImGui::PushTextWrapPos(0.0f);
            ImGui::TextDisabled("%s", ed::imported_part_note(part).c_str());
            ImGui::TextDisabled("%s", ed::min_feature_note(part).c_str());
            ImGui::PopTextWrapPos();
            if (ui::begin_properties(("imported" + std::to_string(i)).c_str())) {
                ed::SetImportedPart next{v.name, part.name, part.role == vehicles::kDrawnOnlyRole, part.min_feature,
                                         part.mount_orient};
                ui::property_row("Visual only");
                bool changed = ImGui::Checkbox("##visual", &next.visual_only);
                float feature_mm = 0.0f;
                if (float_row("min_feature (mm)", "##feature", part.min_feature * 1000.0f, 0.1f, feature_mm,
                              "%.3g")) {
                    next.min_feature = feature_mm / 1000.0f;
                    changed = true;
                }
                ui::property_row("Mount (\xC2\xB0)");
                changed |= drag_attitude("##mount", part.mount_orient, next.mount_orient);
                if (changed) p.pending.push_back(next);
                ui::end_properties();
            }
            ImGui::PopID();
        }
    }
    // The internals, folded (§13's progressive disclosure).
    if (ui::section("Advanced", false) && ui::begin_properties("advanced")) {
        model_param_rows(p, v.name, *model, Element::model, 0, Rows::advanced);
        ui::end_properties();
    }
}

void inspect_asset(ed::EditorPanels& p, const scene::SceneAsset& a) {
    ui::title(a.name.c_str());
    if (!p.selected_source.empty()) {
        p.drawn.imported_from = true;
        ImGui::PushTextWrapPos(0.0f);
        ImGui::TextDisabled("%s", ed::imported_from_text(p.selected_source).c_str());
        ImGui::PopTextWrapPos();
    }
    if (ui::section("Transform", true) && ui::begin_properties("transform")) {
        SdfPose next = a.pose;
        bool changed = vec3_row("Position (m)", "##pos", a.pose.position, 0.01f, next.position);
        ui::property_row("Rotation (\xC2\xB0)");
        changed |= drag_attitude("##rot", a.pose.rotation, next.rotation);
        float scale = a.pose.scale;
        if (float_row("Scale", "##scale", a.pose.scale, 0.01f, scale)) {
            next.scale = scale;
            changed = true;
        }
        if (changed) p.pending.push_back(ed::SetAssetPose{a.name, next});
        ui::end_properties();
    }
    if (ui::section("Material", true) && ui::begin_properties("material")) {
        // The world's palette, then the scene's; choosing another queues `edit`.
        const auto combo = [&](const char* label, const char* id, const std::string& current, const char* shown,
                               const auto& edit) {
            ui::property_row(label);
            if (!ImGui::BeginCombo(id, shown)) return;
            const auto option = [&](const std::string& name) {
                if (ImGui::Selectable(name.c_str(), name == current) && name != current) {
                    p.pending.push_back(edit(name));
                }
            };
            for (const MaterialDesc& m : p.world->materials) option(m.name);
            for (const MaterialDesc& m : p.scene->materials) option(m.name);
            ImGui::EndCombo();
        };
        if (!a.visual.mesh_ref.empty()) {
            combo("Visual", "##material", a.visual.material,
                  a.visual.material.empty() ? "default" : a.visual.material.c_str(),
                  [&](const std::string& name) { return ed::SceneEdit{ed::SetAssetMaterial{a.name, name}}; });
        }
        if (!a.collider.nodes.empty()) {
            // An asset without a visual draws as its collider, in these materials.
            const std::string first = a.collider_materials.empty() ? std::string() : a.collider_materials.front();
            const bool mixed = std::any_of(a.collider_materials.begin(), a.collider_materials.end(),
                                           [&](const std::string& m) { return m != first; });
            combo("Collider", "##collider_material", mixed ? std::string() : first,
                  mixed ? "mixed" : (first.empty() ? "default" : first.c_str()),
                  [&](const std::string& name) { return ed::SceneEdit{ed::SetColliderMaterial{a.name, name}}; });
        }
        ui::end_properties();
    }
    if (ui::section("Collider", false) && ui::begin_properties("collider")) {
        ui::value_row("Nodes", "%zu", a.collider.nodes.size());
        ui::value_row("Transforms", "%zu", a.collider.transforms.size());
        ui::end_properties();
    }
}

void inspect_scene(ed::EditorPanels& p) {
    const scene::SceneDesc& s = *p.scene;
    ui::title(s.name.c_str());
    if (ui::section("World", true) && ui::begin_properties("world ref")) {
        ui::value_row("File", "%s", s.world.file.c_str());
        ui::value_row("Hash", "0x%016llx", static_cast<unsigned long long>(s.world.hash));
        ui::end_properties();
    }
    if (ui::section("Materials", true)) {
        if (ui::begin_properties("materials")) {
            for (const MaterialDesc& m : s.materials) {
                ui::value_row(m.name.c_str(), "%.2f  %.2f  %.2f", m.base_color.r, m.base_color.g, m.base_color.b);
            }
            ui::end_properties();
        }
        if (ImGui::Button("Add material")) {
            MaterialDesc m;
            m.name = "material";
            p.pending.push_back(ed::AddMaterial{m});
        }
    }
    if (ui::section("Spare slots", false) && ui::begin_properties("spare")) {
        ui::value_row("Bodies", "%u", s.spare.bodies);
        ui::value_row("Force elements", "%u", s.spare.force_elements);
        ui::value_row("Sensors", "%u", s.spare.sensors);
        ui::value_row("Contacts", "%u", s.spare.contacts);
        ui::end_properties();
    }
}

void inspect_world(ed::EditorPanels& p) {
    const WorldDesc& w = *p.world;
    ui::title(w.name.c_str());
    if (ui::section("Environment", true) && ui::begin_properties("environment")) {
        Environment next = w.environment;
        bool changed = vec3_row("Gravity (m/s\xC2\xB2)", "##gravity", w.environment.gravity, 0.01f, next.gravity, "%.2f");
        changed |= vec3_row("Wind (m/s)", "##wind", w.environment.wind, 0.05f, next.wind, "%.2f");
        changed |= float_row("Air density", "##rho", w.environment.air_density, 0.001f, next.air_density, "%.4f kg/m\xC2\xB3");
        changed |= float_row("Temperature", "##temp", w.environment.temperature_k, 0.1f, next.temperature_k, "%.2f K");
        if (changed) p.pending_world.push_back(ed::SetEnvironment{next});
        ui::end_properties();
    }
    if (ui::section("Capacities", false) && ui::begin_properties("capacities")) {
        Capacities next = w.capacities;
        bool changed = false;
        ui::property_row("Bodies");
        changed |= drag_u32("##bodies", w.capacities.bodies, next.bodies);
        ui::property_row("Force elements");
        changed |= drag_u32("##force", w.capacities.force_elements, next.force_elements);
        ui::property_row("Sensors");
        changed |= drag_u32("##sensors", w.capacities.sensors, next.sensors);
        ui::property_row("Contacts");
        changed |= drag_u32("##contacts", w.capacities.contacts, next.contacts);
        if (changed) p.pending_world.push_back(ed::SetCapacities{next});
        ui::end_properties();
    }
    if (ui::section("Lighting", true) && ui::begin_properties("lighting")) {
        LightingDesc next = w.lighting;
        bool changed = vec3_row("Sun direction", "##sundir", w.lighting.sun_direction, 0.01f, next.sun_direction);
        changed |= colour_row("Sun colour", "##suncol", w.lighting.sun_color, next.sun_color);
        changed |= float_row("Sun intensity", "##sunint", w.lighting.sun_intensity, 0.01f, next.sun_intensity);
        changed |= colour_row("Ambient", "##ambient", w.lighting.ambient_color, next.ambient_color);
        if (changed) p.pending_world.push_back(ed::SetLighting{next});
        ui::end_properties();
    }
    if (ui::section("Sky", false) && ui::begin_properties("sky")) {
        LightingDesc next = w.lighting;
        bool changed = colour_row("Zenith", "##zenith", w.lighting.sky_zenith, next.sky_zenith);
        changed |= colour_row("Horizon", "##horizon", w.lighting.sky_horizon, next.sky_horizon);
        if (changed) p.pending_world.push_back(ed::SetLighting{next});
        ui::end_properties();
    }
    if (ui::section("Spawn points", false)) {
        if (ui::begin_properties("spawns")) {
            for (const SpawnPoint& sp : w.spawns) {
                ImGui::PushID(sp.name.c_str());
                SpawnPoint next = sp;
                if (vec3_row((sp.name + " (m)").c_str(), "##spawn", sp.position, 0.01f, next.position)) {
                    p.pending_world.push_back(ed::SetSpawn{sp.name, next});
                }
                ImGui::PopID();
            }
            ui::end_properties();
        }
        if (ImGui::Button("Add spawn point")) p.pending_world.push_back(ed::AddSpawn{SpawnPoint{}});
    }
    if (ui::section("Props", false) && ui::begin_properties("props")) {
        for (std::size_t i = 0; i < w.props.size(); ++i) {
            ui::value_row(std::to_string(i).c_str(), "%s", w.props[i].mesh_ref.c_str());
        }
        ui::end_properties();
    }
    // EDT-018: what the sandbox keeps for the world, which its file cannot hold yet.
    if (p.records != nullptr && ui::section("Not saved with the world", false)) {
        ImGui::TextDisabled("Kept by the sandbox until world file v3 carries them.");
        if (ui::begin_properties("records")) {
            ui::value_row("Gusts", "%.2f  %.2f  %.2f m/s", p.records->turbulence.sigma_u, p.records->turbulence.sigma_v,
                          p.records->turbulence.sigma_w);
            ui::value_row("Restitution", "%.2f", p.records->contacts.restitution_e);
            ui::value_row("Friction", "%.2f", p.records->contacts.friction_mu);
            ui::value_row("Contact proxy", "%.3f m", p.records->contacts.proxy_radius);
            ui::value_row("Grid cell", "%s", p.grid_cell.c_str());
            ui::end_properties();
        }
    }
}

// While Run runs: who it flies, what the pilot holds, the keys, and the
// buttons (N17; the lead's Q1, Q2). Nothing flown: why.
void pilot_section(ed::EditorPanels& p) {
    if (!p.running || !ui::section("Pilot", true)) return;
    const ed::PilotPanel& pilot = p.pilot;
    if (pilot.vehicle.empty()) {
        ImGui::PushTextWrapPos(0.0f);
        ImGui::TextDisabled("%s", pilot.why_not.c_str());
        ImGui::PopTextWrapPos();
        ui::gap();
        return;
    }
    ImGui::Text("Flying %s, %s", pilot.vehicle.c_str(), pilot.controls.armed ? "armed" : "disarmed");
    if (ui::begin_properties("pilot")) {
        ui::value_row("Throttle", "%.0f%%", static_cast<double>(pilot.controls.throttle) * 100.0);
        ui::value_row("Pitch, roll (\xC2\xB0)", "%.0f, %.0f", static_cast<double>(pilot.controls.pitch_deg),
                      static_cast<double>(pilot.controls.roll_deg));
        ui::value_row("Heading (\xC2\xB0)", "%.0f", static_cast<double>(pilot.controls.yaw_deg));
        ui::end_properties();
    }
    if (ImGui::Button(pilot.controls.armed ? "Disarm" : "Arm")) p.commands.push_back(ed::Command::arm);
    ImGui::SameLine();
    if (ImGui::Button("Level")) p.commands.push_back(ed::Command::level);
    ImGui::PushTextWrapPos(0.0f);
    ImGui::TextDisabled("%s", p.pilot_help.c_str());
    ImGui::PopTextWrapPos();
    ui::gap();
}

// While Run runs (not Run air): the running world's wind, set now (the lead's (c), 2026-11-11). A Run input, not an
// edit: the scene and world files don't change. The airflow keeps the wind it started with (L46).
void wind_section(ed::EditorPanels& p) {
    if (!p.running || p.air || !ui::section("Wind now", true)) return;
    if (ui::begin_properties("livewind")) {
        glm::vec3 next = p.live_wind;
        if (vec3_row("Wind (m/s)", "##livewind", p.live_wind, 0.05f, next, "%.2f")) p.wind_request = next;
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("Sets the running world's mean wind now (Simulation::set_world_wind): a Run input, not "
                              "saved in the scene. The airflow keeps its start wind.");
        }
        ui::end_properties();
    }
    ImGui::PushTextWrapPos(0.0f);
    ImGui::TextDisabled("A Run input, not saved. The airflow keeps its start wind.");
    ImGui::PopTextWrapPos();
    ui::gap();
}

// While Run air runs: the airspeed, the angles the air meets the drone at, each rotor's static thrust against the
// weight, and the attitude and rates (editor_flight_readout.hpp). The labels say what each number is, and the note
// names what is not shown.
void flight_section(const ed::EditorPanels& p) {
    if (p.flight.empty() || !ui::section("Flight", true)) return;
    if (ui::begin_properties("flight")) {
        for (const ed::FlightRow& row : p.flight) ui::value_row(row.label.c_str(), "%s", row.value.c_str());
        ui::end_properties();
    }
    ImGui::PushTextWrapPos(0.0f);
    ImGui::TextDisabled("%s", ed::kFlightNotShown);
    ImGui::PopTextWrapPos();
    ui::gap();
}

// Graded rows (INT-14): each cited field's or input's path, cut from the left
// so its end shows, then its grade, an assumed one in the warning colour,
// then its value, a fractional one to 4 significant figures, elided at its
// edge; the whole value, the source and the note on hover.
void graded_rows(const std::vector<ed::PartRow>& rows) {
    if (ui::begin_graded_properties("##graded")) {
        for (const ed::PartRow& r : rows) {
            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(0);
            ui::cell_path(r.field, ui::Tone::dim);
            bool hovered = ImGui::IsItemHovered();
            ImGui::TableSetColumnIndex(1);
            ui::grade_text(scene::grade_name(r.grade), r.grade == scene::Grade::assumed);
            hovered = hovered || ImGui::IsItemHovered();
            ImGui::TableSetColumnIndex(2);
            ui::cell_text(ed::short_value(r.value));
            hovered = hovered || ImGui::IsItemHovered();
            if (hovered) {
                std::string tip = r.field + ": " + r.value + "\n" + std::string(scene::grade_name(r.grade));
                tip += r.source.empty() ? ", citing no source" : ": " + r.source;
                if (!r.note.empty()) tip += "\n" + r.note;
                ImGui::SetTooltip("%s", tip.c_str());
            }
        }
        ui::end_properties();
    }
}

// A library part (INT-14), inspect-only: its graded fields.
void inspect_part(const ed::LibraryItem& item) {
    const std::string_view kind = item.part ? scene::part_kind_name(scene::part_kind(*item.part)) : "part";
    ui::title(item.name.c_str());
    ImGui::TextDisabled("%.*s, built into a drone; inspect-only", static_cast<int>(kind.size()), kind.data());
    if (!item.part) return;
    const Result<std::vector<ed::PartRow>> rows = ed::part_rows(*item.part);
    if (!rows) {
        ui::status_text(rows.error().context);
        return;
    }
    graded_rows(*rows);
}

// A library drone with its sidecar (L5; the lead's Q2): what holds for the
// whole drone, its inputs graded as a part's fields are, then the part files
// it was built from. Placeable: its tile's click arms it as well.
void inspect_drone(const std::vector<ed::LibraryItem>& library, const ed::LibraryItem& item) {
    ui::title(item.name.c_str());
    if (!item.sources) return;
    const scene::ModelSources& s = *item.sources;
    ImGui::TextDisabled("drone, %zu inputs from its sources file", s.inputs.size());
    if (!s.caveat.empty()) {
        ImGui::PushTextWrapPos(0.0f);
        ImGui::TextDisabled("%s", s.caveat.c_str());
        ImGui::PopTextWrapPos();
    }
    graded_rows(ed::model_rows(s));
    if (s.parts.empty()) return;
    ui::gap();
    ImGui::TextDisabled("Built from");
    if (ui::begin_properties("##built")) {
        for (const scene::PinnedPart& part : s.parts) {
            const auto named = std::find_if(library.begin(), library.end(),
                                            [&](const ed::LibraryItem& i) { return i.file == part.file; });
            ui::value_row(std::string(scene::part_kind_name(part.kind)).c_str(), "%s",
                          named != library.end() ? named->name.c_str() : part.file.c_str());
        }
        ui::end_properties();
    }
}

void inspector(ed::EditorPanels& p) {
    if (!ImGui::Begin(ui::kInspector, nullptr, ui::kPanelFlags)) {
        ImGui::End();
        return;
    }
    if (!p.status.empty()) {
        ImGui::PushTextWrapPos(0.0f);
        ui::status_text(p.status);
        ImGui::PopTextWrapPos();
        ui::gap();
    }
    if (p.scene == nullptr || p.world == nullptr) {
        ImGui::End();
        return;
    }
    pilot_section(p);
    wind_section(p);
    flight_section(p);
    switch (p.selection.kind) {
        case ed::Selection::Kind::none:
            if (p.inspected && *p.inspected < p.library.size()) {
                const ed::LibraryItem& item = p.library[*p.inspected];
                if (item.kind == ed::LibraryItem::Kind::part) {
                    inspect_part(item);
                } else {
                    inspect_drone(p.library, item);
                }
            } else {
                ImGui::TextDisabled("Select an object, the scene or the world.");
            }
            break;
        case ed::Selection::Kind::scene: inspect_scene(p); break;
        case ed::Selection::Kind::world: inspect_world(p); break;
        case ed::Selection::Kind::object: {
            bool found = false;
            for (const scene::SceneVehicle& v : p.scene->vehicles) {
                if (v.name == p.selection.name) {
                    inspect_vehicle(p, v);
                    found = true;
                }
            }
            for (const scene::SceneAsset& a : p.scene->assets) {
                if (!found && a.name == p.selection.name) inspect_asset(p, a);
            }
            if (ImGui::Button("Duplicate")) p.pending.push_back(ed::DuplicateObject{p.selection.name});
            ImGui::SameLine();
            if (ImGui::Button("Delete")) p.pending.push_back(ed::RemoveObject{p.selection.name});
            break;
        }
    }
    ImGui::End();
}

// ---- the library ------------------------------------------------------------

void library(ed::EditorPanels& p) {
    if (!ImGui::Begin(ui::kLibrary, nullptr, ui::kPanelFlags)) {
        ImGui::End();
        return;
    }
    // Load from file, then what would not load, verbatim; then the default
    // library by category, in its index's order (INT-14), then what Load from
    // file added.
    ImGui::TextDisabled("Load from file");
    std::string item_path = p.item_path;
    if (edit_text("##item_path", p.item_path, item_path)) p.item_path = item_path;
    if (ImGui::Button("Load")) p.commands.push_back(ed::Command::load_item);
    // Save to library (EDT-020): the selected vehicle or object, into the
    // scene's folder's library/ (never the default library).
    ImGui::SameLine();
    ImGui::BeginDisabled(p.selection.kind != ed::Selection::Kind::object);
    if (ImGui::Button("Save selection to library")) p.commands.push_back(ed::Command::save_to_library);
    // N15: the path's glTF as the selected drone's parts, one per mesh.
    ImGui::SameLine();
    if (ImGui::Button("Import as the drone's parts")) p.commands.push_back(ed::Command::import_parts);
    ImGui::EndDisabled();
    if (p.armed) ImGui::TextDisabled("Click in the view to place %s.", p.library[*p.armed].name.c_str());
    for (const std::string& problem : p.library_problems) ui::status_text(problem);
    ui::gap();
    std::vector<std::string> categories;
    for (const ed::LibraryItem& item : p.library) {
        const std::string c = ed::panel_category(item);
        if (std::find(categories.begin(), categories.end(), c) == categories.end()) categories.push_back(c);
    }
    // N14b: each category a run of tiles that wraps at the panel's edge; the
    // panel itself scrolls (§13: no child windows). A tile is its thumbnail
    // 1:1 at whole pixels inside a 2-pixel frame (the accent when armed), its
    // name below. A tile wholly in view records where its image was drawn,
    // for the tour's thumbnails check.
    p.library_tiles.assign(p.library.size(), std::nullopt);
    p.library_badges.assign(p.library.size(), false);
    const float image = static_cast<float>(ed::kThumbnailSize);
    const float frame = 2.0f;
    const float tile = image + 2.0f * frame;
    const float spacing = 2.0f * ui::kBase;
    const float line = ImGui::GetTextLineHeightWithSpacing();
    const ImGuiStyle& style = ImGui::GetStyle();
    const float right = ImGui::GetCursorScreenPos().x + ImGui::GetContentRegionAvail().x;
    ImDrawList* draw = ImGui::GetWindowDrawList();
    const ImVec2 clip_min = draw->GetClipRectMin();
    const ImVec2 clip_max = draw->GetClipRectMax();
    const ImVec2 scale = ImGui::GetIO().DisplayFramebufferScale;
    const auto tile_of = [&](std::size_t i) {
        const ed::LibraryItem& item = p.library[i];
        ImGui::PushID(static_cast<int>(i));
        ImGui::BeginGroup();
        const ImVec2 cursor = ImGui::GetCursorScreenPos();
        const ImVec2 at(std::floor(cursor.x), std::floor(cursor.y));
        ImGui::SetCursorScreenPos(at);
        const bool clicked = ImGui::InvisibleButton("##tile", ImVec2(tile, tile));
        const bool hovered = ImGui::IsItemHovered();
        if (p.library_scroll_to && *p.library_scroll_to == i) {
            ImGui::SetScrollHereY(0.0f);
            p.library_scroll_to.reset();
        }
        const bool placeable = ed::placeable(item);
        const bool armed = p.armed && *p.armed == i;
        const bool marked = armed || (p.inspected && *p.inspected == i);
        const ImU32 edge = marked ? ImGui::GetColorU32(ui::kAccent)
                                 : ImGui::GetColorU32(hovered && placeable ? ImGuiCol_FrameBgHovered : ImGuiCol_FrameBg);
        draw->AddRectFilled(at, ImVec2(at.x + tile, at.y + tile), edge);
        const ImVec2 lo(at.x + frame, at.y + frame);
        const ImVec2 hi(lo.x + image, lo.y + image);
        const std::uintptr_t texture = i < p.library_textures.size() ? p.library_textures[i] : 0u;
        if (texture != 0u) {
            draw->AddImage((ImTextureID)texture, lo, hi);
            if (lo.x >= clip_min.x && lo.y >= clip_min.y && hi.x <= clip_max.x && hi.y <= clip_max.y) {
                p.library_tiles[i] = ViewportRect{static_cast<uint32_t>(std::lround(lo.x * scale.x)),
                                                  static_cast<uint32_t>(std::lround(lo.y * scale.y)),
                                                  static_cast<uint32_t>(std::lround(image * scale.x)),
                                                  static_cast<uint32_t>(std::lround(image * scale.y))};
            }
        } else {
            draw->AddRectFilled(lo, hi, ImGui::GetColorU32(ImGuiCol_WindowBg));
        }
        // A part is inspected, never armed (the lead's Q1); a library drone
        // with its sidecar is inspected and armed (L5).
        if (clicked && ed::has_grades(item)) ed::inspect_item(p, i);
        if (clicked && placeable) {
            if (armed) {
                p.armed.reset();
            } else {
                p.armed = i;
            }
        }
        // The name, ended with an ellipsis at the tile's width so the grid
        // keeps its rhythm; hovering the tile or its name shows the whole.
        const ImVec2 name_at(at.x, at.y + tile + style.ItemSpacing.y);
        ui::caption(draw, name_at, tile, item.name, !placeable);
        if (hovered || ImGui::IsMouseHoveringRect(name_at, ImVec2(name_at.x + tile, name_at.y + line))) {
            if (placeable && ed::has_grades(item)) {
                ImGui::SetTooltip("%s: click to place it; the inspector shows where its inputs came from",
                                  item.name.c_str());
            } else if (placeable) {
                ImGui::SetTooltip("%s", item.name.c_str());
            } else {  // a part: inspect-only (INT-14)
                ImGui::SetTooltip("%s: built into a drone, not placed on its own; click to inspect it",
                                  item.name.c_str());
            }
        }
        // A part with any field assumed says so under its name, never over
        // its image: the tour's thumbnails check reads every pixel of it.
        const bool assumed = ed::any_assumed(item);
        if (assumed) {
            draw->AddText(ImVec2(name_at.x, name_at.y + line), ImGui::GetColorU32(ui::kWarning), "assumed");
            p.library_badges[i] = true;
        }
        ImGui::Dummy(ImVec2(tile, assumed ? 2.0f * line : line));
        ImGui::EndGroup();
        ImGui::PopID();
    };
    for (const std::string& c : categories) {
        ImGui::TextDisabled("%s", c.c_str());
        bool first_tile = true;
        for (std::size_t i = 0; i < p.library.size(); ++i) {
            if (ed::panel_category(p.library[i]) != c) continue;
            // The next tile on this line when it fits, else on the next.
            if (!first_tile && ImGui::GetItemRectMax().x + spacing + tile <= right) ImGui::SameLine(0.0f, spacing);
            first_tile = false;
            tile_of(i);
        }
        ui::gap();
    }
    ImGui::End();
}

// ---- the flow legend --------------------------------------------------------

// The flow layers' legends (the lead's ruling A, 2026-10-27), in the view's
// lower right as the HUD's stats are in its lower left: one line per layer,
// named ("vortex cores · speed |u| 0 to 5.37 m/s"), then what its colour may
// claim (ViewLegend::note) under a marker whose tooltip reads it verbatim.
// Drawn only while a flow layer is.
void flow_legend(const ed::EditorPanels& p) {
    const std::vector<ed::LegendLine> lines = ed::legend_lines(p.legends);
    if (lines.empty()) return;
    ImVec2 at;
    ImVec2 size;
    ui::viewport_rect(ImGui::GetID(ui::kDockspace), at, size);
    ImGui::SetNextWindowPos(ImVec2(at.x + size.x - 3.0f * ui::kBase, at.y + size.y - 3.0f * ui::kBase),
                            ImGuiCond_Always, ImVec2(1.0f, 1.0f));
    ImGui::SetNextWindowBgAlpha(ui::kHudAlpha);
    if (ImGui::Begin("##flow legend", nullptr, ui::kHudFlags)) {
        for (const ed::LegendLine& line : lines) {
            const std::string text = line.layer + ui::kDot + line.scale;
            ImGui::TextUnformatted(text.c_str());
            if (line.note.empty()) continue;
            ImGui::SameLine();
            ImGui::TextDisabled("(what it may claim)");
            if (ImGui::BeginItemTooltip()) {
                ImGui::PushTextWrapPos(ImGui::GetFontSize() * 32.0f);
                ImGui::TextUnformatted(line.note.c_str());
                ImGui::PopTextWrapPos();
                ImGui::EndTooltip();
            }
        }
    }
    ImGui::End();
}

}  // namespace

void draw_editor_panels(editor::EditorPanels& panels) {
    panels.drawn = {};  // the panels below say what they draw this frame (the live smoke's path watch reads it)
    toolbar(panels);
    hierarchy(panels);
    inspector(panels);
    library(panels);
    flow_legend(panels);
}

}  // namespace spade::sandbox

#else

namespace spade::sandbox {
void draw_editor_panels(editor::EditorPanels&) {}
}  // namespace spade::sandbox

#endif
