// The editor in a window (editor plan Task 10). See the header.

#include "editor_session.hpp"

#include <chrono>
#include <cmath>
#include <optional>
#include <span>
#include <string>
#include <utility>

#include <glm/glm.hpp>

#include "screen_ray.hpp"   // ray_from_screen()
#include "unit_meshes.hpp"  // the unit meshes
#include "drone_view.hpp"     // detail::lambert()
#include "editor_airflow.hpp"
#ifdef SPADE_EDITOR_AIR_GPU
#include "editor_air_gpu.hpp"  // Run air on the GPU (slice 3)
#endif
#include "editor_pick.hpp"
#include "pilot_keys.hpp"
#include "gl_target_sink.hpp"
#include "render/mesh_resolver.hpp"
#include "render_gap.hpp"
#include "viewport_rect.hpp"

namespace spade::sandbox {

namespace {

[[nodiscard]] float ms_since(std::chrono::steady_clock::time_point t0) {
    return std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

// An asset's box in the world, for the selection overlay: its collider's
// extent, or a sphere around it when it is turned.
[[nodiscard]] render::Aabb asset_box(const scene::SceneAsset& a) {
    glm::vec3 half = editor::detail::asset_half_extents(a);
    const glm::quat r = a.pose.rotation;
    if (std::abs(std::abs(r.w) - 1.0f) > 1e-6f) half = glm::vec3(glm::length(half));
    half *= a.pose.scale;
    return render::Aabb{a.pose.position - half, a.pose.position + half};
}

}  // namespace

Result<std::unique_ptr<EditorSession>> EditorSession::create(editor::OpenedScene opened) {
    Result<std::unique_ptr<editor::EditorWorkspace>> workspace = editor::EditorWorkspace::create(std::move(opened));
    if (!workspace) return std::unexpected(workspace.error());
    std::unique_ptr<EditorSession> s(new EditorSession());
    s->workspace_ = std::move(*workspace);
    // Run air on the GPU when it can, else on the CPU, saying why (slice 3).
#ifdef SPADE_EDITOR_AIR_GPU
    s->workspace_->set_air_starter(editor::gpu_air_starter());
#else
    s->workspace_->set_air_starter(editor::cpu_air_starter("this build has no Vulkan"));
#endif
    if (Result<void> built = s->rebuild_scene(); !built) return std::unexpected(built.error());
    // The editor opens framed on the first vehicle, as F would frame it, or
    // looking at the origin.
    const scene::SceneDesc& scene = s->workspace_->documents().scene.desc();
    s->camera_.target = glm::vec3(0.0f);
    s->camera_.distance = 6.0f;
    for (const scene::SceneVehicle& v : scene.vehicles) {
        for (const vehicles::ModelType& m : scene.models) {
            if (m.name == v.model) {
                s->camera_.frame(v.start.pos, editor::detail::reach_of(m));
                return s;
            }
        }
    }
    return s;
}

void EditorSession::attach(GlTargetSink& sink) {
    sink_ = &sink;
    sink.attach_editor(&workspace_->panels());
    gpu_ = start_gpu(scene_);  // after create() bound every mesh, so one upload carries them
    if (gpu_) {
        csg_gate_.note_uploaded(scene_);
        ++scene_uploads_;
    }
}

EditorSession::~EditorSession() {
    if (sink_ != nullptr) {
        sink_->attach_editor(nullptr);
        sink_->set_status_line({});
        sink_->set_view_lines({});
    }
}

std::optional<editor::GizmoPose> EditorSession::gizmo_target() const {
    const editor::EditorWorkspace& w = *workspace_;
    const editor::Selection& selected = w.panels().selection;
    if (selected.kind != editor::Selection::Kind::object) return std::nullopt;
    const scene::SceneDesc& s = w.documents().scene.desc();
    if (const scene::SceneAsset* a = editor::EditorWorkspace::find_asset(s, selected.name)) {
        return editor::GizmoPose{a->pose.position, a->pose.rotation, a->pose.scale};
    }
    const scene::SceneVehicle* v = editor::EditorWorkspace::find_vehicle(s, selected.name);
    if (v == nullptr || w.run() != nullptr) return std::nullopt;  // a running vehicle is where its run has it
    if (w.panels().tool == editor::GizmoTool::scale) return std::nullopt;  // a drone is not scaled: assets only
    return editor::GizmoPose{v->start.pos, v->start.orient};
}

std::optional<editor::SceneEdit> EditorSession::pose_edit(const editor::GizmoPose& pose) const {
    const editor::EditorWorkspace& w = *workspace_;
    const std::string& name = w.panels().selection.name;
    const scene::SceneDesc& s = w.documents().scene.desc();
    if (const scene::SceneAsset* a = editor::EditorWorkspace::find_asset(s, name)) {
        SdfPose next = a->pose;
        next.position = pose.position;
        next.rotation = pose.rotation;
        next.scale = pose.scale;
        return editor::SetAssetPose{name, next};
    }
    if (const scene::SceneVehicle* v = editor::EditorWorkspace::find_vehicle(s, name)) {
        auto next = v->start;
        next.pos = pose.position;
        next.orient = pose.rotation;
        return editor::SetVehicleStart{name, next};
    }
    return std::nullopt;
}

render::ViewBackend EditorSession::view_backend() const noexcept {
    return gpu_ ? render::ViewBackend::gl : render::ViewBackend::cpu;
}

render::ViewInputs EditorSession::view_inputs() {
    return editor::inputs_of(scene_, air_frame_ ? &air_frame_->volume : nullptr, gpu_ ? gpu_->flow_ready() : true);
}

// The composed world as a render scene, plus the meshes and materials the
// vehicles and the selection draw with. Only when the composition changed.
Result<void> EditorSession::rebuild_scene() {
    // N11: the world's meshes, from the scene's folder first, then the
    // imports staged this session (N15, D1), then the library's. A ref that
    // resolves nowhere draws as the resolver's magenta stand-in and is named
    // in the status; Save copies the staged and the library's beside the
    // scene.
    std::vector<std::filesystem::path> roots{workspace_->documents().scene.path.parent_path()};
    if (!workspace_->import_staging().empty()) roots.push_back(workspace_->import_staging());
    if (!workspace_->assets_dir().empty()) roots.push_back(workspace_->assets_dir() / "library" / "meshes");
    const render::ResolvedMeshes meshes = render::resolve_meshes(workspace_->composed().world, roots);
    workspace_->set_fallback_meshes(meshes.from_fallback);
    if (!meshes.unresolved.empty()) {
        std::string line = "meshes drawn as stand-ins:";
        for (const render::UnresolvedMesh& u : meshes.unresolved) line += " '" + u.ref + "' (" + u.why + ");";
        workspace_->panels().status = line;
    }
    Result<render::RenderScene> built = render::scene_from_world(workspace_->composed().world, meshes.meshes);
    if (!built) {
        return std::unexpected(Error{built.error().code, "the scene would not draw: " + built.error().context});
    }
    base_ = std::move(*built);
    look_.box_mesh = static_cast<uint32_t>(base_.meshes.size());
    base_.meshes.push_back(make_box_mesh());
    look_.sphere_mesh = static_cast<uint32_t>(base_.meshes.size());
    base_.meshes.push_back(make_sphere_mesh());
    look_.disc_mesh = static_cast<uint32_t>(base_.meshes.size());
    base_.meshes.push_back(make_cylinder_mesh());
    look_.body_material = static_cast<uint32_t>(base_.materials.size());
    base_.materials.push_back(detail::lambert(0.35f, 0.37f, 0.40f));
    look_.nose_material = static_cast<uint32_t>(base_.materials.size());
    base_.materials.push_back(detail::lambert(0.85f, 0.15f, 0.10f));
    look_.rotor_material = static_cast<uint32_t>(base_.materials.size());
    base_.materials.push_back(detail::lambert(0.12f, 0.12f, 0.14f));
    selected_material_ = static_cast<uint32_t>(base_.materials.size());
    base_.materials.push_back(detail::lambert(0.29f, 0.56f, 0.89f));  // the theme's accent
    // N12: each model with parts, prepared once. One that won't prepare draws
    // as its layout, and says why (announced, never silent).
    prepared_.clear();
    has_csg_ = false;
    for (const vehicles::ModelType& m : workspace_->documents().scene.desc().models) {
        if (m.parts.empty()) continue;
        Result<render_parts::PreparedParts> p = render_parts::prepare_parts(m);
        if (!p) {
            workspace_->panels().status = "the model '" + m.name + "' draws as its layout: " + p.error().context;
            continue;
        }
        has_csg_ = has_csg_ || has_csg_pieces(*p);
        prepared_.emplace_back(m.name, std::move(*p));
    }
    options_.ground_grid = true;
    options_.overlays = true;  // the selection's box
    drawn_composition_ = workspace_->composition();
    // Uploaded with the vehicles bound, so every later frame's scene holds the
    // same meshes and only their transforms move (Rendering, 2026-10-19).
    draw_items();
    if (gpu_) {
        if (Result<void> up = gpu_->upload_scene(scene_); !up) {
            return std::unexpected(Error{up.error().code, "re-upload failed: " + up.error().context});
        }
        csg_gate_.note_uploaded(scene_);
        ++scene_uploads_;
    }
    return {};
}

// The vehicles where they are (the run's, or their starts), the selected one
// in the accent colour, and a box around the selection.
void EditorSession::draw_items() {
    const editor::EditorWorkspace& w = *workspace_;
    const scene::SceneDesc& s = w.documents().scene.desc();
    const editor::Selection& selected = w.panels().selection;
    scene_ = base_;  // the vehicles' parts are bound into statics, so each frame starts from the base
    std::optional<render::Aabb> box;
    for (const scene::SceneVehicle& v : s.vehicles) {
        const vehicles::ModelType* model = nullptr;
        for (const vehicles::ModelType& m : s.models) {
            if (m.name == v.model) model = &m;
        }
        if (model == nullptr) continue;
        glm::vec3 pos = v.start.pos;
        glm::quat orient = v.start.orient;
        // L7c2: its props turned by the Run's azimuths while the Run has it,
        // else by Run air's when it is the air's drone; still otherwise.
        std::span<const float> omega;
        std::span<const float> psi;
        if (w.run() != nullptr) {
            if (const std::optional<FrameState> now = w.run()->state_of(v.name)) {
                pos = now->pos;
                orient = now->orient;
                omega = w.run()->rotor_omega(v.name);
                psi = w.run()->blade_azimuth(v.name);
            }
        }
        if (psi.empty() && air_frame_ && air_frame_->vehicle == v.name) {
            omega = air_frame_->rotor_omega;
            psi = air_frame_->psi;
        }
        const bool is_selected = selected.kind == editor::Selection::Kind::object && selected.name == v.name;
        VehicleLook look = look_;
        if (is_selected) look.body_material = selected_material_;
        // N12: its parts, where it has them; its layout otherwise, or when the
        // parts won't bind (the reason in the status).
        bool drawn = false;
        for (const auto& [name, prepared] : prepared_) {
            if (name != model->name) continue;
            render_parts::PartsLook parts;
            parts.body = look.body_material;
            parts.rotor = look_.rotor_material;
            parts.porous = look.body_material;
            parts.object_name = v.name;  // segmentation: each drone its own colour, not its model's
            if (Result<void> bound = append_vehicle_parts(scene_, prepared, *model, pos, orient, omega, psi, parts);
                bound) {
                drawn = true;
            } else {
                workspace_->panels().status = "'" + v.name + "' draws as its layout: " + bound.error().context;
            }
        }
        if (!drawn) {
            append_vehicle_items(scene_.dynamics, look, *model, pos, orient, 2.0f * w.records().contacts.proxy_radius,
                                 is_selected ? selected_material_ : look_.body_material);
        }
        if (is_selected) {
            const glm::vec3 reach(editor::detail::reach_of(*model));
            box = render::Aabb{pos - reach, pos + reach};
        }
    }
    if (selected.kind == editor::Selection::Kind::object && !box) {
        if (const scene::SceneAsset* a = editor::EditorWorkspace::find_asset(s, selected.name)) box = asset_box(*a);
    }
    // No selection: a box of no size, which draws nothing.
    scene_.bounds = box.value_or(render::Aabb{});
}

void EditorSession::set_keymap(keys::Loaded loaded) {
    input_.emplace(std::move(loaded));
    editor::EditorPanels& p = workspace_->panels();
    p.pilot_help = input_->pilot_help();
    p.mode_key = input_->mode_key();
    p.input_mode = std::string(keys::mode_name(input_->mode()));
    std::string said;
    for (const std::string& w : input_->warnings()) said += (said.empty() ? "" : "; ") + w;
    if (!said.empty()) p.status = said;
}

Result<void> EditorSession::frame(const FrameInput& raw, float dt) {
    // The keys the window read become the fields the rest of the frame acts on, through the keymap (editor_input.hpp).
    const FrameInput in = input_ ? input_->apply(raw) : raw;
    camera_.apply(in, dt);
    editor::EditorWorkspace& w = *workspace_;

    if (in.tool_move_pressed) w.panels().tool = editor::GizmoTool::move;
    if (in.tool_rotate_pressed) w.panels().tool = editor::GizmoTool::rotate;
    if (in.tool_scale_pressed) w.panels().tool = editor::GizmoTool::scale;

    // The ray under the cursor (measured from the view's corner, at the
    // view's size). A press on a gizmo handle starts a drag; any other press
    // picks or places. A drag is one undo step (EditorWorkspace::drag()).
    const ViewportRect view = sink_->viewport();
    const render::Camera cam = camera_.to_render_camera();
    const std::optional<Ray> ray =
        view.empty() ? std::nullopt
                     : std::optional<Ray>(ray_from_screen(cam, in.mouse_x, in.mouse_y, view.width, view.height));
    if (drag_) {
        if (in.left_down && ray) {
            editor::Snap snap;
            snap.on = w.panels().snap != in.snap_held;
            if (const std::optional<editor::SceneEdit> e = pose_edit(drag_->update(ray->origin, ray->direction, snap))) {
                w.drag(*e);
            }
        }
        if (in.left_release || !in.left_down) {
            w.end_drag();
            drag_.reset();
        }
    } else {
        const std::optional<editor::GizmoPose> target = gizmo_target();
        hot_ = target && ray && !in.ui_captured_mouse
                   ? editor::gizmo_hit(w.panels().tool, cam, target->position, ray->origin, ray->direction)
                   : editor::GizmoHandle{};
        if (in.left_click && !in.ui_captured_mouse && ray) {
            if (hot_.kind != editor::GizmoHandle::Kind::none) {
                drag_ = editor::GizmoDrag::begin(hot_, *target, ray->origin, ray->direction);
            } else {
                w.click(ray->origin, ray->direction);
            }
        }
    }
    if (!in.ui_captured_keyboard) {
        if (in.delete_pressed) w.key_delete();
        if (in.duplicate_pressed) w.key_duplicate();
        if (in.frame_pressed) {
            if (const std::optional<editor::Framing> f = w.selection_framing()) camera_.frame(f->centre, f->radius);
        }
    }
    // What the panels queued while the last frame drew them.
    w.apply_panels();
    if (input_) {
        if (w.panels().mode_toggle) {
            w.panels().mode_toggle = false;
            input_->toggle_mode();
        }
        // Play is Scene mode; Stop gives back the mode and the camera pose from before it (BLD-406).
        input_->run_state(w.run() != nullptr || w.air() != nullptr, camera_);
        w.panels().input_mode = std::string(keys::mode_name(input_->mode()));
    }
    if (const std::optional<render::ViewBase> mode = w.panels().mode_request) {
        w.panels().mode_request.reset();
        // A refusal keeps what the view draws and is shown verbatim (INT-2).
        if (Result<void> chosen = editor::choose_mode(view_, *mode, view_backend(), view_inputs()); !chosen) {
            w.panels().status = chosen.error().context;
        }
    }

    // The pilot's keys (N17), every frame: none while ImGui has the keyboard,
    // so a released arrow levels the drone.
    flight::PilotKeys keys;
    if (!in.ui_captured_keyboard) {
        keys.arm_pressed = in.arm_pressed;
        keys.throttle = in.throttle;
        keys.pitch = in.attitude_pitch;
        keys.roll = in.attitude_roll;
        keys.yaw = in.attitude_yaw;
        keys.level_pressed = in.level_pressed;
    }
    w.pilot_keys(keys, dt);

    const auto p0 = std::chrono::steady_clock::now();
    w.advance(dt);
    const float physics_ms = ms_since(p0);

    if (w.composition() != drawn_composition_) {
        if (Result<void> rebuilt = rebuild_scene(); !rebuilt) return rebuilt;
    }
    draw_items();
    if (gpu_ && has_csg_ && csg_gate_.needs_upload(scene_)) {
        // A CSG-root piece marches at the pose it was uploaded with: upload when a subtree moved or was edited, not every frame.
        if (Result<void> up = gpu_->upload_scene(scene_); !up) {
            return std::unexpected(Error{up.error().code, "re-upload failed: " + up.error().context});
        }
        csg_gate_.note_uploaded(scene_);
        ++scene_uploads_;
    }
    // Run air's frame (INT-15, §9): the last the worker handed over, its
    // volume already where the drone is placed; the band's speed by the
    // sandbox's clock, never the run's.
    air_frame_ = w.air() != nullptr ? w.air()->latest() : nullptr;
    w.panels().flight = w.air() != nullptr && air_frame_ ? editor::flight_rows(air_frame_->flight)
                                                         : std::vector<editor::FlightRow>{};
    w.panels().turbulence_line = w.air() != nullptr && air_frame_ ? air_frame_->turbulence_line : std::string{};
    if (w.air() == nullptr) {
        air_speed_ = editor::AirSpeed{};
        w.panels().air_band.clear();
    } else {
        if (air_frame_) {
            air_speed_.frame(air_frame_->frames, air_frame_->t_s,
                             std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count());
        }
        // L17: the band states the run's level and its share of real time.
        const std::string speed = std::string(editor::air_level_name(w.air()->level())) + ": " + air_speed_.line();
        w.panels().air_band = editor::air_band(speed, air_frame_ ? air_frame_->run_label : std::string{},
                                               w.air()->backend());
    }
    // Run air's default view (§5): the vortex cores (once there are any) and
    // streamlines seeded under each disc, over the chosen base, as the tour's
    // airflow chapter draws them; no flow layers once the air stops.
    view_.spec.layers = air_frame_ ? airflow::airflow_view(air_frame_->volume, air_frame_->probes,
                                                           air_frame_->speed_top)
                                         .layers
                                   : std::vector<render::FlowViewSpec>{};
    // The view's mode into the scene and options, and the menu for its
    // backend and inputs (N19), with Run air's volume when there is one.
    last_view_ = ViewDrawn{};
    if (Result<void> shown = editor::apply_to(view_, air_frame_ ? &air_frame_->volume : nullptr, view_backend(),
                                              view_inputs(), scene_, options_, view_cache_);
        !shown) {
        return shown;
    }
    last_view_.applied = true;
    last_view_.base = view_.refusal.empty() ? view_.spec.base : render::ViewBase::shaded;
    if (background_only_) {
        scene_.statics.clear();
        scene_.dynamics.clear();
        scene_.csg_subtrees.clear();
        scene_.bounds = render::Aabb{};
    }
    w.panels().modes = editor::mode_menu(view_, view_backend(), view_inputs());
    w.panels().legends = view_.legends;
    w.panels().view_note = view_.refusal;
    w.panels().base_legend = view_.base_legend;

    if (view.empty()) return {};  // minimised: the run keeps stepping
    const render::Camera rc = camera_.to_render_camera();
    // The gizmo, on the selection where it is now (after this frame's edits).
    const std::optional<editor::GizmoPose> target = gizmo_target();
    const editor::GizmoHandle shown = drag_ ? drag_->handle() : hot_;
    std::vector<editor::GizmoLine> lines =
        target ? editor::gizmo_lines(w.panels().tool, rc, view.width, view.height, target->position, shown)
               : std::vector<editor::GizmoLine>{};
    // Each airflow region's box around its drone (INT-15, T1).
    if (w.panels().scene != nullptr) {
        const std::vector<editor::GizmoLine> boxes =
            editor::region_box_lines(*w.panels().scene, rc, view.width, view.height);
        lines.insert(lines.begin(), boxes.begin(), boxes.end());
    }
    // BLD-308: the selected asset's wire box, under the gizmo. On the OpenGL path only: the CPU path draws the scene's bounds, the same
    // selection, as its own overlay (so there the box would be drawn twice).
    if (gpu_ && w.panels().scene != nullptr) {
        last_view_.selection_box =
            editor::selection_box_lines(*w.panels().scene, w.panels().selection, rc, view.width, view.height);
        lines.insert(lines.begin(), last_view_.selection_box.begin(), last_view_.selection_box.end());
    }
    // L82: the selected vehicle's contact shape, where its body is (the run's state while it runs).
    if (const std::optional<editor::EditorWorkspace::ShapeView> shape = w.selected_shape()) {
        const std::vector<editor::GizmoLine> wire =
            editor::shape_view_lines(*shape->model, shape->design, rc, view.width, view.height);
        lines.insert(lines.begin(), wire.begin(), wire.end());
    }
    sink_->set_view_lines(std::move(lines));
    // SL10: the HUD names what the active path does not draw.
    // Run air's pressure line, then the gap (airflow::status_line()), or why
    // the air stopped, in the warning tone.
    const std::string gap = gpu_ ? render_gap_line(GpuRenderer::unhonoured(options_)) : std::string{};
    if (air_frame_ && !air_frame_->error.empty()) {
        sink_->set_status_line(air_frame_->error, true);
    } else if (air_frame_) {
        const airflow::StatusLine status = airflow::status_line(air_frame_->pressure_line, gap);
        sink_->set_status_line(status.text, status.warning);
    } else {
        sink_->set_status_line(gap);
    }
    if (gpu_) {
        for (const std::string_view name : GpuRenderer::unhonoured(options_)) {
            if (!last_view_.unhonoured.empty()) last_view_.unhonoured += ", ";
            last_view_.unhonoured += name;
        }
    }
    const auto r0 = std::chrono::steady_clock::now();
    if (gpu_) {
        sink_->begin_gpu_frame();
        if (const Result<void> drew = gpu_->draw(scene_, rc, options_, view.width, view.height); !drew) {
            return std::unexpected(Error{drew.error().code, "GPU draw failed: " + drew.error().context});
        }
        sink_->present_overlay(ms_since(r0), physics_ms);
        last_view_.drawn = true;
    } else {
        sink_->note_physics_ms(physics_ms);
        if (!render_frame(scene_, rc, view.width, view.height, options_, pixels_, *sink_)) {
            return std::unexpected(Error{Code::internal, "the CPU render failed (see above)"});
        }
        sink_->note_render_ms(ms_since(r0));
        last_view_.drawn = true;
    }
    return {};
}

}  // namespace spade::sandbox
