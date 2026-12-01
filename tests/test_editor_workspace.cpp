// The editor's workspace: what the window's panels ask for, applied to the
// documents and the run (editor plan Task 10, step c). Display-free.
//
// The panels only read and queue (INT-2): an edit, a toolbar command, a click
// in the view. The workspace decides. A refusal changes nothing and is shown
// verbatim in the status line.

#include <gtest/gtest.h>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <optional>
#include <string>

#include <glm/glm.hpp>

#include "../sandbox/editor_workspace.hpp"
#include "../sandbox/pilot_keys.hpp"
#include "analysis/case.hpp"
#include "vehicles/propulsion_steady.hpp"
#include "editor_test_support.hpp"

namespace {

namespace ed = spade::sandbox::editor;
namespace support = spade::sandbox::editor::test;
using ed::Command;
using ed::Selection;

const glm::vec3 kDown(0.0f, -1.0f, 0.0f);
const glm::vec3 kForward(0.0f, 0.0f, -1.0f);

[[nodiscard]] std::unique_ptr<ed::EditorWorkspace> hover() {
    spade::Result<ed::OpenedScene> opened = ed::open_scene(support::hover_scene());
    EXPECT_TRUE(opened.has_value()) << (opened ? "" : opened.error().context);
    spade::Result<std::unique_ptr<ed::EditorWorkspace>> w = ed::EditorWorkspace::create(std::move(*opened));
    EXPECT_TRUE(w.has_value()) << (w ? "" : w.error().context);
    return w ? std::move(*w) : nullptr;
}

[[nodiscard]] const spade::scene::SceneDesc& scene_of(const ed::EditorWorkspace& w) {
    return w.documents().scene.desc();
}

[[nodiscard]] glm::vec3 quad_start(const ed::EditorWorkspace& w) { return scene_of(w).vehicles.at(0).start.pos; }

void command(ed::EditorWorkspace& w, Command c) {
    w.panels().commands.push_back(c);
    w.apply_panels();
}

[[nodiscard]] Selection object(std::string name) { return Selection{Selection::Kind::object, std::move(name)}; }

}  // namespace

TEST(EditorWorkspace, TheHierarchyIsTheSceneTheWorldThenTheObjects) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    w->refresh_panels();
    const auto& rows = w->panels().hierarchy;
    ASSERT_EQ(rows.size(), 3u);
    EXPECT_EQ(rows[0].target.kind, Selection::Kind::scene);
    EXPECT_EQ(rows[1].target.kind, Selection::Kind::world);
    EXPECT_EQ(rows[2].target, object("hover_quad_0"));
}

TEST(EditorWorkspace, AQueuedEditIsAppliedOnceAndARefusalIsShownVerbatim) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    spade::VehicleSpawn moved = scene_of(*w).vehicles.at(0).start;
    moved.pos.x += 1.0f;
    w->panels().pending.push_back(ed::SetVehicleStart{"hover_quad_0", moved});
    w->apply_panels();
    EXPECT_EQ(scene_of(*w).vehicles.at(0).start.pos, moved.pos);
    EXPECT_TRUE(w->panels().pending.empty());
    EXPECT_TRUE(w->panels().status.empty()) << w->panels().status;

    const std::string before = support::text_of(scene_of(*w));
    w->panels().pending.push_back(ed::RemoveObject{"nobody"});
    w->apply_panels();
    EXPECT_NE(w->panels().status.find("'nobody'"), std::string::npos) << w->panels().status;
    EXPECT_EQ(support::text_of(scene_of(*w)), before);
}

TEST(EditorWorkspace, AClickSelectsWhatIsUnderItAndTheGroundClearsIt) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    w->click(quad_start(*w) + glm::vec3(0.0f, 0.0f, 6.0f), kForward);
    EXPECT_EQ(w->panels().selection, object("hover_quad_0"));
    w->click(glm::vec3(-10.0f, 5.0f, -10.0f), kDown);
    EXPECT_EQ(w->panels().selection.kind, Selection::Kind::none);
}

TEST(EditorWorkspace, AnArmedItemIsPlacedRestingWhereTheClickMeetsTheGround) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    w->refresh_panels();
    const auto& library = w->panels().library;
    for (std::size_t i = 0; i < library.size(); ++i) {
        if (library[i].name == "Box") w->panels().armed = i;
    }
    ASSERT_TRUE(w->panels().armed.has_value());
    w->click(glm::vec3(4.0f, 5.0f, 4.0f), kDown);
    ASSERT_EQ(scene_of(*w).assets.size(), 1u);
    const glm::vec3 at = scene_of(*w).assets[0].pose.position;
    EXPECT_NEAR(at.x, 4.0f, 1e-4f);
    EXPECT_NEAR(at.y, 0.5f, 1e-2f);  // a unit box rests on the ground at y = 0
    EXPECT_NEAR(at.z, 4.0f, 1e-4f);
    EXPECT_FALSE(w->panels().armed.has_value());
    EXPECT_EQ(w->panels().selection, object("box"));
    command(*w, Command::undo);
    EXPECT_TRUE(scene_of(*w).assets.empty());
}

// L82: the selected vehicle's contact shape and where its design frame is, for the viewport's wireframe.
TEST(EditorWorkspace, TheSelectedVehiclesShapeIsOfferedForTheWireframe) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    const std::string quad = scene_of(*w).vehicles.at(0).name;
    EXPECT_FALSE(w->selected_shape().has_value()) << "nothing selected";

    w->panels().selection = object(quad);
    EXPECT_FALSE(w->selected_shape().has_value()) << "a vehicle with no shape draws nothing";

    w->panels().pending.push_back(ed::SetModelShape{quad, spade::physics::sphere_shape(0.1f)});
    w->apply_panels();
    ASSERT_TRUE(w->panels().status.empty() || w->panels().status.find("refus") == std::string::npos) << w->panels().status;
    const auto shown = w->selected_shape();
    ASSERT_TRUE(shown.has_value());
    ASSERT_NE(shown->model, nullptr);
    EXPECT_TRUE(shown->model->shape.has_value());
    EXPECT_EQ(shown->design.pos, quad_start(*w)) << "at its start pose until a run moves it";

    w->panels().selection = Selection{Selection::Kind::world, {}};
    EXPECT_FALSE(w->selected_shape().has_value()) << "the world is not a vehicle";
}

TEST(EditorWorkspace, RunPauseStepAndStop) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    command(*w, Command::run);
    ASSERT_NE(w->run(), nullptr) << w->panels().status;
    EXPECT_EQ(w->run()->tick(), 0u);
    w->advance(0.1f);  // 25 steps of 4 ms
    EXPECT_EQ(w->run()->tick(), 25u);
    command(*w, Command::pause);
    w->advance(0.1f);
    EXPECT_EQ(w->run()->tick(), 25u);
    command(*w, Command::step);
    EXPECT_GT(w->run()->tick(), 25u);
    command(*w, Command::stop);
    EXPECT_EQ(w->run(), nullptr);
}

TEST(EditorWorkspace, UndoAndRedoFollowTheOrderOfEditsAcrossSceneAndWorld) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    spade::Environment windy = w->documents().world.desc().environment;
    windy.wind = glm::vec3(2.0f, 0.0f, 0.0f);
    w->panels().pending_world.push_back(ed::SetEnvironment{windy});
    w->apply_panels();
    spade::VehicleSpawn moved = scene_of(*w).vehicles.at(0).start;
    const glm::vec3 start = moved.pos;
    moved.pos.x += 1.0f;
    w->panels().pending.push_back(ed::SetVehicleStart{"hover_quad_0", moved});
    w->apply_panels();

    command(*w, Command::undo);  // the scene edit, the later one
    EXPECT_EQ(scene_of(*w).vehicles.at(0).start.pos, start);
    EXPECT_EQ(w->documents().world.desc().environment.wind, windy.wind);
    command(*w, Command::undo);  // then the world's
    EXPECT_EQ(w->documents().world.desc().environment.wind, glm::vec3(0.0f));
    command(*w, Command::redo);
    EXPECT_EQ(w->documents().world.desc().environment.wind, windy.wind);
    EXPECT_EQ(scene_of(*w).vehicles.at(0).start.pos, start);
    command(*w, Command::redo);
    EXPECT_EQ(scene_of(*w).vehicles.at(0).start.pos, moved.pos);
}

TEST(EditorWorkspace, AnEditWhileRunningKeepsTheRunGoing) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    command(*w, Command::run);
    w->advance(0.2f);
    ASSERT_NE(w->run(), nullptr);
    const uint64_t tick = w->run()->tick();
    w->refresh_panels();
    for (std::size_t i = 0; i < w->panels().library.size(); ++i) {
        if (w->panels().library[i].name == "Box") w->panels().armed = i;
    }
    w->click(glm::vec3(3.0f, 5.0f, 3.0f), kDown);
    ASSERT_EQ(scene_of(*w).assets.size(), 1u);
    ASSERT_NE(w->run(), nullptr) << w->panels().status;
    EXPECT_EQ(w->run()->tick(), tick);  // carried, not restarted (Task 7)
    EXPECT_TRUE(w->panels().status.empty()) << w->panels().status;
}

TEST(EditorWorkspace, DeleteRemovesTheSelectionAndClearsIt) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    w->click(quad_start(*w) + glm::vec3(0.0f, 0.0f, 6.0f), kForward);
    ASSERT_EQ(w->panels().selection, object("hover_quad_0"));
    w->key_delete();
    EXPECT_TRUE(scene_of(*w).vehicles.empty());
    EXPECT_EQ(w->panels().selection.kind, Selection::Kind::none);
}

TEST(EditorWorkspace, ASelectionThatUndoRemovesIsCleared) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    w->refresh_panels();
    for (std::size_t i = 0; i < w->panels().library.size(); ++i) {
        if (w->panels().library[i].name == "Sphere") w->panels().armed = i;
    }
    w->click(glm::vec3(2.0f, 5.0f, 2.0f), kDown);
    ASSERT_EQ(w->panels().selection, object("sphere"));
    command(*w, Command::undo);
    EXPECT_EQ(w->panels().selection.kind, Selection::Kind::none);
}

// F frames the selection: a vehicle within its reach, an asset within its box.
TEST(EditorWorkspace, TheSelectionsFramingSurroundsIt) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    EXPECT_FALSE(w->selection_framing().has_value());  // nothing selected
    w->click(quad_start(*w) + glm::vec3(0.0f, 0.0f, 6.0f), kForward);
    const std::optional<ed::Framing> drone = w->selection_framing();
    ASSERT_TRUE(drone.has_value());
    EXPECT_EQ(drone->centre, quad_start(*w));
    EXPECT_GT(drone->radius, 0.25f);  // its arms and rotors
    EXPECT_LT(drone->radius, 0.5f);
    w->panels().selection = Selection{Selection::Kind::world, {}};
    EXPECT_FALSE(w->selection_framing().has_value());
}

// The File menu's scene picker (Task 11): opened on a built-in scene, the
// workspace lists the built-in scenes, the open one among them.
TEST(EditorWorkspace, TheFileMenuListsTheBuiltInScenes) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    const auto& sources = w->panels().sources;
    ASSERT_FALSE(sources.empty());
    const bool lists_hover = std::any_of(sources.begin(), sources.end(), [](const ed::SceneSource& s) {
        return s.name == "hover" && s.kind == ed::SceneSource::Kind::builtin;
    });
    EXPECT_TRUE(lists_hover);
}

// The gizmo's drag: however many poses one drag passes through, it is one
// undo step; the next drag is a step of its own.
TEST(EditorWorkspace, OneDragIsOneUndoStep) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    const std::string quad = scene_of(*w).vehicles.at(0).name;
    const auto start = scene_of(*w).vehicles.at(0).start;
    w->panels().selection = object(quad);
    for (int i = 1; i <= 3; ++i) {
        auto moved = start;
        moved.pos.x += 0.1f * static_cast<float>(i);
        w->drag(ed::SetVehicleStart{quad, moved});
    }
    w->end_drag();
    const float dragged = quad_start(*w).x;
    EXPECT_NEAR(dragged, start.pos.x + 0.3f, 1e-6f);
    command(*w, Command::undo);
    EXPECT_EQ(quad_start(*w), start.pos);
    command(*w, Command::redo);
    EXPECT_EQ(quad_start(*w).x, dragged);

    auto again = start;
    again.pos.z += 1.0f;
    w->drag(ed::SetVehicleStart{quad, again});
    w->end_drag();
    command(*w, Command::undo);
    EXPECT_EQ(quad_start(*w).x, dragged);
    EXPECT_EQ(quad_start(*w).z, start.pos.z);
}

// The panel lists the default library, in its order (INT-14, Q3a): the
// built-in items left it.
TEST(EditorWorkspace, ItsLibraryIsTheDefaultLibrary) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    const ed::LibraryLoad load =
        ed::load_library_items(std::filesystem::path(SPADE_ASSETS_DIR) / "library" / "library.yaml");
    ASSERT_FALSE(load.items.empty());
    EXPECT_TRUE(w->panels().library_problems.empty()) << w->panels().library_problems.front();
    const auto& library = w->panels().library;
    ASSERT_EQ(library.size(), load.items.size());
    for (std::size_t i = 0; i < library.size(); ++i) {
        EXPECT_EQ(library[i].name, load.items[i].name);
        EXPECT_EQ(library[i].category, load.items[i].category);
    }
}

// Load from file adds the file's item to the panel and arms it, as an entry
// is armed; the click places it.
TEST(EditorWorkspace, LoadFromFileArmsTheFilesItem) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    const std::size_t before = w->panels().library.size();
    w->panels().item_path =
        (std::filesystem::path(SPADE_ASSETS_DIR) / "library" / "obstacles" / "gate.object.yaml").string();
    command(*w, Command::load_item);
    ASSERT_EQ(w->panels().library.size(), before + 1) << w->panels().status;
    ASSERT_TRUE(w->panels().armed.has_value());
    EXPECT_EQ(*w->panels().armed, before);
    EXPECT_EQ(w->panels().library.back().category, "from file");
    w->click(glm::vec3(4.0f, 5.0f, 4.0f), kDown);
    ASSERT_EQ(scene_of(*w).assets.size(), 1u) << w->panels().status;
    EXPECT_EQ(scene_of(*w).assets[0].name, "gate");
}

// Save to library (EDT-020): the selection goes into the project library,
// <the scene's folder>/library/, and the panel lists it after the default
// library's items, then and when the scene is opened again.
TEST(EditorWorkspace, SaveToLibrarySavesTheSelectionAndThePanelListsItAfterTheDefaultLibrary) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    const support::TempDir tmp;
    const std::filesystem::path mine = tmp.path() / "hover.scene.yaml";
    w->panels().path = mine.string();
    command(*w, Command::save_as);
    ASSERT_TRUE(std::filesystem::exists(mine)) << w->panels().status;
    const std::size_t before = w->panels().library.size();
    w->panels().selection = object("hover_quad_0");
    command(*w, Command::save_to_library);
    ASSERT_EQ(w->panels().library.size(), before + 1) << w->panels().status;
    EXPECT_EQ(w->panels().library.back().name, "hover_quad_0");
    EXPECT_EQ(w->panels().library.back().category, "drones");
    EXPECT_TRUE(std::filesystem::exists(tmp.path() / "library" / "library.yaml"));
    EXPECT_NE(w->panels().status.find("hover_quad_0"), std::string::npos) << w->panels().status;

    w->panels().path = mine.string();
    command(*w, Command::open);
    ASSERT_EQ(w->panels().library.size(), before + 1) << "reopened: the default library, then the project's";
    EXPECT_EQ(w->panels().library.back().name, "hover_quad_0");
}

// In a built-in scene it is refused by name: the default library is never
// written. Without a selection there is nothing to save.
TEST(EditorWorkspace, SaveToLibraryInABuiltInSceneOrWithNothingSelectedIsRefusedByName) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    const std::size_t before = w->panels().library.size();
    w->panels().selection = object("hover_quad_0");
    command(*w, Command::save_to_library);
    EXPECT_EQ(w->panels().library.size(), before);
    EXPECT_NE(w->panels().status.find("built-in"), std::string::npos) << w->panels().status;
    EXPECT_FALSE(std::filesystem::exists(std::filesystem::path(SPADE_ASSETS_DIR) / "scenes" / "library"));

    w->panels().selection = Selection{};
    command(*w, Command::save_to_library);
    EXPECT_EQ(w->panels().library.size(), before);
    EXPECT_NE(w->panels().status.find("select"), std::string::npos) << w->panels().status;
}

// One that won't load is named in the status, and nothing is armed.
TEST(EditorWorkspace, LoadFromFileOfAnUnreadableFileIsNamed) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    const std::size_t before = w->panels().library.size();
    w->panels().item_path = "no/such.object.yaml";
    command(*w, Command::load_item);
    EXPECT_EQ(w->panels().library.size(), before);
    EXPECT_FALSE(w->panels().armed.has_value());
    EXPECT_NE(w->panels().status.find("no/such.object.yaml"), std::string::npos) << w->panels().status;
}

// ===========================================================================
// N17: THE PILOT. Run flies one drone through its chain (flight_controller.hpp)
// from the pilot's Controls (panels().pilot): the selection when Run starts if
// it is a drone with a chain, else the first such drone; every other chained
// drone sits disarmed, and a chainless one keeps its held spawn command. A
// chained drone starts disarmed, its rotors at exactly 0 (the lead's Q2, Q3).
// ===========================================================================

namespace {

// The library's reference quad placed resting at (x, 0, z); its vehicle's
// name (placing selects it).
[[nodiscard]] std::string place_reference_quad(ed::EditorWorkspace& w, float x, float z) {
    w.refresh_panels();
    for (std::size_t i = 0; i < w.panels().library.size(); ++i) {
        if (w.panels().library[i].name == "Reference quad (test fixture)") w.panels().armed = i;
    }
    EXPECT_TRUE(w.panels().armed.has_value());
    w.click(glm::vec3(x, 5.0f, z), kDown);
    return w.panels().selection.name;
}

[[nodiscard]] std::vector<float> rotor_speeds(const ed::EditorWorkspace& w, const std::string& vehicle) {
    std::vector<float> out;
    if (w.run() == nullptr) {
        ADD_FAILURE() << "not running";
        return out;
    }
    const std::optional<spade::VehicleRef> ref = w.run()->vehicle_ref(vehicle);
    if (!ref) {
        ADD_FAILURE() << "no vehicle " << vehicle;
        return out;
    }
    for (uint32_t i = 0; i < ref->rotor_count; ++i) {
        const spade::Result<const spade::vehicles::RotorRow*> row = w.run()->sim().rotor(*ref, i);
        EXPECT_TRUE(row.has_value());
        if (row) out.push_back((*row)->omega);
    }
    return out;
}

// The drone's idle speed: the arm rule's idle duty through its chain.
[[nodiscard]] float idle_speed(const ed::EditorWorkspace& w, const std::string& vehicle) {
    const spade::scene::SceneDesc& s = scene_of(w);
    std::string model;
    for (const spade::scene::SceneVehicle& v : s.vehicles) {
        if (v.name == vehicle) model = v.model;
    }
    const spade::vehicles::ModelType& m = support::model_named(s, model);
    if (!m.propulsion) {
        ADD_FAILURE() << vehicle << " has no chain";
        return 0.0f;
    }
    const spade::Result<spade::vehicles::DutyCommand> d = spade::vehicles::rotor_omega_for_duty(
        *m.propulsion, spade::analysis::kDefaultIdleDuty, w.documents().world.desc().environment.air_density,
        spade::analysis::kDefaultStateOfCharge);
    EXPECT_TRUE(d.has_value()) << (d ? "" : d.error().context);
    return d ? d->omega_cmd : 0.0f;
}

}  // namespace

TEST(EditorPilot, RunPilotsTheSelectedChainedDroneDisarmedAtRestAndArmingIdlesIt) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    const std::string quad = place_reference_quad(*w, 4.0f, 4.0f);
    ASSERT_FALSE(quad.empty()) << w->panels().status;
    command(*w, Command::run);
    ASSERT_NE(w->run(), nullptr) << w->panels().status;
    EXPECT_EQ(w->panels().pilot.vehicle, quad);
    EXPECT_FALSE(w->panels().pilot.controls.armed);
    w->advance(0.5f);
    for (const float s : rotor_speeds(*w, quad)) EXPECT_EQ(s, 0.0f) << "disarmed, at rest";

    w->panels().pilot.controls.armed = true;
    w->advance(0.5f);
    const float idle = idle_speed(*w, quad);
    ASSERT_GT(idle, 0.0f);
    for (const float s : rotor_speeds(*w, quad)) EXPECT_GE(s, 0.9f * idle) << "idle " << idle;
}

// Nothing selected: the first chained drone; selected: that one. Either way
// every other chained drone stays disarmed when the pilot arms.
TEST(EditorPilot, ThePilotIsTheSelectionElseTheFirstChainedDroneAndTheOthersStayDisarmed) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    const std::string first = place_reference_quad(*w, 4.0f, 4.0f);
    const std::string second = place_reference_quad(*w, -4.0f, 4.0f);
    ASSERT_NE(first, second);

    w->panels().selection = Selection{};
    command(*w, Command::run);
    ASSERT_NE(w->run(), nullptr) << w->panels().status;
    EXPECT_EQ(w->panels().pilot.vehicle, first);
    w->panels().pilot.controls.armed = true;
    w->advance(0.5f);
    for (const float s : rotor_speeds(*w, second)) EXPECT_EQ(s, 0.0f) << "not piloted: disarmed";
    for (const float s : rotor_speeds(*w, first)) EXPECT_GT(s, 0.0f);
    command(*w, Command::stop);
    EXPECT_FALSE(w->panels().pilot.controls.armed) << "stopping disarms";

    w->panels().selection = object(second);
    command(*w, Command::run);
    ASSERT_NE(w->run(), nullptr) << w->panels().status;
    EXPECT_EQ(w->panels().pilot.vehicle, second);
}

// The hover scene's own quad has no chain: nothing is piloted, the panel says
// why, and its rotors keep the speed it was spawned holding.
TEST(EditorPilot, AChainlessDroneIsNotPilotedAndKeepsItsHeldSpeed) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    const float held = scene_of(*w).vehicles.at(0).start.rotor_omega;
    command(*w, Command::run);
    ASSERT_NE(w->run(), nullptr) << w->panels().status;
    EXPECT_TRUE(w->panels().pilot.vehicle.empty());
    EXPECT_NE(w->panels().pilot.why_not.find("propulsion chain"), std::string::npos) << w->panels().pilot.why_not;
    w->advance(0.5f);
    for (const float s : rotor_speeds(*w, "hover_quad_0")) EXPECT_NEAR(s, held, 1e-3f * std::max(1.0f, held));
}

// An edit while flying rebuilds the run but carries the drone: its rotors
// keep turning and the pilot stays armed (never zeroed as a fresh start is).
TEST(EditorPilot, AnEditWhileFlyingKeepsThePilotedDronesRotorsTurning) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    const std::string quad = place_reference_quad(*w, 4.0f, 4.0f);
    command(*w, Command::run);
    ASSERT_NE(w->run(), nullptr) << w->panels().status;
    w->panels().pilot.controls.armed = true;
    w->advance(0.5f);
    for (std::size_t i = 0; i < w->panels().library.size(); ++i) {
        if (w->panels().library[i].name == "Box") w->panels().armed = i;
    }
    w->click(glm::vec3(-3.0f, 5.0f, -3.0f), kDown);
    ASSERT_NE(w->run(), nullptr) << w->panels().status;
    EXPECT_TRUE(w->panels().pilot.controls.armed);
    EXPECT_EQ(w->panels().pilot.vehicle, quad);
    w->advance(0.04f);
    const float idle = idle_speed(*w, quad);
    for (const float s : rotor_speeds(*w, quad)) EXPECT_GE(s, 0.8f * idle) << "carried, not spun down";
}

// The pilot's keys act only while Run flies a drone: not before Run, and not
// when nothing is piloted (the window passes them only when ImGui doesn't
// have the keyboard).
TEST(EditorPilot, ThePilotsKeysActOnlyWhileRunFliesADrone) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    spade::sandbox::flight::PilotKeys space;
    space.arm_pressed = true;
    w->pilot_keys(space, 0.004f);
    EXPECT_FALSE(w->panels().pilot.controls.armed) << "not running";

    command(*w, Command::run);
    ASSERT_TRUE(w->panels().pilot.vehicle.empty());
    w->pilot_keys(space, 0.004f);
    EXPECT_FALSE(w->panels().pilot.controls.armed) << "nothing piloted";
    command(*w, Command::stop);

    const std::string quad = place_reference_quad(*w, 4.0f, 4.0f);
    command(*w, Command::run);
    ASSERT_EQ(w->panels().pilot.vehicle, quad);
    w->pilot_keys(space, 0.004f);
    EXPECT_TRUE(w->panels().pilot.controls.armed);
}

// The throttle keys move the level in SIMULATION time: a paused Run is none, so a held key changes nothing until it resumes.
TEST(EditorPilot, TheThrottleKeysMoveNothingWhileTheRunIsPaused) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    const std::string quad = place_reference_quad(*w, 4.0f, 4.0f);
    command(*w, Command::run);
    ASSERT_EQ(w->panels().pilot.vehicle, quad);
    spade::sandbox::flight::PilotKeys up;
    up.throttle = 1.0f;
    command(*w, Command::pause);
    w->pilot_keys(up, 1.0f);
    EXPECT_EQ(w->panels().pilot.controls.throttle, 0.0f) << "paused";
    command(*w, Command::resume);
    w->pilot_keys(up, 1.0f);
    EXPECT_NEAR(w->panels().pilot.controls.throttle, spade::editing::keymap::kThrottleRatePerSecond, 1e-5f) << "running";
}

// The Pilot section's buttons: Arm toggles arming, Level levels the tilt.
TEST(EditorPilot, TheArmAndLevelCommandsActOnThePilot) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    const std::string quad = place_reference_quad(*w, 4.0f, 4.0f);
    command(*w, Command::run);
    ASSERT_EQ(w->panels().pilot.vehicle, quad);
    command(*w, Command::arm);
    EXPECT_TRUE(w->panels().pilot.controls.armed);
    w->panels().pilot.controls.pitch_deg = -20.0f;
    w->panels().pilot.controls.roll_deg = 5.0f;
    command(*w, Command::level);
    EXPECT_EQ(w->panels().pilot.controls.pitch_deg, 0.0f);
    EXPECT_EQ(w->panels().pilot.controls.roll_deg, 0.0f);
    command(*w, Command::arm);
    EXPECT_FALSE(w->panels().pilot.controls.armed);
}

// INT-14's grades: an inspected library part stays in the inspector until
// anything in the scene is selected (the lead's Q1, 2026-10-22).
TEST(EditorWorkspace, ASelectionEndsAPartsInspection) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    std::optional<std::size_t> part;
    for (std::size_t i = 0; i < w->panels().library.size() && !part; ++i) {
        if (w->panels().library[i].kind == ed::LibraryItem::Kind::part) part = i;
    }
    ASSERT_TRUE(part.has_value()) << "the default library has parts (L4)";
    ASSERT_TRUE(ed::inspect_item(w->panels(), *part));
    w->apply_panels();
    EXPECT_EQ(w->panels().inspected, part);
    w->panels().selection = ed::Selection{ed::Selection::Kind::scene, ""};
    w->apply_panels();
    EXPECT_FALSE(w->panels().inspected.has_value());
    EXPECT_EQ(w->panels().selection.kind, ed::Selection::Kind::scene);
}

// A library drone with its sidecar (L5) is inspected as a part is, the
// inspection kept while nothing is selected and ended by a selection.
TEST(EditorWorkspace, ASelectionEndsADronesInspection) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    std::optional<std::size_t> drone;
    for (std::size_t i = 0; i < w->panels().library.size() && !drone; ++i) {
        if (w->panels().library[i].sources) drone = i;
    }
    ASSERT_TRUE(drone.has_value()) << "the default library's drones have sidecars (L5)";
    ASSERT_TRUE(ed::inspect_item(w->panels(), *drone));
    w->apply_panels();
    EXPECT_EQ(w->panels().inspected, drone);
    w->panels().selection = ed::Selection{ed::Selection::Kind::scene, ""};
    w->apply_panels();
    EXPECT_FALSE(w->panels().inspected.has_value());
}

// ===========================================================================
// T3 of the editor's airflow run (INT-15; the plan's §1, D1 and §9): "Run
// air" runs the selected drone's region on the worker, its drone held and
// flown by the Pilot section; Stop ends it. The rest of the scene is not
// simulated; a change to the scene stops the air, whose drone was placed
// where the scene had it at Run air.
// ===========================================================================

namespace {

// The reference quad placed and selected, with its airflow region.
[[nodiscard]] std::string quad_with_region(ed::EditorWorkspace& w) {
    const std::string quad = place_reference_quad(w, 3.0f, 0.0f);
    w.panels().pending.push_back(ed::AddAirflowRegion{quad});
    w.apply_panels();
    EXPECT_FALSE(scene_of(w).airflow.empty()) << w.panels().status;
    return quad;
}

}  // namespace

TEST(EditorWorkspaceAir, RunAirRunsTheSelectedDronesRegionAndStopEndsIt) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    const std::string quad = quad_with_region(*w);
    command(*w, Command::run_air);
    ASSERT_NE(w->air(), nullptr) << w->panels().status;
    EXPECT_TRUE(w->panels().running);
    EXPECT_EQ(w->panels().pilot.vehicle, quad) << "the Pilot section flies the held drone";
    EXPECT_EQ(w->run(), nullptr) << "the rest of the scene is not simulated";
    command(*w, Command::stop);
    EXPECT_EQ(w->air(), nullptr);
    EXPECT_FALSE(w->panels().running);
}

TEST(EditorWorkspaceAir, RunAirWithoutARegionIsRefusedNamingWhatToDo) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    command(*w, Command::run_air);
    EXPECT_EQ(w->air(), nullptr);
    EXPECT_NE(w->panels().status.find("Add airflow region"), std::string::npos) << w->panels().status;
}

TEST(EditorWorkspaceAir, RunAndRunAirExcludeEachOther) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    (void)quad_with_region(*w);
    command(*w, Command::run_air);
    ASSERT_NE(w->air(), nullptr) << w->panels().status;
    command(*w, Command::run);
    EXPECT_EQ(w->run(), nullptr);
    EXPECT_NE(w->panels().status.find("Stop"), std::string::npos) << w->panels().status;
    command(*w, Command::stop);
    command(*w, Command::run);
    ASSERT_NE(w->run(), nullptr) << w->panels().status;
    command(*w, Command::run_air);
    EXPECT_EQ(w->air(), nullptr);
    EXPECT_NE(w->panels().status.find("Stop"), std::string::npos) << w->panels().status;
}

TEST(EditorWorkspaceAir, AChangeToTheSceneStopsTheAirNamingWhy) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    const std::string quad = quad_with_region(*w);
    command(*w, Command::run_air);
    ASSERT_NE(w->air(), nullptr) << w->panels().status;
    spade::VehicleSpawn moved = scene_of(*w).vehicles.back().start;
    moved.pos.x += 0.5f;
    w->panels().pending.push_back(ed::SetVehicleStart{quad, moved});
    w->apply_panels();
    EXPECT_EQ(w->air(), nullptr);
    EXPECT_NE(w->panels().status.find("the scene changed"), std::string::npos) << w->panels().status;
}

// Pause and Step are a Run's: while the air runs the bar has them off, and a
// Pause sent anyway leaves nothing paused (no "Resume" over air that runs on).
TEST(EditorWorkspaceAir, PauseAndStepAreARunsNotTheAirs) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    (void)quad_with_region(*w);
    command(*w, Command::run_air);
    ASSERT_NE(w->air(), nullptr) << w->panels().status;
    EXPECT_TRUE(w->panels().air);
    command(*w, Command::pause);
    EXPECT_FALSE(w->panels().paused);
    command(*w, Command::stop);
    EXPECT_FALSE(w->panels().air);
}

// Run flies a placed Phantom (the lead, 2026-10-27: the tour's editor
// chapters place it since L7c1 gave it props as mesh parts): Run starts, the
// Pilot section flies it, and the run has its state. The smoke at 5f3e43f
// found Run absent for it (editor.fly/piloted, add_drone's placed-at).
TEST(EditorWorkspaceRun, RunFliesAPlacedLibraryPhantom) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    w->refresh_panels();
    for (std::size_t i = 0; i < w->panels().library.size(); ++i) {
        if (w->panels().library[i].name == "Phantom 3-class quad") w->panels().armed = i;
    }
    ASSERT_TRUE(w->panels().armed.has_value());
    w->click(glm::vec3(3.0f, 5.0f, 0.0f), kDown);
    const std::string phantom = w->panels().selection.name;
    ASSERT_FALSE(phantom.empty()) << w->panels().status;
    command(*w, Command::run);
    ASSERT_NE(w->run(), nullptr) << w->panels().status;
    EXPECT_EQ(w->panels().pilot.vehicle, phantom) << w->panels().pilot.why_not;
    EXPECT_TRUE(w->run()->state_of(phantom).has_value());
}

// The inspector's Grid cell row is honest (the lead, 2026-10-27): while a Run
// whose cell was sized for a drone is going, it reads the run's cell and why;
// otherwise the records' cell, as before.
TEST(EditorWorkspaceRun, TheGridCellRowShowsTheRunsSizedCellAndWhy) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    w->refresh_panels();
    for (std::size_t i = 0; i < w->panels().library.size(); ++i) {
        if (w->panels().library[i].name == "Phantom 3-class quad") w->panels().armed = i;
    }
    ASSERT_TRUE(w->panels().armed.has_value());
    w->click(glm::vec3(3.0f, 5.0f, 0.0f), kDown);
    const std::string phantom = w->panels().selection.name;
    ASSERT_FALSE(phantom.empty()) << w->panels().status;
    const float records = w->records().grid.cell_size;
    const std::string before = std::format("{:.3f} m", records);
    EXPECT_EQ(w->panels().grid_cell, before);
    command(*w, Command::run);
    ASSERT_NE(w->run(), nullptr) << w->panels().status;
    EXPECT_EQ(w->panels().grid_cell, std::format("{:.3f} m, sized for '{}'; the records' {:.3f} m",
                                                 w->run()->grid_cell(), phantom, records));
    command(*w, Command::stop);
    EXPECT_EQ(w->panels().grid_cell, before);
}

// Run air on the GPU (slice 3; the lead, 2026-10-27): Run air starts through
// the starter the editor was given (the window gives it the GPU's,
// editor_air_gpu.hpp), and the run says where its fluid steps; given none,
// the CPU's, saying so, and that the quad's body needs the GPU (item 1).
TEST(EditorWorkspaceAir, RunAirStartsThroughTheEditorsStarter) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    (void)quad_with_region(*w);
    command(*w, Command::run_air);
    ASSERT_NE(w->air(), nullptr) << w->panels().status;
    EXPECT_EQ(w->air()->backend(), "CPU: no Vulkan device; discs only, the body needs the GPU");
    command(*w, Command::stop);
    int calls = 0;
    w->set_air_starter([&calls](const ed::AirCases& cases) {
        ++calls;
        return ed::cpu_air_starter("told so")(cases);
    });
    command(*w, Command::run_air);
    ASSERT_NE(w->air(), nullptr) << w->panels().status;
    EXPECT_EQ(calls, 1);
    EXPECT_EQ(w->air()->backend(), "CPU: told so; discs only, the body needs the GPU");
    command(*w, Command::stop);
}

// The Run-mode wind row (the lead's (c), 2026-11-11): the panels' request while Run runs sets the running world's wind
// (EditorRun::set_wind) and is not an edit: the documents do not change, nothing is dirty, no undo step. The panel's
// live_wind is the run's wind. With no Run (or Run air, whose fluid keeps its start wind), the request is dropped and
// the status says why.
TEST(EditorWorkspace, ALiveWindRequestSetsTheRunsWindAndIsNotAnEdit) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    const glm::vec3 document = w->documents().world.desc().environment.wind;
    command(*w, Command::run);
    ASSERT_NE(w->run(), nullptr) << w->panels().status;
    EXPECT_EQ(w->panels().live_wind, document) << "the row opens at the run's wind";
    w->panels().wind_request = glm::vec3(3.0f, 0.0f, 0.0f);
    w->apply_panels();
    EXPECT_FALSE(w->panels().wind_request.has_value()) << "taken";
    EXPECT_EQ(w->run()->wind(), glm::vec3(3.0f, 0.0f, 0.0f));
    EXPECT_EQ(w->panels().live_wind, glm::vec3(3.0f, 0.0f, 0.0f));
    EXPECT_EQ(w->documents().world.desc().environment.wind, document) << "the document is not edited";
    EXPECT_FALSE(w->documents().world.dirty());
    EXPECT_FALSE(w->panels().can_undo) << "a Run input, not an edit";
    EXPECT_TRUE(w->panels().status.empty()) << w->panels().status;
}

TEST(EditorWorkspace, AWindRequestWithNoRunIsDroppedAndSaysWhy) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    w->panels().wind_request = glm::vec3(3.0f, 0.0f, 0.0f);
    w->apply_panels();
    EXPECT_FALSE(w->panels().wind_request.has_value());
    EXPECT_NE(w->panels().status.find("Run"), std::string::npos) << w->panels().status;
}

// Help > User Guide (L73a item 3): the request opens the guide's file in the default browser; a missing file, or a
// browser that will not open it, is said in the status line (a panel line) and nothing fails.
TEST(EditorWorkspace, AUserGuideRequestOpensTheGuideAndAMissingOrRefusedOneIsSaidInTheStatusLine) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    const support::TempDir tmp;
    const std::filesystem::path guide = tmp.path() / "docs" / "user-guide" / "index.html";
    std::filesystem::path opened;
    int calls = 0;
    bool accept = true;
    w->set_user_guide(guide, [&](const std::filesystem::path& p) {
        ++calls;
        opened = p;
        return accept;
    });

    w->panels().user_guide_request = true;
    w->apply_panels();
    EXPECT_FALSE(w->panels().user_guide_request) << "taken";
    EXPECT_EQ(calls, 0) << "a missing guide is not handed to the browser";
    EXPECT_NE(w->panels().status.find("User Guide"), std::string::npos) << w->panels().status;
    EXPECT_NE(w->panels().status.find("index.html"), std::string::npos) << "it names the place: " << w->panels().status;

    std::filesystem::create_directories(guide.parent_path());
    std::ofstream(guide) << "<html></html>";
    w->panels().status.clear();
    w->panels().user_guide_request = true;
    w->apply_panels();
    EXPECT_EQ(calls, 1);
    EXPECT_EQ(opened, guide);
    EXPECT_TRUE(w->panels().status.empty()) << w->panels().status;

    accept = false;
    w->panels().user_guide_request = true;
    w->apply_panels();
    EXPECT_EQ(calls, 2);
    EXPECT_NE(w->panels().status.find("would not open"), std::string::npos) << w->panels().status;
}

// With no guide set (a dev run) the request says so too.
TEST(EditorWorkspace, AUserGuideRequestWithNoGuideSetSaysSo) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    w->panels().user_guide_request = true;
    w->apply_panels();
    EXPECT_NE(w->panels().status.find("User Guide"), std::string::npos) << w->panels().status;
}

// Closing (L73a item 11): nothing unsaved quits at once; unsaved changes ask "Save changes to <scene>?" first.
TEST(EditorWorkspace, ClosingWithNothingUnsavedQuitsAtOnceAndWithChangesAsksFirst) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    EXPECT_FALSE(w->unsaved());
    w->request_close();
    EXPECT_TRUE(w->close_confirmed());
    EXPECT_TRUE(w->panels().close_prompt.empty());

    auto d = hover();
    ASSERT_NE(d, nullptr);
    spade::VehicleSpawn moved = scene_of(*d).vehicles.at(0).start;
    moved.pos.x += 1.0f;
    d->panels().pending.push_back(ed::SetVehicleStart{"hover_quad_0", moved});
    d->apply_panels();
    EXPECT_TRUE(d->unsaved());
    d->request_close();
    EXPECT_FALSE(d->close_confirmed()) << "not before the person has answered";
    EXPECT_EQ(d->panels().close_prompt, "hover.scene.yaml") << "the prompt names the scene";
}

// Cancel keeps the editor open and the changes as they were; Esc again, with the prompt up, is Cancel too.
TEST(EditorWorkspace, CancelKeepsTheEditorOpenAndASecondEscapeIsCancel) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    spade::VehicleSpawn moved = scene_of(*w).vehicles.at(0).start;
    moved.pos.x += 1.0f;
    w->panels().pending.push_back(ed::SetVehicleStart{"hover_quad_0", moved});
    w->apply_panels();
    w->request_close();
    ASSERT_FALSE(w->panels().close_prompt.empty());
    w->panels().close_choice = ed::CloseChoice::cancel;
    w->apply_panels();
    EXPECT_TRUE(w->panels().close_prompt.empty());
    EXPECT_FALSE(w->close_confirmed());
    EXPECT_TRUE(w->unsaved());

    w->request_close();
    ASSERT_FALSE(w->panels().close_prompt.empty());
    w->request_close();
    EXPECT_TRUE(w->panels().close_prompt.empty()) << "Esc with the prompt up dismisses it";
    EXPECT_FALSE(w->close_confirmed());
}

// Don't Save quits and writes nothing; Save writes the scene, then quits.
TEST(EditorWorkspace, DontSaveQuitsWritingNothingAndSaveWritesThenQuits) {
    const support::TempDir tmp;
    const std::filesystem::path mine = tmp.path() / "mine.scene.yaml";
    const auto edited = [&](bool& ok) {
        auto w = hover();
        ok = w != nullptr;
        if (!ok) return w;
        w->panels().path = mine.string();
        command(*w, Command::save_as);
        spade::VehicleSpawn moved = scene_of(*w).vehicles.at(0).start;
        moved.pos.x += 1.0f;
        w->panels().pending.push_back(ed::SetVehicleStart{"hover_quad_0", moved});
        w->apply_panels();
        return w;
    };
    const auto read = [&] {
        std::ifstream in(mine, std::ios::binary);
        return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
    };

    bool ok = false;
    auto w = edited(ok);
    ASSERT_TRUE(ok);
    ASSERT_TRUE(w->unsaved());
    const std::string before = read();
    ASSERT_FALSE(before.empty()) << w->panels().status;
    w->request_close();
    EXPECT_EQ(w->panels().close_prompt, "mine.scene.yaml");
    w->panels().close_choice = ed::CloseChoice::discard;
    w->apply_panels();
    EXPECT_TRUE(w->close_confirmed());
    EXPECT_EQ(read(), before) << "Don't Save writes nothing";

    auto s = edited(ok);
    ASSERT_TRUE(ok);
    s->request_close();
    s->panels().close_choice = ed::CloseChoice::save;
    s->apply_panels();
    EXPECT_TRUE(s->close_confirmed()) << s->panels().status;
    EXPECT_FALSE(s->unsaved());
    EXPECT_NE(read(), before) << "Save wrote the moved vehicle";
}

// A save that is refused does not quit: the status says why and the prompt is gone, the changes still there.
TEST(EditorWorkspace, ASaveThatIsRefusedDoesNotQuit) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    const support::TempDir tmp;
    const std::filesystem::path mine = tmp.path() / "mine.scene.yaml";
    w->panels().path = mine.string();
    command(*w, Command::save_as);  // the document now lives in the temp folder, never in assets/
    ASSERT_TRUE(std::filesystem::exists(mine)) << w->panels().status;
    spade::VehicleSpawn moved = scene_of(*w).vehicles.at(0).start;
    moved.pos.x += 1.0f;
    w->panels().pending.push_back(ed::SetVehicleStart{"hover_quad_0", moved});
    w->apply_panels();
    std::filesystem::remove(mine);
    std::filesystem::create_directories(mine);  // a folder where the file was: the save cannot write
    w->request_close();
    ASSERT_FALSE(w->panels().close_prompt.empty());
    w->panels().close_choice = ed::CloseChoice::save;
    w->apply_panels();
    EXPECT_FALSE(w->close_confirmed());
    EXPECT_TRUE(w->unsaved());
    EXPECT_TRUE(w->panels().close_prompt.empty());
}

// BLD-502 (decided C6, "disarm first"): while the piloted drone is ARMED an edit is refused by name and changes nothing
// (the document, the run, the history); after Disarm the same edit applies and the run carries on (EDT-007, narrowed).
namespace {

// The hover scene with the reference quad placed (the one drone Run flies), running, and armed; `quad` is its name.
[[nodiscard]] std::unique_ptr<ed::EditorWorkspace> armed_in_flight(std::string& quad) {
    auto w = hover();
    if (w == nullptr) return w;
    quad = place_reference_quad(*w, 4.0f, 4.0f);
    EXPECT_FALSE(quad.empty()) << w->panels().status;
    command(*w, Command::run);
    EXPECT_NE(w->run(), nullptr) << w->panels().status;
    w->advance(0.1f);
    command(*w, Command::arm);
    EXPECT_TRUE(w->panels().pilot.controls.armed) << "the arm command arms the piloted drone";
    return w;
}

[[nodiscard]] const spade::scene::SceneVehicle* find_quad(const ed::EditorWorkspace& w, const std::string& name) {
    for (const spade::scene::SceneVehicle& v : scene_of(w).vehicles) {
        if (v.name == name) return &v;
    }
    return nullptr;
}
[[nodiscard]] spade::VehicleSpawn quad_spawn(const ed::EditorWorkspace& w, const std::string& name) {
    const spade::scene::SceneVehicle* v = find_quad(w, name);
    return v != nullptr ? v->start : spade::VehicleSpawn{};
}
[[nodiscard]] glm::vec3 quad_pos(const ed::EditorWorkspace& w, const std::string& name) {
    return quad_spawn(w, name).pos;
}

[[nodiscard]] std::string refusal(const std::string& quad) { return "edit refused: " + quad + " is armed; disarm first"; }

}  // namespace

TEST(EditorWorkspaceArmed, AQueuedEditIsRefusedByNameAndChangesNothing) {
    std::string quad;
    auto w = armed_in_flight(quad);
    ASSERT_NE(w, nullptr);
    const glm::vec3 start = quad_pos(*w, quad);
    const uint64_t serial = w->documents().scene.serial();
    const uint64_t tick = w->run()->tick();
    spade::VehicleSpawn moved = quad_spawn(*w, quad);
    moved.pos.x += 1.0f;
    w->panels().pending.push_back(ed::SetVehicleStart{quad, moved});
    w->apply_panels();
    EXPECT_EQ(w->panels().status, refusal(quad));
    EXPECT_EQ(quad_pos(*w, quad), start);
    EXPECT_EQ(w->documents().scene.serial(), serial) << "the document was not touched";
    EXPECT_TRUE(w->panels().pending.empty()) << "the refused edit is dropped, not kept for later";
    ASSERT_NE(w->run(), nullptr);
    EXPECT_EQ(w->run()->tick(), tick) << "the run stands as it was";
}

TEST(EditorWorkspaceArmed, AWorldEditIsRefusedLikewise) {
    std::string quad;
    auto w = armed_in_flight(quad);
    ASSERT_NE(w, nullptr);
    spade::Environment windy = w->documents().world.desc().environment;
    windy.wind = glm::vec3(2.0f, 0.0f, 0.0f);
    const uint64_t serial = w->documents().world.serial();
    w->panels().pending_world.push_back(ed::SetEnvironment{windy});
    w->apply_panels();
    EXPECT_EQ(w->panels().status, refusal(quad));
    EXPECT_EQ(w->documents().world.serial(), serial);
    EXPECT_EQ(w->documents().world.desc().environment.wind, glm::vec3(0.0f));
}

TEST(EditorWorkspaceArmed, APlacementADeleteADuplicateAndAnUndoAreRefused) {
    std::string quad;
    auto w = armed_in_flight(quad);
    ASSERT_NE(w, nullptr);
    const uint64_t serial = w->documents().scene.serial();
    w->refresh_panels();
    for (std::size_t i = 0; i < w->panels().library.size(); ++i) {
        if (w->panels().library[i].name == "Box") w->panels().armed = i;
    }
    ASSERT_TRUE(w->panels().armed.has_value());
    w->click(glm::vec3(3.0f, 5.0f, 3.0f), kDown);
    EXPECT_EQ(w->panels().status, refusal(quad)) << "placing from the library is an edit";
    EXPECT_TRUE(scene_of(*w).assets.empty());
    w->panels().selection = object(quad);
    w->panels().status.clear();
    w->key_delete();
    EXPECT_EQ(w->panels().status, refusal(quad));
    EXPECT_NE(find_quad(*w, quad), nullptr) << "still there";
    w->panels().status.clear();
    w->key_duplicate();
    EXPECT_EQ(w->panels().status, refusal(quad));
    EXPECT_NE(find_quad(*w, quad), nullptr) << "still there";
    w->panels().status.clear();
    command(*w, Command::undo);
    EXPECT_EQ(w->panels().status, refusal(quad));
    EXPECT_EQ(w->documents().scene.serial(), serial);
}

TEST(EditorWorkspaceArmed, AGizmoDragIsRefusedFromItsFirstPose) {
    std::string quad;
    auto w = armed_in_flight(quad);
    ASSERT_NE(w, nullptr);
    const glm::vec3 start = quad_pos(*w, quad);
    spade::VehicleSpawn moved = quad_spawn(*w, quad);
    moved.pos.x += 0.5f;
    w->drag(ed::SetVehicleStart{quad, moved});
    EXPECT_EQ(w->panels().status, refusal(quad));
    EXPECT_EQ(quad_pos(*w, quad), start);
    w->end_drag();
}

TEST(EditorWorkspaceArmed, AfterDisarmTheSameEditAppliesAndTheRunCarriesOn) {
    std::string quad;
    auto w = armed_in_flight(quad);
    ASSERT_NE(w, nullptr);
    spade::VehicleSpawn moved = quad_spawn(*w, quad);
    moved.pos.x += 1.0f;
    w->panels().pending.push_back(ed::SetVehicleStart{quad, moved});
    w->apply_panels();
    ASSERT_EQ(w->panels().status, refusal(quad));
    command(*w, Command::arm);  // Space again: disarm
    ASSERT_FALSE(w->panels().pilot.controls.armed);
    const uint64_t tick = w->run()->tick();
    w->panels().pending.push_back(ed::SetVehicleStart{quad, moved});
    w->apply_panels();
    EXPECT_TRUE(w->panels().status.empty()) << w->panels().status;
    EXPECT_EQ(quad_pos(*w, quad), moved.pos);
    ASSERT_NE(w->run(), nullptr);
    EXPECT_EQ(w->run()->tick(), tick) << "carried, not restarted (EDT-007, disarmed)";
}

TEST(EditorWorkspaceArmed, WithNoRunAnEditIsNeverRefused) {
    auto w = hover();
    ASSERT_NE(w, nullptr);
    const std::string quad = place_reference_quad(*w, 4.0f, 4.0f);
    ASSERT_FALSE(quad.empty()) << w->panels().status;
    w->panels().status.clear();
    w->panels().pilot.controls.armed = true;  // a stale flag with nothing running refuses nothing
    spade::VehicleSpawn moved = quad_spawn(*w, quad);
    moved.pos.x += 1.0f;
    w->panels().pending.push_back(ed::SetVehicleStart{quad, moved});
    w->apply_panels();
    EXPECT_TRUE(w->panels().status.empty()) << w->panels().status;
    EXPECT_EQ(quad_pos(*w, quad), moved.pos);
}
