// test_scene_bounds.cpp -- the box of a library entry (scene/bounds.hpp; KAT item 5, TD's bars E1-E10). The checks do not read the code under test back: a box must HOLD the
// solid (every sampled point where the collider's eval() <= 0, carried through the member's pose by hand, is inside) and must not be LOOSE (no wider than the sampled solid plus
// one grid step and the sdf padding), the fixture objects have sizes worked by hand, and the shipped objects have the sizes group_generators.hpp pins.
//
//   SceneBounds.TheFixtureObjectsLoad                                 the bounds root's objects and groups read (a sanity row: a RED below is not a fixture error)
//   SceneBounds.TransformedBoxIsTheBoxOfTheMovedCorners               E6: a quarter turn, a scale and a move, against corners worked by hand; rounded outward, never inside
//   SceneBounds.AnObjectsBoxIsItsColliderInItsOwnFrame                E2: a slab worked by hand; the file's own pose is NOT applied; padding and all
//   SceneBounds.TheShippedObjectsBoxHoldsTheirSolidAndIsNotLoose      E2: every shipped object: holds the sampled solid, no more than a step looser; deterministic
//   SceneBounds.WallAndPoleHaveTheirDocumentedSizes                   wall 3 x 2 x 0.2 and pole 2 tall, centred on the origin
//   SceneBounds.AFlatColliderGivesAFlatBoxNotARefusal                 E8
//   SceneBounds.AGroupIsTheUnionOfItsMembersThroughTheirPoses         E6, E7: a translation-only group exactly; a turned and scaled one holds every posed corner; the shipped ring holds each member's solid
//   SceneBounds.AMemberWithNoBoxIsSkippedAndSaid                      E3, E6: partial -> the known members' box + `bounds_partial` naming the member; all unknown -> none + `no_bounds`
//   SceneBounds.NoColliderIsNoBoxAndAnUnboundedOneIsRefused           E3, E9: visual only is none, a plane is `unbounded` (a member of a group, named)
//   SceneBounds.ASingularTransformIsRefusedByName                     E9: a primitive whose transform has no inverse has no finite box: refused, not a zero box
//   SceneBounds.MeshAndOpaqueEntriesHaveNoBoxAndAWorldIsRefused       E1: the table's rows for mesh, opaque and world
//   SceneBounds.AGeneratedGroupHasItsBoxWithoutACompose               E13: the ring's radius sets its box by exactly 2 dr on x and z; bad parameters and an unknown generator are refused by name
//   SceneBounds.AModelAndADroneAreTheirPartsThroughTheirMounts        E5: the union of part_bounds through the mounts, worked by hand for an axis-aligned and a turned mount; a drone entry with a file is its model
//   SceneBounds.APartOrAMapOnlyDroneHasNoBoxYet                       E1: a part entry and a parts_map-only drone answer none + no_bounds (their shapes are not read yet)
//   SceneBounds.TwoRootsHoldingEqualCopiesGiveTheSameAnswerBytes      E10: the fixture root and a copy of it in a per-test temp folder answer every entry with the same bits and warnings
//   SceneBounds.OnlyEntriesThatExistAreAnswered                       E9: an unknown id, a bare id, a root not loaded
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <limits>
#include <string>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include "scene/bounds.hpp"
#include "scene/compose.hpp"
#include "scene/group_file.hpp"
#include "scene/group_generators.hpp"
#include "scene/library_group.hpp"
#include "scene/library_query.hpp"
#include "scene/library_set.hpp"
#include "scene/model_file.hpp"
#include "scene/object_file.hpp"
#include "world/sdf.hpp"
#include "unique_temp.hpp"

namespace {

namespace fs = std::filesystem;
namespace sc = spade::scene;

// "default" is the shipped library, "bounds" the fixture root (tests/data/library_contract/roots/bounds).
sc::LibrarySet open_roots() {
    sc::LibraryRootSpec def;
    def.name = "default";
    def.path = fs::path(SPADE_REPO_DIR) / "assets" / "library";
    sc::LibraryRootSpec fixture;
    fixture.name = "bounds";
    fixture.path = fs::path(SPADE_REPO_DIR) / "tests" / "data" / "library_contract" / "roots" / "bounds";
    const auto set = sc::open_libraries(std::vector<sc::LibraryRootSpec>{def, fixture});
    EXPECT_TRUE(set.has_value()) << (set.has_value() ? "" : set.error().message);
    return set.has_value() ? std::move(*set) : sc::LibrarySet{};
}

sc::ObjectFile load_object(const sc::LibrarySet& set, const std::string& id) {
    const auto found = sc::find_entry(set, id, {});
    EXPECT_TRUE(found.has_value()) << id;
    if (!found) return sc::ObjectFile{};
    const auto object = sc::load_object_file(found->entry->file);
    EXPECT_TRUE(object.has_value()) << id << (object ? "" : ": " + object.error().context);
    return object ? *object : sc::ObjectFile{};
}

bool inside(const spade::Aabb& box, const glm::vec3& p) {
    return p.x >= box.min.x && p.x <= box.max.x && p.y >= box.min.y && p.y <= box.max.y && p.z >= box.min.z && p.z <= box.max.z;
}

// The solid of `program` sampled on a grid over `region` (per axis `cells` steps): the points with eval() <= 0, the extent they cover, and the grid step per axis.
struct Sampled {
    std::vector<glm::vec3> solid{};
    glm::vec3 lo{0.0f}, hi{0.0f}, step{0.0f};
};

Sampled sample_solid(const spade::SdfProgram& program, const spade::Aabb& region, int cells) {
    Sampled out;
    out.step = (region.max - region.min) / static_cast<float>(cells);
    bool any = false;
    for (int i = 0; i <= cells; ++i) {
        for (int j = 0; j <= cells; ++j) {
            for (int k = 0; k <= cells; ++k) {
                const glm::vec3 p = region.min + glm::vec3(static_cast<float>(i), static_cast<float>(j), static_cast<float>(k)) * out.step;
                if (spade::eval(program, p) > 0.0f) continue;
                out.solid.push_back(p);
                out.lo = any ? glm::min(out.lo, p) : p;
                out.hi = any ? glm::max(out.hi, p) : p;
                any = true;
            }
        }
    }
    return out;
}

// The region around `box`, grown by a quarter of its size each way: a box too small by up to that much sees solid outside it.
spade::Aabb grown(const spade::Aabb& box) {
    const glm::vec3 pad = (box.max - box.min) * 0.25f + glm::vec3(0.01f);
    return spade::Aabb{box.min - pad, box.max + pad};
}

glm::vec3 carry(const spade::SdfPose& pose, const glm::vec3& p) {
    return pose.position + pose.rotation * (pose.scale * p);
}

spade::SdfPose pose(glm::vec3 p, glm::quat q = glm::quat(1, 0, 0, 0), float s = 1.0f) {
    spade::SdfPose out;
    out.position = p;
    out.rotation = q;
    out.scale = s;
    return out;
}

// the double value rounded outward to a float: down for a minimum, up for a maximum
float outward_down(double v) {
    const float f = static_cast<float>(v);
    return static_cast<double>(f) > v ? std::nextafter(f, -std::numeric_limits<float>::infinity()) : f;
}
float outward_up(double v) {
    const float f = static_cast<float>(v);
    return static_cast<double>(f) < v ? std::nextafter(f, std::numeric_limits<float>::infinity()) : f;
}

constexpr int kCells = 44;

sc::ModelFile load_model_file_of_duo() {
    const sc::LibrarySet set = open_roots();
    const auto found = sc::find_entry(set, "bounds:model.duo", {});
    EXPECT_TRUE(found.has_value());
    const auto file = sc::load_model_file(found->entry->file);
    EXPECT_TRUE(file.has_value());
    return *file;
}

}  // namespace

TEST(SceneBounds, TheFixtureObjectsLoad) {
    const sc::LibrarySet set = open_roots();
    EXPECT_TRUE(sc::load_model_file(sc::find_entry(open_roots(), "bounds:model.duo", {}).value().entry->file).has_value());
    for (const char* name : {"slab", "flat", "ghost", "plane"}) {
        const sc::ObjectFile object = load_object(set, std::string("bounds:object.") + name);
        EXPECT_EQ(object.object.name, name);
    }
    EXPECT_TRUE(load_object(set, "bounds:object.ghost").object.collider.nodes.empty());
    for (const char* name : {"stack", "turned", "mixed", "hollow", "planar"}) {
        const auto group = sc::resolve_group_entry(set, std::string("bounds:group.") + name);
        EXPECT_TRUE(group.has_value()) << name << (group ? "" : ": " + group.error().message);
    }
}

TEST(SceneBounds, TransformedBoxIsTheBoxOfTheMovedCorners) {
    const spade::Aabb box{{-1.0f, 0.0f, -0.5f}, {1.0f, 2.0f, 0.5f}};
    // a quarter turn about y takes x to -z and z to x; scale 2; then move by (1, 2, 3): x' = 2z + 1 in [0, 2], y' = 2y + 2 in [2, 6], z' = -2x + 3 in [1, 5]
    const spade::Aabb moved = sc::transformed_box(box, pose({1.0f, 2.0f, 3.0f}, glm::quat(0.70710678f, 0.0f, 0.70710678f, 0.0f), 2.0f));
    const float want_lo[3] = {0.0f, 2.0f, 1.0f}, want_hi[3] = {2.0f, 6.0f, 5.0f};
    for (int a = 0; a < 3; ++a) {
        EXPECT_LE(moved.min[a], want_lo[a]) << "rounded outward, never inside: axis " << a;
        EXPECT_GE(moved.max[a], want_hi[a]) << a;
        EXPECT_NEAR(moved.min[a], want_lo[a], 1e-5f) << a;
        EXPECT_NEAR(moved.max[a], want_hi[a], 1e-5f) << a;
    }
    // the identity pose gives the box back exactly
    const spade::Aabb same = sc::transformed_box(box, pose({0.0f, 0.0f, 0.0f}));
    EXPECT_EQ(same.min, box.min);
    EXPECT_EQ(same.max, box.max);
    // a turn that is not a quarter holds every corner
    const glm::quat tilt = glm::normalize(glm::quat(0.9f, 0.3f, 0.2f, 0.1f));
    const spade::SdfPose tilted = pose({0.5f, -1.0f, 2.0f}, tilt, 1.5f);
    const spade::Aabb tb = sc::transformed_box(box, tilted);
    for (int c = 0; c < 8; ++c) {
        const glm::vec3 corner((c & 1) ? box.max.x : box.min.x, (c & 2) ? box.max.y : box.min.y, (c & 4) ? box.max.z : box.min.z);
        EXPECT_TRUE(inside(tb, carry(tilted, corner))) << c;
    }
}

TEST(SceneBounds, AnObjectsBoxIsItsColliderInItsOwnFrame) {
    const sc::LibrarySet set = open_roots();
    // the fixture slab is a box of half extents (1, 0.5, 2) whose FILE puts it at (10, 0, 0): the entry's frame is the collider's, so the pose is not applied. sdf_bounds pads
    // each primitive's box by 2^-16 of its largest coordinate, so the box is the slab and at most that much more.
    const auto answer = sc::entry_bounds(set, "bounds:object.slab");
    ASSERT_TRUE(answer.has_value()) << answer.error().message;
    ASSERT_TRUE(answer->box.has_value());
    EXPECT_TRUE(answer->warnings.empty());
    const spade::Aabb b = *answer->box;
    const glm::vec3 lo(-1.0f, -0.5f, -2.0f), hi(1.0f, 0.5f, 2.0f);
    for (int a = 0; a < 3; ++a) {
        EXPECT_LE(b.min[a], lo[a]) << "holds the slab, axis " << a;
        EXPECT_GE(b.max[a], hi[a]) << a;
        EXPECT_NEAR(b.min[a], lo[a], 2.0f * 1.5e-5f + 1e-6f) << "no more than the padding, axis " << a;
        EXPECT_NEAR(b.max[a], hi[a], 2.0f * 1.5e-5f + 1e-6f) << a;
    }
    EXPECT_LT(b.max.x, 2.0f) << "the file's pose (10, 0, 0) is not applied";
    const auto direct = sc::object_bounds(load_object(set, "bounds:object.slab"));
    ASSERT_TRUE(direct.has_value() && direct->has_value());
    EXPECT_EQ((*direct)->min, b.min);
    EXPECT_EQ((*direct)->max, b.max);
}

TEST(SceneBounds, TheShippedObjectsBoxHoldsTheirSolidAndIsNotLoose) {
    const sc::LibrarySet set = open_roots();
    for (const char* name : {"box", "sphere", "cylinder", "capsule", "gate", "floor_tile", "pole", "wall"}) {
        const std::string id = std::string("default:object.") + name;
        const auto answer = sc::entry_bounds(set, id);
        ASSERT_TRUE(answer.has_value()) << id << ": " << answer.error().message;
        ASSERT_TRUE(answer->box.has_value()) << id << " has a collider, so it has a box";
        EXPECT_TRUE(answer->warnings.empty()) << id;
        const sc::ObjectFile object = load_object(set, id);
        const spade::SdfProgram& program = object.object.collider;
        ASSERT_FALSE(program.nodes.empty()) << id;
        const spade::Aabb b = *answer->box;
        for (int a = 0; a < 3; ++a) EXPECT_LE(b.min[a], b.max[a]) << id << " axis " << a;

        const Sampled s = sample_solid(program, grown(b), kCells);
        ASSERT_FALSE(s.solid.empty()) << id << ": the grid found no solid";
        for (const glm::vec3& p : s.solid) {
            EXPECT_TRUE(inside(b, p)) << id << " holds its solid: (" << p.x << ", " << p.y << ", " << p.z << ")";
        }
        // not loose: the box reaches no further than one grid step past the solid the grid saw (and the padding sdf_bounds adds)
        for (int a = 0; a < 3; ++a) {
            const float slack = s.step[a] + 1e-3f * std::max(1.0f, std::fabs(b.max[a]) + std::fabs(b.min[a]));
            EXPECT_GE(b.min[a], s.lo[a] - slack) << id << " is loose below on axis " << a;
            EXPECT_LE(b.max[a], s.hi[a] + slack) << id << " is loose above on axis " << a;
        }
        // deterministic: the same call, the same bits
        const auto again = sc::entry_bounds(set, id);
        ASSERT_TRUE(again.has_value() && again->box.has_value());
        EXPECT_EQ(again->box->min, b.min) << id;
        EXPECT_EQ(again->box->max, b.max) << id;
    }
}

TEST(SceneBounds, WallAndPoleHaveTheirDocumentedSizes) {
    const sc::LibrarySet set = open_roots();
    // wall: 3 m wide (x), 2 m tall (y), 0.2 m thick (z); pole: 2 m tall; each centred on its object's origin (the generators lift them by their member poses)
    const spade::Aabb wall = *sc::entry_bounds(set, "default:object.wall").value().box;
    EXPECT_LE(wall.min.x, -1.5f);
    EXPECT_GE(wall.max.x, 1.5f);
    EXPECT_LE(wall.min.y, -1.0f);
    EXPECT_GE(wall.max.y, 1.0f);
    EXPECT_LE(wall.min.z, -0.1f);
    EXPECT_GE(wall.max.z, 0.1f);
    EXPECT_LT(wall.max.x - wall.min.x, 3.0f * 1.01f);
    EXPECT_LT(wall.max.y - wall.min.y, 2.0f * 1.01f);
    EXPECT_LT(wall.max.z - wall.min.z, 0.2f * 1.05f);
    const spade::Aabb pole = *sc::entry_bounds(set, "default:object.pole").value().box;
    EXPECT_LE(pole.min.y, -1.0f);
    EXPECT_GE(pole.max.y, 1.0f);
    EXPECT_LT(pole.max.y - pole.min.y, 2.0f * 1.01f);
}

TEST(SceneBounds, AFlatColliderGivesAFlatBoxNotARefusal) {
    const sc::LibrarySet set = open_roots();
    const auto answer = sc::entry_bounds(set, "bounds:object.flat");
    ASSERT_TRUE(answer.has_value()) << answer.error().message;
    ASSERT_TRUE(answer->box.has_value());
    const spade::Aabb b = *answer->box;
    EXPECT_LE(b.min.y, 0.0f);
    EXPECT_GE(b.max.y, 0.0f);
    EXPECT_LT(b.max.y - b.min.y, 1e-3f) << "no thickness but sdf_bounds' own padding";
    EXPECT_LE(b.min.x, -1.0f);
    EXPECT_GE(b.max.x, 1.0f);
}

TEST(SceneBounds, AGroupIsTheUnionOfItsMembersThroughTheirPoses) {
    const sc::LibrarySet set = open_roots();
    // a translation-only group: the slab's own box, and the slab's box moved by (4, 1, 0), each moved in double and rounded outward once
    const spade::Aabb slab = *sc::entry_bounds(set, "bounds:object.slab").value().box;
    const auto stack = sc::entry_bounds(set, "bounds:group.stack");
    ASSERT_TRUE(stack.has_value()) << stack.error().message;
    ASSERT_TRUE(stack->box.has_value());
    EXPECT_TRUE(stack->warnings.empty());
    const glm::dvec3 shift(4.0, 1.0, 0.0);
    for (int a = 0; a < 3; ++a) {
        EXPECT_EQ(stack->box->min[a], std::min(slab.min[a], outward_down(static_cast<double>(slab.min[a]) + shift[a]))) << "axis " << a;
        EXPECT_EQ(stack->box->max[a], std::max(slab.max[a], outward_up(static_cast<double>(slab.max[a]) + shift[a]))) << "axis " << a;
    }

    // a turned and scaled group: the slab turned a quarter about y, scaled 2, at (0, 1, 0): x' = 2z in [-4, 4], y' = 2y + 1 in [0, 2], z' = -2x in [-2, 2]
    const auto turned = sc::entry_bounds(set, "bounds:group.turned");
    ASSERT_TRUE(turned.has_value()) << turned.error().message;
    ASSERT_TRUE(turned->box.has_value());
    const glm::vec3 want_lo(-4.0f, 0.0f, -2.0f), want_hi(4.0f, 2.0f, 2.0f);
    for (int a = 0; a < 3; ++a) {
        EXPECT_LE(turned->box->min[a], want_lo[a]) << a;
        EXPECT_GE(turned->box->max[a], want_hi[a]) << a;
        EXPECT_NEAR(turned->box->min[a], want_lo[a], 1e-3f) << a;
        EXPECT_NEAR(turned->box->max[a], want_hi[a], 1e-3f) << a;
    }

    // the shipped ring: equal to the union of each member's box through its pose, by hand, and it holds every member's solid carried through the member's pose
    const auto resolved = sc::resolve_group_entry(set, "default:group.gate_ring");
    ASSERT_TRUE(resolved.has_value()) << resolved.error().message;
    const auto ring = sc::entry_bounds(set, "default:group.gate_ring");
    ASSERT_TRUE(ring.has_value()) << ring.error().message;
    ASSERT_TRUE(ring->box.has_value());
    const spade::Aabb b = *ring->box;
    spade::Aabb want{glm::vec3(1e9f), glm::vec3(-1e9f)};
    for (std::size_t i = 0; i < resolved->group.members.size(); ++i) {
        const auto own = sc::object_bounds(resolved->objects[i]);
        ASSERT_TRUE(own.has_value() && own->has_value());
        const spade::Aabb moved = sc::transformed_box(**own, resolved->group.members[i].pose);
        want.min = glm::min(want.min, moved.min);
        want.max = glm::max(want.max, moved.max);
    }
    EXPECT_EQ(b.min, want.min);
    EXPECT_EQ(b.max, want.max);
    for (std::size_t i = 0; i < resolved->group.members.size(); ++i) {
        const spade::Aabb own = **sc::object_bounds(resolved->objects[i]);
        const Sampled s = sample_solid(resolved->objects[i].object.collider, grown(own), 16);
        ASSERT_FALSE(s.solid.empty());
        for (const glm::vec3& p : s.solid) {
            EXPECT_TRUE(inside(b, carry(resolved->group.members[i].pose, p))) << "member " << i;
        }
    }
    // E7: placed at a group pose, every member's composed world position lies inside the group's box taken through that pose
    const spade::SdfPose at = pose({3.0f, 0.0f, -2.0f}, glm::quat(0.70710678f, 0.0f, 0.70710678f, 0.0f), 2.0f);
    const spade::Aabb posed = sc::transformed_box(b, at);
    for (std::size_t i = 0; i < resolved->group.members.size(); ++i) {
        const sc::GroupMember& m = resolved->group.members[i];
        EXPECT_TRUE(inside(posed, sc::compose_group_pose(at, m.pose).position)) << m.name;
        // and every CORNER of the member's own box, carried through its composed world pose, lies inside (1e-5, the float error of two moves)
        const spade::Aabb own = **sc::object_bounds(resolved->objects[i]);
        const spade::SdfPose world = sc::compose_group_pose(at, m.pose);
        const spade::Aabb slack{posed.min - glm::vec3(1e-5f), posed.max + glm::vec3(1e-5f)};
        for (int c = 0; c < 8; ++c) {
            const glm::vec3 corner((c & 1) ? own.max.x : own.min.x, (c & 2) ? own.max.y : own.min.y, (c & 4) ? own.max.z : own.min.z);
            EXPECT_TRUE(inside(slack, carry(world, corner))) << m.name << " corner " << c;
        }
    }
}

TEST(SceneBounds, AMemberWithNoBoxIsSkippedAndSaid) {
    const sc::LibrarySet set = open_roots();
    // mixed: a slab and a visual-only ghost: the slab's box, and one `bounds_partial` naming the ghost member "g"
    const auto mixed = sc::entry_bounds(set, "bounds:group.mixed");
    ASSERT_TRUE(mixed.has_value()) << mixed.error().message;
    ASSERT_TRUE(mixed->box.has_value());
    const spade::Aabb slab = *sc::entry_bounds(set, "bounds:object.slab").value().box;
    EXPECT_EQ(mixed->box->min, slab.min);
    EXPECT_EQ(mixed->box->max, slab.max);
    ASSERT_EQ(mixed->warnings.size(), 1u);
    EXPECT_EQ(mixed->warnings[0].code, "bounds_partial");
    EXPECT_EQ(mixed->warnings[0].id, "bounds:group.mixed");
    EXPECT_NE(mixed->warnings[0].message.find("'g'"), std::string::npos) << mixed->warnings[0].message;
    EXPECT_EQ(mixed->warnings[0].message.find("'a'"), std::string::npos) << "only the skipped member is named";
    // hollow: every member has none: none + `no_bounds`
    const auto hollow = sc::entry_bounds(set, "bounds:group.hollow");
    ASSERT_TRUE(hollow.has_value()) << hollow.error().message;
    EXPECT_FALSE(hollow->box.has_value());
    ASSERT_EQ(hollow->warnings.size(), 1u);
    EXPECT_EQ(hollow->warnings[0].code, "no_bounds");
    EXPECT_EQ(hollow->warnings[0].id, "bounds:group.hollow");
    // the pure call says the same: the skipped names, in member order
    const auto resolved = sc::resolve_group_entry(set, "bounds:group.mixed");
    ASSERT_TRUE(resolved.has_value());
    const auto box = sc::group_bounds(*resolved);
    ASSERT_TRUE(box.has_value()) << box.error().context;
    ASSERT_EQ(box->skipped.size(), 1u);
    EXPECT_EQ(box->skipped[0], "g");
}

TEST(SceneBounds, NoColliderIsNoBoxAndAnUnboundedOneIsRefused) {
    const sc::LibrarySet set = open_roots();
    // visual only (E3): none and one `no_bounds` naming the entry; today an object with BOTH returns its collider's box (the mesh box joins the union when Rendering's lands)
    const auto ghost = sc::entry_bounds(set, "bounds:object.ghost");
    ASSERT_TRUE(ghost.has_value()) << ghost.error().message;
    EXPECT_FALSE(ghost->box.has_value());
    ASSERT_EQ(ghost->warnings.size(), 1u);
    EXPECT_EQ(ghost->warnings[0].code, "no_bounds");
    EXPECT_EQ(ghost->warnings[0].id, "bounds:object.ghost");
    const auto none = sc::collider_bounds(spade::SdfProgram{});
    ASSERT_TRUE(none.has_value());
    EXPECT_FALSE(none->has_value());
    sc::ObjectFile with_both = load_object(set, "bounds:object.slab");
    with_both.object.visual.mesh_ref = "gates/slab";
    with_both.object.visual.material = "m";
    const auto both = sc::object_bounds(with_both);
    ASSERT_TRUE(both.has_value() && both->has_value()) << "today the collider's box";

    // a plane fills half of space: refused `unbounded`, since a box would be a lie
    const auto plane = sc::entry_bounds(set, "bounds:object.plane");
    ASSERT_FALSE(plane.has_value());
    EXPECT_EQ(plane.error().code, "unbounded");
    EXPECT_EQ(plane.error().id, "bounds:object.plane");
    EXPECT_NE(plane.error().message.find("unbounded"), std::string::npos) << plane.error().message;
    // and as a member of a group it is the member that is named, and nothing is returned in part
    const auto planar = sc::entry_bounds(set, "bounds:group.planar");
    ASSERT_FALSE(planar.has_value());
    EXPECT_EQ(planar.error().code, "unbounded");
    EXPECT_EQ(planar.error().id, "bounds:group.planar");
    EXPECT_NE(planar.error().message.find("'p'"), std::string::npos) << planar.error().message;
    const auto pure = sc::collider_bounds(load_object(set, "bounds:object.plane").object.collider);
    ASSERT_FALSE(pure.has_value());
    EXPECT_NE(pure.error().context.find("unbounded"), std::string::npos) << pure.error().context;
}

TEST(SceneBounds, MeshAndOpaqueEntriesHaveNoBoxAndAWorldIsRefused) {
    const sc::LibrarySet set = open_roots();
    for (const char* id : {"bounds:mesh.body", "bounds:gateset.gates"}) {
        const auto answer = sc::entry_bounds(set, id);
        ASSERT_TRUE(answer.has_value()) << id << ": " << answer.error().message;
        EXPECT_FALSE(answer->box.has_value()) << id;
        ASSERT_EQ(answer->warnings.size(), 1u) << id;
        EXPECT_EQ(answer->warnings[0].code, "no_bounds") << id;
        EXPECT_EQ(answer->warnings[0].id, id);
    }
    const auto world = sc::entry_bounds(set, "default:world.open_field");
    ASSERT_FALSE(world.has_value());
    EXPECT_EQ(world.error().code, "invalid_entry");
    EXPECT_NE(world.error().message.find("world"), std::string::npos) << world.error().message;
    EXPECT_EQ(world.error().id, "default:world.open_field");
}

TEST(SceneBounds, AGeneratedGroupHasItsBoxWithoutACompose) {
    const sc::LibrarySet set = open_roots();
    sc::SceneGeneratorRef ring;
    ring.name = "gate_ring";
    ring.params = {{"count", 8.0}, {"radius", 10.0}};
    const auto small = sc::generated_bounds(set, ring);
    ASSERT_TRUE(small.has_value()) << small.error().message;
    ASSERT_TRUE(small->box.has_value());
    EXPECT_TRUE(small->warnings.empty());
    // it is the box of the group make_generated() makes
    const auto made = sc::make_generated(ring);
    ASSERT_TRUE(made.has_value());
    const auto resolved = sc::resolve_group(set, *made);
    ASSERT_TRUE(resolved.has_value());
    const auto direct = sc::group_bounds(*resolved);
    ASSERT_TRUE(direct.has_value() && direct->box.has_value());
    EXPECT_EQ(small->box->min, direct->box->min);
    EXPECT_EQ(small->box->max, direct->box->max);
    // E13: with a count that is a multiple of 4 the gates on the axes move radially by dr, so each of the x and z extents grows by 2 dr (the gates on the axes face along the lap,
    // so a gate's own half extent adds the same on both radii)
    ring.params = {{"count", 8.0}, {"radius", 14.0}};
    const auto big = sc::generated_bounds(set, ring);
    ASSERT_TRUE(big.has_value() && big->box.has_value());
    const float dr = 4.0f;
    EXPECT_NEAR((big->box->max.x - big->box->min.x) - (small->box->max.x - small->box->min.x), 2.0f * dr, 1e-4f);
    EXPECT_NEAR((big->box->max.z - big->box->min.z) - (small->box->max.z - small->box->min.z), 2.0f * dr, 1e-4f);
    // a count that is not a multiple of 4 holds every member's posed corners
    ring.params = {{"count", 7.0}, {"radius", 10.0}};
    const auto seven = sc::generated_bounds(set, ring);
    ASSERT_TRUE(seven.has_value() && seven->box.has_value());
    const auto made7 = sc::make_generated(ring);
    const auto resolved7 = sc::resolve_group(set, *made7);
    ASSERT_TRUE(resolved7.has_value());
    for (std::size_t i = 0; i < resolved7->group.members.size(); ++i) {
        const spade::Aabb own = **sc::object_bounds(resolved7->objects[i]);
        for (int c = 0; c < 8; ++c) {
            const glm::vec3 corner((c & 1) ? own.max.x : own.min.x, (c & 2) ? own.max.y : own.min.y, (c & 4) ? own.max.z : own.min.z);
            EXPECT_TRUE(inside(*seven->box, carry(resolved7->group.members[i].pose, corner))) << i << " corner " << c;
        }
    }
    // the generator's own refusal, by name
    ring.params = {{"count", 8.0}, {"radius", 0.5}};
    const auto bad = sc::generated_bounds(set, ring);
    ASSERT_FALSE(bad.has_value());
    EXPECT_EQ(bad.error().code, "invalid_generator");
    EXPECT_NE(bad.error().message.find("ring radius"), std::string::npos) << bad.error().message;
    sc::SceneGeneratorRef unknown;
    unknown.name = "no_such";
    const auto nope = sc::generated_bounds(set, unknown);
    ASSERT_FALSE(nope.has_value());
    EXPECT_EQ(nope.error().code, "invalid_generator");
    EXPECT_NE(nope.error().message.find("no_such"), std::string::npos) << nope.error().message;
}

TEST(SceneBounds, OnlyEntriesThatExistAreAnswered) {
    const sc::LibrarySet set = open_roots();
    const auto missing = sc::entry_bounds(set, "default:object.no_such");
    ASSERT_FALSE(missing.has_value());
    EXPECT_EQ(missing.error().code, "entry_not_found");
    const auto bare = sc::entry_bounds(set, "object.gate");
    ASSERT_FALSE(bare.has_value());
    EXPECT_EQ(bare.error().code, "bare_id");
    const auto no_root = sc::entry_bounds(set, "elsewhere:object.gate");
    ASSERT_FALSE(no_root.has_value());
    EXPECT_EQ(no_root.error().code, "root_not_loaded");
}

TEST(SceneBounds, AModelAndADroneAreTheirPartsThroughTheirMounts) {
    const sc::LibrarySet set = open_roots();
    // "duo": two box parts of half extents (0.1, 0.2, 0.3). left is mounted at (-1, 0, 0), unturned: x in [-1.1, -0.9], y in [-0.2, 0.2], z in [-0.3, 0.3]. right is at (1, 0, 0.5)
    // turned a quarter about z (x to y, y to -x): its x half is 0.2, its y half 0.1: x in [0.8, 1.2], y in [-0.1, 0.1], z in [0.2, 0.8]. The union is below; each part's own box
    // is sdf_bounds' padded one and nothing is added on top.
    const glm::vec3 lo(-1.1f, -0.2f, -0.3f), hi(1.2f, 0.2f, 0.8f);
    for (const char* id : {"bounds:model.duo", "bounds:drone.duo"}) {
        const auto answer = sc::entry_bounds(set, id);
        ASSERT_TRUE(answer.has_value()) << id << ": " << answer.error().message;
        ASSERT_TRUE(answer->box.has_value()) << id;
        EXPECT_TRUE(answer->warnings.empty()) << id;
        for (int a = 0; a < 3; ++a) {
            EXPECT_LE(answer->box->min[a], lo[a]) << id << " holds the parts, axis " << a;
            EXPECT_GE(answer->box->max[a], hi[a]) << id << a;
            EXPECT_NEAR(answer->box->min[a], lo[a], 1e-4f) << id << " is no more than the padding, axis " << a;
            EXPECT_NEAR(answer->box->max[a], hi[a], 1e-4f) << id << a;
        }
    }
    // the same as the pure call over the loaded model
    const auto file = sc::load_model_file(sc::find_entry(set, "bounds:model.duo", {}).value().entry->file);
    ASSERT_TRUE(file.has_value());
    const auto direct = sc::model_bounds(file->model);
    ASSERT_TRUE(direct.has_value() && direct->has_value());
    const auto again = sc::entry_bounds(set, "bounds:model.duo");
    EXPECT_EQ((*direct)->min, again->box->min);
    EXPECT_EQ((*direct)->max, again->box->max);
    // a part part_bounds refuses refuses the call, naming the part: a model whose shape is a plane
    {
        sc::ModelFile bad = *file;
        spade::SdfNode plane{};
        plane.kind = static_cast<uint32_t>(spade::SdfPrim::plane);
        plane.op = static_cast<uint32_t>(spade::SdfOp::none);
        plane.params = glm::vec4(0.0f, 1.0f, 0.0f, 0.0f);
        bad.model.parts[1].shape.nodes.assign(1, plane);
        const auto refused = sc::model_bounds(bad.model);
        ASSERT_FALSE(refused.has_value());
        EXPECT_NE(refused.error().context.find("part 'right'"), std::string::npos) << refused.error().context;
    }
}

TEST(SceneBounds, APartOrAMapOnlyDroneHasNoBoxYet) {
    const sc::LibrarySet set = open_roots();
    const auto motor = sc::entry_bounds(set, "default:part.motor.cf_7x16_coreless");
    ASSERT_TRUE(motor.has_value()) << motor.error().message;
    EXPECT_FALSE(motor->box.has_value());
    ASSERT_EQ(motor->warnings.size(), 1u);
    EXPECT_EQ(motor->warnings[0].code, "no_bounds");
    EXPECT_EQ(motor->warnings[0].id, "default:part.motor.cf_7x16_coreless");

    // a drone that is only a parts_map has no file to read a model from
    sc::LibraryRootSpec fixture_default, fixture_kat;
    fixture_default.name = "default";
    fixture_default.path = fs::path(SPADE_REPO_DIR) / "tests" / "data" / "library_contract" / "roots" / "default";
    fixture_kat.name = "kat";
    fixture_kat.path = fs::path(SPADE_REPO_DIR) / "tests" / "data" / "library_contract" / "roots" / "kat";
    const auto mapped = sc::open_libraries(std::vector<sc::LibraryRootSpec>{fixture_default, fixture_kat});
    ASSERT_TRUE(mapped.has_value()) << mapped.error().message;
    const auto drone = sc::entry_bounds(*mapped, "kat:drone.quad");
    ASSERT_TRUE(drone.has_value()) << drone.error().message;
    EXPECT_FALSE(drone->box.has_value());
    ASSERT_EQ(drone->warnings.size(), 1u);
    EXPECT_EQ(drone->warnings[0].code, "no_bounds");
}

TEST(SceneBounds, TwoRootsHoldingEqualCopiesGiveTheSameAnswerBytes) {
    // a copy of the fixture root in a folder of its own: the same entries at the same hashes, a different place
    const spade::test::TempDir copy("bounds_root");
    const fs::path original = fs::path(SPADE_REPO_DIR) / "tests" / "data" / "library_contract" / "roots" / "bounds";
    fs::copy(original, copy.path() / "bounds", fs::copy_options::recursive);
    sc::LibraryRootSpec def, fixture, duplicate;
    def.name = "default";
    def.path = fs::path(SPADE_REPO_DIR) / "assets" / "library";
    fixture.name = "bounds";
    fixture.path = original;
    duplicate.name = "bounds";
    duplicate.path = copy.path() / "bounds";
    const auto a = sc::open_libraries(std::vector<sc::LibraryRootSpec>{def, fixture});
    const auto b = sc::open_libraries(std::vector<sc::LibraryRootSpec>{def, duplicate});
    ASSERT_TRUE(a.has_value() && b.has_value());

    for (const char* id : {"bounds:object.slab", "bounds:object.ghost", "bounds:group.stack", "bounds:group.turned", "bounds:group.mixed", "bounds:group.hollow", "bounds:model.duo",
                           "bounds:drone.duo", "bounds:mesh.body", "bounds:gateset.gates", "default:group.gate_ring", "default:object.gate"}) {
        const auto ha = sc::find_entry(*a, id, {});
        const auto hb = sc::find_entry(*b, id, {});
        ASSERT_TRUE(ha.has_value() && hb.has_value()) << id;
        EXPECT_EQ(ha->hash, hb->hash) << id << ": equal copies hash equally";
        const auto x = sc::entry_bounds(*a, id);
        const auto y = sc::entry_bounds(*b, id);
        ASSERT_TRUE(x.has_value() && y.has_value()) << id;
        ASSERT_EQ(x->box.has_value(), y->box.has_value()) << id;
        if (x->box) {
            EXPECT_EQ(x->box->min, y->box->min) << id;
            EXPECT_EQ(x->box->max, y->box->max) << id;
        }
        ASSERT_EQ(x->warnings.size(), y->warnings.size()) << id;
        for (std::size_t i = 0; i < x->warnings.size(); ++i) {
            EXPECT_EQ(x->warnings[i].code, y->warnings[i].code) << id;
            EXPECT_EQ(x->warnings[i].message, y->warnings[i].message) << id;
            EXPECT_EQ(x->warnings[i].id, y->warnings[i].id) << id;
        }
    }
    // a refusal is the same too
    for (const char* id : {"bounds:object.plane", "bounds:group.planar"}) {
        const auto x = sc::entry_bounds(*a, id);
        const auto y = sc::entry_bounds(*b, id);
        ASSERT_FALSE(x.has_value() || y.has_value()) << id;
        EXPECT_EQ(x.error().code, y.error().code) << id;
        EXPECT_EQ(x.error().message, y.error().message) << id;
    }
}

TEST(SceneBounds, ASingularTransformIsRefusedByName) {
    // a box whose world_to_local is the zero matrix: no inverse, so the solid has no finite bounds (sdf_bounds' words)
    spade::SdfProgram program;
    spade::SdfTransform singular;
    singular.world_to_local = glm::mat4(0.0f);
    program.transforms.push_back(singular);
    spade::SdfNode box{};
    box.kind = static_cast<uint32_t>(spade::SdfPrim::box);
    box.op = static_cast<uint32_t>(spade::SdfOp::none);
    box.transform = 0;
    box.params = glm::vec4(0.5f, 0.5f, 0.5f, 0.0f);
    program.nodes.push_back(box);
    const auto refused = sc::collider_bounds(program);
    ASSERT_FALSE(refused.has_value()) << "a singular transform has no box, and is not a zero box";
    EXPECT_NE(refused.error().context.find("singular"), std::string::npos) << refused.error().context;
    // as a model's part it is refused naming the part
    sc::ModelFile model = load_model_file_of_duo();
    model.model.parts[0].shape = program;
    const auto named = sc::model_bounds(model.model);
    ASSERT_FALSE(named.has_value());
    EXPECT_NE(named.error().context.find("part 'left'"), std::string::npos) << named.error().context;
    EXPECT_NE(named.error().context.find("singular"), std::string::npos) << named.error().context;
}
