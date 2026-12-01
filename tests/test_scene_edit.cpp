// test_scene_edit.cpp -- the group operations (scene/scene_edit.hpp; A2 slice 3; Test/Docs' bars C19, C21-C23, C26, C28, C29, C30c). Every operation is pure: the input scene
// is the same text after it, and after a refusal. The library is the shipped default root (assets/library), with the starters of A3.
//
//   SceneEdit.AddGroupCopiesTheEntryWithItsSourceAndHashes          C19, C26: members, relative poses, spawns, source and source_hash (the library's own), v6 stays v6
//   SceneEdit.AddGroupRefusesATakenNameAndABadEntryAndChangesNothing C19, C28
//   SceneEdit.AddGeneratedGroupRecordsTheGenerator                  C30: the members are the generator's, the record carries its parameters, the source is the starter's
//   SceneEdit.MoveGroupChangesOnlyTheGroupsPoseLine                 C21: a one-line diff, away and back is byte-exact, the rows follow, the spawns move, the input is untouched
//   SceneEdit.SetMemberPoseRecordsAndKeepsTheOriginalSourcePose     C22: first edit records, second keeps the original, back to the placed pose removes the key, a group move never writes one
//   SceneEdit.ResetMemberRestoresWithNoLibraryAndIsANoOpWhenUnedited C23
//   SceneEdit.UngroupReturnsWhatItDropped                           C23: plain, generated, and two edited members; the scene holds none of them; the composed world is the same
//   SceneEdit.RegenerateRefusesEditedMembersAndEqualsAFreshCall     C29, C30c: lists every edited member, scene unchanged, succeeds after reset_member, equals a fresh generator call, back and forth is byte-exact
//   SceneEdit.EveryOperationRefusesAnUnknownGroupOrMemberByName     C28
//   SceneEdit.UngroupOfAGroupWithNoSpawnsComposesTheSameWorld       C23: world_to_yaml byte-equal; with a start point it differs by exactly that; an ungroup whose names collide is refused by name
//   SceneEdit.UngroupingALaterGroupMovesItsMembersAheadOfTheRemainingOnes O167: the composed order is top-level assets, then the groups in order, so the members of an ungrouped
//                                                                         later group come before the remaining groups' (the physics set is the same)
//   SceneEdit.SettingThePoseAMemberAlreadyHasChangesNothing         C22: unedited and edited, the text is byte-equal and no source_pose appears
//   SceneEdit.EveryOperationLeavesTheCapacityToCompose              C28: a scene whose spare is at the limit still edits, and composes to capacity_exceeded after each operation
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <limits>
#include <string>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include "scene/compose.hpp"
#include "scene/group_generators.hpp"
#include "scene/library_query.hpp"
#include "scene/library_set.hpp"
#include "scene/scene_edit.hpp"
#include "scene/scene_file.hpp"
#include "world/builder.hpp"
#include "world/world_file.hpp"

namespace {

namespace fs = std::filesystem;
namespace sc = spade::scene;
using spade::Code;

sc::LibrarySet open_default() {
    sc::LibraryRootSpec def;
    def.name = "default";
    def.path = fs::path(SPADE_REPO_DIR) / "assets" / "library";
    const auto set = sc::open_libraries(std::vector<sc::LibraryRootSpec>{def});
    EXPECT_TRUE(set.has_value()) << (set.has_value() ? "" : set.error().message);
    return set.has_value() ? std::move(*set) : sc::LibrarySet{};
}

spade::WorldDesc ground_world() {
    spade::WorldBuilder b;
    b.name("ground").environment(spade::Environment{}).capacities(spade::Capacities{1, 2, 3, 4}).plane(glm::vec3(0.0f, 1.0f, 0.0f), 0.0f);
    return b.build().value();
}

sc::SceneDesc empty_scene() {
    sc::SceneDesc s;
    s.name = "edit";
    s.world.file = "ground.world.yaml";
    s.world.hash = sc::world_hash(ground_world()).value();
    return s;
}

spade::SdfPose pose(glm::vec3 p, glm::quat q = glm::quat(1, 0, 0, 0), float scale = 1.0f) {
    spade::SdfPose out;
    out.position = p;
    out.rotation = q;
    out.scale = scale;
    return out;
}

std::string text_of(const sc::SceneDesc& s) {
    const auto t = sc::scene_to_yaml(s);
    EXPECT_TRUE(t.has_value()) << (t.has_value() ? "" : t.error().context);
    return t.has_value() ? *t : std::string();
}

std::vector<std::string> lines_of(const std::string& text) {
    std::vector<std::string> out;
    std::size_t at = 0;
    while (at <= text.size()) {
        const std::size_t end = text.find('\n', at);
        out.push_back(text.substr(at, end == std::string::npos ? std::string::npos : end - at));
        if (end == std::string::npos) break;
        at = end + 1;
    }
    return out;
}

// the number of lines that differ, position by position (the texts must have the same length)
int differing_lines(const std::string& a, const std::string& b) {
    const auto la = lines_of(a), lb = lines_of(b);
    if (la.size() != lb.size()) return -1;
    int n = 0;
    for (std::size_t i = 0; i < la.size(); ++i) n += la[i] != lb[i] ? 1 : 0;
    return n;
}

sc::SceneDesc with_ring(const sc::LibrarySet& set, const char* name = "track", const spade::SdfPose& at = pose({0.0f, 0.0f, 0.0f})) {
    const auto r = sc::add_group(empty_scene(), set, "default:group.gate_ring", name, at);
    EXPECT_TRUE(r.has_value()) << (r.has_value() ? "" : r.error().context);
    return r.has_value() ? *r : empty_scene();
}

const sc::SceneGroup* find_group(const sc::SceneDesc& s, const std::string& name) {
    for (const sc::SceneGroup& g : s.groups) {
        if (g.name == name) return &g;
    }
    return nullptr;
}

}  // namespace

TEST(SceneEdit, AddGroupCopiesTheEntryWithItsSourceAndHashes) {
    const sc::LibrarySet set = open_default();
    const sc::SceneDesc before = empty_scene();
    const std::string before_text = text_of(before);
    const auto r = sc::add_group(before, set, "default:group.gate_ring", "ring1", pose({3.0f, 0.0f, 4.0f}));
    ASSERT_TRUE(r.has_value()) << r.error().context;
    EXPECT_EQ(text_of(before), before_text) << "the input is untouched";
    ASSERT_EQ(r->groups.size(), 1u);
    const sc::SceneGroup& g = r->groups[0];
    EXPECT_EQ(g.name, "ring1");
    EXPECT_EQ(g.pose.position, glm::vec3(3.0f, 0.0f, 4.0f));
    EXPECT_EQ(g.source, "default:group.gate_ring");
    const auto entry = sc::find_entry(set, "default:group.gate_ring", {});
    ASSERT_TRUE(entry.has_value());
    EXPECT_EQ(g.source_hash, entry->hash) << "C26: the library's own hash for the entry";
    EXPECT_FALSE(g.generator.has_value()) << "a placed library entry is a plain group";

    const auto fresh = sc::make_gate_ring();
    ASSERT_TRUE(fresh.has_value());
    ASSERT_EQ(g.members.size(), fresh->members.size());
    const auto gate = sc::find_entry(set, "default:object.gate", {});
    ASSERT_TRUE(gate.has_value());
    for (std::size_t i = 0; i < g.members.size(); ++i) {
        EXPECT_EQ(g.members[i].name, fresh->members[i].name);
        EXPECT_EQ(g.members[i].pose.position, fresh->members[i].pose.position) << i;
        EXPECT_EQ(g.members[i].source, "default:object.gate");
        EXPECT_EQ(g.members[i].source_hash, gate->hash);
        EXPECT_FALSE(g.members[i].source_pose.has_value());
        EXPECT_FALSE(g.members[i].collider.nodes.empty()) << "the member is a full copy: compose reads no library";
    }
    ASSERT_EQ(g.spawns.size(), 1u);
    EXPECT_EQ(g.spawns[0].name, "start");
    // the result is a valid v7 scene, and a scene with no group stays what it was
    EXPECT_TRUE(sc::validate_scene(*r).has_value());
    EXPECT_NE(text_of(*r).find("scene_version: 7"), std::string::npos);
    EXPECT_EQ(text_of(before).find("scene_version: 7"), std::string::npos);
    const auto back = sc::scene_from_yaml(text_of(*r));
    ASSERT_TRUE(back.has_value()) << back.error().context;
    EXPECT_EQ(text_of(*back), text_of(*r));
}

TEST(SceneEdit, AddGroupRefusesATakenNameAndABadEntryAndChangesNothing) {
    const sc::LibrarySet set = open_default();
    const sc::SceneDesc one = with_ring(set, "track");
    const std::string one_text = text_of(one);

    const auto twice = sc::add_group(one, set, "default:group.slalom", "track", pose({0, 0, 0}));
    ASSERT_FALSE(twice.has_value());
    EXPECT_NE(twice.error().context.find("track"), std::string::npos) << twice.error().context;
    EXPECT_EQ(text_of(one), one_text);

    // a group name that is a top-level asset's, and a "<group>/<member>" that is one's
    sc::SceneDesc with_asset = one;
    sc::SceneAsset a = one.groups[0].members[0];
    a.name = "ring2/gate_1";
    a.source_pose.reset();
    with_asset.assets.push_back(a);
    const std::string with_asset_text = text_of(with_asset);
    const auto collide = sc::add_group(with_asset, set, "default:group.gate_ring", "ring2", pose({0, 0, 0}));
    ASSERT_FALSE(collide.has_value());
    EXPECT_NE(collide.error().context.find("ring2/gate_1"), std::string::npos) << collide.error().context;
    EXPECT_EQ(text_of(with_asset), with_asset_text);

    const auto missing = sc::add_group(one, set, "default:group.no_such", "x", pose({0, 0, 0}));
    ASSERT_FALSE(missing.has_value());
    EXPECT_NE(missing.error().context.find("default:group.no_such"), std::string::npos) << missing.error().context;
    const auto not_group = sc::add_group(one, set, "default:object.gate", "x", pose({0, 0, 0}));
    ASSERT_FALSE(not_group.has_value()) << "an object entry is not a group";
    const auto bare = sc::add_group(one, set, "group.gate_ring", "x", pose({0, 0, 0}));
    ASSERT_FALSE(bare.has_value()) << "an id with no root";
    EXPECT_EQ(text_of(one), one_text);
}

TEST(SceneEdit, AddGeneratedGroupRecordsTheGenerator) {
    const sc::LibrarySet set = open_default();
    sc::SceneGeneratorRef gen;
    gen.name = "gate_ring";
    gen.params = {{"count", 6.0}, {"radius", 10.0}};
    const auto r = sc::add_generated_group(empty_scene(), set, gen, "ring6", pose({1.0f, 0.0f, 1.0f}));
    ASSERT_TRUE(r.has_value()) << r.error().context;
    ASSERT_EQ(r->groups.size(), 1u);
    const sc::SceneGroup& g = r->groups[0];
    ASSERT_TRUE(g.generator.has_value());
    EXPECT_EQ(g.generator->name, "gate_ring");
    EXPECT_EQ(g.generator->params, gen.params);
    EXPECT_EQ(g.source, "default:group.gate_ring");
    const auto fresh = sc::make_gate_ring({6, 10.0});
    ASSERT_TRUE(fresh.has_value());
    ASSERT_EQ(g.members.size(), 6u);
    for (std::size_t i = 0; i < 6; ++i) {
        EXPECT_EQ(g.members[i].pose.position, fresh->members[i].pose.position) << i;
        EXPECT_EQ(g.members[i].pose.rotation, fresh->members[i].pose.rotation) << i;
        EXPECT_EQ(g.members[i].source, "default:object.gate");
        EXPECT_FALSE(g.members[i].collider.nodes.empty());
    }
    // the generator's refusals pass through by name, and nothing changes
    gen.params = {{"count", 6.0}, {"radius", 0.5}};
    const auto bad = sc::add_generated_group(empty_scene(), set, gen, "ring6", pose({0, 0, 0}));
    ASSERT_FALSE(bad.has_value());
    EXPECT_NE(bad.error().context.find("ring radius"), std::string::npos) << bad.error().context;
    gen.name = "no_such";
    EXPECT_FALSE(sc::add_generated_group(empty_scene(), set, gen, "x", pose({0, 0, 0})).has_value());
}

TEST(SceneEdit, MoveGroupChangesOnlyTheGroupsPoseLine) {
    const sc::LibrarySet set = open_default();
    sc::SceneDesc s = with_ring(set, "track", pose({2.0f, 0.0f, 3.0f}));
    const std::string start = text_of(s);
    const auto moved = sc::move_group(s, "track", pose({9.0f, 0.0f, -4.0f}, glm::angleAxis(0.5f, glm::vec3(0, 1, 0)), 1.5f));
    ASSERT_TRUE(moved.has_value()) << moved.error().context;
    EXPECT_EQ(text_of(s), start) << "the input is untouched";
    EXPECT_EQ(differing_lines(start, text_of(*moved)), 1) << "one line: the group's pose";
    EXPECT_EQ(find_group(*moved, "track")->pose.position, glm::vec3(9.0f, 0.0f, -4.0f));
    for (const sc::SceneAsset& m : find_group(*moved, "track")->members) EXPECT_FALSE(m.source_pose.has_value()) << "a group move writes no source_pose";
    // away and back is byte-exact
    const auto back = sc::move_group(*moved, "track", pose({2.0f, 0.0f, 3.0f}));
    ASSERT_TRUE(back.has_value());
    EXPECT_EQ(text_of(*back), start);
    // the rows follow and the group's start point moves with it
    const spade::WorldDesc world = ground_world();
    const auto c0 = sc::compose(s, world);
    const auto c1 = sc::compose(*moved, world);
    ASSERT_TRUE(c0.has_value() && c1.has_value());
    ASSERT_EQ(c0->placed.size(), c1->placed.size());
    for (std::size_t i = 0; i < c0->placed.size(); ++i) {
        const spade::SdfPose want = sc::compose_group_pose(find_group(*moved, "track")->pose, find_group(*moved, "track")->members[i].pose);
        EXPECT_EQ(c1.value().placed[i].pose.position, want.position) << i;
    }
    ASSERT_EQ(c1->world.spawns.size(), 1u);
    EXPECT_NE(c1->world.spawns[0].position, c0->world.spawns[0].position);
}

TEST(SceneEdit, SetMemberPoseRecordsAndKeepsTheOriginalSourcePose) {
    const sc::LibrarySet set = open_default();
    const sc::SceneDesc s = with_ring(set);
    const std::string start = text_of(s);
    const spade::SdfPose placed = s.groups[0].members[2].pose;
    const spade::SdfPose first = pose(placed.position + glm::vec3(0.5f, 0.0f, 0.0f), placed.rotation);
    const auto a = sc::set_member_pose(s, "track", "gate_3", first);
    ASSERT_TRUE(a.has_value()) << a.error().context;
    const sc::SceneAsset& m = find_group(*a, "track")->members[2];
    EXPECT_EQ(m.pose.position, first.position);
    ASSERT_TRUE(m.source_pose.has_value());
    EXPECT_EQ(m.source_pose->position, placed.position) << "the pose it was placed with";
    EXPECT_EQ(differing_lines(start, text_of(*a)), -1) << "one line is added: source_pose";
    EXPECT_EQ(lines_of(text_of(*a)).size(), lines_of(start).size() + 1);
    // a second edit keeps the ORIGINAL
    const auto b = sc::set_member_pose(*a, "track", "gate_3", pose(placed.position + glm::vec3(2.0f, 0.0f, 0.0f), placed.rotation));
    ASSERT_TRUE(b.has_value());
    EXPECT_EQ(find_group(*b, "track")->members[2].source_pose->position, placed.position);
    // back to exactly the placed pose removes the key and the file is the unedited one
    const auto c = sc::set_member_pose(*b, "track", "gate_3", placed);
    ASSERT_TRUE(c.has_value());
    EXPECT_FALSE(find_group(*c, "track")->members[2].source_pose.has_value());
    EXPECT_EQ(text_of(*c), start);
    // only that member's lines changed; the other members have no source_pose
    for (std::size_t i = 0; i < 8; ++i) {
        if (i != 2) {
            EXPECT_FALSE(find_group(*a, "track")->members[i].source_pose.has_value()) << i;
        }
    }
    // a group-level edit never writes one
    const auto moved = sc::move_group(*a, "track", pose({5.0f, 0.0f, 5.0f}));
    ASSERT_TRUE(moved.has_value());
    EXPECT_EQ(find_group(*moved, "track")->members[2].source_pose->position, placed.position);
    EXPECT_FALSE(find_group(*moved, "track")->members[3].source_pose.has_value());
    // `edited` in the manifest rows is exactly the key's presence
    const auto composed = sc::compose(*a, ground_world());
    ASSERT_TRUE(composed.has_value()) << composed.error().context;
    for (const sc::PlacedAsset& row : composed->placed) EXPECT_EQ(row.edited, row.name == "track/gate_3") << row.name;
    EXPECT_EQ(text_of(s), start) << "the input is untouched";
}

TEST(SceneEdit, ResetMemberRestoresWithNoLibraryAndIsANoOpWhenUnedited) {
    const sc::LibrarySet set = open_default();
    const sc::SceneDesc s = with_ring(set);
    const std::string start = text_of(s);
    const auto edited = sc::set_member_pose(s, "track", "gate_5", pose({0.0f, 0.85f, 0.0f}));
    ASSERT_TRUE(edited.has_value());
    // no library is passed: the pose to restore is the member's own source_pose
    const auto reset = sc::reset_member(*edited, "track", "gate_5");
    ASSERT_TRUE(reset.has_value()) << reset.error().context;
    EXPECT_EQ(text_of(*reset), start);
    // an unedited member: nothing changes
    const auto noop = sc::reset_member(s, "track", "gate_1");
    ASSERT_TRUE(noop.has_value());
    EXPECT_EQ(text_of(*noop), start);
}

TEST(SceneEdit, UngroupReturnsWhatItDropped) {
    const sc::LibrarySet set = open_default();
    const spade::WorldDesc world = ground_world();

    // a plain group of the library: its source, no generator, its start point
    const sc::SceneDesc plain = with_ring(set, "track", pose({4.0f, 0.0f, 1.0f}, glm::angleAxis(0.4f, glm::vec3(0, 1, 0)), 2.0f));
    const auto u = sc::ungroup(plain, "track");
    ASSERT_TRUE(u.has_value()) << u.error().context;
    EXPECT_TRUE(u->scene.groups.empty());
    ASSERT_EQ(u->scene.assets.size(), 8u);
    EXPECT_EQ(u->dropped.group, "track");
    EXPECT_EQ(u->dropped.source, "default:group.gate_ring");
    EXPECT_EQ(u->dropped.source_hash, plain.groups[0].source_hash);
    EXPECT_FALSE(u->dropped.generator.has_value());
    EXPECT_TRUE(u->dropped.edited_members.empty());
    ASSERT_EQ(u->dropped.spawns.size(), 1u);
    EXPECT_EQ(u->dropped.spawns[0].name, "start");
    for (std::size_t i = 0; i < 8; ++i) {
        EXPECT_EQ(u->scene.assets[i].name, "track/gate_" + std::to_string(i + 1));
        const spade::SdfPose want = sc::compose_group_pose(plain.groups[0].pose, plain.groups[0].members[i].pose);
        EXPECT_EQ(u->scene.assets[i].pose.position, want.position) << i;
        EXPECT_EQ(u->scene.assets[i].source, "default:object.gate") << "the member keeps where it came from";
    }
    EXPECT_TRUE(sc::validate_scene(u->scene).has_value());
    // the composed world is the same bar the dropped start point (the world's spawns)
    const auto before = sc::compose(plain, world);
    const auto after = sc::compose(u->scene, world);
    ASSERT_TRUE(before.has_value() && after.has_value());
    EXPECT_EQ(before->world.props.size(), after->world.props.size());
    for (std::size_t i = 0; i < before->world.props.size(); ++i) EXPECT_EQ(before->world.props[i].pose.position, after->world.props[i].pose.position) << i;
    EXPECT_EQ(before->world.sdf.nodes.size(), after->world.sdf.nodes.size());
    EXPECT_EQ(before->world.spawns.size(), 1u);
    EXPECT_EQ(after->world.spawns.size(), 0u) << "the group's start point is dropped, and reported";
    // no group means v6 again, when nothing else is v7 (members keep their source, which is v7: so it is v7)
    EXPECT_FALSE(u->scene.assets[0].source_pose.has_value());

    // a generated group reports its generator
    sc::SceneGeneratorRef gen;
    gen.name = "slalom";
    gen.params = {{"count", 4.0}, {"spacing", 2.0}};
    const auto made = sc::add_generated_group(empty_scene(), set, gen, "sl", pose({0, 0, 0}));
    ASSERT_TRUE(made.has_value()) << made.error().context;
    const auto ug = sc::ungroup(*made, "sl");
    ASSERT_TRUE(ug.has_value());
    ASSERT_TRUE(ug->dropped.generator.has_value());
    EXPECT_EQ(ug->dropped.generator->name, "slalom");
    EXPECT_EQ(ug->dropped.generator->params, gen.params);

    // two edited members: both source_poses are listed by member name
    sc::SceneDesc e = with_ring(set);
    const spade::SdfPose p1 = e.groups[0].members[1].pose, p4 = e.groups[0].members[4].pose;
    e = sc::set_member_pose(e, "track", "gate_2", pose({1.0f, 0.85f, 1.0f})).value();
    e = sc::set_member_pose(e, "track", "gate_5", pose({-1.0f, 0.85f, 1.0f})).value();
    const auto ue = sc::ungroup(e, "track");
    ASSERT_TRUE(ue.has_value());
    ASSERT_EQ(ue->dropped.edited_members.size(), 2u);
    EXPECT_EQ(ue->dropped.edited_members[0].first, "gate_2");
    EXPECT_EQ(ue->dropped.edited_members[0].second.position, p1.position);
    EXPECT_EQ(ue->dropped.edited_members[1].first, "gate_5");
    EXPECT_EQ(ue->dropped.edited_members[1].second.position, p4.position);
    for (const sc::SceneAsset& a : ue->scene.assets) EXPECT_FALSE(a.source_pose.has_value()) << a.name;
    // layers survive the ungroup
    sc::SceneDesc l = with_ring(set);
    l.groups[0].members[0].layer = 6;
    const auto ul = sc::ungroup(l, "track");
    ASSERT_TRUE(ul.has_value());
    ASSERT_TRUE(ul->scene.assets[0].layer.has_value());
    EXPECT_EQ(*ul->scene.assets[0].layer, 6u);
}

TEST(SceneEdit, RegenerateRefusesEditedMembersAndEqualsAFreshCall) {
    const sc::LibrarySet set = open_default();
    sc::SceneGeneratorRef ring8;
    ring8.name = "gate_ring";
    ring8.params = {{"count", 8.0}, {"radius", 6.0}};
    sc::SceneGeneratorRef ring12 = ring8;
    ring12.params = {{"count", 12.0}, {"radius", 9.0}};
    const sc::SceneDesc s = sc::add_generated_group(empty_scene(), set, ring8, "track", pose({3.0f, 0.0f, -2.0f}, glm::angleAxis(0.3f, glm::vec3(0, 1, 0)))).value();
    const std::string start = text_of(s);

    // two edited members out of eight: refused, both listed, the group named, nothing changes
    sc::SceneDesc e = sc::set_member_pose(s, "track", "gate_2", pose({1.0f, 0.85f, 1.0f})).value();
    e = sc::set_member_pose(e, "track", "gate_6", pose({-1.0f, 0.85f, 1.0f})).value();
    const std::string edited_text = text_of(e);
    const auto refused = sc::regenerate_group(e, "track", ring12);
    ASSERT_FALSE(refused.has_value());
    EXPECT_NE(refused.error().context.find("track"), std::string::npos) << refused.error().context;
    EXPECT_NE(refused.error().context.find("gate_2"), std::string::npos) << refused.error().context;
    EXPECT_NE(refused.error().context.find("gate_6"), std::string::npos) << refused.error().context;
    EXPECT_EQ(refused.error().context.find("gate_3"), std::string::npos) << "only the edited members are named";
    EXPECT_EQ(text_of(e), edited_text);
    // after reset_member on both, the same call succeeds
    e = sc::reset_member(e, "track", "gate_2").value();
    e = sc::reset_member(e, "track", "gate_6").value();
    const auto big = sc::regenerate_group(e, "track", ring12);
    ASSERT_TRUE(big.has_value()) << big.error().context;
    const sc::SceneGroup& g = *find_group(*big, "track");
    EXPECT_EQ(g.name, "track");
    EXPECT_EQ(g.pose.position, glm::vec3(3.0f, 0.0f, -2.0f)) << "the group's own pose is kept";
    EXPECT_EQ(g.source, "default:group.gate_ring");
    ASSERT_TRUE(g.generator.has_value());
    EXPECT_EQ(g.generator->params, ring12.params);
    // it equals a fresh generator call: the members' poses, in order
    const auto fresh = sc::make_gate_ring({12, 9.0});
    ASSERT_TRUE(fresh.has_value());
    ASSERT_EQ(g.members.size(), 12u);
    for (std::size_t i = 0; i < 12; ++i) {
        EXPECT_EQ(g.members[i].name, fresh->members[i].name) << i;
        EXPECT_EQ(g.members[i].pose.position, fresh->members[i].pose.position) << i;
        EXPECT_EQ(g.members[i].pose.rotation, fresh->members[i].pose.rotation) << i;
        EXPECT_EQ(g.members[i].source, "default:object.gate");
        EXPECT_FALSE(g.members[i].collider.nodes.empty());
    }
    ASSERT_EQ(g.spawns.size(), 1u);
    EXPECT_EQ(g.spawns[0].pose.position, fresh->spawns[0].pose.position);
    // changing the parameters back restores the first group byte for byte
    const auto back = sc::regenerate_group(*big, "track", ring8);
    ASSERT_TRUE(back.has_value());
    EXPECT_EQ(text_of(*back), start);
    // after a save and a reload the record is all it needs
    const auto reloaded = sc::scene_from_yaml(text_of(*big));
    ASSERT_TRUE(reloaded.has_value());
    const auto again = sc::regenerate_group(*reloaded, "track", ring8);
    ASSERT_TRUE(again.has_value()) << again.error().context;
    EXPECT_EQ(text_of(*again), start);

    // a group with no generator, another generator's name, and bad parameters are refused
    const sc::SceneDesc plain = with_ring(set, "plain");
    const auto no_gen = sc::regenerate_group(plain, "plain", ring12);
    ASSERT_FALSE(no_gen.has_value());
    EXPECT_NE(no_gen.error().context.find("plain"), std::string::npos) << no_gen.error().context;
    sc::SceneGeneratorRef other;
    other.name = "slalom";
    other.params = {{"count", 4.0}, {"spacing", 2.0}};
    EXPECT_FALSE(sc::regenerate_group(s, "track", other).has_value());
    sc::SceneGeneratorRef bad = ring8;
    bad.params = {{"count", 8.0}, {"radius", 0.5}};
    const auto small = sc::regenerate_group(s, "track", bad);
    ASSERT_FALSE(small.has_value());
    EXPECT_NE(small.error().context.find("ring radius"), std::string::npos) << small.error().context;
    EXPECT_EQ(text_of(s), start);
}

TEST(SceneEdit, EveryOperationRefusesAnUnknownGroupOrMemberByName) {
    const sc::LibrarySet set = open_default();
    sc::SceneGeneratorRef ring8;
    ring8.name = "gate_ring";
    ring8.params = {{"count", 8.0}, {"radius", 6.0}};
    const sc::SceneDesc s = sc::add_generated_group(empty_scene(), set, ring8, "track", pose({0, 0, 0})).value();
    const std::string start = text_of(s);
    const auto names = [](const spade::Error& e, const char* name) { return e.context.find(name) != std::string::npos; };

    const auto a = sc::move_group(s, "nope", pose({0, 0, 0}));
    ASSERT_FALSE(a.has_value());
    EXPECT_TRUE(names(a.error(), "nope")) << a.error().context;
    const auto b = sc::set_member_pose(s, "nope", "gate_1", pose({0, 0, 0}));
    ASSERT_FALSE(b.has_value());
    EXPECT_TRUE(names(b.error(), "nope")) << b.error().context;
    const auto c = sc::set_member_pose(s, "track", "gate_99", pose({0, 0, 0}));
    ASSERT_FALSE(c.has_value());
    EXPECT_TRUE(names(c.error(), "gate_99")) << c.error().context;
    const auto d = sc::reset_member(s, "nope", "gate_1");
    ASSERT_FALSE(d.has_value());
    EXPECT_TRUE(names(d.error(), "nope")) << d.error().context;
    const auto e = sc::reset_member(s, "track", "gate_99");
    ASSERT_FALSE(e.has_value());
    EXPECT_TRUE(names(e.error(), "gate_99")) << e.error().context;
    const auto f = sc::ungroup(s, "nope");
    ASSERT_FALSE(f.has_value());
    EXPECT_TRUE(names(f.error(), "nope")) << f.error().context;
    const auto g = sc::regenerate_group(s, "nope", ring8);
    ASSERT_FALSE(g.has_value());
    EXPECT_TRUE(names(g.error(), "nope")) << g.error().context;
    EXPECT_EQ(text_of(s), start) << "every refusal left the input as it was";
    // a bad pose is refused by the validator, by path, and changes nothing
    spade::SdfPose bad = pose({0, 0, 0});
    bad.scale = 0.0f;
    const auto h = sc::move_group(s, "track", bad);
    ASSERT_FALSE(h.has_value());
    EXPECT_EQ(h.error().context.rfind("groups[0].pose", 0), 0u) << h.error().context;
    EXPECT_EQ(text_of(s), start);
}

TEST(SceneEdit, UngroupOfAGroupWithNoSpawnsComposesTheSameWorld) {
    const sc::LibrarySet set = open_default();
    const spade::WorldDesc world = ground_world();
    sc::SceneDesc s = with_ring(set, "track", pose({4.0f, 0.0f, 1.0f}, glm::quat(0.70710678f, 0.0f, 0.70710678f, 0.0f), 2.0f));
    s.groups[0].spawns.clear();
    s.groups[0].members[2].layer = 5;
    const auto before = sc::compose(s, world);
    ASSERT_TRUE(before.has_value()) << before.error().context;
    const auto u = sc::ungroup(s, "track");
    ASSERT_TRUE(u.has_value()) << u.error().context;
    const auto after = sc::compose(u->scene, world);
    ASSERT_TRUE(after.has_value()) << after.error().context;
    EXPECT_EQ(spade::world_to_yaml(before->world).value(), spade::world_to_yaml(after->world).value());

    // with a start point the worlds differ by exactly the start point
    sc::SceneDesc with_start = with_ring(set);
    const auto b2 = sc::compose(with_start, world);
    const auto a2 = sc::compose(sc::ungroup(with_start, "track").value().scene, world);
    ASSERT_TRUE(b2.has_value() && a2.has_value());
    EXPECT_NE(spade::world_to_yaml(b2->world).value(), spade::world_to_yaml(a2->world).value());
    sc::ComposedScene trimmed = *b2;
    trimmed.world.spawns.clear();
    EXPECT_EQ(spade::world_to_yaml(trimmed.world).value(), spade::world_to_yaml(a2->world).value());

    // the first of two groups ungroups to the same world too (top-level assets come first, then the groups in order)
    sc::SceneDesc two = with_ring(set, "a", pose({0.0f, 0.0f, 0.0f}));
    two = sc::add_group(two, set, "default:group.slalom", "b", pose({9.0f, 0.0f, 0.0f})).value();
    two.groups[0].spawns.clear();
    two.groups[1].spawns.clear();
    const auto two_before = sc::compose(two, world);
    const auto two_after = sc::compose(sc::ungroup(two, "a").value().scene, world);
    ASSERT_TRUE(two_before.has_value() && two_after.has_value());
    EXPECT_EQ(spade::world_to_yaml(two_before->world).value(), spade::world_to_yaml(two_after->world).value());

    // a name that would collide is refused by name and nothing changes: the scene already holds an asset named "track/gate_1"
    sc::SceneDesc clash = with_ring(set);
    sc::SceneAsset taken = clash.groups[0].members[0];
    taken.name = "track/gate_1";
    taken.source_pose.reset();
    clash.assets.push_back(taken);
    // (that scene is itself invalid, so it has no text: the input is compared by what it holds)
    const sc::SceneDesc clash_before = clash;
    const auto refused = sc::ungroup(clash, "track");
    ASSERT_FALSE(refused.has_value());
    EXPECT_NE(refused.error().context.find("track/gate_1"), std::string::npos) << refused.error().context;
    ASSERT_EQ(clash.assets.size(), clash_before.assets.size());
    ASSERT_EQ(clash.groups.size(), 1u);
    EXPECT_EQ(clash.groups[0].members.size(), clash_before.groups[0].members.size());
    EXPECT_EQ(clash.assets.back().name, "track/gate_1");
}

TEST(SceneEdit, SettingThePoseAMemberAlreadyHasChangesNothing) {
    const sc::LibrarySet set = open_default();
    const sc::SceneDesc s = with_ring(set);
    const std::string start = text_of(s);
    const auto same = sc::set_member_pose(s, "track", "gate_4", s.groups[0].members[3].pose);
    ASSERT_TRUE(same.has_value()) << same.error().context;
    EXPECT_EQ(text_of(*same), start);
    EXPECT_FALSE(find_group(*same, "track")->members[3].source_pose.has_value()) << "an unedited member does not become edited";

    const auto edited = sc::set_member_pose(s, "track", "gate_4", pose({0.0f, 0.85f, 0.0f})).value();
    const std::string edited_text = text_of(edited);
    const auto again = sc::set_member_pose(edited, "track", "gate_4", edited.groups[0].members[3].pose);
    ASSERT_TRUE(again.has_value());
    EXPECT_EQ(text_of(*again), edited_text) << "an edited member keeps its source_pose and its pose";
}

TEST(SceneEdit, EveryOperationLeavesTheCapacityToCompose) {
    const sc::LibrarySet set = open_default();
    const spade::WorldDesc world = ground_world();
    sc::SceneGeneratorRef ring;
    ring.name = "gate_ring";
    ring.params = {{"count", 8.0}, {"radius", 6.0}};
    sc::SceneGeneratorRef bigger = ring;
    bigger.params = {{"count", 10.0}, {"radius", 8.0}};
    // the scene's spare is at the limit: a valid scene that compose refuses; the operations edit it all the same, and every result still composes to capacity_exceeded, by name
    sc::SceneDesc full = empty_scene();
    full.spare.bodies = std::numeric_limits<uint32_t>::max();
    const auto over = [&](const char* op, const sc::SceneDesc& scene) {
        const auto composed = sc::compose(scene, world);
        ASSERT_FALSE(composed.has_value()) << op;
        EXPECT_EQ(composed.error().code, Code::capacity_exceeded) << op << ": " << composed.error().context;
        EXPECT_NE(composed.error().context.find("bodies"), std::string::npos) << op << ": " << composed.error().context;
    };
    over("the empty scene itself", full);
    const auto added = sc::add_group(full, set, "default:group.gate_ring", "track", pose({0, 0, 0}));
    ASSERT_TRUE(added.has_value()) << added.error().context;
    over("add_group", *added);
    const auto generated = sc::add_generated_group(full, set, ring, "gen", pose({0, 0, 0}));
    ASSERT_TRUE(generated.has_value()) << generated.error().context;
    over("add_generated_group", *generated);
    const auto moved = sc::move_group(*generated, "gen", pose({1, 0, 1}));
    ASSERT_TRUE(moved.has_value());
    over("move_group", *moved);
    const auto edited = sc::set_member_pose(*generated, "gen", "gate_1", pose({0, 0.85f, 0}));
    ASSERT_TRUE(edited.has_value());
    over("set_member_pose", *edited);
    const auto reset = sc::reset_member(*edited, "gen", "gate_1");
    ASSERT_TRUE(reset.has_value());
    over("reset_member", *reset);
    const auto regenerated = sc::regenerate_group(*generated, "gen", bigger);
    ASSERT_TRUE(regenerated.has_value()) << regenerated.error().context;
    over("regenerate_group", *regenerated);
    const auto ungrouped = sc::ungroup(*generated, "gen");
    ASSERT_TRUE(ungrouped.has_value());
    over("ungroup", ungrouped->scene);
}

TEST(SceneEdit, UngroupingALaterGroupMovesItsMembersAheadOfTheRemainingOnes) {
    const sc::LibrarySet set = open_default();
    const spade::WorldDesc world = ground_world();
    sc::SceneDesc two = with_ring(set, "a", pose({0.0f, 0.0f, 0.0f}));
    two = sc::add_group(two, set, "default:group.slalom", "b", pose({9.0f, 0.0f, 0.0f})).value();
    const auto before = sc::compose(two, world);
    const auto after = sc::compose(sc::ungroup(two, "b").value().scene, world);
    ASSERT_TRUE(before.has_value() && after.has_value());

    // the order: before, group a's members come first (then b's); after, b's members are top-level assets and come first
    ASSERT_EQ(before->placed.size(), after->placed.size());
    EXPECT_EQ(before->placed.front().name.rfind("a/", 0), 0u);
    EXPECT_EQ(after->placed.front().name.rfind("b/", 0), 0u) << "the ungrouped members moved ahead of the group that stayed";
    EXPECT_EQ(after->placed.back().name.rfind("a/", 0), 0u);
    EXPECT_NE(spade::world_to_yaml(before->world).value(), spade::world_to_yaml(after->world).value()) << "so the world text is not byte-equal";

    // the physics set is the same: every member at the same world pose, the same number of SDF nodes
    EXPECT_EQ(before->world.sdf.nodes.size(), after->world.sdf.nodes.size());
    for (const sc::PlacedAsset& row : before->placed) {
        const auto same = std::find_if(after->placed.begin(), after->placed.end(), [&](const sc::PlacedAsset& r) { return r.name == row.name; });
        ASSERT_NE(same, after->placed.end()) << row.name;
        EXPECT_EQ(same->pose.position, row.pose.position) << row.name;
        EXPECT_EQ(same->pose.rotation, row.pose.rotation) << row.name;
    }
}
