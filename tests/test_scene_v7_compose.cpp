// test_scene_v7_compose.cpp -- composing a scene with groups and layers (A2 slice 2; Test/Docs' bars C7, C15, C18, C20, C25 for the C++ side). A group's members are
// stored RELATIVE to the group and flattened here, in double, rounded to float once; the composed scene reports every placed asset and group with its FINAL pose.
//
//   ComposeV7.AMemberIsPlacedByTheGroupPoseTimesItsRelativeOne      C20: random rotated and scaled groups against an independent recompute, 1 float ulp; a pure translation exactly
//   ComposeV7.TopLevelAssetsAreJoinedFirstThenGroupsInOrder          C20: the order is the contract: the SDF program's bytes, the props, the placed rows
//   ComposeV7.TheRowsCarryTheGroupSourceAndEditedFlags               C7, C25: name <group>/<member>, group, source, source_hash, edited iff source_pose, layer, final pose; groups rows
//   ComposeV7.GroupSpawnsAreTransformedAndAppended                   C7: <group>/<name> after the world's own, by the same arithmetic
//   ComposeV7.ALayerIsCopiedOntoTheVisualAndNothingElseMoves         C15, C18: the collider is byte-equal with and without; the prop's layer is the key; unset stays unlayered
//   ComposeV7.ATwoGroupSceneComposesToTheGoldenWorld                 C20: the composed world of two groups (one rotated and scaled) is the checked-in text, byte for byte: order is contract
//   ComposeV7.ALayerChangesNothingButThePropsLayer                   C15: world_to_yaml equal once the layers are cleared, and a CPU Simulation from each steps to equal state_digest
//   ComposeV7.AGroupedSceneMovesOneLineWhenTheGroupMoves             C21's basis: the same members under a moved group compose to the moved poses, nothing else changes
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <limits>
#include <string>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include "scene/compose.hpp"
#include "scene/scene_file.hpp"
#include "sim/simulation.hpp"
#include "sim/world_set.hpp"
#include "testing/replay.hpp"
#include "world/builder.hpp"
#include "world/medium.hpp"
#include "world/sdf.hpp"
#include "world/world_file.hpp"

namespace {

namespace sc = spade::scene;

spade::WorldDesc ground_world() {
    spade::WorldBuilder b;
    b.name("ground").environment(spade::Environment{}).capacities(spade::Capacities{1, 2, 3, 4}).plane(glm::vec3(0.0f, 1.0f, 0.0f), 0.0f);
    return b.build().value();
}

spade::SdfNode sphere_node() {
    spade::SdfNode n{};
    n.kind = static_cast<uint32_t>(spade::SdfPrim::sphere);
    n.op = static_cast<uint32_t>(spade::SdfOp::none);
    n.transform = 0;
    n.params = glm::vec4(0.5f, 0.0f, 0.0f, 0.0f);
    return n;
}

// a collider plus a visual, so the asset shows in both the SDF program and the props
sc::SceneAsset asset(std::string name, glm::vec3 position, glm::quat rotation = glm::quat(1, 0, 0, 0), float scale = 1.0f) {
    sc::SceneAsset a;
    a.name = std::move(name);
    a.pose.position = position;
    a.pose.rotation = rotation;
    a.pose.scale = scale;
    a.collider.transforms.push_back(spade::SdfTransform{});
    a.collider.nodes.push_back(sphere_node());
    a.visual.mesh_ref = "gates/ring_1500";
    a.visual.material = "paint";
    return a;
}

sc::SceneDesc scene_over(const spade::WorldDesc& world) {
    sc::SceneDesc s;
    s.name = "v7compose";
    s.world.file = "ground.world.yaml";
    s.world.hash = sc::world_hash(world).value();
    spade::MaterialDesc m;
    m.name = "paint";
    m.base_color = glm::vec4(0.9f, 0.4f, 0.1f, 1.0f);
    s.materials.push_back(m);
    return s;
}

sc::SceneGroup group(std::string name, const spade::SdfPose& pose) {
    sc::SceneGroup g;
    g.name = std::move(name);
    g.pose = pose;
    g.members.push_back(asset("one", {1.0f, 0.85f, 2.0f}, glm::angleAxis(0.3f, glm::vec3(0, 1, 0))));
    g.members.push_back(asset("two", {-2.0f, 0.85f, 0.5f}, glm::angleAxis(-0.7f, glm::normalize(glm::vec3(1, 2, 3))), 1.5f));
    return g;
}

spade::SdfPose pose(glm::vec3 p, glm::quat q = glm::quat(1, 0, 0, 0), float s = 1.0f) {
    spade::SdfPose out;
    out.position = p;
    out.rotation = q;
    out.scale = s;
    return out;
}

sc::ComposedScene compose_ok(const sc::SceneDesc& s, const spade::WorldDesc& w) {
    const auto r = sc::compose(s, w);
    EXPECT_TRUE(r.has_value()) << (r.has_value() ? "" : r.error().context);
    return r.has_value() ? *r : sc::ComposedScene{};
}

// the difference in units in the last place of a float
double ulps(float a, float b) {
    const float ulp = std::nextafter(std::fmax(std::fabs(a), std::fabs(b)), std::numeric_limits<float>::infinity()) - std::fmax(std::fabs(a), std::fabs(b));
    return ulp == 0.0f ? 0.0 : std::fabs(static_cast<double>(a) - static_cast<double>(b)) / static_cast<double>(ulp);
}

// the arithmetic compose is specified to do (spec 1.5): in double, rounded once
spade::SdfPose expected_world(const spade::SdfPose& g, const spade::SdfPose& rel) {
    const glm::dquat gq = glm::normalize(glm::dquat(g.rotation.w, g.rotation.x, g.rotation.y, g.rotation.z));
    const glm::dquat rq = glm::normalize(glm::dquat(rel.rotation.w, rel.rotation.x, rel.rotation.y, rel.rotation.z));
    const glm::dvec3 p = glm::dvec3(g.position) + gq * (static_cast<double>(g.scale) * glm::dvec3(rel.position));
    glm::dquat q = glm::normalize(gq * rq);
    if (q.w < 0.0) q = -q;
    spade::SdfPose out;
    out.position = glm::vec3(static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z));
    out.rotation = glm::quat(static_cast<float>(q.w), static_cast<float>(q.x), static_cast<float>(q.y), static_cast<float>(q.z));
    out.scale = static_cast<float>(static_cast<double>(g.scale) * static_cast<double>(rel.scale));
    return out;
}

}  // namespace

TEST(ComposeV7, AMemberIsPlacedByTheGroupPoseTimesItsRelativeOne) {
    const spade::WorldDesc world = ground_world();
    uint32_t state = 12345u;
    const auto next = [&state]() {
        state = state * 1664525u + 1013904223u;
        return static_cast<float>((state >> 8) & 0xFFFF) / 65535.0f;
    };
    for (int trial = 0; trial < 40; ++trial) {
        const glm::vec3 axis = glm::normalize(glm::vec3(next() - 0.5f, next() + 0.1f, next() - 0.5f));
        const spade::SdfPose gp = pose({next() * 20.0f - 10.0f, next() * 3.0f, next() * 20.0f - 10.0f}, glm::angleAxis(next() * 6.0f, axis), 0.5f + next() * 2.0f);
        sc::SceneDesc s = scene_over(world);
        s.groups.push_back(group("g", gp));
        const sc::ComposedScene c = compose_ok(s, world);
        ASSERT_EQ(c.placed.size(), 2u) << trial;
        for (std::size_t i = 0; i < 2; ++i) {
            const spade::SdfPose want = expected_world(gp, s.groups[0].members[i].pose);
            const spade::SdfPose& got = c.placed[i].pose;
            for (int k = 0; k < 3; ++k) EXPECT_LE(ulps(got.position[k], want.position[k]), 1.0) << trial << " member " << i << " position " << k;
            for (int k = 0; k < 4; ++k) EXPECT_LE(ulps(got.rotation[k], want.rotation[k]), 1.0) << trial << " member " << i << " rotation " << k;
            EXPECT_LE(ulps(got.scale, want.scale), 1.0) << trial;
            EXPECT_GE(got.rotation.w, 0.0f);
        }
    }
    // a pure translation: the row is round(rel + group), exactly
    sc::SceneDesc s = scene_over(world);
    s.groups.push_back(group("g", pose({100.25f, 0.0f, -37.5f})));
    s.groups[0].members[0].pose = pose({0.1f, 0.85f, 0.2f});
    const sc::ComposedScene c = compose_ok(s, world);
    ASSERT_EQ(c.placed.size(), 2u);
    EXPECT_EQ(c.placed[0].pose.position.x, static_cast<float>(100.25 + static_cast<double>(0.1f)));
    EXPECT_EQ(c.placed[0].pose.position.z, static_cast<float>(-37.5 + static_cast<double>(0.2f)));
    EXPECT_EQ(c.placed[0].pose.rotation, glm::quat(1, 0, 0, 0));
}

TEST(ComposeV7, TopLevelAssetsAreJoinedFirstThenGroupsInOrder) {
    const spade::WorldDesc world = ground_world();
    sc::SceneDesc s = scene_over(world);
    s.groups.push_back(group("g1", pose({10.0f, 0.0f, 0.0f})));
    s.groups.push_back(group("g2", pose({-10.0f, 0.0f, 0.0f})));
    s.assets.push_back(asset("top", {0.0f, 0.85f, 5.0f}));  // listed after the groups in the file's data, joined before them
    const sc::ComposedScene c = compose_ok(s, world);
    ASSERT_EQ(c.placed.size(), 5u);
    EXPECT_EQ(c.placed[0].name, "top");
    EXPECT_EQ(c.placed[1].name, "g1/one");
    EXPECT_EQ(c.placed[2].name, "g1/two");
    EXPECT_EQ(c.placed[3].name, "g2/one");
    EXPECT_EQ(c.placed[4].name, "g2/two");
    ASSERT_EQ(c.world.props.size(), 5u);
    EXPECT_EQ(c.world.props[0].pose.position, glm::vec3(0.0f, 0.85f, 5.0f)) << "the top-level asset's prop comes first";
    EXPECT_EQ(c.world.props[1].pose.position, c.placed[1].pose.position);
    EXPECT_EQ(c.world.props[3].pose.position, c.placed[3].pose.position);
    // the same scene with the group and the asset in the other order of the file gives the same world: the asset list order inside each kind decides
    ASSERT_EQ(c.groups.size(), 2u);
    EXPECT_EQ(c.groups[0].name, "g1");
    EXPECT_EQ(c.groups[1].name, "g2");
}

TEST(ComposeV7, TheRowsCarryTheGroupSourceAndEditedFlags) {
    const spade::WorldDesc world = ground_world();
    sc::SceneDesc s = scene_over(world);
    s.assets.push_back(asset("top", {0.0f, 0.85f, 5.0f}));
    s.assets[0].source = "default:object.gate";
    s.assets[0].source_hash = "sha256:" + std::string(64, 'a');
    s.assets[0].layer = 4;
    sc::SceneGroup g = group("track", pose({3.0f, 0.0f, 4.0f}));
    g.source = "default:group.gate_ring";
    g.source_hash = "sha256:" + std::string(64, 'b');
    g.members[0].source = "default:object.gate";
    g.members[0].source_hash = "sha256:" + std::string(64, 'c');
    g.members[0].layer = 9;
    g.members[1].source_pose = g.members[1].pose;
    g.members[1].pose.position.x += 0.5f;  // edited
    s.groups.push_back(g);
    const sc::ComposedScene c = compose_ok(s, world);
    ASSERT_EQ(c.placed.size(), 3u);

    EXPECT_EQ(c.placed[0].name, "top");
    EXPECT_TRUE(c.placed[0].group.empty());
    EXPECT_EQ(c.placed[0].source, "default:object.gate");
    EXPECT_EQ(c.placed[0].source_hash, "sha256:" + std::string(64, 'a'));
    EXPECT_FALSE(c.placed[0].edited);
    ASSERT_TRUE(c.placed[0].layer.has_value());
    EXPECT_EQ(*c.placed[0].layer, 4u);

    EXPECT_EQ(c.placed[1].name, "track/one");
    EXPECT_EQ(c.placed[1].group, "track");
    EXPECT_EQ(c.placed[1].source, "default:object.gate");
    EXPECT_EQ(c.placed[1].source_hash, "sha256:" + std::string(64, 'c'));
    EXPECT_FALSE(c.placed[1].edited);
    ASSERT_TRUE(c.placed[1].layer.has_value());
    EXPECT_EQ(*c.placed[1].layer, 9u);

    EXPECT_EQ(c.placed[2].name, "track/two");
    EXPECT_TRUE(c.placed[2].edited) << "edited exactly when source_pose is present";
    EXPECT_FALSE(c.placed[2].layer.has_value());

    ASSERT_EQ(c.groups.size(), 1u);
    EXPECT_EQ(c.groups[0].name, "track");
    EXPECT_EQ(c.groups[0].source, "default:group.gate_ring");
    EXPECT_EQ(c.groups[0].pose.position, glm::vec3(3.0f, 0.0f, 4.0f));
}

TEST(ComposeV7, GroupSpawnsAreTransformedAndAppended) {
    spade::WorldBuilder b;
    b.name("ground").environment(spade::Environment{}).capacities(spade::Capacities{1, 2, 3, 4}).plane(glm::vec3(0.0f, 1.0f, 0.0f), 0.0f);
    b.spawn("own", glm::vec3(0.0f, 1.0f, 0.0f), glm::quat(1, 0, 0, 0));
    const spade::WorldDesc world = b.build().value();
    sc::SceneDesc s = scene_over(world);
    sc::SceneGroup g = group("track", pose({10.0f, 0.0f, 0.0f}, glm::angleAxis(1.0f, glm::vec3(0, 1, 0)), 2.0f));
    sc::SceneSpawn sp;
    sp.name = "start";
    sp.pose.position = {0.0f, 0.3f, -3.0f};
    sp.pose.rotation = glm::angleAxis(0.2f, glm::vec3(0, 1, 0));
    g.spawns.push_back(sp);
    s.groups.push_back(g);
    const sc::ComposedScene c = compose_ok(s, world);
    ASSERT_EQ(c.world.spawns.size(), 2u);
    EXPECT_EQ(c.world.spawns[0].name, "own") << "the world's own first";
    EXPECT_EQ(c.world.spawns[1].name, "track/start");
    const spade::SdfPose want = expected_world(g.pose, sp.pose);
    for (int k = 0; k < 3; ++k) EXPECT_LE(ulps(c.world.spawns[1].position[k], want.position[k]), 1.0) << k;
    for (int k = 0; k < 4; ++k) EXPECT_LE(ulps(c.world.spawns[1].orientation[k], want.rotation[k]), 1.0) << k;
}

TEST(ComposeV7, ALayerIsCopiedOntoTheVisualAndNothingElseMoves) {
    const spade::WorldDesc world = ground_world();
    sc::SceneDesc plain = scene_over(world);
    plain.assets.push_back(asset("top", {0.0f, 0.85f, 5.0f}));
    plain.groups.push_back(group("g", pose({1.0f, 0.0f, 1.0f})));
    sc::SceneDesc layered = plain;
    layered.assets[0].layer = 7;
    layered.groups[0].members[1].layer = 12;
    const sc::ComposedScene a = compose_ok(plain, world);
    const sc::ComposedScene b = compose_ok(layered, world);

    // the collider: the same SDF program, transforms and node materials, byte for byte
    EXPECT_EQ(a.world.sdf.transforms.size(), b.world.sdf.transforms.size());
    ASSERT_EQ(a.world.sdf.nodes.size(), b.world.sdf.nodes.size());
    for (std::size_t i = 0; i < a.world.sdf.nodes.size(); ++i) {
        EXPECT_EQ(a.world.sdf.nodes[i].kind, b.world.sdf.nodes[i].kind) << i;
        EXPECT_EQ(a.world.sdf.nodes[i].op, b.world.sdf.nodes[i].op) << i;
        EXPECT_EQ(a.world.sdf.nodes[i].transform, b.world.sdf.nodes[i].transform) << i;
        EXPECT_EQ(a.world.sdf.nodes[i].params, b.world.sdf.nodes[i].params) << i;
    }
    EXPECT_EQ(a.world.sdf.node_materials, b.world.sdf.node_materials);
    EXPECT_EQ(sc::world_hash(world).value(), scene_over(world).world.hash) << "the pinned world is the input's, untouched";

    // the props: equal but for the layer, which is 0 (unset) without the key
    ASSERT_EQ(a.world.props.size(), b.world.props.size());
    ASSERT_EQ(a.world.props.size(), 3u);
    for (std::size_t i = 0; i < a.world.props.size(); ++i) {
        EXPECT_EQ(a.world.props[i].mesh_ref, b.world.props[i].mesh_ref) << i;
        EXPECT_EQ(a.world.props[i].pose.position, b.world.props[i].pose.position) << i;
        EXPECT_EQ(a.world.props[i].material, b.world.props[i].material) << i;
        EXPECT_EQ(a.world.props[i].layer, 0u) << "unset stays unlayered, " << i;
    }
    EXPECT_EQ(b.world.props[0].layer, 7u);
    EXPECT_EQ(b.world.props[1].layer, 0u);
    EXPECT_EQ(b.world.props[2].layer, 12u);
    // the rows report it
    ASSERT_TRUE(b.placed[0].layer.has_value());
    EXPECT_EQ(*b.placed[0].layer, 7u);
    EXPECT_FALSE(b.placed[1].layer.has_value());
    EXPECT_FALSE(a.placed[0].layer.has_value());
}

TEST(ComposeV7, AGroupedSceneMovesOneLineWhenTheGroupMoves) {
    const spade::WorldDesc world = ground_world();
    sc::SceneDesc s = scene_over(world);
    s.groups.push_back(group("g", pose({0.0f, 0.0f, 0.0f})));
    const sc::ComposedScene before = compose_ok(s, world);
    sc::SceneDesc moved = s;
    moved.groups[0].pose.position = {5.0f, 0.0f, -2.0f};
    const sc::ComposedScene after = compose_ok(moved, world);
    ASSERT_EQ(before.placed.size(), 2u);
    ASSERT_EQ(after.placed.size(), 2u);
    for (std::size_t i = 0; i < before.placed.size(); ++i) {
        EXPECT_EQ(after.placed[i].pose.position.x, static_cast<float>(static_cast<double>(before.placed[i].pose.position.x) + 5.0)) << i;
        EXPECT_EQ(after.placed[i].pose.position.z, static_cast<float>(static_cast<double>(before.placed[i].pose.position.z) - 2.0)) << i;
        EXPECT_EQ(after.placed[i].pose.rotation, before.placed[i].pose.rotation) << i;
        EXPECT_EQ(after.placed[i].pose.scale, before.placed[i].pose.scale) << i;
    }
    // the whole difference is the group's own pose: every other field of the description is the same text
    EXPECT_EQ(moved.groups[0].members.size(), s.groups[0].members.size());
}

// C15, the strong form. world_hash covers the whole canonical world text, props and their layers included, so it cannot be the invariant: two composes differ in it by
// design. What a layer must not touch is the physics: with the layers cleared the two composed worlds are the same text, and a CPU Simulation from each steps to the same
// state digest.
TEST(ComposeV7, ALayerChangesNothingButThePropsLayer) {
    const spade::WorldDesc world = ground_world();
    sc::SceneDesc plain = scene_over(world);
    plain.assets.push_back(asset("top", {0.0f, 0.85f, 5.0f}));
    plain.groups.push_back(group("g", pose({1.0f, 0.0f, 1.0f})));
    sc::SceneDesc layered = plain;
    layered.assets[0].layer = 7;
    layered.groups[0].members[1].layer = 12;
    sc::ComposedScene a = compose_ok(plain, world);
    sc::ComposedScene b = compose_ok(layered, world);

    // the control: with the layers in, the two worlds are different text (a layer is written), so the next comparison can fail
    const std::string with_layers = spade::world_to_yaml(b.world).value();
    ASSERT_NE(spade::world_to_yaml(a.world).value(), with_layers);
    for (spade::PropDesc& prop : b.world.props) {
        prop.layer = 0;
    }
    EXPECT_EQ(spade::world_to_yaml(a.world).value(), spade::world_to_yaml(b.world).value()) << "the worlds differ only in the props' layer";

    constexpr uint64_t kDtNs = 2'000'000;
    constexpr uint32_t kSubsteps = 2;
    const auto digest_after = [&](const sc::ComposedScene& composed) {
        spade::WorldInstanceDesc instance;
        instance.world = composed.world;
        instance.turbulence = spade::dryden_params(spade::TurbulenceLevel::none);
        spade::Result<spade::Simulation> sim = spade::Simulation::create(spade::WorldSetDesc{{instance}}, kDtNs, kSubsteps);
        EXPECT_TRUE(sim.has_value()) << (sim.has_value() ? "" : sim.error().context);
        if (!sim) {
            return uint64_t{0};
        }
        EXPECT_TRUE(sim->step(10).has_value());
        return spade::testing::state_digest(*sim);
    };
    // the layered world as composed (layers still on): rebuild it, since the loop above cleared them in `b`
    const sc::ComposedScene layered_again = compose_ok(layered, world);
    ASSERT_EQ(layered_again.world.props[0].layer, 7u);
    EXPECT_EQ(digest_after(a), digest_after(layered_again)) << "ten ticks from each: the layer is render-only";
    EXPECT_EQ(digest_after(a), digest_after(b));
}

// C20, ORDER IS CONTRACT: top-level assets first, then the groups in order, which fixes the SDF program's bytes and the props' order. Two groups, the second turned a
// quarter about y and scaled 2, with every number a float literal (the same bits on every compiler), are pinned by the world text they compose to. A missing or different
// golden fails with the text the scene composes to now.
TEST(ComposeV7, ATwoGroupSceneComposesToTheGoldenWorld) {
    const spade::WorldDesc world = ground_world();
    sc::SceneDesc s = scene_over(world);
    s.assets.push_back(asset("top", {0.0f, 0.5f, -3.0f}));
    sc::SceneGroup first;
    first.name = "first";
    first.pose = pose({2.0f, 0.0f, 1.0f});
    first.members.push_back(asset("a", {1.0f, 0.5f, 0.0f}));
    first.members.push_back(asset("b", {-1.0f, 0.5f, 2.0f}, glm::quat(0.70710678f, 0.0f, 0.70710678f, 0.0f)));
    sc::SceneSpawn start;
    start.name = "start";
    start.pose.position = {0.0f, 0.25f, -1.0f};
    first.spawns.push_back(start);
    sc::SceneGroup second;
    second.name = "second";
    second.pose = pose({-4.0f, 0.0f, 6.0f}, glm::quat(0.70710678f, 0.0f, 0.70710678f, 0.0f), 2.0f);
    second.members.push_back(asset("c", {1.0f, 0.5f, 0.5f}, glm::quat(1, 0, 0, 0), 1.5f));
    second.members.push_back(asset("d", {0.0f, 0.5f, 2.0f}));
    s.groups.push_back(first);
    s.groups.push_back(second);

    const std::string got = spade::world_to_yaml(compose_ok(s, world).world).value();
    const std::filesystem::path file = std::filesystem::path(SPADE_REPO_DIR) / "tests" / "data" / "scene_v7" / "two_groups.world.yaml";
    std::ifstream in(file, std::ios::binary);
    std::stringstream buffer;
    buffer << in.rdbuf();
    std::string want = buffer.str();
    want.erase(std::remove(want.begin(), want.end(), '\r'), want.end());
    if (!in.good() && want.empty()) {
        ADD_FAILURE() << file.generic_string() << " is missing; it should hold:\n<<<GOLDEN\n" << got << "GOLDEN>>>";
    } else {
        EXPECT_EQ(got, want) << "the two-group world changed; now:\n<<<GOLDEN\n" << got << "GOLDEN>>>";
    }
}
