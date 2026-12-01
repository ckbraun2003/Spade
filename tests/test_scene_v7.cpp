// test_scene_v7.cpp -- the scene file's version 7 (A2 of the builder spec; Test/Docs' bars C9, C13, C14, C16, C24, C27, C30): groups with RELATIVE member poses, saved views,
// and an asset's layer, source, source_hash and source_pose, each written only when set. Slice 1: the format and its validator. Compose and the operations are in
// test_scene_v7_compose.cpp and test_scene_edit.cpp.
//
//   SceneV7.ALayeredAssetAndMemberRoundTripByteForByte                 C13: layer 7 on an asset and on a member loads, validates, re-saves byte for byte; the scene is v7
//   SceneV7.ASceneWithNoNewKeyIsItsOldVersionByteForByte               C14: assets/scenes/*.scene.yaml write no v7 key and no v7 version
//   SceneV7.EachNewKeyMakesTheSceneV7AndNothingElseDoes                C9, C30e: a group, a view, a layer, a source, a source_hash, a generator: v7
//   SceneV7.ALayerOutOfRangeIsRefusedByItsPath                         C16: 0, 32, -1, 1.5, "x": by validate_scene and by the text, naming assets[i].layer / groups[g].members[m].layer
//   SceneV7.AV6FileWithAV7KeyIsRefusedByTheVersionGate                 C24: groups, views and layer under scene_version 6 are unknown keys blamed on v6
//   SceneV7.GroupRulesAreRefusedByDottedPath                           C24: names, '/', scale, finite, unit, a member world name taken
//   SceneV7.AGroupRoundTripsByteForByte                                C9: members, spawns, source, source_hash, source_pose, generator
//   SceneV7.ViewsRoundTripAndAreRefusedByPath                          C27: follow vehicle must exist, names unique, fov_y in (0, pi)
//   SceneV7.GeneratorRoundTripsForAllFourAndIsRefusedByTheMakeValidators   C30a, b, d
//   SceneV7.SourceRulesAreRefusedByPath                                source_hash needs a source and a sha256 form; source_pose only on a member and only when it differs
#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include "scene/scene_file.hpp"
#include "world/sdf.hpp"

namespace {

namespace sc = spade::scene;
using spade::Code;

std::string slurp(const std::filesystem::path& p) {
    std::ifstream in(p, std::ios::binary);
    std::ostringstream out;
    out << in.rdbuf();
    return out.str();
}

bool contains(const std::string& hay, const std::string& needle) { return hay.find(needle) != std::string::npos; }

std::string replace_once(std::string text, const std::string& from, const std::string& to) {
    const std::size_t at = text.find(from);
    EXPECT_NE(at, std::string::npos) << "'" << from << "' not in the text";
    if (at != std::string::npos) text.replace(at, from.size(), to);
    return text;
}

sc::SceneAsset sphere_asset(std::string name, glm::vec3 position) {
    sc::SceneAsset a;
    a.name = std::move(name);
    a.pose.position = position;
    spade::SdfNode n{};
    n.kind = static_cast<uint32_t>(spade::SdfPrim::sphere);
    n.op = static_cast<uint32_t>(spade::SdfOp::none);
    n.transform = 0;
    n.params = glm::vec4(0.5f, 0.0f, 0.0f, 0.0f);
    a.collider.transforms.push_back(spade::SdfTransform{});
    a.collider.nodes.push_back(n);
    return a;
}

sc::SceneDesc plain_scene() {
    sc::SceneDesc s;
    s.name = "v7";
    s.world.file = "ground.world.yaml";
    s.world.hash = 0x1234;
    s.assets.push_back(sphere_asset("a", {0.0f, 1.0f, 0.0f}));
    return s;
}

sc::SceneGroup two_member_group(const std::string& name = "track") {
    sc::SceneGroup g;
    g.name = name;
    g.pose.position = {10.0f, 0.0f, 5.0f};
    g.members.push_back(sphere_asset("left", {-1.0f, 1.0f, 0.0f}));
    g.members.push_back(sphere_asset("right", {1.0f, 1.0f, 0.0f}));
    sc::SceneSpawn s;
    s.name = "start";
    s.pose.position = {0.0f, 0.3f, -2.0f};
    g.spawns.push_back(s);
    return g;
}

sc::SceneDesc grouped_scene() {
    sc::SceneDesc s = plain_scene();
    s.groups.push_back(two_member_group());
    return s;
}

std::string text_of(const sc::SceneDesc& s) {
    const auto t = sc::scene_to_yaml(s);
    EXPECT_TRUE(t.has_value()) << (t.has_value() ? "" : t.error().context);
    return t.has_value() ? *t : std::string();
}

std::string version_line(const std::string& text) {
    const std::size_t at = text.find("scene_version:");
    return at == std::string::npos ? std::string() : text.substr(at, text.find('\n', at) - at);
}

// the validator's refusal text, or empty
std::string why(const sc::SceneDesc& s) {
    const auto r = sc::validate_scene(s);
    return r.has_value() ? std::string() : r.error().context;
}

bool starts_with(const std::string& text, const std::string& prefix) { return text.rfind(prefix, 0) == 0; }

}  // namespace

TEST(SceneV7, ALayeredAssetAndMemberRoundTripByteForByte) {
    sc::SceneDesc s = grouped_scene();
    s.assets[0].layer = 7;
    s.groups[0].members[1].layer = 31;
    const std::string text = text_of(s);
    EXPECT_EQ(version_line(text), "scene_version: 7");
    EXPECT_TRUE(contains(text, "layer: 7"));
    EXPECT_TRUE(contains(text, "layer: 31"));
    const auto back = sc::scene_from_yaml(text);
    ASSERT_TRUE(back.has_value()) << back.error().context;
    ASSERT_TRUE(back->assets[0].layer.has_value());
    EXPECT_EQ(*back->assets[0].layer, 7u);
    ASSERT_TRUE(back->groups[0].members[1].layer.has_value());
    EXPECT_EQ(*back->groups[0].members[1].layer, 31u);
    EXPECT_FALSE(back->groups[0].members[0].layer.has_value());
    EXPECT_EQ(text_of(*back), text) << "load then save is byte for byte";
}

TEST(SceneV7, ASceneWithNoNewKeyIsItsOldVersionByteForByte) {
    const std::filesystem::path dir = std::filesystem::path(SPADE_REPO_DIR) / "assets" / "scenes";
    int seen = 0;
    for (const auto& e : std::filesystem::directory_iterator(dir)) {
        if (e.path().filename().string().find(".scene.yaml") == std::string::npos) continue;
        const auto loaded = sc::load_scene_file(e.path());
        ASSERT_TRUE(loaded.has_value()) << e.path().string() << ": " << loaded.error().context;
        const std::string text = text_of(*loaded);
        EXPECT_NE(version_line(text), "scene_version: 7") << e.path().filename().string();
        for (const char* key : {"groups:", "views:", "layer:", "source:", "source_hash:", "source_pose:", "generator:"}) {
            EXPECT_FALSE(contains(text, key)) << e.path().filename().string() << " writes " << key;
        }
        ++seen;
    }
    EXPECT_GE(seen, 1);
    // a plain scene with no new key is not v7
    EXPECT_NE(version_line(text_of(plain_scene())), "scene_version: 7");
}

TEST(SceneV7, EachNewKeyMakesTheSceneV7AndNothingElseDoes) {
    const auto v7 = [](const sc::SceneDesc& s) { return version_line(text_of(s)) == "scene_version: 7"; };
    EXPECT_FALSE(v7(plain_scene()));
    sc::SceneDesc s = plain_scene();
    s.assets[0].layer = 3;
    EXPECT_TRUE(v7(s)) << "a layer";
    s = plain_scene();
    s.assets[0].source = "default:object.gate";
    EXPECT_TRUE(v7(s)) << "a source";
    s.assets[0].source_hash = "sha256:" + std::string(64, 'a');
    EXPECT_TRUE(v7(s)) << "a source and its hash";
    EXPECT_TRUE(v7(grouped_scene())) << "a group";
    s = plain_scene();
    sc::SceneView view;
    view.name = "main";
    s.views.push_back(view);
    EXPECT_TRUE(v7(s)) << "a view";
    s = grouped_scene();
    sc::SceneGeneratorRef gen;
    gen.name = "gate_ring";
    gen.params = {{"count", 8.0}, {"radius", 8.0}};
    s.groups[0].generator = gen;
    EXPECT_TRUE(v7(s)) << "a generator";
}

TEST(SceneV7, ALayerOutOfRangeIsRefusedByItsPath) {
    for (const uint32_t bad : {0u, 32u, 4000000000u}) {
        sc::SceneDesc s = plain_scene();
        s.assets.push_back(sphere_asset("b", {2.0f, 1.0f, 0.0f}));
        s.assets[1].layer = bad;
        EXPECT_TRUE(starts_with(why(s), "assets[1].layer")) << bad << ": '" << why(s) << "'";
        s = grouped_scene();
        s.groups[0].members[1].layer = bad;
        EXPECT_TRUE(starts_with(why(s), "groups[0].members[1].layer")) << bad << ": '" << why(s) << "'";
    }
    // through the text: zero, past the range, a negative, a fraction and a string, each naming the key's path
    sc::SceneDesc s = plain_scene();
    s.assets[0].layer = 7;
    const std::string good = text_of(s);
    for (const char* bad : {"layer: 0", "layer: 32", "layer: -1", "layer: 1.5", "layer: \"x\""}) {
        const auto r = sc::scene_from_yaml(replace_once(good, "layer: 7", bad));
        ASSERT_FALSE(r.has_value()) << bad << " was accepted";
        EXPECT_TRUE(contains(r.error().context, "assets[0].layer")) << bad << ": " << r.error().context;
        EXPECT_TRUE(contains(r.error().context, "(line ")) << bad << ": " << r.error().context;
    }
    sc::SceneDesc g = grouped_scene();
    g.groups[0].members[1].layer = 5;
    const auto r = sc::scene_from_yaml(replace_once(text_of(g), "layer: 5", "layer: 0"));
    ASSERT_FALSE(r.has_value());
    EXPECT_TRUE(contains(r.error().context, "groups[0].members[1].layer")) << r.error().context;
}

TEST(SceneV7, AV6FileWithAV7KeyIsRefusedByTheVersionGate) {
    sc::SceneDesc s = grouped_scene();
    s.assets[0].layer = 7;
    sc::SceneView view;
    view.name = "main";
    s.views.push_back(view);
    const std::string v6 = replace_once(text_of(s), "scene_version: 7", "scene_version: 6");
    const auto r = sc::scene_from_yaml(v6);
    ASSERT_FALSE(r.has_value());
    EXPECT_EQ(r.error().code, Code::invalid_argument);
    EXPECT_TRUE(contains(r.error().context, "scene schema v6")) << r.error().context;
    EXPECT_TRUE(contains(r.error().context, "(line ")) << r.error().context;
}

TEST(SceneV7, GroupRulesAreRefusedByDottedPath) {
    sc::SceneDesc s = grouped_scene();
    s.groups.push_back(two_member_group("track"));
    EXPECT_TRUE(starts_with(why(s), "groups[1].name")) << "a group name twice: '" << why(s) << "'";

    s = grouped_scene();
    s.groups[0].name.clear();
    EXPECT_TRUE(starts_with(why(s), "groups[0].name")) << why(s);
    s = grouped_scene();
    s.groups[0].name = "a/b";
    EXPECT_TRUE(starts_with(why(s), "groups[0].name")) << "a group name holds no '/': " << why(s);

    s = grouped_scene();
    s.groups[0].members[1].name = "left";
    EXPECT_TRUE(starts_with(why(s), "groups[0].members[1].name")) << "a member name twice: " << why(s);
    s = grouped_scene();
    s.groups[0].members[0].name = "l/r";
    EXPECT_TRUE(starts_with(why(s), "groups[0].members[0].name")) << "a member name holds no '/': " << why(s);
    s = grouped_scene();
    s.groups[0].spawns.push_back(s.groups[0].spawns[0]);
    EXPECT_TRUE(starts_with(why(s), "groups[0].spawns[1].name")) << "a spawn name twice: " << why(s);
    s = grouped_scene();
    s.groups[0].spawns[0].name = "a/b";
    EXPECT_TRUE(starts_with(why(s), "groups[0].spawns[0].name")) << why(s);

    s = grouped_scene();
    s.groups[0].pose.scale = 0.0f;
    EXPECT_TRUE(starts_with(why(s), "groups[0].pose.scale")) << "scale above 0: " << why(s);
    s = grouped_scene();
    s.groups[0].pose.position.x = std::numeric_limits<float>::quiet_NaN();
    EXPECT_TRUE(starts_with(why(s), "groups[0].pose")) << "finite: " << why(s);
    s = grouped_scene();
    s.groups[0].pose.rotation = glm::quat(0.0f, 0.0f, 0.0f, 0.0f);
    EXPECT_TRUE(starts_with(why(s), "groups[0].pose.orientation")) << "unit: " << why(s);
    s = grouped_scene();
    s.groups[0].members[1].pose.rotation = glm::quat(2.0f, 0.0f, 0.0f, 0.0f);
    EXPECT_TRUE(starts_with(why(s), "groups[0].members[1].pose.orientation")) << why(s);
    s = grouped_scene();
    s.groups[0].spawns[0].pose.scale = 2.0f;
    EXPECT_TRUE(starts_with(why(s), "groups[0].spawns[0].pose.scale")) << "a start point has no size: " << why(s);
    s = grouped_scene();
    s.groups[0].members.clear();
    EXPECT_TRUE(starts_with(why(s), "groups[0].members")) << "a group needs a member: " << why(s);

    // a member's world name "<group>/<member>" may not be a top-level asset's
    s = grouped_scene();
    s.assets.push_back(sphere_asset("track/left", {5.0f, 1.0f, 0.0f}));
    EXPECT_TRUE(starts_with(why(s), "groups[0].members[0].name")) << "world name taken: " << why(s);
    // the hierarchy names a group and a top-level asset by one name: they may not share it (nor a vehicle)
    s = grouped_scene();
    s.assets[0].name = "track";
    EXPECT_TRUE(starts_with(why(s), "groups[0].name")) << "a group named as an asset: " << why(s);
}

TEST(SceneV7, AGroupRoundTripsByteForByte) {
    sc::SceneDesc s = grouped_scene();
    s.groups[0].source = "default:group.gate_ring";
    s.groups[0].source_hash = "sha256:" + std::string(64, 'b');
    s.groups[0].members[0].source = "default:object.gate";
    s.groups[0].members[0].source_hash = "sha256:" + std::string(64, 'c');
    s.groups[0].members[0].source_pose = s.groups[0].members[0].pose;
    s.groups[0].members[0].pose.position.x = -2.5f;  // edited: differs from the placed pose
    s.groups[0].pose.rotation = glm::quat(0.70710678f, 0.0f, 0.70710678f, 0.0f);
    s.groups[0].pose.scale = 2.0f;
    ASSERT_TRUE(sc::validate_scene(s).has_value()) << why(s);
    const std::string text = text_of(s);
    EXPECT_EQ(version_line(text), "scene_version: 7");
    for (const char* key : {"groups:", "source: \"default:group.gate_ring\"", "source_hash:", "source_pose:", "spawns:"}) EXPECT_TRUE(contains(text, key)) << key;
    const auto back = sc::scene_from_yaml(text);
    ASSERT_TRUE(back.has_value()) << back.error().context;
    ASSERT_EQ(back->groups.size(), 1u);
    EXPECT_EQ(back->groups[0].members.size(), 2u);
    EXPECT_EQ(back->groups[0].spawns.size(), 1u);
    ASSERT_TRUE(back->groups[0].members[0].source_pose.has_value());
    EXPECT_EQ(back->groups[0].members[0].pose.position.x, -2.5f);
    EXPECT_EQ(back->groups[0].members[0].source_pose->position.x, -1.0f);
    EXPECT_FALSE(back->groups[0].members[1].source_pose.has_value());
    EXPECT_EQ(text_of(*back), text);
    // a plain group writes no `generator:` and no source keys
    const std::string plain = text_of(grouped_scene());
    EXPECT_FALSE(contains(plain, "generator:"));
    EXPECT_FALSE(contains(plain, "source"));
}

TEST(SceneV7, ViewsRoundTripAndAreRefusedByPath) {
    sc::SceneDesc s = plain_scene();
    s.vehicles.clear();
    sc::SceneView v;
    v.name = "overview";
    v.pose.position = {0.0f, 20.0f, -10.0f};
    v.fov_y = 0.9f;
    s.views.push_back(v);
    const std::string text = text_of(s);
    EXPECT_TRUE(contains(text, "views:"));
    const auto back = sc::scene_from_yaml(text);
    ASSERT_TRUE(back.has_value()) << back.error().context;
    ASSERT_EQ(back->views.size(), 1u);
    EXPECT_EQ(back->views[0].fov_y, 0.9f);
    EXPECT_FALSE(back->views[0].follow.has_value());
    EXPECT_EQ(text_of(*back), text);

    sc::SceneDesc f = s;
    sc::SceneViewFollow follow;
    follow.vehicle = "no_such_vehicle";
    follow.offset.position = {0.0f, 1.0f, -3.0f};
    f.views[0].follow = follow;
    EXPECT_TRUE(starts_with(why(f), "views[0].follow.vehicle")) << "the vehicle must exist: " << why(f);

    sc::SceneDesc dup = s;
    dup.views.push_back(v);
    EXPECT_TRUE(starts_with(why(dup), "views[1].name")) << "view names are unique: " << why(dup);
    for (const float bad : {0.0f, -0.5f, 3.14159274f, 4.0f, std::numeric_limits<float>::quiet_NaN()}) {
        sc::SceneDesc g = s;
        g.views[0].fov_y = bad;
        EXPECT_TRUE(starts_with(why(g), "views[0].fov_y")) << "fov in (0, pi): " << bad << ": " << why(g);
    }
    sc::SceneDesc unit = s;
    unit.views[0].pose.rotation = glm::quat(0.0f, 0.0f, 0.0f, 0.0f);
    EXPECT_TRUE(starts_with(why(unit), "views[0].pose.orientation")) << why(unit);
    sc::SceneDesc nameless = s;
    nameless.views[0].name.clear();
    EXPECT_TRUE(starts_with(why(nameless), "views[0].name")) << why(nameless);
}

TEST(SceneV7, GeneratorRoundTripsForAllFourAndIsRefusedByTheMakeValidators) {
    struct Case {
        const char* name;
        std::vector<std::pair<std::string, double>> params;
    };
    const std::vector<Case> cases = {
        {"gate_ring", {{"count", 11.0}, {"radius", 13.5}}},
        {"figure_eight", {{"count", 20.0}, {"radius", 21.25}}},
        {"slalom", {{"count", 5.0}, {"spacing", 2.5}}},
        {"wall_corridor", {{"segments", 6.0}, {"width", 3.5}}},
    };
    for (const Case& c : cases) {
        sc::SceneDesc s = grouped_scene();
        sc::SceneGeneratorRef gen;
        gen.name = c.name;
        gen.params = c.params;
        s.groups[0].generator = gen;
        ASSERT_TRUE(sc::validate_scene(s).has_value()) << c.name << ": " << why(s);
        const std::string text = text_of(s);
        EXPECT_EQ(version_line(text), "scene_version: 7") << c.name;
        const auto back = sc::scene_from_yaml(text);
        ASSERT_TRUE(back.has_value()) << c.name << ": " << back.error().context;
        ASSERT_TRUE(back->groups[0].generator.has_value()) << c.name;
        EXPECT_EQ(back->groups[0].generator->name, c.name);
        EXPECT_EQ(back->groups[0].generator->params, c.params);
        EXPECT_EQ(text_of(*back), text) << c.name;
    }
    // refused by name and by parameter, in the make_* calls' words, by path
    sc::SceneDesc s = grouped_scene();
    sc::SceneGeneratorRef gen;
    gen.name = "no_such_generator";
    gen.params = {{"count", 8.0}};
    s.groups[0].generator = gen;
    EXPECT_TRUE(starts_with(why(s), "groups[0].generator.name")) << why(s);
    s.groups[0].generator->name = "gate_ring";
    s.groups[0].generator->params = {{"count", 8.0}, {"radius", 0.5}};
    EXPECT_TRUE(starts_with(why(s), "groups[0].generator.params.radius")) << why(s);
    EXPECT_TRUE(contains(why(s), "ring radius")) << "the make_gate_ring words: " << why(s);
    s.groups[0].generator->params = {{"count", 2.0}, {"radius", 8.0}};
    EXPECT_TRUE(starts_with(why(s), "groups[0].generator.params.count")) << why(s);
    EXPECT_TRUE(contains(why(s), "ring count")) << why(s);
    s.groups[0].generator->params = {{"count", 8.5}, {"radius", 8.0}};
    EXPECT_TRUE(starts_with(why(s), "groups[0].generator.params.count")) << "a count is a whole number: " << why(s);
    s.groups[0].generator->params = {{"radius", 8.0}, {"count", 8.0}};
    EXPECT_TRUE(starts_with(why(s), "groups[0].generator.params")) << "the generator's own parameters, in its order: " << why(s);
    s.groups[0].generator->params = {{"count", 8.0}};
    EXPECT_TRUE(starts_with(why(s), "groups[0].generator.params")) << why(s);
    s.groups[0].generator->params = {{"count", 8.0}, {"radius", std::numeric_limits<double>::infinity()}};
    EXPECT_TRUE(starts_with(why(s), "groups[0].generator.params.radius")) << why(s);
}

TEST(SceneV7, SourceRulesAreRefusedByPath) {
    sc::SceneDesc s = plain_scene();
    s.assets[0].source_hash = "sha256:" + std::string(64, 'a');
    EXPECT_TRUE(starts_with(why(s), "assets[0].source_hash")) << "a hash with no source: " << why(s);
    s.assets[0].source = "default:object.gate";
    EXPECT_TRUE(why(s).empty()) << why(s);
    const std::vector<std::string> bad_hashes = {"sha256:abc", "md5:" + std::string(64, 'a'), "sha256:" + std::string(63, 'a') + "G"};
    for (const std::string& bad : bad_hashes) {
        s.assets[0].source_hash = bad;
        EXPECT_TRUE(starts_with(why(s), "assets[0].source_hash")) << "'" << bad << "': " << why(s);
    }
    s = plain_scene();
    s.assets[0].source_pose = s.assets[0].pose;
    s.assets[0].pose.position.x = 3.0f;
    EXPECT_TRUE(starts_with(why(s), "assets[0].source_pose")) << "a source_pose only on a group member: " << why(s);
    s = grouped_scene();
    s.groups[0].members[0].source_pose = s.groups[0].members[0].pose;
    EXPECT_TRUE(starts_with(why(s), "groups[0].members[0].source_pose")) << "equal to the pose: leave the key out: " << why(s);
    s.groups[0].members[0].pose.position.x = 9.0f;
    EXPECT_TRUE(why(s).empty()) << why(s);
    // the rest of an asset's rules apply to a member as they do to an asset
    s = grouped_scene();
    s.groups[0].members[0].collider.nodes.clear();
    s.groups[0].members[0].collider.transforms.clear();
    EXPECT_FALSE(why(s).empty()) << "a member with neither a collider nor a visual";
}
