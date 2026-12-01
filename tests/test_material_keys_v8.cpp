// test_material_keys_v8.cpp -- realistic materials in the scene file (schema version 8) and the object file (version 2); Test/Docs MK1-MK3, MK5, MK7's Core half. The world file
// (version 6) is tests/test_world_file_v6.cpp. A scene's or an object's material accepts the world file's two optional keys: `pattern` (any kind, carbon on a drone arm included)
// and `pbr: {metallic, roughness}`. Both are written only when a material has one, so every scene and object without them keeps the version it has today, byte for byte;
// an older document with either is refused by the version gate naming the key and its schema.
//
//   MaterialKeysV8.ASceneMaterialWithPbrOrAPatternIsWrittenAsVersion8AndRoundTrips   MK1, MK2: pbr, carbon, checker: bits and canonical text; a plain scene keeps its version
//   MaterialKeysV8.ASceneKeyInAnOlderDocumentIsRefusedNamingItAndItsSchema           MK1: v7..v1 documents; a future version is schema_mismatch
//   MaterialKeysV8.ASceneRefusalNamesTheMaterialAndTheKey                            MK3: dotted path, line and column, the world file's rules
//   MaterialKeysV8.TheSceneValidationRefusesWhatTheFileCannotRepresent               MK3: in memory, at the edges; a pattern is no longer refused
//   MaterialKeysV8.AnObjectMaterialWithPbrOrAPatternIsWrittenAsVersion2              MK1, MK2: object_version 2 only when used; v1 files re-save as they were
//   MaterialKeysV8.AnObjectKeyInAVersion1DocumentIsRefusedNamingIt                   MK1: object schema v1 names it; version 3 is schema_mismatch
//   MaterialKeysV8.PlacingAnObjectCarriesItsMaterialsAndRefusesAConflict             add_object: pbr and pattern reach the scene; same name, a different pbr or pattern: a conflict
//   MaterialKeysV8.ComposeCarriesBothIntoTheWorld                                    MK5: the composed world holds the pattern and the pbr, written as world version 6
#include <gtest/gtest.h>

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <utility>

#include <glm/glm.hpp>

#include "scene/compose.hpp"
#include "scene/object_file.hpp"
#include "scene/scene_file.hpp"
#include "world/builder.hpp"
#include "world/sdf.hpp"
#include "world/world_file.hpp"

namespace {

namespace sc = spade::scene;
using spade::Code;
using spade::MaterialDesc;
using spade::SurfacePatternDesc;
using spade::SurfacePatternKind;

[[nodiscard]] bool contains(const std::string& hay, const std::string& needle) { return hay.find(needle) != std::string::npos; }

[[nodiscard]] std::string replace_once(std::string text, const std::string& from, const std::string& to) {
    const std::size_t at = text.find(from);
    EXPECT_NE(at, std::string::npos) << "'" << from << "' not in the text";
    if (at != std::string::npos) text.replace(at, from.size(), to);
    return text;
}

// The line `key: value` at a line's start, the header comment's mentions left out.
[[nodiscard]] std::string key_line(const std::string& text, const std::string& key) {
    const std::size_t at = text.find("\n" + key + ":");
    return at == std::string::npos ? std::string() : text.substr(at + 1, text.find('\n', at + 1) - at - 1);
}

[[nodiscard]] SurfacePatternDesc carbon_pattern() {
    SurfacePatternDesc p;
    p.kind = SurfacePatternKind::carbon;
    p.colour_a = glm::vec3(0.0625f);
    p.colour_b = glm::vec3(0.125f, 0.125f, 0.140625f);
    p.scale_m = 0.25f;
    return p;
}

[[nodiscard]] SurfacePatternDesc checker_pattern() {
    SurfacePatternDesc p;
    p.kind = SurfacePatternKind::checker;
    p.colour_a = glm::vec3(0.25f);
    p.colour_b = glm::vec3(0.75f);
    return p;
}

[[nodiscard]] MaterialDesc material(const std::string& name) {
    MaterialDesc m;
    m.name = name;
    m.base_color = glm::vec4(0.5f, 0.5f, 0.5f, 1.0f);
    return m;
}

[[nodiscard]] sc::SceneAsset sphere_asset(const std::string& name, const std::string& material_name) {
    sc::SceneAsset a;
    a.name = name;
    a.pose.position = glm::vec3(0.0f, 1.0f, 0.0f);
    spade::SdfNode n{};
    n.kind = static_cast<uint32_t>(spade::SdfPrim::sphere);
    n.op = static_cast<uint32_t>(spade::SdfOp::none);
    n.transform = 0;
    n.params = glm::vec4(0.5f, 0.0f, 0.0f, 0.0f);
    a.collider.transforms.push_back(spade::SdfTransform{});
    a.collider.nodes.push_back(n);
    a.collider_materials = {material_name};
    a.visual = {"props/ball", material_name};
    return a;
}

// A scene whose one material is `m` and whose one asset names it.
[[nodiscard]] sc::SceneDesc scene_with(const MaterialDesc& m) {
    sc::SceneDesc s;
    s.name = "v8";
    s.world.file = "ground.world.yaml";
    s.world.hash = 0x1234;
    s.materials.push_back(m);
    s.assets.push_back(sphere_asset("a", m.name));
    return s;
}

[[nodiscard]] std::string scene_text(const sc::SceneDesc& s) {
    const spade::Result<std::string> text = sc::scene_to_yaml(s);
    EXPECT_TRUE(text.has_value()) << text.error().context;
    return text.has_value() ? *text : std::string();
}

[[nodiscard]] MaterialDesc with_pbr(float metallic, float roughness) {
    MaterialDesc m = material("paint");
    m.pbr = spade::PbrDesc{metallic, roughness};
    return m;
}

[[nodiscard]] MaterialDesc with_pattern(const SurfacePatternDesc& p) {
    MaterialDesc m = material("paint");
    m.pattern = p;
    return m;
}

[[nodiscard]] std::string scene_error(const std::string& text) {
    const spade::Result<sc::SceneDesc> r = sc::scene_from_yaml(text);
    EXPECT_FALSE(r.has_value()) << "expected a refusal:\n" << text;
    return r.has_value() ? std::string() : r.error().context;
}

[[nodiscard]] sc::ObjectFile object_with(const MaterialDesc& m) {
    sc::ObjectFile f;
    f.object = sphere_asset("ball", m.name);
    f.materials = {m};
    return f;
}

[[nodiscard]] std::string object_text(const sc::ObjectFile& f) {
    const spade::Result<std::string> text = sc::object_to_yaml(f);
    EXPECT_TRUE(text.has_value()) << text.error().context;
    return text.has_value() ? *text : std::string();
}

[[nodiscard]] std::string object_error(const std::string& text) {
    const spade::Result<sc::ObjectFile> r = sc::object_from_yaml(text);
    EXPECT_FALSE(r.has_value()) << "expected a refusal:\n" << text;
    return r.has_value() ? std::string() : r.error().context;
}

// The text of the material line, replaced: `tail` follows `shading: "lambert", `.
[[nodiscard]] std::string with_tail(const std::string& text, const std::string& tail) {
    const std::size_t begin = text.find("  - {name: \"paint\"");
    EXPECT_NE(begin, std::string::npos) << text;
    const std::size_t end = text.find('\n', begin);
    return text.substr(0, begin) + "  - {name: \"paint\", base_color: [0.5, 0.5, 0.5, 1], shading: \"lambert\", " + tail + "}" + text.substr(end);
}

}  // namespace

TEST(MaterialKeysV8, ASceneMaterialWithPbrOrAPatternIsWrittenAsVersion8AndRoundTrips) {
    // MK1, MK2
    for (const MaterialDesc& m : {with_pbr(0.5f, 0.1f), with_pbr(0.0f, 0.04f), with_pbr(1.0f, 1.0f), with_pattern(carbon_pattern()), with_pattern(checker_pattern())}) {
        const sc::SceneDesc scene = scene_with(m);
        const std::string text = scene_text(scene);
        EXPECT_EQ(key_line(text, "scene_version"), "scene_version: 8") << text;
        const spade::Result<sc::SceneDesc> back = sc::scene_from_yaml(text);
        ASSERT_TRUE(back.has_value()) << back.error().context;
        ASSERT_EQ(back->materials.size(), 1u);
        EXPECT_EQ(back->materials[0].pbr.has_value(), m.pbr.has_value());
        if (m.pbr) {
            EXPECT_EQ(std::bit_cast<uint32_t>(back->materials[0].pbr->metallic), std::bit_cast<uint32_t>(m.pbr->metallic));
            EXPECT_EQ(std::bit_cast<uint32_t>(back->materials[0].pbr->roughness), std::bit_cast<uint32_t>(m.pbr->roughness));
        }
        ASSERT_EQ(back->materials[0].pattern.has_value(), m.pattern.has_value());
        if (m.pattern) {
            EXPECT_EQ(back->materials[0].pattern->kind, m.pattern->kind);
            EXPECT_EQ(back->materials[0].pattern->scale_m, m.pattern->scale_m);
        }
        EXPECT_EQ(scene_text(*back), text) << "canonical text: save, load, save";
    }
    // the pinned lines: the same encoding as the world file's
    EXPECT_TRUE(contains(scene_text(scene_with(with_pbr(0.5f, 0.25f))), "  - {name: \"paint\", base_color: [0.5, 0.5, 0.5, 1], shading: \"lambert\", pbr: {metallic: 0.5, roughness: 0.25}}"));
    EXPECT_TRUE(contains(scene_text(scene_with(with_pattern(carbon_pattern()))),
                         "shading: \"lambert\", pattern: {kind: carbon, colour_a: [0.0625, 0.0625, 0.0625], colour_b: [0.125, 0.125, 0.140625], scale_m: 0.25}}"));
    // a scene with neither keeps its version, whatever else it holds
    EXPECT_EQ(key_line(scene_text(scene_with(material("paint"))), "scene_version"), "scene_version: 1");
    sc::SceneDesc grouped = scene_with(material("paint"));
    sc::SceneGroup group;
    group.name = "track";
    group.members.push_back(sphere_asset("m1", "paint"));
    grouped.groups.push_back(group);
    const std::string grouped_text = scene_text(grouped);
    EXPECT_EQ(key_line(grouped_text, "scene_version"), "scene_version: 7");
    grouped.materials[0].pbr = spade::PbrDesc{0.5f, 0.5f};
    EXPECT_EQ(key_line(scene_text(grouped), "scene_version"), "scene_version: 8") << "the highest of what it holds";
}

TEST(MaterialKeysV8, ASceneKeyInAnOlderDocumentIsRefusedNamingItAndItsSchema) {
    // MK1
    const std::string pbr_text = scene_text(scene_with(with_pbr(0.5f, 0.25f)));
    const std::string pattern_text = scene_text(scene_with(with_pattern(carbon_pattern())));
    for (const char* older : {"7", "6", "5", "4", "3", "2", "1"}) {
        const std::string pbr_error = scene_error(replace_once(pbr_text, "scene_version: 8", std::string("scene_version: ") + older));
        EXPECT_TRUE(contains(pbr_error, "'pbr'")) << older << ": " << pbr_error;
        EXPECT_TRUE(contains(pbr_error, std::string("scene schema v") + older)) << older << ": " << pbr_error;
        const std::string pattern_error = scene_error(replace_once(pattern_text, "scene_version: 8", std::string("scene_version: ") + older));
        EXPECT_TRUE(contains(pattern_error, "'pattern'")) << older << ": " << pattern_error;
        EXPECT_TRUE(contains(pattern_error, std::string("scene schema v") + older)) << older << ": " << pattern_error;
    }
    const spade::Result<sc::SceneDesc> future = sc::scene_from_yaml(replace_once(pbr_text, "scene_version: 8", "scene_version: 9"));
    ASSERT_FALSE(future.has_value());
    EXPECT_EQ(future.error().code, Code::schema_mismatch);
}

TEST(MaterialKeysV8, ASceneRefusalNamesTheMaterialAndTheKey) {
    // MK3: the world file's rules, the scene's path
    const std::string base = scene_text(scene_with(with_pbr(0.5f, 0.25f)));
    const auto expect_refused = [&](const std::string& tail, const std::string& key) {
        const std::string error = scene_error(with_tail(base, tail));
        EXPECT_TRUE(contains(error, "scene.materials[0] ('paint')")) << tail << ": " << error;
        EXPECT_TRUE(contains(error, key)) << tail << ": " << error;
        EXPECT_TRUE(contains(error, "(line ")) << tail << ": " << error;
    };
    for (const char* bad : {"1.5", "-0.1", ".nan", "\"half\""}) expect_refused(std::string("pbr: {metallic: ") + bad + ", roughness: 0.5}", "metallic");
    for (const char* bad : {"0.039", "0", "1.001", ".inf", "\"rough\""}) expect_refused(std::string("pbr: {metallic: 0.5, roughness: ") + bad + "}", "roughness");
    expect_refused("pbr: {metallic: 0.5}", "roughness");
    expect_refused("pbr: {roughness: 0.5}", "metallic");
    expect_refused("pbr: {metallic: 0.5, roughness: 0.5, shine: 1}", "shine");
    expect_refused("pbr: 0.5", "pbr");
    expect_refused("pattern: {kind: carbon, colour_a: [0, 0, 0], colour_b: [1, 1, 1], contrast: 1}", "contrast");
    expect_refused("pattern: {kind: carbon, colour_a: [0, 0, 0], colour_b: [1, 1, 1], seed: 0}", "seed");
    expect_refused("pattern: {kind: carbon, colour_a: [0, 0, 0], colour_b: [1, 1, 1], axis: x}", "axis");
    expect_refused("pattern: {kind: Carbon, colour_a: [0, 0, 0], colour_b: [1, 1, 1]}", "carbon");
    expect_refused("pattern: {kind: checker, colour_a: [0, 0, 0], colour_b: [1, 1, 2]}", "colour_b");
    // the edges and every kind read
    for (const char* ok : {"pbr: {metallic: 0, roughness: 0.04}", "pbr: {metallic: 1, roughness: 1}",
                           "pattern: {kind: stripes, colour_a: [0, 0, 0], colour_b: [1, 1, 1], axis: z}",
                           "pattern: {kind: asphalt, colour_a: [0, 0, 0], colour_b: [1, 1, 1], contrast: 0.5, seed: 3}",
                           "pattern: {kind: carbon, colour_a: [0, 0, 0], colour_b: [1, 1, 1]}",
                           "pattern: {kind: checker, colour_a: [0, 0, 0], colour_b: [1, 1, 1]}, pbr: {metallic: 0.5, roughness: 0.5}"}) {
        const spade::Result<sc::SceneDesc> r = sc::scene_from_yaml(with_tail(base, ok));
        EXPECT_TRUE(r.has_value()) << ok << ": " << (r.has_value() ? "" : r.error().context);
    }
}

TEST(MaterialKeysV8, TheSceneValidationRefusesWhatTheFileCannotRepresent) {
    // MK3 in memory
    const auto refused = [](const MaterialDesc& m, const std::string& key) {
        const spade::Result<void> r = sc::validate_scene(scene_with(m));
        ASSERT_FALSE(r.has_value()) << "accepted";
        EXPECT_TRUE(contains(r.error().context, key)) << r.error().context;
        EXPECT_FALSE(sc::scene_to_yaml(scene_with(m)).has_value()) << "and it is not written";
    };
    const float nan = std::numeric_limits<float>::quiet_NaN();
    refused(with_pbr(-0.001f, 0.5f), "metallic");
    refused(with_pbr(1.001f, 0.5f), "metallic");
    refused(with_pbr(nan, 0.5f), "metallic");
    refused(with_pbr(0.5f, 0.039f), "roughness");
    refused(with_pbr(0.5f, 1.001f), "roughness");
    refused(with_pbr(0.5f, nan), "roughness");
    SurfacePatternDesc contrasty = carbon_pattern();
    contrasty.contrast = 0.5f;
    refused(with_pattern(contrasty), "contrast");
    // what the file now carries is accepted: a pattern of any kind
    EXPECT_TRUE(sc::validate_scene(scene_with(with_pattern(carbon_pattern()))).has_value());
    EXPECT_TRUE(sc::validate_scene(scene_with(with_pattern(checker_pattern()))).has_value());
    EXPECT_TRUE(sc::validate_scene(scene_with(with_pbr(0.0f, 0.04f))).has_value());
}

TEST(MaterialKeysV8, AnObjectMaterialWithPbrOrAPatternIsWrittenAsVersion2) {
    // MK1, MK2
    for (const MaterialDesc& m : {with_pbr(0.5f, 0.1f), with_pbr(1.0f, 1.0f), with_pattern(carbon_pattern()), with_pattern(checker_pattern())}) {
        const sc::ObjectFile file = object_with(m);
        const std::string text = object_text(file);
        EXPECT_EQ(key_line(text, "object_version"), "object_version: 2") << text;
        EXPECT_TRUE(contains(text, "schema version 2.")) << "the header says so";
        const spade::Result<sc::ObjectFile> back = sc::object_from_yaml(text);
        ASSERT_TRUE(back.has_value()) << back.error().context;
        ASSERT_EQ(back->materials.size(), 1u);
        EXPECT_EQ(back->materials[0].pbr.has_value(), m.pbr.has_value());
        EXPECT_EQ(back->materials[0].pattern.has_value(), m.pattern.has_value());
        EXPECT_EQ(object_text(*back), text) << "canonical text: save, load, save";
    }
    // an object without them is the version-1 text it was
    const std::string plain = object_text(object_with(material("paint")));
    EXPECT_EQ(key_line(plain, "object_version"), "object_version: 1");
    EXPECT_TRUE(contains(plain, "schema version 1."));
    EXPECT_TRUE(contains(object_text(object_with(with_pbr(0.5f, 0.25f))), "  - {name: \"paint\", base_color: [0.5, 0.5, 0.5, 1], shading: \"lambert\", pbr: {metallic: 0.5, roughness: 0.25}}"));
    // the object's own errors name the material and the key under the object's paths
    const std::string two = object_text(object_with(with_pbr(0.5f, 0.25f)));
    const std::string bad = replace_once(two, "pbr: {metallic: 0.5, roughness: 0.25}", "pbr: {metallic: 2, roughness: 0.25}");
    const std::string error = object_error(bad);
    EXPECT_TRUE(contains(error, "materials[0] ('paint').pbr")) << error;
    EXPECT_TRUE(contains(error, "metallic")) << error;
    EXPECT_TRUE(contains(error, "(line ")) << error;
}

TEST(MaterialKeysV8, AnObjectKeyInAVersion1DocumentIsRefusedNamingIt) {
    // MK1
    const std::string pbr_text = object_text(object_with(with_pbr(0.5f, 0.25f)));
    const std::string pattern_text = object_text(object_with(with_pattern(carbon_pattern())));
    const std::string pbr_error = object_error(replace_once(pbr_text, "object_version: 2", "object_version: 1"));
    EXPECT_TRUE(contains(pbr_error, "'pbr'")) << pbr_error;
    EXPECT_TRUE(contains(pbr_error, "object schema v1")) << pbr_error;
    const std::string pattern_error = object_error(replace_once(pattern_text, "object_version: 2", "object_version: 1"));
    EXPECT_TRUE(contains(pattern_error, "'pattern'")) << pattern_error;
    EXPECT_TRUE(contains(pattern_error, "object schema v1")) << pattern_error;
    const spade::Result<sc::ObjectFile> future = sc::object_from_yaml(replace_once(pbr_text, "object_version: 2", "object_version: 3"));
    ASSERT_FALSE(future.has_value());
    EXPECT_EQ(future.error().code, Code::schema_mismatch);
    EXPECT_TRUE(contains(future.error().context, "reads versions 1-2") || contains(future.error().context, "1 and 2") || contains(future.error().context, "1-2")) << future.error().context;
}

TEST(MaterialKeysV8, PlacingAnObjectCarriesItsMaterialsAndRefusesAConflict) {
    // the object's materials reach the scene whole, and a same-name material that differs in pbr or pattern is a conflict, as a different base_color is
    sc::SceneDesc scene;
    scene.name = "place";
    scene.world.file = "ground.world.yaml";
    scene.world.hash = 0x1234;
    MaterialDesc shiny = with_pbr(0.75f, 0.1f);
    shiny.pattern = carbon_pattern();
    ASSERT_TRUE(sc::add_object(scene, object_with(shiny), "ball_1", spade::SdfPose{}).has_value());
    ASSERT_EQ(scene.materials.size(), 1u);
    ASSERT_TRUE(scene.materials[0].pbr.has_value());
    ASSERT_TRUE(scene.materials[0].pattern.has_value());
    EXPECT_EQ(scene.materials[0].pattern->kind, SurfacePatternKind::carbon);
    EXPECT_EQ(key_line(scene_text(scene), "scene_version"), "scene_version: 8") << "and the scene is version 8 for it";
    // the identical material is reused
    ASSERT_TRUE(sc::add_object(scene, object_with(shiny), "ball_2", spade::SdfPose{}).has_value());
    EXPECT_EQ(scene.materials.size(), 1u);
    // a different pbr, a different pattern, a missing pbr: each a conflict naming the material
    MaterialDesc rougher = shiny;
    rougher.pbr = spade::PbrDesc{0.75f, 0.5f};
    MaterialDesc plain = shiny;
    plain.pbr.reset();
    MaterialDesc checkered = shiny;
    checkered.pattern = checker_pattern();
    for (const MaterialDesc& other : {rougher, plain, checkered}) {
        const spade::Result<void> r = sc::add_object(scene, object_with(other), "ball_3", spade::SdfPose{});
        ASSERT_FALSE(r.has_value()) << "a same-name material that differs was reused";
        EXPECT_TRUE(contains(r.error().context, "material 'paint'")) << r.error().context;
    }
    EXPECT_EQ(scene.assets.size(), 2u) << "a refusal leaves the scene as it was";
}

TEST(MaterialKeysV8, ComposeCarriesBothIntoTheWorld) {
    // MK5: a scene's material reaches the composed world with its pattern and pbr, and that world is written as version 6 (v5 for a pattern alone)
    spade::Capacities caps;
    caps.bodies = 2;
    caps.force_elements = 4;
    caps.sensors = 2;
    caps.contacts = 1;
    spade::WorldBuilder builder;
    builder.name("ground").capacities(caps).plane(glm::vec3(0.0f, 1.0f, 0.0f), 0.0f);
    const spade::Result<spade::WorldDesc> world = builder.build();
    ASSERT_TRUE(world.has_value()) << world.error().context;

    MaterialDesc both = with_pbr(0.75f, 0.1f);
    both.pattern = carbon_pattern();
    sc::SceneDesc scene = scene_with(both);
    scene.world.hash = sc::world_hash(*world).value_or(0);
    const spade::Result<sc::ComposedScene> composed = sc::compose(scene, *world);
    ASSERT_TRUE(composed.has_value()) << composed.error().context;
    const auto found = std::find_if(composed->world.materials.begin(), composed->world.materials.end(), [](const MaterialDesc& m) { return m.name == "paint"; });
    ASSERT_NE(found, composed->world.materials.end());
    ASSERT_TRUE(found->pbr.has_value());
    EXPECT_EQ(found->pbr->metallic, 0.75f);
    EXPECT_EQ(found->pbr->roughness, 0.1f);
    ASSERT_TRUE(found->pattern.has_value());
    EXPECT_EQ(found->pattern->kind, SurfacePatternKind::carbon);
    const spade::Result<std::string> world_text = spade::world_to_yaml(composed->world);
    ASSERT_TRUE(world_text.has_value()) << world_text.error().context;
    EXPECT_EQ(key_line(*world_text, "world_version"), "world_version: 6");

    // a pattern alone (not carbon) is the world file's version 5
    sc::SceneDesc checkered = scene_with(with_pattern(checker_pattern()));
    checkered.world.hash = scene.world.hash;
    const spade::Result<sc::ComposedScene> composed_v5 = sc::compose(checkered, *world);
    ASSERT_TRUE(composed_v5.has_value()) << composed_v5.error().context;
    const spade::Result<std::string> v5_text = spade::world_to_yaml(composed_v5->world);
    ASSERT_TRUE(v5_text.has_value()) << v5_text.error().context;
    EXPECT_EQ(key_line(*v5_text, "world_version"), "world_version: 5");
}
