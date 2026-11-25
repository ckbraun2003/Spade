// test_world_file_v5.cpp -- the world file's schema version 5 (H1b, O168): TWO optional keys, ONE bump. A prop's render `layer` (1..31; unset is every world before) and a
// material's procedural surface `pattern:` mapping (checker | stripes | asphalt | grass, by world position). Both are written only when set, and the writer's rule (the
// lowest version that holds the world, world_file.hpp) means a world that uses neither is written at version 2, 3 or 4 EXACTLY as before: version line included.
//
//   WorldFileV5.APatternedMaterialIsWrittenAsVersion5AndRoundTrips      every field of every kind survives, canonical text
//   WorldFileV5.ALayeredPropIsWrittenAsVersion5AndRoundTrips            layer 1 and 31, an unlayered prop beside them writes no key
//   WorldFileV5.AWorldWithNeitherKeyIsWrittenExactlyAsBefore            v2, v3 and v4 worlds: the old version line, no new key; the committed worlds round-trip to their bytes
//   WorldFileV5.AV4DocumentStillReadsWithNoPatternAndNoLayer            migration: v4 content reads with none, and is written back at version 4
//   WorldFileV5.ADefaultedPatternReadsItsDefaults                       scale_m 1, contrast 1, seed 0, axis x
//   WorldFileV5.EachPatternRefusalNamesTheMaterialAndTheKey             unknown key (colur_a, space), missing kind/colours, bad kind, colour range/length, scale_m, contrast, seed, axis,
//                                                                       and the keys that do not apply to a kind
//   WorldFileV5.ALayerIsRefusedByPathOutsideOneToThirtyOne              0 is the ground grid's, 32 and up, not a whole number
//   WorldFileV5.AV5KeyInAnOlderDocumentIsRefusedNamingIt                v4/v3/v2 documents with `pattern` or `layer`
//   WorldFileV5.NodeLayers* / ALayered*                                 `sdf.node_layers`, the third v5 key: a per-node render layer, its text and its refusals
//   WorldFileV5.TheValidationRefusesWhatTheFileCannotRepresent          the same rules on a WorldDesc built in memory
#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include <glm/vec3.hpp>

#include "core/geodesy.hpp"
#include "sim/world_set.hpp"
#include "world/builder.hpp"
#include "world/sdf.hpp"
#include "world/world_file.hpp"

namespace {

using spade::MaterialDesc;
using spade::SdfPose;
using spade::SurfacePatternDesc;
using spade::SurfacePatternKind;
using spade::WorldBuilder;
using spade::WorldDesc;
using spade::WorldSetDesc;

constexpr const char* kGateMesh = "track/gate";

[[nodiscard]] spade::Capacities caps() {
    spade::Capacities c;
    c.bodies = 2;
    c.force_elements = 4;
    c.sensors = 2;
    c.contacts = 1;
    return c;
}

[[nodiscard]] WorldBuilder base_builder() {
    WorldBuilder b;
    b.name("v5").capacities(caps()).plane(glm::vec3(0.0f, 1.0f, 0.0f), 0.0f);
    return b;
}

[[nodiscard]] WorldDesc build_ok(const WorldBuilder& b) {
    spade::Result<WorldDesc> w = b.build();
    EXPECT_TRUE(w.has_value()) << w.error().context;
    return w.has_value() ? *w : WorldDesc{};
}

[[nodiscard]] std::string yaml_ok(const WorldDesc& w) {
    const spade::Result<std::string> text = spade::world_to_yaml(w);
    EXPECT_TRUE(text.has_value()) << text.error().context;
    return text.has_value() ? *text : std::string();
}

[[nodiscard]] std::string replace_once(std::string text, const std::string& from, const std::string& to) {
    const std::size_t at_pos = text.find(from);
    EXPECT_NE(at_pos, std::string::npos) << "missing: " << from;
    if (at_pos != std::string::npos) text.replace(at_pos, from.size(), to);
    return text;
}

[[nodiscard]] SurfacePatternDesc pattern_of(SurfacePatternKind kind) {
    SurfacePatternDesc p;
    p.kind = kind;
    p.colour_a = glm::vec3(0.25f, 0.5f, 0.75f);
    p.colour_b = glm::vec3(0.125f, 0.0f, 1.0f);
    p.scale_m = 2.5f;
    return p;
}

// One patterned material, "road", the world's only one (so materials[0]).
[[nodiscard]] WorldDesc patterned_world(const SurfacePatternDesc& p) {
    MaterialDesc m;
    m.name = "road";
    m.base_color = glm::vec4(0.5f, 0.5f, 0.5f, 1.0f);
    m.pattern = p;
    WorldBuilder b = base_builder();
    b.material(m);
    return build_ok(b);
}

// The v5 text of a patterned world with the road material's whole line replaced: `pattern_flow` is what follows `pattern: ` ({...}).
[[nodiscard]] std::string with_pattern(const std::string& pattern_flow) {
    const std::string text = yaml_ok(patterned_world(pattern_of(SurfacePatternKind::checker)));
    const std::size_t begin = text.find("  - {name: \"road\"");
    EXPECT_NE(begin, std::string::npos) << text;
    const std::size_t end = text.find('\n', begin);
    return text.substr(0, begin) + "  - {name: \"road\", base_color: [0.5, 0.5, 0.5, 1], shading: \"lambert\", pattern: " + pattern_flow + "}" + text.substr(end);
}

// The error text of loading `text`, or a failure when it loads.
[[nodiscard]] std::string load_error(const std::string& text) {
    const spade::Result<WorldDesc> loaded = spade::world_from_yaml(text);
    EXPECT_FALSE(loaded.has_value()) << "this text was expected to be refused:\n" << text;
    return loaded.has_value() ? std::string() : loaded.error().context;
}

// A world with one prop, the layer set on the desc (the builder has no layer call: a host loads layers from a file).
[[nodiscard]] WorldDesc layered_world(uint8_t layer) {
    WorldBuilder b = base_builder();
    b.prop(kGateMesh, SdfPose{}, 0);
    WorldDesc w = build_ok(b);
    w.props[0].layer = layer;
    return w;
}

[[nodiscard]] bool contains(const std::string& text, const std::string& part) { return text.find(part) != std::string::npos; }

// plane (node 0), box (node 1), union (node 2): the smallest program with an operand that can carry a layer.
[[nodiscard]] WorldDesc three_node_world(const std::vector<uint8_t>& layers) {
    WorldBuilder b = base_builder();
    b.box(glm::vec3(1.0f), SdfPose{}).union_();
    WorldDesc w = build_ok(b);
    w.sdf.node_layers = layers;
    return w;
}

// plane (0), box (1), union (2), sphere (3), union (4): a union of a union and a leaf, so a layered node 2 marks a whole subtree.
[[nodiscard]] WorldDesc five_node_world(const std::vector<uint8_t>& layers) {
    WorldBuilder b = base_builder();
    b.box(glm::vec3(1.0f), SdfPose{}).union_().sphere(0.5f, SdfPose{}).union_();
    WorldDesc w = build_ok(b);
    w.sdf.node_layers = layers;
    return w;
}

[[nodiscard]] WorldSetDesc one_world_set(const WorldDesc& w) {
    WorldSetDesc set;
    set.worlds.emplace_back();
    set.worlds[0].world = w;
    return set;
}

}  // namespace

TEST(WorldFileV5, APatternedMaterialIsWrittenAsVersion5AndRoundTrips) {
    for (const SurfacePatternKind kind : {SurfacePatternKind::checker, SurfacePatternKind::stripes, SurfacePatternKind::asphalt, SurfacePatternKind::grass}) {
        SurfacePatternDesc p = pattern_of(kind);
        const bool has_contrast_and_seed = kind == SurfacePatternKind::asphalt || kind == SurfacePatternKind::grass;
        const bool has_axis = kind == SurfacePatternKind::stripes || kind == SurfacePatternKind::grass;
        if (has_contrast_and_seed) {
            p.contrast = 0.5f;
            p.seed = 4'294'967'295u;
        }
        if (has_axis) p.axis = 2;
        const WorldDesc world = patterned_world(p);
        const std::string text = yaml_ok(world);
        EXPECT_TRUE(contains(text, "world_version: 5\n")) << text;
        EXPECT_TRUE(contains(text, "pattern: {kind: ")) << text;
        // Inside the pattern mapping only: the world's environment has a `seed:` of its own.
        const std::size_t flow_begin = text.find("pattern: {");
        ASSERT_NE(flow_begin, std::string::npos) << text;
        const std::string flow = text.substr(flow_begin, text.find('}', flow_begin) - flow_begin + 1);
        EXPECT_EQ(contains(flow, "contrast:"), has_contrast_and_seed) << flow;
        EXPECT_EQ(contains(flow, "seed:"), has_contrast_and_seed) << flow;
        EXPECT_EQ(contains(flow, "axis:"), has_axis) << flow;
        EXPECT_TRUE(contains(flow, "scale_m:")) << flow;
        const spade::Result<WorldDesc> loaded = spade::world_from_yaml(text);
        ASSERT_TRUE(loaded.has_value()) << loaded.error().context;
        ASSERT_TRUE(loaded->materials[0].pattern.has_value());
        const SurfacePatternDesc& q = *loaded->materials[0].pattern;
        EXPECT_EQ(q.kind, kind);
        EXPECT_EQ(q.colour_a, p.colour_a);
        EXPECT_EQ(q.colour_b, p.colour_b);
        EXPECT_EQ(q.scale_m, p.scale_m);
        EXPECT_EQ(q.contrast, p.contrast);
        EXPECT_EQ(q.seed, p.seed);
        EXPECT_EQ(q.axis, p.axis);
        EXPECT_EQ(yaml_ok(*loaded), text) << "emission is canonical";
    }
}

TEST(WorldFileV5, ALayeredPropIsWrittenAsVersion5AndRoundTrips) {
    WorldBuilder b = base_builder();
    b.prop(kGateMesh, SdfPose{}, 0).prop("track/banner", SdfPose{}, 0).prop("track/windsock", SdfPose{}, 0);
    WorldDesc world = build_ok(b);
    world.props[0].layer = 1;
    world.props[2].layer = 31;  // props[1] stays unset
    const std::string text = yaml_ok(world);
    EXPECT_TRUE(contains(text, "world_version: 5\n")) << text;
    EXPECT_TRUE(contains(text, "layer: 1}")) << text;
    EXPECT_TRUE(contains(text, "layer: 31}")) << text;
    std::size_t keys = 0;
    for (std::size_t at = text.find("layer:"); at != std::string::npos; at = text.find("layer:", at + 1)) ++keys;
    EXPECT_EQ(keys, 2u) << "the unlayered prop writes no layer key";
    const spade::Result<WorldDesc> loaded = spade::world_from_yaml(text);
    ASSERT_TRUE(loaded.has_value()) << loaded.error().context;
    ASSERT_EQ(loaded->props.size(), 3u);
    EXPECT_EQ(loaded->props[0].layer, 1);
    EXPECT_EQ(loaded->props[1].layer, 0);
    EXPECT_EQ(loaded->props[2].layer, 31);
    EXPECT_EQ(yaml_ok(*loaded), text) << "emission is canonical";
}

TEST(WorldFileV5, AWorldWithNeitherKeyIsWrittenExactlyAsBefore) {
    WorldBuilder b = base_builder();
    b.box(glm::vec3(1.0f), SdfPose{}).union_().prop(kGateMesh, SdfPose{}, 0);
    const WorldDesc plain_world = build_ok(b);
    const std::string v2 = yaml_ok(plain_world);
    EXPECT_TRUE(contains(v2, "world_version: 2\n")) << "no new key: still version 2, not 5";
    EXPECT_FALSE(contains(v2, "pattern")) << v2;
    EXPECT_FALSE(contains(v2, ", layer:")) << "the word is in the older text; the KEY is what is absent: " << v2;

    WorldDesc anchored = plain_world;
    anchored.anchor = spade::geo::Geodetic{47.0, 8.0, 400.0};
    const std::string v3 = yaml_ok(anchored);
    EXPECT_TRUE(contains(v3, "world_version: 3\n"));
    EXPECT_FALSE(contains(v3, "pattern"));
    EXPECT_FALSE(contains(v3, ", layer:"));

    WorldDesc labelled = plain_world;
    labelled.sdf.node_labels.assign(labelled.sdf.nodes.size(), 0);
    labelled.sdf.node_labels[1] = 5;
    const std::string v4 = yaml_ok(labelled);
    EXPECT_TRUE(contains(v4, "world_version: 4\n"));
    EXPECT_FALSE(contains(v4, "pattern"));
    EXPECT_FALSE(contains(v4, "layer:"));

    // The same world with a v5 key is written at 5, and its prop line is the version-2 prop line plus the key, appended last.
    WorldDesc layered = plain_world;
    layered.props[0].layer = 4;
    const std::string v5 = yaml_ok(layered);
    EXPECT_TRUE(contains(v5, "world_version: 5\n")) << v5;
    const std::size_t prop_line = v2.find("  - {mesh_ref: ");
    ASSERT_NE(prop_line, std::string::npos) << v2;
    const std::string old_prop = v2.substr(prop_line, v2.find('\n', prop_line) - prop_line);
    ASSERT_EQ(old_prop.substr(old_prop.size() - 1), "}") << old_prop;
    EXPECT_TRUE(contains(v5, old_prop.substr(0, old_prop.size() - 1) + ", layer: 4}")) << v5;
}

TEST(WorldFileV5, TheCommittedWorldsRoundTripToTheirBytes) {
    namespace fs = std::filesystem;
    std::size_t checked = 0;
    for (const fs::directory_entry& entry : fs::directory_iterator(fs::path(SPADE_REPO_DIR) / "assets" / "worlds")) {
        if (entry.path().string().find(".world.yaml") == std::string::npos) continue;
        std::ifstream in(entry.path(), std::ios::binary);
        std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        std::erase(text, '\r');
        const spade::Result<WorldDesc> loaded = spade::world_from_yaml(text);
        ASSERT_TRUE(loaded.has_value()) << entry.path().string() << ": " << loaded.error().context;
        EXPECT_EQ(yaml_ok(*loaded), text) << entry.path().string() << " is not written back to its own bytes";
        ++checked;
    }
    EXPECT_GE(checked, 10u);
}

TEST(WorldFileV5, AV4DocumentStillReadsWithNoPatternAndNoLayer) {
    WorldBuilder b = base_builder();
    b.box(glm::vec3(1.0f), SdfPose{}).label_for_last_node(5).union_().prop(kGateMesh, SdfPose{}, 0);
    const WorldDesc world = build_ok(b);
    const std::string v4 = yaml_ok(world);
    ASSERT_TRUE(contains(v4, "world_version: 4\n")) << v4;
    const spade::Result<WorldDesc> loaded = spade::world_from_yaml(v4);
    ASSERT_TRUE(loaded.has_value()) << loaded.error().context;
    EXPECT_FALSE(loaded->materials[0].pattern.has_value());
    ASSERT_EQ(loaded->props.size(), 1u);
    EXPECT_EQ(loaded->props[0].layer, 0);
    EXPECT_EQ(yaml_ok(*loaded), v4) << "written back at version 4, byte for byte";
}

TEST(WorldFileV5, ADefaultedPatternReadsItsDefaults) {
    const spade::Result<WorldDesc> loaded =
        spade::world_from_yaml(with_pattern("{kind: grass, colour_a: [0.25, 0.5, 0.125], colour_b: [0, 0.5, 0]}"));
    ASSERT_TRUE(loaded.has_value()) << loaded.error().context;
    ASSERT_TRUE(loaded->materials[0].pattern.has_value());
    const SurfacePatternDesc& p = *loaded->materials[0].pattern;
    EXPECT_EQ(p.kind, SurfacePatternKind::grass);
    EXPECT_EQ(p.scale_m, 1.0f);
    EXPECT_EQ(p.contrast, 1.0f);
    EXPECT_EQ(p.seed, 0u);
    EXPECT_EQ(p.axis, 0u);
    const spade::Result<WorldDesc> by_name =
        spade::world_from_yaml(with_pattern("{kind: stripes, colour_a: [0, 0, 0], colour_b: [1, 1, 1], axis: z}"));
    ASSERT_TRUE(by_name.has_value()) << by_name.error().context;
    EXPECT_EQ(by_name->materials[0].pattern->axis, 2u) << "axis x | y | z reads as 0 | 1 | 2";
}

TEST(WorldFileV5, EachPatternRefusalNamesTheMaterialAndTheKey) {
    const std::string ab = "colour_a: [0, 0, 0], colour_b: [1, 1, 1]";
    struct Case {
        std::string flow;
        std::string key;      // the text the message must hold besides the material's name
        const char* because;
    };
    const Case cases[] = {
        {"{kind: checker, colur_a: [0, 0, 0], colour_b: [1, 1, 1]}", "colur_a", "an unknown key is refused by its name"},
        {"{kind: checker, " + ab + ", space: object}", "space", "no `space:` key now"},
        {"{" + ab + "}", "kind", "kind is required"},
        {"{kind: checker, colour_b: [1, 1, 1]}", "colour_a", "colour_a is required"},
        {"{kind: checker, colour_a: [0, 0, 0]}", "colour_b", "colour_b is required"},
        {"{kind: dots, " + ab + "}", "dots", "an unknown kind"},
        {"{kind: none, " + ab + "}", "none", "there is no 'none': leave the key out"},
        {"{kind: Checker, " + ab + "}", "Checker", "kinds are lower case"},
        {"{kind: checker, colour_a: [0, 0, 0, 1], colour_b: [1, 1, 1]}", "colour_a", "no alpha"},
        {"{kind: checker, colour_a: [0, 0], colour_b: [1, 1, 1]}", "colour_a", "three components"},
        {"{kind: checker, colour_a: [1.5, 0, 0], colour_b: [1, 1, 1]}", "colour_a", "linear 0..1"},
        {"{kind: checker, colour_a: [0, -0.5, 0], colour_b: [1, 1, 1]}", "colour_a", "linear 0..1"},
        {"{kind: checker, colour_a: [0, 0, 0], colour_b: [1, .nan, 1]}", "colour_b", "finite"},
        {"{kind: checker, " + ab + ", scale_m: 0}", "scale_m", "scale_m > 0"},
        {"{kind: checker, " + ab + ", scale_m: -1}", "scale_m", "scale_m > 0"},
        {"{kind: checker, " + ab + ", scale_m: .inf}", "scale_m", "scale_m finite"},
        {"{kind: asphalt, " + ab + ", contrast: 1.5}", "contrast", "contrast 0..1"},
        {"{kind: asphalt, " + ab + ", contrast: -0.1}", "contrast", "contrast 0..1"},
        {"{kind: checker, " + ab + ", contrast: 0.5}", "contrast applies to asphalt and grass", "contrast only on asphalt and grass"},
        {"{kind: stripes, " + ab + ", contrast: 1}", "contrast applies to asphalt and grass", "even when it equals the default"},
        {"{kind: checker, " + ab + ", seed: 3}", "seed applies to asphalt and grass", "seed only on asphalt and grass"},
        {"{kind: stripes, " + ab + ", seed: 0}", "seed applies to asphalt and grass", "even when it equals the default"},
        {"{kind: asphalt, " + ab + ", seed: 4294967296}", "seed", "seed is a uint32"},
        {"{kind: asphalt, " + ab + ", seed: -1}", "seed", "seed is not negative"},
        {"{kind: asphalt, " + ab + ", seed: 1.5}", "seed", "seed is a whole number"},
        {"{kind: checker, " + ab + ", axis: x}", "axis applies to stripes and grass", "axis only on stripes and grass"},
        {"{kind: asphalt, " + ab + ", axis: y}", "axis applies to stripes and grass", "axis only on stripes and grass"},
        {"{kind: stripes, " + ab + ", axis: w}", "axis", "axis is x | y | z"},
        {"{kind: stripes, " + ab + ", axis: 1}", "axis", "axis is spelled x | y | z, not a number"},
        {"{kind: stripes, " + ab + ", axis: X}", "axis", "axis is lower case"},
    };
    for (const Case& c : cases) {
        const std::string message = load_error(with_pattern(c.flow));
        EXPECT_TRUE(contains(message, "pattern")) << c.because << ": " << message;
        EXPECT_TRUE(contains(message, "road")) << c.because << " (names the material): " << message;
        EXPECT_TRUE(contains(message, c.key)) << c.because << " (names '" << c.key << "'): " << message;
    }
}

TEST(WorldFileV5, ALayerIsRefusedByPathOutsideOneToThirtyOne) {
    const std::string text = yaml_ok(layered_world(7));
    const auto with_layer = [&](const std::string& value) { return replace_once(text, "layer: 7}", "layer: " + value + "}"); };
    const std::string zero = load_error(with_layer("0"));
    EXPECT_TRUE(contains(zero, "props[0].layer: 0 is the ground grid's layer; leave the key out for an always-drawn prop")) << zero;
    const std::string over = load_error(with_layer("32"));
    EXPECT_TRUE(contains(over, "props[0].layer")) << over;
    EXPECT_TRUE(contains(over, "31")) << "the message states the limit: " << over;
    EXPECT_TRUE(contains(load_error(with_layer("256")), "props[0].layer"));
    EXPECT_TRUE(contains(load_error(with_layer("-1")), "props[0].layer"));
    EXPECT_TRUE(contains(load_error(with_layer("1.5")), "props[0].layer"));
    EXPECT_TRUE(contains(load_error(with_layer("a")), "props[0].layer"));
    EXPECT_TRUE(spade::world_from_yaml(with_layer("1")).has_value());
    EXPECT_TRUE(spade::world_from_yaml(with_layer("31")).has_value());
}

TEST(WorldFileV5, AV5KeyInAnOlderDocumentIsRefusedNamingIt) {
    const std::string pattern_text = yaml_ok(patterned_world(pattern_of(SurfacePatternKind::checker)));
    const std::string layer_text = yaml_ok(layered_world(7));
    for (const char* older : {"4", "3", "2"}) {
        const std::string p = load_error(replace_once(pattern_text, "world_version: 5", std::string("world_version: ") + older));
        EXPECT_TRUE(contains(p, "pattern")) << older << ": " << p;
        EXPECT_TRUE(contains(p, std::string("schema v") + older + " does not define it")) << "the message blames the document's own version: " << p;
        const std::string l = load_error(replace_once(layer_text, "world_version: 5", std::string("world_version: ") + older));
        EXPECT_TRUE(contains(l, "layer")) << older << ": " << l;
        EXPECT_TRUE(contains(l, std::string("schema v") + older + " does not define it")) << l;
    }
}

TEST(WorldFileV5, TheValidationRefusesWhatTheFileCannotRepresent) {
    const auto build_with = [](const SurfacePatternDesc& p) {
        MaterialDesc m;
        m.name = "road";
        m.pattern = p;
        WorldBuilder b = base_builder();
        b.material(m);
        return b.build();
    };
    EXPECT_TRUE(build_with(pattern_of(SurfacePatternKind::checker)).has_value());

    SurfacePatternDesc p = pattern_of(SurfacePatternKind::checker);
    p.contrast = 0.5f;
    spade::Result<WorldDesc> r = build_with(p);
    ASSERT_FALSE(r.has_value());
    EXPECT_TRUE(contains(r.error().context, "contrast applies to asphalt and grass")) << r.error().context;

    p = pattern_of(SurfacePatternKind::stripes);
    p.seed = 9;
    r = build_with(p);
    ASSERT_FALSE(r.has_value());
    EXPECT_TRUE(contains(r.error().context, "seed applies to asphalt and grass")) << r.error().context;

    p = pattern_of(SurfacePatternKind::asphalt);
    p.axis = 1;
    r = build_with(p);
    ASSERT_FALSE(r.has_value());
    EXPECT_TRUE(contains(r.error().context, "axis applies to stripes and grass")) << r.error().context;

    p = pattern_of(SurfacePatternKind::stripes);
    p.axis = 3;
    EXPECT_FALSE(build_with(p).has_value()) << "axis is 0, 1 or 2";
    p = pattern_of(SurfacePatternKind::checker);
    p.scale_m = 0.0f;
    EXPECT_FALSE(build_with(p).has_value());
    p = pattern_of(SurfacePatternKind::checker);
    p.scale_m = std::numeric_limits<float>::infinity();
    EXPECT_FALSE(build_with(p).has_value());
    p = pattern_of(SurfacePatternKind::checker);
    p.colour_a.x = 1.5f;
    EXPECT_FALSE(build_with(p).has_value());
    p = pattern_of(SurfacePatternKind::checker);
    p.colour_b.y = std::nanf("");
    EXPECT_FALSE(build_with(p).has_value());
    p = pattern_of(SurfacePatternKind::checker);
    p.kind = static_cast<SurfacePatternKind>(9);
    EXPECT_FALSE(build_with(p).has_value());

    const spade::Result<std::string> thirty_two = spade::world_to_yaml(layered_world(32));
    ASSERT_FALSE(thirty_two.has_value());
    EXPECT_TRUE(contains(thirty_two.error().context, "layer")) << thirty_two.error().context;
    EXPECT_TRUE(contains(thirty_two.error().context, "31")) << thirty_two.error().context;
    EXPECT_TRUE(spade::world_to_yaml(layered_world(31)).has_value());
    EXPECT_TRUE(spade::world_to_yaml(layered_world(0)).has_value()) << "0 is unset in memory: nothing is written";
}

TEST(WorldFileV5, NodeLayersAreWrittenAsVersion5AndRoundTrip) {
    const WorldDesc world = five_node_world({0, 0, 3, 0, 0});  // node 2 is the inner union: its whole subtree (the plane and the box) is layer 3
    const std::string text = yaml_ok(world);
    EXPECT_TRUE(contains(text, "world_version: 5\n")) << text;
    EXPECT_TRUE(contains(text, "  node_layers: [0, 0, 3, 0, 0]\n")) << text;
    const spade::Result<WorldDesc> loaded = spade::world_from_yaml(text);
    ASSERT_TRUE(loaded.has_value()) << loaded.error().context;
    EXPECT_EQ(loaded->sdf.node_layers, (std::vector<uint8_t>{0, 0, 3, 0, 0}));
    EXPECT_EQ(yaml_ok(*loaded), text) << "emission is canonical";

    // The ROOT may be layered (a whole world's geometry on one layer), and so may a leaf under a union, up to 31.
    const WorldDesc root = three_node_world({0, 31, 7});
    const spade::Result<WorldDesc> reloaded = spade::world_from_yaml(yaml_ok(root));
    ASSERT_TRUE(reloaded.has_value()) << reloaded.error().context;
    EXPECT_EQ(reloaded->sdf.node_layers, (std::vector<uint8_t>{0, 31, 7}));
}

TEST(WorldFileV5, AllZeroNodeLayersWriteNothingAndTheLowestVersionHolds) {
    // A world with no layered node is written exactly as before the key existed, at the lowest version that holds it: version 2 here, 3 with an anchor, 4 with a
    // node label. An all-zero node_layers (the vector present, every entry 0) is the same world as an empty one.
    WorldBuilder plain = base_builder();
    plain.box(glm::vec3(1.0f), SdfPose{}).union_();
    const WorldDesc without = build_ok(plain);
    const std::string v2 = yaml_ok(without);
    EXPECT_TRUE(contains(v2, "world_version: 2\n")) << v2;
    EXPECT_FALSE(contains(v2, "node_layers")) << v2;
    WorldDesc zeros = without;
    zeros.sdf.node_layers = {0, 0, 0};
    EXPECT_EQ(yaml_ok(zeros), v2) << "an all-zero node_layers writes no key and does not raise the version";

    WorldBuilder labelled = base_builder();
    labelled.box(glm::vec3(1.0f), SdfPose{}).label_for_last_node(5).union_();
    const WorldDesc v4_world = build_ok(labelled);
    const std::string v4 = yaml_ok(v4_world);
    ASSERT_TRUE(contains(v4, "world_version: 4\n")) << v4;
    WorldDesc v4_zeros = v4_world;
    v4_zeros.sdf.node_layers = {0, 0, 0};
    EXPECT_EQ(yaml_ok(v4_zeros), v4);

    WorldDesc v3_world = without;
    v3_world.anchor = spade::geo::Geodetic{47.0, 8.0, 400.0};
    const std::string v3 = yaml_ok(v3_world);
    ASSERT_TRUE(contains(v3, "world_version: 3\n")) << v3;
    WorldDesc v3_zeros = v3_world;
    v3_zeros.sdf.node_layers = {0, 0, 0};
    EXPECT_EQ(yaml_ok(v3_zeros), v3);
}

TEST(WorldFileV5, ANodeLayersKeyInAnOlderDocumentIsRefusedNamingIt) {
    const std::string v5 = yaml_ok(three_node_world({0, 2, 0}));
    for (const int older : {4, 3, 2}) {
        const std::string message = load_error(replace_once(v5, "world_version: 5\n", "world_version: " + std::to_string(older) + "\n"));
        EXPECT_TRUE(contains(message, "node_layers")) << "version " << older << ": " << message;
        EXPECT_TRUE(contains(message, "schema v" + std::to_string(older))) << "version " << older << ": " << message;
    }
}

TEST(WorldFileV5, ALayeredNodeUnderANonUnionIsRefusedNamingTheFirstOffendingAncestor) {
    const std::string text = yaml_ok(three_node_world({0, 4, 0}));
    const std::string union_line = "{op: union, transform: 0, params: [0, 0, 0, 0]}";
    struct Case {
        std::string replacement;
        std::string op;
    };
    const Case cases[] = {
        {"{op: subtract, transform: 0, params: [0, 0, 0, 0]}", "a subtract"},
        {"{op: intersect, transform: 0, params: [0, 0, 0, 0]}", "an intersect"},
        {"{op: smooth_union, transform: 0, params: [0.5, 0, 0, 0]}", "a smooth_union"},
    };
    for (const Case& c : cases) {
        const std::string message = load_error(replace_once(text, union_line, c.replacement));
        EXPECT_TRUE(contains(message, "sdf.node_layers[1]: node 1 sits under node 2, " + c.op + "; only a chain of unions can hide a node")) << message;
    }
    // The first operand is refused as well, by its own number.
    const std::string first = load_error(replace_once(yaml_ok(three_node_world({4, 0, 0})), union_line, cases[0].replacement));
    EXPECT_TRUE(contains(first, "sdf.node_layers[0]: node 0 sits under node 2, a subtract; only a chain of unions can hide a node")) << first;
    // A layered ROOT is fine whatever it is: the subtract itself on layer 6 hides the whole object, cuts and all.
    const spade::Result<WorldDesc> root = spade::world_from_yaml(replace_once(yaml_ok(three_node_world({0, 0, 6})), union_line, cases[0].replacement));
    ASSERT_TRUE(root.has_value()) << root.error().context;
    EXPECT_EQ(root->sdf.node_layers[2], 6);
    // The writer refuses the same world built in memory: the rule is the program's, not only the file reader's.
    WorldBuilder b = base_builder();
    b.box(glm::vec3(1.0f), SdfPose{}).subtract();
    WorldDesc w = build_ok(b);
    w.sdf.node_layers = {0, 2, 0};
    const spade::Result<std::string> written = spade::world_to_yaml(w);
    ASSERT_FALSE(written.has_value());
    EXPECT_TRUE(contains(written.error().context, "node 1 sits under node 2, a subtract")) << written.error().context;
}

TEST(WorldFileV5, AHiddenNodeMustHaveOnlyUnionsAboveItNotJustAUnionParent) {
    // The counter-case: a leaf under a plain union that is itself the B operand of a subtract. The parent is a union, but hiding the leaf removes part of the cutter,
    // so material appears where the cutter was: the layer would change the surviving shape, not just leave a piece undrawn.
    // plane 0, box 1, sphere 2, union 3 (box, sphere), subtract 4 (plane minus the union).
    WorldBuilder b = base_builder();
    b.box(glm::vec3(1.0f), SdfPose{}).sphere(0.5f, SdfPose{}).union_().subtract();
    const WorldDesc cutter = build_ok(b);
    const auto with_layers = [&](std::vector<uint8_t> layers) {
        WorldDesc w = cutter;
        w.sdf.node_layers = std::move(layers);
        return spade::world_to_yaml(w);
    };
    const spade::Result<std::string> leaf = with_layers({0, 3, 0, 0, 0});
    ASSERT_FALSE(leaf.has_value()) << "a leaf under a union under a subtract was accepted";
    EXPECT_TRUE(contains(leaf.error().context, "sdf.node_layers[1]: node 1 sits under node 4, a subtract (via a union); only a chain of unions can hide a node"))
        << leaf.error().context;
    // The union itself is a direct operand of the subtract: the plain wording, no "via".
    const spade::Result<std::string> the_union = with_layers({0, 0, 0, 3, 0});
    ASSERT_FALSE(the_union.has_value());
    EXPECT_TRUE(contains(the_union.error().context, "sdf.node_layers[3]: node 3 sits under node 4, a subtract; only a chain of unions can hide a node"))
        << the_union.error().context;
    // The subtract itself (the root) may be layered: hiding the whole object is a picture of nothing, not a different shape.
    const spade::Result<std::string> root = with_layers({0, 0, 0, 0, 9});
    ASSERT_TRUE(root.has_value()) << root.error().context;
    // The same refusal reads from a file: edit the legal text (root layered) so the leaf is the layered node.
    const std::string file_message = load_error(replace_once(*root, "node_layers: [0, 0, 0, 0, 9]", "node_layers: [0, 3, 0, 0, 0]"));
    EXPECT_TRUE(contains(file_message, "sdf.node_layers[1]: node 1 sits under node 4, a subtract (via a union); only a chain of unions can hide a node")) << file_message;
}

TEST(WorldFileV5, TheRefusalCountsTheUnionsBetweenTheNodeAndTheOffendingAncestor) {
    // plane 0, box 1, union 2, box 3, union 4, box 5, subtract 6: nodes 0 and 1 sit under two unions, node 3 under one, before the subtract.
    WorldBuilder b = base_builder();
    b.box(glm::vec3(1.0f), SdfPose{}).union_().box(glm::vec3(1.0f), SdfPose{}).union_().box(glm::vec3(1.0f), SdfPose{}).subtract();
    const WorldDesc world = build_ok(b);
    const auto refusal = [&](std::vector<uint8_t> layers) {
        WorldDesc w = world;
        w.sdf.node_layers = std::move(layers);
        const spade::Result<std::string> written = spade::world_to_yaml(w);
        EXPECT_FALSE(written.has_value());
        return written.has_value() ? std::string() : written.error().context;
    };
    EXPECT_TRUE(contains(refusal({2, 0, 0, 0, 0, 0, 0}), "sdf.node_layers[0]: node 0 sits under node 6, a subtract (via 2 unions); only a chain of unions can hide a node"));
    EXPECT_TRUE(contains(refusal({0, 2, 0, 0, 0, 0, 0}), "sdf.node_layers[1]: node 1 sits under node 6, a subtract (via 2 unions); only a chain of unions can hide a node"));
    EXPECT_TRUE(contains(refusal({0, 0, 0, 2, 0, 0, 0}), "sdf.node_layers[3]: node 3 sits under node 6, a subtract (via a union); only a chain of unions can hide a node"));
    EXPECT_TRUE(contains(refusal({0, 0, 0, 0, 2, 0, 0}), "sdf.node_layers[4]: node 4 sits under node 6, a subtract; only a chain of unions can hide a node"));
    // The FIRST offending ancestor is named: a smooth_union below the subtract is met before it.
    // plane 0, box 1, smooth_union 2, box 3, subtract 4, box 5, union 6: node 0 sits under node 2 (a smooth_union), not under the subtract further up.
    WorldBuilder c = base_builder();
    c.box(glm::vec3(1.0f), SdfPose{}).smooth_union(0.5f).box(glm::vec3(1.0f), SdfPose{}).subtract().box(glm::vec3(1.0f), SdfPose{}).union_();
    WorldDesc nested = build_ok(c);
    nested.sdf.node_layers = {2, 0, 0, 0, 0, 0, 0};
    const spade::Result<std::string> first = spade::world_to_yaml(nested);
    ASSERT_FALSE(first.has_value());
    EXPECT_TRUE(contains(first.error().context, "sdf.node_layers[0]: node 0 sits under node 2, a smooth_union; only a chain of unions can hide a node")) << first.error().context;
}

TEST(WorldFileV5, ADeepChainOfUnionsMayHideAnyNodeInIt) {
    // plane 0 then seven (box, union) pairs: a left-leaning chain of eight unions' worth of depth. Every ancestor of every node is a plain union.
    WorldBuilder b = base_builder();
    for (int k = 0; k < 7; ++k) b.box(glm::vec3(1.0f), SdfPose{}).union_();
    WorldDesc world = build_ok(b);
    ASSERT_EQ(world.sdf.nodes.size(), 15u);
    world.sdf.node_layers.assign(15, 0);
    world.sdf.node_layers[0] = 5;    // the deepest leaf: fourteen unions above it, every one plain
    world.sdf.node_layers[7] = 9;    // a box in the middle of the chain
    world.sdf.node_layers[10] = 31;  // a union in the middle
    world.sdf.node_layers[14] = 2;   // the root
    const std::string text = yaml_ok(world);
    const spade::Result<WorldDesc> loaded = spade::world_from_yaml(text);
    ASSERT_TRUE(loaded.has_value()) << loaded.error().context;
    EXPECT_EQ(loaded->sdf.node_layers, world.sdf.node_layers);
    EXPECT_EQ(yaml_ok(*loaded), text);
}

TEST(WorldFileV5, NodeLayersAreRefusedByLengthRangeAndShape) {
    const std::string text = yaml_ok(three_node_world({0, 2, 0}));
    const std::string list = "node_layers: [0, 2, 0]";
    const std::string short_list = load_error(replace_once(text, list, "node_layers: [0, 2]"));
    EXPECT_TRUE(contains(short_list, "node_layers")) << short_list;
    EXPECT_TRUE(contains(short_list, "3")) << "the message names the node count: " << short_list;
    EXPECT_TRUE(contains(load_error(replace_once(text, list, "node_layers: [0, 2, 0, 0]")), "node_layers"));
    const std::string over = load_error(replace_once(text, list, "node_layers: [0, 32, 0]"));
    EXPECT_TRUE(contains(over, "node_layers[1]")) << over;
    EXPECT_TRUE(contains(over, "31")) << over;
    EXPECT_TRUE(contains(load_error(replace_once(text, list, "node_layers: [0, 256, 0]")), "node_layers[1]"));
    EXPECT_TRUE(contains(load_error(replace_once(text, list, "node_layers: [0, -1, 0]")), "node_layers[1]"));
    EXPECT_TRUE(contains(load_error(replace_once(text, list, "node_layers: 3")), "node_layers must be a sequence"));
    // The same range refusal for a world built in memory.
    WorldDesc w = three_node_world({0, 2, 0});
    w.sdf.node_layers = {0, 32, 0};
    const spade::Result<std::string> written = spade::world_to_yaml(w);
    ASSERT_FALSE(written.has_value());
    EXPECT_TRUE(contains(written.error().context, "node_layers[1]")) << written.error().context;
}

TEST(WorldFileV5, ALayeredNodeIsDisplayedNotPhysics) {
    // sdf.node_layers is render-only like node_labels: the world-set config hash, and so every snapshot and digest, does not see it.
    const WorldDesc plain = five_node_world({});
    const WorldDesc layered = five_node_world({0, 0, 3, 0, 9});
    EXPECT_EQ(spade::config_hash(one_world_set(plain)), spade::config_hash(one_world_set(layered)));
    EXPECT_EQ(plain.sdf.nodes.size(), layered.sdf.nodes.size());
}
