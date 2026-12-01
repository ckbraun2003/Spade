// test_world_file_v6.cpp -- the world file's schema version 6 (realistic materials; Test/Docs MK1-MK3, MK6, MD1): TWO additive features. A material's `pbr: {metallic, roughness}` (PBR-lite:
// metallic 0..1, roughness 0.04..1, both required) and a fifth surface pattern kind, `carbon` (a 2/2 twill by world position; uses colour_a, colour_b and scale_m, the tow width).
// Both are written only when used, and the lowest-version rule (world_file.hpp) keeps every world that uses neither at the version it has today, byte for byte.
//
//   WorldFileV6.APbrMaterialIsWrittenAsVersion6AndRoundTrips          MK1, MK2: metallic and roughness at 0, 1, 0.04, 0.5, 0.1f survive bit for bit; canonical text
//   WorldFileV6.ACarbonPatternIsWrittenAsVersion6AndRoundTrips        MK1, MD1: kind carbon, its keys only; a world with another pattern stays version 5
//   WorldFileV6.AWorldWithNeitherIsWrittenExactlyAsBefore             MK1: v2..v5 worlds keep their version line; the committed worlds re-save to their own bytes
//   WorldFileV6.AV6KeyInAnOlderDocumentIsRefusedNamingIt              MK1: `pbr` and `carbon` in a version 5, 4, 3 or 2 document are refused naming the key
//   WorldFileV6.EachPbrRefusalNamesTheMaterialAndTheKey               MK3: out-of-range, non-finite, string, null, unknown key, non-mapping, one of two: dotted path with line and column
//   WorldFileV6.TheValidationRefusesWhatTheFileCannotRepresent        MK3: the same rules on a WorldDesc built in memory, at the edges (0.04 and 1 accepted, 0.039 and 1.001 refused)
//   WorldFileV6.CarbonUsesOnlyItsFields                               MD1: a table, one row per SurfacePatternDesc field: used or refused, in the file and in memory
//   WorldFileV6.APbrMaterialChangesNothingButTheMaterial              MK6: same collider, same state digest after ten ticks, a different world_hash by design
#include <gtest/gtest.h>

#include <bit>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include <glm/vec3.hpp>

#include "scene/scene_file.hpp"
#include "sim/simulation.hpp"
#include "sim/world_set.hpp"
#include "testing/replay.hpp"
#include "world/builder.hpp"
#include "world/medium.hpp"
#include "world/world_file.hpp"

namespace {

namespace fs = std::filesystem;
using spade::MaterialDesc;
using spade::SurfacePatternDesc;
using spade::SurfacePatternKind;
using spade::WorldBuilder;
using spade::WorldDesc;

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
    b.name("v6").capacities(caps()).plane(glm::vec3(0.0f, 1.0f, 0.0f), 0.0f);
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

[[nodiscard]] bool contains(const std::string& text, const std::string& part) { return text.find(part) != std::string::npos; }

[[nodiscard]] std::string replace_once(std::string text, const std::string& from, const std::string& to) {
    const std::size_t at = text.find(from);
    EXPECT_NE(at, std::string::npos) << "missing: " << from;
    if (at != std::string::npos) text.replace(at, from.size(), to);
    return text;
}

// The error text of loading `text`, or a failure when it loads.
[[nodiscard]] std::string load_error(const std::string& text) {
    const spade::Result<WorldDesc> loaded = spade::world_from_yaml(text);
    EXPECT_FALSE(loaded.has_value()) << "this text was expected to be refused:\n" << text;
    return loaded.has_value() ? std::string() : loaded.error().context;
}

[[nodiscard]] WorldDesc pbr_world(float metallic, float roughness) {
    MaterialDesc m;
    m.name = "paint";
    m.base_color = glm::vec4(0.5f, 0.5f, 0.5f, 1.0f);
    m.pbr = spade::PbrDesc{metallic, roughness};
    WorldBuilder b = base_builder();
    b.material(m);
    return build_ok(b);
}

[[nodiscard]] SurfacePatternDesc carbon_pattern() {
    SurfacePatternDesc p;
    p.kind = SurfacePatternKind::carbon;
    p.colour_a = glm::vec3(0.0625f, 0.0625f, 0.0625f);
    p.colour_b = glm::vec3(0.125f, 0.125f, 0.140625f);
    p.scale_m = 0.25f;
    return p;
}

[[nodiscard]] WorldDesc carbon_world() {
    MaterialDesc m;
    m.name = "weave";
    m.base_color = glm::vec4(0.1f, 0.1f, 0.1f, 1.0f);
    m.pattern = carbon_pattern();
    WorldBuilder b = base_builder();
    b.material(m);
    return build_ok(b);
}

// The v6 text of a pbr world with the paint material's whole line replaced: `pbr_flow` is what follows `pbr: `.
[[nodiscard]] std::string with_pbr(const std::string& pbr_flow) {
    const std::string text = yaml_ok(pbr_world(0.5f, 0.25f));
    const std::size_t begin = text.find("  - {name: \"paint\"");
    EXPECT_NE(begin, std::string::npos) << text;
    const std::size_t end = text.find('\n', begin);
    return text.substr(0, begin) + "  - {name: \"paint\", base_color: [0.5, 0.5, 0.5, 1], shading: \"lambert\", pbr: " + pbr_flow + "}" + text.substr(end);
}

// The v6 text of a carbon world with the weave material's pattern replaced: `pattern_flow` is what follows `pattern: `.
[[nodiscard]] std::string with_carbon(const std::string& pattern_flow) {
    const std::string text = yaml_ok(carbon_world());
    const std::size_t begin = text.find("  - {name: \"weave\"");
    EXPECT_NE(begin, std::string::npos) << text;
    const std::size_t end = text.find('\n', begin);
    return text.substr(0, begin) + "  - {name: \"weave\", base_color: [0.100000001, 0.100000001, 0.100000001, 1], shading: \"lambert\", pattern: " + pattern_flow + "}" + text.substr(end);
}

[[nodiscard]] std::string version_line(const std::string& text) {
    const std::size_t at = text.find("\nworld_version:");  // at a line's start: the header comment names the key too
    return at == std::string::npos ? std::string() : text.substr(at + 1, text.find('\n', at + 1) - at - 1);
}

}  // namespace

TEST(WorldFileV6, APbrMaterialIsWrittenAsVersion6AndRoundTrips) {
    // MK1, MK2
    struct Pair {
        float metallic;
        float roughness;
    };
    for (const Pair p : {Pair{0.0f, 0.04f}, Pair{1.0f, 1.0f}, Pair{0.04f, 0.5f}, Pair{0.5f, 0.1f}, Pair{0.25f, 0.25f}}) {
        const WorldDesc w = pbr_world(p.metallic, p.roughness);
        const std::string text = yaml_ok(w);
        EXPECT_EQ(version_line(text), "world_version: 6") << p.metallic << " " << p.roughness;
        const spade::Result<WorldDesc> back = spade::world_from_yaml(text);
        ASSERT_TRUE(back.has_value()) << back.error().context;
        ASSERT_TRUE(back->materials.back().pbr.has_value());
        EXPECT_EQ(std::bit_cast<uint32_t>(back->materials.back().pbr->metallic), std::bit_cast<uint32_t>(p.metallic));
        EXPECT_EQ(std::bit_cast<uint32_t>(back->materials.back().pbr->roughness), std::bit_cast<uint32_t>(p.roughness));
        EXPECT_EQ(yaml_ok(*back), text) << "canonical text: save, load, save";
    }
    // the pinned line, after the pattern's place and written only for a material that has one
    const std::string text = yaml_ok(pbr_world(0.5f, 0.25f));
    EXPECT_TRUE(contains(text, "  - {name: \"paint\", base_color: [0.5, 0.5, 0.5, 1], shading: \"lambert\", pbr: {metallic: 0.5, roughness: 0.25}}")) << text;
    // a material beside it with no pbr writes no key, and the pbr one reads back with it
    MaterialDesc plain;
    plain.name = "plain";
    WorldBuilder b = base_builder();
    MaterialDesc shiny;
    shiny.name = "shiny";
    shiny.pbr = spade::PbrDesc{1.0f, 0.04f};
    b.material(plain).material(shiny);
    const std::string two = yaml_ok(build_ok(b));
    const spade::Result<WorldDesc> back = spade::world_from_yaml(two);
    ASSERT_TRUE(back.has_value()) << back.error().context;
    EXPECT_FALSE(back->materials[back->materials.size() - 2].pbr.has_value());
    EXPECT_TRUE(back->materials.back().pbr.has_value());
}

TEST(WorldFileV6, ACarbonPatternIsWrittenAsVersion6AndRoundTrips) {
    // MK1, MD1
    EXPECT_EQ(spade::kSurfacePatternKindCount, 5u);
    EXPECT_EQ(static_cast<uint32_t>(SurfacePatternKind::carbon), 4u);
    const WorldDesc w = carbon_world();
    const std::string text = yaml_ok(w);
    EXPECT_EQ(version_line(text), "world_version: 6");
    EXPECT_TRUE(contains(text, "pattern: {kind: carbon, colour_a: [0.0625, 0.0625, 0.0625], colour_b: [0.125, 0.125, 0.140625], scale_m: 0.25}")) << text;
    const spade::Result<WorldDesc> back = spade::world_from_yaml(text);
    ASSERT_TRUE(back.has_value()) << back.error().context;
    ASSERT_TRUE(back->materials.back().pattern.has_value());
    EXPECT_EQ(back->materials.back().pattern->kind, SurfacePatternKind::carbon);
    EXPECT_EQ(back->materials.back().pattern->scale_m, 0.25f);
    EXPECT_EQ(yaml_ok(*back), text);

    // carbon with pbr: both, one version
    WorldDesc both = w;
    both.materials.back().pbr = spade::PbrDesc{0.5f, 0.04f};
    const std::string both_text = yaml_ok(both);
    EXPECT_EQ(version_line(both_text), "world_version: 6");
    EXPECT_TRUE(contains(both_text, "pbr: {metallic: 0.5, roughness: 0.0399999991}")) << both_text;

    // another kind stays version 5
    MaterialDesc road;
    road.name = "road";
    SurfacePatternDesc checker;
    checker.kind = SurfacePatternKind::checker;
    checker.colour_a = glm::vec3(0.25f);
    checker.colour_b = glm::vec3(0.75f);
    road.pattern = checker;
    WorldBuilder b = base_builder();
    b.material(road);
    EXPECT_EQ(version_line(yaml_ok(build_ok(b))), "world_version: 5");
}

TEST(WorldFileV6, AWorldWithNeitherIsWrittenExactlyAsBefore) {
    // MK1: the committed worlds re-save to their own bytes (LF), whatever version they hold
    std::size_t checked = 0;
    for (const char* dir : {"assets/worlds", "assets/library/worlds"}) {
        const fs::path root = fs::path(SPADE_REPO_DIR) / dir;
        if (!fs::exists(root)) continue;
        for (const auto& entry : fs::directory_iterator(root)) {
            if (entry.path().extension() != ".yaml") continue;
            std::ifstream in(entry.path(), std::ios::binary);
            std::string raw((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
            std::string text;
            for (std::size_t i = 0; i < raw.size(); ++i) {
                if (raw[i] == '\r' && i + 1 < raw.size() && raw[i + 1] == '\n') continue;
                text.push_back(raw[i]);
            }
            const spade::Result<WorldDesc> loaded = spade::world_from_yaml(text);
            ASSERT_TRUE(loaded.has_value()) << entry.path().string() << ": " << loaded.error().context;
            EXPECT_EQ(yaml_ok(*loaded), text) << entry.path().string();
            EXPECT_NE(version_line(text), "world_version: 6") << entry.path().string() << " holds neither feature";
            ++checked;
        }
    }
    EXPECT_GT(checked, 5u);
    // and one built here: no pbr, no carbon, a v5 pattern: the version it has today
    EXPECT_EQ(version_line(yaml_ok(build_ok(base_builder()))), "world_version: 2");
}

TEST(WorldFileV6, AV6KeyInAnOlderDocumentIsRefusedNamingIt) {
    // MK1: an older build's gate, by name, as v5 did for pattern and layer
    const std::string pbr_text = yaml_ok(pbr_world(0.5f, 0.25f));
    const std::string carbon_text = yaml_ok(carbon_world());
    for (const char* older : {"5", "4", "3", "2"}) {
        const std::string pbr_old = replace_once(pbr_text, "world_version: 6", std::string("world_version: ") + older);
        const std::string pbr_error = load_error(pbr_old);
        EXPECT_TRUE(contains(pbr_error, "'pbr'")) << older << ": " << pbr_error;
        EXPECT_TRUE(contains(pbr_error, std::string("schema v") + older)) << older << ": " << pbr_error;
        // carbon is a kind of `pattern` (a version 5 key): version 5 refuses the kind, an older document refuses the key
        const std::string carbon_old = replace_once(carbon_text, "world_version: 6", std::string("world_version: ") + older);
        const std::string carbon_error = load_error(carbon_old);
        EXPECT_TRUE(contains(carbon_error, std::string(older) == "5" ? "carbon" : "'pattern'")) << older << ": " << carbon_error;
        EXPECT_TRUE(contains(carbon_error, std::string("schema v") + older)) << older << ": " << carbon_error;
    }
    // a version this build does not read at all: the existing gate, not a key refusal
    const spade::Result<WorldDesc> future = spade::world_from_yaml(replace_once(pbr_text, "world_version: 6", "world_version: 7"));
    ASSERT_FALSE(future.has_value());
    EXPECT_EQ(future.error().code, spade::Code::schema_mismatch);
}

TEST(WorldFileV6, EachPbrRefusalNamesTheMaterialAndTheKey) {
    // MK3: every refusal names `world.materials[N] ('paint').pbr` and the key, with the line and column
    const std::string what = "('paint').pbr";
    const auto expect_refused = [&](const std::string& flow, const std::string& key) {
        const std::string error = load_error(with_pbr(flow));
        EXPECT_TRUE(contains(error, what)) << flow << ": " << error;
        EXPECT_TRUE(contains(error, key)) << flow << ": " << error;
        EXPECT_TRUE(contains(error, "(line ")) << flow << ": " << error;
        EXPECT_TRUE(contains(error, "column ")) << flow << ": " << error;
    };
    // metallic
    for (const char* bad : {"1.5", "-0.1", "1.0000001", ".nan", ".inf", "-.inf", "\"half\"", "yes"}) {
        expect_refused(std::string("{metallic: ") + bad + ", roughness: 0.5}", "metallic");
    }
    // roughness: under the floor (0.04 is the lowest allowed), 0, over 1, non-finite, text
    for (const char* bad : {"0.039", "0", "-0.5", "1.001", ".nan", ".inf", "\"rough\""}) {
        expect_refused(std::string("{metallic: 0.5, roughness: ") + bad + "}", "roughness");
    }
    // a null value is a missing key's refusal
    expect_refused("{metallic: ~, roughness: 0.5}", "metallic");
    expect_refused("{metallic: 0.5, roughness: ~}", "roughness");
    // both keys are required: one of the two present names the other
    expect_refused("{metallic: 0.5}", "roughness");
    expect_refused("{roughness: 0.5}", "metallic");
    expect_refused("{}", "metallic");
    // an unknown key, a non-mapping
    expect_refused("{metallic: 0.5, roughness: 0.5, shine: 1}", "shine");
    expect_refused("0.5", "pbr");
    expect_refused("[0.5, 0.5]", "pbr");
    // a duplicate key
    expect_refused("{metallic: 0.5, metallic: 0.25, roughness: 0.5}", "metallic");
    // the edges are accepted
    for (const char* ok : {"{metallic: 0, roughness: 0.04}", "{metallic: 1, roughness: 1}", "{metallic: 0.5, roughness: 0.5}"}) {
        const spade::Result<WorldDesc> loaded = spade::world_from_yaml(with_pbr(ok));
        EXPECT_TRUE(loaded.has_value()) << ok << ": " << (loaded.has_value() ? "" : loaded.error().context);
    }
}

TEST(WorldFileV6, TheValidationRefusesWhatTheFileCannotRepresent) {
    // MK3 in memory: the one validator (WorldBuilder::build() and the loader call it), at the edges
    const auto refused = [](float metallic, float roughness, const std::string& key) {
        MaterialDesc m;
        m.name = "paint";
        m.pbr = spade::PbrDesc{metallic, roughness};
        WorldBuilder b = base_builder();
        b.material(m);
        const spade::Result<WorldDesc> w = b.build();
        if (w.has_value()) {
            ADD_FAILURE() << "accepted metallic " << metallic << " roughness " << roughness;
            return;
        }
        EXPECT_TRUE(contains(w.error().context, "pbr")) << w.error().context;
        EXPECT_TRUE(contains(w.error().context, key)) << w.error().context;
        EXPECT_TRUE(contains(w.error().context, "paint")) << "the material is named: " << w.error().context;
    };
    const float inf = std::numeric_limits<float>::infinity();
    const float nan = std::numeric_limits<float>::quiet_NaN();
    refused(-0.001f, 0.5f, "metallic");
    refused(1.001f, 0.5f, "metallic");
    refused(nan, 0.5f, "metallic");
    refused(inf, 0.5f, "metallic");
    refused(0.5f, 0.039f, "roughness");
    refused(0.5f, 0.0f, "roughness");
    refused(0.5f, 1.001f, "roughness");
    refused(0.5f, nan, "roughness");
    refused(0.5f, -inf, "roughness");
    for (const auto& edge : {std::pair<float, float>{0.0f, 0.04f}, std::pair<float, float>{1.0f, 1.0f}}) {
        MaterialDesc m;
        m.name = "paint";
        m.pbr = spade::PbrDesc{edge.first, edge.second};
        WorldBuilder b = base_builder();
        b.material(m);
        EXPECT_TRUE(b.build().has_value()) << edge.first << " " << edge.second;
    }
    // the writer never emits what the reader refuses
    WorldDesc w = pbr_world(0.5f, 0.5f);
    w.materials.back().pbr->roughness = 0.0f;
    EXPECT_FALSE(spade::world_to_yaml(w).has_value());
}

TEST(WorldFileV6, CarbonUsesOnlyItsFields) {
    // MD1: the table. carbon USES colour_a, colour_b, scale_m (the tow width); contrast, seed and axis do not apply to it and are refused, even when they state the default
    struct Row {
        const char* field;
        bool used;
        const char* file_text;  // appended to a valid carbon pattern mapping
        void (*set)(SurfacePatternDesc&);
    };
    const Row rows[] = {
        {"colour_a", true, "", [](SurfacePatternDesc& p) { p.colour_a = glm::vec3(0.5f, 0.25f, 0.125f); }},
        {"colour_b", true, "", [](SurfacePatternDesc& p) { p.colour_b = glm::vec3(0.5f, 0.25f, 0.125f); }},
        {"scale_m", true, "", [](SurfacePatternDesc& p) { p.scale_m = 0.5f; }},
        {"contrast", false, ", contrast: 1", [](SurfacePatternDesc& p) { p.contrast = 0.5f; }},
        {"seed", false, ", seed: 0", [](SurfacePatternDesc& p) { p.seed = 7; }},
        {"axis", false, ", axis: x", [](SurfacePatternDesc& p) { p.axis = 1; }},
    };
    for (const Row& row : rows) {
        SCOPED_TRACE(row.field);
        // in memory
        MaterialDesc m;
        m.name = "weave";
        SurfacePatternDesc p = carbon_pattern();
        row.set(p);
        m.pattern = p;
        WorldBuilder b = base_builder();
        b.material(m);
        const spade::Result<WorldDesc> built = b.build();
        if (row.used) {
            EXPECT_TRUE(built.has_value()) << (built.has_value() ? "" : built.error().context);
        } else {
            ASSERT_FALSE(built.has_value()) << "carbon does not use " << row.field;
            EXPECT_TRUE(contains(built.error().context, row.field)) << built.error().context;
            EXPECT_TRUE(contains(built.error().context, "applies")) << built.error().context;
        }
        // in the file: the key, even stating its default, is refused naming it
        if (!row.used) {
            const std::string flow = std::string("{kind: carbon, colour_a: [0.0625, 0.0625, 0.0625], colour_b: [0.125, 0.125, 0.140625], scale_m: 0.25") + row.file_text + "}";
            const std::string error = load_error(with_carbon(flow));
            EXPECT_TRUE(contains(error, row.field)) << error;
            EXPECT_TRUE(contains(error, "('weave').pattern")) << error;
            EXPECT_TRUE(contains(error, "(line ")) << error;
        }
    }
    // the kind's name is lower case, as the others
    EXPECT_TRUE(contains(load_error(with_carbon("{kind: Carbon, colour_a: [0, 0, 0], colour_b: [0, 0, 0]}")), "carbon"));
    // and a carbon pattern with the keys it uses and a defaulted scale reads
    const spade::Result<WorldDesc> ok = spade::world_from_yaml(with_carbon("{kind: carbon, colour_a: [0, 0, 0], colour_b: [0.125, 0.125, 0.125]}"));
    ASSERT_TRUE(ok.has_value()) << ok.error().context;
    EXPECT_EQ(ok->materials.back().pattern->scale_m, 1.0f) << "scale_m defaults as the other kinds'";
}

TEST(WorldFileV6, APbrMaterialChangesNothingButTheMaterial) {
    // MK6: render-only. The same world with and without pbr (and with carbon): the same collider and the same state after ten ticks; world_hash differs by design (it covers the canonical text)
    const WorldDesc plain = [] {
        MaterialDesc m;
        m.name = "paint";
        m.base_color = glm::vec4(0.5f, 0.5f, 0.5f, 1.0f);
        WorldBuilder b = base_builder();
        b.material(m);
        return build_ok(b);
    }();
    WorldDesc shiny = plain;
    shiny.materials.back().pbr = spade::PbrDesc{0.75f, 0.1f};
    WorldDesc woven = plain;
    woven.materials.back().pattern = carbon_pattern();

    const auto hash = [](const WorldDesc& w) { return spade::scene::world_hash(w).value(); };
    EXPECT_NE(hash(plain), hash(shiny)) << "the hash covers the canonical text, pbr included, by design";
    EXPECT_NE(hash(plain), hash(woven));
    // the collider of the world read back from its own file (a copy of itself would prove nothing): the same nodes, transforms and node materials with and without pbr or carbon
    for (const WorldDesc* with : {&shiny, &woven}) {
        const spade::Result<WorldDesc> reloaded = spade::world_from_yaml(yaml_ok(*with));
        ASSERT_TRUE(reloaded.has_value()) << reloaded.error().context;
        ASSERT_EQ(reloaded->sdf.nodes.size(), plain.sdf.nodes.size());
        for (std::size_t i = 0; i < plain.sdf.nodes.size(); ++i) {
            EXPECT_EQ(reloaded->sdf.nodes[i].kind, plain.sdf.nodes[i].kind) << i;
            EXPECT_EQ(reloaded->sdf.nodes[i].op, plain.sdf.nodes[i].op) << i;
            EXPECT_EQ(reloaded->sdf.nodes[i].transform, plain.sdf.nodes[i].transform) << i;
            EXPECT_EQ(reloaded->sdf.nodes[i].params, plain.sdf.nodes[i].params) << i;
        }
        EXPECT_EQ(reloaded->sdf.node_materials, plain.sdf.node_materials);
        ASSERT_EQ(reloaded->sdf.transforms.size(), plain.sdf.transforms.size());
        for (std::size_t i = 0; i < plain.sdf.transforms.size(); ++i) {
            EXPECT_EQ(reloaded->sdf.transforms[i].world_to_local, plain.sdf.transforms[i].world_to_local) << i;
            EXPECT_EQ(reloaded->sdf.transforms[i].scale, plain.sdf.transforms[i].scale) << i;
        }
    }

    constexpr uint64_t kDtNs = 2'000'000;
    constexpr uint32_t kSubsteps = 2;
    const auto digest_after = [&](const WorldDesc& world) {
        spade::WorldInstanceDesc instance;
        instance.world = world;
        instance.turbulence = spade::dryden_params(spade::TurbulenceLevel::none);
        spade::Result<spade::Simulation> sim = spade::Simulation::create(spade::WorldSetDesc{{instance}}, kDtNs, kSubsteps);
        EXPECT_TRUE(sim.has_value()) << (sim.has_value() ? "" : sim.error().context);
        if (!sim) return uint64_t{0};
        EXPECT_TRUE(sim->step(10).has_value());
        return spade::testing::state_digest(*sim);
    };
    const uint64_t base = digest_after(plain);
    EXPECT_NE(base, 0u);
    EXPECT_EQ(base, digest_after(shiny));
    EXPECT_EQ(base, digest_after(woven));
}
