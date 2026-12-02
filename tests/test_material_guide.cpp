// ---------------------------------------------------------------------------
// test_material_guide.cpp -- the materials page of the user guide (docs/user-guide/materials.md) cannot rot (realistic-materials ME2).
//
//   MaterialGuide.TheRangesTheTableStatesAreTheRangesTheValidatorsEnforce   each row of the page's "Ranges" table (field, lowest, highest) is held to world_from_yaml,
//                                                                           the reader that validates a material: the bound is accepted, a float step outside it is refused
//   MaterialGuide.TheKindsTheTableNamesAreTheKindsTheReaderTakes            each pattern kind the page lists loads, and no sixth name does
//   MaterialGuide.EveryExampleLoadsValidatesAndResavesByteEqual             each ```yaml block of the page is a `materials:` list; put into a world it loads, and the writer's
//                                                                           text for the world holds every line of it, byte for byte
//
// The page is read by its own shape (a table whose first column is a code-spelled field, and fenced yaml blocks), so a row or an example the page adds is held to the same check.
// ---------------------------------------------------------------------------
#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "world/world_file.hpp"

namespace {

namespace fs = std::filesystem;

std::string read_lf(const fs::path& path) {
    std::ifstream in(path, std::ios::binary);
    std::ostringstream ss;
    ss << in.rdbuf();
    const std::string text = ss.str();
    std::string out;
    out.reserve(text.size());
    for (std::size_t i = 0; i < text.size(); ++i) {
        if (text[i] == '\r' && i + 1 < text.size() && text[i + 1] == '\n') continue;
        out.push_back(text[i]);
    }
    return out;
}

std::vector<std::string> lines_of(const std::string& text) {
    std::vector<std::string> out;
    std::istringstream in(text);
    for (std::string line; std::getline(in, line);) out.push_back(line);
    return out;
}

std::string trim(const std::string& s) {
    const size_t a = s.find_first_not_of(" \t");
    if (a == std::string::npos) return "";
    return s.substr(a, s.find_last_not_of(" \t") - a + 1);
}

std::string page_text() {
    const fs::path page = fs::path(SPADE_REPO_DIR) / "docs" / "user-guide" / "materials.md";
    EXPECT_TRUE(fs::exists(page)) << "docs/user-guide/materials.md is missing";
    return read_lf(page);
}

// The world the page's materials go into: the format doc's own example world, its materials list replaced.
std::string world_with_materials(const std::string& materials_lines) {
    const std::string base = read_lf(fs::path(SPADE_REPO_DIR) / "docs" / "format" / "examples" / "bounce_lane.world.yaml");
    const size_t at = base.find("\nmaterials:\n");
    const size_t end = base.find("\n\n", at + 1);
    EXPECT_NE(at, std::string::npos);
    EXPECT_NE(end, std::string::npos);
    // pbr and the carbon kind are the world file's current version: the example world is written at an older one, so its header moves to the constant
    std::string world = base.substr(0, at + 1) + "materials:\n" + materials_lines + base.substr(end);
    const std::string old_header = "world_version: 2\n";
    const size_t header = world.find(old_header);
    EXPECT_NE(header, std::string::npos);
    world.replace(header, old_header.size(), "world_version: " + std::to_string(spade::kWorldFileVersion) + "\n");
    return world;
}

// One material line with the default colour and one field set from `extra` (a flow-mapping tail such as `pbr: {metallic: 0.5, roughness: 0.25}`).
std::string material_line(const std::string& name, const std::string& extra) {
    return "  - {name: \"" + name + "\", base_color: [0.5, 0.5, 0.5, 1], shading: \"lambert\", " + extra + "}\n";
}

bool loads(const std::string& materials_lines) { return spade::world_from_yaml(world_with_materials(materials_lines)).has_value(); }

std::string float_text(float v) {
    std::ostringstream ss;
    ss.precision(9);
    ss << v;
    return ss.str();
}

// The page's "Ranges" table: `| `field` | lowest | highest | ... |`, each bound a number or (for the lowest) "more than 0".
struct Row {
    std::string field;
    std::string lowest;
    std::string highest;
};

std::vector<Row> range_rows(const std::string& page) {
    std::vector<Row> rows;
    for (const std::string& line : lines_of(page)) {
        if (line.rfind("| `", 0) != 0) continue;
        std::vector<std::string> cells;
        size_t start = 1;
        while (start < line.size()) {
            const size_t bar = line.find('|', start);
            if (bar == std::string::npos) break;
            cells.push_back(trim(line.substr(start, bar - start)));
            start = bar + 1;
        }
        if (cells.size() < 3) continue;
        Row row;
        row.field = cells[0].substr(1, cells[0].size() - 2);  // strip the backticks
        row.lowest = cells[1];
        row.highest = cells[2];
        rows.push_back(row);
    }
    return rows;
}

const std::string kPatternPrefix = "pattern: {kind: checker, colour_a: [0.25, 0.25, 0.25], colour_b: [0.75, 0.75, 0.75], ";

// A material that sets `field` to `value`, everything else valid.
std::string with_field(const std::string& field, float value) {
    const std::string v = float_text(value);
    if (field == "metallic") return material_line("m", "pbr: {metallic: " + v + ", roughness: 0.5}");
    if (field == "roughness") return material_line("m", "pbr: {metallic: 0.5, roughness: " + v + "}");
    if (field == "contrast") return material_line("m", "pattern: {kind: asphalt, colour_a: [0.25, 0.25, 0.25], colour_b: [0.75, 0.75, 0.75], scale_m: 1, contrast: " + v + ", seed: 1}");
    if (field == "scale_m") return material_line("m", kPatternPrefix + "scale_m: " + v + "}");
    return "";
}

}  // namespace

TEST(MaterialGuide, TheRangesTheTableStatesAreTheRangesTheValidatorsEnforce) {
    const std::vector<Row> rows = range_rows(page_text());
    std::map<std::string, Row> by_field;
    for (const Row& r : rows) by_field[r.field] = r;
    for (const char* needed : {"metallic", "roughness", "contrast", "scale_m"}) {
        ASSERT_TRUE(by_field.count(needed)) << "the page's Ranges table has no row for `" << needed << "`";
    }
    for (const auto& [field, row] : by_field) {
        if (with_field(field, 0.5f).empty()) continue;  // a row for a field this test does not drive (colours, axis)
        const bool open_low = row.lowest.rfind("more than ", 0) == 0;
        const float low = std::stof(open_low ? row.lowest.substr(10) : row.lowest);
        const float high = row.highest == "no limit" ? std::numeric_limits<float>::infinity() : std::stof(row.highest);
        if (open_low) {
            EXPECT_FALSE(loads(with_field(field, low))) << field << ": the page says more than " << low << ", and " << low << " itself loads";
            EXPECT_TRUE(loads(with_field(field, std::nextafter(low, high == std::numeric_limits<float>::infinity() ? 1.0e9f : high)))) << field << ": the first float above " << low << " is refused";
        } else {
            EXPECT_TRUE(loads(with_field(field, low))) << field << ": the page's lowest, " << low << ", is refused";
            EXPECT_FALSE(loads(with_field(field, std::nextafter(low, -1.0e9f)))) << field << ": the float below the page's lowest " << low << " loads";
        }
        if (std::isfinite(high)) {
            EXPECT_TRUE(loads(with_field(field, high))) << field << ": the page's highest, " << high << ", is refused";
            EXPECT_FALSE(loads(with_field(field, std::nextafter(high, 1.0e9f)))) << field << ": the float above the page's highest " << high << " loads";
        }
    }
}

TEST(MaterialGuide, TheKindsTheTableNamesAreTheKindsTheReaderTakes) {
    const std::string page = page_text();
    const size_t at = page.find("Pattern kinds");
    ASSERT_NE(at, std::string::npos) << "the page has no 'Pattern kinds' heading";
    std::vector<std::string> kinds;
    const size_t stop = page.find("\n## ", at);  // the kinds section only: the Ranges table after it has rows of its own
    for (const std::string& line : lines_of(page.substr(at, stop == std::string::npos ? std::string::npos : stop - at))) {
        if (line.rfind("| `", 0) != 0) continue;
        kinds.push_back(line.substr(3, line.find('`', 3) - 3));
    }
    ASSERT_EQ(kinds.size(), 5u) << "the page lists the five kinds: checker, stripes, asphalt, grass, carbon";
    for (const std::string& kind : kinds) {
        // each kind's own keys only (the reader refuses contrast and seed on a checker, axis on asphalt, even at their defaults)
        std::string own;
        if (kind == "asphalt" || kind == "grass") own += ", contrast: 0.5, seed: 1";
        if (kind == "stripes" || kind == "grass") own += ", axis: x";
        const std::string pattern = "pattern: {kind: " + kind + ", colour_a: [0.25, 0.25, 0.25], colour_b: [0.75, 0.75, 0.75], scale_m: 1" + own + "}";
        EXPECT_TRUE(loads(material_line("m", pattern))) << "the page's kind `" << kind << "` is refused by the reader";
    }
    EXPECT_FALSE(loads(material_line("m", "pattern: {kind: weave, colour_a: [0.25, 0.25, 0.25], colour_b: [0.75, 0.75, 0.75], scale_m: 1}"))) << "a sixth kind loads: the page's list is short";
}

TEST(MaterialGuide, EveryExampleLoadsValidatesAndResavesByteEqual) {
    const std::vector<std::string> lines = lines_of(page_text());
    int examples = 0;
    for (size_t i = 0; i < lines.size(); ++i) {
        if (lines[i] != "```yaml") continue;
        std::string block;
        size_t j = i + 1;
        for (; j < lines.size() && lines[j] != "```"; ++j) block += lines[j] + "\n";
        ASSERT_LT(j, lines.size()) << "an unclosed yaml block";
        ASSERT_EQ(block.rfind("materials:\n", 0), 0u) << "each yaml example on the page is a `materials:` list:\n" << block;
        const std::string list = block.substr(std::string("materials:\n").size());
        const auto world = spade::world_from_yaml(world_with_materials(list));
        ASSERT_TRUE(world.has_value()) << (world ? "" : world.error().context) << "\nexample:\n" << block;
        const auto saved = spade::world_to_yaml(*world);
        ASSERT_TRUE(saved.has_value());
        for (const std::string& line : lines_of(list)) {
            EXPECT_NE(saved->find(line + "\n"), std::string::npos) << "the writer does not write the page's line as it is:\n" << line;
        }
        ++examples;
    }
    EXPECT_GE(examples, 3) << "the page carries an example for pbr, the carbon weave and a ground pattern";
}
