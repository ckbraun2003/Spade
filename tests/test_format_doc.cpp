// ---------------------------------------------------------------------------
// test_format_doc.cpp -- the format doc (docs/format/README.md) cannot rot (builder spec 11 item 1.4, F1).
//
//   FormatDoc.EveryExampleLoadsValidatesAndResavesByteEqual   each file in docs/format/examples/ is read by its kind's reader, which validates it, and written back by
//                                                             the kind's writer to the same bytes (CRLF read as LF): the doc's examples are the canonical text
//   FormatDoc.TheSceneExampleSitsBesideItsWorldAndLoadsWithIt   load_scene_file() reads the world the scene example names and checks its hash
//   FormatDoc.TheProjectExampleLoadsByItsFileName               the project example is read by load_project_file, which holds the file name to the project name
//   FormatDoc.TheVersionTableMatchesTheConstants              the doc's version table names each k*Version constant with its value, and no constant it does not know
//   FormatDoc.EveryExampleIsNamedInTheDoc                     each example file is referenced by the doc, and the folder holds nothing else
// ---------------------------------------------------------------------------
#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <cctype>
#include <functional>
#include <set>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "scene/group_file.hpp"
#include "scene/library.hpp"
#include "scene/library_set.hpp"
#include "scene/library_sources.hpp"
#include "scene/model_file.hpp"
#include "scene/object_file.hpp"
#include "scene/part_file.hpp"
#include "scene/project_file.hpp"
#include "scene/scene_file.hpp"
#include "world/mesh_file.hpp"
#include "world/world_file.hpp"

namespace {

namespace fs = std::filesystem;
namespace sc = spade::scene;

fs::path format_dir() { return fs::path(SPADE_REPO_DIR) / "docs" / "format"; }

std::string read_lf(const fs::path& path) {
    std::ifstream in(path, std::ios::binary);
    std::ostringstream ss;
    ss << in.rdbuf();
    std::string text = ss.str();
    std::string out;
    out.reserve(text.size());
    for (std::size_t i = 0; i < text.size(); ++i) {
        if (text[i] == '\r' && i + 1 < text.size() && text[i + 1] == '\n') continue;
        out.push_back(text[i]);
    }
    return out;
}

// One example: its file name, and the kind's read-then-write round trip (the reader validates; the writer runs the one validator first).
struct Example {
    const char* file;
    std::function<spade::Result<std::string>(const std::string&)> resave;
    bool byte_equal = true;  // false: a hand-written file (the library index) is read and validated, not re-saved
};

std::vector<Example> examples() {
    return {
        {"bounce_lane.world.yaml", [](const std::string& t) -> spade::Result<std::string> {
             auto v = spade::world_from_yaml(t);
             if (!v) return std::unexpected(v.error());
             return spade::world_to_yaml(*v);
         }},
        {"bounce_lane.scene.yaml", [](const std::string& t) -> spade::Result<std::string> {
             auto v = sc::scene_from_yaml(t);
             if (!v) return std::unexpected(v.error());
             return sc::scene_to_yaml(*v);
         }},
        {"box.object.yaml", [](const std::string& t) -> spade::Result<std::string> {
             auto v = sc::object_from_yaml(t);
             if (!v) return std::unexpected(v.error());
             return sc::object_to_yaml(*v);
         }},
        {"crate.model.yaml", [](const std::string& t) -> spade::Result<std::string> {
             auto v = sc::model_from_yaml(t);
             if (!v) return std::unexpected(v.error());
             return sc::model_to_yaml(*v);
         }},
        {"slalom.group.yaml", [](const std::string& t) -> spade::Result<std::string> {
             auto v = sc::group_from_yaml(t);
             if (!v) return std::unexpected(v.error());
             return sc::group_to_yaml(*v);
         }},
        {"bounce_lane.spade-project.yaml", [](const std::string& t) -> spade::Result<std::string> {
             auto v = sc::project_from_yaml(t);
             if (!v) return std::unexpected(v.error());
             return sc::project_to_yaml(*v);
         }},
        {"index.yaml", [](const std::string& t) -> spade::Result<std::string> {
             auto v = sc::library_from_yaml(t);
             if (!v) return std::unexpected(v.error());
             return sc::library_to_yaml(*v);
         }, false},
    };
}

TEST(FormatDoc, EveryExampleLoadsValidatesAndResavesByteEqual) {
    for (const Example& ex : examples()) {
        const fs::path path = format_dir() / "examples" / ex.file;
        ASSERT_TRUE(fs::exists(path)) << "docs/format/examples/" << ex.file << " is missing";
        const std::string text = read_lf(path);
        const auto again = ex.resave(text);
        ASSERT_TRUE(again.has_value()) << ex.file << ": " << again.error().context;
        if (ex.byte_equal) {
            EXPECT_EQ(*again, text) << ex.file << " is not the canonical text its writer produces";
        }
    }
}

TEST(FormatDoc, TheSceneExampleSitsBesideItsWorldAndLoadsWithIt) {
    // load_scene_file reads the world the scene names and checks its hash, so a drifted world example would fail here, not in a reader's hands
    const auto scene = sc::load_scene_file(format_dir() / "examples" / "bounce_lane.scene.yaml");
    ASSERT_TRUE(scene.has_value()) << scene.error().context;
}

TEST(FormatDoc, TheProjectExampleLoadsByItsFileName) {
    // load_project_file also checks that the file's name is <name>.spade-project.yaml
    const auto project = sc::load_project_file(format_dir() / "examples" / "bounce_lane.spade-project.yaml");
    ASSERT_TRUE(project.has_value()) << project.error().context;
    EXPECT_EQ(project->name, "bounce_lane");
}

// The version table: rows of "| kind | `kName` | N |".
struct Constant {
    std::string name;
    uint32_t value;
};

// Every `k...Version = N;` the engine's headers declare (the source-scan way: a constant added anywhere under engine/ is found, so it cannot go
// unnoticed). Not document versions, so not in the doc: the oldest-readable and base constants (a reader's range, not a file's version), and two
// that version an internal layout rather than a file a person or program is handed. A plain scan, not std::regex: a debug build's regex over every
// engine header ran past ctest's 60 s.
std::vector<Constant> constants() {
    static const std::set<std::string> kNotDocuments = {"kAssetKeySetVersion", "kMapCacheLayoutVersion", "kModelFileOldestVersion", "kSceneFileOldestVersion",
                                                       "kWorldFileBaseVersion", "kWorldFileMinReadVersion"};
    const auto word = [](char c) { return std::isalnum(static_cast<unsigned char>(c)) != 0 || c == '_'; };
    const auto blank = [](char c) { return c == ' ' || c == '\t'; };
    std::vector<Constant> out;
    for (const auto& entry : fs::recursive_directory_iterator(fs::path(SPADE_REPO_DIR) / "engine")) {
        if (!entry.is_regular_file() || entry.path().extension() != ".hpp") continue;
        const std::string text = read_lf(entry.path());
        for (std::size_t at = text.find("constexpr"); at != std::string::npos; at = text.find("constexpr", at + 9)) {
            std::size_t i = at + 9;
            const auto skip = [&] { while (i < text.size() && blank(text[i])) ++i; };
            const auto take = [&] { const std::size_t from = i; while (i < text.size() && word(text[i])) ++i; return text.substr(from, i - from); };
            skip();
            if (take().empty()) continue;  // the type
            skip();
            const std::string name = take();
            if (name.size() < 8 || name[0] != 'k' || name.compare(name.size() - 7, 7, "Version") != 0 || kNotDocuments.count(name) != 0) continue;
            skip();
            if (i >= text.size() || text[i] != '=') continue;
            ++i;
            skip();
            const std::size_t from = i;
            while (i < text.size() && std::isdigit(static_cast<unsigned char>(text[i])) != 0) ++i;
            if (i == from) continue;
            out.push_back({name, static_cast<uint32_t>(std::stoul(text.substr(from, i - from)))});
        }
    }
    std::sort(out.begin(), out.end(), [](const Constant& a, const Constant& b) { return a.name < b.name; });
    return out;
}

TEST(FormatDoc, TheVersionTableMatchesTheConstants) {
    const fs::path doc = format_dir() / "README.md";
    ASSERT_TRUE(fs::exists(doc)) << "docs/format/README.md is missing";
    std::istringstream in(read_lf(doc));
    std::set<std::string> seen;
    std::string line;
    while (std::getline(in, line)) {
        if (line.rfind("| ", 0) != 0) continue;
        const auto tick = line.find("| `k");
        if (tick == std::string::npos) continue;
        const auto start = tick + 3;
        const auto end = line.find('`', start);
        ASSERT_NE(end, std::string::npos) << line;
        const std::string name = line.substr(start, end - start);
        const auto bar = line.find('|', end);
        ASSERT_NE(bar, std::string::npos) << line;
        const auto bar2 = line.find('|', bar + 1);
        const std::string value = line.substr(bar + 1, bar2 == std::string::npos ? std::string::npos : bar2 - bar - 1);
        const auto all = constants();
        const auto known = std::find_if(all.begin(), all.end(), [&](const Constant& c) { return name == c.name; });
        ASSERT_NE(known, all.end()) << "the doc's table names '" << name << "', a constant the engine headers do not declare (or one this test lists as not a document)";
        EXPECT_EQ(std::stoul(value), known->value) << name << ": the doc's value is not the constant's";
        seen.insert(name);
    }
    for (const Constant& c : constants()) {
        EXPECT_TRUE(seen.count(c.name) != 0) << "the doc's version tables do not list " << c.name << " (declared in engine/, value " << c.value << ")";
    }
}

TEST(FormatDoc, EveryExampleIsNamedInTheDoc) {
    const fs::path doc = format_dir() / "README.md";
    ASSERT_TRUE(fs::exists(doc)) << "docs/format/README.md is missing";
    const std::string text = read_lf(doc);
    std::set<std::string> listed;
    for (const Example& ex : examples()) {
        listed.insert(ex.file);
        EXPECT_NE(text.find(std::string("examples/") + ex.file), std::string::npos) << ex.file << " is not named in the doc";
    }
    for (const auto& entry : fs::directory_iterator(format_dir() / "examples")) {
        EXPECT_TRUE(listed.count(entry.path().filename().string()) != 0) << entry.path().filename().string() << " is in examples/ but no test reads it";
    }
}

}  // namespace
