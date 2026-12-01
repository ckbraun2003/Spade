// test_library_starters.cpp -- the starter content of the default library (A3 and A3b of the builder spec): four GROUPS of the library's own objects (an 8-gate ring, a
// 12-gate figure-eight, a slalom, a wall corridor) and one open-map WORLD entry. The groups are the generators of scene/group_generators.hpp at their defaults; the
// files here can never drift from them (Test/Docs' bars S8 and S15).
//
//   LibraryStarters.TheGroupFilesAreTheGeneratorsTextByteForByte   each assets/library/groups/<name>.group.yaml is group_to_yaml() of its generator at the defaults; the open
//                                                                  map is world_to_yaml() of the ground world renamed. With SPADE_LIBRARY_WRITE set the same
//                                                                  test WRITES them into the source tree and passes, saying so (tests/test_library.cpp's pattern)
//   LibraryStarters.TheIndexListsTheStartersAndTheMapAndNothingElseNew   the BLD-702 set, in order, after the old entries; no group.gate_corridor, no such file
//   LibraryStarters.EveryGroupResolvesAndItsMembersAreWhereTheGeneratorSays   resolve_group_entry(): every object loads, in member order, at the generator's pose
//   LibraryStarters.EveryStarterComposesThroughTheOpAtTheGeneratorsPoses   each group's members, placed by add_object at their relative poses over the open map, compose
//                                                                  through the library C op: one row per member in member order, the row's pose the generator's (1e-6)
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "../tools/library_c/spade_library.h"
#include "scene/group_file.hpp"
#include "scene/group_generators.hpp"
#include "scene/library_group.hpp"
#include "scene/library_query.hpp"
#include "scene/library_set.hpp"
#include "scene/object_file.hpp"
#include "scene/scene_file.hpp"
#include "world/world_file.hpp"

namespace {

namespace fs = std::filesystem;
namespace sc = spade::scene;
using Json = nlohmann::json;

fs::path library_dir() { return fs::path(SPADE_REPO_DIR) / "assets" / "library"; }

std::string slurp(const fs::path& p) {
    std::ifstream in(p, std::ios::binary);
    std::ostringstream out;
    out << in.rdbuf();
    return out.str();
}

struct Starter {
    const char* file;  // relative to assets/library
    sc::GroupFile group;
};

// The four starters: each generator at its defaults.
std::vector<Starter> starters() {
    std::vector<Starter> out;
    const auto add = [&](const char* file, const spade::Result<sc::GroupFile>& g) {
        EXPECT_TRUE(g.has_value()) << file << ": " << (g.has_value() ? "" : g.error().context);
        if (g.has_value()) out.push_back({file, *g});
    };
    add("groups/gate_ring.group.yaml", sc::make_gate_ring());
    add("groups/figure_eight.group.yaml", sc::make_figure_eight());
    add("groups/slalom.group.yaml", sc::make_slalom());
    add("groups/wall_corridor.group.yaml", sc::make_wall_corridor());
    return out;
}

constexpr const char* kMapFile = "worlds/open_field.world.yaml";

// The open map: the ground world the sandbox's hover scene flies over, under the library's own name for it.
spade::Result<spade::WorldDesc> open_field() {
    spade::Result<spade::WorldDesc> world = spade::load_world_file(fs::path(SPADE_REPO_DIR) / "assets" / "worlds" / "hover.world.yaml");
    if (world) world->name = "open_field";
    return world;
}

bool write_mode() {
#if defined(_MSC_VER)
#pragma warning(push)
#pragma warning(disable : 4996)
#endif
    return std::getenv("SPADE_LIBRARY_WRITE") != nullptr;
#if defined(_MSC_VER)
#pragma warning(pop)
#endif
}

sc::LibraryResult<sc::LibrarySet> open_default() {
    sc::LibraryRootSpec def;
    def.name = "default";
    def.path = library_dir();
    return sc::open_libraries(std::vector<sc::LibraryRootSpec>{def});
}

}  // namespace

TEST(LibraryStarters, TheGroupFilesAreTheGeneratorsTextByteForByte) {
    std::size_t written = 0;
    const std::vector<Starter> all = starters();
    ASSERT_EQ(all.size(), 4u);
    for (const Starter& s : all) {
        const spade::Result<std::string> text = sc::group_to_yaml(s.group);
        ASSERT_TRUE(text.has_value()) << s.file << ": " << text.error().context;
        const fs::path path = library_dir() / s.file;
        if (write_mode()) {
            fs::create_directories(path.parent_path());
            std::ofstream out(path, std::ios::binary);
            out << *text;
            ASSERT_TRUE(out.good()) << path.string();
            ++written;
            continue;
        }
        EXPECT_EQ(slurp(path), *text) << s.file << " is not the generator's text; regenerate with SPADE_LIBRARY_WRITE=1 and name the cause";
    }
    const spade::Result<spade::WorldDesc> world = open_field();
    ASSERT_TRUE(world.has_value()) << world.error().context;
    const spade::Result<std::string> world_text = spade::world_to_yaml(*world);
    ASSERT_TRUE(world_text.has_value()) << world_text.error().context;
    if (write_mode()) {
        fs::create_directories((library_dir() / kMapFile).parent_path());
        std::ofstream out(library_dir() / kMapFile, std::ios::binary);
        out << *world_text;
        ASSERT_TRUE(out.good());
        std::printf("SPADE_LIBRARY_WRITE: wrote %zu group files and the open map. Review the diff, name its cause, and have a second look.\n", written);
        return;
    }
    EXPECT_EQ(slurp(library_dir() / kMapFile), *world_text) << kMapFile << " is not the generator's text";
}

TEST(LibraryStarters, TheIndexListsTheStartersAndTheMapAndNothingElseNew) {
    const auto set = open_default();
    ASSERT_TRUE(set.has_value()) << set.error().message;
    sc::ListFilter groups;
    groups.kind = "group";
    const auto page = sc::list_entries(*set, groups);
    ASSERT_TRUE(page.has_value()) << page.error().message;
    std::vector<std::string> ids;
    for (const auto& row : page->rows) ids.push_back(row.entry->id);
    EXPECT_EQ(ids, (std::vector<std::string>{"default:group.gate_ring", "default:group.figure_eight", "default:group.slalom", "default:group.wall_corridor"}));

    const auto map = sc::find_entry(*set, "default:world.open_field", {});
    ASSERT_TRUE(map.has_value()) << map.error().message;
    EXPECT_EQ(map->entry->kind, "world");
    EXPECT_EQ(map->entry->rel_file, kMapFile);

    // the unlisted 6-gate corridor is gone: no index entry names it, and no file is left
    EXPECT_EQ(slurp(library_dir() / "index.yaml").find("group.gate_corridor"), std::string::npos);
    EXPECT_FALSE(fs::exists(library_dir() / "groups" / "gate_corridor.group.yaml"));
    EXPECT_FALSE(fs::exists(library_dir() / "groups" / "gate_circuit.group.yaml")) << "renamed gate_ring";
    std::size_t files = 0;
    for (const auto& e : fs::directory_iterator(library_dir() / "groups")) {
        if (e.is_regular_file()) ++files;
    }
    EXPECT_EQ(files, 4u) << "the groups folder holds exactly the four starters";
}

TEST(LibraryStarters, EveryGroupResolvesAndItsMembersAreWhereTheGeneratorSays) {
    const auto set = open_default();
    ASSERT_TRUE(set.has_value()) << set.error().message;
    for (const Starter& s : starters()) {
        const auto resolved = sc::resolve_group_entry(*set, "default:group." + s.group.name);
        ASSERT_TRUE(resolved.has_value()) << s.group.name << ": " << resolved.error().code << " " << resolved.error().message;
        ASSERT_EQ(resolved->group.members.size(), s.group.members.size()) << s.group.name;
        ASSERT_EQ(resolved->objects.size(), s.group.members.size()) << s.group.name;
        for (std::size_t i = 0; i < s.group.members.size(); ++i) {
            EXPECT_EQ(resolved->group.members[i].name, s.group.members[i].name);
            EXPECT_EQ(resolved->group.members[i].pose.position, s.group.members[i].pose.position) << s.group.name << " member " << i;
        }
        EXPECT_FALSE(resolved->group.spawns.empty()) << s.group.name << " has a start point";
    }
}

TEST(LibraryStarters, EveryStarterComposesThroughTheOpAtTheGeneratorsPoses) {
    const auto set = open_default();
    ASSERT_TRUE(set.has_value()) << set.error().message;
    const auto world = open_field();
    ASSERT_TRUE(world.has_value());
    const auto hash = sc::world_hash(*world);
    ASSERT_TRUE(hash.has_value());

    const std::string open_text = Json{{"roots", Json::array({Json{{"name", "default"}, {"path", library_dir().generic_string()}}})}}.dump();
    spade_lib* handle = nullptr;
    char* opened = nullptr;
    ASSERT_EQ(spade_lib_open(open_text.c_str(), &handle, &opened), 0);
    spade_lib_free(opened);

    for (const Starter& s : starters()) {
        const auto resolved = sc::resolve_group_entry(*set, "default:group." + s.group.name);
        ASSERT_TRUE(resolved.has_value()) << s.group.name;
        sc::SceneDesc scene;
        scene.name = s.group.name;
        scene.world.file = kMapFile;  // relative to the library root: base_dir is the library's folder
        scene.world.hash = *hash;
        for (std::size_t i = 0; i < resolved->objects.size(); ++i) {
            const auto added = sc::add_object(scene, resolved->objects[i], resolved->group.members[i].name, resolved->group.members[i].pose);
            ASSERT_TRUE(added.has_value()) << s.group.name << "/" << resolved->group.members[i].name << ": " << added.error().context;
        }
        const auto text = sc::scene_to_yaml(scene);
        ASSERT_TRUE(text.has_value()) << s.group.name << ": " << text.error().context;

        const std::string request = Json{{"scene", *text}, {"base_dir", library_dir().generic_string()}}.dump();
        char* response = nullptr;
        const int rc = spade_lib_call(handle, "compose", request.c_str(), &response);
        const Json answer = Json::parse(response != nullptr ? response : "null", nullptr, false);
        if (response != nullptr) spade_lib_free(response);
        ASSERT_EQ(rc, 0) << s.group.name << ": " << answer.dump();
        const Json& rows = answer.at("result").at("manifest").at("placed");
        ASSERT_EQ(rows.size(), s.group.members.size()) << s.group.name;
        for (std::size_t i = 0; i < s.group.members.size(); ++i) {
            const sc::GroupMember& m = s.group.members[i];
            const Json& pose = rows[i].at("pose");
            EXPECT_EQ(rows[i].at("name").get<std::string>(), m.name) << s.group.name << ": the rows keep the member order";
            EXPECT_NEAR(pose.at("pos")[0].get<double>(), m.pose.position.x, 1e-6) << s.group.name << "/" << m.name;
            EXPECT_NEAR(pose.at("pos")[1].get<double>(), m.pose.position.y, 1e-6) << s.group.name << "/" << m.name;
            EXPECT_NEAR(pose.at("pos")[2].get<double>(), m.pose.position.z, 1e-6) << s.group.name << "/" << m.name;
            // the manifest keeps w >= 0; the generator's w is >= 0 too, and the rest follows
            const double sign = m.pose.rotation.w < 0.0f ? -1.0 : 1.0;
            EXPECT_NEAR(pose.at("quat")[0].get<double>(), sign * m.pose.rotation.w, 1e-6) << s.group.name << "/" << m.name;
            EXPECT_NEAR(pose.at("quat")[1].get<double>(), sign * m.pose.rotation.x, 1e-6) << s.group.name << "/" << m.name;
            EXPECT_NEAR(pose.at("quat")[2].get<double>(), sign * m.pose.rotation.y, 1e-6) << s.group.name << "/" << m.name;
            EXPECT_NEAR(pose.at("quat")[3].get<double>(), sign * m.pose.rotation.z, 1e-6) << s.group.name << "/" << m.name;
        }
    }
    spade_lib_close(handle);
}
