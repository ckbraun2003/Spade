// test_library_starters.cpp -- the starter content of the default library (A3 of the builder spec): four GROUPS of the library's own objects (a gate corridor, a
// gate circuit, a slalom, a wall corridor) and one open-map WORLD entry, so a first project has something to build a track from.
//
//   LibraryStarters.TheGroupFilesAreTheGeneratorsTextByteForByte   each assets/library/groups/<name>.group.yaml is group_to_yaml() of the table below; the open
//                                                                  map is world_to_yaml() of the ground world renamed. With SPADE_LIBRARY_WRITE set the same
//                                                                  test WRITES them into the source tree and passes, saying so (tests/test_library.cpp's pattern)
//   LibraryStarters.TheIndexHoldsTheFourGroupsAndTheMapAfterTheOldEntries   kinds, ids, files; every one lists and finds in the opened default root
//   LibraryStarters.EveryGroupResolvesAndItsMembersAreWhereTheTableSays   resolve_group_entry(): every object loads, in member order, with the relative pose
//   LibraryStarters.EveryStarterComposesThroughTheOp                each group's members, placed by add_object at their relative poses over the open map,
//                                                                  compose through the library C op: one manifest row per member, nothing refused
//   LibraryStarters.NoTwoMembersOfAGroupShareAPlaceAndEveryGateSitsOnTheGround   the table is sane: members apart, gates and poles stand on y = 0
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "../tools/library_c/spade_library.h"
#include "scene/group_file.hpp"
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

// ---- the content table -------------------------------------------------------------------------------------------------------------------
// Y up, metres. A gate is a 1.7 m square frame 0.1 m thick (half extents 0.85, 0.85, 0.05) and is flown through along z; a pole is 0.1 m across and 2 m tall;
// a wall is 3 m wide, 2 m tall, 0.2 m thick. Each object is centred at its own origin, so a member's y is its half height: the object stands on the ground.
// Yaw is in quarter turns, written as exact constants (no libm: this table must read the same on every compiler).

spade::SdfPose at(float x, float y, float z, int quarter_turns = 0) {
    spade::SdfPose p;
    p.position = {x, y, z};
    constexpr float h = 0.707106769f;
    switch (quarter_turns & 3) {
        case 0: p.rotation = {1.0f, 0.0f, 0.0f, 0.0f}; break;
        case 1: p.rotation = {h, 0.0f, h, 0.0f}; break;
        case 2: p.rotation = {0.0f, 0.0f, 1.0f, 0.0f}; break;
        default: p.rotation = {h, 0.0f, -h, 0.0f}; break;
    }
    return p;
}

sc::GroupMember member(const std::string& name, const char* object, const spade::SdfPose& pose) {
    sc::GroupMember m;
    m.name = name;
    m.object = object;
    m.pose = pose;
    return m;
}

sc::GroupSpawn start(float x, float z, int quarter_turns = 0) {
    sc::GroupSpawn s;
    s.name = "start";
    s.pose = at(x, 0.3f, z, quarter_turns);
    return s;
}

constexpr const char* kGate = "default:object.gate";
constexpr const char* kPole = "default:object.pole";
constexpr const char* kWall = "default:object.wall";

struct Starter {
    const char* file;  // relative to assets/library
    sc::GroupFile group;
};

std::vector<Starter> starters() {
    std::vector<Starter> out;

    sc::GroupFile corridor;
    corridor.name = "gate_corridor";
    for (int i = 0; i < 6; ++i) corridor.members.push_back(member("gate_" + std::to_string(i + 1), kGate, at(0.0f, 0.85f, 5.0f * static_cast<float>(i + 1))));
    corridor.spawns.push_back(start(0.0f, 0.0f));
    out.push_back({"groups/gate_corridor.group.yaml", corridor});

    sc::GroupFile circuit;
    circuit.name = "gate_circuit";
    const struct { float x, z; int turns; } loop[] = {{0, 6, 0}, {0, 14, 0}, {6, 20, 1}, {14, 20, 1}, {20, 14, 2}, {20, 6, 2}, {14, 0, 3}, {6, 0, 3}};
    for (int i = 0; i < 8; ++i) circuit.members.push_back(member("gate_" + std::to_string(i + 1), kGate, at(loop[i].x, 0.85f, loop[i].z, loop[i].turns)));
    circuit.spawns.push_back(start(0.0f, -3.0f));
    out.push_back({"groups/gate_circuit.group.yaml", circuit});

    sc::GroupFile slalom;
    slalom.name = "slalom";
    for (int i = 0; i < 8; ++i) {
        slalom.members.push_back(member("pole_" + std::to_string(i + 1), kPole, at((i % 2 == 0) ? -1.5f : 1.5f, 1.0f, 4.0f + 3.0f * static_cast<float>(i))));
    }
    slalom.spawns.push_back(start(0.0f, 0.0f));
    out.push_back({"groups/slalom.group.yaml", slalom});

    sc::GroupFile walls;
    walls.name = "wall_corridor";
    for (int i = 0; i < 4; ++i) {
        const float z = 1.5f + 3.0f * static_cast<float>(i);
        walls.members.push_back(member("left_" + std::to_string(i + 1), kWall, at(-2.1f, 1.0f, z, 1)));
        walls.members.push_back(member("right_" + std::to_string(i + 1), kWall, at(2.1f, 1.0f, z, 1)));
    }
    walls.spawns.push_back(start(0.0f, -1.0f));
    out.push_back({"groups/wall_corridor.group.yaml", walls});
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
    for (const Starter& s : starters()) {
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

TEST(LibraryStarters, TheIndexHoldsTheFourGroupsAndTheMapAfterTheOldEntries) {
    const auto set = open_default();
    ASSERT_TRUE(set.has_value()) << set.error().message;
    sc::ListFilter groups;
    groups.kind = "group";
    const auto page = sc::list_entries(*set, groups);
    ASSERT_TRUE(page.has_value()) << page.error().message;
    std::vector<std::string> ids;
    for (const auto& row : page->rows) ids.push_back(row.entry->id);
    EXPECT_EQ(ids, (std::vector<std::string>{"default:group.gate_corridor", "default:group.gate_circuit", "default:group.slalom", "default:group.wall_corridor"}));

    const auto map = sc::find_entry(*set, "default:world.open_field", {});
    ASSERT_TRUE(map.has_value()) << map.error().message;
    EXPECT_EQ(map->entry->kind, "world");
    EXPECT_EQ(map->entry->rel_file, kMapFile);
}

TEST(LibraryStarters, EveryGroupResolvesAndItsMembersAreWhereTheTableSays) {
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

TEST(LibraryStarters, EveryStarterComposesThroughTheOp) {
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
        EXPECT_EQ(answer.at("result").at("manifest").at("placed").size(), s.group.members.size()) << s.group.name;
    }
    spade_lib_close(handle);
}

TEST(LibraryStarters, NoTwoMembersOfAGroupShareAPlaceAndEveryGateSitsOnTheGround) {
    for (const Starter& s : starters()) {
        for (std::size_t i = 0; i < s.group.members.size(); ++i) {
            for (std::size_t j = i + 1; j < s.group.members.size(); ++j) {
                EXPECT_NE(s.group.members[i].pose.position, s.group.members[j].pose.position) << s.group.name << ": " << i << " and " << j << " are in one place";
            }
            const std::string object = s.group.members[i].object;
            const float y = s.group.members[i].pose.position.y;
            if (object == kGate) {
                EXPECT_FLOAT_EQ(y, 0.85f) << s.group.name << " member " << i;
            }
            if (object == kPole || object == kWall) {
                EXPECT_FLOAT_EQ(y, 1.0f) << s.group.name << " member " << i;
            }
        }
    }
}
