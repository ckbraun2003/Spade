// test_group_file.cpp -- the group file (scene/group_file.hpp): a named set of library objects with relative poses.
//
//   GroupFile.TheTextIsPinnedAndSurvivesTextAndBackBitForBit      the canonical body is pinned; text -> GroupFile -> text is the same bytes, -0 and a tiny float included
//   GroupFile.AFileWithNoSpawnsWritesNoSpawnsKey                   spawns are optional and written only when not empty
//   GroupFile.TheValidatorRefusesEachRuleByItsPath                 every rule of validate_group_file() in its words, each with the dotted path
//   GroupFile.AWriterNeverEmitsWhatTheReaderRefuses                group_to_yaml() runs the one validator first
//   GroupFile.TheVersionGateIsSchemaMismatchAndReadFirst           a group_version this build does not read, before any other key
//   GroupFile.UnknownMissingAndDuplicateKeysAreRefusedAtEveryLevel each with its dotted path and its line
//   GroupFile.LoadingAFileThatIsNotThereIsAnIoError                the path in the message
#include <gtest/gtest.h>

#include <bit>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <string>
#include <string_view>

#include "scene/group_file.hpp"

namespace {

using spade::Code;
using spade::scene::GroupFile;
using spade::scene::GroupMember;
using spade::scene::GroupSpawn;

// The canonical body (from `group_version` on; the file's header comments above it are not pinned here).
constexpr std::string_view kBody = R"YAML(group_version: 1
group:
  name: "pair"
  members:
    - {name: "left", object: "default:object.gate", pose: {position: [-1.5, 0, 5], orientation: [1, 0, 0, 0], scale: 1}}
    - {name: "right", object: "kat:object.pole", pose: {position: [1.5, 0, 5], orientation: [0.707106769, 0, 0.707106769, 0], scale: 2}}
  spawns:
    - {name: "start", pose: {position: [0, 1, 0], orientation: [1, 0, 0, 0], scale: 1}}
)YAML";

GroupFile pair() {
    GroupFile g;
    g.name = "pair";
    GroupMember left;
    left.name = "left";
    left.object = "default:object.gate";
    left.pose.position = {-1.5f, 0.0f, 5.0f};
    GroupMember right;
    right.name = "right";
    right.object = "kat:object.pole";
    right.pose.position = {1.5f, 0.0f, 5.0f};
    right.pose.rotation = {0.707106769f, 0.0f, 0.707106769f, 0.0f};
    right.pose.scale = 2.0f;
    g.members = {left, right};
    GroupSpawn start;
    start.name = "start";
    start.pose.position = {0.0f, 1.0f, 0.0f};
    g.spawns = {start};
    return g;
}

std::string body_of(const std::string& text) {
    const std::size_t at = text.find("group_version:");
    return at == std::string::npos ? std::string() : text.substr(at);
}

// `text` with the first `from` replaced by `to`; the test fails if `from` is not there.
std::string with(std::string text, const std::string& from, const std::string& to) {
    const std::size_t at = text.find(from);
    EXPECT_NE(at, std::string::npos) << "'" << from << "' is not in the text";
    if (at != std::string::npos) text.replace(at, from.size(), to);
    return text;
}

// Whether reading `text` is refused with `code` and a message holding `needle`.
::testing::AssertionResult refuses(const std::string& text, Code code, const std::string& needle) {
    const spade::Result<GroupFile> r = spade::scene::group_from_yaml(text);
    if (r.has_value()) return ::testing::AssertionFailure() << "accepted; wanted '" << needle << "'";
    if (r.error().code != code) return ::testing::AssertionFailure() << "code " << static_cast<int>(r.error().code) << ": " << r.error().context;
    if (r.error().context.find(needle) == std::string::npos) return ::testing::AssertionFailure() << "'" << needle << "' is not in: " << r.error().context;
    return ::testing::AssertionSuccess();
}

}  // namespace

TEST(GroupFile, TheTextIsPinnedAndSurvivesTextAndBackBitForBit) {
    const spade::Result<std::string> text = spade::scene::group_to_yaml(pair());
    ASSERT_TRUE(text.has_value()) << text.error().context;
    EXPECT_EQ(body_of(*text), kBody);

    const spade::Result<GroupFile> back = spade::scene::group_from_yaml(*text);
    ASSERT_TRUE(back.has_value()) << back.error().context;
    ASSERT_EQ(back->members.size(), 2u);
    EXPECT_EQ(back->name, "pair");
    EXPECT_EQ(back->members[1].object, "kat:object.pole");
    EXPECT_EQ(back->members[1].pose.scale, 2.0f);
    ASSERT_EQ(back->spawns.size(), 1u);
    const spade::Result<std::string> again = spade::scene::group_to_yaml(*back);
    ASSERT_TRUE(again.has_value());
    EXPECT_EQ(*again, *text);

    // -0 and a small float come back with the bits they went in with.
    GroupFile odd = pair();
    odd.members[0].pose.position = {-0.0f, 1.0e-7f, 123456.789f};
    const spade::Result<std::string> odd_text = spade::scene::group_to_yaml(odd);
    ASSERT_TRUE(odd_text.has_value()) << odd_text.error().context;
    const spade::Result<GroupFile> odd_back = spade::scene::group_from_yaml(*odd_text);
    ASSERT_TRUE(odd_back.has_value()) << odd_back.error().context;
    for (int i = 0; i < 3; ++i) {
        EXPECT_EQ(std::bit_cast<uint32_t>(odd_back->members[0].pose.position[i]), std::bit_cast<uint32_t>(odd.members[0].pose.position[i])) << i;
    }
}

TEST(GroupFile, AFileWithNoSpawnsWritesNoSpawnsKey) {
    GroupFile g = pair();
    g.spawns.clear();
    const spade::Result<std::string> text = spade::scene::group_to_yaml(g);
    ASSERT_TRUE(text.has_value()) << text.error().context;
    EXPECT_EQ(text->find("spawns"), std::string::npos);
    const spade::Result<GroupFile> back = spade::scene::group_from_yaml(*text);
    ASSERT_TRUE(back.has_value()) << back.error().context;
    EXPECT_TRUE(back->spawns.empty());
}

TEST(GroupFile, TheValidatorRefusesEachRuleByItsPath) {
    const auto refused = [](const GroupFile& g, const std::string& needle) {
        const spade::Result<void> r = spade::scene::validate_group_file(g);
        if (r.has_value()) return ::testing::AssertionFailure() << "accepted; wanted '" << needle << "'";
        if (r.error().code != Code::invalid_argument) return ::testing::AssertionFailure() << "wrong code: " << r.error().context;
        if (r.error().context.find(needle) == std::string::npos) return ::testing::AssertionFailure() << "'" << needle << "' is not in: " << r.error().context;
        return ::testing::AssertionSuccess();
    };
    EXPECT_TRUE(spade::scene::validate_group_file(pair()).has_value());

    GroupFile g = pair();
    g.name.clear();
    EXPECT_TRUE(refused(g, "group.name"));
    g = pair();
    g.name = "a/b";
    EXPECT_TRUE(refused(g, "group.name")) << "a placed member is <group>/<member>: no '/' in a name";
    g = pair();
    g.members.clear();
    EXPECT_TRUE(refused(g, "group.members"));
    g = pair();
    g.members[1].name = "left";
    EXPECT_TRUE(refused(g, "group.members[1].name"));
    g = pair();
    g.members[0].name = "x/y";
    EXPECT_TRUE(refused(g, "group.members[0].name"));
    g = pair();
    g.members[0].object = "gate";
    EXPECT_TRUE(refused(g, "group.members[0].object")) << "a bare id has no root";
    g = pair();
    g.members[0].object = "default:";
    EXPECT_TRUE(refused(g, "group.members[0].object"));
    g = pair();
    g.members[0].pose.position.x = std::numeric_limits<float>::infinity();
    EXPECT_TRUE(refused(g, "group.members[0].pose"));
    g = pair();
    g.members[0].pose.position.y = std::numeric_limits<float>::quiet_NaN();
    EXPECT_TRUE(refused(g, "group.members[0].pose")) << "NaN is not finite";
    g = pair();
    g.members[0].pose.rotation = {0.0f, 0.0f, 0.0f, 0.0f};
    EXPECT_TRUE(refused(g, "group.members[0].pose.orientation")) << "a zero quaternion is not a unit one";
    g = pair();
    g.members[1].pose.scale = 0.0f;
    EXPECT_TRUE(refused(g, "group.members[1].pose.scale"));
    g = pair();
    g.members[1].pose.rotation = {2.0f, 0.0f, 0.0f, 0.0f};
    EXPECT_TRUE(refused(g, "group.members[1].pose.orientation"));
    g = pair();
    g.spawns[0].name.clear();
    EXPECT_TRUE(refused(g, "group.spawns[0].name"));
    g = pair();
    g.spawns.push_back(g.spawns[0]);
    EXPECT_TRUE(refused(g, "group.spawns[1].name"));
    g = pair();
    g.spawns[0].pose.scale = 2.0f;
    EXPECT_TRUE(refused(g, "group.spawns[0].pose.scale")) << "a start point has no size";
}

TEST(GroupFile, AWriterNeverEmitsWhatTheReaderRefuses) {
    GroupFile g = pair();
    g.members[1].name = g.members[0].name;
    const spade::Result<std::string> text = spade::scene::group_to_yaml(g);
    ASSERT_FALSE(text.has_value());
    EXPECT_EQ(text.error().code, Code::invalid_argument);
}

TEST(GroupFile, TheVersionGateIsSchemaMismatchAndReadFirst) {
    // A later version's other keys would be unknown to this reader: the version is read before the key sweep.
    const std::string later = "group_version: 2\nsomething_new: 1\n";
    EXPECT_TRUE(refuses(later, Code::schema_mismatch, "schema version 2"));
}

TEST(GroupFile, UnknownMissingAndDuplicateKeysAreRefusedAtEveryLevel) {
    const std::string body(kBody);
    EXPECT_TRUE(refuses(with(body, "group_version: 1\n", "group_version: 1\nextra: 1\n"), Code::invalid_argument, "unknown key 'extra'"));
    EXPECT_TRUE(refuses(with(body, "  name: \"pair\"\n", ""), Code::invalid_argument, "name"));
    EXPECT_TRUE(refuses(with(body, "    - {name: \"left\", ", "    - {name: \"left\", name: \"again\", "), Code::invalid_argument, "name"));
    EXPECT_TRUE(refuses(with(body, "object: \"default:object.gate\", ", "object: \"default:object.gate\", color: 1, "), Code::invalid_argument, "color"));
    EXPECT_TRUE(refuses(with(body, "scale: 2}", "scale: 2, shear: 0}"), Code::invalid_argument, "shear"));
    EXPECT_TRUE(refuses(with(body, "orientation: [1, 0, 0, 0], scale: 1}}\n    - {name: \"right\"", "scale: 1}}\n    - {name: \"right\""), Code::invalid_argument, "orientation"));
    // the line is named, for the unknown key and for the missing and the duplicate ones
    EXPECT_TRUE(refuses(with(body, "group_version: 1\n", "group_version: 1\nextra: 1\n"), Code::invalid_argument, "line 2"));
    EXPECT_TRUE(refuses(with(body, "  name: \"pair\"\n", ""), Code::invalid_argument, "(line "));
    EXPECT_TRUE(refuses(with(body, "    - {name: \"left\", ", "    - {name: \"left\", name: \"again\", "), Code::invalid_argument, "(line "));
}

TEST(GroupFile, LoadingAFileThatIsNotThereIsAnIoError) {
    const std::filesystem::path missing = std::filesystem::path(SPADE_REPO_DIR) / "tests" / "data" / "no_such_group.group.yaml";
    const spade::Result<GroupFile> r = spade::scene::load_group_file(missing);
    ASSERT_FALSE(r.has_value());
    EXPECT_EQ(r.error().code, Code::io_error);
    EXPECT_NE(r.error().context.find("no_such_group"), std::string::npos);
}
