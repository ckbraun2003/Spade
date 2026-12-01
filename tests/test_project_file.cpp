// test_project_file.cpp -- the project file (scene/project_file.hpp): the libraries, scenes and default scene of a project folder.
//
//   ProjectFile.TheTextIsPinnedAndSurvivesTextAndBack            the canonical body is pinned; text -> ProjectFile -> text is the same bytes
//   ProjectFile.OptionalKeysAreWrittenOnlyWhenSet                 no origin and no default_scene write no such key, and read back absent
//   ProjectFile.TheValidatorRefusesEachRuleByItsPath              every rule of validate_project_file() in its words, each with the dotted path
//   ProjectFile.AWriterNeverEmitsWhatTheReaderRefuses             project_to_yaml() runs the one validator first
//   ProjectFile.TheVersionGateIsSchemaMismatchAndReadFirst        a project_version this build does not read, before any other key
//   ProjectFile.UnknownMissingAndDuplicateKeysAreRefusedAtEveryLevel   each with its dotted path and its line
//   ProjectFile.LoadingAFileThatIsNotThereIsAnIoError             the path in the message
#include <gtest/gtest.h>

#include <filesystem>
#include <string>
#include <string_view>

#include "scene/project_file.hpp"

namespace {

using spade::Code;
using spade::scene::ProjectFile;
using spade::scene::ProjectLibrary;
using spade::scene::ProjectOrigin;

// The canonical body (from `project_version` on; the file's header comments above it are not pinned here).
constexpr std::string_view kBody = R"YAML(project_version: 1
project:
  name: "race_day"
  libraries:
    - {name: "default", path: "library/default", origin: {name: "default", version: 3, hash: "0x00000000deadbeef"}, writable: false}
    - {name: "mine", path: "library/mine", writable: true}
  scenes:
    - "scenes/lap.scene.yaml"
    - "scenes/hover.scene.yaml"
  default_scene: "scenes/lap.scene.yaml"
)YAML";

ProjectFile race_day() {
    ProjectFile p;
    p.name = "race_day";
    ProjectLibrary standard;
    standard.name = "default";
    standard.path = "library/default";
    standard.origin = ProjectOrigin{"default", 3, "0x00000000deadbeef"};
    ProjectLibrary mine;
    mine.name = "mine";
    mine.path = "library/mine";
    mine.writable = true;
    p.libraries = {standard, mine};
    p.scenes = {"scenes/lap.scene.yaml", "scenes/hover.scene.yaml"};
    p.default_scene = "scenes/lap.scene.yaml";
    return p;
}

std::string body_of(const std::string& text) {
    const std::size_t at = text.find("project_version:");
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
    const spade::Result<ProjectFile> r = spade::scene::project_from_yaml(text);
    if (r.has_value()) return ::testing::AssertionFailure() << "accepted; wanted '" << needle << "'";
    if (r.error().code != code) return ::testing::AssertionFailure() << "code " << static_cast<int>(r.error().code) << ": " << r.error().context;
    if (r.error().context.find(needle) == std::string::npos) return ::testing::AssertionFailure() << "'" << needle << "' is not in: " << r.error().context;
    return ::testing::AssertionSuccess();
}

// Whether the validator refuses `p` with invalid_argument and a message holding `needle`.
::testing::AssertionResult refused(const ProjectFile& p, const std::string& needle) {
    const spade::Result<void> r = spade::scene::validate_project_file(p);
    if (r.has_value()) return ::testing::AssertionFailure() << "accepted; wanted '" << needle << "'";
    if (r.error().code != Code::invalid_argument) return ::testing::AssertionFailure() << "code " << static_cast<int>(r.error().code);
    if (r.error().context.find(needle) == std::string::npos) return ::testing::AssertionFailure() << "'" << needle << "' is not in: " << r.error().context;
    return ::testing::AssertionSuccess();
}

}  // namespace

TEST(ProjectFile, TheTextIsPinnedAndSurvivesTextAndBack) {
    const spade::Result<std::string> text = spade::scene::project_to_yaml(race_day());
    ASSERT_TRUE(text.has_value()) << text.error().context;
    EXPECT_EQ(body_of(*text), kBody);

    const spade::Result<ProjectFile> back = spade::scene::project_from_yaml(*text);
    ASSERT_TRUE(back.has_value()) << back.error().context;
    EXPECT_EQ(back->name, "race_day");
    ASSERT_EQ(back->libraries.size(), 2u);
    ASSERT_TRUE(back->libraries[0].origin.has_value());
    EXPECT_EQ(back->libraries[0].origin->version, 3u);
    EXPECT_EQ(back->libraries[0].origin->hash, "0x00000000deadbeef");
    EXPECT_FALSE(back->libraries[0].writable);
    EXPECT_TRUE(back->libraries[1].writable);
    ASSERT_EQ(back->scenes.size(), 2u);
    EXPECT_EQ(back->default_scene, "scenes/lap.scene.yaml");
    const spade::Result<std::string> again = spade::scene::project_to_yaml(*back);
    ASSERT_TRUE(again.has_value());
    EXPECT_EQ(*again, *text);
}

TEST(ProjectFile, OptionalKeysAreWrittenOnlyWhenSet) {
    ProjectFile p = race_day();
    p.libraries[0].origin.reset();
    p.default_scene.clear();
    const spade::Result<std::string> text = spade::scene::project_to_yaml(p);
    ASSERT_TRUE(text.has_value()) << text.error().context;
    EXPECT_EQ(body_of(*text).find("origin"), std::string::npos) << "the header comments say what origin is; the body writes none";
    EXPECT_EQ(body_of(*text).find("default_scene"), std::string::npos);
    const spade::Result<ProjectFile> back = spade::scene::project_from_yaml(*text);
    ASSERT_TRUE(back.has_value()) << back.error().context;
    EXPECT_FALSE(back->libraries[0].origin.has_value());
    EXPECT_TRUE(back->default_scene.empty());

    // a project with nothing in it is a project: no libraries, no scenes
    ProjectFile empty;
    empty.name = "blank";
    const spade::Result<std::string> blank = spade::scene::project_to_yaml(empty);
    ASSERT_TRUE(blank.has_value()) << blank.error().context;
    const spade::Result<ProjectFile> blank_back = spade::scene::project_from_yaml(*blank);
    ASSERT_TRUE(blank_back.has_value()) << blank_back.error().context;
    EXPECT_TRUE(blank_back->libraries.empty());
    EXPECT_TRUE(blank_back->scenes.empty());
}

TEST(ProjectFile, TheValidatorRefusesEachRuleByItsPath) {
    EXPECT_TRUE(spade::scene::validate_project_file(race_day()).has_value());

    ProjectFile p = race_day();
    p.name.clear();
    EXPECT_TRUE(refused(p, "project.name"));
    for (const char* bad : {"a/b", "a\\b", "a:b", "a*b", "a?b", "a\"b", "a<b", "a>b", "a|b", " lead", "trail ", "dot."}) {
        p = race_day();
        p.name = bad;
        EXPECT_TRUE(refused(p, "project.name")) << bad << " cannot be a file's stem";
    }

    p = race_day();
    p.libraries[1].name = "Mine";
    EXPECT_TRUE(refused(p, "project.libraries[1].name")) << "a root's name is [a-z][a-z0-9_]*";
    p = race_day();
    p.libraries[1].name = "default";
    EXPECT_TRUE(refused(p, "project.libraries[1].name")) << "two roots with one name";
    p = race_day();
    p.libraries[1].path = "library/DEFAULT";
    EXPECT_TRUE(refused(p, "project.libraries[1].path")) << "two folders that differ only in case are one folder";
    for (const char* bad : {"", "/abs", "C:/abs", "library/../x", "library\\x", "library//x", "./x", "library/x/"}) {
        p = race_day();
        p.libraries[1].path = bad;
        EXPECT_TRUE(refused(p, "project.libraries[1].path")) << "'" << bad << "'";
    }
    p = race_day();
    p.libraries[0].origin->name = "Default";
    EXPECT_TRUE(refused(p, "project.libraries[0].origin.name"));
    p = race_day();
    p.libraries[0].origin->hash.clear();
    EXPECT_TRUE(refused(p, "project.libraries[0].origin.hash"));

    p = race_day();
    p.scenes[1] = "scenes/hover.world.yaml";
    EXPECT_TRUE(refused(p, "project.scenes[1]")) << "a scene file ends .scene.yaml";
    p = race_day();
    p.scenes[1] = "../hover.scene.yaml";
    EXPECT_TRUE(refused(p, "project.scenes[1]"));
    p = race_day();
    p.scenes[1] = "SCENES/lap.scene.yaml";
    EXPECT_TRUE(refused(p, "project.scenes[1]")) << "a scene listed twice (case-insensitively)";

    p = race_day();
    p.default_scene = "scenes/other.scene.yaml";
    EXPECT_TRUE(refused(p, "project.default_scene")) << "the default scene is one of the scenes";
}

TEST(ProjectFile, AWriterNeverEmitsWhatTheReaderRefuses) {
    ProjectFile p = race_day();
    p.libraries[1].name = p.libraries[0].name;
    const spade::Result<std::string> text = spade::scene::project_to_yaml(p);
    ASSERT_FALSE(text.has_value());
    EXPECT_EQ(text.error().code, Code::invalid_argument);
}

TEST(ProjectFile, TheVersionGateIsSchemaMismatchAndReadFirst) {
    // A later version's other keys would be unknown to this reader: the version is read before the key sweep.
    const std::string later = "project_version: 2\nsomething_new: 1\n";
    EXPECT_TRUE(refuses(later, Code::schema_mismatch, "schema version 2"));
}

TEST(ProjectFile, UnknownMissingAndDuplicateKeysAreRefusedAtEveryLevel) {
    const std::string body(kBody);
    EXPECT_TRUE(refuses(with(body, "project_version: 1\n", "project_version: 1\nextra: 1\n"), Code::invalid_argument, "unknown key 'extra'"));
    EXPECT_TRUE(refuses(with(body, "  name: \"race_day\"\n", ""), Code::invalid_argument, "name"));
    EXPECT_TRUE(refuses(with(body, "  scenes:\n    - \"scenes/lap.scene.yaml\"\n    - \"scenes/hover.scene.yaml\"\n", ""), Code::invalid_argument, "scenes"));
    EXPECT_TRUE(refuses(with(body, "{name: \"mine\", ", "{name: \"mine\", name: \"again\", "), Code::invalid_argument, "name"));
    EXPECT_TRUE(refuses(with(body, "writable: true}", "writable: true, color: 1}"), Code::invalid_argument, "color"));
    EXPECT_TRUE(refuses(with(body, "hash: \"0x00000000deadbeef\"}", "hash: \"0x00000000deadbeef\", extra: 1}"), Code::invalid_argument, "extra"));
    EXPECT_TRUE(refuses(with(body, ", writable: false}", "}"), Code::invalid_argument, "writable"));
    EXPECT_TRUE(refuses(with(body, "writable: true}", "writable: maybe}"), Code::invalid_argument, "writable"));
    // the line is named, for the unknown key and for the missing and the duplicate ones
    EXPECT_TRUE(refuses(with(body, "project_version: 1\n", "project_version: 1\nextra: 1\n"), Code::invalid_argument, "line 2"));
    EXPECT_TRUE(refuses(with(body, "  name: \"race_day\"\n", ""), Code::invalid_argument, "(line "));
    EXPECT_TRUE(refuses(with(body, "{name: \"mine\", ", "{name: \"mine\", name: \"again\", "), Code::invalid_argument, "(line "));
}

TEST(ProjectFile, LoadingAFileThatIsNotThereIsAnIoError) {
    const std::filesystem::path missing = std::filesystem::path(SPADE_REPO_DIR) / "tests" / "data" / "no_such.spade-project.yaml";
    const spade::Result<ProjectFile> r = spade::scene::load_project_file(missing);
    ASSERT_FALSE(r.has_value());
    EXPECT_EQ(r.error().code, Code::io_error);
    EXPECT_NE(r.error().context.find("no_such"), std::string::npos);
}
