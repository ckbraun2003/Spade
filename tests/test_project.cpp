// test_project.cpp -- making and opening a project folder (scene/project.hpp): the own copy of each library, and the project file that records it.
//
//   Project.TheFolderHashIsTheContentAndTheNamesNotThePlace      the same files in two places hash equal; a changed byte or a renamed file does not
//   Project.CreateCopiesTheLibraryAndWritesTheProjectFile        library/<root>/ holds every file byte for byte, the origin records the source's hash and version, the source is untouched
//   Project.OpenReadsOnlyTheCopiesAndSurvivesAMove               the set's roots are the project's copies, and the whole folder moved elsewhere opens the same
//   Project.CreateRefusesWhatItMustAndLeavesNoTrace              a folder with files in it, a bad name, a source that is no library: refused, nothing created or changed
//   Project.ACopyThatDoesNotVerifyIsRefusedAndCleanedUp          a destination file whose bytes differ from the source's is refused by name and the destination is removed
//   Project.AddLibraryCopiesAppendsAndReopens                    the added root is a copy in library/<name>/, appended with its origin, and opens beside the others
//   Project.AddLibraryRefusalsLeaveTheProjectAsItWas             a taken name (both folders named) and a library that does not open with the others: the file and the folders are as they were
#include <gtest/gtest.h>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "scene/library_set.hpp"
#include "scene/project.hpp"
#include "scene/project_file.hpp"
#include "unique_temp.hpp"

namespace {

namespace fs = std::filesystem;
namespace sc = spade::scene;

fs::path fixture_root(const char* name) { return fs::path(SPADE_REPO_DIR) / "tests" / "data" / "library_contract" / "roots" / name; }

std::string read_bytes(const fs::path& path) {
    std::ifstream in(path, std::ios::binary);
    return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
}

void write_bytes(const fs::path& path, const std::string& bytes) {
    fs::create_directories(path.parent_path());
    std::ofstream out(path, std::ios::binary);
    out << bytes;
}

// every file under `dir`: path relative to it (forward slashes) -> bytes
std::map<std::string, std::string> tree_of(const fs::path& dir) {
    std::map<std::string, std::string> out;
    for (const auto& e : fs::recursive_directory_iterator(dir)) {
        if (e.is_regular_file()) out[fs::relative(e.path(), dir).generic_string()] = read_bytes(e.path());
    }
    return out;
}

bool contains(const std::string& text, const std::string& needle) { return text.find(needle) != std::string::npos; }

}  // namespace

TEST(Project, TheFolderHashIsTheContentAndTheNamesNotThePlace) {
    const spade::test::TempDir temp("project_hash");
    fs::copy(fixture_root("default"), temp.path() / "a", fs::copy_options::recursive);
    fs::copy(fixture_root("default"), temp.path() / "elsewhere" / "b", fs::copy_options::recursive);
    const auto a = sc::library_folder_hash(temp.path() / "a");
    const auto b = sc::library_folder_hash(temp.path() / "elsewhere" / "b");
    ASSERT_TRUE(a.has_value()) << a.error().context;
    ASSERT_TRUE(b.has_value());
    EXPECT_EQ(*a, *b);
    ASSERT_EQ(a->size(), std::string("sha256:").size() + 64u);
    EXPECT_EQ(a->rfind("sha256:", 0), 0u);
    EXPECT_TRUE(std::all_of(a->begin() + 7, a->end(), [](char c) { return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'); }));

    // one changed byte
    const fs::path index = temp.path() / "a" / "library.yaml";
    write_bytes(index, read_bytes(index) + "#\n");
    EXPECT_NE(*sc::library_folder_hash(temp.path() / "a"), *b);
    // a renamed file (same bytes)
    fs::rename(temp.path() / "elsewhere" / "b" / "library.yaml", temp.path() / "elsewhere" / "b" / "library2.yaml");
    EXPECT_NE(*sc::library_folder_hash(temp.path() / "elsewhere" / "b"), *b);

    const auto missing = sc::library_folder_hash(temp.path() / "nothing_here");
    ASSERT_FALSE(missing.has_value());
    EXPECT_EQ(missing.error().code, spade::Code::io_error);
}

TEST(Project, CreateCopiesTheLibraryAndWritesTheProjectFile) {
    const spade::test::TempDir temp("project_create");
    const fs::path installed = temp.path() / "installed";
    fs::copy(fixture_root("default"), installed, fs::copy_options::recursive);
    const std::map<std::string, std::string> before = tree_of(installed);

    const fs::path project = temp.path() / "race_day";
    const auto made = sc::create_project(project, "race_day", installed);
    ASSERT_TRUE(made.has_value()) << made.error().context;

    // the copy: every file, byte for byte
    EXPECT_EQ(tree_of(project / "library" / "default"), before);
    EXPECT_EQ(tree_of(installed), before) << "the installed library is never written";

    // the file, read back from disk
    const auto file = sc::load_project_file(project / "race_day.spade-project.yaml");
    ASSERT_TRUE(file.has_value()) << file.error().context;
    EXPECT_EQ(file->name, "race_day");
    ASSERT_EQ(file->libraries.size(), 1u);
    EXPECT_EQ(file->libraries[0].name, "default");
    EXPECT_EQ(file->libraries[0].path, "library/default");
    EXPECT_FALSE(file->libraries[0].writable) << "the standard copy is read-only by default";
    ASSERT_TRUE(file->libraries[0].origin.has_value());
    EXPECT_EQ(file->libraries[0].origin->name, "default");
    EXPECT_EQ(file->libraries[0].origin->version, 3u);
    EXPECT_EQ(file->libraries[0].origin->hash, *sc::library_folder_hash(installed));
    EXPECT_EQ(file->libraries[0].origin->hash, *sc::library_folder_hash(project / "library" / "default"));
    EXPECT_TRUE(file->scenes.empty());
    EXPECT_TRUE(file->default_scene.empty());
    EXPECT_EQ(sc::project_to_yaml(*file).value(), sc::project_to_yaml(*made).value());
    EXPECT_EQ(read_bytes(project / "race_day.spade-project.yaml"), sc::project_to_yaml(*made).value()) << "the file on disk is the canonical text";
}

TEST(Project, OpenReadsOnlyTheCopiesAndSurvivesAMove) {
    const spade::test::TempDir temp("project_open");
    const fs::path project = temp.path() / "one" / "race_day";
    ASSERT_TRUE(sc::create_project(project, "race_day", fixture_root("default")).has_value());

    const auto set = sc::open_project(project / "race_day.spade-project.yaml");
    ASSERT_TRUE(set.has_value()) << set.error().context;
    ASSERT_EQ(set->roots.size(), 1u);
    EXPECT_EQ(set->roots[0].name, "default");
    EXPECT_FALSE(set->roots[0].writable);
    EXPECT_GT(set->entries.size(), 0u);
    for (const sc::SetEntry& entry : set->entries) {
        if (entry.file.empty()) continue;  // a drone that is only a parts map has no file
        EXPECT_NE(entry.file.generic_string().find("race_day"), std::string::npos) << entry.id << " is read from " << entry.file.generic_string();
        EXPECT_EQ(entry.file.generic_string().find("tests/data"), std::string::npos) << entry.id << " must come from the project's copy";
    }

    // the folder moved: same answer, nothing remembered from where it was
    const fs::path moved = temp.path() / "two" / "moved_folder";
    fs::create_directories(moved.parent_path());
    fs::rename(project, moved);
    const auto again = sc::open_project(moved / "race_day.spade-project.yaml");
    ASSERT_TRUE(again.has_value()) << again.error().context;
    ASSERT_EQ(again->entries.size(), set->entries.size());
    for (std::size_t i = 0; i < again->entries.size(); ++i) {
        EXPECT_EQ(again->entries[i].id, set->entries[i].id);
        if (again->entries[i].file.empty()) continue;
        EXPECT_NE(again->entries[i].file.generic_string().find("moved_folder"), std::string::npos);
    }
}

TEST(Project, CreateRefusesWhatItMustAndLeavesNoTrace) {
    const spade::test::TempDir temp("project_refuse");
    // a folder with a file in it is not ours to fill
    const fs::path busy = temp.path() / "busy";
    write_bytes(busy / "keep.txt", "mine");
    const auto into_busy = sc::create_project(busy, "p", fixture_root("default"));
    ASSERT_FALSE(into_busy.has_value());
    EXPECT_TRUE(contains(into_busy.error().context, "busy"));
    EXPECT_EQ(tree_of(busy), (std::map<std::string, std::string>{{"keep.txt", "mine"}}));

    // an empty folder is fine
    const fs::path empty = temp.path() / "empty";
    fs::create_directories(empty);
    EXPECT_TRUE(sc::create_project(empty, "p", fixture_root("default")).has_value());

    // a name that cannot be a file's stem
    const fs::path named = temp.path() / "named";
    const auto bad_name = sc::create_project(named, "a/b", fixture_root("default"));
    ASSERT_FALSE(bad_name.has_value());
    EXPECT_TRUE(contains(bad_name.error().context, "project.name"));
    EXPECT_FALSE(fs::exists(named));

    // a source that is no library: refused before anything is made
    const fs::path none = temp.path() / "none";
    const auto no_library = sc::create_project(none, "p", temp.path() / "not_a_library");
    ASSERT_FALSE(no_library.has_value());
    EXPECT_TRUE(contains(no_library.error().context, "not_a_library"));
    EXPECT_FALSE(fs::exists(none));
}

TEST(Project, ACopyThatDoesNotVerifyIsRefusedAndCleanedUp) {
    const spade::test::TempDir temp("project_verify");
    const fs::path dest = temp.path() / "copy";
    bool corrupted = false;
    const auto result = sc::copy_library_folder(fixture_root("default"), dest, [&](const fs::path& copied) {
        if (!corrupted && copied.filename() == "library.yaml") {
            write_bytes(copied, read_bytes(copied) + "#bit rot\n");
            corrupted = true;
        }
    });
    ASSERT_TRUE(corrupted) << "the hook ran on library.yaml";
    ASSERT_FALSE(result.has_value());
    EXPECT_TRUE(contains(result.error().context, "library.yaml")) << result.error().context;
    EXPECT_FALSE(fs::exists(dest)) << "everything the call made is removed";

    // and the destination must not already exist
    fs::create_directories(dest);
    const auto taken = sc::copy_library_folder(fixture_root("default"), dest);
    ASSERT_FALSE(taken.has_value());
    EXPECT_TRUE(fs::exists(dest)) << "a folder that was there before the call is not ours to remove";
}

TEST(Project, AddLibraryCopiesAppendsAndReopens) {
    const spade::test::TempDir temp("project_add");
    const fs::path project = temp.path() / "race_day";
    ASSERT_TRUE(sc::create_project(project, "race_day", fixture_root("default")).has_value());
    const fs::path file = project / "race_day.spade-project.yaml";

    const auto added = sc::add_library(file, fixture_root("kat"));
    ASSERT_TRUE(added.has_value()) << added.error().context;
    ASSERT_EQ(added->libraries.size(), 2u);
    EXPECT_EQ(added->libraries[0].name, "default") << "display order: appended";
    EXPECT_EQ(added->libraries[1].name, "kat");
    EXPECT_EQ(added->libraries[1].path, "library/kat");
    ASSERT_TRUE(added->libraries[1].origin.has_value());
    EXPECT_EQ(added->libraries[1].origin->hash, *sc::library_folder_hash(fixture_root("kat")));
    EXPECT_EQ(tree_of(project / "library" / "kat"), tree_of(fixture_root("kat")));
    EXPECT_EQ(read_bytes(file), sc::project_to_yaml(*added).value());

    const auto set = sc::open_project(file);
    ASSERT_TRUE(set.has_value()) << set.error().context;
    ASSERT_EQ(set->roots.size(), 2u);
    EXPECT_EQ(set->roots[1].name, "kat");
    EXPECT_EQ(set->roots[1].depends, (std::vector<std::string>{"default"}));
}

TEST(Project, AddLibraryRefusalsLeaveTheProjectAsItWas) {
    const spade::test::TempDir temp("project_add_refuse");
    const fs::path project = temp.path() / "race_day";
    ASSERT_TRUE(sc::create_project(project, "race_day", fixture_root("default")).has_value());
    const fs::path file = project / "race_day.spade-project.yaml";
    const std::string file_before = read_bytes(file);
    const std::map<std::string, std::string> tree_before = tree_of(project);

    // a name that is taken: the message names both folders
    const auto taken = sc::add_library(file, fixture_root("default"));
    ASSERT_FALSE(taken.has_value());
    EXPECT_TRUE(contains(taken.error().context, "library/default")) << taken.error().context;
    EXPECT_TRUE(contains(taken.error().context, "default")) << taken.error().context;
    EXPECT_TRUE(contains(taken.error().context, fixture_root("default").generic_string())) << "the source folder is named too: " << taken.error().context;
    EXPECT_EQ(tree_of(project), tree_before);

    // a library that needs a root the project does not have: kat depends on default, so a project of `groups` alone cannot take it
    const fs::path other = temp.path() / "other";
    ASSERT_TRUE(sc::create_project(other, "other", fixture_root("groups")).has_value());
    const fs::path other_file = other / "other.spade-project.yaml";
    const std::map<std::string, std::string> other_before = tree_of(other);
    const auto lonely = sc::add_library(other_file, fixture_root("kat"));
    ASSERT_FALSE(lonely.has_value());
    EXPECT_TRUE(contains(lonely.error().context, "dependency_missing")) << lonely.error().context;
    EXPECT_EQ(tree_of(other), other_before) << "the copy was removed and the file not rewritten";
    EXPECT_FALSE(fs::exists(other / "library" / "kat"));
}
