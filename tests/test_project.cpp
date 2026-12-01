// test_project.cpp -- making and opening a project folder (scene/project.hpp): the own copy of each library, and the project file that records it.
// Bars: Test/Docs PO1-PO10 (section 3f of the kat-bars file), F2 slice b.
//
//   Project.TheFolderHashIsTheContentAndTheNamesNotThePlace      PO7: the same files in two places hash equal; a changed byte or a renamed file does not; CRLF folded, mtime ignored; the test recomputes the hash itself
//   Project.CreateProducesExactlyTheTree                         PO1: the project file, library/default (every file's sha256 equal to the source's) and four empty folders, nothing else; the origin; the installed library untouched
//   Project.TheProjectReadsOnlyItsOwnCopy                        PO2: the installed library renamed, changed or deleted: open_project answers the same
//   Project.AFaultAtAnyFileLeavesNothingBehind                   PO3, PO4: corrupt, truncate or fail the first, a middle and the last file and the project file's own write: refused naming the file, and the parent's listing (paths and bytes) is as it was
//   Project.ADestinationThatExistsIsOnlyUsedWhenEmpty            PO4: a non-empty destination is refused untouched; an empty one is used and left empty after a failure
//   Project.OpenRefusesByName                                    PO5: no such file, a missing library folder, a library whose own name differs from the project's entry, a scene that is listed and missing
//   Project.AddLibraryAppendsAndLeavesTheSourceAlone             PO6: appended last, the file's other lines unchanged, the source untouched, two libraries of one content have different ids
//   Project.AddLibraryRefusalsAndFaultsLeaveTheProjectAsItWas    PO4, PO6: a taken name (both folders named), a library that does not open with the others, and a fault at each place
//   Project.ARenamedCopyKeepsTheSourceAsItWas                    PO6: the rename rewrites the COPY's library.yaml name only; origin.hash is the hash of the copy right after the rename
//   Project.DiffersFromInstalledIsAHashComparison                PO7: origin.hash equals the copy's hash now when untouched, differs after one byte, equals after only the mtime or the line ends change
//   Project.AProjectIsPortableAndDeterministic                   PO8, PO9: nothing written holds an absolute path, a drive letter or the parent folder's name; a copied folder opens the same with a byte-equal file; two creates give byte-equal trees
//   Project.OneTextFileRuleServesTheLibraryAndTheProject         (c): is_text_file is case-folded and holds .gltf and .csv, shared with the entry hash; a folder with a .CSV and a .gltf hashes the same with CRLF
//   Project.ARenamedLibraryThatNamesItsOwnRootIsRefused          (d): a group file naming <root>:... cannot be renamed: refused naming the entry and the reference; without a rename it adds
//   Project.AFailedCopyRemovesTheParentsItMade                   (e): copy_library_folder into a missing parent chain removes the chain on failure, a listing check
//   Project.ACopyUnderADriveThatIsNotThereIsRefusedAndMakesNothing (e): a destination under a drive letter that does not exist is refused as io_error, promptly, nothing created (Windows; skipped when every letter is taken)
//   Project.NoLibraryIsNamedAfterADevice                         (a): add_library under the name nul/con/com1 is refused and the tree is as it was
//   Project.EveryRefusalNamesTheOperation                        PO10: each message starts with the operation and names the file or folder; none is schema_mismatch
#include <gtest/gtest.h>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <regex>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "scene/library_query.hpp"
#include "scene/library_set.hpp"
#include "scene/project.hpp"
#include "scene/project_file.hpp"
#include "unique_temp.hpp"
#include "world/sha256.hpp"

namespace {

namespace fs = std::filesystem;
namespace sc = spade::scene;
using spade::Code;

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

// every file and folder under `dir`: its path relative to it (forward slashes; a folder ends in '/') -> its bytes (a folder: empty)
std::map<std::string, std::string> listing(const fs::path& dir) {
    std::map<std::string, std::string> out;
    for (const auto& e : fs::recursive_directory_iterator(dir)) {
        const std::string rel = fs::relative(e.path(), dir).generic_string();
        if (e.is_directory()) {
            out[rel + "/"] = "";
        } else if (e.is_regular_file()) {
            out[rel] = read_bytes(e.path());
        }
    }
    return out;
}

bool contains(const std::string& text, const std::string& needle) { return text.find(needle) != std::string::npos; }

// The documented hash, recomputed here from the files (not by calling the library).
std::string expected_hash(const fs::path& dir) {
    std::map<std::string, std::string> files;
    for (const auto& e : fs::recursive_directory_iterator(dir)) {
        if (!e.is_regular_file()) continue;
        std::string bytes = read_bytes(e.path());
        const std::string ext = e.path().extension().string();
        std::string lower_ext = ext;
        for (char& c : lower_ext) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        if (lower_ext == ".yaml" || lower_ext == ".yml" || lower_ext == ".json" || lower_ext == ".gltf" || lower_ext == ".md" || lower_ext == ".txt" || lower_ext == ".csv") {
            std::string folded;
            for (std::size_t i = 0; i < bytes.size(); ++i) {
                if (bytes[i] == '\r' && i + 1 < bytes.size() && bytes[i + 1] == '\n') continue;
                folded.push_back(bytes[i]);
            }
            bytes = folded;
        }
        files[fs::relative(e.path(), dir).generic_string()] = spade::sha256_hex(bytes);
    }
    std::string manifest;
    for (const auto& [path, sha] : files) manifest += path + "\t" + sha + "\n";
    return "sha256:" + spade::sha256_hex(manifest);
}

// A fault: what to do to the file the hook is shown, and at which of the operation's files.
enum class Damage { corrupt, truncate, fail };
enum class Where { first, middle, last, project_file };

struct Fault {
    Damage damage;
    Where where;
};

const char* name_of(Damage d) { return d == Damage::corrupt ? "corrupt" : d == Damage::truncate ? "truncate" : "fail"; }
const char* name_of(Where w) { return w == Where::first ? "first" : w == Where::middle ? "middle" : w == Where::last ? "last" : "project file"; }

std::vector<Fault> every_fault() {
    std::vector<Fault> out;
    for (Damage d : {Damage::corrupt, Damage::truncate, Damage::fail}) {
        for (Where w : {Where::first, Where::middle, Where::last, Where::project_file}) out.push_back({d, w});
    }
    return out;
}

// The hook for `fault`; `hit` receives the leaf name of the file it damaged.
sc::WriteHook hook_for(const Fault& fault, std::string* hit) {
    return [fault, hit](const fs::path& written, std::size_t index, std::size_t count) -> spade::Result<void> {
        std::size_t target = 0;
        switch (fault.where) {
            case Where::first: target = 0; break;
            case Where::middle: target = count / 2; break;
            case Where::last: target = count - 1; break;
            case Where::project_file: target = count; break;
        }
        if (index != target) return {};
        *hit = written.filename().string();
        if (fault.damage == Damage::fail) return std::unexpected(spade::Error{Code::io_error, "injected write failure"});
        std::string bytes = read_bytes(written);
        if (bytes.empty()) return {};
        if (fault.damage == Damage::corrupt) {
            bytes[bytes.size() / 2] = static_cast<char>(bytes[bytes.size() / 2] ^ 0x01);
        } else {
            bytes.resize(bytes.size() / 2);
        }
        write_bytes(written, bytes);
        return {};
    };
}

}  // namespace

TEST(Project, TheFolderHashIsTheContentAndTheNamesNotThePlace) {
    const spade::test::TempDir temp("project_hash");
    fs::copy(fixture_root("default"), temp.path() / "a", fs::copy_options::recursive);
    fs::create_directories(temp.path() / "elsewhere");
    fs::copy(fixture_root("default"), temp.path() / "elsewhere" / "b", fs::copy_options::recursive);
    const auto a = sc::library_folder_hash(temp.path() / "a");
    const auto b = sc::library_folder_hash(temp.path() / "elsewhere" / "b");
    ASSERT_TRUE(a.has_value()) << a.error().context;
    ASSERT_TRUE(b.has_value());
    EXPECT_EQ(*a, *b);
    EXPECT_EQ(*a, expected_hash(temp.path() / "a")) << "the documented algorithm, recomputed independently";
    EXPECT_EQ(a->rfind("sha256:", 0), 0u);
    EXPECT_EQ(a->size(), 7u + 64u);

    // a changed byte
    const fs::path index = temp.path() / "a" / "library.yaml";
    std::string original;  // the file as LF (a checkout may have given it CRLF)
    for (const char c : read_bytes(index)) {
        if (c != '\r') original += c;
    }
    write_bytes(index, original);
    write_bytes(index, original + "#\n");
    EXPECT_NE(*sc::library_folder_hash(temp.path() / "a"), *b);
    // only the line ends change: the same hash (text files are CRLF-folded)
    std::string crlf;
    for (char c : original) {
        if (c == '\n') crlf += '\r';
        crlf += c;
    }
    write_bytes(index, crlf);
    EXPECT_EQ(*sc::library_folder_hash(temp.path() / "a"), *b) << "CRLF folds to LF";
    // only the modified time changes: the same hash
    fs::last_write_time(index, fs::last_write_time(index) + std::chrono::hours(5));
    EXPECT_EQ(*sc::library_folder_hash(temp.path() / "a"), *b) << "the modified time is not part of the hash";
    // a renamed file (same bytes)
    fs::rename(temp.path() / "elsewhere" / "b" / "library.yaml", temp.path() / "elsewhere" / "b" / "library2.yaml");
    EXPECT_NE(*sc::library_folder_hash(temp.path() / "elsewhere" / "b"), *b);

    const auto missing = sc::library_folder_hash(temp.path() / "nothing_here");
    ASSERT_FALSE(missing.has_value());
    EXPECT_EQ(missing.error().code, Code::io_error);
}

TEST(Project, CreateProducesExactlyTheTree) {
    const spade::test::TempDir temp("project_create");
    const fs::path installed = temp.path() / "installed";
    fs::copy(fixture_root("default"), installed, fs::copy_options::recursive);
    const std::map<std::string, std::string> before = listing(installed);
    const std::string hash_before = *sc::library_folder_hash(installed);

    const fs::path project = temp.path() / "race_day";
    const auto made = sc::create_project(project, "race_day", installed);
    ASSERT_TRUE(made.has_value()) << made.error().context;

    // the exact tree
    std::set<std::string> expected = {"race_day.spade-project.yaml", "library/", "library/default/", "scenes/", "worlds/", "meshes/", "exports/"};
    for (const auto& [path, bytes] : before) expected.insert("library/default/" + path);
    std::set<std::string> found;
    const std::map<std::string, std::string> tree = listing(project);
    for (const auto& [path, bytes] : tree) found.insert(path);
    EXPECT_EQ(found, expected);
    for (const char* empty : {"scenes/", "worlds/", "meshes/", "exports/"}) {
        EXPECT_EQ(fs::directory_iterator(project / empty), fs::directory_iterator()) << empty << " is empty";
    }
    // every copied file: its sha256 equals the source's
    for (const auto& [path, bytes] : before) {
        EXPECT_EQ(spade::sha256_hex(tree.at("library/default/" + path)), spade::sha256_hex(bytes)) << path;
    }
    // the installed library: untouched
    EXPECT_EQ(listing(installed), before);
    EXPECT_EQ(*sc::library_folder_hash(installed), hash_before);

    // the file
    const auto file = sc::load_project_file(project / "race_day.spade-project.yaml");
    ASSERT_TRUE(file.has_value()) << file.error().context;
    ASSERT_EQ(file->libraries.size(), 1u);
    EXPECT_EQ(file->libraries[0].name, "default");
    EXPECT_EQ(file->libraries[0].path, "library/default");
    EXPECT_FALSE(file->libraries[0].writable) << "the standard copy is read-only by default";
    ASSERT_TRUE(file->libraries[0].origin.has_value());
    EXPECT_EQ(file->libraries[0].origin->name, "default");
    EXPECT_EQ(file->libraries[0].origin->version, 3u);
    EXPECT_EQ(file->libraries[0].origin->hash, expected_hash(project / "library" / "default")) << "recomputed independently from the copied files";
    EXPECT_EQ(file->libraries[0].origin->hash, expected_hash(installed));
    EXPECT_TRUE(file->scenes.empty());
    EXPECT_TRUE(file->default_scene.empty());
    EXPECT_EQ(read_bytes(project / "race_day.spade-project.yaml"), sc::project_to_yaml(*made).value()) << "the file on disk is the canonical text";
}

TEST(Project, TheProjectReadsOnlyItsOwnCopy) {
    const spade::test::TempDir temp("project_own");
    const fs::path installed = temp.path() / "installed";
    fs::copy(fixture_root("default"), installed, fs::copy_options::recursive);
    const fs::path project = temp.path() / "race_day";
    ASSERT_TRUE(sc::create_project(project, "race_day", installed).has_value());
    const fs::path file = project / "race_day.spade-project.yaml";

    const auto first = sc::open_project(file);
    ASSERT_TRUE(first.has_value()) << first.error().context;
    ASSERT_EQ(first->set.roots.size(), 1u);
    EXPECT_EQ(first->set.roots[0].name, "default");
    EXPECT_FALSE(first->set.roots[0].writable);
    ASSERT_GT(first->set.entries.size(), 0u);
    for (const sc::SetEntry& entry : first->set.entries) {
        if (entry.file.empty()) continue;  // a drone that is only a parts map has no file
        EXPECT_EQ(entry.file.generic_string().rfind((project / "library" / "default").generic_string(), 0), 0u) << entry.id << " is read from " << entry.file.generic_string();
    }

    // a later change to the installed library changes nothing, and neither does its being gone
    write_bytes(installed / "library.yaml", read_bytes(installed / "library.yaml") + "# changed later\n");
    fs::rename(installed, temp.path() / "installed_elsewhere");
    const auto again = sc::open_project(file);
    ASSERT_TRUE(again.has_value()) << again.error().context;
    ASSERT_EQ(again->set.entries.size(), first->set.entries.size());
    for (std::size_t i = 0; i < again->set.entries.size(); ++i) {
        EXPECT_EQ(again->set.entries[i].id, first->set.entries[i].id);
        EXPECT_EQ(again->set.entries[i].file, first->set.entries[i].file);
    }
    fs::remove_all(temp.path() / "installed_elsewhere");
    EXPECT_TRUE(sc::open_project(file).has_value()) << "the installed library deleted";
}

TEST(Project, AFaultAtAnyFileLeavesNothingBehind) {
    const spade::test::TempDir temp("project_fault");
    const fs::path installed = temp.path() / "installed";
    fs::copy(fixture_root("default"), installed, fs::copy_options::recursive);
    const std::map<std::string, std::string> parent_before = listing(temp.path());

    for (const Fault& fault : every_fault()) {
        std::string hit;
        const auto result = sc::create_project(temp.path() / "race_day", "race_day", installed, hook_for(fault, &hit));
        const std::string what = std::string(name_of(fault.damage)) + " at the " + name_of(fault.where);
        ASSERT_FALSE(result.has_value()) << what << ": accepted";
        ASSERT_FALSE(hit.empty()) << what << ": the hook never reached its file";
        EXPECT_TRUE(contains(result.error().context, "create_project")) << what << ": " << result.error().context;
        EXPECT_TRUE(contains(result.error().context, hit)) << what << ": the refusal names " << hit << ": " << result.error().context;
        if (fault.damage == Damage::fail) {
            EXPECT_TRUE(contains(result.error().context, "injected write failure")) << what << ": the cause is named: " << result.error().context;
        }
        EXPECT_NE(result.error().code, Code::schema_mismatch);
        EXPECT_EQ(listing(temp.path()), parent_before) << what << ": the parent's listing (paths and bytes) is as it was";
    }
    // and the same run without a fault succeeds, so the faults were what failed
    EXPECT_TRUE(sc::create_project(temp.path() / "race_day", "race_day", installed).has_value());
}

TEST(Project, ADestinationThatExistsIsOnlyUsedWhenEmpty) {
    const spade::test::TempDir temp("project_dest");
    // not empty: refused by name, nothing touched
    const fs::path busy = temp.path() / "busy";
    write_bytes(busy / "keep.txt", "mine");
    const std::map<std::string, std::string> before = listing(temp.path());
    const auto into_busy = sc::create_project(busy, "p", fixture_root("default"));
    ASSERT_FALSE(into_busy.has_value());
    EXPECT_TRUE(contains(into_busy.error().context, "busy")) << into_busy.error().context;
    EXPECT_EQ(listing(temp.path()), before);
    const auto copy_into_busy = sc::copy_library_folder(fixture_root("default"), busy);
    ASSERT_FALSE(copy_into_busy.has_value());
    EXPECT_EQ(listing(temp.path()), before);

    // a parent that does not exist: refused by name
    const auto no_parent = sc::create_project(temp.path() / "no_such_parent" / "p", "p", fixture_root("default"));
    ASSERT_FALSE(no_parent.has_value());
    EXPECT_TRUE(contains(no_parent.error().context, "no_such_parent")) << no_parent.error().context;
    EXPECT_FALSE(fs::exists(temp.path() / "no_such_parent"));

    // an empty folder: used, and after a failure left as it was, empty
    const fs::path empty = temp.path() / "empty";
    fs::create_directories(empty);
    std::string hit;
    const auto failed = sc::create_project(empty, "p", fixture_root("default"), hook_for({Damage::fail, Where::middle}, &hit));
    ASSERT_FALSE(failed.has_value());
    ASSERT_TRUE(fs::exists(empty)) << "the empty folder was there before the call";
    EXPECT_EQ(fs::directory_iterator(empty), fs::directory_iterator()) << "and it is empty again";
    EXPECT_TRUE(sc::create_project(empty, "p", fixture_root("default")).has_value());
    EXPECT_TRUE(fs::exists(empty / "p.spade-project.yaml"));

    // bad names and sources leave no trace
    const fs::path named = temp.path() / "named";
    const auto bad_name = sc::create_project(named, "a/b", fixture_root("default"));
    ASSERT_FALSE(bad_name.has_value());
    EXPECT_TRUE(contains(bad_name.error().context, "project.name")) << bad_name.error().context;
    EXPECT_FALSE(fs::exists(named));
    const fs::path none = temp.path() / "none";
    const auto no_library = sc::create_project(none, "p", temp.path() / "not_a_library");
    ASSERT_FALSE(no_library.has_value());
    EXPECT_TRUE(contains(no_library.error().context, "not_a_library")) << no_library.error().context;
    EXPECT_FALSE(fs::exists(none));
}

TEST(Project, OpenRefusesByName) {
    const spade::test::TempDir temp("project_open_refuse");
    const fs::path project = temp.path() / "race_day";
    ASSERT_TRUE(sc::create_project(project, "race_day", fixture_root("default")).has_value());
    const fs::path file = project / "race_day.spade-project.yaml";

    const auto nothing = sc::open_project(temp.path() / "nothing.spade-project.yaml");
    ASSERT_FALSE(nothing.has_value());
    EXPECT_EQ(nothing.error().code, Code::io_error);
    EXPECT_TRUE(contains(nothing.error().context, "nothing.spade-project.yaml"));
    EXPECT_TRUE(contains(nothing.error().context, "open_project"));

    // a scene that is listed and missing is refused, naming it (pinned: a refusal, not a warning)
    sc::ProjectFile listed = sc::load_project_file(file).value();
    listed.scenes = {"scenes/lap.scene.yaml"};
    listed.default_scene = "scenes/lap.scene.yaml";
    write_bytes(file, sc::project_to_yaml(listed).value());
    const auto no_scene = sc::open_project(file);
    ASSERT_FALSE(no_scene.has_value());
    EXPECT_TRUE(contains(no_scene.error().context, "scenes/lap.scene.yaml")) << no_scene.error().context;
    write_bytes(project / "scenes" / "lap.scene.yaml", "placeholder");
    const auto with_scene = sc::open_project(file);
    ASSERT_TRUE(with_scene.has_value()) << with_scene.error().context;
    EXPECT_EQ(with_scene->file.default_scene, "scenes/lap.scene.yaml") << "the scene to open is returned";

    // a library whose own name differs from the project's entry
    const std::string library_yaml = read_bytes(project / "library" / "default" / "library.yaml");
    std::string renamed = library_yaml;
    const std::size_t at = renamed.find("name: default");
    ASSERT_NE(at, std::string::npos);
    renamed.replace(at, std::string("name: default").size(), "name: other");
    write_bytes(project / "library" / "default" / "library.yaml", renamed);
    const auto mismatch = sc::open_project(file);
    ASSERT_FALSE(mismatch.has_value());
    EXPECT_TRUE(contains(mismatch.error().context, "root_name_mismatch")) << mismatch.error().context;
    EXPECT_TRUE(contains(mismatch.error().context, "library/default")) << "the folder is named: " << mismatch.error().context;
    write_bytes(project / "library" / "default" / "library.yaml", library_yaml);

    // a library folder that is gone: which one
    fs::rename(project / "library" / "default", project / "library" / "moved_away");
    const auto gone = sc::open_project(file);
    ASSERT_FALSE(gone.has_value());
    EXPECT_TRUE(contains(gone.error().context, "library/default")) << gone.error().context;
}

TEST(Project, AddLibraryAppendsAndLeavesTheSourceAlone) {
    const spade::test::TempDir temp("project_add");
    const fs::path project = temp.path() / "race_day";
    ASSERT_TRUE(sc::create_project(project, "race_day", fixture_root("default")).has_value());
    const fs::path file = project / "race_day.spade-project.yaml";
    const std::string file_before = read_bytes(file);
    const fs::path source = temp.path() / "kat_source";
    fs::copy(fixture_root("kat"), source, fs::copy_options::recursive);
    const std::map<std::string, std::string> source_before = listing(source);
    const std::string source_hash = *sc::library_folder_hash(source);

    const auto added = sc::add_library(file, source);
    ASSERT_TRUE(added.has_value()) << added.error().context;
    ASSERT_EQ(added->libraries.size(), 2u);
    EXPECT_EQ(added->libraries[0].name, "default") << "display order: appended at the end";
    EXPECT_EQ(added->libraries[1].name, "kat");
    EXPECT_EQ(added->libraries[1].path, "library/kat");
    ASSERT_TRUE(added->libraries[1].origin.has_value());
    EXPECT_EQ(added->libraries[1].origin->name, "kat");
    EXPECT_EQ(added->libraries[1].origin->hash, source_hash);
    EXPECT_EQ(listing(project / "library" / "kat"), source_before);
    EXPECT_EQ(listing(source), source_before) << "the source is untouched";
    EXPECT_EQ(*sc::library_folder_hash(source), source_hash);

    // the file's other bytes are unchanged: its lines are the old lines with exactly one inserted
    const std::string file_after = read_bytes(file);
    EXPECT_EQ(file_after, sc::project_to_yaml(*added).value());
    std::vector<std::string> old_lines, new_lines;
    for (std::istringstream in(file_before); !in.eof();) { std::string l; std::getline(in, l); old_lines.push_back(l); }
    for (std::istringstream in(file_after); !in.eof();) { std::string l; std::getline(in, l); new_lines.push_back(l); }
    ASSERT_EQ(new_lines.size(), old_lines.size() + 1);
    std::size_t extra = new_lines.size();
    for (std::size_t i = 0, j = 0; i < new_lines.size(); ++i) {
        if (j < old_lines.size() && new_lines[i] == old_lines[j]) {
            ++j;
        } else {
            extra = i;
        }
    }
    ASSERT_LT(extra, new_lines.size());
    EXPECT_TRUE(contains(new_lines[extra], "\"kat\"")) << "the one added line is the kat entry: " << new_lines[extra];

    const auto opened = sc::open_project(file);
    ASSERT_TRUE(opened.has_value()) << opened.error().context;
    ASSERT_EQ(opened->set.roots.size(), 2u);
    EXPECT_EQ(opened->set.roots[1].name, "kat");
    EXPECT_EQ(opened->set.roots[1].depends, (std::vector<std::string>{"default"}));

    // the same content added under another name: its ids are different ids
    const auto second = sc::add_library(file, fixture_root("default"), "mine");
    ASSERT_TRUE(second.has_value()) << second.error().context;
    const auto both = sc::open_project(file);
    ASSERT_TRUE(both.has_value()) << both.error().context;
    std::set<std::string> default_ids, mine_ids;
    for (const sc::SetEntry& e : both->set.entries) {
        if (e.root == "default") default_ids.insert(e.local_id);
        if (e.root == "mine") mine_ids.insert(e.local_id);
    }
    ASSERT_FALSE(default_ids.empty());
    EXPECT_EQ(default_ids, mine_ids);
    for (const sc::SetEntry& e : both->set.entries) {
        if (e.root == "mine") {
            EXPECT_EQ(e.id, "mine:" + e.local_id);
        }
    }
}

TEST(Project, AddLibraryRefusalsAndFaultsLeaveTheProjectAsItWas) {
    const spade::test::TempDir temp("project_add_refuse");
    const fs::path project = temp.path() / "race_day";
    ASSERT_TRUE(sc::create_project(project, "race_day", fixture_root("default")).has_value());
    const fs::path file = project / "race_day.spade-project.yaml";
    const std::map<std::string, std::string> tree_before = listing(temp.path());

    // a name that is taken: the message names both folders
    const auto taken = sc::add_library(file, fixture_root("default"));
    ASSERT_FALSE(taken.has_value());
    EXPECT_TRUE(contains(taken.error().context, "add_library")) << taken.error().context;
    EXPECT_TRUE(contains(taken.error().context, "library/default")) << taken.error().context;
    EXPECT_TRUE(contains(taken.error().context, fixture_root("default").generic_string())) << "the source folder is named too: " << taken.error().context;
    EXPECT_EQ(listing(temp.path()), tree_before);
    // a rename onto a taken name is refused the same way
    const auto taken_by_rename = sc::add_library(file, fixture_root("groups"), "default");
    ASSERT_FALSE(taken_by_rename.has_value());
    EXPECT_EQ(listing(temp.path()), tree_before);
    // a rename that is not a root name
    const auto bad_rename = sc::add_library(file, fixture_root("groups"), "Not A Name");
    ASSERT_FALSE(bad_rename.has_value());
    EXPECT_EQ(listing(temp.path()), tree_before);

    // a library that needs a root the project does not have: kat depends on default, so a project of `groups` alone cannot take it
    ASSERT_TRUE(sc::create_project(temp.path() / "other", "other", fixture_root("groups")).has_value());
    const std::map<std::string, std::string> all_before = listing(temp.path());
    const auto lonely = sc::add_library(temp.path() / "other" / "other.spade-project.yaml", fixture_root("kat"));
    ASSERT_FALSE(lonely.has_value());
    EXPECT_TRUE(contains(lonely.error().context, "dependency_missing")) << lonely.error().context;
    EXPECT_EQ(listing(temp.path()), all_before) << "the copy was removed and the file not rewritten";

    // a fault at the first, a middle and the last file and at the project file's own write
    for (const Fault& fault : every_fault()) {
        std::string hit;
        const auto result = sc::add_library(file, fixture_root("groups"), {}, hook_for(fault, &hit));
        const std::string what = std::string(name_of(fault.damage)) + " at the " + name_of(fault.where);
        ASSERT_FALSE(result.has_value()) << what << ": accepted";
        ASSERT_FALSE(hit.empty()) << what;
        EXPECT_TRUE(contains(result.error().context, "add_library")) << what << ": " << result.error().context;
        EXPECT_TRUE(contains(result.error().context, hit)) << what << ": " << result.error().context;
        EXPECT_EQ(listing(temp.path()), all_before) << what << ": project file bytes and the tree are as they were";
    }
}

TEST(Project, ARenamedCopyKeepsTheSourceAsItWas) {
    const spade::test::TempDir temp("project_rename");
    const fs::path project = temp.path() / "race_day";
    ASSERT_TRUE(sc::create_project(project, "race_day", fixture_root("default")).has_value());
    const fs::path file = project / "race_day.spade-project.yaml";
    const fs::path source = temp.path() / "groups_source";
    fs::copy(fixture_root("groups"), source, fs::copy_options::recursive);
    const std::map<std::string, std::string> source_before = listing(source);

    const auto added = sc::add_library(file, source, "mygroups");
    ASSERT_TRUE(added.has_value()) << added.error().context;
    EXPECT_EQ(listing(source), source_before) << "the source library.yaml is never rewritten";
    const fs::path copy = project / "library" / "mygroups";
    EXPECT_EQ(added->libraries[1].name, "mygroups");
    EXPECT_EQ(added->libraries[1].path, "library/mygroups");
    // only library.yaml differs, and only in its name
    const std::map<std::string, std::string> copied = listing(copy);
    ASSERT_EQ(copied.size(), source_before.size());
    for (const auto& [path, bytes] : source_before) {
        if (path == "library.yaml") {
            EXPECT_NE(copied.at(path), bytes);
            EXPECT_TRUE(contains(copied.at(path), "name: mygroups")) << copied.at(path);
            std::string back = copied.at(path);
            const std::size_t at = back.find("name: mygroups");
            back.replace(at, std::string("name: mygroups").size(), "name: groups");
            EXPECT_EQ(back, bytes) << "nothing else in library.yaml changed";
        } else if (path.back() != '/') {
            EXPECT_EQ(copied.at(path), bytes) << path;
        }
    }
    // the origin: the source's own name and version; the hash of the copy as it stands right after the rename
    ASSERT_TRUE(added->libraries[1].origin.has_value());
    EXPECT_EQ(added->libraries[1].origin->name, "groups");
    EXPECT_EQ(added->libraries[1].origin->hash, expected_hash(copy));
    EXPECT_NE(added->libraries[1].origin->hash, expected_hash(source)) << "the rename changed one file, so the hash is the copy's, not the source's";
    const auto opened = sc::open_project(file);
    ASSERT_TRUE(opened.has_value()) << opened.error().context;
    EXPECT_EQ(opened->set.roots[1].name, "mygroups");
}

TEST(Project, DiffersFromInstalledIsAHashComparison) {
    const spade::test::TempDir temp("project_differs");
    const fs::path project = temp.path() / "race_day";
    ASSERT_TRUE(sc::create_project(project, "race_day", fixture_root("default")).has_value());
    const sc::ProjectFile file = sc::load_project_file(project / "race_day.spade-project.yaml").value();
    const std::string origin = file.libraries[0].origin->hash;
    const fs::path copy = project / "library" / "default";

    EXPECT_EQ(*sc::library_folder_hash(copy), origin) << "an untouched copy";
    const fs::path index = copy / "library.yaml";
    std::string original;  // the file as LF (a checkout may have given it CRLF; the hash folds it either way)
    for (const char c : read_bytes(index)) {
        if (c != '\r') original += c;
    }
    write_bytes(index, original);
    fs::last_write_time(index, fs::last_write_time(index) + std::chrono::hours(3));
    EXPECT_EQ(*sc::library_folder_hash(copy), origin) << "only the modified time changed";
    std::string crlf;
    for (char c : original) {
        if (c == '\n') crlf += '\r';
        crlf += c;
    }
    write_bytes(index, crlf);
    EXPECT_EQ(*sc::library_folder_hash(copy), origin) << "only the line ends changed";
    write_bytes(index, original);
    std::string changed = original;
    changed[changed.size() / 2] = static_cast<char>(changed[changed.size() / 2] ^ 0x01);
    write_bytes(index, changed);
    EXPECT_NE(*sc::library_folder_hash(copy), origin) << "one byte of one file";
}

TEST(Project, AProjectIsPortableAndDeterministic) {
    const spade::test::TempDir temp("project_portable");
    const fs::path first = temp.path() / "one" / "race_day";
    const fs::path second = temp.path() / "two" / "race_day";
    fs::create_directories(first.parent_path());
    fs::create_directories(second.parent_path());
    ASSERT_TRUE(sc::create_project(first, "race_day", fixture_root("default")).has_value());
    ASSERT_TRUE(sc::add_library(first / "race_day.spade-project.yaml", fixture_root("kat")).has_value());
    ASSERT_TRUE(sc::create_project(second, "race_day", fixture_root("default")).has_value());
    ASSERT_TRUE(sc::add_library(second / "race_day.spade-project.yaml", fixture_root("kat")).has_value());

    // PO9: two runs, byte-equal trees (the project file included)
    EXPECT_EQ(listing(first), listing(second));

    // PO8: nothing written holds an absolute path, a drive letter or the parent folder's name
    const std::string parent_name = first.parent_path().filename().string();
    const std::string temp_name = temp.path().generic_string();
    static const std::regex drive(R"([A-Za-z]:[\\/])");
    for (const auto& [path, bytes] : listing(first)) {
        EXPECT_FALSE(contains(bytes, temp_name)) << path << " holds the temp folder's path";
        EXPECT_FALSE(contains(bytes, temp.path().filename().string())) << path << " holds the parent's name";
        EXPECT_FALSE(std::regex_search(bytes, drive)) << path << " holds a drive letter";
        EXPECT_FALSE(contains(bytes, parent_name + "/")) << path;
    }

    // a copy of the whole folder (as unzipping would give) opens the same and holds the same hashes
    const fs::path unzipped = temp.path() / "unzipped" / "renamed_folder";
    fs::create_directories(unzipped.parent_path());
    fs::copy(first, unzipped, fs::copy_options::recursive);
    EXPECT_EQ(read_bytes(unzipped / "race_day.spade-project.yaml"), read_bytes(first / "race_day.spade-project.yaml"));
    const auto a = sc::open_project(first / "race_day.spade-project.yaml");
    const auto b = sc::open_project(unzipped / "race_day.spade-project.yaml");
    ASSERT_TRUE(a.has_value() && b.has_value());
    ASSERT_EQ(a->set.entries.size(), b->set.entries.size());
    for (std::size_t i = 0; i < a->set.entries.size(); ++i) EXPECT_EQ(a->set.entries[i].id, b->set.entries[i].id);
    for (const sc::ProjectLibrary& lib : b->file.libraries) {
        ASSERT_TRUE(lib.origin.has_value());
        EXPECT_EQ(*sc::library_folder_hash(unzipped / lib.path), lib.origin->hash) << lib.name;
    }
}

TEST(Project, EveryRefusalNamesTheOperation) {
    const spade::test::TempDir temp("project_words");
    const fs::path project = temp.path() / "race_day";
    ASSERT_TRUE(sc::create_project(project, "race_day", fixture_root("default")).has_value());
    const fs::path file = project / "race_day.spade-project.yaml";
    const auto check = [](const spade::Error& error, const char* op, const std::string& named) {
        EXPECT_EQ(error.context.rfind(op, 0), 0u) << "the message starts with the operation: " << error.context;
        EXPECT_TRUE(contains(error.context, named)) << error.context << " must name " << named;
        EXPECT_NE(error.code, Code::schema_mismatch);
    };
    const auto bad_name = sc::create_project(temp.path() / "x", "a/b", fixture_root("default"));
    ASSERT_FALSE(bad_name.has_value());
    check(bad_name.error(), "create_project", "project.name");
    const auto not_a_library = sc::create_project(temp.path() / "y", "y", temp.path() / "nope");
    ASSERT_FALSE(not_a_library.has_value());
    check(not_a_library.error(), "create_project", "nope");
    const auto missing = sc::open_project(temp.path() / "missing.spade-project.yaml");
    ASSERT_FALSE(missing.has_value());
    check(missing.error(), "open_project", "missing.spade-project.yaml");
    const auto taken = sc::add_library(file, fixture_root("default"));
    ASSERT_FALSE(taken.has_value());
    check(taken.error(), "add_library", "library/default");
    const auto no_project = sc::add_library(temp.path() / "none.spade-project.yaml", fixture_root("groups"));
    ASSERT_FALSE(no_project.has_value());
    check(no_project.error(), "add_library", "none.spade-project.yaml");
    const auto copy_failed = sc::copy_library_folder(temp.path() / "nope", temp.path() / "dest");
    ASSERT_FALSE(copy_failed.has_value());
    check(copy_failed.error(), "copy_library_folder", "nope");
}

TEST(Project, OneTextFileRuleServesTheLibraryAndTheProject) {
    // (c) the one function the library's entry hash and the project's folder hash share
    for (const char* text : {"a.yaml", "a.YML", "a.json", "a.gltf", "a.GLTF", "a.md", "a.txt", "a.CSV", "dir/b.Csv"}) EXPECT_TRUE(sc::is_text_file(text)) << text;
    for (const char* binary : {"a.png", "a.glb", "a.spmesh", "a", "a.yaml.bak", "csv"}) EXPECT_FALSE(sc::is_text_file(binary)) << binary;
    EXPECT_EQ(sc::fold_crlf("a\r\nb\rc\r\r\nd"), "a\nb\rc\r\nd") << "CR LF pairs read as LF; a lone CR stays";

    const spade::test::TempDir temp("project_text_rule");
    fs::copy(fixture_root("default"), temp.path() / "lf", fs::copy_options::recursive);
    fs::copy(fixture_root("default"), temp.path() / "crlf", fs::copy_options::recursive);
    write_bytes(temp.path() / "lf" / "data" / "table.CSV", "a,b\n1,2\n");
    write_bytes(temp.path() / "crlf" / "data" / "table.CSV", "a,b\r\n1,2\r\n");
    write_bytes(temp.path() / "lf" / "model.gltf", "{\n}\n");
    write_bytes(temp.path() / "crlf" / "model.gltf", "{\r\n}\r\n");
    EXPECT_EQ(*sc::library_folder_hash(temp.path() / "lf"), *sc::library_folder_hash(temp.path() / "crlf"));
    EXPECT_EQ(*sc::library_folder_hash(temp.path() / "lf"), expected_hash(temp.path() / "lf"));
    // a binary file is hashed as it is
    write_bytes(temp.path() / "lf" / "b.bin", "x\r\ny");
    write_bytes(temp.path() / "crlf" / "b.bin", "x\ny");
    EXPECT_NE(*sc::library_folder_hash(temp.path() / "lf"), *sc::library_folder_hash(temp.path() / "crlf"));
}

TEST(Project, ARenamedLibraryThatNamesItsOwnRootIsRefused) {
    // (d) spec 2.4: a rename must leave the libraries opening together, and a group file that names <root>:... would no longer resolve
    const spade::test::TempDir temp("project_selfref");
    const fs::path project = temp.path() / "race_day";
    ASSERT_TRUE(sc::create_project(project, "race_day", fixture_root("default")).has_value());
    const fs::path file = project / "race_day.spade-project.yaml";
    const std::map<std::string, std::string> before = listing(temp.path());

    const auto renamed = sc::add_library(file, fixture_root("selfref"), "mine");
    ASSERT_FALSE(renamed.has_value());
    EXPECT_TRUE(contains(renamed.error().context, "add_library")) << renamed.error().context;
    EXPECT_TRUE(contains(renamed.error().context, "selfref:object.gate")) << "the reference is named: " << renamed.error().context;
    EXPECT_TRUE(contains(renamed.error().context, "pair.group.yaml")) << "the entry's file is named: " << renamed.error().context;
    EXPECT_TRUE(contains(renamed.error().context, "group.pair")) << "the entry is named: " << renamed.error().context;
    EXPECT_EQ(listing(temp.path()), before) << "nothing was left behind";

    // under its own name it adds, and the group's references still resolve to its own root
    const auto kept = sc::add_library(file, fixture_root("selfref"));
    ASSERT_TRUE(kept.has_value()) << kept.error().context;
    EXPECT_EQ(kept->libraries.back().name, "selfref");
}

TEST(Project, AFailedCopyRemovesTheParentsItMade) {
    // (e) the destination's missing parents are made by the copy, so a failed copy takes them away again
    const spade::test::TempDir temp("project_parents");
    const std::map<std::string, std::string> before = listing(temp.path());
    std::string hit;
    const auto failed = sc::copy_library_folder(fixture_root("default"), temp.path() / "a" / "b" / "c" / "dest", hook_for({Damage::fail, Where::last}, &hit));
    ASSERT_FALSE(failed.has_value());
    ASSERT_FALSE(hit.empty());
    EXPECT_EQ(listing(temp.path()), before) << "no a/, a/b/ or a/b/c/ left";
    // an existing parent stays
    fs::create_directories(temp.path() / "keep");
    const std::map<std::string, std::string> with_keep = listing(temp.path());
    EXPECT_FALSE(sc::copy_library_folder(fixture_root("default"), temp.path() / "keep" / "x" / "dest", hook_for({Damage::corrupt, Where::middle}, &hit)).has_value());
    EXPECT_EQ(listing(temp.path()), with_keep);
    // and the call that succeeds keeps what it made
    EXPECT_TRUE(sc::copy_library_folder(fixture_root("default"), temp.path() / "a" / "b" / "dest").has_value());
    EXPECT_TRUE(fs::exists(temp.path() / "a" / "b" / "dest" / "library.yaml"));
}

TEST(Project, ACopyUnderADriveThatIsNotThereIsRefusedAndMakesNothing) {
    // (e) the climb to the first folder that exists must end at a root that does not: a missing drive is refused, not looped on forever
#ifdef _WIN32
    char missing = 0;
    for (char letter = 'Z'; letter >= 'D'; --letter) {
        std::error_code ec;
        if (!fs::exists(fs::path(std::string(1, letter) + ":\\"), ec) && !ec) {
            missing = letter;
            break;
        }
    }
    if (missing == 0) GTEST_SKIP() << "every drive letter from D to Z is in use on this box";
    const fs::path dest = fs::path(std::string(1, missing) + ":\\spade_project_test\\lib\\dest");
    const auto refused = sc::copy_library_folder(fixture_root("default"), dest);
    ASSERT_FALSE(refused.has_value()) << "a destination on the missing drive " << missing << ": was accepted";
    EXPECT_EQ(refused.error().code, spade::Code::io_error) << refused.error().context;
    EXPECT_TRUE(contains(refused.error().context, std::string(1, missing) + ":")) << "the drive is named: " << refused.error().context;
    std::error_code ec;
    EXPECT_FALSE(fs::exists(fs::path(std::string(1, missing) + ":\\spade_project_test"), ec)) << "nothing was created";
#else
    GTEST_SKIP() << "drive letters are Windows'";
#endif
}

TEST(Project, NoLibraryIsNamedAfterADevice) {
    // (a) add_library would create library/nul, a Windows device
    const spade::test::TempDir temp("project_device");
    const fs::path project = temp.path() / "race_day";
    ASSERT_TRUE(sc::create_project(project, "race_day", fixture_root("default")).has_value());
    const std::map<std::string, std::string> before = listing(temp.path());
    for (const char* bad : {"nul", "con", "com1", "lpt1", "aux", "prn"}) {
        const auto added = sc::add_library(project / "race_day.spade-project.yaml", fixture_root("quad"), bad);
        ASSERT_FALSE(added.has_value()) << bad;
        EXPECT_TRUE(contains(added.error().context, bad)) << added.error().context;
        EXPECT_EQ(listing(temp.path()), before) << bad;
    }
}
