// test_library_group.cpp -- the `group` kind of the library set, and a group's members resolved against it (scene/library_group.hpp). A1 of the builder
// spec. Roots: the shipped `default` (assets/library), `tracks` (tests/data/library_group/tracks, depends on default, one group entry) and `extra` (an
// unrelated root with one object).
//
//   LibraryGroup.AGroupEntryOpensListsAndFindsAsKindGroup                 the id's first segment `group`, the extension .group.yaml; list filters on it
//   LibraryGroup.AnEntryWhoseFileIsNotAGroupFileIsABadIndex               id group.* with a .object.yaml file: the kind and the extension disagree
//   LibraryGroup.ValidateTextAsGroupAnswersTheLoadersIssue                valid text is valid; a bad one carries the loader's code, message and line
//   LibraryGroup.AGroupEntryResolvesToItsObjectsInMemberOrder             pair -> the gate then the pole, as the object files the library holds
//   LibraryGroup.EachUnplaceableMemberIsRefusedByItsPath                  unknown id, not an object, root not loaded, foreign root: code and field
#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

#include "scene/group_file.hpp"
#include "scene/library_group.hpp"
#include "scene/library_query.hpp"
#include "scene/library_set.hpp"
#include "scene/library_validate.hpp"

namespace {

namespace fs = std::filesystem;
namespace sc = spade::scene;

fs::path repo(const char* relative) { return fs::path(SPADE_REPO_DIR) / relative; }

sc::LibraryResult<sc::LibrarySet> open_set(bool with_tracks = true) {
    std::vector<sc::LibraryRootSpec> roots;
    sc::LibraryRootSpec def;
    def.name = "default";
    def.path = repo("assets/library");
    roots.push_back(def);
    sc::LibraryRootSpec extra;
    extra.name = "extra";
    extra.path = repo("tests/data/library_group/extra");
    roots.push_back(extra);
    if (with_tracks) {
        sc::LibraryRootSpec tracks;
        tracks.name = "tracks";
        tracks.path = repo("tests/data/library_group/tracks");
        roots.push_back(tracks);
    }
    return sc::open_libraries(roots);
}

std::string slurp(const fs::path& p) {
    std::ifstream in(p, std::ios::binary);
    std::ostringstream out;
    out << in.rdbuf();
    return out.str();
}

}  // namespace

TEST(LibraryGroup, AGroupEntryOpensListsAndFindsAsKindGroup) {
    const auto set = open_set();
    ASSERT_TRUE(set.has_value()) << set.error().message << " " << (set.error().issues.empty() ? "" : set.error().issues[0].message);

    sc::ListFilter filter;
    filter.kind = "group";
    filter.roots = {"tracks"};  // the default root ships groups of its own (A3)
    const auto page = sc::list_entries(*set, filter);
    ASSERT_TRUE(page.has_value()) << page.error().message;
    ASSERT_EQ(page->rows.size(), 1u);
    EXPECT_EQ(page->rows[0].entry->id, "tracks:group.pair");
    EXPECT_EQ(page->rows[0].entry->kind, "group");

    const auto found = sc::find_entry(*set, "tracks:group.pair", {});
    ASSERT_TRUE(found.has_value()) << found.error().message;
    EXPECT_EQ(found->entry->kind, "group");
    EXPECT_EQ(found->entry->local_id, "group.pair");
}

TEST(LibraryGroup, AnEntryWhoseFileIsNotAGroupFileIsABadIndex) {
    std::vector<sc::LibraryRootSpec> roots;
    sc::LibraryRootSpec bad;
    bad.name = "wrong_ext";
    bad.path = repo("tests/data/library_group/wrong_ext");
    roots.push_back(bad);
    const auto set = sc::open_libraries(roots);
    ASSERT_FALSE(set.has_value());
    EXPECT_EQ(set.error().code, "open_failed");
    ASSERT_FALSE(set.error().issues.empty());
    EXPECT_EQ(set.error().issues[0].code, "bad_index");
    EXPECT_EQ(set.error().issues[0].field.find("entries[0]"), 0u) << set.error().issues[0].field;
}

TEST(LibraryGroup, TheReverseKindAndExtensionCaseIsABadIndexToo) {
    std::vector<sc::LibraryRootSpec> roots;
    sc::LibraryRootSpec bad;
    bad.name = "wrong_ext_object";
    bad.path = repo("tests/data/library_group/wrong_ext_object");
    roots.push_back(bad);
    const auto set = sc::open_libraries(roots);
    ASSERT_FALSE(set.has_value()) << "an object.* id with a .group.yaml file was opened";
    ASSERT_FALSE(set.error().issues.empty());
    EXPECT_EQ(set.error().issues[0].code, "bad_index");
}

TEST(LibraryGroup, ValidateTextAsGroupAnswersTheLoadersIssue) {
    sc::ValidateOptions options;
    options.as = "group";
    const auto good = sc::validate_text(slurp(repo("tests/data/library_group/tracks/pair.group.yaml")), options);
    ASSERT_TRUE(good.has_value()) << good.error().message;
    EXPECT_TRUE(good->valid);

    std::string text = slurp(repo("tests/data/library_group/tracks/pair.group.yaml"));
    const std::size_t at = text.find("\"right\"");
    ASSERT_NE(at, std::string::npos);
    text.replace(at, 7, "\"left\"");
    const auto bad = sc::validate_text(text, options);
    ASSERT_TRUE(bad.has_value()) << bad.error().message;
    EXPECT_FALSE(bad->valid);
    ASSERT_EQ(bad->issues.size(), 1u);
    EXPECT_EQ(bad->issues[0].code, "invalid_argument");
    EXPECT_NE(bad->issues[0].message.find("group.members[1].name"), std::string::npos) << bad->issues[0].message;
}

TEST(LibraryGroup, AGroupEntryResolvesToItsObjectsInMemberOrder) {
    const auto set = open_set();
    ASSERT_TRUE(set.has_value());
    const auto resolved = sc::resolve_group_entry(*set, "tracks:group.pair");
    ASSERT_TRUE(resolved.has_value()) << resolved.error().code << ": " << resolved.error().message;
    ASSERT_EQ(resolved->group.members.size(), 2u);
    ASSERT_EQ(resolved->objects.size(), 2u);
    EXPECT_EQ(resolved->group.members[0].name, "left");
    const auto gate = sc::load_object_file(repo("assets/library/obstacles/gate.object.yaml"));
    const auto pole = sc::load_object_file(repo("assets/library/obstacles/pole.object.yaml"));
    ASSERT_TRUE(gate.has_value() && pole.has_value());
    EXPECT_EQ(sc::object_to_yaml(resolved->objects[0]).value(), sc::object_to_yaml(*gate).value());
    EXPECT_EQ(sc::object_to_yaml(resolved->objects[1]).value(), sc::object_to_yaml(*pole).value());

    // an entry that is not a group is refused by name; an id that is not there as find_entry refuses it
    const auto not_group = sc::resolve_group_entry(*set, "default:object.gate");
    ASSERT_FALSE(not_group.has_value());
    EXPECT_EQ(not_group.error().code, "invalid_entry");
    const auto absent = sc::resolve_group_entry(*set, "tracks:group.nothing");
    ASSERT_FALSE(absent.has_value());
    EXPECT_EQ(absent.error().code, "entry_not_found");
}

TEST(LibraryGroup, EachUnplaceableMemberIsRefusedByItsPath) {
    const auto set = open_set();
    ASSERT_TRUE(set.has_value());
    const auto refusal = [&](const char* file, std::string_view home) {
        const auto group = sc::load_group_file(repo("tests/data/library_group/bad") / file);
        EXPECT_TRUE(group.has_value()) << file << ": " << (group.has_value() ? "" : group.error().context);
        if (!group.has_value()) return sc::LibraryRefusal{};
        const auto r = sc::resolve_group(*set, *group, home);
        EXPECT_FALSE(r.has_value()) << file;
        return r.has_value() ? sc::LibraryRefusal{} : r.error();
    };
    sc::LibraryRefusal r = refusal("unknown_object.group.yaml", "tracks");
    EXPECT_EQ(r.code, "entry_not_found");
    EXPECT_EQ(r.field, "group.members[0].object");
    EXPECT_EQ(r.id, "default:object.no_such");
    r = refusal("a_part.group.yaml", "tracks");
    EXPECT_EQ(r.code, "invalid_entry");
    EXPECT_EQ(r.field, "group.members[0].object");
    r = refusal("root_not_loaded.group.yaml", "tracks");
    EXPECT_EQ(r.code, "root_not_loaded");
    EXPECT_EQ(r.field, "group.members[0].object");
    r = refusal("foreign_root.group.yaml", "tracks");
    EXPECT_EQ(r.code, "foreign_root_reference");
    EXPECT_EQ(r.field, "group.members[0].object");
    r = refusal("group_member.group.yaml", "tracks");
    EXPECT_EQ(r.code, "invalid_entry") << "a group entry named as a member: no nesting";
    EXPECT_EQ(r.field, "group.members[0].object");
    // with no home root the dependency rule is not applied: the same group resolves
    const auto group = sc::load_group_file(repo("tests/data/library_group/bad/foreign_root.group.yaml"));
    ASSERT_TRUE(group.has_value());
    EXPECT_TRUE(sc::resolve_group(*set, *group).has_value());
}
