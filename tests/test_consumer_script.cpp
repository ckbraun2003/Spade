// scripts/consumer-smoke.sh builds the consumer's OFF stage from a list of targets (lib_targets) and then `cmake --install`s them: an archive
// that an install(TARGETS ...) rule copies but that list does not build makes the install stage fail ("file INSTALL cannot find
// .../lib/libspade_editing_reader.a"), but only at a batch gate's docker leg, since the ON stage installs from the leg's full build and hid it. This
// is the same check at ctest time: every install(TARGETS x) in engine/ and tools/ that puts a built file under the prefix (a static or shared library,
// or an executable) must be in the script's lib_targets, except the few the OFF stage's own options turn off, each named here with its reason.

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <map>
#include <regex>
#include <set>
#include <sstream>
#include <string>
#include <vector>

namespace {

namespace fs = std::filesystem;

[[nodiscard]] std::string read_file(const fs::path& p) {
    std::ifstream in(p, std::ios::binary);
    std::ostringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

// A CMake file without its comment lines (a `#` line may name install(TARGETS ...) in prose).
[[nodiscard]] std::string without_comments(const std::string& text) {
    std::istringstream in(text);
    std::string out, line;
    while (std::getline(in, line)) {
        const std::size_t first = line.find_first_not_of(" \t\r");
        if (first != std::string::npos && line[first] == '#') continue;
        out += line;
        out += '\n';
    }
    return out;
}

// The targets one set of CMake text installs as a built file: declared STATIC, SHARED or as an executable, in an install(TARGETS ...) that is not
// EXCLUDE_FROM_ALL (an INTERFACE library installs no file; an EXCLUDE_FROM_ALL install is a component a plain install does not carry).
[[nodiscard]] std::set<std::string> installed_built_targets(const std::string& raw) {
    const std::string cmake = without_comments(raw);
    std::set<std::string> built;
    const std::regex lib(R"(add_library\(\s*(\w+)\s+(STATIC|SHARED)\b)");
    for (std::sregex_iterator it(cmake.begin(), cmake.end(), lib), end; it != end; ++it) built.insert((*it)[1]);
    const std::regex exe(R"(add_executable\(\s*(\w+))");
    for (std::sregex_iterator it(cmake.begin(), cmake.end(), exe), end; it != end; ++it) built.insert((*it)[1]);

    std::set<std::string> installed;
    const std::regex rule(R"(install\(\s*TARGETS\s+(\w+)([^)]*)\))");
    for (std::sregex_iterator it(cmake.begin(), cmake.end(), rule), end; it != end; ++it) {
        const std::string name = (*it)[1];
        if (built.count(name) == 0u) continue;
        if (std::string((*it)[2]).find("EXCLUDE_FROM_ALL") != std::string::npos) continue;
        installed.insert(name);
    }
    return installed;
}

// Every name in the script's lib_targets=( ... ) and lib_targets+=( ... ).
[[nodiscard]] std::set<std::string> script_targets(const std::string& script) {
    std::set<std::string> names;
    const std::regex arrays(R"(lib_targets\+?=\(([^)]*)\))");
    for (std::sregex_iterator it(script.begin(), script.end(), arrays), end; it != end; ++it) {
        std::istringstream words((*it)[1]);
        std::string w;
        while (words >> w) names.insert(w);
    }
    return names;
}

// The installed targets the script does not build, less `allowed`.
[[nodiscard]] std::vector<std::string> missing_from_script(const std::string& cmake, const std::string& script,
                                                           const std::map<std::string, std::string>& allowed) {
    const std::set<std::string> have = script_targets(script);
    std::vector<std::string> missing;
    for (const std::string& name : installed_built_targets(cmake)) {
        if (have.count(name) == 0u && allowed.count(name) == 0u) missing.push_back(name);
    }
    return missing;
}

}  // namespace

// The scan itself: it names a target the script lacks, passes one it lists (in either array form), and leaves out an INTERFACE library, an
// EXCLUDE_FROM_ALL component, a target only a comment installs, and an allowed one.
TEST(ConsumerSmokeScript, TheScanNamesAnInstalledArchiveTheScriptDoesNotBuild) {
    const std::string cmake = R"(
add_library(spade_a STATIC a.cpp)
install(TARGETS spade_a EXPORT x ARCHIVE DESTINATION lib)
add_library(spade_b STATIC b.cpp)
install(TARGETS spade_b
    EXPORT x
    ARCHIVE DESTINATION lib
)
add_library(spade_header_only INTERFACE)
install(TARGETS spade_header_only EXPORT x)
add_library(spade_shared SHARED s.cpp)
install(TARGETS spade_shared EXCLUDE_FROM_ALL RUNTIME DESTINATION bin COMPONENT c)
add_library(spade_gl STATIC g.cpp)
install(TARGETS spade_gl EXPORT x ARCHIVE DESTINATION lib)
add_executable(spade_tool main.cpp)
install(TARGETS spade_tool RUNTIME DESTINATION bin)
# The rejected install(TARGETS spade_in_a_comment) alternative.
add_library(spade_in_a_comment STATIC c.cpp)
)";
    const std::string script = "lib_targets=(spade_a spade_tool)\n[ \"$vulkan\" = ON ] && lib_targets+=(spade_compute)\n";
    const std::map<std::string, std::string> allowed{{"spade_gl", "off in the consumer's configure"}};
    EXPECT_EQ(missing_from_script(cmake, script, allowed), std::vector<std::string>{"spade_b"}) << "the one built, installed, unlisted, not allowed";
    EXPECT_TRUE(missing_from_script(cmake, "lib_targets=(spade_a spade_tool)\nlib_targets+=(spade_b)\n", allowed).empty()) << "listed in the += form";
    EXPECT_EQ(installed_built_targets(cmake), (std::set<std::string>{"spade_a", "spade_b", "spade_gl", "spade_tool"}));
}

// The real files. The allowed ones are the OFF stage's own options: spade_render_gl is built only when SPADE_RENDER_GL is on and the stage configures
// it off; spade_geo_fetch is installed on Windows only and the stage runs on Linux. Each reason is checked to still be true, so an exception cannot
// outlive its cause.
TEST(ConsumerSmokeScript, EveryInstalledArchiveIsBuiltByTheOffStage) {
    const fs::path repo(SPADE_REPO_DIR);
    std::string cmake = read_file(repo / "engine" / "CMakeLists.txt");
    for (const fs::directory_entry& e : fs::directory_iterator(repo / "tools")) {
        if (e.is_directory() && fs::exists(e.path() / "CMakeLists.txt")) cmake += "\n" + read_file(e.path() / "CMakeLists.txt");
    }
    const std::string script = read_file(repo / "scripts" / "consumer-smoke.sh");
    ASSERT_FALSE(cmake.empty());
    ASSERT_FALSE(script.empty());

    const std::map<std::string, std::string> allowed{
        {"spade_render_gl", "built only with SPADE_RENDER_GL; the OFF stage configures -DSPADE_RENDER_GL=OFF"},
        {"spade_geo_fetch", "installed on Windows only (if(WIN32)); the stage runs on Linux"}};
    EXPECT_NE(script.find("-DSPADE_RENDER_GL=OFF"), std::string::npos) << "the reason spade_render_gl is allowed: the stage turns it off";
    EXPECT_TRUE(std::regex_search(read_file(repo / "tools" / "geo_fetch" / "CMakeLists.txt"), std::regex(R"(if\(WIN32\)\s*install\(TARGETS spade_geo_fetch)")))
        << "the reason spade_geo_fetch is allowed: its install is Windows-only";
    const std::set<std::string> installed = installed_built_targets(cmake);
    for (const auto& [name, why] : allowed) EXPECT_EQ(installed.count(name), 1u) << name << " is allowed (" << why << ") but no longer installed";

    for (const std::string& name : missing_from_script(cmake, script, allowed)) {
        ADD_FAILURE() << name << " is installed (install(TARGETS " << name << " ...) in engine/ or tools/) but scripts/consumer-smoke.sh's lib_targets does not build it: "
                      << "the OFF stage's `cmake --install` fails on the missing archive. Add it to lib_targets.";
    }
}
