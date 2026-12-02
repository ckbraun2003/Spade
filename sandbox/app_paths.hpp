// WHERE THE APP LIVES AND WHAT A BARE LAUNCH DOES (L73a, the Windows tester release of "Spade Editor"; the lead,
// 2026-11-11). Display-free: every decision here is tested in spade_tests without a window; the one OS call (the
// executable's own folder) is in app_paths.cpp.
//
// A tester starts the editor from the Start menu, so the working directory is wherever Windows puts it. The install
// layout is  <exe dir>/spade_sandbox.exe, <exe dir>/assets/{scenes,worlds,library,fonts}, <exe dir>/docs/user-guide/.
// A developer's build has no assets/ beside the exe, and the live smoke is run from the repository: both fall back to
// the working directory's assets/.

#pragma once

#include <filesystem>
#include <system_error>

namespace spade::sandbox::app {

// What a bare command line does, once the flags are read. The editor is the default (L73a); the drone sim box is
// --window or --scene drone; --headless and --live-smoke are their own.
enum class Mode { editor, drone_box, headless, live_smoke };

[[nodiscard]] constexpr Mode default_mode(bool headless, bool window, bool scene_named, bool live_smoke) noexcept {
    if (live_smoke) return Mode::live_smoke;
    if (headless) return Mode::headless;
    return window || scene_named ? Mode::drone_box : Mode::editor;
}

// An assets folder the editor can use: it holds scenes/ and worlds/ (the built-in scenes and the worlds they name).
[[nodiscard]] inline bool is_assets_root(const std::filesystem::path& dir) {
    std::error_code ec;
    return std::filesystem::is_directory(dir / "scenes", ec) && std::filesystem::is_directory(dir / "worlds", ec);
}

// The assets folder: --assets as given when there is one (so a wrong one is named in the refusal, not replaced), else
// <exe dir>/assets when it is an assets root, else <cwd>/assets (returned even when it is not there, so the refusal
// that follows names the place that was looked in).
[[nodiscard]] inline std::filesystem::path resolve_assets(const std::filesystem::path& override_dir,
                                                          const std::filesystem::path& exe_dir,
                                                          const std::filesystem::path& cwd) {
    if (!override_dir.empty()) return override_dir;
    if (const std::filesystem::path beside = exe_dir / "assets"; is_assets_root(beside)) return beside;
    return cwd / "assets";
}

// The scene a bare launch opens.
[[nodiscard]] inline std::filesystem::path default_scene(const std::filesystem::path& assets) {
    return assets / "scenes" / "hover.scene.yaml";
}

// The UI fonts: beside the exe where a build puts them (<exe dir>/fonts), else the assets folder's, where the
// installer puts them.
[[nodiscard]] inline std::filesystem::path fonts_dir(const std::filesystem::path& exe_dir,
                                                     const std::filesystem::path& assets) {
    std::error_code ec;
    if (std::filesystem::exists(exe_dir / "fonts" / "Inter-Regular.ttf", ec)) return exe_dir / "fonts";
    return assets / "fonts";
}

// Help > User Guide's file: <exe dir>/docs/user-guide/index.html (the installer puts it there).
[[nodiscard]] inline std::filesystem::path user_guide_file(const std::filesystem::path& exe_dir) {
    return exe_dir / "docs" / "user-guide" / "index.html";
}

// THE PER-USER FOLDER (builder spec 4a): the logs and the user's keymap live in ONE folder, decided HERE, so the launcher and the
// editor cannot disagree and a Linux build has a place. The decision takes the three environment values (an empty path is "not
// set"); reading them is the one OS call, user_data_dir() in app_paths.cpp.
//   Windows  %LOCALAPPDATA%\Spade           Linux  $XDG_DATA_HOME/Spade, else $HOME/.local/share/Spade
// Empty when none is given: the editor then runs with no user keymap and no log, as the launcher always did.
[[nodiscard]] inline std::filesystem::path user_data_dir_from(const std::filesystem::path& local_app_data,
                                                              const std::filesystem::path& xdg_data_home,
                                                              const std::filesystem::path& home) {
    if (!local_app_data.empty()) return local_app_data / "Spade";
    if (!xdg_data_home.empty()) return xdg_data_home / "Spade";
    if (!home.empty()) return home / ".local" / "share" / "Spade";
    return {};
}

// What lives in it. Both are empty when there is no folder.
[[nodiscard]] inline std::filesystem::path logs_dir_in(const std::filesystem::path& user_data) {
    return user_data.empty() ? std::filesystem::path{} : user_data / "logs";
}

// The keymap files (builder spec 4a). The default ships beside the exe (the build copies it there like the fonts; the installer
// carries it); the user's holds only the bindings that differ, and deleting it restores the defaults.
inline constexpr const char* kKeymapsFolder = "keymaps";
inline constexpr const char* kDefaultKeymapName = "default.keymap.json";
inline constexpr const char* kUserKeymapName = "keymap.user.json";

[[nodiscard]] inline std::filesystem::path default_keymap_file(const std::filesystem::path& exe_dir) {
    return exe_dir / kKeymapsFolder / kDefaultKeymapName;
}

[[nodiscard]] inline std::filesystem::path user_keymap_file(const std::filesystem::path& user_data) {
    return user_data.empty() ? std::filesystem::path{} : user_data / kUserKeymapName;
}

// The folder holding this executable (not the working directory); the working directory's when the OS won't say.
[[nodiscard]] std::filesystem::path executable_dir();

// This user's folder from the environment (user_data_dir_from's three values); empty when the OS gives none.
[[nodiscard]] std::filesystem::path user_data_dir();

}  // namespace spade::sandbox::app
