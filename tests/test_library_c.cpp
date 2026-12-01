// ---------------------------------------------------------------------------
// test_library_c.cpp -- the library's C ABI and its JSON calls (tools/library_c; L88l, S4; the contract's sections 0 to 2 and 4).
//
//   LibraryC.EveryGoldenExchangeReplays       tests/data/library_contract/*.json: a request and its exact response per call, replayed against the
//                                             real library. KAT's test double replays the same files. `message` is ignored (it is for people
//                                             and may change); `$FIXTURES` is this folder, so the files carry no machine's path
//   LibraryC.TheGoldenFilesCoverTheSlice      every op the slice answers has a golden, and so does each refusal code it can raise
//   LibraryC.TheVersionStringIsTheFormat      spade_lib_version() is "spade.library/1.2", the format and the minor every response carries
//   LibraryC.TheMaterialGoldensExist          MK3, MK4, MK5: compose_14 and compose_15 (a scene's bad pbr: scene_invalid with the whole key path as its field) (a pbr material and a carbon one over gate.world.yaml: the composed world_yaml is byte-checked in the golden),
//                                             validate_07/08/09 (a world's bad metallic and bad roughness, an object's missing key), replayed by EveryGoldenExchangeReplays
//   LibraryC.NoAnswerCarriesAMaterialRow      MK5: after a compose that carries pbr and carbon the format is spade.library/1, minor 2, the result keys are the ones of every compose, and
//                                             no key anywhere in the answer is a material, a pbr or a pattern
//   LibraryC.MisuseAnswersTwo                 a null handle, op or request answers 2, with the refusal when there is somewhere to put it
//   LibraryC.AResponseIsFreedWithTheLibrarysFree   free(nullptr) and close(nullptr) are fine
//   LibraryC.ReadsRunConcurrentlyOnOneHandle  four threads find the same entry and get the same answer
//   LibraryC.CompileAnswersTheQuadsModelAndInertia   the `quad` fixture drone (roots/quad: five boxes and the parts' spec blocks, no store) compiles with a zero drag:
//                                             model_yaml reads back as a model of four rotors, the inertia is 1.372 kg, the fit is the hover; the refusals are goldens
//   LibraryC.MeshFileInfoReadsStlObjAndAPresentationGltf   a 10 mm cube as binary STL and as OBJ in the unit the caller names (12 triangles, 8 vertices, 1e-6 m3, solid);
//                                             a glTF triangle that is not a closed solid gives its counts and box with volume_m3 and solid null
// ---------------------------------------------------------------------------
#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <nlohmann/json.hpp>

#include "../tools/library_c/spade_library.h"
#include "scene/bounds.hpp"
#include "scene/compose.hpp"
#include "scene/library_set.hpp"
#include "scene/model_file.hpp"
#include "scene/object_file.hpp"
#include "scene/scene_file.hpp"
#include "world/builder.hpp"
#include "world/world_file.hpp"
#include "unique_temp.hpp"

namespace {

namespace fs = std::filesystem;
using Json = nlohmann::json;

fs::path fixtures() { return fs::path(SPADE_REPO_DIR) / "tests" / "data" / "library_contract"; }

std::string generic(const fs::path& p) {
    const std::u8string s = p.generic_u8string();
    return std::string(reinterpret_cast<const char*>(s.data()), s.size());
}

std::string slurp(const fs::path& p) {
    std::ifstream in(p, std::ios::binary);
    std::ostringstream out;
    out << in.rdbuf();
    return out.str();
}

std::string replace_all(std::string text, const std::string& from, const std::string& to) {
    for (std::size_t at = text.find(from); at != std::string::npos; at = text.find(from, at + to.size())) text.replace(at, from.size(), to);
    return text;
}

// The golden's text with `$FIXTURES` made this machine's folder.
Json load_golden(const fs::path& file) {
    const std::string text = replace_all(slurp(file), "$FIXTURES", generic(fixtures()));
    Json j = Json::parse(text, nullptr, /*allow_exceptions=*/false);
    EXPECT_FALSE(j.is_discarded()) << file.string() << " is not JSON";
    return j;
}

// `message` is not compared: a refusal's text may change; its `code` and `field` may not.
void strip_messages(Json& j) {
    if (j.is_object()) {
        for (auto it = j.begin(); it != j.end(); ++it) {
            if (it.key() == "message") {
                it.value() = "";
            } else {
                strip_messages(it.value());
            }
        }
    } else if (j.is_array()) {
        for (Json& v : j) strip_messages(v);
    }
}

// A response, parsed; a path with a backslash (a native one the library echoed from the OS) is read as the forward-slash form.
Json take(char* response) {
    EXPECT_NE(response, nullptr);
    if (response == nullptr) return Json();
    Json j = Json::parse(std::string(response), nullptr, false);
    spade_lib_free(response);
    EXPECT_FALSE(j.is_discarded());
    return j;
}

struct Exchange {
    int rc = -1;
    Json response;
};

// Opens `open_request` (null: no handle at all), then makes the call. For op "open" the request IS the open request.
Exchange run(const Json& open_request, const std::string& op, const Json& request) {
    Exchange ex;
    spade_lib* handle = nullptr;
    char* response = nullptr;
    if (op == "open") {
        const std::string text = request.dump();
        ex.rc = spade_lib_open(text.c_str(), &handle, &response);
        ex.response = take(response);
        spade_lib_close(handle);
        return ex;
    }
    if (!open_request.is_null()) {
        const std::string text = open_request.dump();
        char* open_response = nullptr;
        const int open_rc = spade_lib_open(text.c_str(), &handle, &open_response);
        const Json opened = take(open_response);
        EXPECT_EQ(open_rc, 0) << opened.dump();
        if (open_rc != 0) return ex;
    }
    const std::string text = request.dump();
    ex.rc = spade_lib_call(handle, op.c_str(), text.c_str(), &response);
    ex.response = take(response);
    spade_lib_close(handle);
    return ex;
}

std::vector<fs::path> golden_files() {
    std::vector<fs::path> files;
    for (const fs::directory_entry& e : fs::directory_iterator(fixtures())) {
        if (e.is_regular_file() && e.path().extension() == ".json") files.push_back(e.path());
    }
    std::sort(files.begin(), files.end());
    return files;
}

TEST(LibraryC, EveryGoldenExchangeReplays) {
    const std::vector<fs::path> files = golden_files();
    ASSERT_FALSE(files.empty());
    for (const fs::path& file : files) {
        const Json golden = load_golden(file);
        ASSERT_TRUE(golden.is_object()) << file.string();
        const std::string name = file.filename().string();
        const Exchange ex = run(golden.value("open", Json()), golden.at("op").get<std::string>(), golden.at("request"));
        EXPECT_EQ(ex.rc, golden.at("rc").get<int>()) << name;
        Json want = golden.at("response");
        Json got = ex.response;
        strip_messages(want);
        strip_messages(got);
        // value equality: 0 and 0.0 are the same JSON number
        EXPECT_TRUE(got == want) << name << "\n got: " << got.dump(2) << "\nwant: " << want.dump(2);
    }
}

TEST(LibraryC, TheGoldenFilesCoverTheSlice) {
    std::set<std::string> ops;
    std::set<std::string> codes;
    for (const fs::path& file : golden_files()) {
        const Json golden = load_golden(file);
        ops.insert(golden.at("op").get<std::string>());
        const Json& response = golden.at("response");
        if (response.contains("refusal")) {
            codes.insert(response.at("refusal").at("code").get<std::string>());
            for (const Json& issue : response.at("refusal").at("issues")) codes.insert(issue.at("code").get<std::string>());
        }
        for (const Json& w : response.value("warnings", Json::array())) codes.insert(w.at("code").get<std::string>());
        // A per-item refusal in compose_placement counts too.
        for (const Json& item : response.value("result", Json::object()).value("items", Json::array())) {
            if (item.is_object() && item.contains("refusal") && item.at("refusal").is_object()) {
                codes.insert(item.at("refusal").at("code").get<std::string>());
            }
        }
    }
    for (const char* op : {"open", "list", "find", "resolve", "hash_text", "validate", "compose_placement", "compile", "compose", "bounds"}) {
        EXPECT_TRUE(ops.count(op) != 0) << "no golden exchange for op " << op;
    }
    for (const char* code :
         {"invalid_request", "unknown_op", "unsupported_format", "not_implemented", "relative_path", "duplicate_root", "open_failed", "root_unavailable",
          "root_not_loaded", "bare_id", "entry_not_found", "store_file_missing", "hash_mismatch", "adjust_out_of_range", "scene_invalid", "world_hash_mismatch",
          "compose_refused", "world_file_missing", "world_path_escapes", "capacity_exceeded", "invalid_entry", "invalid_generator", "unbounded", "no_bounds",
          "bounds_partial"}) {
        EXPECT_TRUE(codes.count(code) != 0) << "no golden exchange raises " << code;
    }
}

TEST(LibraryC, TheVersionStringIsTheFormat) {
    EXPECT_STREQ(spade_lib_version(), "spade.library/1.2");
    // the string and the response say the same pair: format "spade.library/1", minor 2
    const Exchange ex = run(Json{{"roots", Json::array({Json{{"name", "default"}, {"path", generic(fixtures() / "roots" / "default")}}})}}, "hash_text", Json{{"text", "abc"}});
    ASSERT_EQ(ex.rc, 0) << ex.response.dump(2);
    EXPECT_EQ(std::string(spade_lib_version()), ex.response.at("format").get<std::string>() + "." + std::to_string(ex.response.at("minor").get<int>()));
}

TEST(LibraryC, MisuseAnswersTwo) {
    char* response = nullptr;
    // a call before any open: no handle
    EXPECT_EQ(spade_lib_call(nullptr, "list", "{}", &response), 2);
    Json j = take(response);
    EXPECT_FALSE(j.at("ok").get<bool>());
    EXPECT_EQ(j.at("refusal").at("code"), "invalid_request");
    EXPECT_EQ(j.at("op"), "list");
    // a null response pointer: nothing is produced
    EXPECT_EQ(spade_lib_call(nullptr, "find", "{}", nullptr), 2);
    // open with a null request, a null out
    spade_lib* handle = reinterpret_cast<spade_lib*>(0x1);
    EXPECT_EQ(spade_lib_open(nullptr, &handle, &response), 2);
    EXPECT_EQ(handle, nullptr);
    EXPECT_EQ(take(response).at("refusal").at("code"), "invalid_request");
    EXPECT_EQ(spade_lib_open("{}", nullptr, &response), 2);
    spade_lib_free(response);
    // a real handle with a null op or request
    char* opened = nullptr;
    ASSERT_EQ(spade_lib_open(R"({"roots": []})", &handle, &opened), 0) << (opened != nullptr ? opened : "");
    spade_lib_free(opened);
    EXPECT_EQ(spade_lib_call(handle, nullptr, "{}", &response), 2);
    spade_lib_free(response);
    EXPECT_EQ(spade_lib_call(handle, "list", nullptr, &response), 2);
    spade_lib_free(response);
    spade_lib_close(handle);
}

TEST(LibraryC, AResponseIsFreedWithTheLibrarysFree) {
    spade_lib_free(nullptr);
    spade_lib_close(nullptr);
    SUCCEED();
}

TEST(LibraryC, ReadsRunConcurrentlyOnOneHandle) {
    const std::string request =
        replace_all(R"({"roots": [{"name": "default", "path": "$FIXTURES/roots/default"}]})", "$FIXTURES", generic(fixtures()));
    spade_lib* handle = nullptr;
    char* opened = nullptr;
    ASSERT_EQ(spade_lib_open(request.c_str(), &handle, &opened), 0) << (opened != nullptr ? opened : "");
    spade_lib_free(opened);
    std::vector<std::string> answers(4);
    std::vector<int> codes(4, -1);
    std::vector<std::thread> threads;
    for (std::size_t t = 0; t < answers.size(); ++t) {
        threads.emplace_back([&, t] {
            for (int i = 0; i < 20; ++i) {
                char* response = nullptr;
                codes[t] = spade_lib_call(handle, "find", R"({"id": "default:part.motor.fpv_2306"})", &response);
                if (response != nullptr) {
                    answers[t] = response;
                    spade_lib_free(response);
                }
            }
        });
    }
    for (std::thread& t : threads) t.join();
    spade_lib_close(handle);
    for (std::size_t t = 0; t < answers.size(); ++t) {
        EXPECT_EQ(codes[t], 0);
        EXPECT_EQ(answers[t], answers[0]);
    }
    EXPECT_FALSE(answers[0].empty());
}

// ----- mesh_file_info on files the test writes (the goldens hold the spmesh and the refusals) ------------------------------------------------

constexpr float kCube[8][3] = {{0, 0, 0}, {10, 0, 0}, {10, 10, 0}, {0, 10, 0}, {0, 0, 10}, {10, 0, 10}, {10, 10, 10}, {0, 10, 10}};
constexpr int kCubeFaces[12][3] = {{0, 3, 2}, {0, 2, 1}, {4, 5, 6}, {4, 6, 7}, {0, 1, 5}, {0, 5, 4}, {3, 7, 6}, {3, 6, 2}, {0, 4, 7}, {0, 7, 3}, {1, 2, 6}, {1, 6, 5}};

void write_file(const fs::path& path, const std::string& bytes) {
    std::ofstream out(path, std::ios::binary);
    out.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
}

std::string cube_stl_bytes() {
    std::string out(80, ' ');
    const std::uint32_t count = 12;
    out.append(reinterpret_cast<const char*>(&count), 4);
    for (const auto& f : kCubeFaces) {
        float record[12] = {0, 0, 0};  // the normal is not read
        for (int v = 0; v < 3; ++v) std::memcpy(record + 3 + 3 * v, kCube[f[v]], sizeof(float) * 3);
        out.append(reinterpret_cast<const char*>(record), sizeof(record));
        out.append(2, '\0');
    }
    return out;
}

std::string cube_obj_text() {
    std::string out;
    for (const auto& v : kCube) out += "v " + std::to_string(v[0]) + " " + std::to_string(v[1]) + " " + std::to_string(v[2]) + "\n";
    for (const auto& f : kCubeFaces) out += "f " + std::to_string(f[0] + 1) + " " + std::to_string(f[1] + 1) + " " + std::to_string(f[2] + 1) + "\n";
    return out;
}

std::string base64(const std::string& in) {
    static const char* kAlphabet = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string out;
    for (std::size_t i = 0; i < in.size(); i += 3) {
        const std::uint32_t n = (static_cast<std::uint8_t>(in[i]) << 16) | (i + 1 < in.size() ? static_cast<std::uint8_t>(in[i + 1]) << 8 : 0) |
                                (i + 2 < in.size() ? static_cast<std::uint8_t>(in[i + 2]) : 0);
        out += kAlphabet[(n >> 18) & 63];
        out += kAlphabet[(n >> 12) & 63];
        out += i + 1 < in.size() ? kAlphabet[(n >> 6) & 63] : '=';
        out += i + 2 < in.size() ? kAlphabet[n & 63] : '=';
    }
    return out;
}

// One triangle (0,0,0) (1,0,0) (1,1,0): three open edges, so no closed solid.
std::string triangle_gltf_text() {
    std::string buffer;
    const float positions[9] = {0, 0, 0, 1, 0, 0, 1, 1, 0};
    buffer.append(reinterpret_cast<const char*>(positions), sizeof(positions));
    const std::uint32_t indices[3] = {0, 1, 2};
    buffer.append(reinterpret_cast<const char*>(indices), sizeof(indices));
    return R"({"asset":{"version":"2.0"},"buffers":[{"uri":"data:application/octet-stream;base64,)" + base64(buffer) +
           R"(","byteLength":48}],"bufferViews":[{"buffer":0,"byteOffset":0,"byteLength":36},{"buffer":0,"byteOffset":36,"byteLength":12}],)"
           R"("accessors":[{"bufferView":0,"componentType":5126,"count":3,"type":"VEC3","min":[0,0,0],"max":[1,1,0]},{"bufferView":1,"componentType":5125,"count":3,"type":"SCALAR"}],)"
           R"("meshes":[{"primitives":[{"attributes":{"POSITION":0},"indices":1}]}],"nodes":[{"mesh":0}],"scenes":[{"nodes":[0]}],"scene":0})";
}

TEST(LibraryC, MeshFileInfoReadsStlObjAndAPresentationGltf) {
    spade::test::TempDir dir("library_c_mesh");
    write_file(dir.path() / "cube.stl", cube_stl_bytes());
    write_file(dir.path() / "cube.obj", cube_obj_text());
    write_file(dir.path() / "tri.gltf", triangle_gltf_text());
    spade_lib* handle = nullptr;
    char* opened = nullptr;
    ASSERT_EQ(spade_lib_open(R"({"roots": []})", &handle, &opened), 0);
    spade_lib_free(opened);
    auto info = [&](const std::string& file, const std::string& unit) {
        Json req = {{"path", generic(dir.path() / file)}};
        if (!unit.empty()) req["unit"] = unit;
        const std::string text = req.dump();
        char* response = nullptr;
        const int rc = spade_lib_call(handle, "mesh_file_info", text.c_str(), &response);
        Json j = take(response);
        EXPECT_EQ(rc, j.at("ok").get<bool>() ? 0 : 1) << j.dump();
        return j;
    };
    for (const char* file : {"cube.stl", "cube.obj"}) {
        const Json j = info(file, "mm");
        ASSERT_TRUE(j.at("ok").get<bool>()) << file << " " << j.dump();
        const Json& r = j.at("result");
        EXPECT_EQ(r.at("container"), std::string(file).substr(5, 3)) << file;
        EXPECT_EQ(r.at("triangles"), 12) << file;
        EXPECT_EQ(r.at("vertices"), 8) << file;
        EXPECT_EQ(r.at("unit"), "mm") << file;
        EXPECT_EQ(r.at("solid"), true) << file;
        EXPECT_NEAR(r.at("volume_m3").get<double>(), 1e-6, 1e-12) << file;
        for (int a = 0; a < 3; ++a) {
            EXPECT_NEAR(r.at("bbox_min")[a].get<double>(), 0.0, 1e-9) << file;
            EXPECT_NEAR(r.at("bbox_max")[a].get<double>(), 0.01, 1e-9) << file;
        }
        EXPECT_EQ(r.at("sha256").get<std::string>().size(), 71u) << file;
    }
    // the same file in another unit is another size: 10 cm cube
    EXPECT_NEAR(info("cube.stl", "cm").at("result").at("volume_m3").get<double>(), 1e-3, 1e-9);
    // a presentation glTF: counts and box, no volume and no solid
    const Json g = info("tri.gltf", "");
    ASSERT_TRUE(g.at("ok").get<bool>()) << g.dump();
    const Json& r = g.at("result");
    EXPECT_EQ(r.at("container"), "gltf");
    EXPECT_EQ(r.at("triangles"), 1);
    EXPECT_EQ(r.at("vertices"), 3);
    EXPECT_EQ(r.at("unit"), "m");
    EXPECT_TRUE(r.at("volume_m3").is_null());
    EXPECT_TRUE(r.at("solid").is_null());
    EXPECT_NEAR(r.at("bbox_max")[0].get<double>(), 1.0, 1e-9);
    EXPECT_NEAR(r.at("bbox_max")[1].get<double>(), 1.0, 1e-9);
    spade_lib_close(handle);
}

TEST(LibraryC, CompileAnswersTheQuadsModelAndInertia) {
    const std::string request = replace_all(R"({"roots": [{"name": "quad", "path": "$FIXTURES/roots/quad"}]})", "$FIXTURES", generic(fixtures()));
    spade_lib* handle = nullptr;
    char* opened = nullptr;
    ASSERT_EQ(spade_lib_open(request.c_str(), &handle, &opened), 0) << (opened != nullptr ? opened : "");
    spade_lib_free(opened);
    const std::string call = R"({"id": "quad:drone.quad", "options": {"drag": {"mode": "componentwise", "area": 0, "coeffs": [0, 0, 0]}}})";
    char* response = nullptr;
    const int rc = spade_lib_call(handle, "compile", call.c_str(), &response);
    const Json j = take(response);
    spade_lib_close(handle);
    ASSERT_EQ(rc, 0) << j.dump(2);
    ASSERT_TRUE(j.at("ok").get<bool>()) << j.dump(2);
    const Json& r = j.at("result");
    // the model, as the text Spade would write: it reads back, with the quad's four rotors
    const auto model = spade::scene::model_from_yaml(r.at("model_yaml").get<std::string>());
    ASSERT_TRUE(model.has_value()) << model.error().context;
    EXPECT_EQ(model->model.rotors.size(), 4u);
    // the composite: 0.6 + 4 x 0.055 + 4 x 0.013 + 0.4 + 0.1 kg; the tensor is 3 x 3
    EXPECT_NEAR(r.at("inertia").at("mass_kg").get<double>(), 1.372, 1e-6);
    ASSERT_EQ(r.at("inertia").at("com").size(), 3u);
    ASSERT_EQ(r.at("inertia").at("tensor").size(), 3u);
    ASSERT_EQ(r.at("inertia").at("tensor")[0].size(), 3u);
    // the fit: a hover that holds the weight (1.372 kg over four rotors), and where each number came from
    const Json& fit = r.at("fit");
    EXPECT_NEAR(fit.at("hover_thrust").get<double>(), 1.372 * 9.80665 / 4.0, 0.05);
    EXPECT_GT(fit.at("hover_omega").get<double>(), 0.0);
    EXPECT_GT(fit.at("thrust_coeff").get<double>(), 0.0);
    EXPECT_EQ(fit.at("provenance").at("mass_and_inertia"), "from_parts");
    EXPECT_EQ(fit.at("provenance").at("drag"), "given");
}

// ---- compose (bars C1..C6, C10, C12 of Test-Docs' kat-bars; the op takes scene TEXT and a base dir and answers {world_yaml, manifest}) ----------------------------------

fs::path scenes_dir() { return fixtures() / "scenes"; }

// The scene text in tests/data/library_contract/scenes/<stem>.scene.yaml, and the op's request for it.
std::string scene_text(const std::string& stem) { return slurp(scenes_dir() / (stem + ".scene.yaml")); }

Json compose_request(const std::string& text) { return Json{{"scene", text}, {"base_dir", generic(scenes_dir())}}; }

Exchange compose_call(const std::string& text) {
    return run(Json{{"roots", Json::array({Json{{"name", "default"}, {"path", generic(fixtures() / "roots" / "default")}}})}}, "compose", compose_request(text));
}

// The pose a manifest row shows: position, quaternion [w, x, y, z] with w >= 0, scale.
Json manifest_pose(const spade::SdfPose& p) {
    glm::quat q = p.rotation;
    if (q.w < 0.0f) q = -q;
    return Json{{"pos", Json::array({p.position.x, p.position.y, p.position.z})}, {"quat", Json::array({q.w, q.x, q.y, q.z})}, {"scale", p.scale}};
}

// C1, C2. Covered: C1 (same answer as the C++ call), C2 (one row per placed thing, assets then vehicles, scene order).
TEST(LibraryC, ComposeAnswersWhatTheCppComposeReturns) {
    for (const char* stem : {"gate", "flat"}) {
        const std::string text = scene_text(stem);
        const auto scene = spade::scene::scene_from_yaml(text, scenes_dir());
        ASSERT_TRUE(scene.has_value()) << scene.error().context;
        const auto world = spade::load_world_file(scenes_dir() / scene->world.file);
        ASSERT_TRUE(world.has_value()) << world.error().context;
        const auto direct = spade::scene::compose(*scene, *world);
        ASSERT_TRUE(direct.has_value()) << direct.error().context;

        const Exchange ex = compose_call(text);
        ASSERT_EQ(ex.rc, 0) << stem << ": " << ex.response.dump(2);
        const Json& result = ex.response.at("result");
        ASSERT_EQ(result.size(), 2u) << "result is {world_yaml, manifest} and nothing else";
        EXPECT_EQ(ex.response.at("warnings"), Json::array());
        // the world text reads back as the world compose() returned: the same hash, and the same canonical text
        const auto back = spade::world_from_yaml(result.at("world_yaml").get<std::string>());
        ASSERT_TRUE(back.has_value()) << back.error().context;
        EXPECT_EQ(spade::scene::world_hash(*back).value(), spade::scene::world_hash(direct->world).value()) << stem;
        EXPECT_EQ(result.at("world_yaml").get<std::string>(), spade::world_to_yaml(direct->world).value()) << stem;
        // one row per placed thing: the assets, then the vehicles, in file order
        const Json& placed = result.at("manifest").at("placed");
        ASSERT_EQ(placed.size(), scene->assets.size() + direct->vehicles.size()) << stem;
        std::size_t row = 0;
        for (const spade::scene::SceneAsset& a : scene->assets) {
            const Json& r = placed[row++];
            EXPECT_EQ(r.at("name"), a.name);
            EXPECT_EQ(r.at("kind"), "asset");
            EXPECT_TRUE(r.at("id").is_null()) << "a hand-written asset has no library id";
            EXPECT_EQ(r.at("pose"), manifest_pose(a.pose));
            EXPECT_EQ(r.at("label"), a.name);
            EXPECT_TRUE(r.at("layer").is_null());
        }
        for (const spade::scene::VehiclePlacement& v : direct->vehicles) {
            const Json& r = placed[row++];
            EXPECT_EQ(r.at("name"), v.name);
            EXPECT_EQ(r.at("kind"), "vehicle");
            EXPECT_EQ(r.at("pose"), manifest_pose(spade::SdfPose{v.start.pos, v.start.orient, 1.0f}));
        }
        // a v6-or-lower scene has no groups and no views keys at all (C5)
        EXPECT_FALSE(result.at("manifest").contains("groups"));
        EXPECT_FALSE(result.contains("views"));
    }
}

// C3. Covered: the same request twice is the same bytes, and compose_06's request is compose_01's.
TEST(LibraryC, ComposeIsPureAndRepeatable) {
    const std::string text = scene_text("flat");
    const Exchange a = compose_call(text);
    const Exchange b = compose_call(text);
    ASSERT_EQ(a.rc, 0);
    EXPECT_EQ(a.response.dump(), b.response.dump());
    const Json one = load_golden(fixtures() / "compose_01_flat_scene.json");
    const Json six = load_golden(fixtures() / "compose_06_repeat_is_byte_identical.json");
    EXPECT_EQ(one.at("request"), six.at("request"));
    EXPECT_EQ(one.at("response"), six.at("response"));
}

// C3, the threads half. Covered: two or more threads composing on one handle get byte-identical answers (the read-op rule, contract line 31).
TEST(LibraryC, ComposeRunsConcurrentlyOnOneHandle) {
    const std::string open_text = Json{{"roots", Json::array({Json{{"name", "default"}, {"path", generic(fixtures() / "roots" / "default")}}})}}.dump();
    spade_lib* handle = nullptr;
    char* opened = nullptr;
    ASSERT_EQ(spade_lib_open(open_text.c_str(), &handle, &opened), 0) << (opened != nullptr ? opened : "");
    spade_lib_free(opened);
    const std::string request = compose_request(scene_text("flat")).dump();
    // the answer one thread alone gets, taken first: every answer of every iteration of every thread must be these bytes
    char* first_response = nullptr;
    ASSERT_EQ(spade_lib_call(handle, "compose", request.c_str(), &first_response), 0);
    ASSERT_NE(first_response, nullptr);
    const std::string expected = first_response;
    spade_lib_free(first_response);
    std::vector<int> wrong_code(4, 0);
    std::vector<int> wrong_bytes(4, 0);
    std::vector<std::thread> threads;
    for (std::size_t t = 0; t < wrong_code.size(); ++t) {
        threads.emplace_back([&, t] {
            for (int i = 0; i < 10; ++i) {
                char* response = nullptr;
                if (spade_lib_call(handle, "compose", request.c_str(), &response) != 0) ++wrong_code[t];
                if (response == nullptr || expected != response) ++wrong_bytes[t];
                if (response != nullptr) spade_lib_free(response);
            }
        });
    }
    for (std::thread& t : threads) t.join();
    spade_lib_close(handle);
    for (std::size_t t = 0; t < wrong_code.size(); ++t) {
        EXPECT_EQ(wrong_code[t], 0) << "thread " << t;
        EXPECT_EQ(wrong_bytes[t], 0) << "thread " << t << " answered other bytes in some iteration";
    }
    EXPECT_FALSE(expected.empty());
}

// C12. Covered: an absolute world path (the scene reader refuses it), a base_dir that is not absolute, and a missing key each refuse by name; a path that climbs out with .. is compose_07.
TEST(LibraryC, ComposeReadsOnlyUnderTheBaseDir) {
    std::string text = scene_text("gate");
    const std::string from = "file: \"gate.world.yaml\"";
    ASSERT_NE(text.find(from), std::string::npos);
    std::string absolute = text;
    absolute.replace(absolute.find(from), from.size(), "file: \"" + generic(scenes_dir() / "gate.world.yaml") + "\"");
    const Exchange abs = compose_call(absolute);
    EXPECT_EQ(abs.rc, 1);
    EXPECT_EQ(abs.response.at("refusal").at("code"), "scene_invalid") << "the scene reader's own refusal of an absolute world path";
    Json relative = compose_request(text);
    relative["base_dir"] = "scenes";
    const Exchange rel = run(Json{{"roots", Json::array()}}, "compose", relative);
    EXPECT_EQ(rel.rc, 1);
    EXPECT_EQ(rel.response.at("refusal").at("code"), "relative_path");
    EXPECT_EQ(rel.response.at("refusal").at("field"), "base_dir");
    Json no_scene = compose_request(text);
    no_scene.erase("scene");
    const Exchange missing = run(Json{{"roots", Json::array()}}, "compose", no_scene);
    EXPECT_EQ(missing.response.at("refusal").at("code"), "invalid_request");
    EXPECT_EQ(missing.response.at("refusal").at("field"), "scene");
}

// C4, the words half. Covered: every compose refusal names its cause, in the real answer and in the golden that documents it.
TEST(LibraryC, EveryComposeRefusalNamesItsCause) {
    std::size_t refusals = 0;
    for (const fs::path& file : golden_files()) {
        if (file.filename().string().rfind("compose_", 0) != 0 || file.filename().string().rfind("compose_placement", 0) == 0) continue;
        const Json golden = load_golden(file);
        if (golden.at("response").at("ok").get<bool>()) continue;
        ++refusals;
        const Exchange ex = run(golden.value("open", Json()), "compose", golden.at("request"));
        EXPECT_FALSE(ex.response.at("refusal").at("message").get<std::string>().empty()) << file.filename().string() << ": the real answer has no message";
        EXPECT_FALSE(golden.at("response").at("refusal").at("message").get<std::string>().empty()) << file.filename().string() << ": the golden has no message";
    }
    EXPECT_GE(refusals, 7u);
}

// C12 and the base_dir rule. Covered: `root` is the folder the world file must stay inside; the world path is relative to base_dir (the scene file's own folder, as
// compose_file reads it). A scene that reaches its world with `..` composes when `root` holds it, exactly as compose_file composes it; without `root` (root = base_dir)
// the same text is refused; a `root` that is not absolute, or does not hold base_dir, or is held by nothing it names, is refused by name.
TEST(LibraryC, ComposeRootIsWhereTheWorldFileMayBe) {
    const fs::path assets = fs::path(SPADE_REPO_DIR) / "assets";
    const std::string text = slurp(assets / "scenes" / "gate.scene.yaml");  // its world is ../worlds/gate.world.yaml
    const auto direct = spade::scene::compose_file(assets / "scenes" / "gate.scene.yaml");
    ASSERT_TRUE(direct.has_value()) << direct.error().context;
    const Json open = Json{{"roots", Json::array()}};

    Json request{{"scene", text}, {"base_dir", generic(assets / "scenes")}, {"root", generic(assets)}};
    const Exchange ok = run(open, "compose", request);
    ASSERT_EQ(ok.rc, 0) << ok.response.dump(2);
    const auto back = spade::world_from_yaml(ok.response.at("result").at("world_yaml").get<std::string>());
    ASSERT_TRUE(back.has_value()) << back.error().context;
    EXPECT_EQ(spade::scene::world_hash(*back).value(), spade::scene::world_hash(direct->world).value());
    EXPECT_EQ(ok.response.at("result").at("manifest").at("placed").size(), direct->vehicles.size());

    Json no_root = request;
    no_root.erase("root");
    const Exchange escapes = run(open, "compose", no_root);
    EXPECT_EQ(escapes.rc, 1);
    EXPECT_EQ(escapes.response.at("refusal").at("code"), "world_path_escapes") << "without root the same text is confined to base_dir";

    Json relative = request;
    relative["root"] = "assets";
    const Exchange rel = run(open, "compose", relative);
    EXPECT_EQ(rel.response.at("refusal").at("code"), "relative_path");
    EXPECT_EQ(rel.response.at("refusal").at("field"), "root");

    Json apart = request;
    apart["root"] = generic(fixtures());
    const Exchange not_holding = run(open, "compose", apart);
    EXPECT_EQ(not_holding.rc, 1);
    EXPECT_EQ(not_holding.response.at("refusal").at("code"), "invalid_request");
    EXPECT_EQ(not_holding.response.at("refusal").at("field"), "root") << "a root must hold the base dir";

    // a path that climbs out of root itself is still refused
    Json too_far = request;
    too_far["base_dir"] = generic(assets / "scenes");
    too_far["root"] = generic(assets / "scenes");
    EXPECT_EQ(run(open, "compose", too_far).response.at("refusal").at("code"), "world_path_escapes");
}

// A2: the manifest of a scene with groups, layers and views, and the dotted `field` of a scene refusal. Covered: every row carries group, source, source_hash and edited
// (null and false for a top-level asset), the group rows come with the groups, the views come back, and a scene with none of them answers as it always did.
namespace {

spade::SdfNode sphere_node_for_compose() {
    spade::SdfNode n{};
    n.kind = static_cast<uint32_t>(spade::SdfPrim::sphere);
    n.op = static_cast<uint32_t>(spade::SdfOp::none);
    n.transform = 0;
    n.params = glm::vec4(0.5f, 0.0f, 0.0f, 0.0f);
    return n;
}

spade::scene::SceneAsset collider_only(const std::string& name, glm::vec3 p) {
    spade::scene::SceneAsset a;
    a.name = name;
    a.pose.position = p;
    a.collider.transforms.push_back(spade::SdfTransform{});
    a.collider.nodes.push_back(sphere_node_for_compose());
    return a;
}

spade::scene::SceneDesc v7_scene() {
    namespace sc = spade::scene;
    const auto world = spade::load_world_file(scenes_dir() / "gate.world.yaml");
    sc::SceneDesc s;
    s.name = "v7";
    s.world.file = "gate.world.yaml";
    s.world.hash = sc::world_hash(*world).value();
    s.assets.push_back(collider_only("top", {0.0f, 1.0f, 5.0f}));
    s.assets[0].layer = 3;
    sc::SceneGroup g;
    g.name = "track";
    g.source = "default:group.gate_ring";
    g.source_hash = "sha256:" + std::string(64, 'b');
    g.pose.position = {10.0f, 0.0f, 2.0f};
    g.pose.rotation = glm::quat(0.70710678f, 0.0f, 0.70710678f, 0.0f);  // a quarter turn about y, as literals: the same bits on every compiler (a golden pins the answer)
    g.pose.scale = 2.0f;
    g.members.push_back(collider_only("one", {1.0f, 1.0f, 0.0f}));
    g.members[0].source = "default:object.gate";
    g.members[0].source_hash = "sha256:" + std::string(64, 'c');
    g.members[0].layer = 9;
    g.members.push_back(collider_only("two", {-1.0f, 1.0f, 0.0f}));
    g.members[1].source_pose = g.members[1].pose;
    g.members[1].pose.position.x = -1.5f;
    s.groups.push_back(g);
    sc::SceneGeneratorRef gen;
    gen.name = "gate_ring";
    gen.params = {{"count", 8.0}, {"radius", 6.0}};
    s.groups[0].generator = gen;
    sc::SceneView v;
    v.name = "overview";
    v.pose.position = {0.0f, 20.0f, -10.0f};
    v.fov_y = 0.5f;
    s.views.push_back(v);
    return s;
}

}  // namespace

namespace {

// A group with a start point and no edit, no layer, no view: the plain case of the manifest.
spade::scene::SceneDesc plain_group_scene() {
    namespace sc = spade::scene;
    const auto world = spade::load_world_file(scenes_dir() / "gate.world.yaml");
    sc::SceneDesc s;
    s.name = "plain_group";
    s.world.file = "gate.world.yaml";
    s.world.hash = sc::world_hash(*world).value();
    sc::SceneGroup g;
    g.name = "slalom";
    g.source = "default:group.slalom";
    g.source_hash = "sha256:" + std::string(64, 'a');
    g.pose.position = {0.0f, 0.0f, 4.0f};
    for (const char* name : {"pole_1", "pole_2"}) {
        g.members.push_back(collider_only(name, {name[5] == '1' ? -1.5f : 1.5f, 1.0f, name[5] == '1' ? 0.0f : 3.0f}));
        g.members.back().source = "default:object.pole";
        g.members.back().source_hash = "sha256:" + std::string(64, 'd');
    }
    sc::SceneSpawn start;
    start.name = "start";
    start.pose.position = {0.0f, 0.25f, -1.0f};
    g.spawns.push_back(start);
    s.groups.push_back(g);
    return s;
}

}  // namespace

// C25: the two manifest exchanges are golden files (replayed by EveryGoldenExchangeReplays). A missing one fails here with the exact file it should hold, written from the
// live answer, so the file is checked in by reading it once and then replayed against the library for good.
TEST(LibraryC, TheGroupManifestGoldensExist) {
    namespace sc = spade::scene;
    struct Golden {
        const char* file;
        const char* description;
        sc::SceneDesc scene;
    };
    const Golden goldens[] = {
        {"compose_12_group_manifest.json", "a scene with a group and its start point composes: one row per member named <group>/<member> at its world pose, the group's list, no views, no edited member", plain_group_scene()},
        {"compose_13_edited_member_and_views.json", "a group with an edited member, layers and a view: edited is true on exactly the member with a source_pose, layers on the rows, the views come back", v7_scene()},
    };
    for (const Golden& g : goldens) {
        if (fs::exists(fixtures() / g.file)) continue;
        const Exchange ex = compose_call(sc::scene_to_yaml(g.scene).value());
        Json golden = Json::object();
        golden["description"] = g.description;
        golden["open"] = Json{{"roots", Json::array({Json{{"name", "default"}, {"path", generic(fixtures() / "roots" / "default")}}})}};
        golden["op"] = "compose";
        golden["request"] = compose_request(sc::scene_to_yaml(g.scene).value());
        golden["rc"] = ex.rc;
        golden["response"] = ex.response;
        ADD_FAILURE() << g.file << " is missing; it should hold:\n<<<GOLDEN\n" << replace_all(golden.dump(1), generic(fixtures()), "$FIXTURES") << "\nGOLDEN>>>";
    }
}

TEST(LibraryC, ComposeManifestCarriesGroupsLayersAndViews) {
    namespace sc = spade::scene;
    const sc::SceneDesc scene = v7_scene();
    const std::string text = sc::scene_to_yaml(scene).value();
    const Exchange ex = compose_call(text);
    ASSERT_EQ(ex.rc, 0) << ex.response.dump(2);
    const Json& result = ex.response.at("result");
    const Json& rows = result.at("manifest").at("placed");
    ASSERT_EQ(rows.size(), 3u);
    for (const Json& row : rows) {
        for (const char* key : {"name", "kind", "id", "group", "source", "source_hash", "pose", "label", "layer", "edited"}) EXPECT_TRUE(row.contains(key)) << key;
        EXPECT_EQ(row.size(), 10u) << row.dump();
    }
    EXPECT_EQ(rows[0].at("name"), "top");
    EXPECT_TRUE(rows[0].at("group").is_null());
    EXPECT_TRUE(rows[0].at("source").is_null());
    EXPECT_TRUE(rows[0].at("id").is_null());
    EXPECT_EQ(rows[0].at("edited"), false);
    EXPECT_EQ(rows[0].at("layer"), 3);

    EXPECT_EQ(rows[1].at("name"), "track/one");
    EXPECT_EQ(rows[1].at("group"), "track");
    EXPECT_EQ(rows[1].at("source"), "default:object.gate");
    EXPECT_EQ(rows[1].at("id"), "default:object.gate");
    EXPECT_EQ(rows[1].at("source_hash"), "sha256:" + std::string(64, 'c'));
    EXPECT_EQ(rows[1].at("edited"), false);
    EXPECT_EQ(rows[1].at("layer"), 9);
    EXPECT_EQ(rows[2].at("edited"), true) << "a member with a source_pose";
    EXPECT_TRUE(rows[2].at("layer").is_null());

    // the row's pose is the FINAL world pose compose used
    for (std::size_t i = 0; i < 2; ++i) {
        const spade::SdfPose want = sc::compose_group_pose(scene.groups[0].pose, scene.groups[0].members[i].pose);
        const Json& pos = rows[i + 1].at("pose").at("pos");
        EXPECT_FLOAT_EQ(pos[0].get<float>(), want.position.x) << i;
        EXPECT_FLOAT_EQ(pos[1].get<float>(), want.position.y) << i;
        EXPECT_FLOAT_EQ(pos[2].get<float>(), want.position.z) << i;
        EXPECT_FLOAT_EQ(rows[i + 1].at("pose").at("scale").get<float>(), want.scale) << i;
    }

    const Json& groups = result.at("manifest").at("groups");
    ASSERT_EQ(groups.size(), 1u);
    EXPECT_EQ(groups[0].at("name"), "track");
    EXPECT_EQ(groups[0].at("source"), "default:group.gate_ring");
    EXPECT_FLOAT_EQ(groups[0].at("pose").at("pos")[0].get<float>(), 10.0f);
    EXPECT_EQ(groups[0].size(), 3u);

    // the views come back, untouched by compose
    ASSERT_TRUE(result.contains("views"));
    ASSERT_EQ(result.at("views").size(), 1u);
    EXPECT_EQ(result.at("views")[0].at("name"), "overview");
    EXPECT_FLOAT_EQ(result.at("views")[0].at("fov_y").get<float>(), 0.5f);
    EXPECT_TRUE(result.at("views")[0].at("follow").is_null());
    EXPECT_FLOAT_EQ(result.at("views")[0].at("pose").at("pos")[1].get<float>(), 20.0f);

    // views take no capacity and move no hash: the same scene without them composes to the same world text
    sc::SceneDesc no_views = scene;
    no_views.views.clear();
    const Exchange without = compose_call(sc::scene_to_yaml(no_views).value());
    ASSERT_EQ(without.rc, 0) << without.response.dump(2);
    EXPECT_EQ(without.response.at("result").at("world_yaml"), result.at("world_yaml"));
    EXPECT_FALSE(without.response.at("result").contains("views"));

    // a scene with no group and no view answers as it always did: no `groups`, no `views`, group null and edited false on every row
    const Exchange flat = compose_call(scene_text("flat"));
    ASSERT_EQ(flat.rc, 0);
    EXPECT_FALSE(flat.response.at("result").at("manifest").contains("groups"));
    EXPECT_FALSE(flat.response.at("result").contains("views"));
    for (const Json& row : flat.response.at("result").at("manifest").at("placed")) {
        EXPECT_TRUE(row.at("group").is_null()) << row.dump();
        EXPECT_EQ(row.at("edited"), false);
    }
}

TEST(LibraryC, ASceneRefusalNamesTheDottedFieldOfItsKey) {
    namespace sc = spade::scene;
    const std::string good = sc::scene_to_yaml(v7_scene()).value();
    const auto field_of = [&](const std::string& from, const std::string& to) {
        std::string text = good;
        const std::size_t at = text.find(from);
        EXPECT_NE(at, std::string::npos) << from;
        if (at != std::string::npos) text.replace(at, from.size(), to);
        const Exchange ex = compose_call(text);
        EXPECT_EQ(ex.rc, 1) << from << " -> " << to;
        EXPECT_EQ(ex.response.at("refusal").at("code"), "scene_invalid") << ex.response.dump(2);
        return ex.response.at("refusal").at("field");
    };
    EXPECT_EQ(field_of("layer: 3", "layer: 0"), "assets[0].layer");
    EXPECT_EQ(field_of("layer: 9", "layer: 32"), "groups[0].members[0].layer");
    EXPECT_EQ(field_of("radius: 6", "radius: 0.5"), "groups[0].generator.params.radius") << "a generator parameter, by the validator's path";
    EXPECT_EQ(field_of("fov_y: 0.5", "fov_y: 4"), "views[0].fov_y");
    // a refusal with no key to name still has no field
    std::string nameless = good;
    nameless.replace(nameless.find("name: \"v7\""), 10, "name: \"\"");
    const Exchange ex = compose_call(nameless);
    ASSERT_EQ(ex.rc, 1);
    EXPECT_TRUE(ex.response.at("refusal").at("field").is_null()) << ex.response.dump(2);
}

// The `bounds` op (spade.library/1.2; Test/Docs E11-E16). The roots are the shipped library as "default" and the bounds fixture as "bounds".
namespace {

Json bounds_open() {
    return Json{{"roots", Json::array({Json{{"name", "default"}, {"path", generic(fixtures() / ".." / ".." / ".." / "assets" / "library")}},
                                       Json{{"name", "bounds"}, {"path", generic(fixtures() / "roots" / "bounds")}}})}};
}

Exchange bounds_call(const Json& request) { return run(bounds_open(), "bounds", request); }

Json generator_ref(const std::string& name, Json params) { return Json{{"generator", Json{{"name", name}, {"params", std::move(params)}}}}; }

spade::scene::LibrarySet bounds_roots() {
    namespace sc = spade::scene;
    sc::LibraryRootSpec def;
    def.name = "default";
    def.path = fs::path(SPADE_REPO_DIR) / "assets" / "library";
    sc::LibraryRootSpec fixture;
    fixture.name = "bounds";
    fixture.path = fixtures() / "roots" / "bounds";
    return sc::open_libraries(std::vector<sc::LibraryRootSpec>{def, fixture}).value();
}

float num(const Json& v) { return v.get<float>(); }

}  // namespace

// E16: the minor is 2 on every response, the format is still spade.library/1.
TEST(LibraryC, TheVersionIsFormat1Minor2) {
    const Exchange ex = run(bounds_open(), "hash_text", Json{{"text", "abc"}});
    ASSERT_EQ(ex.rc, 0) << ex.response.dump(2);
    EXPECT_EQ(ex.response.at("format"), "spade.library/1");
    EXPECT_EQ(ex.response.at("minor"), 2);
    const Exchange refused = run(Json(), "no_such_op", Json::object());
    EXPECT_EQ(refused.response.at("minor"), 2) << "a refusal carries it too";
    // a request that names the format still works, with or without a minor
    const Exchange named = run(bounds_open(), "hash_text", Json{{"format", "spade.library/1"}, {"text", "abc"}});
    ASSERT_EQ(named.rc, 0) << named.response.dump(2);
    EXPECT_EQ(named.response.at("result"), ex.response.at("result")) << "the old ops' result is what it was";
}

// E11, E12: the box of an entry through the op, in the entry's own frame, equal to the C++ call bit for bit.
TEST(LibraryC, BoundsOfAnObjectAndAGroupThroughTheOp) {
    namespace sc = spade::scene;
    const sc::LibrarySet set = bounds_roots();
    // the slab, a box of half extents (1, 0.5, 2): the numbers are worked from its collider (the file's pose is not applied), sdf_bounds' padding added to them
    const Exchange slab = bounds_call(Json{{"entry", "bounds:object.slab"}});
    ASSERT_EQ(slab.rc, 0) << slab.response.dump(2);
    const Json& result = slab.response.at("result");
    ASSERT_EQ(result.at("min").size(), 3u);
    const float lo[3] = {-1.0f, -0.5f, -2.0f}, hi[3] = {1.0f, 0.5f, 2.0f};
    for (int a = 0; a < 3; ++a) {
        EXPECT_LE(num(result.at("min")[a]), lo[a]) << a;
        EXPECT_GE(num(result.at("max")[a]), hi[a]) << a;
        EXPECT_NEAR(num(result.at("min")[a]), lo[a], 3.1e-5f) << a;
        EXPECT_NEAR(num(result.at("max")[a]), hi[a], 3.1e-5f) << a;
    }
    EXPECT_EQ(slab.response.at("warnings").size(), 0u);
    EXPECT_EQ(slab.response.at("op"), "bounds");
    // a group: the union, the same floats as the C++ call
    for (const char* id : {"bounds:group.stack", "bounds:group.turned", "default:group.gate_ring"}) {
        const Exchange ex = bounds_call(Json{{"entry", id}});
        ASSERT_EQ(ex.rc, 0) << id << ex.response.dump(2);
        const auto direct = sc::entry_bounds(set, id);
        ASSERT_TRUE(direct.has_value() && direct->box.has_value()) << id;
        for (int a = 0; a < 3; ++a) {
            EXPECT_EQ(num(ex.response.at("result").at("min")[a]), direct->box->min[a]) << id << " min " << a;
            EXPECT_EQ(num(ex.response.at("result").at("max")[a]), direct->box->max[a]) << id << " max " << a;
            EXPECT_LE(num(ex.response.at("result").at("min")[a]), num(ex.response.at("result").at("max")[a]));
        }
    }
}

// E13: a generator ref goes through make_generated: all four answer, the ring's radius sets the box, a bad parameter is the generator's own refusal.
TEST(LibraryC, BoundsOfAGeneratorRef) {
    namespace sc = spade::scene;
    const sc::LibrarySet set = bounds_roots();
    const auto extent = [](const Exchange& ex, int axis) {
        return num(ex.response.at("result").at("max")[axis]) - num(ex.response.at("result").at("min")[axis]);
    };
    const Exchange small = bounds_call(generator_ref("gate_ring", Json{{"count", 8}, {"radius", 10.0}}));
    const Exchange big = bounds_call(generator_ref("gate_ring", Json{{"count", 8}, {"radius", 14.0}}));
    ASSERT_EQ(small.rc, 0) << small.response.dump(2);
    ASSERT_EQ(big.rc, 0) << big.response.dump(2);
    EXPECT_NEAR(extent(big, 0) - extent(small, 0), 8.0f, 1e-4f);
    EXPECT_NEAR(extent(big, 2) - extent(small, 2), 8.0f, 1e-4f);
    const struct {
        const char* name;
        Json params;
    } all[] = {{"gate_ring", Json{{"count", 8}, {"radius", 10.0}}},
               {"figure_eight", Json{{"count", 12}, {"radius", 8.0}}},
               {"slalom", Json{{"count", 6}, {"spacing", 3.0}}},
               {"wall_corridor", Json{{"segments", 4}, {"width", 4.0}}}};
    for (const auto& g : all) {
        const Exchange ex = bounds_call(generator_ref(g.name, g.params));
        ASSERT_EQ(ex.rc, 0) << g.name << ex.response.dump(2);
        sc::SceneGeneratorRef ref;
        ref.name = g.name;
        for (auto it = g.params.begin(); it != g.params.end(); ++it) ref.params.emplace_back(it.key(), it.value().get<double>());
        const auto direct = sc::generated_bounds(set, ref);
        ASSERT_TRUE(direct.has_value() && direct->box.has_value()) << g.name;
        for (int a = 0; a < 3; ++a) {
            EXPECT_EQ(num(ex.response.at("result").at("min")[a]), direct->box->min[a]) << g.name << a;
            EXPECT_EQ(num(ex.response.at("result").at("max")[a]), direct->box->max[a]) << g.name << a;
        }
    }
    // the generator's words, as a refusal not a warning, with the field of the parameter
    const Exchange bad = bounds_call(generator_ref("gate_ring", Json{{"count", 8}, {"radius", 0.5}}));
    ASSERT_EQ(bad.rc, 1) << bad.response.dump(2);
    EXPECT_EQ(bad.response.at("refusal").at("code"), "invalid_generator");
    EXPECT_EQ(bad.response.at("refusal").at("field"), "generator.params.radius");
    EXPECT_NE(bad.response.at("refusal").at("message").get<std::string>().find("ring radius"), std::string::npos);
    const Exchange unknown = bounds_call(generator_ref("no_such", Json{{"count", 8}}));
    ASSERT_EQ(unknown.rc, 1);
    EXPECT_EQ(unknown.response.at("refusal").at("code"), "invalid_generator");
    EXPECT_EQ(unknown.response.at("refusal").at("field"), "generator.name");
}

// E14: no box is an answer with a warning, never a refusal; the rest are refusals with their codes.
TEST(LibraryC, BoundsAnswersNoneWithAWarningAndRefusesTheRest) {
    const auto warning_code = [](const Exchange& ex) { return ex.response.at("warnings")[0].at("code").get<std::string>(); };
    const Exchange ghost = bounds_call(Json{{"entry", "bounds:object.ghost"}});
    ASSERT_EQ(ghost.rc, 0) << ghost.response.dump(2);
    EXPECT_TRUE(ghost.response.at("result").at("min").is_null());
    EXPECT_TRUE(ghost.response.at("result").at("max").is_null());
    ASSERT_EQ(ghost.response.at("warnings").size(), 1u);
    EXPECT_EQ(warning_code(ghost), "no_bounds");
    EXPECT_EQ(ghost.response.at("warnings")[0].at("severity"), "warning");
    EXPECT_EQ(ghost.response.at("warnings")[0].at("id"), "bounds:object.ghost");
    // the mesh and opaque entries too
    for (const char* id : {"bounds:mesh.body", "bounds:gateset.gates", "bounds:group.hollow"}) {
        const Exchange ex = bounds_call(Json{{"entry", id}});
        ASSERT_EQ(ex.rc, 0) << id << ex.response.dump(2);
        EXPECT_TRUE(ex.response.at("result").at("min").is_null()) << id;
        EXPECT_EQ(warning_code(ex), "no_bounds") << id;
    }
    // a group with some members unknown: the known members' box and bounds_partial naming the skipped one
    const Exchange mixed = bounds_call(Json{{"entry", "bounds:group.mixed"}});
    ASSERT_EQ(mixed.rc, 0) << mixed.response.dump(2);
    EXPECT_FALSE(mixed.response.at("result").at("min").is_null());
    ASSERT_EQ(mixed.response.at("warnings").size(), 1u);
    EXPECT_EQ(warning_code(mixed), "bounds_partial");
    EXPECT_NE(mixed.response.at("warnings")[0].at("message").get<std::string>().find("'g'"), std::string::npos);
    // refusals
    const struct {
        const char* id;
        const char* code;
    } refused[] = {{"bounds:object.no_such", "entry_not_found"}, {"object.gate", "bare_id"},        {"nowhere:object.gate", "root_not_loaded"},
                   {"bounds:object.plane", "unbounded"},        {"bounds:group.planar", "unbounded"}, {"default:world.open_field", "invalid_entry"}};
    for (const auto& r : refused) {
        const Exchange ex = bounds_call(Json{{"entry", r.id}});
        ASSERT_EQ(ex.rc, 1) << r.id << ex.response.dump(2);
        EXPECT_EQ(ex.response.at("ok"), false) << r.id;
        EXPECT_EQ(ex.response.at("refusal").at("code"), r.code) << r.id;
    }
}

// E11: exactly one of `entry` and `generator`, one entry per call, no other key.
TEST(LibraryC, BoundsRequestShape) {
    const auto refused = [](const Json& request, const char* field) {
        const Exchange ex = bounds_call(request);
        EXPECT_EQ(ex.rc, 1) << request.dump();
        if (ex.rc != 1) return;
        EXPECT_EQ(ex.response.at("refusal").at("code"), "invalid_request") << request.dump();
        EXPECT_EQ(ex.response.at("refusal").at("field"), field) << request.dump();
    };
    refused(Json::object(), "entry");
    refused(Json{{"entry", Json::array({"bounds:object.slab", "bounds:object.flat"})}}, "entry");
    refused(Json{{"entry", "bounds:object.slab"}, {"generator", Json{{"name", "slalom"}, {"params", Json{{"count", 6}, {"spacing", 3.0}}}}}}, "generator");
    refused(Json{{"entry", "bounds:object.slab"}, {"pose", Json::array({0, 0, 0})}}, "pose");
    refused(Json{{"generator", Json{{"name", "slalom"}}}}, "generator.params");
}

// E15: the goldens for the op. A missing file fails here with the text it should hold, written from the live answer; once checked in, EveryGoldenExchangeReplays replays it.
TEST(LibraryC, TheBoundsGoldensExist) {
    const Json ring = Json{{"count", 8}, {"radius", 10.0}};
    const struct {
        const char* file;
        const char* description;
        Json request;
    } cases[] = {
        {"bounds_01_object_slab.json", "the box of an object: a slab of half extents (1, 0.5, 2), in the entry's own frame (the file's pose is not applied), with sdf_bounds' padding", Json{{"entry", "bounds:object.slab"}}},
        {"bounds_02_group_stack.json", "a group of two slabs that only translate: the union", Json{{"entry", "bounds:group.stack"}}},
        {"bounds_03_group_gate_ring.json", "a shipped group: the starter gate ring", Json{{"entry", "default:group.gate_ring"}}},
        {"bounds_04_generator_gate_ring.json", "a generator ref: a ring of 8 gates at radius 10", generator_ref("gate_ring", ring)},
        {"bounds_05_generator_figure_eight.json", "a generator ref: a figure-eight of 12 gates at radius 8", generator_ref("figure_eight", Json{{"count", 12}, {"radius", 8.0}})},
        {"bounds_06_generator_slalom.json", "a generator ref: 6 poles 3 m apart", generator_ref("slalom", Json{{"count", 6}, {"spacing", 3.0}})},
        {"bounds_07_generator_wall_corridor.json", "a generator ref: 4 wall pairs, 4 m clear width", generator_ref("wall_corridor", Json{{"segments", 4}, {"width", 4.0}})},
        {"bounds_08_visual_only_object.json", "an object with no collider: ok, no box, one no_bounds warning (not a refusal)", Json{{"entry", "bounds:object.ghost"}}},
        {"bounds_09_partial_group.json", "a group with a visual-only member: the known member's box and a bounds_partial warning naming the skipped one", Json{{"entry", "bounds:group.mixed"}}},
        {"bounds_10_unknown_id.json", "an id that is not there is entry_not_found", Json{{"entry", "bounds:object.no_such"}}},
        {"bounds_11_bad_generator_parameter.json", "a bad parameter is the generator's own refusal, by its field", generator_ref("gate_ring", Json{{"count", 8}, {"radius", 0.5}})},
        {"bounds_12_two_entries.json", "one entry per call: a list is invalid_request", Json{{"entry", Json::array({"bounds:object.slab", "bounds:object.flat"})}}},
        {"bounds_13_both_keys.json", "exactly one of entry and generator: both is invalid_request", Json{{"entry", "bounds:object.slab"}, {"generator", Json{{"name", "gate_ring"}, {"params", ring}}}}},
        {"bounds_14_unbounded_plane.json", "a plane collider fills half of space: refused unbounded", Json{{"entry", "bounds:object.plane"}}},
        {"bounds_15_world_entry.json", "a world entry has no placing box: invalid_entry", Json{{"entry", "default:world.open_field"}}},
        {"bounds_16_mesh_entry.json", "a mesh entry: no box known yet, one no_bounds warning", Json{{"entry", "bounds:mesh.body"}}},
        {"bounds_18_model.json", "a model: the union of its parts' boxes through their mounts (two box parts, one mounted turned a quarter)", Json{{"entry", "bounds:model.duo"}}},
        {"bounds_19_drone_with_a_model_file.json", "a drone entry with a model file answers its model's box", Json{{"entry", "bounds:drone.duo"}}},
        {"bounds_20_part_entry.json", "a part entry: no box known yet, one no_bounds warning", Json{{"entry", "default:part.motor.cf_7x16_coreless"}}},
        {"bounds_17_turned_group.json", "a group whose member is turned a quarter and scaled 2: the box of the turned corners", Json{{"entry", "bounds:group.turned"}}},
    };
    for (const auto& c : cases) {
        if (fs::exists(fixtures() / c.file)) continue;
        const Exchange ex = bounds_call(c.request);
        const std::string here = generic(fixtures());
        Json golden = Json::object();
        golden["description"] = c.description;
        golden["open"] = Json::parse(replace_all(bounds_open().dump(), here, "$FIXTURES"));
        golden["op"] = "bounds";
        golden["request"] = c.request;
        golden["rc"] = ex.rc;
        golden["response"] = ex.response;
        ADD_FAILURE() << c.file << " is missing; it should hold:\n<<<GOLDEN\n" << replace_all(golden.dump(1), here, "$FIXTURES") << "\nGOLDEN>>>";
    }
}

// C10. Covered: every response carries minor 1 (the existing goldens carry it, and nothing else of theirs moved).
TEST(LibraryC, EveryResponseCarriesTheMinorTwo) {
    for (const fs::path& file : golden_files()) {
        EXPECT_EQ(load_golden(file).at("response").at("minor"), 2) << file.filename().string();
    }
}

}  // namespace

// ---- realistic materials (MK3, MK4, MK5): the C side is a thin wrapper, so a material's keys travel inside the scene, world and object TEXTS and no JSON answer has a material row ----
namespace {

namespace sc = spade::scene;

// A scene over gate.world.yaml with a pbr material and a carbon one (the palette gains both) and one asset.
sc::SceneDesc materials_scene() {
    const auto world = spade::load_world_file(scenes_dir() / "gate.world.yaml");
    sc::SceneDesc s;
    s.name = "materials";
    s.world.file = "gate.world.yaml";
    s.world.hash = sc::world_hash(*world).value();
    spade::MaterialDesc paint;
    paint.name = "paint";
    paint.base_color = glm::vec4(0.5f, 0.5f, 0.5f, 1.0f);
    paint.pbr = spade::PbrDesc{0.75f, 0.125f};
    spade::MaterialDesc weave;
    weave.name = "weave";
    weave.base_color = glm::vec4(0.0625f, 0.0625f, 0.0625f, 1.0f);
    spade::SurfacePatternDesc carbon;
    carbon.kind = spade::SurfacePatternKind::carbon;
    carbon.colour_a = glm::vec3(0.0625f);
    carbon.colour_b = glm::vec3(0.125f, 0.125f, 0.140625f);
    carbon.scale_m = 0.25f;
    weave.pattern = carbon;
    weave.pbr = spade::PbrDesc{0.5f, 0.25f};
    s.materials = {paint, weave};
    s.assets.push_back(collider_only("block", {0.0f, 1.0f, 3.0f}));
    return s;
}

Json default_root_open() { return Json{{"roots", Json::array({Json{{"name", "default"}, {"path", generic(fixtures() / "roots" / "default")}}})}}; }

std::string world_text_with_pbr(const std::string& flow) {
    spade::Capacities caps;
    caps.bodies = 2;
    caps.force_elements = 4;
    caps.sensors = 2;
    caps.contacts = 1;
    spade::MaterialDesc paint;
    paint.name = "paint";
    paint.pbr = spade::PbrDesc{0.5f, 0.25f};
    spade::WorldBuilder b;
    b.name("w").capacities(caps).plane(glm::vec3(0.0f, 1.0f, 0.0f), 0.0f).material(paint);
    const std::string text = spade::world_to_yaml(b.build().value()).value();
    const std::string good = "pbr: {metallic: 0.5, roughness: 0.25}";
    return replace_all(text, good, "pbr: " + flow);
}

std::string object_text_with_pbr(const std::string& flow) {
    sc::ObjectFile file;
    file.object = collider_only("ball", {0.0f, 0.5f, 0.0f});
    file.object.collider_materials = {"paint"};
    file.object.visual = {"props/ball", "paint"};
    spade::MaterialDesc paint;
    paint.name = "paint";
    paint.pbr = spade::PbrDesc{0.5f, 0.25f};
    file.materials = {paint};
    return replace_all(sc::object_to_yaml(file).value(), "pbr: {metallic: 0.5, roughness: 0.25}", "pbr: " + flow);
}

}  // namespace

TEST(LibraryC, TheMaterialGoldensExist) {
    struct Golden {
        const char* file;
        const char* description;
        std::string op;
        Json request;
    };
    const Golden goldens[] = {
        {"compose_14_pbr_and_carbon_materials.json",
         "a scene whose materials carry a pbr and a carbon pattern composes: world_yaml is the composed world at version 6 with both keys written, the manifest is the same shape as ever (no material row)",
         "compose", compose_request(sc::scene_to_yaml(materials_scene()).value())},
        {"compose_15_scene_bad_pbr.json",
         "a scene whose material's pbr is out of range is refused as scene_invalid, and the refusal's field is the material's whole key path (without the leading scene.), not just materials[0]",
         "compose",
         compose_request(replace_all(sc::scene_to_yaml(materials_scene()).value(), "pbr: {metallic: 0.75, roughness: 0.125}", "pbr: {metallic: 1.5, roughness: 0.125}"))},
        {"validate_07_world_bad_metallic.json", "a world whose material's pbr.metallic is out of range is an answered result: one issue whose path names the material and the key, with its line and column", "validate",
         Json{{"as", "world"}, {"text", world_text_with_pbr("{metallic: 1.5, roughness: 0.25}")}}},
        {"validate_08_world_bad_roughness.json", "a world whose material's pbr.roughness is under the 0.04 floor: one issue naming the material and the key", "validate",
         Json{{"as", "world"}, {"text", world_text_with_pbr("{metallic: 0.5, roughness: 0.01}")}}},
        {"validate_09_object_pbr_missing_key.json", "an object whose material's pbr lacks metallic: one issue naming the material and the missing key", "validate",
         Json{{"as", "object"}, {"text", object_text_with_pbr("{roughness: 0.25}")}}},
    };
    for (const Golden& g : goldens) {
        if (fs::exists(fixtures() / g.file)) continue;
        const Exchange ex = run(default_root_open(), g.op, g.request);
        Json golden = Json::object();
        golden["description"] = g.description;
        golden["open"] = default_root_open();
        golden["op"] = g.op;
        golden["request"] = g.request;
        golden["rc"] = ex.rc;
        golden["response"] = ex.response;
        ADD_FAILURE() << g.file << " is missing; it should hold:\n<<<GOLDEN\n" << replace_all(golden.dump(1), generic(fixtures()), "$FIXTURES") << "\nGOLDEN>>>";
    }
}

// MK5. A client built for minor 2 reads an answer that carries pbr and carbon: nothing in the JSON moved.
TEST(LibraryC, NoAnswerCarriesAMaterialRow) {
    const Exchange ex = run(default_root_open(), "compose", compose_request(sc::scene_to_yaml(materials_scene()).value()));
    ASSERT_EQ(ex.rc, 0) << ex.response.dump(2);
    EXPECT_EQ(ex.response.at("format"), "spade.library/1");
    EXPECT_EQ(ex.response.at("minor"), 2);
    EXPECT_EQ(std::string(spade_lib_version()), "spade.library/1.2");
    const std::string world_yaml = ex.response.at("result").at("world_yaml").get<std::string>();
    EXPECT_NE(world_yaml.find("world_version: 6"), std::string::npos);
    EXPECT_NE(world_yaml.find("pbr: {metallic: 0.75, roughness: 0.125}"), std::string::npos);
    EXPECT_NE(world_yaml.find("pattern: {kind: carbon,"), std::string::npos);
    // the result's keys are the ones of every compose
    const Exchange plain = run(default_root_open(), "compose", compose_request(scene_text("flat")));
    ASSERT_EQ(plain.rc, 0) << plain.response.dump(2);
    std::set<std::string> with_materials, without;
    for (const auto& [key, value] : ex.response.at("result").items()) with_materials.insert(key);
    for (const auto& [key, value] : plain.response.at("result").items()) without.insert(key);
    EXPECT_EQ(with_materials, without);
    // and no key anywhere is a material, a pbr or a pattern
    std::vector<std::string> keys;
    std::vector<const Json*> stack = {&ex.response};
    while (!stack.empty()) {
        const Json* j = stack.back();
        stack.pop_back();
        if (j->is_object()) {
            for (const auto& [key, value] : j->items()) {
                keys.push_back(key);
                stack.push_back(&value);
            }
        } else if (j->is_array()) {
            for (const Json& v : *j) stack.push_back(&v);
        }
    }
    for (const char* banned : {"materials", "material", "pbr", "pattern", "metallic", "roughness"}) {
        EXPECT_EQ(std::count(keys.begin(), keys.end(), std::string(banned)), 0) << "an answer key named " << banned;
    }
}
