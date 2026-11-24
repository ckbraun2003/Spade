// test_solid_tile_map.cpp -- the sparse solid store packs a dense SolidField and changes no number (O190 Phase 0, the sparse piece).
//
// Design: docs/design/physics/plans/2026-11-22-phase0-sparse-solid-field.md, sections 2 and 3, tests 1 and 2. "One rule: a face in a tile with no solid reads the
// DEFAULT the dense array would hold there, exactly", and a face in an allocated tile reads the dense value, as bits.
//
// WRITTEN RED FIRST against a packer that allocates no tile (every face reads the default), so each test below fails on behaviour: the first face that holds a
// solid reads open. The bytes budget is the design's, quoted and fixed BEFORE the packer exists (section 3, test 2): "The film's box (268 x 424 x 268) with the
// OpenFrame-5F's four motor cylinders and an arm box each: the packed bytes a cell must be at most 2.5 (the dense: 51)." The design's own estimate is "about 1.5 B".
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <bit>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <limits>
#include <string>
#include <vector>

#include "airflow_solid_shapes.hpp"
#include <glm/gtc/quaternion.hpp>

#include "physics/airflow/fluid_step.hpp"
#include "physics/airflow/solid_tiles.hpp"
#include "physics/airflow/solids.hpp"
#include "scene/model_file.hpp"
#include "state/layout.hpp"
#include "vehicles/airflow_solids.hpp"
#include "vehicles/part_pose.hpp"

namespace {

using namespace spade::physics::airflow;
using spade::Result;
using airflow_test::Kind;
using airflow_test::Scene;
using airflow_test::Shape;

[[nodiscard]] SolidField built(const GridShape& shape, const Scene& scene, std::array<bool, 3> periodic = {},
                               std::vector<SolidPart> parts_override = {}) {
    SolidField f = *make_solid_field(shape);
    const std::vector<SolidPart> parts = parts_override.empty() ? scene.parts() : parts_override;
    const Result<void> ok = build_solids(f, shape, periodic, parts, scene.sampler());
    EXPECT_TRUE(ok.has_value()) << (ok ? "" : ok.error().context);
    return f;
}

[[nodiscard]] std::size_t face_index(const GridShape& s, uint32_t c, uint32_t i, uint32_t j, uint32_t k) {
    return c == 0 ? u_index(s, i, j, k) : (c == 1 ? v_index(s, i, j, k) : w_index(s, i, j, k));
}

[[nodiscard]] std::array<uint32_t, 3> dims_of(const GridShape& s, uint32_t c) {
    return {s.nx + (c == 0 ? 1u : 0u), s.ny + (c == 1 ? 1u : 0u), s.nz + (c == 2 ? 1u : 0u)};
}

[[nodiscard]] bool is_default(const SolidField& f, uint32_t c, std::size_t at) {
    return std::bit_cast<uint32_t>(f.theta[c][at]) == std::bit_cast<uint32_t>(1.0f) && std::bit_cast<uint32_t>(f.wall[c][at]) == 0u &&
           std::bit_cast<uint32_t>(f.phi[c][at]) == std::bit_cast<uint32_t>(std::numeric_limits<float>::max()) && f.link[c][at] == kNoWallLinks &&
           f.layer[c][at] == 0u;
}

// Every face of every component through the host mirror of the accessor, the five values compared AS BITS with the dense field's. Returns the number of
// faces that differ; `first` names the first one.
struct Comparison {
    uint64_t faces = 0;
    uint64_t non_default = 0;  // dense faces that hold a solid (not all five defaults)
    uint64_t different = 0;
    std::string first;
};

[[nodiscard]] Comparison compare_all(const SolidField& dense, const SolidTileMap& map, const GridShape& s) {
    Comparison out;
    for (uint32_t c = 0; c < 3; ++c) {
        const std::array<uint32_t, 3> d = dims_of(s, c);
        for (uint32_t k = 0; k < d[2]; ++k) {
            for (uint32_t j = 0; j < d[1]; ++j) {
                for (uint32_t i = 0; i < d[0]; ++i) {
                    const std::size_t at = face_index(s, c, i, j, k);
                    const SolidFaceValue v = map.face(c, i, j, k);
                    ++out.faces;
                    if (!is_default(dense, c, at)) ++out.non_default;
                    const bool same = std::bit_cast<uint32_t>(v.theta) == std::bit_cast<uint32_t>(dense.theta[c][at]) &&
                                      std::bit_cast<uint32_t>(v.wall) == std::bit_cast<uint32_t>(dense.wall[c][at]) &&
                                      std::bit_cast<uint32_t>(v.phi) == std::bit_cast<uint32_t>(dense.phi[c][at]) && v.link == dense.link[c][at] &&
                                      v.layer == dense.layer[c][at];
                    if (!same && out.different++ == 0) {
                        out.first = "component " + std::to_string(c) + " face (" + std::to_string(i) + "," + std::to_string(j) + "," + std::to_string(k) +
                                    "): dense theta bits " + std::to_string(std::bit_cast<uint32_t>(dense.theta[c][at])) + " wall bits " +
                                    std::to_string(std::bit_cast<uint32_t>(dense.wall[c][at])) + " phi bits " +
                                    std::to_string(std::bit_cast<uint32_t>(dense.phi[c][at])) + " link " + std::to_string(dense.link[c][at]) + " layer " +
                                    std::to_string(dense.layer[c][at]) + "; sparse theta bits " + std::to_string(std::bit_cast<uint32_t>(v.theta)) +
                                    " wall bits " + std::to_string(std::bit_cast<uint32_t>(v.wall)) + " phi bits " +
                                    std::to_string(std::bit_cast<uint32_t>(v.phi)) + " link " + std::to_string(v.link) + " layer " + std::to_string(v.layer);
                    }
                }
            }
        }
    }
    return out;
}

// The tiles that hold a solid, counted from the dense field alone (the packer's rule, restated independently): a tile is allocated when ANY of its faces
// differs from the default in ANY of the five arrays.
[[nodiscard]] uint32_t tiles_holding_a_solid(const SolidField& dense, const GridShape& s) {
    uint32_t total = 0;
    for (uint32_t c = 0; c < 3; ++c) {
        const std::array<uint32_t, 3> d = dims_of(s, c);
        const std::array<uint32_t, 3> n = {(d[0] + 7u) / 8u, (d[1] + 7u) / 8u, (d[2] + 7u) / 8u};
        for (uint32_t tk = 0; tk < n[2]; ++tk) {
            for (uint32_t tj = 0; tj < n[1]; ++tj) {
                for (uint32_t ti = 0; ti < n[0]; ++ti) {
                    bool any = false;
                    for (uint32_t k = tk * 8; k < std::min(d[2], tk * 8 + 8) && !any; ++k) {
                        for (uint32_t j = tj * 8; j < std::min(d[1], tj * 8 + 8) && !any; ++j) {
                            for (uint32_t i = ti * 8; i < std::min(d[0], ti * 8 + 8); ++i) {
                                if (!is_default(dense, c, face_index(s, c, i, j, k))) {
                                    any = true;
                                    break;
                                }
                            }
                        }
                    }
                    if (any) ++total;
                }
            }
        }
    }
    return total;
}

void expect_packs_exactly(const SolidField& dense, const GridShape& s, const std::string& what) {
    const Result<SolidTileMap> map = pack_solid_tiles(dense, s);
    ASSERT_TRUE(map.has_value()) << what << ": " << (map ? "" : map.error().context);
    const Comparison cmp = compare_all(dense, *map, s);
    EXPECT_GT(cmp.non_default, 0u) << what << ": the scene must put at least one solid face on the grid";
    EXPECT_EQ(cmp.different, 0u) << what << ": " << cmp.different << " of " << cmp.faces << " faces differ from the dense field; the first: " << cmp.first;
    EXPECT_EQ(map->slots, tiles_holding_a_solid(dense, s)) << what << ": a tile is allocated exactly when one of its faces differs from the default";
}

// Test 1 (design section 3): the scenes of test_airflow_solids.cpp (a sphere, a box, a hull-like wedge, a sheet, a two-part mix, a periodic axis), on grids
// whose sizes are NOT multiples of 8 so the last tile of every axis is partial.
TEST(SolidTileMap, EveryFaceReadsWhatTheDenseFieldHolds) {
    {
        const GridShape s{20, 18, 13, 1.0f};
        Scene scene;
        scene.shapes.push_back(Shape{.name = "ball", .kind = Kind::sphere, .centre = {10.0f, 9.0f, 6.5f}, .radius = 4.0f, .min_feature = 8.0f});
        expect_packs_exactly(built(s, scene), s, "a sphere");
    }
    {
        const GridShape s{20, 18, 13, 1.0f};
        Scene scene;  // turning, so the wall velocity is nonzero in the faces it owns
        scene.shapes.push_back(Shape{.name = "block", .kind = Kind::box, .centre = {6.3f, 5.2f, 4.1f}, .half = {3.0f, 2.5f, 3.5f},
                                     .omega = {0.0f, 0.0f, 1.0f}, .min_feature = 5.0f});
        expect_packs_exactly(built(s, scene), s, "a turning box");
    }
    {
        const GridShape s{80, 12, 40, 1.0f};  // 12 = 8 + 4 in y: a partial tile; the wedge of AirflowSolidsSafeguard.AThirtyDegreeWedgesTipIsAnnounced
        Scene scene;
        scene.shapes.push_back(Shape{.name = "wedge", .kind = Kind::wedge_y, .centre = {8.0f, 6.0f, 20.0f}, .half = {64.0f, 4.0f, 0.0f},
                                     .radius = 0.26179939f, .min_feature = 4.0f});
        expect_packs_exactly(built(s, scene), s, "a thirty-degree wedge");
    }
    {
        const GridShape s{20, 18, 13, 1.0f};
        Scene scene;  // two parts, the lower index winning a tie
        scene.shapes.push_back(Shape{.name = "ball", .kind = Kind::sphere, .centre = {5.0f, 9.0f, 6.5f}, .radius = 3.0f, .min_feature = 6.0f});
        scene.shapes.push_back(Shape{.name = "block", .kind = Kind::box, .centre = {14.5f, 9.0f, 6.5f}, .half = {3.0f, 4.0f, 4.0f}, .min_feature = 6.0f});
        expect_packs_exactly(built(s, scene), s, "a sphere and a box");
    }
    {
        const GridShape s{32, 8, 8, 1.0f};  // a sheet 0.25 dx thick across a periodic channel (AirflowSolids.ASheetClosesExactlyOneFacePlane)
        Scene scene;
        scene.shapes.push_back(Shape{.name = "plate", .kind = Kind::box, .centre = {16.5f, 4.0f, 4.0f}, .half = {0.125f, 20.0f, 20.0f}, .min_feature = 0.25f});
        std::vector<SolidPart> parts = scene.parts();
        parts[0].box_min = glm::vec3(16.375f, 0.0f, 0.0f);
        parts[0].box_max = glm::vec3(16.625f, 8.0f, 8.0f);
        parts[0].extent = glm::vec3(0.25f, 8.0f, 8.0f);
        expect_packs_exactly(built(s, scene, {true, true, true}, parts), s, "a sheet across a periodic channel");
    }
    {
        const GridShape s{20, 18, 13, 1.0f};  // a periodic axis with a part clear of the seam
        Scene scene;
        scene.shapes.push_back(Shape{.name = "ball", .kind = Kind::sphere, .centre = {10.0f, 9.0f, 6.5f}, .radius = 3.5f, .min_feature = 7.0f});
        expect_packs_exactly(built(s, scene, {true, false, false}), s, "a sphere on a grid periodic in x");
    }
}

// The library's reference quad, its ten real parts as solids at 4 mm in a 96 x 32 x 96 box (tests/solid_drone_rig.hpp's recipe, without the stepping): real thin
// parts, wall crossings and free-slip layers that no analytic scene above has. The lead asked for the FPV solids; the 5-inch FPV at 1.25 mm is a 17 M-cell,
// 4 GB opt-in run (test_airflow_fpv_solids.cpp) and LiveRun hands out no SolidField, so this is the repo's cheap real-airframe rig.
[[nodiscard]] std::string library_quad_solids(SolidField& out, GridShape& shape) {
    namespace vh = spade::vehicles;
    const std::filesystem::path file = std::filesystem::path(SPADE_ASSETS_DIR) / "library" / "drones" / "reference_quad.model.yaml";
    auto loaded = spade::scene::load_model_file(file);
    if (!loaded) return "the library quad: " + loaded.error().context;
    shape = GridShape{96, 32, 96, 0.004f};
    constexpr float kWind = 3.0f;
    const glm::vec3 origin = -0.5f * shape.dx * glm::vec3(96.0f, 32.0f, 96.0f);
    DomainBc bc;
    bc.ambient = glm::vec3(kWind, 0.0f, 0.0f);
    const FluidConfig cfg{.rho = 1.225f, .nu = 0.0f, .h = 0.5f * shape.dx / kWind, .n_v = kSolidsCgIterations, .interior = SolidInterior::extrapolate};
    spade::BodyState body{};
    body.pos = glm::vec3(0.0f);
    body.orient = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
    const std::array<float, 4> still{};
    auto posed = vh::posed_parts(loaded->model, body, still, still, vh::PartFilter::rigid_only);
    if (!posed) return "posed_parts: " + posed.error().context;
    auto grid = make_grid(shape, bc);
    if (!grid) return "make_grid: " + grid.error().context;
    MacGrid& g = *grid;
    std::fill(g.u.begin(), g.u.end(), kWind);
    auto scratch = make_fluid_scratch(g, bc, cfg);
    if (!scratch) return "make_fluid_scratch: " + scratch.error().context;
    FluidScratch& fs = *scratch;
    const vh::AirflowSolids solids(loaded->model, *posed, origin);  // outlives set_solids()
    auto parts = solids.parts();
    if (!parts) return "the airframe's solid parts: " + parts.error().context;
    if (auto set = set_solids(fs, g, bc, *parts, solids.sampler()); !set) return "set_solids: " + set.error().context;
    out = fs.solids;
    return {};
}

TEST(SolidTileMap, EveryFaceOfTheLibraryQuadsSolidsReadsWhatTheDenseFieldHolds) {
    SolidField dense;
    GridShape shape;
    const std::string why = library_quad_solids(dense, shape);
    ASSERT_TRUE(why.empty()) << why;
    expect_packs_exactly(dense, shape, "the library quad's parts at 4 mm");
}

TEST(SolidTileMap, AFullyOpenGridAllocatesNoTile) {
    const GridShape s{20, 18, 13, 1.0f};
    const SolidField open = *make_solid_field(s);
    const Result<SolidTileMap> map = pack_solid_tiles(open, s);
    ASSERT_TRUE(map.has_value()) << map.error().context;
    EXPECT_EQ(map->slots, 0u);
    for (uint32_t c = 0; c < 3; ++c) {
        for (const uint32_t entry : map->directory[c]) EXPECT_EQ(entry, kDefaultSolidTile);
    }
    EXPECT_EQ(compare_all(open, *map, s).different, 0u);
}

// A tile allocated for ONE non-default face (in any one of the five arrays) holds the other 511 faces as the defaults, and no other tile is allocated. The face
// sits on the last plane of every axis, in the partial tile of a grid whose sizes are not multiples of 8.
TEST(SolidTileMap, ATileAllocatedForOneNonDefaultFaceHoldsTheRestAsDefaults) {
    const GridShape s{20, 18, 13, 1.0f};
    for (uint32_t which = 0; which < 5; ++which) {
        SolidField f = *make_solid_field(s);
        const std::size_t at = u_index(s, 20, 17, 12);
        switch (which) {
            case 0: f.theta[0][at] = 0.5f; break;
            case 1: f.wall[0][at] = -2.0f; break;
            case 2: f.phi[0][at] = 0.25f; break;
            case 3: f.link[0][at] = 7u; break;
            default: f.layer[0][at] = 2u; break;
        }
        const Result<SolidTileMap> map = pack_solid_tiles(f, s);
        ASSERT_TRUE(map.has_value()) << map.error().context;
        EXPECT_EQ(map->slots, 1u) << "array " << which;
        const Comparison cmp = compare_all(f, *map, s);
        EXPECT_EQ(cmp.different, 0u) << "array " << which << ": " << cmp.first;
        EXPECT_EQ(cmp.non_default, 1u) << "array " << which;
    }
}

// Test 2 (design section 3): the design's box (268 x 424 x 268 at 2.5 mm, 30.45 M cells), with stand-ins for the OpenFrame-5F's four motors and arms (an analytic
// box a motor can and a box an arm, since the shape rig has no finite cylinder): the packed bytes a cell must be at most 2.5 against the dense 51, which is 4.9%
// (the design's own estimate, about 1.5 B, is 2.9%; the name says the bound the assertion holds, not the estimate).
//
// THE STAND-INS ARE BOXES, and the real kit is the cross-check, by arithmetic and not by measurement (Physics' review of this test, 2026-11-23): the real film box
// is 252 x 237 x 284 at 1.25 mm (17.0 M cells) and the real frame (CPU LiveRun::start(), the kit-model plan) is 13 parts and 101,728 solid cells, no part drawn
// only. A slot is 512 x 17 = 8,704 B, so 2.5 B a cell at 17.0 M cells allows about 4,880 slots, and 101,728 solid cells in 4,880 slots needs only about 21 solid
// cells a slot on average: the real frame packs at an estimated 0.5 to 1.5 B a cell, inside the bound. What the box stand-ins do NOT cover is thin sheets
// spread over many tiles one cell thick; the kit has none (the classifier drew no sheet).
// OPT-IN, SPADE_SOLID_TILE_BIG=1 (the lead, 2026-11-24): the film's box builds a dense field of 1.55 GB, a hazard to every other test in a parallel ctest chunk on a
// box with 4 to 5 GB free, whatever its own time. The default suite keeps the face-by-face equality on the analytic scenes and the library quad above and the
// one-face tile test, so every gate still proves equality; this full-size bytes number runs as its own ticket with the variable set.
[[nodiscard]] bool big_enabled() {
#if defined(_MSC_VER)
#pragma warning(push)
#pragma warning(disable : 4996)  // getenv
#endif
    const char* e = std::getenv("SPADE_SOLID_TILE_BIG");
#if defined(_MSC_VER)
#pragma warning(pop)
#endif
    return e != nullptr && e[0] == '1';
}

TEST(SolidTileMap, TheBytesFallToUnderFivePercent) {
    if (!big_enabled()) {
        GTEST_SKIP() << "opt-in: set SPADE_SOLID_TILE_BIG=1. It builds a 1.55 GB dense field (the design's 268 x 424 x 268 box), too heavy for a parallel ctest chunk.";
    }
    const GridShape s{268, 424, 268, 0.0025f};
    const glm::vec3 centre(0.335f, 0.53f, 0.335f);
    Scene scene;
    for (const float sx : {-1.0f, 1.0f}) {
        for (const float sz : {-1.0f, 1.0f}) {
            scene.shapes.push_back(Shape{.name = "motor", .kind = Kind::box, .centre = centre + glm::vec3(sx * 0.08f, 0.0f, sz * 0.08f),
                                         .half = {0.014f, 0.011f, 0.014f}, .min_feature = 0.022f});
            scene.shapes.push_back(Shape{.name = "arm", .kind = Kind::box, .centre = centre + glm::vec3(sx * 0.032f, 0.0f, sz * 0.08f),
                                         .half = {0.032f, 0.004f, 0.006f}, .min_feature = 0.008f});
        }
    }
    const SolidField dense = built(s, scene);
    const uint64_t cells = uint64_t{s.nx} * s.ny * s.nz;
    const uint32_t holding = tiles_holding_a_solid(dense, s);  // once: each call scans every face of the box
    ASSERT_GT(holding, 0u) << "the stand-in parts must touch some tile";
    EXPECT_EQ(solid_field_bytes(s), 17u * (uint64_t{s.nx + 1} * s.ny * s.nz + uint64_t{s.nx} * (s.ny + 1) * s.nz + uint64_t{s.nx} * s.ny * (s.nz + 1)));
    const Result<SolidTileMap> map = pack_solid_tiles(dense, s);
    ASSERT_TRUE(map.has_value()) << map.error().context;
    const double per_cell = static_cast<double>(map->packed_bytes()) / static_cast<double>(cells);
    const double dense_per_cell = static_cast<double>(solid_field_bytes(s)) / static_cast<double>(cells);
    std::printf("[SolidTileMap] film box %u x %u x %u: %u allocated tiles, %.3f B a cell packed against %.2f B a cell dense\n", s.nx, s.ny, s.nz, map->slots,
                per_cell, dense_per_cell);
    EXPECT_EQ(map->slots, holding) << "the packer must allocate the tiles that hold a solid, no fewer";
    EXPECT_LE(per_cell, 2.5) << "the design's bound: at most 2.5 B a cell packed (the dense: 51)";
}

}  // namespace
