#pragma once
// The sparse solid store, host side (O190 Phase 0, the sparse piece, design docs/design/physics/plans/2026-11-22-phase0-sparse-solid-field.md section 2).
//
// A SolidField keeps theta, wall, phi, link and layer for EVERY face of the grid, 17 B a face, 51 B a cell, although the solids of a flight film touch under
// 2% of the grid. This is the same data in tiles: each component's face grid is cut into tiles of 8 x 8 x 8 faces in the component's own face index (the
// last tile partial), a directory holds one u32 a tile (kDefaultSolidTile, or the tile's slot in the pools), and a tile gets a slot only when ANY of its faces
// differs from the dense field's default in ANY of the five arrays. The pools hold 512 faces a slot.
//
// ONE RULE: a face in a default tile reads exactly what the dense field would hold there (make_solid_field(): theta 1, wall 0, phi FLT_MAX, link
// kNoWallLinks, layer 0), and a face in an allocated tile reads exactly the dense value, BIT FOR BIT. The sparse store changes WHERE a value is read from, never
// WHICH value. The dense SolidField stays the authority (the CPU keeps it); this is a pure packing of it and changes no existing struct, kernel or blob.
#include <array>
#include <cstdint>
#include <limits>
#include <vector>

#include "physics/airflow/mac_grid.hpp"
#include "physics/airflow/solids.hpp"

namespace spade::physics::airflow {

inline constexpr uint32_t kSolidTileEdge = 8;                                      // faces on a side
inline constexpr uint32_t kSolidTileFaces = kSolidTileEdge * kSolidTileEdge * kSolidTileEdge;  // 512
inline constexpr uint32_t kDefaultSolidTile = 0xFFFFFFFFu;                         // a directory entry for a tile with no solid

// One face's five values, as the dense arrays hold them.
struct SolidFaceValue {
    float theta = 1.0f;
    float wall = 0.0f;
    float phi = std::numeric_limits<float>::max();
    uint32_t link = kNoWallLinks;
    uint8_t layer = 0;
};

struct SolidTileMap {
    GridShape shape{};
    // Per component (u, v, w): the tile count along each axis, and the directory, tiles in x-fastest order.
    std::array<std::array<uint32_t, 3>, 3> tile_count{};
    std::array<std::vector<uint32_t>, 3> directory{};
    // The pools, 512 faces a slot, slots shared by the three components. A slot's faces are in the tile's own x-fastest order.
    std::vector<float> theta{};
    std::vector<float> wall{};
    std::vector<float> phi{};
    std::vector<uint32_t> link{};
    std::vector<uint8_t> layer{};
    uint32_t slots = 0;

    // The host mirror of the accessor the shaders will use: face (i, j, k) of component c (0 = u, 1 = v, 2 = w), in that component's own face index.
    // UNDEFINED OUTSIDE THE GRID: a face past the component's last plane indexes the directory out of range. No bounds check, on purpose: the shaders will read the
    // same way, and every caller already holds a face of the grid (Physics' review of the packer, 2026-11-23).
    [[nodiscard]] SolidFaceValue face(uint32_t c, uint32_t i, uint32_t j, uint32_t k) const noexcept;

    // The bytes a device would hold for this packing: 17 B a face of every allocated slot, plus 4 B a directory entry.
    [[nodiscard]] uint64_t packed_bytes() const noexcept;
};

// Packs `field` (built for `shape`) into tiles. invalid_argument for a field whose arrays do not match `shape`.
[[nodiscard]] Result<SolidTileMap> pack_solid_tiles(const SolidField& field, const GridShape& shape);

}  // namespace spade::physics::airflow
