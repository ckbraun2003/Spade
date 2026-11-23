// THE RED STUB (O190 Phase 0, sparse piece). The accessor is the real one; the PACKER is a stub that allocates no tile, so every face reads the dense default
// and the tests fail on behaviour at the first face that holds a solid. The GREEN commit replaces pack_solid_tiles() with the real packer.
#include "physics/airflow/solid_tiles.hpp"

namespace spade::physics::airflow {

namespace {

[[nodiscard]] std::array<uint32_t, 3> face_dims(const GridShape& s, uint32_t c) noexcept {
    return {s.nx + (c == 0u ? 1u : 0u), s.ny + (c == 1u ? 1u : 0u), s.nz + (c == 2u ? 1u : 0u)};
}

}  // namespace

SolidFaceValue SolidTileMap::face(uint32_t c, uint32_t i, uint32_t j, uint32_t k) const noexcept {
    const uint32_t ti = i / kSolidTileEdge;
    const uint32_t tj = j / kSolidTileEdge;
    const uint32_t tk = k / kSolidTileEdge;
    const std::array<uint32_t, 3>& n = tile_count[c];
    const uint32_t slot = directory[c][ti + std::size_t{n[0]} * (tj + std::size_t{n[1]} * tk)];
    if (slot == kDefaultSolidTile) return SolidFaceValue{};
    const std::size_t at = std::size_t{slot} * kSolidTileFaces +
                           ((k % kSolidTileEdge) * kSolidTileEdge + (j % kSolidTileEdge)) * kSolidTileEdge + (i % kSolidTileEdge);
    return SolidFaceValue{theta[at], wall[at], phi[at], link[at], layer[at]};
}

uint64_t SolidTileMap::packed_bytes() const noexcept {
    uint64_t entries = 0;
    for (const std::vector<uint32_t>& d : directory) entries += d.size();
    return uint64_t{slots} * kSolidTileFaces * 17u + entries * 4u;
}

Result<SolidTileMap> pack_solid_tiles(const SolidField& /*field*/, const GridShape& shape) {
    SolidTileMap map;
    map.shape = shape;
    for (uint32_t c = 0; c < 3; ++c) {
        const std::array<uint32_t, 3> dims = face_dims(shape, c);
        for (uint32_t a = 0; a < 3; ++a) map.tile_count[c][a] = (dims[a] + kSolidTileEdge - 1u) / kSolidTileEdge;
        map.directory[c].assign(std::size_t{map.tile_count[c][0]} * map.tile_count[c][1] * map.tile_count[c][2], kDefaultSolidTile);
    }
    return map;  // THE STUB: no tile is ever allocated
}

}  // namespace spade::physics::airflow
