// The sparse solid store, host side: the packer and the accessor mirror (O190 Phase 0, slice 1). See solid_tiles.hpp for the contract and the design
// (docs/design/physics/plans/2026-11-22-phase0-sparse-solid-field.md, section 2).
#include "physics/airflow/solid_tiles.hpp"

#include <algorithm>
#include <bit>
#include <string>

namespace spade::physics::airflow {

namespace {

[[nodiscard]] std::array<uint32_t, 3> face_dims(const GridShape& s, uint32_t c) noexcept {
    return {s.nx + (c == 0u ? 1u : 0u), s.ny + (c == 1u ? 1u : 0u), s.nz + (c == 2u ? 1u : 0u)};
}

// The dense field's own default for a face (make_solid_field()), compared as BITS: -0.0 is not the default wall, and a NaN is never "the default".
[[nodiscard]] bool holds_default(const SolidField& f, uint32_t c, std::size_t at) noexcept {
    return std::bit_cast<uint32_t>(f.theta[c][at]) == std::bit_cast<uint32_t>(1.0f) && std::bit_cast<uint32_t>(f.wall[c][at]) == 0u &&
           std::bit_cast<uint32_t>(f.phi[c][at]) == std::bit_cast<uint32_t>(std::numeric_limits<float>::max()) && f.link[c][at] == kNoWallLinks &&
           f.layer[c][at] == 0u;
}

[[nodiscard]] std::size_t face_at(const GridShape& s, uint32_t c, uint32_t i, uint32_t j, uint32_t k) noexcept {
    return c == 0u ? u_index(s, i, j, k) : (c == 1u ? v_index(s, i, j, k) : w_index(s, i, j, k));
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

Result<SolidTileMap> pack_solid_tiles(const SolidField& field, const GridShape& shape) {
    SolidTileMap map;
    map.shape = shape;
    for (uint32_t c = 0; c < 3; ++c) {
        const std::array<uint32_t, 3> dims = face_dims(shape, c);
        const std::size_t faces = std::size_t{dims[0]} * dims[1] * dims[2];
        if (field.theta[c].size() != faces || field.wall[c].size() != faces || field.phi[c].size() != faces || field.link[c].size() != faces ||
            field.layer[c].size() != faces) {
            return std::unexpected(Error{Code::invalid_argument, "airflow solid tiles: component " + std::to_string(c) + " of the solid field holds " +
                                                                     std::to_string(field.theta[c].size()) + " faces, the grid shape has " +
                                                                     std::to_string(faces)});
        }
        for (uint32_t a = 0; a < 3; ++a) map.tile_count[c][a] = (dims[a] + kSolidTileEdge - 1u) / kSolidTileEdge;
        const std::array<uint32_t, 3>& n = map.tile_count[c];
        map.directory[c].assign(std::size_t{n[0]} * n[1] * n[2], kDefaultSolidTile);

        for (uint32_t tk = 0; tk < n[2]; ++tk) {
            for (uint32_t tj = 0; tj < n[1]; ++tj) {
                for (uint32_t ti = 0; ti < n[0]; ++ti) {
                    const uint32_t i0 = ti * kSolidTileEdge;
                    const uint32_t j0 = tj * kSolidTileEdge;
                    const uint32_t k0 = tk * kSolidTileEdge;
                    const uint32_t i1 = std::min(dims[0], i0 + kSolidTileEdge);
                    const uint32_t j1 = std::min(dims[1], j0 + kSolidTileEdge);
                    const uint32_t k1 = std::min(dims[2], k0 + kSolidTileEdge);
                    bool any = false;
                    for (uint32_t k = k0; k < k1 && !any; ++k) {
                        for (uint32_t j = j0; j < j1 && !any; ++j) {
                            for (uint32_t i = i0; i < i1; ++i) {
                                if (!holds_default(field, c, face_at(shape, c, i, j, k))) {
                                    any = true;
                                    break;
                                }
                            }
                        }
                    }
                    if (!any) continue;
                    // A slot: the pools grow by 512 faces of defaults, then this tile's faces are copied in. The faces past the grid's last plane in a
                    // partial tile stay at the default (they are never read: the accessor is asked for faces inside the grid).
                    const uint32_t slot = map.slots++;
                    map.directory[c][ti + std::size_t{n[0]} * (tj + std::size_t{n[1]} * tk)] = slot;
                    const std::size_t base = std::size_t{slot} * kSolidTileFaces;
                    map.theta.resize(base + kSolidTileFaces, 1.0f);
                    map.wall.resize(base + kSolidTileFaces, 0.0f);
                    map.phi.resize(base + kSolidTileFaces, std::numeric_limits<float>::max());
                    map.link.resize(base + kSolidTileFaces, kNoWallLinks);
                    map.layer.resize(base + kSolidTileFaces, uint8_t{0});
                    for (uint32_t k = k0; k < k1; ++k) {
                        for (uint32_t j = j0; j < j1; ++j) {
                            for (uint32_t i = i0; i < i1; ++i) {
                                const std::size_t from = face_at(shape, c, i, j, k);
                                const std::size_t to =
                                    base + ((k - k0) * kSolidTileEdge + (j - j0)) * kSolidTileEdge + (i - i0);
                                map.theta[to] = field.theta[c][from];
                                map.wall[to] = field.wall[c][from];
                                map.phi[to] = field.phi[c][from];
                                map.link[to] = field.link[c][from];
                                map.layer[to] = field.layer[c][from];
                            }
                        }
                    }
                }
            }
        }
    }
    return map;
}

}  // namespace spade::physics::airflow
