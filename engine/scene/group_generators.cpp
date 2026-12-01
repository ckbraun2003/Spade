// group_generators.cpp -- STUB for the RED commit: every generator refuses.
#include "scene/group_generators.hpp"

namespace spade::scene {

Result<GroupFile> make_gate_ring(const RingParams&) { return std::unexpected(Error{Code::invalid_argument, "ring: not built yet"}); }
Result<GroupFile> make_figure_eight(const FigureEightParams&) { return std::unexpected(Error{Code::invalid_argument, "figure-eight: not built yet"}); }
Result<GroupFile> make_slalom(const SlalomParams&) { return std::unexpected(Error{Code::invalid_argument, "slalom: not built yet"}); }
Result<GroupFile> make_wall_corridor(const WallCorridorParams&) { return std::unexpected(Error{Code::invalid_argument, "wall corridor: not built yet"}); }

}  // namespace spade::scene
