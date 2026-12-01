// view_decor.cpp -- RED STUB: every function refuses "not built yet" (the world-mode decor slice).

#include "render/view_decor.hpp"

#include <string>

namespace spade::render {

namespace {
[[nodiscard]] Error not_built(const char* who) { return Error{Code::unavailable, std::string(who) + ": not built yet"}; }
}  // namespace

Result<std::optional<glm::vec2>> project_to_view(const Camera&, const glm::vec3&, uint32_t, uint32_t) { return std::unexpected(not_built("project_to_view")); }
Result<Compass> compass_lines(const Camera&, uint32_t, uint32_t, const CompassStyle&) { return std::unexpected(not_built("compass_lines")); }
Result<std::vector<DecorLine>> selection_box_lines(const Camera&, uint32_t, uint32_t, const ViewBox&) { return std::unexpected(not_built("selection_box_lines")); }

}  // namespace spade::render
