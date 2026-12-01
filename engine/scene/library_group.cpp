#include "scene/library_group.hpp"

namespace spade::scene {

LibraryResult<ResolvedGroup> resolve_group(const LibrarySet&, const GroupFile&, std::string_view) {
    LibraryRefusal r;
    r.code = "not_implemented";
    return std::unexpected(r);
}

LibraryResult<ResolvedGroup> resolve_group_entry(const LibrarySet&, std::string_view) {
    LibraryRefusal r;
    r.code = "not_implemented";
    return std::unexpected(r);
}

}  // namespace spade::scene
