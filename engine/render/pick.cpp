// pick.cpp -- pick_at (see pick.hpp). RED stub: answers a miss for every pixel and refuses nothing; the tests say what it must do.

#include "render/pick.hpp"

namespace spade::render {

Result<RayHit> pick_at(const RayScene& rays, const Camera& camera, uint32_t width, uint32_t height, double x, double y, uint32_t layer_mask) {
    (void)rays;
    (void)camera;
    (void)width;
    (void)height;
    (void)x;
    (void)y;
    (void)layer_mask;
    return RayHit{};
}

}  // namespace spade::render
