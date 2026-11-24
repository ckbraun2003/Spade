// ---------------------------------------------------------------------------
// hud_text_stb.cpp -- H2 step 3: bake_hud_font. STUB (RED): refuses every call until the wrapper around the vendored stb_truetype.h is written.
// ---------------------------------------------------------------------------

#include "render/hud_text.hpp"

namespace spade::render {

Result<std::shared_ptr<const HudFont>> bake_hud_font(std::span<const uint8_t> ttf, float pixel_height) {
    (void)ttf;
    (void)pixel_height;
    return std::unexpected(Error{Code::invalid_argument, "hud text: bake_hud_font is not built yet"});
}

}  // namespace spade::render
