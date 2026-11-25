// A fixture for scripts/gcc-check-selftest.sh: copied to engine/render/gcc_check_vendor_probe.cpp for the runs and removed after. It includes a vendored
// header the way engine/render code does (a relative path up to vendor/), so the check meets code that needs vendor/ in its copy of the tree.
#include <cstddef>  // stb_truetype.h declares a size_t parameter and includes nothing itself without its implementation macro

#include "../../vendor/stb_truetype/stb_truetype.h"

namespace {

[[maybe_unused]] int vendor_probe_glyphs() {
    stbtt_fontinfo font{};
    return font.numGlyphs;
}

}  // namespace
