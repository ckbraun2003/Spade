// The blow-up film's chunk plan (O186): the queue runs one long job at a time, so the full film is rendered as frame-range chunks, each short, with the same inputs, and the chunks' clips are
// joined without re-encoding. A chunk is [first, first + count) of the film's frames; frame k is a function of the film and k alone (the clock, the box and the look do not depend on the chunk), so
// a frame is the same whichever chunk draws it.
//
// STUB (RED): nothing here is written yet.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace flow_movie {

struct Chunk {
    uint32_t first = 0;
    uint32_t count = 0;
};

[[nodiscard]] inline std::vector<Chunk> chunk_plan(uint32_t, uint32_t) { return {}; }
// The clip's name: zero-padded so that the names sort in frame order.
[[nodiscard]] inline std::string chunk_name(const Chunk&) { return {}; }

}  // namespace flow_movie
