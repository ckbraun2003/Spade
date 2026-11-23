// The blow-up film's chunk plan (O186): the queue runs one long job at a time, so the full film is rendered as frame-range chunks, each short, with the same inputs, and the chunks' clips are
// joined without re-encoding. A chunk is [first, first + count) of the film's frames; frame k is a function of the film and k alone (the clock, the box and the look do not depend on the chunk), so
// a frame is the same whichever chunk draws it.
#pragma once

#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace flow_movie {

struct Chunk {
    uint32_t first = 0;
    uint32_t count = 0;
};

// As few chunks as the cap allows (ceil(frames / per_chunk)), as even as can be: the first `frames % n` chunks have one frame more. Empty for no frames or a cap of 0.
[[nodiscard]] inline std::vector<Chunk> chunk_plan(uint32_t frames, uint32_t per_chunk) {
    std::vector<Chunk> plan;
    if (frames == 0u || per_chunk == 0u) return plan;
    const uint32_t n = (frames + per_chunk - 1u) / per_chunk;
    const uint32_t base = frames / n, extra = frames % n;
    uint32_t next = 0;
    for (uint32_t i = 0; i < n; ++i) {
        const uint32_t count = base + (i < extra ? 1u : 0u);
        plan.push_back(Chunk{next, count});
        next += count;
    }
    return plan;
}

// The clip's name: zero-padded so that the names sort in frame order.
[[nodiscard]] inline std::string chunk_name(const Chunk& chunk) {
    char buffer[40];
    std::snprintf(buffer, sizeof buffer, "blowup-%06u-%06u", chunk.first, chunk.first + chunk.count - 1u);
    return buffer;
}

}  // namespace flow_movie
