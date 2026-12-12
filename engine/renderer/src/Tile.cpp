#include "whale/tile/Tile.h"

#include <algorithm>

namespace whale::tile {
namespace {

// Rounded-up division, because a view that is not a whole number of blocks still
// needs a whole number of words.
u32 blocks_along(u32 span, u32 block_size) {
    return (span + block_size - 1u) / block_size;
}

bool inside(ivec::IVec2 value, ivec::IVec2 span) {
    return value.x >= 0 && value.y >= 0 && value.x < span.x && value.y < span.y;
}

} // namespace

TileMask allocate(ivec::IVec2 tiled_resolution) {
    TileMask mask;
    const u32 width = static_cast<u32>(std::max(tiled_resolution.x, 0));
    const u32 height = static_cast<u32>(std::max(tiled_resolution.y, 0));
    mask.tiles = ivec::IVec2{static_cast<i32>(width), static_cast<i32>(height)};
    mask.blocks_x = blocks_along(width, kBlockWidth);
    mask.blocks_y = blocks_along(height, kBlockHeight);
    mask.words.assign(static_cast<usize>(mask.blocks_x) * static_cast<usize>(mask.blocks_y), 0u);
    return mask;
}

void clear(TileMask& mask) {
    for (u32& word : mask.words) {
        word = 0u;
    }
}

u32 word_count(ivec::IVec2 tiled_resolution) {
    const u32 width = static_cast<u32>(std::max(tiled_resolution.x, 0));
    const u32 height = static_cast<u32>(std::max(tiled_resolution.y, 0));
    return blocks_along(width, kBlockWidth) * blocks_along(height, kBlockHeight);
}

u32 word_index(ivec::IVec2 tile, ivec::IVec2 tiled_resolution) {
    const u32 width = static_cast<u32>(std::max(tiled_resolution.x, 0));
    const u32 blocks_x = blocks_along(width, kBlockWidth);
    const u32 block_x = static_cast<u32>(std::max(tile.x, 0)) / kBlockWidth;
    const u32 block_y = static_cast<u32>(std::max(tile.y, 0)) / kBlockHeight;
    return block_y * blocks_x + block_x;
}

u32 bit_index(ivec::IVec2 tile) {
    const u32 local_x = static_cast<u32>(std::max(tile.x, 0)) % kBlockWidth;
    const u32 local_y = static_cast<u32>(std::max(tile.y, 0)) % kBlockHeight;
    // Row-major inside the word, so a block's tiles read left to right, top to
    // bottom. That is what makes a group query a contiguous shift.
    return local_y * kBlockWidth + local_x;
}

bool is_marked(const TileMask& mask, ivec::IVec2 tile) {
    // The view, not the block-rounded span: tiles in the block padding are
    // addressable in the words but are not part of the view the mask covers.
    const ivec::IVec2 span = mask.tiles;
    if (!inside(tile, span) || mask.words.empty()) {
        return false;
    }
    const usize index = static_cast<usize>(word_index(tile, span));
    if (index >= mask.words.size()) {
        return false;
    }
    return (mask.words[index] & (1u << bit_index(tile))) != 0u;
}

void set_marked(TileMask& mask, ivec::IVec2 tile, bool marked) {
    // The view, not the block-rounded span: tiles in the block padding are
    // addressable in the words but are not part of the view the mask covers.
    const ivec::IVec2 span = mask.tiles;
    if (!inside(tile, span) || mask.words.empty()) {
        return;
    }
    const usize index = static_cast<usize>(word_index(tile, span));
    if (index >= mask.words.size()) {
        return;
    }
    const u32 bit = 1u << bit_index(tile);
    if (marked) {
        mask.words[index] |= bit;
    } else {
        mask.words[index] &= ~bit;
    }
}

bool group_is_answerable(ivec::IVec2 tile, ivec::IVec2 count) {
    // A group reads from one word, so it must start on its own size and fit
    // inside a block. Tiles are non-negative.
    const int cx = std::max(count.x, 0);
    const int cy = std::max(count.y, 0);
    if (cx <= 0 || cy <= 0) {
        return false;
    }
    if (tile.x < 0 || tile.y < 0) {
        return false;
    }
    if (cx > static_cast<int>(kBlockWidth) || cy > static_cast<int>(kBlockHeight)) {
        return false;
    }
    if (tile.x % cx != 0 || tile.y % cy != 0) {
        return false;
    }
    // And it has to stay inside the block it starts in, in both axes.
    const u32 local_x = static_cast<u32>(tile.x) % kBlockWidth;
    const u32 local_y = static_cast<u32>(tile.y) % kBlockHeight;
    return local_x + static_cast<u32>(cx) <= kBlockWidth &&
           local_y + static_cast<u32>(cy) <= kBlockHeight;
}

bool is_any_marked_in_group(const TileMask& mask, ivec::IVec2 tile, ivec::IVec2 count) {
    if (!group_is_answerable(tile, count)) {
        // The honest answer for a question the mask cannot answer from one word is
        // "not marked", not a read of the wrong word. A caller who gets this wrong
        // gets a visible hole, not silent corruption spread across the frame.
        return false;
    }
    const int cx = count.x;
    const int cy = count.y;
    const u32 local_x = static_cast<u32>(tile.x) % kBlockWidth;
    const u32 local_y = static_cast<u32>(tile.y) % kBlockHeight;
    u32 group = 0u;
    for (int row = 0; row < cy; ++row) {
        u32 row_bits = (static_cast<u32>(1) << static_cast<u32>(cx)) - 1u;
        group |= row_bits << ((local_y + static_cast<u32>(row)) * kBlockWidth + local_x);
    }
    // The view, not the block-rounded span: tiles in the block padding are
    // addressable in the words but are not part of the view the mask covers.
    const ivec::IVec2 span = mask.tiles;
    const usize index = static_cast<usize>(word_index(tile, span));
    if (index >= mask.words.size()) {
        return false;
    }
    return (mask.words[index] & group) != 0u;
}

ivec::IVec2 tile_of_pixel(ivec::IVec2 pixel, u32 tile_size) {
    const u32 size = std::max(tile_size, 1u);
    const i32 x = static_cast<i32>(static_cast<u32>(std::max(pixel.x, 0)) / size);
    const i32 y = static_cast<i32>(static_cast<u32>(std::max(pixel.y, 0)) / size);
    return ivec::IVec2{x, y};
}

ivec::IVec2 block_of_tile(ivec::IVec2 tile) {
    return ivec::IVec2{tile.x / static_cast<int>(kBlockWidth), tile.y / static_cast<int>(kBlockHeight)};
}

} // namespace whale::tile