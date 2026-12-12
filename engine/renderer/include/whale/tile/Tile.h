#pragma once

// Tile: which screen tiles are worth a second pass.
//
// A screen-space feature -- water, subsurface, translucency -- rarely covers a
// whole frame. Paying for it everywhere is the single most expensive kind of
// waste in a post pass, and the cheapest fix is a occupancy mask: one bit per
// tile, packed into words, so a pass can ask "is anything in this block marked?"
// with one load and skip sixteen tiles at a time.
//
// The mask is a bitfield over a *grid of tiles*, and the grid is itself indexed
// by a grid of blocks: one 32-bit word per 8x4 block of tiles. That two-level
// indexing is the whole design, and it is where the bugs live:
//
//   * a tile's word is chosen by which block it lands in, and its bit by where it
//     lands inside that block, so the two divisions must use the block's
//     *span*, not the tile's own coordinates. Dividing by the wrong one aliases
//     distant tiles onto the same bit, which looks exactly like a pass that only
//     colours every eighth tile.
//   * a query for a *group* of tiles -- "is anything in this 2x2 marked?" -- is
//     only answerable from a single word, so it constrains the group's alignment.
//     The reference documents that constraint and leaves it to the caller. This
//     module checks it, because a caller who violates it does not get an error,
//     it gets the wrong tiles.
//
// The write side is completed here rather than left to a compute pass: a mask
// that cannot be written from the CPU cannot be tested, and an untested mask is
// how aliasing ships.

#include "whale/core/Config.h"
#include "whale/math/Vec.h"

#include <vector>

namespace whale::tile {

// One word holds this many tiles across and down: a 32-bit word is an 8x4 block.
constexpr u32 kBlockWidth = 8u;
constexpr u32 kBlockHeight = 4u;

// A tile covers this many pixels across and down. Pixels are how a caller knows
// what a tile is; tiles are how the mask is indexed.
constexpr u32 kTileSize = 8u;

// A tiled occupancy mask. `tiles` is the view the mask covers, `blocks_x`/`blocks_y`
// the block grid the words cover, so a mask over a 13x7 tile view has 2x2 blocks
// and four words -- and the tiles in the block padding are *not* addressable,
// because they are not part of the view the mask was built for.
struct TileMask {
    ivec::IVec2 tiles{0, 0};
    u32 blocks_x = 0u;
    u32 blocks_y = 0u;
    std::vector<u32> words{};
};

// Allocates a mask over a tile view of this size. An empty or negative view gets
// an empty mask, which reports every query as "not marked" rather than indexing
// out of bounds.
[[nodiscard]] TileMask allocate(ivec::IVec2 tiled_resolution);

// Marks every tile unmarked.
void clear(TileMask& mask);

// How many words a view of this size needs.
[[nodiscard]] u32 word_count(ivec::IVec2 tiled_resolution);

// Which word holds a tile's bit.
[[nodiscard]] u32 word_index(ivec::IVec2 tile, ivec::IVec2 tiled_resolution);

// Which bit inside that word. Always below 32, because a block is 8x4.
[[nodiscard]] u32 bit_index(ivec::IVec2 tile);

// Reads a tile. A tile outside the view -- including in the block padding -- is
// not marked, rather than a read past the end of the words.
[[nodiscard]] bool is_marked(const TileMask& mask, ivec::IVec2 tile);

// Writes a tile. A tile outside the view is ignored, rather than a write past
// the end of the words.
void set_marked(TileMask& mask, ivec::IVec2 tile, bool marked = true);

// Reads a group of tiles at once: true if *any* of them is marked. The group must
// be aligned to its own size and fit inside one block; a group that does not is
// reported as unmarked rather than answered from the wrong word, which is the
// failure mode this check exists to prevent.
[[nodiscard]] bool is_any_marked_in_group(const TileMask& mask, ivec::IVec2 tile, ivec::IVec2 count);

// Whether a group query at this position and size is answerable from one word.
[[nodiscard]] bool group_is_answerable(ivec::IVec2 tile, ivec::IVec2 count);

// Which tile a pixel falls in.
[[nodiscard]] ivec::IVec2 tile_of_pixel(ivec::IVec2 pixel, u32 tile_size = kTileSize);

// Which block a tile falls in.
[[nodiscard]] ivec::IVec2 block_of_tile(ivec::IVec2 tile);

} // namespace whale::tile