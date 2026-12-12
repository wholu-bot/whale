#include "whale/tile/Tile.h"
#include "test_framework.h"

#include <map>
#include <vector>

namespace {

using namespace whale;
using namespace whale::tile;

// The tile view under test: 13x7 tiles, so two blocks across and two down, which
// is deliberately not a whole number of either -- a view that divides evenly
// would hide an off-by-one in the block rounding.
constexpr ivec::IVec2 kTiledResolution{13, 7};

// Assigns a deterministic pattern so no two tests share a mask.
void fill_pattern(TileMask& mask) {
    clear(mask);
    u32 seed = 0x9e3779b9u;
    for (u32 y = 0; y < 7u; ++y) {
        for (u32 x = 0; x < 13u; ++x) {
            seed = seed * 1664525u + 1013904223u;
            set_marked(mask, ivec::IVec2{static_cast<i32>(x), static_cast<i32>(y)},
                       (seed >> 16u) % 3u == 0u);
        }
    }
}

} // namespace

TEST_CASE(tile_mask_maps_every_tile_to_its_own_bit) {
    // The two-level indexing is where a mask dies: if a tile's word is chosen by
    // the wrong span, distant tiles land on the same bit and a pass colours every
    // eighth tile instead of the ones it was asked for. Enumerating every tile and
    // proving no two share a bit is the only test that catches it.
    const TileMask mask = allocate(kTiledResolution);
    CHECK(mask.blocks_x == 2u);
    CHECK(mask.blocks_y == 2u);
    CHECK(mask.words.size() == 4u);
    CHECK(word_count(kTiledResolution) == 4u);

    std::map<u64, bool> seen;
    u32 collisions = 0u;
    for (i32 y = 0; y < kTiledResolution.y; ++y) {
        for (i32 x = 0; x < kTiledResolution.x; ++x) {
            const ivec::IVec2 tile{x, y};
            const u64 key = (static_cast<u64>(word_index(tile, kTiledResolution)) << 32u) |
                            static_cast<u64>(bit_index(tile));
            if (seen.find(key) != seen.end()) {
                ++collisions;
            }
            seen[key] = true;
            // Every bit is inside the word it is claimed to be in.
            CHECK(bit_index(tile) < 32u);
        }
    }
    CHECK(collisions == 0u);
    // And every one of the 13*7 tiles occupies a distinct bit, so the view is
    // fully addressable with no aliasing and no waste beyond the block rounding.
    CHECK(seen.size() == 13u * 7u);
}

TEST_CASE(tile_mask_round_trips_a_write) {
    // A mask that cannot be written from the CPU cannot be tested, and an
    // untested mask is how aliasing ships. Set, read back, clear, read back.
    TileMask mask = allocate(kTiledResolution);
    clear(mask);
    for (i32 y = 0; y < kTiledResolution.y; ++y) {
        for (i32 x = 0; x < kTiledResolution.x; ++x) {
            CHECK(!is_marked(mask, ivec::IVec2{x, y}));
        }
    }
    const ivec::IVec2 tile{5, 3};
    CHECK(!is_marked(mask, tile));
    set_marked(mask, tile);
    CHECK(is_marked(mask, tile));
    // Setting twice is the same as setting once.
    set_marked(mask, tile);
    CHECK(is_marked(mask, tile));
    // Clearing an unmarked neighbour does nothing to the marked one.
    set_marked(mask, ivec::IVec2{5, 2}, false);
    CHECK(is_marked(mask, tile));
    // Clearing the marked one clears it.
    set_marked(mask, tile, false);
    CHECK(!is_marked(mask, tile));
    // Clearing again is a no-op, not an underflow into a neighbour's bit.
    set_marked(mask, tile, false);
    CHECK(!is_marked(mask, ivec::IVec2{5, 3}));
    CHECK(!is_marked(mask, ivec::IVec2{4, 3}));
    CHECK(!is_marked(mask, ivec::IVec2{5, 4}));
    // A marked tile does not disturb any other tile: set one, read the rest.
    clear(mask);
    set_marked(mask, ivec::IVec2{9, 5});
    for (i32 y = 0; y < kTiledResolution.y; ++y) {
        for (i32 x = 0; x < kTiledResolution.x; ++x) {
            const bool expected = (x == 9 && y == 5);
            if (is_marked(mask, ivec::IVec2{x, y}) != expected) {
                CHECK(false);
            }
        }
    }
}

TEST_CASE(tile_mask_group_query_agrees_with_the_tiles_it_covers) {
    // The fast path exists to skip sixteen tiles with one load, so it has to mean
    // exactly what the slow path means: a group is marked if any tile in it is
    // marked, and otherwise not. A group query that disagrees with the tiles it
    // covers is a bug that shows up as a hole in a feature, not as a crash.
    TileMask mask = allocate(kTiledResolution);
    fill_pattern(mask);
    for (const ivec::IVec2 count : {ivec::IVec2{1, 1}, ivec::IVec2{2, 2}, ivec::IVec2{4, 2},
                                    ivec::IVec2{8, 4}, ivec::IVec2{1, 4}}) {
        for (i32 y = 0; y < kTiledResolution.y; y += count.y) {
            for (i32 x = 0; x < kTiledResolution.x; x += count.x) {
                const ivec::IVec2 tile{x, y};
                CHECK(group_is_answerable(tile, count));
                bool any = false;
                for (i32 row = 0; row < count.y; ++row) {
                    for (i32 column = 0; column < count.x; ++column) {
                        if (is_marked(mask, ivec::IVec2{x + column, y + row})) {
                            any = true;
                        }
                    }
                }
                CHECK(is_any_marked_in_group(mask, tile, count) == any);
            }
        }
    }
    // A 1x1 group is the tile it names, so the two paths are the same question.
    for (i32 y = 0; y < kTiledResolution.y; ++y) {
        for (i32 x = 0; x < kTiledResolution.x; ++x) {
            const ivec::IVec2 tile{x, y};
            CHECK(is_any_marked_in_group(mask, tile, ivec::IVec2{1, 1}) == is_marked(mask, tile));
        }
    }
}

TEST_CASE(tile_mask_reports_what_it_cannot_answer) {
    // A group that does not fit in one word is not answerable, and the honest
    // answer is "not marked" rather than a read of the wrong word. The reference
    // documents this constraint and leaves it to the caller; a caller who gets it
    // wrong gets a visible hole here instead of corruption spread across a frame.
    TileMask mask = allocate(kTiledResolution);
    fill_pattern(mask);
    // A group spanning two blocks in x is outside one word.
    CHECK(!group_is_answerable(ivec::IVec2{6, 0}, ivec::IVec2{4, 1}));
    CHECK(!is_any_marked_in_group(mask, ivec::IVec2{6, 0}, ivec::IVec2{4, 1}));
    // A group not aligned to its own size straddles two words.
    CHECK(!group_is_answerable(ivec::IVec2{1, 0}, ivec::IVec2{2, 2}));
    // A group wider or taller than a block cannot fit at all.
    CHECK(!group_is_answerable(ivec::IVec2{0, 0}, ivec::IVec2{16, 1}));
    CHECK(!group_is_answerable(ivec::IVec2{0, 0}, ivec::IVec2{1, 8}));
    // An empty group has no tiles to ask about.
    CHECK(!group_is_answerable(ivec::IVec2{0, 0}, ivec::IVec2{0, 0}));
    // A tile outside the view is not marked, and writing it is ignored rather
    // than reaching past the words.
    CHECK(!is_marked(mask, ivec::IVec2{-1, 0}));
    CHECK(!is_marked(mask, ivec::IVec2{0, -1}));
    CHECK(!is_marked(mask, ivec::IVec2{13, 0}));
    CHECK(!is_marked(mask, ivec::IVec2{0, 7}));
    // Snapshot before the bogus write, so the check after it is "nothing moved"
    // rather than "it matches whatever the pattern happens to be".
    const std::vector<u32> before = mask.words;
    set_marked(mask, ivec::IVec2{99, 99});
    set_marked(mask, ivec::IVec2{-5, -5});
    set_marked(mask, ivec::IVec2{13, 0});
    CHECK(!is_marked(mask, ivec::IVec2{99, 99}));
    CHECK(mask.words.size() == before.size());
    for (usize w = 0; w < before.size(); ++w) {
        CHECK(mask.words[w] == before[w]);
    }
}

TEST_CASE(tile_mask_pixel_mapping_and_degenerate_views) {
    // Tiles are indexed by tiles, but callers know pixels: a pixel's tile is its
    // coordinate divided by the tile size, and the boundary pixels belong to the
    // tiles they touch.
    // A braced initialiser cannot be an argument to the CHECK macro, so each
    // expectation is named before it is compared.
    const ivec::IVec2 origin = tile_of_pixel(ivec::IVec2{0, 0});
    CHECK(origin.x == 0);
    CHECK(origin.y == 0);
    const ivec::IVec2 last_of_first = tile_of_pixel(ivec::IVec2{7, 7});
    CHECK(last_of_first.x == 0);
    CHECK(last_of_first.y == 0);
    const ivec::IVec2 first_of_second = tile_of_pixel(ivec::IVec2{8, 0});
    CHECK(first_of_second.x == 1);
    CHECK(first_of_second.y == 0);
    const ivec::IVec2 diagonal = tile_of_pixel(ivec::IVec2{8, 8});
    CHECK(diagonal.x == 1);
    CHECK(diagonal.y == 1);
    const ivec::IVec2 interior = tile_of_pixel(ivec::IVec2{17, 23});
    CHECK(interior.x == 2);
    CHECK(interior.y == 2);
    // A tile's block is its coordinate divided by the block's *span*, and the block
    // is eight tiles across but only four down -- a square-block assumption here
    // silently reads the wrong row. A pixel's tile and its block agree about which
    // block it is in once each axis uses its own span.
    for (i32 pixel = 0; pixel < 64; ++pixel) {
        const ivec::IVec2 at{pixel, pixel};
        const ivec::IVec2 as_tile = tile_of_pixel(at);
        const ivec::IVec2 as_block = block_of_tile(ivec::IVec2{pixel / 8, pixel / 8});
        CHECK(as_block.x == as_tile.x / static_cast<i32>(kBlockWidth));
        CHECK(as_block.y == as_tile.y / static_cast<i32>(kBlockHeight));
    }
    // An empty or negative view allocates nothing, and every query on it says
    // "not marked" rather than indexing out of bounds.
    TileMask empty = allocate(ivec::IVec2{0, 0});
    CHECK(empty.words.empty());
    CHECK(empty.blocks_x == 0u);
    CHECK(empty.blocks_y == 0u);
    CHECK(!is_marked(empty, ivec::IVec2{0, 0}));
    CHECK(!is_any_marked_in_group(empty, ivec::IVec2{0, 0}, ivec::IVec2{1, 1}));
    // And writing to it is a no-op that does not grow the words.
    const usize before_size = empty.words.size();
    set_marked(empty, ivec::IVec2{0, 0});
    CHECK(empty.words.size() == before_size);
    CHECK(!is_marked(empty, ivec::IVec2{0, 0}));
    TileMask negative = allocate(ivec::IVec2{-4, -4});
    CHECK(negative.words.empty());
    CHECK(!is_marked(negative, ivec::IVec2{0, 0}));
    // A view that is not a whole number of blocks still gets whole words.
    const TileMask ragged = allocate(ivec::IVec2{9, 5});
    CHECK(ragged.blocks_x == 2u);
    CHECK(ragged.blocks_y == 2u);
    CHECK(ragged.words.size() == 4u);
    // The same allocation, cleared twice, is still clear -- determinism.
    TileMask mask = allocate(kTiledResolution);
    fill_pattern(mask);
    const u32 first_words = mask.words.size();
    for (u32 i = 0; i < 4u; ++i) {
        TileMask again = allocate(kTiledResolution);
        fill_pattern(again);
        CHECK(again.words.size() == first_words);
        for (usize w = 0; w < first_words; ++w) {
            CHECK(again.words[w] == mask.words[w]);
        }
    }
}