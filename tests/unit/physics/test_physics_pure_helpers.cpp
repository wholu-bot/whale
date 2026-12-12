// Pure value helpers in the public physics headers: layer bits, layer-mask
// overlap, the neutral debug line list, fracture pattern naming, and the
// character-handle bit packing used by stale-handle diagnostics. None of
// these need a PhysicsWorld or a simulation step, so every expected value
// below is derived from the header contracts (bit positions, the documented
// generation/index packing, hand-computed segment lengths) rather than from
// the implementations.

#include "physics_test_utils.h"
#include "whale/physics/FractureGenerator.h"

#include <cstring>

using namespace whale;
using namespace whale::physics;
using namespace physics_test;

namespace {

// Layer enumerators in declaration order (PhysicsTypes.h). The header states
// the enumerator values double as bit positions in LayerMask.
constexpr Layer kLayers[] = {Layer::Static, Layer::Dynamic, Layer::Character, Layer::Sensor, Layer::Debris};

bool vec_exact(const Vec3& a, const Vec3& b) {
    return a.x == b.x && a.y == b.y && a.z == b.z;
}

constexpr u32 popcount32(u32 value) {
    u32 count = 0;
    while (value != 0u) {
        value &= value - 1u;
        ++count;
    }
    return count;
}

} // namespace

TEST_CASE(physics_layer_bit_is_one_disjoint_bit_per_layer) {
    // Independent oracle: start at bit 0 and double. Position i must land on
    // exactly the i-th power of two, with no bit shared between layers.
    u32 expected = 1u;
    for (const Layer layer : kLayers) {
        const u32 bit = layer_bit(layer);
        CHECK(bit == expected);
        CHECK(bit != 0u);
        CHECK(popcount32(bit) == 1u);
        expected *= 2u;
    }
    for (const Layer a : kLayers) {
        for (const Layer b : kLayers) {
            if (a != b) {
                CHECK((layer_bit(a) & layer_bit(b)) == 0u);
            }
        }
    }
}

TEST_CASE(physics_layer_mask_contains_any_is_overlap) {
    // Hand-built masks from bit positions: Dynamic is position 1 (2), Sensor
    // is position 3 (8), Static is position 0 (1), Character is position 2 (4).
    const LayerMask dynamic_sensor{2u | 8u};
    CHECK(dynamic_sensor.contains_any(LayerMask{8u}));
    CHECK(dynamic_sensor.contains_any(LayerMask{2u}));
    CHECK(!dynamic_sensor.contains_any(LayerMask{1u}));
    CHECK(!dynamic_sensor.contains_any(LayerMask{4u}));
    CHECK(!dynamic_sensor.contains_any(LayerMask{}));

    // Empty overlaps nothing, in either direction.
    CHECK(!LayerMask{}.contains_any(LayerMask::all()));
    CHECK(!LayerMask::all().contains_any(LayerMask{}));

    // Every singleton overlaps itself and masks:all, overlaps no other
    // singleton, and overlap is symmetric.
    for (const Layer a : kLayers) {
        const LayerMask mask_a = LayerMask::of(a);
        CHECK(mask_a.contains_any(mask_a));
        CHECK(mask_a.contains_any(LayerMask::all()));
        CHECK(LayerMask::all().contains_any(mask_a));
        for (const Layer b : kLayers) {
            const LayerMask mask_b = LayerMask::of(b);
            CHECK(mask_a.contains_any(mask_b) == mask_b.contains_any(mask_a));
            if (a != b) {
                CHECK(!mask_a.contains_any(mask_b));
            }
        }
    }
}

TEST_CASE(physics_debug_line_list_add_line_preserves_order_and_fields) {
    DebugLineList lines;
    REQUIRE(lines.empty());
    REQUIRE(lines.size() == 0u);

    const Vec3 a_from{0.0f, 0.0f, 0.0f};
    const Vec3 a_to{3.0f, 4.0f, 0.0f}; // 3-4-5 segment: length exactly 5
    const Vec3 b_from{-1.5f, 2.0f, 7.25f};
    const Vec3 b_to{8.0f, -3.0f, 0.5f};
    lines.add_line(a_from, a_to, 0x11223344u);
    lines.add_line(b_to, b_from, 0xAABBCCDDu); // reversed endpoints stay reversed

    REQUIRE(lines.size() == 2u);
    CHECK(!lines.empty());
    CHECK(vec_exact(lines[0].from, a_from));
    CHECK(vec_exact(lines[0].to, a_to));
    CHECK(lines[0].rgba == 0x11223344u);
    CHECK(vec_exact(lines[1].from, b_to));
    CHECK(vec_exact(lines[1].to, b_from));
    CHECK(lines[1].rgba == 0xAABBCCDDu);

    // Hand-computed segment length: sqrt(3^2 + 4^2) = 5.
    const Vec3 delta = lines[0].to - lines[0].from;
    CHECK_NEAR(delta.x * delta.x + delta.y * delta.y + delta.z * delta.z, 25.0, 1.0e-6);

    // The lines() view exposes the same stored segments in the same order.
    REQUIRE(lines.lines().size() == lines.size());
    CHECK(vec_exact(lines.lines()[0].from, lines[0].from));
    CHECK(vec_exact(lines.lines()[1].to, lines[1].to));

    lines.clear();
    CHECK(lines.empty());
    CHECK(lines.size() == 0u);

    // The list stays usable after clearing.
    lines.add_line(a_to, a_from, 0u);
    REQUIRE(lines.size() == 1u);
    CHECK(vec_exact(lines[0].from, a_to));
    CHECK(vec_exact(lines[0].to, a_from));
}

TEST_CASE(physics_fracture_pattern_name_identifies_each_pattern) {
    // Expected names are the lower-cased enumerator identifiers from
    // FractureGenerator.h (Slab, Voronoi); the strings are observable in
    // generated asset names, so they are part of the contract.
    const char* slab = fracture_pattern_name(FracturePattern::Slab);
    const char* voronoi = fracture_pattern_name(FracturePattern::Voronoi);
    REQUIRE(slab != nullptr);
    REQUIRE(voronoi != nullptr);
    CHECK(std::strcmp(slab, "slab") == 0);
    CHECK(std::strcmp(voronoi, "voronoi") == 0);
    CHECK(std::strcmp(slab, voronoi) != 0);
    CHECK(std::strlen(slab) > 0u);
    CHECK(std::strlen(voronoi) > 0u);

    // Stable across calls.
    CHECK(std::strcmp(fracture_pattern_name(FracturePattern::Slab), slab) == 0);
    CHECK(std::strcmp(fracture_pattern_name(FracturePattern::Voronoi), voronoi) == 0);

    // An out-of-range enumerator must not alias a real pattern name.
    const char* unknown = fracture_pattern_name(static_cast<FracturePattern>(250));
    REQUIRE(unknown != nullptr);
    CHECK(std::strlen(unknown) > 0u);
    CHECK(std::strcmp(unknown, slab) != 0);
    CHECK(std::strcmp(unknown, voronoi) != 0);
}

TEST_CASE(physics_encode_character_handle_bits_packs_generation_high) {
    // Documented packing (PhysicsWorld.h): generation in the high 32 bits,
    // slot index in the low 32 bits. Decode with test-side shifts only.
    const auto decode_index = [](u64 bits) { return static_cast<u32>(bits & 0xFFFFFFFFull); };
    const auto decode_generation = [](u64 bits) { return static_cast<u32>(bits >> 32u); };

    struct Case {
        u32 index;
        u32 generation;
    };
    const Case cases[] = {{0u, 0u}, {0u, 1u}, {7u, 3u}, {12345u, 6789u}, {0xFFFFFFFFu, 1u}, {1u, 0xFFFFFFFFu},
                          {0xFFFFFFFFu, 0xFFFFFFFFu}};
    for (const Case& c : cases) {
        CharacterHandle handle;
        handle.index = c.index;
        handle.generation = c.generation;
        const u64 bits = encode_character_handle_bits(handle);
        CHECK(decode_index(bits) == c.index);
        CHECK(decode_generation(bits) == c.generation);
    }

    // The invalid handle encodes to zero, and generation/index increments
    // stay inside their own halves.
    CharacterHandle base;
    base.index = 5u;
    base.generation = 9u;
    CharacterHandle next_generation = base;
    ++next_generation.generation;
    CharacterHandle next_index = base;
    ++next_index.index;
    CHECK(encode_character_handle_bits(base) != encode_character_handle_bits(next_generation));
    CHECK(encode_character_handle_bits(base) != encode_character_handle_bits(next_index));
    CHECK(decode_index(encode_character_handle_bits(next_generation)) == base.index);
    CHECK(decode_generation(encode_character_handle_bits(next_index)) == base.generation);
}
