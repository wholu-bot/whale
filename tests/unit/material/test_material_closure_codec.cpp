#include "test_framework.h"
#include "whale/material/ClosureModel.h"
#include "whale/material/MaterialClosureGraph.h"
#include "whale/material/MaterialHash.h"

#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <string_view>

using namespace whale;
using namespace whale::material;

namespace {

// Independent FNV-1a oracle, re-derived from MaterialHash.h:29-32,64-88 (and its Rust
// mirror in engine/material/src/hash.rs:2-3,21-38) instead of calling hash_u32/hash_bytes:
// the seed is the running state, each little-endian byte is XORed in low-to-high order and
// multiplied by the FNV prime (u64 wraparound). The literals below deliberately duplicate
// the header constants rather than reading them, so an accidental change to either side is
// caught by a mismatch (also pinned directly in the hash_f32 case).
constexpr u64 kOracleOffset = 14695981039346656037ull;
constexpr u64 kOraclePrime = 1099511628211ull;

u64 oracle_hash_u32_le(u64 seed, u32 value) {
    u64 hash = seed;
    for (u32 shift = 0; shift < 32u; shift += 8u) {
        hash ^= static_cast<u64>((value >> shift) & 0xffu);
        hash *= kOraclePrime;
    }
    return hash;
}

MaterialClosure populated_closure(ClosureType type) {
    MaterialClosure closure;
    closure.type = type;
    closure.weight = 0.37f;
    closure.base_color = {0.11f, 0.22f, 0.33f};
    closure.metallic = 0.41f;
    closure.roughness = 0.23f;
    closure.ior = 1.87f;
    closure.f0 = {0.05f, 0.06f, 0.07f};
    closure.normal = {0.31f, -0.47f, 0.83f};
    closure.thickness = 2.5f;
    closure.layer_mask = 0.71f;
    // No Node slot carries emissive (MaterialGraph.h:191-200); only the document
    // serialization preserves it. Kept non-zero so the node round-trip pins the drop.
    closure.emissive = {0.19f, 0.29f, 0.39f};
    return closure;
}

// Every field the Node bridge carries (MaterialClosureGraph.cpp:8-33). Floats are copied
// verbatim by read/write, so equality here is exact, not approximate.
void check_carried_fields(const MaterialClosure& actual, const MaterialClosure& expected) {
    CHECK(actual.type == expected.type);
    CHECK(actual.weight == expected.weight);
    CHECK(actual.base_color.x == expected.base_color.x);
    CHECK(actual.base_color.y == expected.base_color.y);
    CHECK(actual.base_color.z == expected.base_color.z);
    CHECK(actual.metallic == expected.metallic);
    CHECK(actual.roughness == expected.roughness);
    CHECK(actual.ior == expected.ior);
    CHECK(actual.layer_mask == expected.layer_mask);
    CHECK(actual.f0.x == expected.f0.x);
    CHECK(actual.f0.y == expected.f0.y);
    CHECK(actual.f0.z == expected.f0.z);
    CHECK(actual.thickness == expected.thickness);
    CHECK(actual.normal.x == expected.normal.x);
    CHECK(actual.normal.y == expected.normal.y);
    CHECK(actual.normal.z == expected.normal.z);
}

} // namespace

// closure_type_name/parse_closure_type are the exact, case-sensitive text codec over the
// five ClosureType enumerators (ClosureModel.h:26-35, ClosureModel.cpp:50-76). The
// evaluate/compile/document behaviour is already covered by test_material_closure.cpp.
TEST_CASE(material_closure_type_name_parse_round_trip_all_enumerators) {
    struct Entry {
        ClosureType type;
        const char* name;
    };
    const Entry entries[] = {
        {ClosureType::Diffuse, "diffuse"},
        {ClosureType::Specular, "specular"},
        {ClosureType::Transmission, "transmission"},
        {ClosureType::Clearcoat, "clearcoat"},
        {ClosureType::Custom, "custom"},
    };
    REQUIRE(sizeof(entries) / sizeof(entries[0]) == 5u);
    for (u32 index = 0; index < 5u; ++index) {
        // The enumerators are contiguous from zero, so walking by value below catches a
        // missing or reordered switch case in either direction.
        CHECK(static_cast<u32>(entries[index].type) == index);
        const auto type = static_cast<ClosureType>(index);
        CHECK(type == entries[index].type);
        const std::string name = closure_type_name(type);
        CHECK(name == entries[index].name);
        REQUIRE(!name.empty());
        for (char character : name) {
            CHECK(character >= 'a' && character <= 'z');
        }
        // parse is the inverse of name in both directions, overwriting any sentinel.
        ClosureType parsed = ClosureType::Custom;
        if (type == ClosureType::Custom) {
            parsed = ClosureType::Diffuse;
        }
        CHECK(parse_closure_type(name, parsed));
        CHECK(parsed == type);
        CHECK(std::string(closure_type_name(parsed)) == name);
        CHECK(parse_closure_type(std::string_view{entries[index].name}, parsed));
        CHECK(parsed == type);
    }
    // Wire persistence depends on the names staying distinct; a collision would silently
    // alias two closure kinds on every load.
    for (u32 left = 0; left < 5u; ++left) {
        for (u32 right = left + 1; right < 5u; ++right) {
            CHECK(std::string(closure_type_name(static_cast<ClosureType>(left))) !=
                  closure_type_name(static_cast<ClosureType>(right)));
        }
    }
}

// parse_closure_type accepts only the exact lowercase spellings: no trimming (ClosureModel
// .cpp:61-76 compares the whole string_view), no case folding, no aliases. On rejection it
// returns false without touching `out`, so callers can keep a previous value.
TEST_CASE(material_closure_type_parse_rejects_noncanonical_and_preserves_out) {
    const std::string_view invalid[] = {
        "",
        " ",
        " diffuse",
        "diffuse ",
        " diffuse ",
        "\tdiffuse",
        "diffuse\n",
        "Diffuse",
        "DIFFUSE",
        "DiffUse",
        "SPECULAR",
        "Transmission",
        "CLEARCOAT",
        "Custom",
        "diffus",
        "diffuses",
        "specula",
        "transmissions",
        "clearcoa",
        "clearcoats",
        "clear_coat",
        "clear-coat",
        "custo",
        "customs",
        "lambertian",
        "ggx",
        "phong",
        "transparent",
        "unknown",
        "0",
        "4",
        "-1",
        "diffuse/specular",
        std::string_view{"diffuse\0tail", sizeof("diffuse\0tail") - 1},
        std::string_view{"\0diffuse", sizeof("\0diffuse") - 1},
    };
    for (const std::string_view candidate : invalid) {
        ClosureType out = ClosureType::Transmission;
        CHECK(!parse_closure_type(candidate, out));
        CHECK(out == ClosureType::Transmission);
    }

    // Out-of-range enumerators have no name of their own: closure_type_name falls back to
    // "diffuse" (ClosureModel.cpp:58), which then parses back to Diffuse. The fallback is
    // pinned here because it is lossy, unlike the in-range round-trip above.
    for (const u32 raw : {5u, 6u, 999u, std::numeric_limits<u32>::max()}) {
        const auto bogus = static_cast<ClosureType>(raw);
        CHECK(std::string(closure_type_name(bogus)) == "diffuse");
        ClosureType parsed = ClosureType::Specular;
        CHECK(parse_closure_type(closure_type_name(bogus), parsed));
        CHECK(parsed == ClosureType::Diffuse);
    }
}

// write_closure_node/read_closure_node are the Node-slot codec (MaterialClosureGraph.h:
// 17-22, MaterialClosureGraph.cpp:8-33): identity for every field the slots carry, on any
// node, with coverage_mask surviving only as closure_flags bit 0 (read_closure_node has
// no coverage output; compile_closure_material folds the flags together).
TEST_CASE(material_closure_node_write_read_round_trip) {
    const ClosureType types[] = {ClosureType::Diffuse, ClosureType::Specular,
                                 ClosureType::Transmission, ClosureType::Clearcoat,
                                 ClosureType::Custom};
    for (u32 index = 0; index < 5u; ++index) {
        const MaterialClosure source = populated_closure(types[index]);
        const bool coverage = (index % 2u) == 0u;

        Node node;
        // Junk in every slot write owns, plus distinct values in slots it must not touch.
        node.id = 4242;
        node.kind = NodeKind::Closure;
        node.name = "junk";
        node.value = {9.0f, 9.0f, 9.0f, 9.0f};
        node.value_type = ValueType::Scalar;
        node.mask = ComponentMask::R;
        node.scalar = 123.0f;
        node.boolean = true;
        node.collection_id = 987;
        node.closure_type = 999;
        node.closure_flags = 77;
        node.closure_params = {9.0f, 9.0f, 9.0f, 9.0f};
        node.closure_f0 = {9.0f, 9.0f, 9.0f, 9.0f};
        node.closure_normal = {9.0f, 9.0f, 9.0f, 9.0f};

        write_closure_node(node, source, coverage);

        CHECK(node.closure_type == static_cast<u32>(source.type));
        CHECK(node.closure_flags == (coverage ? 1u : 0u));
        CHECK(node.value.x == source.base_color.x);
        CHECK(node.value.y == source.base_color.y);
        CHECK(node.value.z == source.base_color.z);
        CHECK(node.value.w == source.weight);
        CHECK(node.closure_params.x == source.metallic);
        CHECK(node.closure_params.y == source.roughness);
        CHECK(node.closure_params.z == source.ior);
        CHECK(node.closure_params.w == source.layer_mask);
        CHECK(node.closure_f0.x == source.f0.x);
        CHECK(node.closure_f0.y == source.f0.y);
        CHECK(node.closure_f0.z == source.f0.z);
        CHECK(node.closure_f0.w == source.thickness);
        CHECK(node.closure_normal.x == source.normal.x);
        CHECK(node.closure_normal.y == source.normal.y);
        CHECK(node.closure_normal.z == source.normal.z);
        // The reserved fourth normal component is always written as zero.
        CHECK(node.closure_normal.w == 0.0f);
        // Slots outside the closure payload survive the write untouched.
        CHECK(node.id == 4242);
        CHECK(node.kind == NodeKind::Closure);
        CHECK(node.name == "junk");
        CHECK(node.value_type == ValueType::Scalar);
        CHECK(node.mask == ComponentMask::R);
        CHECK(node.scalar == 123.0f);
        CHECK(node.boolean);
        CHECK(node.collection_id == 987);

        const MaterialClosure restored = read_closure_node(node);
        check_carried_fields(restored, source);
        // Emissive has no Node slot, so it reads back as the default zero vector even
        // though the authored closure carried a non-zero value. Document-level
        // serialization (MaterialSerialization.cpp) is the path that preserves it.
        CHECK(restored.emissive.x == 0.0f);
        CHECK(restored.emissive.y == 0.0f);
        CHECK(restored.emissive.z == 0.0f);
    }

    // A second write fully replaces the first, including clearing the coverage flag.
    Node node;
    write_closure_node(node, populated_closure(ClosureType::Diffuse), true);
    const MaterialClosure second = populated_closure(ClosureType::Clearcoat);
    write_closure_node(node, second, false);
    CHECK(node.closure_flags == 0u);
    check_carried_fields(read_closure_node(node), second);
}

// read_closure_node on a hand-filled node pins the mapping independently of write: the
// type is clamped to Custom above the last enumerator, the reserved normal.w and the
// unused closure_flags are ignored, and payloads are copied verbatim with no clamping or
// normalization (sanitization lives in evaluate_closure_material, not the bridge).
TEST_CASE(material_closure_node_read_clamps_type_and_copies_verbatim) {
    Node node;
    node.value = {0.12f, 0.34f, 0.56f, 0.78f};
    node.closure_params = {0.91f, 0.23f, 1.45f, 0.67f};
    node.closure_f0 = {0.02f, 0.04f, 0.08f, 3.25f};
    node.closure_normal = {-0.2f, 0.3f, -0.4f, 999.0f};
    node.closure_flags = 12345;

    const ClosureType expected_types[] = {ClosureType::Diffuse, ClosureType::Specular,
                                          ClosureType::Transmission, ClosureType::Clearcoat,
                                          ClosureType::Custom, ClosureType::Custom,
                                          ClosureType::Custom, ClosureType::Custom,
                                          ClosureType::Custom};
    const u32 raw_types[] = {0u, 1u, 2u, 3u, 4u, 5u, 6u, 999u, std::numeric_limits<u32>::max()};
    for (u32 index = 0; index < 9u; ++index) {
        node.closure_type = raw_types[index];
        const MaterialClosure closure = read_closure_node(node);
        CHECK(closure.type == expected_types[index]);
        CHECK(closure.weight == 0.78f);
        CHECK(closure.base_color.x == 0.12f);
        CHECK(closure.base_color.y == 0.34f);
        CHECK(closure.base_color.z == 0.56f);
        CHECK(closure.metallic == 0.91f);
        CHECK(closure.roughness == 0.23f);
        CHECK(closure.ior == 1.45f);
        CHECK(closure.layer_mask == 0.67f);
        CHECK(closure.f0.x == 0.02f);
        CHECK(closure.f0.y == 0.04f);
        CHECK(closure.f0.z == 0.08f);
        CHECK(closure.thickness == 3.25f);
        // closure_normal.w is reserved: 999 must not leak into the read-back normal.
        CHECK(closure.normal.x == -0.2f);
        CHECK(closure.normal.y == 0.3f);
        CHECK(closure.normal.z == -0.4f);
    }

    // Nothing is clamped, normalized, or defaulted on the way out.
    node.closure_type = static_cast<u32>(ClosureType::Specular);
    node.value = {2.0f, -3.0f, 1.0e30f, -1.25f};
    node.closure_params = {-2.5f, 17.0f, 0.0f, -0.75f};
    node.closure_f0 = {4.0f, -0.5f, 0.0f, -4.0f};
    node.closure_normal = {3.0f, 4.0f, 0.0f, -777.0f};
    const MaterialClosure wild = read_closure_node(node);
    CHECK(wild.weight == -1.25f);
    CHECK(wild.base_color.x == 2.0f);
    CHECK(wild.base_color.y == -3.0f);
    CHECK(wild.base_color.z == 1.0e30f);
    CHECK(wild.metallic == -2.5f);
    CHECK(wild.roughness == 17.0f);
    CHECK(wild.ior == 0.0f);
    CHECK(wild.layer_mask == -0.75f);
    CHECK(wild.f0.x == 4.0f);
    CHECK(wild.f0.y == -0.5f);
    CHECK(wild.thickness == -4.0f);
    CHECK(wild.normal.x == 3.0f);
    CHECK(wild.normal.y == 4.0f);

    // A default Node reads back with the Node-declared defaults (MaterialGraph.h:196-200).
    const MaterialClosure fallback = read_closure_node(Node{});
    CHECK(fallback.type == ClosureType::Diffuse);
    CHECK(fallback.weight == 0.0f);
    CHECK(fallback.metallic == 0.0f);
    CHECK(fallback.roughness == 0.5f);
    CHECK(fallback.ior == 1.5f);
    CHECK(fallback.layer_mask == 1.0f);
    CHECK(fallback.f0.x == 0.04f);
    CHECK(fallback.f0.y == 0.04f);
    CHECK(fallback.f0.z == 0.04f);
    CHECK(fallback.thickness == 0.0f);

    // Writing an out-of-range enum stores the raw value; reading it back clamps to Custom.
    MaterialClosure bogus = populated_closure(ClosureType::Diffuse);
    bogus.type = static_cast<ClosureType>(99);
    Node written;
    write_closure_node(written, bogus, false);
    CHECK(written.closure_type == 99u);
    CHECK(read_closure_node(written).type == ClosureType::Custom);
}

// hash_f32 (MaterialHash.h:64-71) hashes the IEEE-754 bit pattern through hash_u32, in
// both the bridge-off (hash_bytes over the u32) and bridge-on (Rust to_bits) paths. The
// header defines no NaN canonicalization, so distinct NaN payloads must hash as their raw
// bits -- pinned below against the independent oracle. (ffi_smoke.cpp covers the
// delegation shape only; this case covers the byte-level values on the native path.)
TEST_CASE(material_hash_f32_matches_independent_fnv1a_oracle) {
    CHECK(kMaterialHashOffset == kOracleOffset);
    CHECK(kMaterialHashPrime == kOraclePrime);

    const u64 seeds[] = {kOracleOffset, 0ull, 1ull, 123456789ull, std::numeric_limits<u64>::max()};
    const f32 values[] = {
        0.0f,
        -0.0f,
        1.0f,
        -1.0f,
        1.5f,
        -2.75f,
        0.1f,
        3.14159265f,
        1.0e30f,
        -1.0e-30f,
        std::numeric_limits<f32>::infinity(),
        -std::numeric_limits<f32>::infinity(),
        std::numeric_limits<f32>::max(),
        -std::numeric_limits<f32>::max(),
        std::numeric_limits<f32>::min(),
        std::numeric_limits<f32>::denorm_min(),
        std::bit_cast<f32>(std::uint32_t{0x00000001u}),
        std::bit_cast<f32>(std::uint32_t{0x007fffffu}),
        std::bit_cast<f32>(std::uint32_t{0x80000001u}),
        std::bit_cast<f32>(std::uint32_t{0x7f7fffffu}),
    };
    for (const u64 seed : seeds) {
        for (const f32 value : values) {
            const u32 bits = std::bit_cast<u32>(value);
            CHECK(hash_f32(seed, value) == oracle_hash_u32_le(seed, bits));
            CHECK(hash_f32(seed, value) == hash_f32(seed, value));
        }
    }

    // Sign and magnitude bits are data: +0/-0 and the subnormal step away from zero hash
    // differently, and the seed participates bijectively (each FNV step is a permutation
    // of the state), so a changed seed must change the result.
    CHECK(hash_f32(kOracleOffset, 0.0f) != hash_f32(kOracleOffset, -0.0f));
    CHECK(hash_f32(kOracleOffset, 1.0f) != hash_f32(kOracleOffset, -1.0f));
    CHECK(hash_f32(kOracleOffset, 0.0f) !=
          hash_f32(kOracleOffset, std::numeric_limits<f32>::denorm_min()));
    CHECK(hash_f32(kOracleOffset, 1.5f) != hash_f32(0ull, 1.5f));

    // NaN policy: none. Raw bit patterns -- quiet, signalling, negative, and payload
    // variants -- are hashed as-is through the oracle, and the checked payload pair does
    // not collapse onto the canonical quiet NaN.
    const u32 nan_bits[] = {0x7fc00000u, 0xffc00000u, 0x7fc00001u, 0x7fffffffu, 0x7f800001u,
                            0xff800001u};
    for (const u32 bits : nan_bits) {
        const f32 value = std::bit_cast<f32>(bits);
        CHECK(!std::isfinite(value));
        CHECK(std::bit_cast<u32>(value) == bits);
        CHECK(hash_f32(kOracleOffset, value) == oracle_hash_u32_le(kOracleOffset, bits));
        CHECK(hash_f32(42ull, value) == oracle_hash_u32_le(42ull, bits));
    }
    CHECK(hash_f32(kOracleOffset, std::bit_cast<f32>(std::uint32_t{0x7fc00000u})) !=
          hash_f32(kOracleOffset, std::bit_cast<f32>(std::uint32_t{0x7fc00001u})));
    CHECK(hash_f32(kOracleOffset, std::bit_cast<f32>(std::uint32_t{0x7f800001u})) !=
          hash_f32(kOracleOffset, std::bit_cast<f32>(std::uint32_t{0x7fc00001u})));
    const f32 nan_value = std::nanf("");
    CHECK(!std::isfinite(nan_value));
    CHECK(hash_f32(kOracleOffset, nan_value) ==
          oracle_hash_u32_le(kOracleOffset, std::bit_cast<u32>(nan_value)));
}

// hash_bool (MaterialHash.h:82-88) is hash_u32 of 1/0 on both paths. Checked here purely
// against the byte oracle (plus the header delegation as a secondary cross-check), for a
// spread of seeds including the FNV offset basis graph hashing starts from.
TEST_CASE(material_hash_bool_matches_independent_fnv1a_oracle) {
    const u64 seeds[] = {kOracleOffset, 0ull, 1ull, 9ull, 123456789ull,
                         std::numeric_limits<u64>::max()};
    for (const u64 seed : seeds) {
        CHECK(hash_bool(seed, true) == oracle_hash_u32_le(seed, 1u));
        CHECK(hash_bool(seed, false) == oracle_hash_u32_le(seed, 0u));
        CHECK(hash_bool(seed, true) != hash_bool(seed, false));
        CHECK(hash_bool(seed, true) == hash_u32(seed, 1u));
        CHECK(hash_bool(seed, false) == hash_u32(seed, 0u));
        CHECK(hash_bool(seed, true) == hash_bool(seed, true));
    }

    // Both helpers funnel into hash_u32, so the bool hashes coincide with the float
    // hashes of the same bit patterns (0 == +0.0f, 1 == the smallest subnormal).
    CHECK(hash_bool(kOracleOffset, false) == hash_f32(kOracleOffset, 0.0f));
    CHECK(hash_bool(kOracleOffset, true) ==
          hash_f32(kOracleOffset, std::bit_cast<f32>(std::uint32_t{1u})));

    // Chaining composes seed-by-seed exactly as graph hashing (MaterialGraph.cpp) does:
    // feeding one hash_bool result into the next matches the oracle fed the same way.
    const u64 chained = hash_bool(hash_bool(kOracleOffset, true), false);
    CHECK(chained ==
          oracle_hash_u32_le(oracle_hash_u32_le(kOracleOffset, 1u), 0u));
    CHECK(chained != hash_bool(hash_bool(kOracleOffset, false), true));
}
