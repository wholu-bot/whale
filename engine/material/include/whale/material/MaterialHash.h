#pragma once

#include "whale/core/Config.h"

#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string_view>

#if defined(WHALE_MATERIAL_RUST_BRIDGE) && WHALE_MATERIAL_RUST_BRIDGE
// Rust bridge (engine/material/src/ffi.rs): the inline helpers below
// delegate to the Rust staticlib when linked with the bridge on. The
// define is PUBLIC on whale_material because these helpers are
// header-inline: every consumer must see the same delegation or hashes
// would still agree (same algorithm) but the bridge would be bypassed.
extern "C" {
std::uint64_t whale_material_hash_bytes(std::uint64_t seed, const std::uint8_t* data, std::size_t len);
std::uint64_t whale_material_hash_u64(std::uint64_t seed, std::uint64_t value);
std::uint64_t whale_material_hash_u32(std::uint64_t seed, std::uint32_t value);
std::uint64_t whale_material_hash_f32(std::uint64_t seed, float value);
std::uint64_t whale_material_hash_string(std::uint64_t seed, const std::uint8_t* data, std::size_t len);
std::uint64_t whale_material_hash_bool(std::uint64_t seed, bool value);
}
#endif

namespace whale::material {

// Stable FNV-1a hashing used for graph/source/artifact keys. Hashing never depends on the
// platform, pointer values, or insertion order of containers: callers serialize in a fixed order.
inline constexpr u64 kMaterialHashOffset = 14695981039346656037ull;
inline constexpr u64 kMaterialHashPrime = 1099511628211ull;

[[nodiscard]] inline u64 hash_bytes(u64 seed, const void* data, usize size) {
#if defined(WHALE_MATERIAL_RUST_BRIDGE) && WHALE_MATERIAL_RUST_BRIDGE
    return whale_material_hash_bytes(seed, static_cast<const std::uint8_t*>(data), size);
#else
    const auto* bytes = static_cast<const u8*>(data);
    u64 hash = seed;
    for (usize index = 0; index < size; ++index) {
        hash ^= static_cast<u64>(bytes[index]);
        hash *= kMaterialHashPrime;
    }
    return hash;
#endif
}

[[nodiscard]] inline u64 hash_u64(u64 seed, u64 value) {
#if defined(WHALE_MATERIAL_RUST_BRIDGE) && WHALE_MATERIAL_RUST_BRIDGE
    return whale_material_hash_u64(seed, value);
#else
    return hash_bytes(seed, &value, sizeof(value));
#endif
}

[[nodiscard]] inline u64 hash_u32(u64 seed, u32 value) {
#if defined(WHALE_MATERIAL_RUST_BRIDGE) && WHALE_MATERIAL_RUST_BRIDGE
    return whale_material_hash_u32(seed, value);
#else
    return hash_bytes(seed, &value, sizeof(value));
#endif
}

[[nodiscard]] inline u64 hash_f32(u64 seed, f32 value) {
#if defined(WHALE_MATERIAL_RUST_BRIDGE) && WHALE_MATERIAL_RUST_BRIDGE
    return whale_material_hash_f32(seed, value);
#else
    const u32 bits = std::bit_cast<u32>(value);
    return hash_u32(seed, bits);
#endif
}

[[nodiscard]] inline u64 hash_string(u64 seed, std::string_view text) {
#if defined(WHALE_MATERIAL_RUST_BRIDGE) && WHALE_MATERIAL_RUST_BRIDGE
    return whale_material_hash_string(seed, reinterpret_cast<const std::uint8_t*>(text.data()), text.size());
#else
    u64 hash = hash_u64(seed, static_cast<u64>(text.size()));
    return hash_bytes(hash, text.data(), text.size());
#endif
}

[[nodiscard]] inline u64 hash_bool(u64 seed, bool value) {
#if defined(WHALE_MATERIAL_RUST_BRIDGE) && WHALE_MATERIAL_RUST_BRIDGE
    return whale_material_hash_bool(seed, value);
#else
    return hash_u32(seed, value ? 1u : 0u);
#endif
}

} // namespace whale::material
