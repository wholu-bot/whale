#include "whale/cloth/ClothCharacter.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#if defined(WHALE_CLOTH_RUST_BRIDGE) && WHALE_CLOTH_RUST_BRIDGE
// Rust bridge (engine/cloth/src/ffi.rs): make_cape ingests the desc view
// and pulls the garment arrays back; any failure falls back to the
// reference implementation below.
struct WhaleClothCapeDescView {
    std::uint32_t columns;
    std::uint32_t rows;
    float width;
    float length;
    float top_center[3];
    float right[3];
    float down[3];
    std::uint32_t pinned_rows;
    std::uint32_t upper_joint;
    std::uint32_t lower_joint;
    float blend_rows;
};

extern "C" {
void* whale_cloth_make_cape(const WhaleClothCapeDescView* view);
void whale_cloth_desc_free(void* handle);
std::size_t whale_cloth_desc_rest_count(const void* handle);
std::size_t whale_cloth_desc_rest_copy(const void* handle, float* out, std::size_t cap);
std::size_t whale_cloth_desc_index_count(const void* handle);
std::size_t whale_cloth_desc_index_copy(const void* handle, std::uint32_t* out, std::size_t cap);
std::size_t whale_cloth_desc_uv_copy(const void* handle, float* out, std::size_t cap);
std::size_t whale_cloth_desc_pinned_copy(const void* handle, std::uint8_t* out, std::size_t cap);
std::size_t whale_cloth_desc_skin_count(const void* handle);
bool whale_cloth_desc_skin_at(const void* handle, std::size_t index, std::uint32_t* out_joint,
                              float* out_weight);
std::size_t whale_cloth_desc_animation_weights_copy(const void* handle, float* out,
                                                    std::size_t cap);
}
#endif

namespace whale::cloth {

ClothDesc make_cape_reference(const CapeDesc& desc) {
    ClothDesc result;
    if (desc.columns < 2 || desc.rows < 2 || desc.width <= 0.0f || desc.length <= 0.0f) {
        return result;
    }
    const u32 columns = desc.columns;
    const u32 rows = desc.rows;
    const usize count = static_cast<usize>(columns) * rows;
    result.rest_positions.reserve(count);
    result.uvs.reserve(count);
    result.pinned.reserve(count);
    result.skin.reserve(count);
    result.animation_weights.reserve(count);

    const Vec3 right = length_squared(desc.right) > 0.0f ? normalize(desc.right) : Vec3::unit_x();
    const Vec3 down = length_squared(desc.down) > 0.0f ? normalize(desc.down) : Vec3{0.0f, -1.0f, 0.0f};
    const f32 inverse_columns = 1.0f / static_cast<f32>(columns - 1);
    const f32 inverse_rows = 1.0f / static_cast<f32>(rows - 1);
    const f32 blend_rows = std::max(desc.blend_rows, 0.0f);

    for (u32 row = 0; row < rows; ++row) {
        const f32 v = static_cast<f32>(row) * inverse_rows;
        for (u32 column = 0; column < columns; ++column) {
            const f32 u = static_cast<f32>(column) * inverse_columns;
            const Vec3 position =
                desc.top_center + right * ((u - 0.5f) * desc.width) + down * (v * desc.length);
            result.rest_positions.push_back(position);
            result.uvs.push_back({u, v});

            // Top rows are pinned. The body blends upper->lower joint so the
            // garment follows the animated torso before physics takes over.
            const bool pinned = row < desc.pinned_rows;
            result.pinned.push_back(pinned ? 1u : 0u);

            SkinBinding binding;
            binding.joint[0] = desc.upper_joint;
            binding.joint[1] = desc.lower_joint;
            const f32 lower_weight = desc.upper_joint == desc.lower_joint ? 0.0f : v;
            binding.weight[0] = 1.0f - lower_weight;
            binding.weight[1] = lower_weight;
            result.skin.push_back(binding);

            f32 animation_weight = 0.0f;
            if (pinned) {
                animation_weight = 1.0f;
            } else if (blend_rows > 0.0f) {
                const f32 row_below_pins = static_cast<f32>(row - desc.pinned_rows + 1);
                animation_weight = std::clamp(1.0f - row_below_pins / blend_rows, 0.0f, 1.0f);
            }
            result.animation_weights.push_back(animation_weight);
        }
    }

    result.indices.reserve(static_cast<usize>(columns - 1) * (rows - 1) * 6);
    for (u32 row = 0; row + 1 < rows; ++row) {
        for (u32 column = 0; column + 1 < columns; ++column) {
            const u32 i0 = row * columns + column;
            const u32 i1 = i0 + 1;
            const u32 i2 = i0 + columns;
            const u32 i3 = i2 + 1;
            result.indices.push_back(i0);
            result.indices.push_back(i1);
            result.indices.push_back(i2);
            result.indices.push_back(i1);
            result.indices.push_back(i3);
            result.indices.push_back(i2);
        }
    }
    return result;
}

ClothDesc make_cape(const CapeDesc& desc) {
#if defined(WHALE_CLOTH_RUST_BRIDGE) && WHALE_CLOTH_RUST_BRIDGE
    const WhaleClothCapeDescView view{desc.columns,
                                      desc.rows,
                                      desc.width,
                                      desc.length,
                                      {desc.top_center.x, desc.top_center.y, desc.top_center.z},
                                      {desc.right.x, desc.right.y, desc.right.z},
                                      {desc.down.x, desc.down.y, desc.down.z},
                                      desc.pinned_rows,
                                      desc.upper_joint,
                                      desc.lower_joint,
                                      desc.blend_rows};
    if (void* raw = whale_cloth_make_cape(&view)) {
        struct DescGuard {
            explicit DescGuard(void* value) noexcept : handle(value) {}
            ~DescGuard() {
                if (handle != nullptr) {
                    whale_cloth_desc_free(handle);
                }
            }
            void* handle;
        };
        const DescGuard guard(raw);
        ClothDesc out;
        const std::size_t rest_count = whale_cloth_desc_rest_count(raw);
        std::vector<float> rest(rest_count * 3);
        std::vector<float> uvs(rest_count * 2);
        std::vector<std::uint32_t> indices(whale_cloth_desc_index_count(raw));
        std::vector<std::uint8_t> pinned(rest_count);
        std::vector<float> weights(rest_count);
        const bool pulled =
            whale_cloth_desc_rest_copy(raw, rest.data(), rest.size()) == rest.size() &&
            whale_cloth_desc_uv_copy(raw, uvs.data(), uvs.size()) == uvs.size() &&
            whale_cloth_desc_index_copy(raw, indices.data(), indices.size()) == indices.size() &&
            whale_cloth_desc_pinned_copy(raw, pinned.data(), pinned.size()) == pinned.size() &&
            whale_cloth_desc_animation_weights_copy(raw, weights.data(), weights.size()) ==
                weights.size();
        if (pulled) {
            bool skin_ok = true;
            const std::size_t skin_count = whale_cloth_desc_skin_count(raw);
            out.skin.reserve(skin_count);
            for (std::size_t index = 0; index < skin_count; ++index) {
                SkinBinding binding;
                if (!whale_cloth_desc_skin_at(raw, index, binding.joint, binding.weight)) {
                    skin_ok = false;
                    break;
                }
                out.skin.push_back(binding);
            }
            if (skin_ok) {
                out.rest_positions.reserve(rest_count);
                out.uvs.reserve(rest_count);
                out.pinned.reserve(rest_count);
                out.animation_weights.reserve(rest_count);
                for (std::size_t index = 0; index < rest_count; ++index) {
                    out.rest_positions.push_back(
                        {rest[index * 3], rest[index * 3 + 1], rest[index * 3 + 2]});
                    out.uvs.push_back({uvs[index * 2], uvs[index * 2 + 1]});
                    out.pinned.push_back(pinned[index]);
                    out.animation_weights.push_back(weights[index]);
                }
                out.indices.reserve(indices.size());
                for (const std::uint32_t index_value : indices) {
                    out.indices.push_back(index_value);
                }
                return out;
            }
        }
    }
    // Bridge/pull failed: reference stays authoritative.
#endif
    return make_cape_reference(desc);
}

bool make_character_capsule(std::span<const Mat4> palette, u32 joint_a, const Vec3& bind_a,
                            u32 joint_b, const Vec3& bind_b, f32 radius, Collider& out) {
    if (radius <= 0.0f || static_cast<usize>(joint_a) >= palette.size() ||
        static_cast<usize>(joint_b) >= palette.size()) {
        return false;
    }
    out = Collider{};
    out.kind = ColliderKind::Capsule;
    out.a = palette[joint_a].transform_point(bind_a);
    out.b = palette[joint_b].transform_point(bind_b);
    out.radius = radius;
    out.enabled = true;
    if (!std::isfinite(out.a.x) || !std::isfinite(out.a.y) || !std::isfinite(out.a.z) ||
        !std::isfinite(out.b.x) || !std::isfinite(out.b.y) || !std::isfinite(out.b.z)) {
        return false;
    }
    return distance(out.a, out.b) > 1.0e-5f;
}

} // namespace whale::cloth
