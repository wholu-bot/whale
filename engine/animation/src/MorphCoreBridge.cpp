// Stopgap bridge, not a design. See the note at the bottom of this file.
#include "whale/visage/Morph.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_set>
#include <utility>
#include <vector>

namespace whale::anim {
namespace {

// Rust-side helpers in morph.rs: `sanitized` (non-finite -> 0) and `clamped`
// (sanitized, then f32::max(min) then f32::min(max)). Rust's f32::max/min
// return the non-NaN operand when the other is NaN, which std::max/std::min
// do not guarantee, so they are spelled out here to transcribe the Rust
// result for NaN bounds as well.
[[nodiscard]] f32 sanitized(f32 value) {
    return std::isfinite(value) ? value : 0.0f;
}

[[nodiscard]] f32 rust_max(f32 a, f32 b) {
    if (std::isnan(a)) {
        return b;
    }
    if (std::isnan(b)) {
        return a;
    }
    return a < b ? b : a;
}

[[nodiscard]] f32 rust_min(f32 a, f32 b) {
    if (std::isnan(a)) {
        return b;
    }
    if (std::isnan(b)) {
        return a;
    }
    return b < a ? b : a;
}

[[nodiscard]] f32 clamped(f32 value, f32 min_weight, f32 max_weight) {
    return rust_min(rust_max(sanitized(value), min_weight), max_weight);
}

[[nodiscard]] bool vec3_finite(const Vec3& value) {
    return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
}

// morph.rs corrective_step: hard step for a degenerate band, smoothstep
// across [threshold - band/2, threshold + band/2] otherwise.
[[nodiscard]] f32 corrective_step(f32 weight, f32 threshold, f32 band) {
    if (band <= 1.0e-6f) {
        return weight >= threshold ? 1.0f : 0.0f;
    }
    const f32 lower = threshold - band * 0.5f;
    const f32 t = rust_min(rust_max((weight - lower) / band, 0.0f), 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

// morph.rs renormalize_morph_vertices, shared by the apply path below.
u64 renormalize_morph_vertices(std::span<MorphVertex> vertices, std::span<const u8> touched,
                               MorphApplyStats& stats) {
    bool fallback_whole = false;
    for (const MorphVertex& vertex : vertices) {
        if (!vec3_finite(vertex.position)) {
            fallback_whole = true;
            break;
        }
    }
    const bool selective = !touched.empty() && !fallback_whole;
    u64 visited = 0;
    for (usize index = 0; index < vertices.size(); ++index) {
        if (selective && touched[index] == 0) {
            continue;
        }
        MorphVertex& vertex = vertices[index];
        if (!vec3_finite(vertex.position)) {
            vertex.position = Vec3::zero();
            stats.non_finite_vertices += 1;
        }
        const f32 normal_length_squared = length_squared(vertex.normal);
        if (normal_length_squared > 1.0e-12f) {
            vertex.normal = vertex.normal * (1.0f / std::sqrt(normal_length_squared));
        } else {
            vertex.normal = Vec3{0.0f, 1.0f, 0.0f};
        }
        vertex.tangent = vertex.tangent - vertex.normal * dot(vertex.normal, vertex.tangent);
        const f32 tangent_length_squared = length_squared(vertex.tangent);
        if (tangent_length_squared > 1.0e-12f) {
            vertex.tangent = vertex.tangent * (1.0f / std::sqrt(tangent_length_squared));
        } else {
            vertex.tangent = Vec3{1.0f, 0.0f, 0.0f};
        }
        visited += 1;
    }
    return visited;
}

// Rust's `round() as i32`: rounds half away from zero, NaN becomes 0, and
// out-of-range values saturate instead of invoking C++ cast UB.
[[nodiscard]] i32 rust_round_to_i32(f32 value) {
    const f64 rounded = std::round(static_cast<f64>(value));
    if (std::isnan(rounded)) {
        return 0;
    }
    if (rounded >= 2147483648.0) {
        return std::numeric_limits<i32>::max();
    }
    if (rounded <= -2147483649.0) {
        return std::numeric_limits<i32>::min();
    }
    return static_cast<i32>(rounded);
}

void set_error(std::string* error, std::string message) {
    if (error != nullptr) {
        *error = std::move(message);
    }
}

} // namespace

// ---------------------------------------------------------------------------
// MorphSet lookup/count. Mirrors MorphSet::find_hash / find_name /
// active_count in morph.rs (the name overload matches on the name hash,
// exactly like the Rust find_name). Pinned by the Rust validate_and_find
// test.
// ---------------------------------------------------------------------------

i32 MorphSet::find(u32 name_hash) const {
    for (usize index = 0; index < targets.size(); ++index) {
        if (targets[index].name_hash == name_hash) {
            return static_cast<i32>(index);
        }
    }
    return -1;
}

i32 MorphSet::find(std::string_view name) const {
    return find(hash_name(name));
}

u32 MorphSet::active_count(u32 lod) const {
    u32 count = 0;
    for (const MorphTarget& target : targets) {
        if (target.active_at_lod(lod)) {
            count += 1;
        }
    }
    return count;
}

// ---------------------------------------------------------------------------
// Weight combination. Mirrors combine_morph_weights / clamp_morph_weights /
// reset_morph_weights in morph.rs. The loop reads base and layer for an
// index before writing that index, in ascending order, so `out` may alias
// `base` (the aliasing the header promises). Pinned by the Rust
// combine_and_clamp_weights test.
// ---------------------------------------------------------------------------

void combine_morph_weights(std::span<const f32> base, std::span<const f32> layer, MorphCombine mode,
                           std::span<f32> out, f32 min_weight, f32 max_weight) {
    for (usize index = 0; index < out.size(); ++index) {
        const f32 base_value = index < base.size() ? sanitized(base[index]) : 0.0f;
        f32 value = base_value;
        if (index < layer.size()) {
            const f32 layer_value = sanitized(layer[index]);
            value = mode == MorphCombine::Additive ? base_value + layer_value : layer_value;
        }
        out[index] = clamped(value, min_weight, max_weight);
    }
}

void clamp_morph_weights(std::span<f32> weights, f32 min_weight, f32 max_weight) {
    for (f32& weight : weights) {
        weight = clamped(weight, min_weight, max_weight);
    }
}

void reset_morph_weights(const MorphSet& morphs, std::vector<f32>& weights) {
    weights.assign(morphs.targets.size(), 0.0f);
}

// ---------------------------------------------------------------------------
// Delta application. Mirrors apply_morphs in morph.rs, including the shared
// re-orthonormalization pass. The Rust function returns a fresh stats value;
// the C++ out-parameter form therefore overwrites *stats from zero (when
// non-null) instead of accumulating into the caller's struct.
// ---------------------------------------------------------------------------

bool apply_morphs(const MorphSet& morphs, std::span<const f32> weights, std::span<MorphVertex> vertices,
                  u32 lod, MorphApplyStats* stats, bool renormalize, bool renormalize_touched_only) {
    MorphApplyStats local{};
    const auto finish = [&](bool result) {
        if (stats != nullptr) {
            *stats = local;
        }
        return result;
    };

    if (morphs.targets.empty() || vertices.empty() || lod >= kMorphLodCount) {
        return finish(morphs.targets.empty() || lod < kMorphLodCount);
    }

    const usize vertex_limit = std::min(morphs.vertex_count, vertices.size());
    std::vector<u8> touched;
    if (renormalize && renormalize_touched_only) {
        touched.assign(vertices.size(), static_cast<u8>(0));
    }

    for (usize target_index = 0; target_index < morphs.targets.size(); ++target_index) {
        const MorphTarget& target = morphs.targets[target_index];
        if (!target.active_at_lod(lod) || target_index >= weights.size()) {
            local.skipped_targets += 1;
            continue;
        }
        const f32 weight = weights[target_index];
        if (!std::isfinite(weight) || std::fabs(weight) <= kMorphEpsilon) {
            local.skipped_targets += 1;
            continue;
        }

        const usize remaining = vertex_limit > static_cast<usize>(target.vertex_offset)
                                    ? vertex_limit - static_cast<usize>(target.vertex_offset)
                                    : 0;
        const usize count = std::min(target.deltas.size(), remaining);
        if (count == 0) {
            local.skipped_targets += 1;
            continue;
        }

        bool target_applied = false;
        for (usize index = 0; index < count; ++index) {
            const MorphDelta& delta = target.deltas[index];
            if (!morph_delta_finite(delta)) {
                continue;
            }
            const usize at = static_cast<usize>(target.vertex_offset) + index;
            MorphVertex& vertex = vertices[at];
            const Vec3 position = vertex.position + delta.position * weight;
            const Vec3 normal = vertex.normal + delta.normal * weight;
            const Vec3 tangent = vertex.tangent + delta.tangent * weight;
            if (!vec3_finite(position) || !vec3_finite(normal) || !vec3_finite(tangent)) {
                local.non_finite_vertices += 1;
                continue;
            }
            vertex.position = position;
            vertex.normal = normal;
            vertex.tangent = tangent;
            local.vertices_touched += 1;
            if (!touched.empty()) {
                touched[at] = static_cast<u8>(1);
            }
            target_applied = true;
        }
        if (target_applied) {
            local.applied_targets += 1;
        }
    }

    if (renormalize) {
        local.vertices_renormalized = renormalize_morph_vertices(vertices, touched, local);
    }
    return finish(true);
}

// ---------------------------------------------------------------------------
// Sparse weight sets. Mirrors apply_morph_weight_set /
// validate_morph_weight_set in morph.rs, in stored key order. The stats
// out-parameter is overwritten from zero, matching the fresh value the Rust
// function returns. Pinned by the Rust sparse_weight_sets_apply_in_order
// test; error strings are the Rust validator's, in its check order.
// ---------------------------------------------------------------------------

void apply_morph_weight_set(const MorphWeightSet& set, std::span<f32> weights, MorphCombine mode,
                            MorphWeightSetStats* stats, f32 min_weight, f32 max_weight) {
    MorphWeightSetStats local{};
    for (const MorphWeightKey& key : set.keys) {
        if (static_cast<usize>(key.target) >= weights.size() || !std::isfinite(key.weight)) {
            local.dropped_keys += 1;
            continue;
        }
        f32& destination = weights[key.target];
        const f32 base_value = clamped(destination, min_weight, max_weight);
        const f32 value = mode == MorphCombine::Additive ? base_value + key.weight : key.weight;
        destination = clamped(value, min_weight, max_weight);
        local.applied_keys += 1;
    }
    if (stats != nullptr) {
        *stats = local;
    }
}

bool validate_morph_weight_set(const MorphWeightSet& set, usize target_count, std::string* error) {
    if (set.name.empty()) {
        set_error(error, "morph weight set has an empty name");
        return false;
    }
    std::unordered_set<u32> seen;
    seen.reserve(set.keys.size());
    for (const MorphWeightKey& key : set.keys) {
        if (static_cast<usize>(key.target) >= target_count) {
            set_error(error, "morph weight set '" + set.name + "' names an out-of-range target");
            return false;
        }
        if (!seen.insert(key.target).second) {
            set_error(error, "morph weight set '" + set.name + "' names a target twice");
            return false;
        }
        if (!std::isfinite(key.weight)) {
            set_error(error, "morph weight set '" + set.name + "' contains a non-finite weight");
            return false;
        }
    }
    return true;
}

// ---------------------------------------------------------------------------
// Correctives. Mirrors evaluate_morph_correctives /
// validate_morph_corrective_set in morph.rs. Drivers are read from the
// sanitized snapshot of the base weights, so `out_weights` may alias
// `base_weights`. Note the Rust Between mode replaces the activation with
// 4*t*(1-t) on driver A clamped to [0, 1]; threshold_a/band_a do not enter
// it. The stats out-parameter is overwritten from zero, as above.
// ---------------------------------------------------------------------------

void evaluate_morph_correctives(const MorphSet& morphs, const MorphCorrectiveSet& correctives,
                                std::span<const f32> base_weights, std::span<f32> out_weights, u32 lod,
                                MorphCorrectiveStats* stats, f32 max_weight) {
    MorphCorrectiveStats local{};
    const f32 safe_max = rust_max(max_weight, 0.0f);
    const usize count = std::min(base_weights.size(), out_weights.size());

    std::vector<f32> drivers;
    drivers.reserve(count);
    for (usize index = 0; index < count; ++index) {
        drivers.push_back(clamped(base_weights[index], 0.0f, safe_max));
    }
    for (usize index = 0; index < out_weights.size(); ++index) {
        out_weights[index] = index < count ? drivers[index] : 0.0f;
    }

    for (const MorphCorrective& corrective : correctives.correctives) {
        local.evaluated += 1;
        const u8 lod_bit = lod < kMorphLodCount ? static_cast<u8>(1u << lod) : static_cast<u8>(0);
        if (morphs.targets.empty() || static_cast<usize>(corrective.output_target) >= out_weights.size() ||
            static_cast<usize>(corrective.output_target) >= morphs.targets.size() ||
            !morphs.targets[corrective.output_target].active_at_lod(lod) ||
            (corrective.lod_mask & lod_bit) == 0) {
            local.lod_skipped += 1;
            continue;
        }

        const f32 driver_a =
            static_cast<usize>(corrective.driver_a) < count ? drivers[corrective.driver_a] : 0.0f;
        const f32 driver_b =
            static_cast<usize>(corrective.driver_b) < count ? drivers[corrective.driver_b] : 0.0f;

        f32 activation = corrective_step(driver_a, corrective.threshold_a, corrective.band_a);
        switch (corrective.mode) {
        case MorphCorrectiveMode::Single:
            break;
        case MorphCorrectiveMode::Pair:
            activation *= corrective_step(driver_b, corrective.threshold_b, corrective.band_b);
            break;
        case MorphCorrectiveMode::Between: {
            const f32 t = rust_min(rust_max(driver_a, 0.0f), 1.0f);
            activation = 4.0f * t * (1.0f - t);
            break;
        }
        }

        const f32 scale = std::isfinite(corrective.scale) ? rust_max(corrective.scale, 0.0f) : 0.0f;
        const f32 delta = activation * scale;
        if (!(delta > kMorphEpsilon)) {
            continue;
        }
        const f32 before = out_weights[corrective.output_target];
        const f32 after = clamped(before + delta, 0.0f, safe_max);
        if (after != before + delta) {
            local.clamped += 1;
        }
        out_weights[corrective.output_target] = after;
        local.activated += 1;
    }

    if (stats != nullptr) {
        *stats = local;
    }
}

bool validate_morph_corrective_set(const MorphSet& morphs, const MorphCorrectiveSet& correctives,
                                   std::string* error) {
    if (correctives.name.empty()) {
        set_error(error, "corrective set has an empty name");
        return false;
    }
    std::unordered_set<std::string> names;
    for (const MorphCorrective& corrective : correctives.correctives) {
        if (corrective.name.empty()) {
            set_error(error, "corrective has an empty name");
            return false;
        }
        if (!names.insert(corrective.name).second) {
            set_error(error, "duplicate corrective name '" + corrective.name + "'");
            return false;
        }
        if (static_cast<usize>(corrective.output_target) >= morphs.targets.size() ||
            static_cast<usize>(corrective.driver_a) >= morphs.targets.size() ||
            (corrective.mode == MorphCorrectiveMode::Pair &&
             static_cast<usize>(corrective.driver_b) >= morphs.targets.size())) {
            set_error(error, "corrective '" + corrective.name + "' names an out-of-range target");
            return false;
        }
        if (!std::isfinite(corrective.threshold_a) || !std::isfinite(corrective.band_a) ||
            !std::isfinite(corrective.threshold_b) || !std::isfinite(corrective.band_b) ||
            !std::isfinite(corrective.scale)) {
            set_error(error, "corrective '" + corrective.name + "' contains a non-finite parameter");
            return false;
        }
        if (corrective.lod_mask == 0) {
            set_error(error, "corrective '" + corrective.name + "' is active at no LOD");
            return false;
        }
    }
    return true;
}

// ---------------------------------------------------------------------------
// Bounded active-target selection. Mirrors select_active_morphs in
// morph.rs: rank by descending |weight| with ascending target index on
// ties, apply the count and delta-op budgets in that ranked order, then
// restore ascending target order. The out set is overwritten from empty,
// matching the fresh value the Rust function returns.
// ---------------------------------------------------------------------------

void select_active_morphs(const MorphSet& morphs, std::span<const f32> weights, u32 lod,
                          const MorphActiveBudget& budget, MorphActiveSet& out) {
    out = MorphActiveSet{};
    if (lod >= kMorphLodCount) {
        return;
    }

    struct Candidate {
        u32 target = 0;
        f32 weight = 0.0f;
        u64 ops = 0;
    };
    std::vector<Candidate> candidates;
    candidates.reserve(morphs.targets.size());
    for (usize index = 0; index < morphs.targets.size(); ++index) {
        const MorphTarget& target = morphs.targets[index];
        if (!target.active_at_lod(lod) || index >= weights.size()) {
            continue;
        }
        const f32 weight = weights[index];
        if (!std::isfinite(weight) || std::fabs(weight) <= kMorphEpsilon) {
            continue;
        }
        candidates.push_back(
            Candidate{static_cast<u32>(index), weight, static_cast<u64>(target.deltas.size()) * 3u});
    }

    std::sort(candidates.begin(), candidates.end(), [](const Candidate& a, const Candidate& b) {
        const f32 abs_a = std::fabs(a.weight);
        const f32 abs_b = std::fabs(b.weight);
        if (abs_a != abs_b) {
            return abs_b < abs_a;
        }
        return a.target < b.target;
    });

    const u32 limit = std::min(budget.max_active_targets, kMorphMaxTargets);
    for (const Candidate& candidate : candidates) {
        const bool over_count = static_cast<u32>(out.targets.size()) >= limit;
        const u64 remaining_ops =
            budget.max_delta_ops >= candidate.ops ? budget.max_delta_ops - candidate.ops : 0;
        const bool over_ops = candidate.ops > budget.max_delta_ops || out.delta_ops > remaining_ops;
        if (over_count || over_ops) {
            out.dropped_targets += 1;
            continue;
        }
        out.targets.push_back(candidate.target);
        out.weights.push_back(candidate.weight);
        out.delta_ops += candidate.ops;
    }

    std::vector<usize> order(out.targets.size());
    for (usize index = 0; index < order.size(); ++index) {
        order[index] = index;
    }
    std::sort(order.begin(), order.end(), [&](usize a, usize b) { return out.targets[a] < out.targets[b]; });
    std::vector<u32> targets;
    std::vector<f32> selected_weights;
    targets.reserve(order.size());
    selected_weights.reserve(order.size());
    for (const usize index : order) {
        targets.push_back(out.targets[index]);
        selected_weights.push_back(out.weights[index]);
    }
    out.targets = std::move(targets);
    out.weights = std::move(selected_weights);
}

// ---------------------------------------------------------------------------
// CPU skinning mirror. Mirrors skin_morph_vertices in morph.rs. The C++
// Mat4 is the same column-major layout as the Rust Mat4, transform_point /
// transform_direction match (including the 1e-6 perspective-divide rule),
// and whale::normalize matches Rust Vec3::normalized (zero stays zero), so
// the elementwise palette blend transcribes directly.
// ---------------------------------------------------------------------------

void skin_morph_vertices(std::span<const MorphVertex> local, std::span<const Vec4> joints,
                         std::span<const Vec4> weights, std::span<const Mat4> palette,
                         std::span<MorphVertex> out) {
    const usize count = std::min(std::min(local.size(), joints.size()), std::min(weights.size(), out.size()));
    for (usize index = 0; index < count; ++index) {
        const Vec4 joint = joints[index];
        const Vec4 weight = weights[index];
        const f32 components[4] = {weight.x, weight.y, weight.z, weight.w};
        const f32 indices[4] = {joint.x, joint.y, joint.z, joint.w};

        Mat4 skin = Mat4::zero();
        f32 weight_sum = 0.0f;
        for (usize component = 0; component < 4; ++component) {
            const f32 component_weight = components[component];
            if (!std::isfinite(component_weight) || component_weight <= 0.0f) {
                continue;
            }
            const i32 bone = rust_round_to_i32(indices[component]);
            if (bone < 0 || static_cast<usize>(bone) >= palette.size()) {
                continue;
            }
            const Mat4& matrix = palette[static_cast<usize>(bone)];
            for (usize element = 0; element < 16; ++element) {
                skin.m[element] += matrix.m[element] * component_weight;
            }
            weight_sum += component_weight;
        }
        if (weight_sum <= 0.0f) {
            skin = Mat4::identity();
        }

        MorphVertex result;
        result.position = skin.transform_point(local[index].position);
        result.normal = normalize(skin.transform_direction(local[index].normal));
        result.tangent = normalize(skin.transform_direction(local[index].tangent));
        out[index] = result;
    }
}

// Mirrors set_morph_lod_range in morph.rs: both ends clamp to the last LOD,
// and an empty range leaves a zero mask.
void set_morph_lod_range(MorphTarget& target, u32 first_lod, u32 last_lod) {
    const u32 begin = std::min(first_lod, kMorphLodCount - 1);
    const u32 end = std::min(last_lod, kMorphLodCount - 1);
    u8 mask = 0;
    for (u32 lod = begin; lod <= end; ++lod) {
        mask = static_cast<u8>(mask | static_cast<u8>(1u << lod));
    }
    target.lod_mask = mask;
}

// ---------------------------------------------------------------------------
// Stopgap, and how to remove it
// ---------------------------------------------------------------------------
// The Rust side of this module owns the morph core evaluation logic
// (engine/animation/src/morph.rs), but it does not export a C++ ABI for the
// declarations defined above, while C++ callers -- the Visage sample and the
// unit tests among them -- need them out-of-line. That gap is what stops
// those binaries from linking at all.
//
// So this file fills the gap with C++ transcriptions of the Rust bodies
// above. It is a stopgap with two known consequences, both of which belong
// to whoever finishes the bridge rather than to this file:
//
//   * it is a *second* implementation of the same rules. If the Rust rules
//     change, this does not follow them. The two agree today because both
//     were transcribed from the same Rust bodies;
//   * when the Rust side eventually exports the C++ ABI, these definitions
//     become duplicate symbols and the link fails loudly. That failure is
//     the intended end state: delete this file and delete the
//     `src/MorphCoreBridge.cpp` line from engine/animation/CMakeLists.txt,
//     and nothing else needs to change.
//
// Deliberately NOT defined here: apply_morphs_selected. Its C++ declaration
// takes no buffer state, but MorphBufferState.h documents the process-wide
// guard wrappers as "used by apply_morphs_selected" (consulted when the
// opt-in is on), while the Rust original takes an explicit
// Option<MorphBufferState> instead. Plain-apply (the Rust None path) and
// guard-then-apply (the documented C++ path) diverge when the opt-in is
// enabled, so that choice is left to whoever finishes the bridge rather
// than guessed by this stopgap.
//
// There is no way to make the bridge delegate to the Rust functions as
// things stand, because the Rust exports do not take the C++ structures.
// Fixing that is a design decision about the FFI, not a gap this file
// should guess at.

} // namespace whale::anim
