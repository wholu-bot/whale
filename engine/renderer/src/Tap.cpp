#include "whale/tap/Tap.h"

#include <algorithm>
#include <cmath>

namespace whale::tap {
namespace {

constexpr f32 kPi = 3.14159265358979323846f;
constexpr f32 kInv8Pi = 1.0f / (8.0f * kPi);

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 non_negative(f32 value) { return std::fmax(finite_or_zero(value), 0.0f); }

// The profile has a division by the mean free path in it, and a path of zero
// means the profile returns nothing rather than a pole. This floor keeps the
// divisor real without changing any path a profile would actually be authored
// with.
f32 positive_or_zero(f32 value) { return non_negative(value); }

f32 safe_positive(f32 value, f32 floor_value) {
    return std::fmax(finite_or_zero(value), floor_value);
}

} // namespace

f32 scaling_factor(f32 surface_albedo, Scaling scaling) {
    const f32 a = finite_or_zero(surface_albedo);
    switch (scaling) {
    case Scaling::DiffuseSurface:
        return 1.9f - a + 3.5f * std::pow(a - 0.8f, 2.0f);
    case Scaling::SearchLight:
        return 3.5f + 100.0f * std::pow(a - 0.33f, 4.0f);
    case Scaling::Perpendicular:
    default:
        return 1.85f - a + 7.0f * std::pow(std::fabs(a - 0.8f), 3.0f);
    }
}

f32 falloff(f32 radius_mm, f32 surface_albedo, f32 scaling, f32 diffuse_mean_free_path_mm) {
    const f32 path = positive_or_zero(diffuse_mean_free_path_mm);
    if (path <= 0.0f) {
        // A channel that absorbs everything it is given returns nothing, at any
        // radius, rather than dividing by zero.
        return 0.0f;
    }
    // The albedo scales the whole response, so a non-finite one would turn every
    // tap of a table into a non-finite weight. A texture fetch is not a
    // guarantee that the number it returned is finite.
    const f32 albedo = finite_or_zero(surface_albedo);
    const f32 inverse_path = 1.0f / safe_positive(scaling, 1.0e-6f);
    const f32 ratio = non_negative(radius_mm) / path;
    const f32 exponent = -ratio / inverse_path;
    const f32 numerator = std::exp(exponent) + std::exp(exponent / 3.0f);
    return albedo * std::fmax(numerator / (inverse_path * path) * kInv8Pi, 0.0f);
}

Vec3 scaling_factor(const Vec3& surface_albedo, Scaling scaling) {
    return Vec3{scaling_factor(surface_albedo.x, scaling),
                scaling_factor(surface_albedo.y, scaling),
                scaling_factor(surface_albedo.z, scaling)};
}

Vec3 falloff(f32 radius_mm, const Vec3& surface_albedo, const Vec3& scaling,
             const Vec3& diffuse_mean_free_path_mm) {
    return Vec3{
        falloff(radius_mm, surface_albedo.x, scaling.x, diffuse_mean_free_path_mm.x),
        falloff(radius_mm, surface_albedo.y, scaling.y, diffuse_mean_free_path_mm.y),
        falloff(radius_mm, surface_albedo.z, scaling.z, diffuse_mean_free_path_mm.z)};
}

f32 response(f32 radius_mm, f32 surface_albedo, f32 scaling, f32 diffuse_mean_free_path_mm) {
    const f32 path = positive_or_zero(diffuse_mean_free_path_mm);
    if (path <= 0.0f) {
        return 0.0f;
    }
    const f32 albedo = finite_or_zero(surface_albedo);
    const f32 scale = finite_or_zero(scaling);
    const f32 r = non_negative(radius_mm) / path;
    return 0.25f * albedo * (std::exp(-scale * r) + 3.0f * std::exp(-scale * r / 3.0f));
}

Vec3 response(f32 radius_mm, const Vec3& surface_albedo, const Vec3& scaling,
             const Vec3& diffuse_mean_free_path_mm) {
    return Vec3{
        response(radius_mm, surface_albedo.x, scaling.x, diffuse_mean_free_path_mm.x),
        response(radius_mm, surface_albedo.y, scaling.y, diffuse_mean_free_path_mm.y),
        response(radius_mm, surface_albedo.z, scaling.z, diffuse_mean_free_path_mm.z)};
}

f32 radius_from_uniform(f32 scaled_mean_free_path_mm, f32 uniform) {
    // The draw is clamped strictly below one, because the inverse of the
    // cumulative sum runs off to infinity as the argument approaches one, and a
    // distance that is not finite poisons every division downstream.
    const f32 path = non_negative(scaled_mean_free_path_mm);
    const f32 u = std::clamp(finite_or_zero(uniform), 0.0f, 1.0f - kDrawClamp);
    // The complement is what the inversion is written against, and it is now
    // bounded below by the clamp, so nothing here divides by zero.
    const f32 complement = 1.0f - u;
    const f32 cross = 2.0f * complement;
    const f32 root = std::sqrt(1.0f + 4.0f * complement * complement);
    const f32 g = 1.0f + 4.0f * complement * (cross + root);
    const f32 third = 1.0f / 3.0f;
    const f32 cubed = std::pow(g, third);
    const f32 pulled = (1.0f + 1.0f / cubed + cubed) / (4.0f * complement);
    const f32 distance = path * 3.0f * std::log(safe_positive(pulled, 1.0e-9f));
    // The formula slightly overshoots at the near end, which would put a sample
    // behind the surface; zero is the honest answer there.
    return std::fmax(distance, 0.0f);
}

f32 radius_from_uniform(const Profile& profile, u32 channel, Scaling scaling, f32 uniform) {
    const u32 index = std::clamp(channel, 0u, 2u);
    const Vec3 albedo = profile.surface_albedo;
    const Vec3 factor = scaling_factor(albedo, scaling);
    const f32 scaled = (index == 0 ? profile.diffuse_mean_free_path_mm.x
                                   : (index == 1 ? profile.diffuse_mean_free_path_mm.y
                                                 : profile.diffuse_mean_free_path_mm.z)) /
                       (index == 0 ? factor.x : (index == 1 ? factor.y : factor.z));
    return radius_from_uniform(scaled, uniform);
}

f32 table_span(u32 non_mirrored_taps) {
    const u32 taps = std::clamp(non_mirrored_taps, 1u, kMaxTableTaps / 2u);
    // A wider working set needs a wider span, or the outer taps drift apart from
    // the profile's tail instead of sampling more of it.
    const i32 working_set = 2 * static_cast<i32>(taps) - 1;
    return working_set > 20 ? 3.0f : 2.0f;
}

// Component-wise division with a floored divisor, because a channel's mean free
// path divided by a non-positive scaling factor is not a distance.
Vec3 safe_divide(const Vec3& value, const Vec3& divisor, f32 floor_value) {
    return Vec3{value.x / safe_positive(divisor.x, floor_value),
                value.y / safe_positive(divisor.y, floor_value),
                value.z / safe_positive(divisor.z, floor_value)};
}

// The cumulative sum at a radius, per channel, evaluated one channel at a time
// because the profile's path is per channel.
Vec3 cumulative_sum(const Vec3& scaled_path_mm, const Vec3& radius_mm) {
    auto at = [](const Vec3& path, const Vec3& radius, u32 channel) {
        const f32 value = channel == 0 ? radius.x : (channel == 1 ? radius.y : radius.z);
        return span::diffusion_cdf(channel == 0 ? path.x : (channel == 1 ? path.y : path.z), value);
    };
    return Vec3{at(scaled_path_mm, radius_mm, 0), at(scaled_path_mm, radius_mm, 1),
                at(scaled_path_mm, radius_mm, 2)};
}

TapTable build_binned_table(const Profile& profile, u32 non_mirrored_taps, Scaling scaling) {
    TapTable table;
    const u32 taps = std::clamp(non_mirrored_taps, 1u, kMaxTableTaps / 2u);
    const i32 working_set = 2 * static_cast<i32>(taps) - 1;
    if (working_set < 1 || working_set >= static_cast<i32>(kMaxTableTaps) || taps < 2u) {
        // A single tap has no bin to integrate and no span to divide by, so the
        // layout starts at two. The caller asking for less gets an empty table
        // rather than a table of one meaningless entry.
        return table;
    }

    const f32 span = table_span(taps);
    // The reference floors the authoring radius at one millimetre: a radius of
    // zero would make every bin edge zero and the whole table one bin.
    const f32 radius = std::fmax(finite_or_zero(profile.scatter_radius_mm), 1.0f);
    const Vec3 factor = scaling_factor(profile.surface_albedo, scaling);
    // The distance light travels, corrected for how much of the distribution the
    // surface's albedo lets through.
    const Vec3 scaled = safe_divide(profile.diffuse_mean_free_path_mm, factor, 1.0e-6f);

    // The normalising peak: the cumulative sum at the outer radius. Note that the
    // reference evaluates it at the outer *radius*, while the bins it integrates
    // are laid out in the *square* of it -- the two are not the same number, and
    // conflating them changes the table's total energy. The unit tests pin this.
    const f32 outer = span * (1.0f + 0.5f / static_cast<f32>(taps - 1));
    const Vec3 peak = cumulative_sum(scaled, Vec3{radius * outer, radius * outer, radius * outer});
    const Vec3 scale{
        peak.x > 0.0f ? 1.0f / peak.x : 0.0f,
        peak.y > 0.0f ? 1.0f / peak.y : 0.0f,
        peak.z > 0.0f ? 1.0f / peak.z : 0.0f,
    };

    table.taps.resize(taps);
    for (u32 i = 0; i < taps; ++i) {
        // Bin edges in the squared coordinate, so the bins are contiguous: bin i's
        // inner edge is bin i-1's outer edge exactly, and the weights telescope.
        const f32 index = static_cast<f32>(i);
        const f32 r0 = span * (index - 0.5f) / static_cast<f32>(taps - 1);
        const f32 r1 = span * (index + 0.5f) / static_cast<f32>(taps - 1);
        const f32 x0 = r0 * r0 / span;
        const f32 x1 = r1 * r1 / span;
        const Vec3 inner = cumulative_sum(scaled, Vec3{radius * x0, radius * x0, radius * x0});
        const Vec3 outer_sum = cumulative_sum(scaled, Vec3{radius * x1, radius * x1, radius * x1});
        // The centre tap integrates from the origin, not from a bin edge below
        // it -- below the origin there is no surface and no energy. Without this
        // the centre tap's two edges coincide and it reports nothing at all, which
        // is the single most likely way to build a filter that drops its own
        // brightest sample.
        const bool centre = index == 0.0f;
        const Vec3 low = centre ? Vec3{0.0f, 0.0f, 0.0f} : inner;
        Vec3 weight{(outer_sum.x - low.x) * scale.x, (outer_sum.y - low.y) * scale.y,
                    (outer_sum.z - low.z) * scale.z};
        // The tap's own position: the bin's inner radius in the squared
        // coordinate, doubled to recover the step the profile was integrated
        // over.
        const f32 denom = static_cast<f32>(taps - 1);
        const f32 x = span * (index * index) / (denom * denom);
        table.taps[i] = Tap{2.0f * x * radius, weight};
    }
    return table;
}

TapTable build_tap_table(const Profile& profile, u32 non_mirrored_taps, Scaling scaling) {
    TapTable table;
    const u32 taps = std::clamp(non_mirrored_taps, 1u, kMaxTableTaps / 2u);
    const i32 working_set = 2 * static_cast<i32>(taps) - 1;
    if (working_set < 1 || working_set >= static_cast<i32>(kMaxTableTaps)) {
        // Nothing safe to lay out, so the table is empty rather than malformed.
        return table;
    }

    const f32 span = table_span(taps);
    const f32 step = 2.0f * span / static_cast<f32>(working_set - 1);
    std::vector<f32> position(static_cast<usize>(working_set));
    for (i32 i = 0; i < working_set; ++i) {
        const f32 raw = -span + static_cast<f32>(i) * step;
        const f32 sign = raw < 0.0f ? -1.0f : 1.0f;
        const f32 magnitude = std::pow(std::fabs(raw), kOffsetExponent);
        position[static_cast<usize>(i)] =
            span * sign * magnitude / std::pow(span, kOffsetExponent);
    }
    // The centre tap is the origin. Rounding can leave it a hair off, and a
    // non-zero centre tap is a filter that is symmetric about the wrong point.
    position[static_cast<usize>(working_set / 2)] = 0.0f;

    const Vec3 factor = scaling_factor(profile.surface_albedo, scaling);
    const f32 radius = non_negative(profile.scatter_radius_mm);

    std::vector<Vec3> weight(static_cast<usize>(working_set));
    for (i32 i = 0; i < working_set; ++i) {
        const auto index = static_cast<usize>(i);
        // The weight is the profile integrated across the tap's own cell, not
        // the profile's value at its centre. A curved profile loses energy under
        // point sampling, and this one is strongly curved.
        const f32 near = i > 0 ? std::fabs(position[index] - position[static_cast<usize>(i - 1)])
                               : 0.0f;
        const f32 far = i < working_set - 1
                            ? std::fabs(position[index] - position[static_cast<usize>(i + 1)])
                            : 0.0f;
        const f32 cell = 0.5f * (near + far);
        const Vec3 value = falloff(std::fabs(position[index]) * radius, profile.surface_albedo,
                                   factor, profile.diffuse_mean_free_path_mm);
        weight[index] = value * cell;
    }

    // A tap's stored position is the *step*, which is twice the distance the
    // profile was integrated over. Keeping the two apart is what stops the table
    // from quietly changing scale.
    for (auto& offset : position) {
        offset *= kPositionScale;
    }

    // Fold the working set so the origin comes first. The centre is lifted out,
    // the rest are shifted, and it goes back at the front.
    const Tap centre{position[static_cast<usize>(working_set / 2)],
                     weight[static_cast<usize>(working_set / 2)]};
    for (i32 i = working_set / 2; i > 0; --i) {
        position[static_cast<usize>(i)] = position[static_cast<usize>(i - 1)];
        weight[static_cast<usize>(i)] = weight[static_cast<usize>(i - 1)];
    }
    position[0] = centre.offset_mm;
    weight[0] = centre.weight;

    // The working set is normalised as a whole, so a half table sums to one half.
    // A profile with no energy in it yields a zero table rather than a division
    // by zero, which is the one place this deliberately differs from a literal
    // transcription.
    Vec3 total{0.0f, 0.0f, 0.0f};
    for (const Vec3& value : weight) {
        total.x += value.x;
        total.y += value.y;
        total.z += value.z;
    }
    const Vec3 scale{total.x > 0.0f ? 1.0f / total.x : 0.0f, total.y > 0.0f ? 1.0f / total.y : 0.0f,
                     total.z > 0.0f ? 1.0f / total.z : 0.0f};
    for (Vec3& value : weight) {
        value = Vec3{value.x * scale.x, value.y * scale.y, value.z * scale.z};
    }

    // Emit the centre and the positive side. The negative side is never stored,
    // because the pass that consumes this table visits both.
    table.taps.resize(taps);
    table.taps[0] = Tap{centre.offset_mm, weight[0]};
    for (u32 i = 0; i + 1 < taps; ++i) {
        const auto index = static_cast<usize>(taps + i);
        table.taps[i + 1] = Tap{position[index], weight[index]};
    }
    return table;
}

} // namespace whale::tap