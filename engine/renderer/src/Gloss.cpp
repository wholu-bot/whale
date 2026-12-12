#include "whale/gloss/Gloss.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace whale::gloss {
namespace {

constexpr f32 kPi = 3.14159265358979323846f;

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 unit(f32 value) { return std::clamp(finite_or_zero(value), 0.0f, 1.0f); }

// Bit-reversal of a 32-bit word: the radical inverse in base 2, which is what the
// Hammersley y axis needs. Unmatched low bits stay zero.
u32 reverse_bits(u32 bits) {
    bits = ((bits & 0x55555555u) << 1u) | ((bits & 0xAAAAAAAAu) >> 1u);
    bits = ((bits & 0x33333333u) << 2u) | ((bits & 0xCCCCCCCCu) >> 2u);
    bits = ((bits & 0x0F0F0F0Fu) << 4u) | ((bits & 0xF0F0F0F0u) >> 4u);
    bits = ((bits & 0x00FF00FFu) << 8u) | ((bits & 0xFF00FF00u) >> 8u);
    return (bits << 16u) | (bits >> 16u);
}

// Density of the isotropic visible-GGX normal distribution, evaluated on the
// hemisphere of half vectors for a view direction. `view.z` is NoV.
f32 distribution_ggx(f32 no_h, f32 alpha2) {
    const f32 d = no_h * no_h * (alpha2 - 1.0f) + 1.0f;
    return alpha2 / (kPi * d * d);
}

} // namespace

Vec2 hammersley(u32 index, u32 count) {
    if (count == 0) {
        return Vec2{0.0f, 0.0f};
    }
    const f32 x = static_cast<f32>(index) * (1.0f / static_cast<f32>(count));
    const f32 y = static_cast<f32>(reverse_bits(index)) * 2.3283064365386963e-10f;
    return Vec2{x, y};
}

Vec3 sample_curve(const ResponseCurve& curve, f32 t) {
    const f32 clamped = unit(t);
    if (curve.stops.empty()) {
        return Vec3{0.0f, 0.0f, 0.0f};
    }
    // A single stop is a constant response. Everything else interpolates between the
    // stops that bracket t, and clamps outside.
    if (curve.stops.size() == 1) {
        return curve.stops.front();
    }
    Vec3 previous = curve.stops.front();
    f32 previous_position = 0.0f;
    bool found = false;
    for (usize i = 1; i < curve.stops.size(); ++i) {
        const Vec3 stop = curve.stops[i];
        const f32 position = static_cast<f32>(i) / static_cast<f32>(curve.stops.size() - 1);
        if (clamped <= position) {
            const f32 span = position - previous_position;
            const f32 amount = span > 0.0f ? (clamped - previous_position) / span : 0.0f;
            return previous + (stop - previous) * amount;
        }
        previous = stop;
        previous_position = position;
        found = true;
    }
    (void)found;
    return curve.stops.back();
}

HighlightTable build_direct_table(const HighlightResponse& response, u32 size) {
    HighlightTable table;
    table.width = size;
    table.height = size;
    table.cells.reserve(static_cast<usize>(size) * static_cast<usize>(size));
    const f32 step = size > 1 ? 1.0f / static_cast<f32>(size - 1) : 0.0f;
    for (u32 y = 0; y < size; ++y) {
        const Vec3 light = sample_curve(response.light, static_cast<f32>(y) * step);
        for (u32 x = 0; x < size; ++x) {
            const Vec3 view = sample_curve(response.view, static_cast<f32>(x) * step);
            table.cells.push_back(Vec3{light.x * view.x, light.y * view.y, light.z * view.z});
        }
    }
    return table;
}

Vec3 evaluate_highlight(const HighlightTable& table, f32 u, f32 v) {
    if (table.width == 0 || table.height == 0 || table.cells.empty()) {
        return Vec3{0.0f, 0.0f, 0.0f};
    }
    const f32 s = unit(u);
    const f32 t = unit(v);
    const f32 fx = std::floor(s * static_cast<f32>(table.width - 1) + 0.0f);
    const f32 fy = std::floor(t * static_cast<f32>(table.height - 1) + 0.0f);
    const auto x = static_cast<u32>(std::clamp(fx, 0.0f, static_cast<f32>(table.width - 1)));
    const auto y = static_cast<u32>(std::clamp(fy, 0.0f, static_cast<f32>(table.height - 1)));
    return table.cells[static_cast<usize>(y) * static_cast<usize>(table.width) +
                       static_cast<usize>(x)];
}

Vec3 evaluate_highlight(const HighlightTable& table, AxisPair pair, f32 no_v, f32 no_l, f32 vo_h,
                        f32 no_h) {
    if (pair == AxisPair::HalfVector) {
        return evaluate_highlight(table, vo_h, no_h);
    }
    return evaluate_highlight(table, no_v, no_l);
}

// The Smith visibility of the view direction: how much of the distribution the
// view can actually see. The GGX form is normalised against *projected* area --
// integral(D * NoH) over the hemisphere is one, not integral(D) -- so a density
// built from it has to carry the visibility or it stops integrating to one. On
// axis the two agree, which is where a naive form looks correct.
f32 view_visibility(f32 no_v, f32 a2) {
    const f32 disk = no_v * no_v * (1.0f - a2) + a2;
    return 2.0f * no_v / (no_v + std::sqrt(std::fmax(disk, 0.0f)));
}

f32 visible_ggx_pdf(Vec3 view, Vec3 half, f32 alpha) {
    const f32 a = std::fmax(finite_or_zero(alpha), 1.0e-4f);
    const f32 a2 = a * a;
    // The visible-normal density: the normal distribution weighted by how much of
    // it the view sees.
    //   pdf(h) = D(h) * G1(v) * max(0, dot(view, half)) / NoV
    const f32 no_v = std::fmax(view.z, 1.0e-4f);
    const f32 no_h = std::fmax(half.z, 0.0f);
    const f32 vo_h = std::fmax(dot(view, half), 0.0f);
    if (vo_h <= 0.0f) {
        return 0.0f;
    }
    const f32 d = distribution_ggx(no_h, a2);
    return d * view_visibility(no_v, a2) * vo_h / no_v;
}

DirectionalSample sample_visible_ggx(Vec2 e, f32 alpha, Vec3 view) {
    const f32 a = std::fmax(finite_or_zero(alpha), 1.0e-4f);
    const f32 e1 = std::clamp(finite_or_zero(e.x), 0.0f, 1.0f);
    const f32 e2 = std::clamp(finite_or_zero(e.y), 0.0f, 1.0f);

    // Stretch the view into the canonical hemisphere so anisotropy-corrected GGX
    // reduces to the isotropic case, then sample the spherical-cap distribution.
    const f32 view_length = std::sqrt((a * view.x) * (a * view.x) + (a * view.y) * (a * view.y) +
                                      view.z * view.z);
    const Vec3 stretched{a * view.x, a * view.y, view.z};
    const Vec3 basis_center = stretched * (1.0f / std::fmax(view_length, 1.0e-8f));

    const f32 phi = 2.0f * kPi * e1;
    const f32 z = 1.0f - (1.0f + basis_center.z) * e2;
    const f32 sin_theta = std::sqrt(std::fmax(1.0f - z * z, 0.0f));
    Vec3 half{sin_theta * std::cos(phi), sin_theta * std::sin(phi), z};
    half.x += basis_center.x;
    half.y += basis_center.y;
    half.z += basis_center.z;

    // Unstretch. A negative z would fold the half vector below the horizon; clamping
    // to zero keeps the sampler on the hemisphere.
    const f32 length = std::sqrt((a * half.x) * (a * half.x) + (a * half.y) * (a * half.y) +
                                 std::fmax(half.z, 0.0f) * std::fmax(half.z, 0.0f));
    const Vec3 normalized{a * half.x / std::fmax(length, 1.0e-8f),
                          a * half.y / std::fmax(length, 1.0e-8f),
                          std::fmax(half.z, 0.0f) / std::fmax(length, 1.0e-8f)};
    return DirectionalSample{normalized, visible_ggx_pdf(view, normalized, a)};
}

HighlightTable convolve_environment(const HighlightTable& table, u32 size, u32 samples) {
    HighlightTable out;
    out.width = size;
    out.height = size;
    out.cells.assign(static_cast<usize>(size) * static_cast<usize>(size), Vec3{0.0f, 0.0f, 0.0f});
    if (table.width == 0 || table.height == 0 || table.cells.empty()) {
        return out;
    }
    const u32 budget = std::clamp<u32>(samples, 1, 4096);
    const f32 roughness_step = size > 1 ? 1.0f / static_cast<f32>(size - 1) : 0.0f;
    for (u32 y = 0; y < size; ++y) {
        const f32 roughness = std::fmax(static_cast<f32>(y) * roughness_step, 0.02f);
        const f32 alpha = roughness * roughness;
        for (u32 x = 0; x < size; ++x) {
            const f32 no_v = (static_cast<f32>(x) + 0.5f) / static_cast<f32>(size);
            const Vec3 view{std::sqrt(std::fmax(1.0f - no_v * no_v, 0.0f)), 0.0f, no_v};
            Vec3 accumulated{0.0f, 0.0f, 0.0f};
            f32 weight = 0.0f;
            for (u32 i = 0; i < budget; ++i) {
                const DirectionalSample sample = sample_visible_ggx(hammersley(i, budget), alpha, view);
                const Vec3 light = sample.half * (2.0f * dot(view, sample.half)) - view;
                if (light.z <= 0.0f || sample.pdf <= 0.0f) {
                    continue;
                }
                const f32 no_l = std::clamp(light.z, 0.0f, 1.0f);
                const f32 no_h = std::clamp(sample.half.z, 0.0f, 1.0f);
                const f32 vo_h = std::clamp(dot(view, sample.half), 0.0f, 1.0f);
                accumulated += evaluate_highlight(table, AxisPair::HalfVector, no_v, no_l, vo_h, no_h);
                weight += 1.0f;
            }
            // Samples below the horizon are dropped rather than weighted out, so the
            // divisor is the count of usable samples and not the budget.
            const Vec3 value = accumulated * (1.0f / std::fmax(weight, 0.001f));
            out.cells[static_cast<usize>(y) * static_cast<usize>(size) +
                      static_cast<usize>(x)] = value;
        }
    }
    return out;
}

i32 pack_profile_id(u32 index, AxisPair pair) {
    // One-based so that index 0 keeps its parameterization: 0 would otherwise encode
    // both axis pairs and lose one of them.
    const i32 value = static_cast<i32>(index) + 1;
    return pair == AxisPair::HalfVector ? -value : value;
}

u32 unpack_profile_index(i32 id) {
    const i32 value = id < 0 ? -id : id;
    return static_cast<u32>(value - 1);
}

AxisPair unpack_profile_axis(i32 id) {
    return id < 0 ? AxisPair::HalfVector : AxisPair::ViewLight;
}

} // namespace whale::gloss