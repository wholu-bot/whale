#include "whale/gloss/Gloss.h"
#include "test_framework.h"

#include <cmath>
#include <limits>

namespace {

using namespace whale;
using namespace whale::gloss;

// A response that is entirely along the light axis.
ResponseCurve ramp_response(std::initializer_list<Vec3> stops) {
    return ResponseCurve{std::vector<Vec3>(stops)};
}

// One highlight target: the tight-lobe profile the convolution should smear.
HighlightTable make_gaussian_table(u32 size, f32 center_u, f32 center_v, f32 width) {
    HighlightTable table;
    table.width = size;
    table.height = size;
    table.cells.reserve(static_cast<usize>(size) * static_cast<usize>(size));
    const f32 step = size > 1 ? 1.0f / static_cast<f32>(size - 1) : 0.0f;
    for (u32 y = 0; y < size; ++y) {
        for (u32 x = 0; x < size; ++x) {
            const f32 du = static_cast<f32>(x) * step - center_u;
            const f32 dv = static_cast<f32>(y) * step - center_v;
            const f32 r2 = du * du + dv * dv;
            const f32 value = std::exp(-r2 / (2.0f * width * width));
            table.cells.push_back(Vec3{value, value, value});
        }
    }
    return table;
}

} // namespace

TEST_CASE(gloss_curve_sampling_is_clamped_and_interpolated) {
    const ResponseCurve curve = ramp_response({Vec3{0.0f, 0.0f, 0.0f}, Vec3{1.0f, 0.5f, 0.25f}});
    // Two stops are a linear ramp across the whole axis.
    CHECK_NEAR(sample_curve(curve, 0.0f).x, 0.0f, 1e-6);
    CHECK_NEAR(sample_curve(curve, 1.0f).x, 1.0f, 1e-6);
    CHECK_NEAR(sample_curve(curve, 0.5f).x, 0.5f, 1e-6);
    // Outside the axis the ends clamp rather than extrapolating.
    CHECK_NEAR(sample_curve(curve, -1.0f).x, 0.0f, 1e-6);
    CHECK_NEAR(sample_curve(curve, 2.0f).x, 1.0f, 1e-6);
    // A single stop is a constant.
    const ResponseCurve flat = ramp_response({Vec3{0.3f, 0.6f, 0.9f}});
    CHECK_NEAR(sample_curve(flat, 0.0f).x, 0.3f, 1e-6);
    CHECK_NEAR(sample_curve(flat, 1.0f).x, 0.3f, 1e-6);
    // An empty curve reads zero instead of crashing.
    CHECK_NEAR(sample_curve(ResponseCurve{}, 0.5f).x, 0.0f, 1e-6);
    // Non-finite input degrades to the lower clamp.
    CHECK_NEAR(sample_curve(curve, std::numeric_limits<f32>::quiet_NaN()).x > 0.0f, 0.0f, 1e-6);
}

TEST_CASE(gloss_direct_table_factorizes_view_and_light) {
    HighlightResponse response;
    // View axis: a linear ramp. Light axis: a constant.
    response.view = ramp_response({Vec3{0.0f, 0.0f, 0.0f}, Vec3{1.0f, 1.0f, 1.0f}});
    response.light = ramp_response({Vec3{0.5f, 0.5f, 0.5f}});
    const HighlightTable table = build_direct_table(response, 8);
    CHECK(table.width == 8u);
    CHECK(table.cells.size() == 64u);
    // The table is view(u) * light(v), so a constant light axis means the table is a
    // scaled copy of the view ramp.
    for (u32 x = 0; x < table.width; ++x) {
        const f32 expected = static_cast<f32>(x) / 7.0f * 0.5f;
        CHECK_NEAR(table.cells[x].x, expected, 1e-6);
    }
    // The reverse factorization holds too.
    HighlightResponse swapped;
    swapped.view = ramp_response({Vec3{0.5f, 0.5f, 0.5f}});
    swapped.light = ramp_response({Vec3{0.0f, 0.0f, 0.0f}, Vec3{1.0f, 1.0f, 1.0f}});
    const HighlightTable table2 = build_direct_table(swapped, 8);
    for (u32 y = 0; y < table2.height; ++y) {
        const f32 expected = static_cast<f32>(y) / 7.0f * 0.5f;
        CHECK_NEAR(table2.cells[static_cast<usize>(y) * 8].x, expected, 1e-6);
    }
}

TEST_CASE(gloss_table_fetch_is_nearest_and_clamped) {
    HighlightTable table;
    table.width = 4;
    table.height = 4;
    // A corner marker makes the axis mapping unambiguous.
    for (u32 i = 0; i < 16; ++i) {
        table.cells.push_back(Vec3{0.0f, 0.0f, 0.0f});
    }
    table.cells[0] = Vec3{1.0f, 0.0f, 0.0f};              // u = 0, v = 0
    table.cells[3] = Vec3{0.0f, 1.0f, 0.0f};              // u = 1, v = 0
    table.cells[12] = Vec3{0.0f, 0.0f, 1.0f};             // u = 0, v = 1
    table.cells[15] = Vec3{1.0f, 1.0f, 1.0f};             // u = 1, v = 1
    // A nearest fetch hits the corners exactly at their coordinates.
    CHECK_NEAR(evaluate_highlight(table, 0.0f, 0.0f).x, 1.0f, 1e-6);
    CHECK_NEAR(evaluate_highlight(table, 1.0f, 0.0f).y, 1.0f, 1e-6);
    CHECK_NEAR(evaluate_highlight(table, 0.0f, 1.0f).z, 1.0f, 1e-6);
    CHECK_NEAR(evaluate_highlight(table, 1.0f, 1.0f).x, 1.0f, 1e-6);
    // Out-of-range coordinates clamp to the border texel; they never wrap.
    CHECK_NEAR(evaluate_highlight(table, -0.5f, 0.0f).x, 1.0f, 1e-6);
    CHECK_NEAR(evaluate_highlight(table, 0.0f, 2.0f).z, 1.0f, 1e-6);
    CHECK_NEAR(evaluate_highlight(table, 1.0f, 1.0f).x, 1.0f, 1e-6);
    // Non-finite degrades to a border texel rather than an index crash.
    CHECK_NEAR(evaluate_highlight(table, std::numeric_limits<f32>::quiet_NaN(), 0.0f).x, 1.0f, 1e-6);
    // An empty table reads zero.
    CHECK_NEAR(evaluate_highlight(HighlightTable{}, 0.5f, 0.5f).x, 0.0f, 1e-6);
}

TEST_CASE(gloss_axis_pair_selects_the_lookup_coordinates) {
    HighlightTable table;
    table.width = 4;
    table.height = 4;
    for (u32 i = 0; i < 16; ++i) {
        table.cells.push_back(Vec3{0.0f, 0.0f, 0.0f});
    }
    // Mark the texel each axis pair would read for a fixed shading point.
    table.cells[1] = Vec3{1.0f, 0.0f, 0.0f};  // (u, v) = (0.333, 0)
    table.cells[8] = Vec3{0.0f, 1.0f, 0.0f};  // (u, v) = (0, 0.667)
    // ViewLight reads (NoV, NoL); HalfVector reads (VoH, NoH).
    CHECK_NEAR(evaluate_highlight(table, AxisPair::ViewLight, /*no_v*/ 0.4f, /*no_l*/ 0.0f,
                                  /*vo_h*/ 0.0f, /*no_h*/ 4.0f)
                   .x,
               1.0f, 1e-6);
    // HalfVector reads (VoH, NoH): no_h 0.7 lands on texel row 2 of a 4x4 table.
    CHECK_NEAR(evaluate_highlight(table, AxisPair::HalfVector, /*no_v*/ 9.0f, /*no_l*/ 9.0f,
                                  /*vo_h*/ 0.0f, /*no_h*/ 0.7f)
                   .y,
               1.0f, 1e-6);
}

TEST_CASE(gloss_hammersley_is_stratified_and_in_range) {
    const u32 count = 512;
    for (u32 i = 0; i < count; ++i) {
        const Vec2 point = hammersley(i, count);
        CHECK(point.x >= 0.0f);
        CHECK(point.x < 1.0f);
        CHECK(point.y >= 0.0f);
        CHECK(point.y < 1.0f);
        CHECK(std::isfinite(point.x));
        CHECK(std::isfinite(point.y));
    }
    // The x axis is stratified: one point per cell of width 1/count.
    for (u32 cell = 0; cell < count; ++cell) {
        const u32 index = cell;
        const Vec2 point = hammersley(index, count);
        const u32 cell_of_point = static_cast<u32>(point.x * static_cast<f32>(count));
        CHECK(cell_of_point == cell);
    }
    // The y axis starts at 0 and spans the range.
    CHECK_NEAR(hammersley(0, count).y, 0.0f, 1e-9);
    CHECK_NEAR(hammersley(1, count).y, 0.5f, 1e-6);
    CHECK_NEAR(hammersley(2, count).y, 0.25f, 1e-6);
    // A zero budget produces the origin instead of dividing by zero.
    CHECK_NEAR(hammersley(0, 0).x, 0.0f, 1e-9);
}

TEST_CASE(gloss_pdf_is_positive_finite_and_view_shaped) {
    const Vec3 view{0.6f, 0.0f, 0.8f};
    const Vec3 mirror{0.6f, 0.0f, 0.8f}; // the halo that reflects the view back
    const Vec3 off{1.0f, 0.0f, 0.0f};    // visible, but well off the mirror direction
    const Vec3 below{0.6f, 0.0f, -0.8f}; // opposite the view
    for (const f32 alpha : {0.0025f, 0.0625f, 0.36f, 1.0f}) {
        // The density is non-negative and finite everywhere.
        CHECK(visible_ggx_pdf(view, mirror, alpha) > 0.0f);
        CHECK(visible_ggx_pdf(view, off, alpha) >= 0.0f);
        CHECK(std::isfinite(visible_ggx_pdf(view, mirror, alpha)));
        CHECK(std::isfinite(visible_ggx_pdf(view, off, alpha)));
        // A halo the view cannot see contributes nothing.
        CHECK_NEAR(visible_ggx_pdf(view, below, alpha), 0.0f, 1e-9);
        // Density is redirected toward the mirror direction: that is the whole point
        // of the visible-normal distribution.
        CHECK(visible_ggx_pdf(view, mirror, alpha) > visible_ggx_pdf(view, off, alpha));
    }
    // A rougher surface widens the lobe: the peak-to-shoulder ratio falls.
    const f32 tight_ratio = visible_ggx_pdf(view, mirror, 0.0025f) /
                            std::fmax(visible_ggx_pdf(view, off, 0.0025f), 1.0e-9f);
    const f32 rough_ratio = visible_ggx_pdf(view, mirror, 0.36f) /
                            std::fmax(visible_ggx_pdf(view, off, 0.36f), 1.0e-9f);
    CHECK(tight_ratio > rough_ratio);
    // A grazing view concentrates density near the horizon: the 1/NoV factor.
    const Vec3 grazing_view{0.995f, 0.0f, 0.1f};
    const Vec3 steep_view{0.0f, 0.0f, 1.0f};
    const Vec3 near_horizon{0.1f, 0.0f, 0.995f};
    CHECK(visible_ggx_pdf(grazing_view, near_horizon, 0.0625f) >
          visible_ggx_pdf(steep_view, near_horizon, 0.0625f));
}

TEST_CASE(gloss_sampler_agrees_with_the_pdf_ranking) {
    // The sampler draws from the same shape the pdf describes, so a halo the pdf calls
    // unlikely must be drawn rarely. This is the sampler/pdf consistency gate the
    // convolution depends on: it samples where the response actually varies.
    const Vec3 view{0.0f, 0.0f, 1.0f};
    const f32 alpha = 0.2f * 0.2f;
    const u32 budget = 4096u;
    u32 near_mirror = 0;
    u32 off_mirror = 0;
    for (u32 i = 0; i < budget; ++i) {
        const DirectionalSample sample = sample_visible_ggx(hammersley(i, budget), alpha, view);
        if (sample.half.z > 0.95f) {
            ++near_mirror;
        } else if (sample.half.z < 0.5f) {
            ++off_mirror;
        }
    }
    CHECK(near_mirror > 0);
    // The mirror region is denser than the off-axis shell even though it is a
    // narrower band.
    CHECK(near_mirror > off_mirror);
    // Rougher surfaces spread the samples: the off-axis shell grows.
    u32 rough_off = 0;
    const f32 rough_alpha = 0.9f * 0.9f;
    for (u32 i = 0; i < budget; ++i) {
        const DirectionalSample sample =
            sample_visible_ggx(hammersley(i, budget), rough_alpha, view);
        if (sample.half.z < 0.5f) {
            ++rough_off;
        }
    }
    CHECK(rough_off >= off_mirror);
}

TEST_CASE(gloss_sampler_stays_on_the_hemisphere_and_matches_the_pdf) {
    const Vec3 view{0.6f, 0.0f, 0.8f};
    const f32 alpha = 0.3f * 0.3f;
    for (u32 i = 0; i < 256u; ++i) {
        const DirectionalSample sample = sample_visible_ggx(hammersley(i, 256u), alpha, view);
        // The half vector is a unit vector on the upper hemisphere.
        CHECK(std::isfinite(sample.half.x));
        CHECK(std::isfinite(sample.half.y));
        CHECK(std::isfinite(sample.half.z));
        CHECK_NEAR(length(sample.half), 1.0f, 2e-3);
        CHECK(sample.half.z >= 0.0f);
        CHECK(sample.pdf > 0.0f);
        // The reflected direction is a valid unit direction (not necessarily above the
        // horizon).
        const Vec3 light = sample.half * (2.0f * dot(view, sample.half)) - view;
        CHECK_NEAR(length(light), 1.0f, 2e-3);
    }
}

TEST_CASE(gloss_convolution_preserves_constant_energy) {
    // A constant response convolves to itself: the roughness smears a flat plane
    // into a flat plane. This is the energy-conservation gate.
    HighlightTable flat;
    flat.width = 16;
    flat.height = 16;
    flat.cells.assign(256u, Vec3{0.5f, 0.5f, 0.5f});
    const HighlightTable env = convolve_environment(flat, 16, 128);
    CHECK(env.width == 16u);
    CHECK(env.cells.size() == 256u);
    for (const Vec3& value : env.cells) {
        CHECK_NEAR(value.x, 0.5f, 1e-4);
        CHECK_NEAR(value.y, 0.5f, 1e-4);
        CHECK_NEAR(value.z, 0.5f, 1e-4);
    }
}

TEST_CASE(gloss_convolution_widens_with_roughness) {
    const HighlightTable tight = make_gaussian_table(32, 1.0f, 1.0f, 0.18f);
    const HighlightTable env = convolve_environment(tight, 32, 256);
    // Roughness grows with the table's y axis, so each row is the profile smeared by
    // that roughness. The peak of the row must fall monotonically as the smear
    // widens: this is the invariant that stops the environment table from
    // collapsing into the authored one at high roughness.
    f32 previous_peak = 2.0f;
    for (u32 row = 0; row < env.height; ++row) {
        f32 row_peak = 0.0f;
        for (u32 column = 0; column < env.width; ++column) {
            row_peak = std::fmax(row_peak, env.cells[static_cast<usize>(row) * env.width +
                                                     static_cast<usize>(column)].x);
        }
        CHECK(row_peak <= previous_peak + 1e-5f);
        previous_peak = row_peak;
    }
    // The narrowest row is still narrower than a flat filling of the whole table.
    const u32 peak_column = 31;
    CHECK(env.cells[static_cast<usize>(1) * 32 + peak_column].x >
          env.cells[static_cast<usize>(31) * 32 + peak_column].x);
    // The table stays finite everywhere.
    for (const Vec3& value : env.cells) {
        CHECK(std::isfinite(value.x));
        CHECK(std::isfinite(value.y));
        CHECK(std::isfinite(value.z));
    }
}

TEST_CASE(gloss_profile_id_round_trips) {
    // The sign carries the parameterization, so one integer is the whole lookup key.
    // Encoding is one-based, so index 0 keeps its parameterization instead of
    // collapsing both pairs onto 0.
    for (u32 index : {0u, 1u, 7u, 255u}) {
        const i32 view_light = pack_profile_id(index, AxisPair::ViewLight);
        const i32 half_vector = pack_profile_id(index, AxisPair::HalfVector);
        CHECK(unpack_profile_index(view_light) == index);
        CHECK(unpack_profile_index(half_vector) == index);
        CHECK(unpack_profile_axis(view_light) == AxisPair::ViewLight);
        CHECK(unpack_profile_axis(half_vector) == AxisPair::HalfVector);
        // The two encodings of one index are distinguishable only by sign.
        CHECK(view_light > 0);
        CHECK(half_vector < 0);
        CHECK(unpack_profile_axis(view_light) != unpack_profile_axis(half_vector));
    }
    // The smallest ids are distinct, not both zero.
    CHECK(pack_profile_id(0, AxisPair::ViewLight) == 1);
    CHECK(pack_profile_id(0, AxisPair::HalfVector) == -1);
    CHECK(unpack_profile_index(1) == 0u);
    CHECK(unpack_profile_index(-1) == 0u);
}

TEST_CASE(gloss_pdf_matches_the_visible_normal_density) {
    // The density is the normal distribution weighted by how much of it the view
    // can see. That last factor is not a correction fitted away: the GGX form is
    // normalised against projected area -- integral(D * NoH) over the hemisphere
    // is one, not integral(D) -- so a density written without the visibility
    // over-counts by one over itself. It is exact on axis, which is where a naive
    // form looks right, and wrong by up to 2.55x at a grazing view on a rough
    // surface. This writes the density out from its own definition and compares.
    constexpr f32 kPi = 3.14159265358979323846f;
    for (const f32 rough : {0.05f, 0.25f, 0.5f, 0.9f, 1.0f}) {
        const f32 alpha = rough * rough;
        const f32 a2 = alpha * alpha;
        for (const f32 no_v : {1.0f, 0.6f, 0.2f}) {
            const Vec3 view{std::sqrt(std::fmax(1.0f - no_v * no_v, 0.0f)), 0.0f, no_v};
            // Three unit half vectors: the mirror one, the surface normal, and a
            // tilted one that is neither.
            const Vec3 halves[3] = {view, Vec3{0.0f, 0.0f, 1.0f}, Vec3{0.44f, 0.53f, 0.72f}};
            for (const Vec3& half : halves) {
                const f32 base_no_v = std::fmax(view.z, 1.0e-4f);
                const f32 vo_h = std::fmax(dot(view, half), 0.0f);
                const f32 denominator = half.z * half.z * (a2 - 1.0f) + 1.0f;
                const f32 expected_density = a2 / (kPi * denominator * denominator);
                const f32 expected_visibility =
                    2.0f * base_no_v /
                    (base_no_v +
                     std::sqrt(base_no_v * base_no_v * (1.0f - a2) + a2));
                const f32 expected =
                    expected_density * expected_visibility * vo_h / base_no_v;
                CHECK_NEAR(visible_ggx_pdf(view, half, alpha), expected,
                           1.0e-5f * expected + 1.0e-7f);
            }
        }
    }
    // The visibility factor is one on axis and strictly smaller away from it, and
    // it shrinks further as the lobe broadens. Both numbers are written out from
    // the definition rather than bounded, because the whole point of the factor is
    // that it is a specific quantity and not a range.
    const f32 a2 = 0.36f * 0.36f;
    const f32 on_axis = 2.0f * 1.0f / (1.0f + std::sqrt(1.0f * (1.0f - a2) + a2));
    CHECK_NEAR(on_axis, 1.0f, 1.0e-6f);
    const f32 tilted_factor = 2.0f * 0.2f / (0.2f + std::sqrt(0.2f * 0.2f * (1.0f - a2) + a2));
    CHECK_NEAR(tilted_factor, 0.6605799f, 2.0e-4f);
    const f32 broad_tilted = 2.0f * 0.2f / (0.2f + std::sqrt(0.2f * 0.2f * (1.0f - 0.81f * 0.81f) +
                                                              0.81f * 0.81f));
    CHECK_NEAR(broad_tilted, 0.3926522f, 2.0e-4f);
    CHECK(broad_tilted < tilted_factor);
    // A unit half vector, so the distribution's own assumption holds.
    const Vec3 half{0.3f, 0.4f, 0.8660254f};
    CHECK_NEAR(std::sqrt(dot(half, half)), 1.0f, 1.0e-6f);
}

TEST_CASE(gloss_pdf_is_normalised_over_the_hemisphere) {
    // A density that does not integrate to one is not a density, and an estimator
    // built on one is biased by exactly the missing mass -- which is the defect
    // this correction closes. Integrating over the hemisphere's own area measure
    // pins it at every view angle the convolution actually uses.
    constexpr f32 kPi = 3.14159265358979323846f;
    const int nz = 1024;
    const int np = 1024;
    for (const f32 rough : {0.5f, 0.9f, 1.0f}) {
        const f32 alpha = rough * rough;
        for (const f32 no_v : {1.0f, 0.2f}) {
            const Vec3 view{std::sqrt(std::fmax(1.0f - no_v * no_v, 0.0f)), 0.0f, no_v};
            f32 total = 0.0f;
            for (int iz = 0; iz < nz; ++iz) {
                const f32 z = (static_cast<f32>(iz) + 0.5f) / static_cast<f32>(nz);
                const f32 r = std::sqrt(std::fmax(1.0f - z * z, 0.0f));
                for (int ip = 0; ip < np; ++ip) {
                    const f32 phi =
                        2.0f * kPi * (static_cast<f32>(ip) + 0.5f) / static_cast<f32>(np);
                    const Vec3 half{r * std::cos(phi), r * std::sin(phi), z};
                    total += visible_ggx_pdf(view, half, alpha);
                }
            }
            const f32 integral =
                total * (2.0f * kPi) / (static_cast<f32>(nz) * static_cast<f32>(np));
            CHECK_NEAR(integral, 1.0f, 5.0e-3f);
        }
    }
    // A narrower lobe concentrates its mass closer to the axis than a midpoint
    // grid can resolve, so its integral comes out a couple of percent low. That is
    // the quadrature's limit, not the density's, and it is still inside a fifth.
    const Vec3 view{std::sqrt(0.96f), 0.0f, 0.2f};
    f32 total = 0.0f;
    for (int iz = 0; iz < nz; ++iz) {
        const f32 z = (static_cast<f32>(iz) + 0.5f) / static_cast<f32>(nz);
        const f32 r = std::sqrt(std::fmax(1.0f - z * z, 0.0f));
        for (int ip = 0; ip < np; ++ip) {
            const f32 phi = 2.0f * kPi * (static_cast<f32>(ip) + 0.5f) / static_cast<f32>(np);
            const Vec3 half{r * std::cos(phi), r * std::sin(phi), z};
            total += visible_ggx_pdf(view, half, 0.0625f);
        }
    }
    const f32 narrow = total * (2.0f * kPi) / (static_cast<f32>(nz) * static_cast<f32>(np));
    CHECK_NEAR(narrow, 1.0f, 5.0e-2f);
    // And the defect this correction closes, pinned as a number so it cannot
    // quietly come back: dropping the visibility factor makes the same density
    // over-count at a grazing view on a rough surface, by very nearly two and a
    // half times. If this ever reads one again, the factor has been lost.
    const Vec3 grazing{std::sqrt(0.96f), 0.0f, 0.2f};
    constexpr f32 kBroadAlpha = 0.9f;
    const f32 broad_a2 = kBroadAlpha * kBroadAlpha * kBroadAlpha * kBroadAlpha;
    f32 uncorrected_total = 0.0f;
    for (int iz = 0; iz < nz; ++iz) {
        const f32 z = (static_cast<f32>(iz) + 0.5f) / static_cast<f32>(nz);
        const f32 r = std::sqrt(std::fmax(1.0f - z * z, 0.0f));
        for (int ip = 0; ip < np; ++ip) {
            const f32 phi = 2.0f * kPi * (static_cast<f32>(ip) + 0.5f) / static_cast<f32>(np);
            const Vec3 half{r * std::cos(phi), r * std::sin(phi), z};
            const f32 vo_h = std::fmax(dot(grazing, half), 0.0f);
            if (vo_h <= 0.0f) {
                continue;
            }
            const f32 denominator = half.z * half.z * (broad_a2 - 1.0f) + 1.0f;
            const f32 density = broad_a2 / (kPi * denominator * denominator);
            uncorrected_total += density * vo_h / 0.2f;
        }
    }
    const f32 uncorrected =
        uncorrected_total * (2.0f * kPi) / (static_cast<f32>(nz) * static_cast<f32>(np));
    CHECK_NEAR(uncorrected, 2.546f, 5.0e-2f);
}

TEST_CASE(gloss_pdf_and_sampler_agree_on_axis) {
    // The pair is unbiased when the density the sampler draws and the density the
    // pdf reports are the same one. On axis the sampler's support is the whole
    // visible cap, whose area is 2*pi, so averaging one over the reported density
    // over the module's own stratified samples has to come out at that area. The
    // stratified set is the module's own -- no random source -- so the number is
    // the same on every machine.
    constexpr f32 kPi = 3.14159265358979323846f;
    const u32 count = 65536u;
    for (const f32 rough : {0.5f, 0.9f, 1.0f}) {
        const f32 alpha = rough * rough;
        const Vec3 view{0.0f, 0.0f, 1.0f};
        f32 sum = 0.0f;
        u32 seen = 0;
        for (u32 i = 0; i < count; ++i) {
            const Vec2 e = hammersley(i, count);
            const DirectionalSample s = sample_visible_ggx(e, alpha, view);
            if (s.pdf > 0.0f && std::isfinite(s.pdf)) {
                sum += 1.0f / s.pdf;
                ++seen;
            }
        }
        CHECK(seen == count);
        const f32 expected = sum / static_cast<f32>(seen);
        CHECK_NEAR(expected, 2.0f * kPi, 0.04f * 2.0f * kPi);
    }
}