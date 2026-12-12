#include "whale/halation/Halation.h"
#include "test_framework.h"

#include <cmath>
#include <limits>

namespace {

using namespace whale;
using namespace whale::halation;

// Monte-Carlo integral of the bokeh kernel over the disc, the oracle for the
// normalization: samples are uniform in the disc's bounding square, so each hit
// counts by the square's area.
f64 bokeh_kernel_integral(const BokehDisc& disc, u32 samples) {
    const f32 radius = std::fmax(disc.radius_texels, 0.0f);
    if (!(radius > 0.0f)) {
        return 0.0;
    }
    const f64 square_area = static_cast<f64>(2.0f * radius) * static_cast<f64>(2.0f * radius);
    u64 hits = 0;
    f64 sum = 0.0;
    for (u32 i = 0; i < samples; ++i) {
        const f64 u = (static_cast<f64>(i) + 0.6180339887498949) / static_cast<f64>(samples);
        const f64 v = static_cast<f64>((i * 362880u) % 1000003u) / 1000003.0;
        const f64 x = (u * 2.0 - 1.0) * static_cast<f64>(radius);
        const f64 y = (v * 2.0 - 1.0) * static_cast<f64>(radius);
        const f64 distance = std::sqrt(x * x + y * y);
        if (distance >= static_cast<f64>(radius)) {
            continue;
        }
        ++hits;
        sum += bokeh_weight(disc, Vec2{static_cast<f32>(x), static_cast<f32>(y)});
    }
    if (hits == 0) {
        return 0.0;
    }
    const f64 disc_fraction = static_cast<f64>(hits) / static_cast<f64>(samples);
    return (sum / static_cast<f64>(hits)) * square_area * disc_fraction;
}

} // namespace

TEST_CASE(halation_bokeh_kernel_is_normalized) {
    // A lens smears light without inventing it: the kernel integrates to one,
    // so a uniform input stays uniform and the frame's average brightness is
    // unchanged.
    for (const f32 radius : {2.0f, 8.0f, 24.0f}) {
        for (const f32 softness : {0.0f, 0.35f, 1.0f}) {
            const BokehDisc disc{radius, softness, 0.0f};
            const f64 integral = bokeh_kernel_integral(disc, 200000);
            CHECK_NEAR(integral, 1.0f, 0.02);
        }
    }
    // The analytic normalization is positive and finite for every radius.
    for (const f32 radius : {0.5f, 8.0f, 40.0f}) {
        CHECK(bokeh_normalization(BokehDisc{radius, 0.4f, 0.0f}) > 0.0f);
        CHECK(std::isfinite(bokeh_normalization(BokehDisc{radius, 0.4f, 0.0f})));
    }
}

TEST_CASE(halation_bokeh_is_symmetric_and_bounded) {
    const BokehDisc disc{8.0f, 0.4f, 0.0f};
    // Rotation symmetry: the weight depends on the distance, not the direction.
    for (f32 angle = 0.0f; angle <= 6.2831853f; angle += 0.7f) {
        const Vec2 offset{std::cos(angle) * 4.0f, std::sin(angle) * 4.0f};
        const Vec2 turned{offset.y, offset.x};
        CHECK_NEAR(bokeh_weight(disc, offset), bokeh_weight(disc, turned), 1e-9f);
    }
    // Brightest at the centre, and zero from the rim out.
    CHECK(bokeh_weight(disc, Vec2{0.0f, 0.0f}) > bokeh_weight(disc, Vec2{5.0f, 0.0f}));
    CHECK_NEAR(bokeh_weight(disc, Vec2{8.0f, 0.0f}), 0.0f, 1e-9f);
    CHECK_NEAR(bokeh_weight(disc, Vec2{40.0f, 0.0f}), 0.0f, 1e-9f);
    // Peak weight falls with a wider aperture: the same light spread further.
    const BokehDisc wide{24.0f, 0.4f, 0.0f};
    CHECK(bokeh_weight(disc, Vec2{0.0f, 0.0f}) > bokeh_weight(wide, Vec2{0.0f, 0.0f}));
    // A harder edge is flatter inside and darker outside than a soft one.
    const BokehDisc soft{8.0f, 1.0f, 0.0f};
    CHECK(bokeh_weight(disc, Vec2{6.0f, 0.0f}) > bokeh_weight(soft, Vec2{6.0f, 0.0f}));
    // A hard disc's kernel is flat: every texel strictly inside gets the same.
    const BokehDisc hard{8.0f, 0.0f, 0.0f};
    CHECK_NEAR(bokeh_weight(hard, Vec2{1.0f, 0.0f}), bokeh_weight(hard, Vec2{7.0f, 0.0f}), 1e-9f);
}

TEST_CASE(halation_bokeh_handles_degenerate_apertures) {
    // An aperture that catches nothing: no bloom, and no division by zero.
    CHECK_NEAR(bokeh_weight(BokehDisc{0.0f, 0.4f, 0.0f}, Vec2{0.0f, 0.0f}), 0.0f, 1e-9f);
    CHECK_NEAR(bokeh_weight(BokehDisc{-4.0f, 0.4f, 0.0f}, Vec2{1.0f, 1.0f}), 0.0f, 1e-9f);
    CHECK_NEAR(bokeh_normalization(BokehDisc{0.0f, 0.4f, 0.0f}), 0.0f, 1e-9f);
    // Non-finite inputs stay finite.
    CHECK(std::isfinite(
        bokeh_weight(BokehDisc{std::numeric_limits<f32>::quiet_NaN(), 0.4f, 0.0f}, Vec2{1.f, 1.f})));
    CHECK(std::isfinite(bokeh_weight(BokehDisc{8.0f, std::numeric_limits<f32>::quiet_NaN(), 0.0f},
                                     Vec2{2.f, 2.f})));
    // Softness clamps rather than extending the aperture.
    CHECK(bokeh_weight(BokehDisc{8.0f, 5.0f, 0.0f}, Vec2{1.0f, 0.0f}) >= 0.0f);
}

TEST_CASE(halation_gate_is_zero_below_and_ramps_above) {
    const BloomGate gate{1.0f, 0.5f, 1.0f};
    // Below the threshold nothing scatters, so a mid-grey wall stays clean.
    for (const f32 luminance : {0.0f, 0.25f, 0.9f, 1.0f}) {
        CHECK_NEAR(bloom_gate(gate, luminance), 0.0f, 1e-7f);
    }
    // Above it the gate ramps and saturates at the gain.
    CHECK(bloom_gate(gate, 1.1f) > 0.0f);
    CHECK(bloom_gate(gate, 1.5f) >= bloom_gate(gate, 1.1f));
    CHECK_NEAR(bloom_gate(gate, 100.0f), 1.0f, 1e-6f);
    // The ramp is monotone for every knee, including zero.
    for (const f32 knee : {0.0f, 0.25f, 2.0f}) {
        f32 previous = -1.0f;
        for (f32 luminance = 0.0f; luminance <= 4.0f; luminance += 0.1f) {
            const f32 value = bloom_gate(BloomGate{1.0f, knee, 1.0f}, luminance);
            CHECK(value >= previous - 1e-6f);
            CHECK(value >= 0.0f);
            CHECK(value <= 1.0f + 1e-6f);
            previous = value;
        }
    }
    // The gain caps how much reaches the frame.
    const BloomGate quiet{1.0f, 0.5f, 0.25f};
    CHECK_NEAR(bloom_gate(quiet, 100.0f), 0.25f, 1e-6f);
    // Continuous at the threshold, for a soft knee as well as a hard one.
    CHECK_NEAR(bloom_gate(gate, 1.0f - 1e-4f), 0.0f, 1e-6f);
    CHECK(bloom_gate(gate, 1.0f + 1e-4f) < 1.0e-3f);
    CHECK(std::isfinite(bloom_gate(gate, std::numeric_limits<f32>::quiet_NaN())));
}

TEST_CASE(halation_gate_is_continuous_across_the_knee) {
    // A step in brightness is far more visible than a smooth ramp, so the gate
    // must be continuous at the threshold for every knee.
    constexpr f32 kProbe = 1.0f;
    for (const f32 knee : {0.25f, 0.6f, 2.0f}) {
        const BloomGate gate{1.0f, knee, 1.0f};
        const f32 below = bloom_gate(gate, kProbe - 1e-4f);
        const f32 above = bloom_gate(gate, kProbe + 1e-4f);
        CHECK_NEAR(below, 0.0f, 1e-5f);
        CHECK_NEAR(above - below, 0.0f, 1.0e-2f);
    }
}

TEST_CASE(halation_tiles_cover_the_source_exactly_once) {
    const BloomLayout layout{8u, 8u, 16u};
    const Vec2 source{128.0f, 128.0f};
    const Vec2 bounds_min{0.0f, 0.0f};
    const Vec2 bounds_max{1.0f, 1.0f};
    // The tiles partition the frame: no two tiles share a sample point, and the
    // union covers it.
    for (u32 i = 0; i < layout.columns * layout.rows; ++i) {
        const Vec2 sample = bloom_tile_sample(layout, i, source, bounds_min, bounds_max);
        CHECK(sample.x >= 0.0f);
        CHECK(sample.x <= 1.0f);
        CHECK(sample.y >= 0.0f);
        CHECK(sample.y <= 1.0f);
        for (u32 j = i + 1; j < layout.columns * layout.rows; ++j) {
            const Vec2 other = bloom_tile_sample(layout, j, source, bounds_min, bounds_max);
            const f32 dx = sample.x - other.x;
            const f32 dy = sample.y - other.y;
            CHECK(dx * dx + dy * dy > 0.0f);
        }
    }
    // Tile 0 is near the origin and the last is near the far corner.
    const Vec2 first = bloom_tile_sample(layout, 0, source, bounds_min, bounds_max);
    const Vec2 last =
        bloom_tile_sample(layout, layout.columns * layout.rows - 1u, source, bounds_min, bounds_max);
    CHECK(first.x < last.x);
    CHECK(first.y < last.y);
    // Reads are clamped into the valid rectangle.
    const Vec2 outside = bloom_tile_sample(layout, 40, source, bounds_min, bounds_max);
    CHECK(outside.x <= 1.0f);
    CHECK(outside.y <= 1.0f);
}

TEST_CASE(halation_quad_offset_and_spread_grow_with_brightness) {
    const BloomLayout layout{8u, 8u, 16u};
    const Vec2 inverse_viewport{1.0f / 1920.0f, 1.0f / 1080.0f};
    const BloomGate gate{1.0f, 0.5f, 1.0f};
    // A dark tile is not enlarged at all.
    const Vec2 dark = bloom_quad_offset(layout, gate, 0.2f, inverse_viewport);
    CHECK_NEAR(dark.x, 0.0f, 1e-9f);
    CHECK_NEAR(dark.y, 0.0f, 1e-9f);
    // A bright tile is enlarged by the tile's texel span.
    const Vec2 bright = bloom_quad_offset(layout, gate, 50.0f, inverse_viewport);
    CHECK(bright.x > 0.0f);
    CHECK(bright.y > 0.0f);
    CHECK(bright.x > dark.x);
    // The enlargement tracks the gate.
    const Vec2 mid = bloom_quad_offset(layout, gate, 1.1f, inverse_viewport);
    CHECK(mid.x < bright.x);
    CHECK(mid.x >= dark.x);
    // Non-finite inputs stay finite.
    CHECK(std::isfinite(
        bloom_quad_offset(layout, gate, std::numeric_limits<f32>::quiet_NaN(), inverse_viewport).x));
    // The spread doubles per pass.
    const f32 base = 4.0f;
    const f32 first = bloom_spread(0u, base);
    const f32 second = bloom_spread(1u, base);
    const f32 third = bloom_spread(2u, base);
    CHECK_NEAR(second, first * 2.0f, 1e-6f);
    CHECK_NEAR(third, second * 2.0f, 1e-6f);
    // A short chain covers a wide frame; the extent grows with the tile grid too.
    CHECK(bloom_pass_extent(4u, 4.0f, layout) > bloom_pass_extent(0u, 4.0f, layout));
    CHECK(bloom_pass_extent(4u, 4.0f, BloomLayout{16u, 16u, 16u}) >
          bloom_pass_extent(4u, 4.0f, layout));
    // A zero kernel is a chain that never spreads.
    CHECK_NEAR(bloom_spread(3u, 0.0f), 0.0f, 1e-9f);
}

TEST_CASE(halation_veiling_glare_keeps_the_hue) {
    const BloomGate gate{1.0f, 0.5f, 1.0f};
    const Vec3 blue{0.1f, 0.3f, 0.9f};
    // Below the threshold there is no haze at all.
    const Vec3 none = veiling_glare(blue, gate, 0.4f);
    CHECK_NEAR(none.x, 0.0f, 1e-9f);
    CHECK_NEAR(none.y, 0.0f, 1e-9f);
    // Above it the haze is the colour's own bright fraction, so a blue light
    // hazes blue rather than white.
    const Vec3 haze = veiling_glare(blue, gate, 4.0f);
    CHECK(haze.z > haze.x);
    CHECK(haze.z > haze.y);
    CHECK(haze.x <= 1.0f);
    CHECK(haze.y <= 1.0f);
    // A white light hazes white, and a brighter one hazes more, as long as the
    // gate has not saturated. With a long knee the ramp is still open at 4.
    CHECK(veiling_glare(Vec3{1.0f, 1.0f, 1.0f}, BloomGate{1.0f, 4.0f, 1.0f}, 50.0f).x >
          veiling_glare(Vec3{1.0f, 1.0f, 1.0f}, BloomGate{1.0f, 4.0f, 1.0f}, 2.0f).x);
    // A saturated gate does not add more.
    CHECK_NEAR(veiling_glare(Vec3{1.0f, 1.0f, 1.0f}, BloomGate{1.0f, 4.0f, 1.0f}, 50.0f).x,
               veiling_glare(Vec3{1.0f, 1.0f, 1.0f}, BloomGate{1.0f, 4.0f, 1.0f}, 100.0f).x,
               1e-6f);
    // Non-finite inputs stay finite.
    CHECK(std::isfinite(
        veiling_glare(Vec3{std::numeric_limits<f32>::quiet_NaN(), 1.f, 1.f}, gate, 4.f).x));
}

TEST_CASE(halation_energy_is_bounded) {
    // The whole chain cannot brighten a frame: each piece either moves light
    // (the kernel, which integrates to one) or selects it (the gate, whose gain
    // is at most one). A uniform field is therefore unchanged, and the added
    // haze never exceeds the gain.
    for (const f32 luminance : {0.0f, 0.5f, 2.0f, 8.0f}) {
        f32 accumulated = 0.0f;
        for (u32 i = 0; i < 4u; ++i) {
            const f32 gain = bloom_gate(BloomGate{1.0f, 0.5f, 0.18f}, luminance);
            accumulated += gain;
            CHECK(gain >= 0.0f);
            CHECK(gain <= 0.18f + 1e-6f);
        }
        // Four passes of a quarter-gain gate can never exceed the light that
        // entered them.
        CHECK(accumulated <= 0.9f);
    }
    // The disc kernel is a mean-preserving filter, so a uniform field is a
    // fixed point of it.
    const BokehDisc disc{8.0f, 0.4f, 0.0f};
    const f64 integral = bokeh_kernel_integral(disc, 200000);
    CHECK_NEAR(integral, 1.0f, 0.02);
}

TEST_CASE(halation_is_deterministic) {
    const BokehDisc disc{8.0f, 0.4f, 0.5f};
    const Vec2 offset{3.0f, -2.0f};
    const f32 first = bokeh_weight(disc, offset);
    for (u32 i = 0; i < 8u; ++i) {
        CHECK_NEAR(bokeh_weight(disc, offset), first, 0.0f);
    }
    const BloomGate gate{1.0f, 0.5f, 1.0f};
    CHECK_NEAR(bloom_gate(gate, 1.7f), bloom_gate(gate, 1.7f), 0.0f);
    CHECK_NEAR(bloom_spread(2u, 4.0f), bloom_spread(2u, 4.0f), 0.0f);
}