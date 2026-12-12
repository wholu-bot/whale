#include "whale/globe/Globe.h"
#include "test_framework.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace {

using namespace whale;
using namespace whale::globe;

// Tolerances come from a fixed-seed probe of the same constructions (float
// evaluation, double oracles), not from the module's own formulas:
//   * the inverse's angle polynomial deviates from atan(x)*2/pi by at most
//     4.14e-6 on [0, 1] (4.07e-6 for the polynomial itself in double);
//   * square->sphere->square on dense and random samples peaks at 2.95e-6
//     on grids and 7.6e-6 for random points hugging a corner, the south-pole
//     cancellation region, against 2.9e-6 in the interior;
//   * direction->square->direction on 200k fibonacci and independent uniform
//     directions peaks at 1-dot = 2.0e-7;
//   * stratified 512x512 quadrature: sphere equal-area cells (8 latitude
//     bands x 8 azimuth sectors, 4096 expected) deviate by at most 2.32%,
//     disc equal-area cells (8 sectors x 8 radial bands) by at most 4.54%,
//     octants by 0.39% (the excess sits exactly on the equator diamond,
//     where grid centres land on the z = 0 boundary);
//   * moments on the same grids: E[dir_i^2] within 3.3e-6 of 1/3,
//     E[r^2] within 3.9e-6 of 1/2, means at rounding level;
//   * cone solid angles against a double oracle (probe, both forms):
//     the direct cosine form's relative error is 100% at half-angle
//     1e-4 (its cosine rounds to one), 32% at 3e-4, 4.6% at 1e-3 and
//     2.3e-6 at 0.1, while the robust sin^2 form stays at 1.5e-8 (1e-4),
//     3.3e-8 (1e-3) and peaks near 1.3e-5 where sin^2 crosses the 0.01
//     series threshold; stratified cone histograms over 8 equal-cos
//     bands are exact for the cylindrical forms and within 4.33% for
//     the concentric form at 512x512 (disc rasterisation), with every
//     direction inside its cone and unit to about 1.6e-7; at half-angle
//     1e-3 the robust form's sin^2 bands are exact and no direction
//     collapses onto the axis, where the literal sqrt(1-cos^2) form
//     zeroes about 6% of directions relative to the factored sine.
// Bounds below carry several times that headroom for libm variation.

constexpr double kPiD = 3.14159265358979323846;

struct Lcg {
    u32 state;
    explicit Lcg(u32 seed) : state(seed == 0u ? 1u : seed) {}
    // Uniform in [0, 1).
    f32 unit() {
        state = state * 1664525u + 1013904223u;
        return static_cast<f32>(state >> 8) / static_cast<f32>(1u << 24);
    }
};

double length3(const Vec3& v) {
    return std::sqrt(static_cast<double>(v.x) * v.x + static_cast<double>(v.y) * v.y +
                     static_cast<double>(v.z) * v.z);
}

double dot3(const Vec3& a, const Vec3& b) {
    return static_cast<double>(a.x) * b.x + static_cast<double>(a.y) * b.y +
           static_cast<double>(a.z) * b.z;
}

// Independent uniform directions: azimuth uniform, height uniform.
Vec3 uniform_direction(Lcg& rng) {
    const double phi = 2.0 * kPiD * static_cast<double>(rng.unit());
    const double z = 2.0 * static_cast<double>(rng.unit()) - 1.0;
    const double s = std::sqrt(std::max(0.0, 1.0 - z * z));
    return Vec3{static_cast<f32>(s * std::cos(phi)), static_cast<f32>(s * std::sin(phi)),
                static_cast<f32>(z)};
}

// The exact inverse in double, with std::atan where the module uses its
// polynomial. Shares nothing with the module beyond the ring geometry the
// header describes.
Vec2 sphere_to_square_exact(Vec3 direction) {
    const double len = std::sqrt(static_cast<double>(direction.x) * direction.x +
                                 static_cast<double>(direction.y) * direction.y +
                                 static_cast<double>(direction.z) * direction.z);
    const double x = direction.x / len;
    const double y = direction.y / len;
    const double z = direction.z / len;
    const double ax = std::fabs(x);
    const double ay = std::fabs(y);
    const double az = std::fabs(z);
    const double r = std::sqrt(std::max(0.0, 1.0 - az));
    double fraction = std::atan(std::min(ax, ay) / std::max(ax, ay)) * 2.0 / kPiD;
    fraction = ax < ay ? 1.0 - fraction : fraction;
    double cx = r - fraction * r;
    double cy = fraction * r;
    if (z < 0.0) {
        const double swap_x = 1.0 - cy;
        const double swap_y = 1.0 - cx;
        cx = swap_x;
        cy = swap_y;
    }
    cx = std::copysign(cx, x == 0.0 ? 1.0 : x);
    cy = std::copysign(cy, y == 0.0 ? 1.0 : y);
    return Vec2{static_cast<f32>(cx * 0.5 + 0.5), static_cast<f32>(cy * 0.5 + 0.5)};
}

int sign_of(f32 v) { return (v > 0.0f) - (v < 0.0f); }

// A stratified run through one cone form (`mode` 0 = cosine, 1 = robust,
// 2 = concentric robust) at the given half-angle: 8 equal-cos bands are
// 8 equal-solid-angle bands, so a uniform cone fills them evenly. The
// axis is normalised here in double, independently of the module.
struct ConeStats {
    std::array<long long, 8> bands{};
    double min_dot_minus_cos = 0.0;
    double max_len_dev = 0.0;
    double mean_inv_pdf = 0.0;
    f32 pdf_first = 0.0f;
    bool pdf_constant = true;
    long long violations = 0;
    long long total = 0;
};

ConeStats cone_stats(int mode, double theta, Vec3 axis_raw, int n) {
    const double cos_true = std::cos(theta);
    const f32 cos_max = static_cast<f32>(cos_true);
    const f32 sin2_max = static_cast<f32>(std::sin(theta) * std::sin(theta));
    const double len = length3(axis_raw);
    const Vec3 axis{static_cast<f32>(axis_raw.x / len), static_cast<f32>(axis_raw.y / len),
                    static_cast<f32>(axis_raw.z / len)};
    ConeStats stats;
    stats.min_dot_minus_cos = std::numeric_limits<double>::infinity();
    for (int j = 0; j < n; ++j) {
        for (int i = 0; i < n; ++i) {
            const Vec2 e{(static_cast<f32>(i) + 0.5f) / n, (static_cast<f32>(j) + 0.5f) / n};
            const ConeSample sample = mode == 0   ? uniform_cone(e, cos_max, axis_raw)
                                      : mode == 1 ? uniform_cone_robust(e, sin2_max, axis_raw)
                                                  : uniform_cone_concentric_robust(e, sin2_max, axis_raw);
            const double d = dot3(sample.direction, axis);
            stats.min_dot_minus_cos = std::min(stats.min_dot_minus_cos, d - cos_true);
            if (d < cos_true - 1.0e-5) {
                ++stats.violations;
            }
            stats.max_len_dev = std::max(stats.max_len_dev, std::fabs(length3(sample.direction) - 1.0));
            if (stats.total == 0) {
                stats.pdf_first = sample.pdf;
            } else if (sample.pdf != stats.pdf_first) {
                stats.pdf_constant = false;
            }
            stats.mean_inv_pdf += 1.0 / static_cast<double>(sample.pdf);
            const double fraction = (d - cos_true) / (1.0 - cos_true);
            const int band = static_cast<int>(std::clamp(fraction * 8.0, 0.0, 8.0 - 1e-9));
            stats.bands[static_cast<size_t>(band)] += 1;
            ++stats.total;
        }
    }
    stats.mean_inv_pdf /= static_cast<double>(stats.total);
    return stats;
}

double cone_max_band_rel(const ConeStats& stats) {
    const double expected = static_cast<double>(stats.total) / 8.0;
    double max_rel = 0.0;
    for (const long long count : stats.bands) {
        max_rel = std::max(max_rel,
                           std::fabs(static_cast<double>(count) - expected) / expected);
    }
    return max_rel;
}

} // namespace

TEST_CASE(globe_disk_anchors_quadrants_and_ring) {
    const f32 inv_sqrt2 = std::sqrt(0.5f);

    // Centre: the shifted square coordinate is a tiny positive diagonal, so
    // the circle point is the 45-degree point and the disc point is next to
    // the origin.
    const ConcentricCircle centre = concentric_circle(Vec2{0.5f, 0.5f});
    CHECK_NEAR(centre.around.x, inv_sqrt2, 1.0e-6);
    CHECK_NEAR(centre.around.y, inv_sqrt2, 1.0e-6);
    CHECK(centre.radius >= 0.0f);
    CHECK(centre.radius < 1.0e-6f);
    const Vec2 centre_disc = concentric_disk(Vec2{0.5f, 0.5f});
    CHECK(std::fabs(centre_disc.x) < 1.0e-6);
    CHECK(std::fabs(centre_disc.y) < 1.0e-6);

    // Corners land on the diagonals just inside the circle; edge midpoints
    // land on the axes.
    const Vec2 ll = concentric_disk(Vec2{0.0f, 0.0f});
    CHECK_NEAR(ll.x, -inv_sqrt2, 1.0e-5);
    CHECK_NEAR(ll.y, -inv_sqrt2, 1.0e-5);
    const Vec2 ur = concentric_disk(Vec2{1.0f, 1.0f});
    CHECK_NEAR(ur.x, inv_sqrt2, 1.0e-5);
    CHECK_NEAR(ur.y, inv_sqrt2, 1.0e-5);
    const Vec2 bottom = concentric_disk(Vec2{0.5f, 0.0f});
    CHECK_NEAR(bottom.x, 0.0, 1.0e-5);
    CHECK_NEAR(bottom.y, -1.0, 1.0e-5);
    const Vec2 top = concentric_disk(Vec2{0.5f, 1.0f});
    CHECK_NEAR(top.x, 0.0, 1.0e-5);
    CHECK_NEAR(top.y, 1.0, 1.0e-5);

    // Sign-bit graft: the circle point takes the quadrant of the centred
    // square coordinate, on a stratified grid with no sample on an axis.
    constexpr int kN = 64;
    for (int j = 0; j < kN; ++j) {
        for (int i = 0; i < kN; ++i) {
            const Vec2 e{(static_cast<f32>(i) + 0.5f) / kN, (static_cast<f32>(j) + 0.5f) / kN};
            const Vec2 p{2.0f * e.x - 0.99999994f, 2.0f * e.y - 0.99999994f};
            const ConcentricCircle circle = concentric_circle(e);
            CHECK(sign_of(circle.around.x) == sign_of(p.x));
            CHECK(sign_of(circle.around.y) == sign_of(p.y));
            CHECK_NEAR(std::hypot(circle.around.x, circle.around.y), 1.0, 1.0e-5);
            CHECK_NEAR(circle.radius, std::max(std::fabs(p.x), std::fabs(p.y)), 1.0e-6);
            CHECK(circle.radius < 1.0f);
            const Vec2 disc = concentric_disk(e);
            CHECK(sign_of(disc.x) == sign_of(p.x));
            CHECK(sign_of(disc.y) == sign_of(p.y));
            CHECK(std::hypot(disc.x, disc.y) < 1.0f);
        }
    }

    // One spot check per mixed quadrant.
    const ConcentricCircle nw = concentric_circle(Vec2{0.25f, 0.75f});
    CHECK(nw.around.x < 0.0f);
    CHECK(nw.around.y > 0.0f);
    CHECK_NEAR(nw.radius, 0.5, 1.0e-5);
    const ConcentricCircle se = concentric_circle(Vec2{0.75f, 0.25f});
    CHECK(se.around.x > 0.0f);
    CHECK(se.around.y < 0.0f);
    CHECK_NEAR(se.radius, 0.5, 1.0e-5);
}

TEST_CASE(globe_disk_quadrature_moments_and_pdf) {
    // Stratified 512x512 centres through the forward map. The oracle cells
    // are independent equal-area cells of the disc: 8 azimuth sectors by 8
    // radial bands of equal area (band edges at r^2 = k/8), each of area
    // pi/64 and expected count total/64.
    constexpr int kN = 512;
    constexpr int kSectors = 8;
    constexpr int kBands = 8;
    std::array<long long, kSectors * kBands> cells{};
    double mean_x = 0.0;
    double mean_y = 0.0;
    double mean_r2 = 0.0;
    double mean_r4 = 0.0;
    double max_r = 0.0;
    long long total = 0;
    for (int j = 0; j < kN; ++j) {
        for (int i = 0; i < kN; ++i) {
            const Vec2 e{(static_cast<f32>(i) + 0.5f) / kN, (static_cast<f32>(j) + 0.5f) / kN};
            const Vec2 p = concentric_disk(e);
            const double r2 = static_cast<double>(p.x) * p.x + static_cast<double>(p.y) * p.y;
            mean_x += p.x;
            mean_y += p.y;
            mean_r2 += r2;
            mean_r4 += r2 * r2;
            max_r = std::max(max_r, std::sqrt(r2));
            double angle = std::atan2(static_cast<double>(p.y), static_cast<double>(p.x));
            if (angle < 0.0) {
                angle += 2.0 * kPiD;
            }
            const int sector = static_cast<int>(
                std::clamp(angle / (2.0 * kPiD) * kSectors, 0.0, kSectors - 1e-9));
            const int band =
                static_cast<int>(std::clamp(r2 * kBands, 0.0, kBands - 1e-9));
            cells[static_cast<size_t>(band * kSectors + sector)] += 1;
            ++total;
        }
    }
    const double n = static_cast<double>(total);
    CHECK(total == kN * kN);
    CHECK(std::fabs(mean_x / n) <= 1.0e-3);
    CHECK(std::fabs(mean_y / n) <= 1.0e-3);
    CHECK_NEAR(mean_r2 / n, 0.5, 1.0e-3);
    CHECK_NEAR(mean_r4 / n, 1.0 / 3.0, 1.0e-3);
    CHECK(max_r < 1.0);
    CHECK(max_r > 0.99);

    const double expected = n / static_cast<double>(kSectors * kBands);
    double max_rel = 0.0;
    for (const long long count : cells) {
        max_rel = std::max(max_rel, std::fabs(static_cast<double>(count) - expected) / expected);
    }
    // Probe: 4.54% at this resolution (boundary rasterisation of the curved
    // sector edges); the bound doubles it.
    CHECK(max_rel <= 0.09);

    // The histogram density against the disc area per cell is the density
    // 1/pi derived from the Jacobian, checked here without assuming it.
    const double cell_area = kPiD / static_cast<double>(kSectors * kBands);
    for (const long long count : cells) {
        const double density = (static_cast<double>(count) / n) / cell_area;
        CHECK(std::fabs(density - 1.0 / kPiD) <= 0.09 / kPiD);
        CHECK_NEAR(density, static_cast<double>(k_disk_pdf), 0.09 / kPiD);
    }
    CHECK_NEAR(static_cast<double>(k_disk_pdf) * kPiD, 1.0, 1.0e-6);
}

TEST_CASE(globe_sphere_anchors_poles_and_axes) {
    const f32 inv_sqrt2 = std::sqrt(0.5f);

    // Centre is the north pole, corners the south pole, edge midpoints the
    // axes, square diagonals the horizontal diagonals.
    const Vec3 pole = square_to_sphere(Vec2{0.5f, 0.5f});
    CHECK_NEAR(pole.x, 0.0, 1.0e-7);
    CHECK_NEAR(pole.y, 0.0, 1.0e-7);
    CHECK_NEAR(pole.z, 1.0, 1.0e-7);
    for (const Vec2 corner : {Vec2{0.0f, 0.0f}, Vec2{1.0f, 0.0f}, Vec2{0.0f, 1.0f},
                              Vec2{1.0f, 1.0f}}) {
        const Vec3 dir = square_to_sphere(corner);
        CHECK_NEAR(dir.x, 0.0, 1.0e-7);
        CHECK_NEAR(dir.y, 0.0, 1.0e-7);
        CHECK_NEAR(dir.z, -1.0, 1.0e-7);
    }
    const Vec3 south = square_to_sphere(Vec2{0.5f, 0.0f});
    CHECK_NEAR(south.x, 0.0, 1.0e-6);
    CHECK_NEAR(south.y, -1.0, 1.0e-6);
    CHECK_NEAR(south.z, 0.0, 1.0e-6);
    const Vec3 west = square_to_sphere(Vec2{0.0f, 0.5f});
    CHECK_NEAR(west.x, -1.0, 1.0e-6);
    CHECK_NEAR(west.y, 0.0, 1.0e-6);
    const Vec3 north_edge = square_to_sphere(Vec2{0.5f, 1.0f});
    CHECK_NEAR(north_edge.y, 1.0, 1.0e-6);
    const Vec3 east = square_to_sphere(Vec2{1.0f, 0.5f});
    CHECK_NEAR(east.x, 1.0, 1.0e-6);
    const Vec3 diag = square_to_sphere(Vec2{0.75f, 0.75f});
    CHECK_NEAR(diag.x, inv_sqrt2, 1.0e-6);
    CHECK_NEAR(diag.y, inv_sqrt2, 1.0e-6);
    CHECK_NEAR(diag.z, 0.0, 1.0e-6);
    const Vec3 diag_sw = square_to_sphere(Vec2{0.25f, 0.25f});
    CHECK_NEAR(diag_sw.x, -inv_sqrt2, 1.0e-6);
    CHECK_NEAR(diag_sw.y, -inv_sqrt2, 1.0e-6);

    // The inverse reads the poles as centre and the (1, 1) corner, the axes
    // as edge midpoints (to the polynomial's error).
    const Vec2 centre = sphere_to_square(Vec3{0.0f, 0.0f, 1.0f});
    CHECK_NEAR(centre.x, 0.5, 1.0e-7);
    CHECK_NEAR(centre.y, 0.5, 1.0e-7);
    const Vec2 corner = sphere_to_square(Vec3{0.0f, 0.0f, -1.0f});
    CHECK_NEAR(corner.x, 1.0, 1.0e-7);
    CHECK_NEAR(corner.y, 1.0, 1.0e-7);
    const Vec2 east_uv = sphere_to_square(Vec3{1.0f, 0.0f, 0.0f});
    CHECK_NEAR(east_uv.x, 1.0, 1.0e-5);
    CHECK_NEAR(east_uv.y, 0.5, 1.0e-5);
    const Vec2 south_uv = sphere_to_square(Vec3{0.0f, -1.0f, 0.0f});
    CHECK_NEAR(south_uv.x, 0.5, 1.0e-5);
    CHECK_NEAR(south_uv.y, 0.0, 1.0e-5);
    const Vec2 north_uv = sphere_to_square(Vec3{0.0f, 1.0f, 0.0f});
    CHECK_NEAR(north_uv.x, 0.5, 1.0e-5);
    CHECK_NEAR(north_uv.y, 1.0, 1.0e-5);

    // Every forward result on a coarse grid is unit length to rounding.
    double max_len_dev = 0.0;
    for (int j = 0; j <= 64; ++j) {
        for (int i = 0; i <= 64; ++i) {
            const Vec3 dir = square_to_sphere(
                Vec2{static_cast<f32>(i) / 64.0f, static_cast<f32>(j) / 64.0f});
            max_len_dev = std::max(max_len_dev, std::fabs(length3(dir) - 1.0));
        }
    }
    CHECK(max_len_dev <= 1.0e-5);
}

TEST_CASE(globe_sphere_round_trip_square) {
    // Dense grid including the centre, the seams (diagonals, the equator
    // diamond) and the corners: the centre is the forward map's ring
    // singularity and is asserted exactly on its own; the grid maximum is
    // taken over every other point. Probe maximum over a 1025x1025 grid:
    // 2.95e-6 (centre included, it is exact); random samples hugging a
    // corner reached 7.6e-6, still under the bound.
    const Vec2 centre_back = sphere_to_square(square_to_sphere(Vec2{0.5f, 0.5f}));
    CHECK_NEAR(centre_back.x, 0.5, 1.0e-7);
    CHECK_NEAR(centre_back.y, 0.5, 1.0e-7);

    double max_err = 0.0;
    constexpr int kN = 256;
    for (int j = 0; j <= kN; ++j) {
        for (int i = 0; i <= kN; ++i) {
            const Vec2 uv{static_cast<f32>(i) / static_cast<f32>(kN),
                          static_cast<f32>(j) / static_cast<f32>(kN)};
            if (uv.x == 0.5f && uv.y == 0.5f) {
                continue;
            }
            const Vec2 back = sphere_to_square(square_to_sphere(uv));
            const double err = std::hypot(static_cast<double>(back.x) - uv.x,
                                          static_cast<double>(back.y) - uv.y);
            max_err = std::max(max_err, err);
            CHECK(back.x >= 0.0f && back.x <= 1.0f);
            CHECK(back.y >= 0.0f && back.y <= 1.0f);
        }
    }
    CHECK(max_err <= 1.0e-5);

    // Stratified centres (no centre, corner or edge sample) on a seeded
    // random sample too, so the bound is not a grid-alignment artefact.
    Lcg rng(0x1234ABCDu);
    double max_random_err = 0.0;
    for (int i = 0; i < 20000; ++i) {
        const Vec2 uv{rng.unit(), rng.unit()};
        const Vec2 back = sphere_to_square(square_to_sphere(uv));
        max_random_err = std::max(max_random_err, std::hypot(static_cast<double>(back.x) - uv.x,
                                                             static_cast<double>(back.y) - uv.y));
    }
    CHECK(max_random_err <= 1.0e-5);
}

TEST_CASE(globe_sphere_round_trip_direction) {
    // Fibonacci directions: near-uniform, no pole or seam alignment.
    constexpr int kN = 20000;
    const double golden = kPiD * (3.0 - std::sqrt(5.0));
    double max_one_minus_dot = 0.0;
    for (int i = 0; i < kN; ++i) {
        const double z = 1.0 - 2.0 * (static_cast<double>(i) + 0.5) / static_cast<double>(kN);
        const double s = std::sqrt(std::max(0.0, 1.0 - z * z));
        const double phi = golden * static_cast<double>(i);
        const Vec3 dir{static_cast<f32>(s * std::cos(phi)), static_cast<f32>(s * std::sin(phi)),
                       static_cast<f32>(z)};
        const Vec2 uv = sphere_to_square(dir);
        CHECK(uv.x >= 0.0f && uv.x <= 1.0f);
        CHECK(uv.y >= 0.0f && uv.y <= 1.0f);
        const Vec3 back = square_to_sphere(uv);
        max_one_minus_dot = std::max(max_one_minus_dot, 1.0 - dot3(back, dir));
    }
    // Probe: 2.0e-7 over 200k directions. The bound is fifty times that.
    CHECK(max_one_minus_dot <= 1.0e-5);

    // Independent uniform directions (azimuth and height drawn separately).
    Lcg rng(424242u);
    double max_uniform = 0.0;
    for (int i = 0; i < 20000; ++i) {
        const Vec3 dir = uniform_direction(rng);
        const Vec3 back = square_to_sphere(sphere_to_square(dir));
        max_uniform = std::max(max_uniform, 1.0 - dot3(back, dir));
    }
    CHECK(max_uniform <= 1.0e-5);

    // Scale invariance: the inverse normalises, over five decades of scale.
    Lcg scale_rng(777u);
    double max_scale_diff = 0.0;
    for (int i = 0; i < 2000; ++i) {
        const Vec3 dir = uniform_direction(scale_rng);
        const Vec2 base = sphere_to_square(dir);
        for (const f32 scale : {1.0e-3f, 0.37f, 1.0f, 41.0f, 1.0e5f}) {
            const Vec2 scaled = sphere_to_square(dir * scale);
            max_scale_diff = std::max(max_scale_diff,
                                      std::hypot(static_cast<double>(scaled.x) - base.x,
                                                 static_cast<double>(scaled.y) - base.y));
        }
    }
    CHECK(max_scale_diff <= 1.0e-5);
}

TEST_CASE(globe_sphere_inverse_matches_exact_atan_oracle) {
    // Away from the poles (where the ring coordinate cancels in float), the
    // inverse must agree with the same ring geometry evaluated with the
    // exact atan in double. The gap is the polynomial's own error (probe:
    // 4.07e-6 in the angle fraction, halved again by the square remap) plus
    // float rounding -- the round-trip bound of 1e-5 in the square is the
    // probe's 2.9e-6 interior maximum with headroom.
    Lcg rng(13579u);
    double max_err = 0.0;
    long long tested = 0;
    for (int i = 0; i < 40000 && tested < 20000; ++i) {
        const Vec3 dir = uniform_direction(rng);
        if (std::fabs(dir.z) > 0.99f) {
            continue;
        }
        ++tested;
        const Vec2 got = sphere_to_square(dir);
        const Vec2 exact = sphere_to_square_exact(dir);
        max_err = std::max(max_err, std::hypot(static_cast<double>(got.x) - exact.x,
                                               static_cast<double>(got.y) - exact.y));
    }
    CHECK(tested >= 19000);
    CHECK(max_err <= 1.0e-5);
}

TEST_CASE(globe_sphere_quadrature_moments_and_pdf) {
    // Stratified 512x512 centres through the forward map. Oracle cells are
    // equal-solid-angle latitude bands by azimuth sectors (8 z-bands of
    // equal height by 8 azimuth sectors, each 4*pi/64 steradians), plus the
    // 8 octants. Expected counts are total/64 and total/8.
    constexpr int kN = 512;
    constexpr int kBands = 8;
    constexpr int kSectors = 8;
    std::array<long long, kBands * kSectors> cells{};
    std::array<long long, 8> octants{};
    double mean_x = 0.0;
    double mean_y = 0.0;
    double mean_z = 0.0;
    double mean_x2 = 0.0;
    double mean_y2 = 0.0;
    double mean_z2 = 0.0;
    double max_len_dev = 0.0;
    long long total = 0;
    for (int j = 0; j < kN; ++j) {
        for (int i = 0; i < kN; ++i) {
            const Vec2 uv{(static_cast<f32>(i) + 0.5f) / kN, (static_cast<f32>(j) + 0.5f) / kN};
            const Vec3 dir = square_to_sphere(uv);
            mean_x += dir.x;
            mean_y += dir.y;
            mean_z += dir.z;
            mean_x2 += static_cast<double>(dir.x) * dir.x;
            mean_y2 += static_cast<double>(dir.y) * dir.y;
            mean_z2 += static_cast<double>(dir.z) * dir.z;
            max_len_dev = std::max(max_len_dev, std::fabs(length3(dir) - 1.0));

            const int octant = (dir.x >= 0.0f ? 1 : 0) | (dir.y >= 0.0f ? 2 : 0) |
                               (dir.z >= 0.0f ? 4 : 0);
            octants[static_cast<size_t>(octant)] += 1;

            const int band = static_cast<int>(
                std::clamp((static_cast<double>(dir.z) + 1.0) * 0.5 * kBands, 0.0, kBands - 1e-9));
            double phi = std::atan2(static_cast<double>(dir.y), static_cast<double>(dir.x));
            if (phi < 0.0) {
                phi += 2.0 * kPiD;
            }
            const int sector = static_cast<int>(
                std::clamp(phi / (2.0 * kPiD) * kSectors, 0.0, kSectors - 1e-9));
            cells[static_cast<size_t>(band * kSectors + sector)] += 1;
            ++total;
        }
    }
    const double n = static_cast<double>(total);
    CHECK(total == kN * kN);
    CHECK(std::fabs(mean_x / n) <= 1.0e-3);
    CHECK(std::fabs(mean_y / n) <= 1.0e-3);
    CHECK(std::fabs(mean_z / n) <= 1.0e-3);
    CHECK_NEAR(mean_x2 / n, 1.0 / 3.0, 1.0e-3);
    CHECK_NEAR(mean_y2 / n, 1.0 / 3.0, 1.0e-3);
    CHECK_NEAR(mean_z2 / n, 1.0 / 3.0, 1.0e-3);
    CHECK(max_len_dev <= 1.0e-5);

    const double expected_octant = n / 8.0;
    for (const long long count : octants) {
        // Probe: 0.39% worst octant at this resolution, the upper four
        // carrying the grid centres that land exactly on the equator.
        CHECK(std::fabs(static_cast<double>(count) - expected_octant) <= 0.02 * expected_octant);
    }

    const double expected_cell = n / static_cast<double>(kBands * kSectors);
    double max_rel = 0.0;
    for (const long long count : cells) {
        max_rel = std::max(max_rel, std::fabs(static_cast<double>(count) - expected_cell) / expected_cell);
    }
    // Probe: 2.32% worst cell; the bound doubles it.
    CHECK(max_rel <= 0.05);

    // Histogram density against the cell solid angle: 1/(4*pi), derived here
    // from the counts rather than assumed.
    const double cell_solid_angle = 4.0 * kPiD / static_cast<double>(kBands * kSectors);
    for (const long long count : cells) {
        const double density = (static_cast<double>(count) / n) / cell_solid_angle;
        CHECK(std::fabs(density - 1.0 / (4.0 * kPiD)) <= 0.05 / (4.0 * kPiD));
        CHECK_NEAR(density, static_cast<double>(k_sphere_pdf), 0.05 / (4.0 * kPiD));
    }
    CHECK_NEAR(static_cast<double>(k_sphere_pdf) * 4.0 * kPiD, 1.0, 1.0e-6);
}

TEST_CASE(globe_degenerate_inputs_stay_finite_and_clamped) {
    const f32 nan = std::numeric_limits<f32>::quiet_NaN();
    const f32 inf = std::numeric_limits<f32>::infinity();

    // Non-finite components read as zero before anything else.
    const Vec2 from_nan = sphere_to_square(Vec3{nan, nan, nan});
    CHECK_NEAR(from_nan.x, 0.5, 1.0e-7);
    CHECK_NEAR(from_nan.y, 0.5, 1.0e-7);
    const Vec2 from_zero = sphere_to_square(Vec3{0.0f, 0.0f, 0.0f});
    CHECK_NEAR(from_zero.x, 0.5, 1.0e-7);
    CHECK_NEAR(from_zero.y, 0.5, 1.0e-7);
    const Vec2 from_inf = sphere_to_square(Vec3{inf, -inf, inf});
    CHECK(std::isfinite(from_inf.x));
    CHECK(std::isfinite(from_inf.y));

    const Vec3 nan_uv = square_to_sphere(Vec2{nan, nan});
    CHECK(std::isfinite(nan_uv.x) && std::isfinite(nan_uv.y) && std::isfinite(nan_uv.z));
    CHECK_NEAR(nan_uv.z, -1.0, 1.0e-7);
    const Vec2 nan_disc = concentric_disk(Vec2{nan, nan});
    CHECK(std::isfinite(nan_disc.x) && std::isfinite(nan_disc.y));

    // Out-of-range square coordinates clamp to the border they overshoot.
    const Vec3 clamped = square_to_sphere(Vec2{2.0f, -1.0f});
    const Vec3 border = square_to_sphere(Vec2{1.0f, 0.0f});
    CHECK_NEAR(clamped.x, border.x, 1.0e-7);
    CHECK_NEAR(clamped.y, border.y, 1.0e-7);
    CHECK_NEAR(clamped.z, border.z, 1.0e-7);
    const Vec2 clamped_disc = concentric_disk(Vec2{-3.0f, 5.0f});
    const Vec2 border_disc = concentric_disk(Vec2{0.0f, 1.0f});
    CHECK_NEAR(clamped_disc.x, border_disc.x, 1.0e-7);
    CHECK_NEAR(clamped_disc.y, border_disc.y, 1.0e-7);
    CHECK(std::hypot(clamped_disc.x, clamped_disc.y) < 1.0f);

    // A huge direction still normalises instead of overflowing.
    const Vec2 huge = sphere_to_square(Vec3{3.0e38f, 0.0f, 0.0f});
    CHECK(std::isfinite(huge.x) && std::isfinite(huge.y));
    CHECK_NEAR(huge.x, 1.0, 1.0e-5);
    CHECK_NEAR(huge.y, 0.5, 1.0e-5);
    const Vec2 tiny = sphere_to_square(Vec3{1.0e-30f, 0.0f, 0.0f});
    CHECK_NEAR(tiny.x, 1.0, 1.0e-5);
    CHECK_NEAR(tiny.y, 0.5, 1.0e-5);
}

TEST_CASE(globe_cone_anchors_solid_angle_and_pdf) {
    const f32 inv_sqrt_3q = std::sqrt(0.75f); // sin(60 degrees)

    // Solid angles: the plain form spans cone to whole sphere, the robust
    // form spans degenerate cone to hemisphere, both clamped.
    CHECK_NEAR(cone_solid_angle_cos(1.0f), 0.0, 1.0e-7);
    CHECK_NEAR(cone_solid_angle_cos(0.5f), kPiD, 1.0e-6);
    CHECK_NEAR(cone_solid_angle_cos(0.0f), 2.0 * kPiD, 1.0e-6);
    CHECK_NEAR(cone_solid_angle_cos(-1.0f), 4.0 * kPiD, 1.0e-5);
    CHECK_NEAR(cone_solid_angle_cos(-2.0f), 4.0 * kPiD, 1.0e-5);
    CHECK_NEAR(cone_solid_angle_cos(2.0f), 0.0, 1.0e-7);
    CHECK_NEAR(cone_solid_angle_sin2(0.0f), 0.0, 1.0e-7);
    CHECK_NEAR(cone_solid_angle_sin2(0.75f), kPiD, 1.0e-6);
    CHECK_NEAR(cone_solid_angle_sin2(1.0f), 2.0 * kPiD, 1.0e-6);
    CHECK_NEAR(cone_solid_angle_sin2(2.0f), 2.0 * kPiD, 1.0e-6);
    CHECK_NEAR(cone_solid_angle_sin2(-1.0f), 0.0, 1.0e-7);

    // Anchors around +z (the frame sends azimuth zero onto +y). The plain
    // form runs rim (e.y = 0) to axis (e.y = 1); the robust form runs the
    // other way, axis to rim.
    const ConeSample plain_rim = uniform_cone(Vec2{0.0f, 0.0f}, 0.5f, Vec3::unit_z());
    CHECK_NEAR(plain_rim.direction.x, 0.0, 1.0e-6);
    CHECK_NEAR(plain_rim.direction.y, inv_sqrt_3q, 1.0e-6);
    CHECK_NEAR(plain_rim.direction.z, 0.5, 1.0e-6);
    CHECK_NEAR(plain_rim.pdf, 1.0 / kPiD, 1.0e-6);
    const ConeSample plain_axis = uniform_cone(Vec2{0.0f, 1.0f}, 0.5f, Vec3::unit_z());
    CHECK(plain_axis.direction.x == 0.0f);
    CHECK(plain_axis.direction.y == 0.0f);
    CHECK(plain_axis.direction.z == 1.0f);

    const ConeSample robust_axis = uniform_cone_robust(Vec2{0.0f, 0.0f}, 0.75f, Vec3::unit_z());
    CHECK(robust_axis.direction.x == 0.0f);
    CHECK(robust_axis.direction.y == 0.0f);
    CHECK(robust_axis.direction.z == 1.0f);
    const ConeSample robust_rim = uniform_cone_robust(Vec2{0.0f, 1.0f}, 0.75f, Vec3::unit_z());
    CHECK_NEAR(robust_rim.direction.y, inv_sqrt_3q, 1.0e-6);
    CHECK_NEAR(robust_rim.direction.z, 0.5, 1.0e-6);
    CHECK_NEAR(robust_rim.pdf, 1.0 / kPiD, 1.0e-6);

    // The concentric centre is a hair off the axis (its ring coordinate
    // is the tiny diagonal of concentric_circle).
    const ConeSample centre =
        uniform_cone_concentric_robust(Vec2{0.5f, 0.5f}, 0.75f, Vec3::unit_z());
    CHECK_NEAR(centre.direction.z, 1.0, 1.0e-6);
    CHECK(std::hypot(centre.direction.x, centre.direction.y) < 1.0e-5);

    // Density and solid angle are reciprocals in every form.
    for (const f32 cos_max : {0.9f, 0.5f, 0.0f, -0.5f, -1.0f}) {
        const ConeSample s = uniform_cone(Vec2{0.3f, 0.4f}, cos_max, Vec3::unit_z());
        CHECK_NEAR(static_cast<double>(s.pdf) * cone_solid_angle_cos(cos_max), 1.0, 1.0e-6);
        CHECK(std::isfinite(s.pdf) && s.pdf > 0.0f);
        CHECK_NEAR(length3(s.direction), 1.0, 1.0e-5);
    }
    for (const f32 sin2_max : {1.0e-6f, 0.01f, 0.25f, 0.75f, 1.0f}) {
        const ConeSample robust = uniform_cone_robust(Vec2{0.3f, 0.4f}, sin2_max, Vec3::unit_z());
        const ConeSample concentric =
            uniform_cone_concentric_robust(Vec2{0.3f, 0.4f}, sin2_max, Vec3::unit_z());
        CHECK_NEAR(static_cast<double>(robust.pdf) * cone_solid_angle_sin2(sin2_max), 1.0, 1.0e-5);
        CHECK(robust.pdf == concentric.pdf);
        CHECK_NEAR(length3(robust.direction), 1.0, 1.0e-5);
        CHECK_NEAR(length3(concentric.direction), 1.0, 1.0e-5);
    }
}

TEST_CASE(globe_cone_edges_degenerate_full_and_bad_axis) {
    const f32 nan = std::numeric_limits<f32>::quiet_NaN();
    const f32 inf = std::numeric_limits<f32>::infinity();

    // Zero width: the axis exactly, and an infinite pdf for the zero
    // solid angle -- the reciprocal-density reading, not a zero pdf.
    for (const ConeSample s : {uniform_cone(Vec2{0.2f, 0.3f}, 1.0f, Vec3::unit_z()),
                               uniform_cone(Vec2{0.8f, 0.9f}, 2.0f, Vec3::unit_z()),
                               uniform_cone_robust(Vec2{0.2f, 0.3f}, 0.0f, Vec3::unit_z()),
                               uniform_cone_robust(Vec2{0.2f, 0.3f}, -1.0f, Vec3::unit_z()),
                               uniform_cone_concentric_robust(Vec2{0.2f, 0.3f}, 0.0f,
                                                              Vec3::unit_z())}) {
        CHECK(s.direction.x == 0.0f);
        CHECK(s.direction.y == 0.0f);
        CHECK(s.direction.z == 1.0f);
        CHECK(std::isinf(s.pdf));
        CHECK(s.pdf > 0.0f);
    }
    // Off the pole the returned axis is the normalised input axis.
    const double inv_sqrt14 = 1.0 / std::sqrt(14.0);
    const ConeSample tilted = uniform_cone(Vec2{0.2f, 0.3f}, 1.0f, Vec3{1.0f, 2.0f, 3.0f});
    CHECK_NEAR(tilted.direction.x, inv_sqrt14, 1.0e-6);
    CHECK_NEAR(tilted.direction.y, 2.0 * inv_sqrt14, 1.0e-6);
    CHECK_NEAR(tilted.direction.z, 3.0 * inv_sqrt14, 1.0e-6);

    // cos_max at or below -1 is the whole sphere: density 1/(4*pi), and
    // the same draws as cos_max = -1 however far below it clamps.
    const ConeSample full = uniform_cone(Vec2{0.25f, 0.5f}, -1.0f, Vec3::unit_z());
    const ConeSample clamped = uniform_cone(Vec2{0.25f, 0.5f}, -5.0f, Vec3::unit_z());
    CHECK_NEAR(full.pdf, 1.0 / (4.0 * kPiD), 1.0e-7);
    CHECK_NEAR(clamped.pdf, full.pdf, 1.0e-9);
    CHECK_NEAR(clamped.direction.x, full.direction.x, 1.0e-7);
    CHECK_NEAR(clamped.direction.y, full.direction.y, 1.0e-7);
    CHECK_NEAR(clamped.direction.z, full.direction.z, 1.0e-7);
    CHECK_NEAR(length3(full.direction), 1.0, 1.0e-5);

    // A zero or non-finite axis reads as +z, and axis scale is irrelevant.
    const ConeSample from_zero = uniform_cone(Vec2{0.0f, 0.0f}, 0.5f, Vec3{0.0f, 0.0f, 0.0f});
    const ConeSample from_nan = uniform_cone(Vec2{0.0f, 0.0f}, 0.5f, Vec3{nan, nan, nan});
    const ConeSample from_z = uniform_cone(Vec2{0.0f, 0.0f}, 0.5f, Vec3::unit_z());
    const ConeSample from_scaled = uniform_cone(Vec2{0.0f, 0.0f}, 0.5f, Vec3{0.0f, 0.0f, 5.0f});
    for (const ConeSample s : {from_zero, from_nan, from_scaled}) {
        CHECK_NEAR(s.direction.x, from_z.direction.x, 1.0e-7);
        CHECK_NEAR(s.direction.y, from_z.direction.y, 1.0e-7);
        CHECK_NEAR(s.direction.z, from_z.direction.z, 1.0e-7);
    }

    // Non-finite samples and widths stay finite as directions (the width
    // reading as zero gives the degenerate axis above for sin^2, a
    // hemisphere for cos_max).
    CHECK_NEAR(cone_solid_angle_cos(nan), 2.0 * kPiD, 1.0e-6);
    CHECK_NEAR(cone_solid_angle_sin2(nan), 0.0, 1.0e-7);
    const ConeSample bad_e = uniform_cone(Vec2{nan, inf}, 0.5f, Vec3::unit_z());
    CHECK(std::isfinite(bad_e.direction.x) && std::isfinite(bad_e.direction.y) &&
          std::isfinite(bad_e.direction.z));
    CHECK_NEAR(length3(bad_e.direction), 1.0, 1.0e-5);
    const ConeSample bad_axis_ticks =
        uniform_cone_concentric_robust(Vec2{nan, nan}, 0.75f, Vec3{inf, -inf, nan});
    CHECK(std::isfinite(bad_axis_ticks.direction.x) && std::isfinite(bad_axis_ticks.direction.z));
    CHECK_NEAR(length3(bad_axis_ticks.direction), 1.0, 1.0e-5);
}

TEST_CASE(globe_cone_solid_angle_accuracy_quadrature) {
    // Against the double oracle 2*pi*(1-cos(theta)). The robust form is
    // pinned over the whole grid including theta = 1e-4, where the
    // cosine form's input has already rounded to one (probe: 1.5e-8
    // against 100%); the cosine form is pinned where its input still
    // resolves the cone (probe: 2.3e-6 at theta = 0.1, below 1e-6 from
    // 0.3 up). Bounds carry several times the probe maxima.
    CHECK(static_cast<f32>(std::cos(1.0e-4)) == 1.0f);
    CHECK(cone_solid_angle_cos(static_cast<f32>(std::cos(1.0e-4))) == 0.0f);

    const double thetas[] = {1.0e-4, 3.0e-4, 1.0e-3, 3.0e-3, 1.0e-2, 0.03,
                             0.1,    0.2,    0.3,    0.7,    1.0,    kPiD / 2.0};
    Lcg rng(0xC04E5u);
    for (const double theta : thetas) {
        const double solid_true = 2.0 * kPiD * (1.0 - std::cos(theta));
        const f32 sin2_max = static_cast<f32>(std::sin(theta) * std::sin(theta));
        const double robust_solid = cone_solid_angle_sin2(sin2_max);
        CHECK(std::fabs(robust_solid - solid_true) / solid_true <= 5.0e-5);

        // E[1/pdf] over independent draws is the solid angle; the pdf is
        // constant per cone, so this also pins pdf against the oracle.
        double mean_inv_pdf = 0.0;
        constexpr int kDraws = 4096;
        for (int i = 0; i < kDraws; ++i) {
            const ConeSample s =
                uniform_cone_robust(Vec2{rng.unit(), rng.unit()}, sin2_max, Vec3::unit_z());
            mean_inv_pdf += 1.0 / static_cast<double>(s.pdf);
        }
        mean_inv_pdf /= kDraws;
        CHECK(std::fabs(mean_inv_pdf - solid_true) / solid_true <= 5.0e-5);

        if (theta >= 0.1) {
            const f32 cos_max = static_cast<f32>(std::cos(theta));
            const double cos_solid = cone_solid_angle_cos(cos_max);
            CHECK(std::fabs(cos_solid - solid_true) / solid_true <= 1.0e-5);
        }
    }
    // The narrow-cone point of the exercise, stated plainly.
    const double narrow_true = 2.0 * kPiD * (1.0 - std::cos(1.0e-3));
    const f32 narrow_sin2 = static_cast<f32>(std::sin(1.0e-3) * std::sin(1.0e-3));
    CHECK(std::fabs(static_cast<double>(cone_solid_angle_sin2(narrow_sin2)) - narrow_true) /
              narrow_true <=
          1.0e-6);
    const f32 narrow_cos = static_cast<f32>(std::cos(1.0e-3));
    CHECK(std::fabs(static_cast<double>(cone_solid_angle_cos(narrow_cos)) - narrow_true) /
              narrow_true >
          0.01);
}

TEST_CASE(globe_cone_uniformity_histogram_and_containment) {
    // Stratified centres: cylindrical forms fill equal-cos bands exactly
    // in the probe (bound 2% here for band-boundary rounding on tilted
    // axes); the concentric form's disc rasterisation measured 4.33%
    // at 512x512 (bound doubles it). Every direction is inside its cone
    // to 1e-5 in the dot and unit to float rounding, and the pdf does
    // not depend on the draw.
    struct Case {
        int mode;
        double theta;
        Vec3 axis;
        int n;
        double band_bound;
    };
    const Case cases[] = {
        {0, 0.7, Vec3::unit_z(), 512, 0.02},
        {0, 0.7, Vec3{1.0f, 2.0f, 3.0f}, 512, 0.02},
        {0, 2.0, Vec3::unit_z(), 256, 0.02},
        {0, kPiD, Vec3::unit_y(), 256, 0.02},
        {1, 0.3, Vec3{1.0f, 2.0f, 3.0f}, 512, 0.02},
        {1, 1.2, Vec3::unit_z(), 256, 0.02},
        {2, 0.3, Vec3::unit_z(), 512, 0.09},
        {2, 1.2, Vec3{1.0f, 2.0f, 3.0f}, 512, 0.09},
    };
    for (const Case& c : cases) {
        const ConeStats stats = cone_stats(c.mode, c.theta, c.axis, c.n);
        CHECK(stats.total == c.n * c.n);
        CHECK(stats.violations == 0);
        CHECK(stats.min_dot_minus_cos >= -1.0e-5);
        CHECK(stats.max_len_dev <= 1.0e-5);
        CHECK(stats.pdf_constant);
        CHECK(cone_max_band_rel(stats) <= c.band_bound);
        const double solid_true = 2.0 * kPiD * (1.0 - std::cos(c.theta));
        CHECK(std::fabs(stats.mean_inv_pdf - solid_true) / solid_true <= 1.0e-4);
    }
}

TEST_CASE(globe_cone_narrow_robust_spread) {
    // Half-angle 1e-3 around +z, stratified centres. The dot with the
    // axis cannot resolve the bands from float components (it is
    // 1 - 5e-7 at the rim), so the bands are read from sin^2 theta =
    // x^2 + y^2, which the factored sine keeps resolved: exact counts
    // for the robust form in the probe, disc rasterisation (4.33% at
    // 512x512) for the concentric form, and no direction collapsed
    // onto the axis -- the failure the factored sine exists to avoid.
    for (const double theta : {1.0e-3, 1.0e-2}) {
        const f32 sin2_max = static_cast<f32>(std::sin(theta) * std::sin(theta));
        const double sin2_true = std::sin(theta) * std::sin(theta);
        constexpr int kN = 512;
        std::array<long long, 8> robust_bands{};
        std::array<long long, 8> concentric_bands{};
        long long robust_zero = 0;
        long long concentric_zero = 0;
        double max_len_dev = 0.0;
        for (int j = 0; j < kN; ++j) {
            for (int i = 0; i < kN; ++i) {
                const Vec2 e{(static_cast<f32>(i) + 0.5f) / kN,
                             (static_cast<f32>(j) + 0.5f) / kN};
                const ConeSample robust = uniform_cone_robust(e, sin2_max, Vec3::unit_z());
                const ConeSample concentric =
                    uniform_cone_concentric_robust(e, sin2_max, Vec3::unit_z());
                for (const ConeSample& s : {robust, concentric}) {
                    CHECK(s.direction.z >= std::cos(theta) - 1.0e-5);
                    max_len_dev =
                        std::max(max_len_dev, std::fabs(length3(s.direction) - 1.0));
                }
                const double robust_perp2 = static_cast<double>(robust.direction.x) *
                                                robust.direction.x +
                                            static_cast<double>(robust.direction.y) *
                                                robust.direction.y;
                const double concentric_perp2 =
                    static_cast<double>(concentric.direction.x) * concentric.direction.x +
                    static_cast<double>(concentric.direction.y) * concentric.direction.y;
                if (robust_perp2 == 0.0) {
                    ++robust_zero;
                }
                if (concentric_perp2 == 0.0) {
                    ++concentric_zero;
                }
                const int robust_band = static_cast<int>(
                    std::clamp(robust_perp2 / sin2_true * 8.0, 0.0, 8.0 - 1e-9));
                const int concentric_band = static_cast<int>(
                    std::clamp(concentric_perp2 / sin2_true * 8.0, 0.0, 8.0 - 1e-9));
                robust_bands[static_cast<size_t>(robust_band)] += 1;
                concentric_bands[static_cast<size_t>(concentric_band)] += 1;
            }
        }
        CHECK(robust_zero == 0);
        CHECK(concentric_zero == 0);
        CHECK(max_len_dev <= 1.0e-5);
        const double expected = static_cast<double>(kN * kN) / 8.0;
        double robust_max_rel = 0.0;
        double concentric_max_rel = 0.0;
        for (size_t k = 0; k < robust_bands.size(); ++k) {
            robust_max_rel = std::max(
                robust_max_rel,
                std::fabs(static_cast<double>(robust_bands[k]) - expected) / expected);
            concentric_max_rel = std::max(
                concentric_max_rel,
                std::fabs(static_cast<double>(concentric_bands[k]) - expected) / expected);
        }
        CHECK(robust_max_rel <= 0.02);
        CHECK(concentric_max_rel <= 0.09);
    }
}
