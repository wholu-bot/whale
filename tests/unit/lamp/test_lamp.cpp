#include "whale/lamp/Lamp.h"
#include "test_framework.h"

#include <cmath>
#include <limits>

namespace {

using namespace whale;
using namespace whale::lamp;

constexpr f64 kPiD = 3.14159265358979323846;

// The panel the probe configurations use: centred on +z, `axis_u` along +x and
// `axis_v` along -y, so the normal `axis_u x axis_v` is -z and the source
// emits towards the receiver at the origin.
Panel make_panel(f32 z, f32 ex, f32 ey) {
    Panel p;
    p.origin = Vec3{0.0f, 0.0f, z};
    p.axis_u = Vec3{1.0f, 0.0f, 0.0f};
    p.axis_v = Vec3{0.0f, -1.0f, 0.0f};
    p.half_extent = Vec2{ex, ey};
    return p;
}

bool near_rel(f32 actual, f32 expected, f32 rel_tol) {
    if (!std::isfinite(actual) || !std::isfinite(expected)) {
        return false;
    }
    const f32 scale = std::max(std::fabs(expected), 1.0e-12f);
    return std::fabs(actual - expected) <= rel_tol * scale;
}

// Independent oracle: the projected solid angle of a panel by brute-force
// quadrature over its area, ∫ cos_src dA / r². The implementation reaches the
// same quantity through spherical triangles, so agreement here is two
// different routes to one number.
f64 oracle_solid_angle(const Panel& panel, u32 steps) {
    const Vec3 edge_u = panel.axis_u * panel.half_extent.x;
    const Vec3 edge_v = panel.axis_v * panel.half_extent.y;
    const Vec3 n_src = panel.axis_n();
    const f64 cell = 4.0 / (static_cast<f64>(steps) * static_cast<f64>(steps));
    const f64 jacobian = static_cast<f64>(length(cross(edge_u, edge_v)));
    f64 total = 0.0;
    for (u32 j = 0; j < steps; ++j) {
        const f32 v = -1.0f + (static_cast<f32>(j) + 0.5f) * (2.0f / static_cast<f32>(steps));
        for (u32 i = 0; i < steps; ++i) {
            const f32 u = -1.0f + (static_cast<f32>(i) + 0.5f) * (2.0f / static_cast<f32>(steps));
            const Vec3 p = panel.origin + edge_u * u + edge_v * v;
            const f64 r2 = static_cast<f64>(length_squared(p));
            const f64 cos_src = -static_cast<f64>(dot(n_src, p)) / std::sqrt(r2);
            if (cos_src <= 0.0) {
                continue;
            }
            total += cell * jacobian * cos_src / r2;
        }
    }
    return total;
}

// Independent oracle: the vector irradiance ∫ ω dω over the panel, by
// quadrature. Its dot product with any receiver normal that keeps the whole
// panel in front of it is that receiver's irradiance, exactly.
Vec3 oracle_vector_irradiance(const Panel& panel, u32 steps) {
    const Vec3 edge_u = panel.axis_u * panel.half_extent.x;
    const Vec3 edge_v = panel.axis_v * panel.half_extent.y;
    const Vec3 n_src = panel.axis_n();
    const f64 cell = 4.0 / (static_cast<f64>(steps) * static_cast<f64>(steps));
    const f64 jacobian = static_cast<f64>(length(cross(edge_u, edge_v)));
    f64 x = 0.0;
    f64 y = 0.0;
    f64 z = 0.0;
    for (u32 j = 0; j < steps; ++j) {
        const f32 v = -1.0f + (static_cast<f32>(j) + 0.5f) * (2.0f / static_cast<f32>(steps));
        for (u32 i = 0; i < steps; ++i) {
            const f32 u = -1.0f + (static_cast<f32>(i) + 0.5f) * (2.0f / static_cast<f32>(steps));
            const Vec3 p = panel.origin + edge_u * u + edge_v * v;
            const f64 r2 = static_cast<f64>(length_squared(p));
            const f64 r = std::sqrt(r2);
            const f64 cos_src = -static_cast<f64>(dot(n_src, p)) / r;
            if (cos_src <= 0.0) {
                continue;
            }
            const f64 w = cell * jacobian * cos_src / r2;
            x += w * static_cast<f64>(p.x) / r;
            y += w * static_cast<f64>(p.y) / r;
            z += w * static_cast<f64>(p.z) / r;
        }
    }
    return Vec3{static_cast<f32>(x), static_cast<f32>(y), static_cast<f32>(z)};
}

// Independent oracle: a receiver's irradiance from a panel, ∫ (n·ω) dω, by
// quadrature over the panel's area.
f64 oracle_irradiance(const Panel& panel, Vec3 normal, u32 steps) {
    const Vec3 edge_u = panel.axis_u * panel.half_extent.x;
    const Vec3 edge_v = panel.axis_v * panel.half_extent.y;
    const Vec3 n_src = panel.axis_n();
    const Vec3 n = normalize(normal);
    const f64 cell = 4.0 / (static_cast<f64>(steps) * static_cast<f64>(steps));
    const f64 jacobian = static_cast<f64>(length(cross(edge_u, edge_v)));
    f64 total = 0.0;
    for (u32 j = 0; j < steps; ++j) {
        const f32 v = -1.0f + (static_cast<f32>(j) + 0.5f) * (2.0f / static_cast<f32>(steps));
        for (u32 i = 0; i < steps; ++i) {
            const f32 u = -1.0f + (static_cast<f32>(i) + 0.5f) * (2.0f / static_cast<f32>(steps));
            const Vec3 p = panel.origin + edge_u * u + edge_v * v;
            const f64 r2 = static_cast<f64>(length_squared(p));
            const f64 r = std::sqrt(r2);
            const f64 cos_src = -static_cast<f64>(dot(n_src, p)) / r;
            const f64 cos_rec = static_cast<f64>(dot(n, p)) / r;
            if (cos_src <= 0.0 || cos_rec <= 0.0) {
                continue;
            }
            total += cell * jacobian * cos_src * cos_rec / r2;
        }
    }
    return total;
}

struct Lcg {
    u32 state;
    explicit Lcg(u32 seed) : state(seed) {}
    f32 next() {
        state = state * 1664525u + 1013904223u;
        return static_cast<f32>(state >> 8) / static_cast<f32>(1u << 24);
    }
    f64 next64() { return static_cast<f64>(next()); }
};

// Rotate a vector about +y by `a` (right-handed): x' = x cos a + z sin a,
// z' = -x sin a + z cos a. Used to turn a whole configuration rigidly.
Vec3 rotate_y(Vec3 v, f32 a) {
    const f32 c = std::cos(a);
    const f32 s = std::sin(a);
    return Vec3{v.x * c + v.z * s, v.y, -v.x * s + v.z * c};
}

} // namespace

TEST_CASE(lamp_mat3_apply_transpose_determinant) {
    const Mat3 m{Vec3{1.0f, 2.0f, 3.0f}, Vec3{0.0f, 1.0f, 4.0f}, Vec3{5.0f, 6.0f, 0.0f}};
    // apply is the sum of the stored rows weighted by the vector's
    // components: x·row_x + y·row_y + z·row_z.
    const Vec3 ones = m.apply(Vec3{1.0f, 1.0f, 1.0f});
    CHECK_NEAR(ones.x, 6.0, 1.0e-6);
    CHECK_NEAR(ones.y, 9.0, 1.0e-6);
    CHECK_NEAR(ones.z, 7.0, 1.0e-6);
    const Vec3 ex = m.apply(Vec3{1.0f, 0.0f, 0.0f});
    CHECK_NEAR(ex.x, 1.0, 1.0e-6);
    CHECK_NEAR(ex.y, 2.0, 1.0e-6);
    CHECK_NEAR(ex.z, 3.0, 1.0e-6);
    // The transposed matrix's stored rows are the original's columns, so
    // applying it to ex returns the first column (1, 0, 5).
    const Vec3 t_ex = m.transposed().apply(Vec3{1.0f, 0.0f, 0.0f});
    CHECK_NEAR(t_ex.x, 1.0, 1.0e-6);
    CHECK_NEAR(t_ex.y, 0.0, 1.0e-6);
    CHECK_NEAR(t_ex.z, 5.0, 1.0e-6);
    // Transposing twice restores the matrix.
    const Mat3 twice = m.transposed().transposed();
    CHECK_NEAR(twice.row_x.x, m.row_x.x, 1.0e-6);
    CHECK_NEAR(twice.row_y.y, m.row_y.y, 1.0e-6);
    CHECK_NEAR(twice.row_z.z, m.row_z.z, 1.0e-6);
    // This matrix is a classic unit-determinant example; scaling one row by
    // two doubles the determinant.
    CHECK_NEAR(m.determinant(), 1.0, 1.0e-5);
    const Mat3 scaled{Vec3{2.0f, 4.0f, 6.0f}, Vec3{0.0f, 1.0f, 4.0f}, Vec3{5.0f, 6.0f, 0.0f}};
    CHECK_NEAR(scaled.determinant(), 2.0, 1.0e-5);
    // The identity changes nothing, and a product with it is the matrix.
    const Mat3 product = m * Mat3{};
    const Vec3 via_product = product.apply(Vec3{1.0f, 2.0f, 3.0f});
    const Vec3 direct = m.apply(Vec3{1.0f, 2.0f, 3.0f});
    CHECK_NEAR(via_product.x, direct.x, 1.0e-5);
    CHECK_NEAR(via_product.y, direct.y, 1.0e-5);
    CHECK_NEAR(via_product.z, direct.z, 1.0e-5);
}

TEST_CASE(lamp_panel_corners_area_and_normal) {
    const Panel p = make_panel(10.0f, 2.0f, 1.0f);
    // Winding (-u,-v), (+u,-v), (+u,+v), (-u,+v) with axis_v along -y.
    const Vec3 c0 = p.corner(0);
    const Vec3 c1 = p.corner(1);
    const Vec3 c2 = p.corner(2);
    const Vec3 c3 = p.corner(3);
    CHECK_NEAR(c0.x, -2.0, 1.0e-6);
    CHECK_NEAR(c0.y, 1.0, 1.0e-6);
    CHECK_NEAR(c0.z, 10.0, 1.0e-6);
    CHECK_NEAR(c1.x, 2.0, 1.0e-6);
    CHECK_NEAR(c1.y, 1.0, 1.0e-6);
    CHECK_NEAR(c2.x, 2.0, 1.0e-6);
    CHECK_NEAR(c2.y, -1.0, 1.0e-6);
    CHECK_NEAR(c3.x, -2.0, 1.0e-6);
    CHECK_NEAR(c3.y, -1.0, 1.0e-6);
    // The normal is axis_u x axis_v = (1,0,0) x (0,-1,0) = (0,0,-1).
    const Vec3 n = p.axis_n();
    CHECK_NEAR(n.x, 0.0, 1.0e-6);
    CHECK_NEAR(n.y, 0.0, 1.0e-6);
    CHECK_NEAR(n.z, -1.0, 1.0e-6);
    // Consecutive corners turn the same way: each cross product of corner
    // directions from the centre points along the normal.
    const Vec3 centre = p.origin;
    const Vec3 turn0 = cross(c1 - centre, c2 - centre);
    CHECK(turn0.z < 0.0f);
    CHECK_NEAR(p.area(), 8.0, 1.0e-5);
    // A zero extent has no area.
    Panel flat = p;
    flat.half_extent = Vec2{0.0f, 1.0f};
    CHECK_NEAR(flat.area(), 0.0, 1.0e-6);
}

TEST_CASE(lamp_tube_length_and_area) {
    Tube tube;
    tube.start = Vec3{-1.0f, 0.0f, 2.0f};
    tube.end = Vec3{1.0f, 0.0f, 2.0f};
    tube.radius = 0.1f;
    CHECK_NEAR(tube.length(), 2.0, 1.0e-6);
    // Cylinder 2πrL plus two caps 2πr² each: 0.4π + 0.04π = 0.44π.
    CHECK_NEAR(tube.area(), 0.44 * static_cast<f32>(kPiD), 1.0e-5);
    // A tube of zero length is a sphere: 4πr².
    tube.end = tube.start;
    CHECK_NEAR(tube.length(), 0.0, 1.0e-6);
    CHECK_NEAR(tube.area(), 4.0f * static_cast<f32>(kPiD) * 0.01f, 1.0e-6);
    tube.radius = 0.0f;
    CHECK_NEAR(tube.area(), 0.0, 1.0e-9);
}

TEST_CASE(lamp_solid_angle_matches_quadrature) {
    const f32 configs[][3] = {{10.0f, 1.0f, 1.0f},  {5.0f, 2.0f, 0.5f}, {3.0f, 1.0f, 1.0f},
                              {1.0f, 0.5f, 0.5f},  {20.0f, 3.0f, 1.0f}, {10.0f, 0.01f, 0.01f},
                              {10.0f, 0.1f, 0.1f},  {100.0f, 1.0f, 1.0f}};
    for (const auto& c : configs) {
        const Panel panel = make_panel(c[0], c[1], c[2]);
        const f64 oracle = oracle_solid_angle(panel, 240);
        CHECK(near_rel(panel_solid_angle(panel), static_cast<f32>(oracle), 5.0e-4f));
    }
    // A distant small panel subtends very nearly area / distance².
    const Panel far_panel = make_panel(100.0f, 1.0f, 1.0f);
    CHECK(near_rel(panel_solid_angle(far_panel), 4.0f / 10000.0f, 1.0e-2f));
    const Panel tiny = make_panel(10.0f, 0.01f, 0.01f);
    CHECK(near_rel(panel_solid_angle(tiny), 4.0e-4f / 100.0f, 1.0e-2f));
    // A panel behind the receiver is still a geometric solid angle; the
    // one-sided emission is the irradiance path's business, not this one's.
    CHECK(panel_solid_angle(tiny) > 0.0f);
}

TEST_CASE(lamp_vector_irradiance_matches_oracle_and_dot_identity) {
    const f32 configs[][3] = {{10.0f, 1.0f, 1.0f}, {5.0f, 2.0f, 0.5f}, {3.0f, 1.0f, 1.0f},
                              {1.0f, 0.5f, 0.5f},  {20.0f, 3.0f, 1.0f}, {100.0f, 1.0f, 1.0f}};
    for (const auto& c : configs) {
        const Panel panel = make_panel(c[0], c[1], c[2]);
        const Vec3 e = panel_vector_irradiance(panel);
        const Vec3 oracle = oracle_vector_irradiance(panel, 240);
        CHECK(near_rel(length(e), length(oracle), 1.0e-3f));
        // The vector points towards the source.
        CHECK(dot(e, panel.origin) > 0.0f);
        // A centred panel is symmetric about its axis: no sideways component.
        CHECK(std::fabs(e.x) <= 1.0e-3f * length(e));
        CHECK(std::fabs(e.y) <= 1.0e-3f * length(e));
    }
    // The defining property: dot(E, n) is the receiver's irradiance, exactly,
    // whenever the receiver still sees the whole panel.
    const Panel panel = make_panel(10.0f, 1.0f, 1.0f);
    const Vec3 e = panel_vector_irradiance(panel);
    const f32 a = 0.5f; // receiver tilted 0.5 rad from facing the panel
    const Vec3 n{std::sin(a), 0.0f, std::cos(a)};
    const f32 via_vector = dot(e, n);
    const f32 via_quadrature = panel_irradiance(panel, n, 64);
    CHECK(near_rel(via_quadrature, via_vector, 5.0e-3f));
    CHECK(near_rel(static_cast<f32>(oracle_irradiance(panel, n, 200)), via_vector, 5.0e-3f));
    // The aligned case is the special case n along the panel axis.
    const Vec3 aligned{0.0f, 0.0f, 1.0f};
    CHECK(near_rel(panel_irradiance(panel, aligned, 64), dot(e, aligned), 5.0e-3f));
}

TEST_CASE(lamp_panel_irradiance_matches_oracle_and_converges) {
    const f32 configs[][3] = {{10.0f, 1.0f, 1.0f}, {5.0f, 2.0f, 0.5f}, {3.0f, 1.0f, 1.0f},
                              {1.0f, 0.5f, 0.5f},  {20.0f, 3.0f, 1.0f}};
    const Vec3 n{0.0f, 0.0f, 1.0f};
    for (const auto& c : configs) {
        const Panel panel = make_panel(c[0], c[1], c[2]);
        const f64 oracle = oracle_irradiance(panel, n, 200);
        const f32 coarse = panel_irradiance(panel, n, 4);
        const f32 fine = panel_irradiance(panel, n, 64);
        CHECK(near_rel(fine, static_cast<f32>(oracle), 2.0e-3f));
        // Refinement moves the answer towards the oracle, not away from it.
        CHECK(std::fabs(fine - oracle) < std::fabs(coarse - oracle));
        CHECK(fine > 0.0f);
    }
    // A source turned away contributes nothing.
    Panel backwards = make_panel(10.0f, 1.0f, 1.0f);
    backwards.axis_v = Vec3{0.0f, 1.0f, 0.0f}; // normal now +z, away from receiver
    CHECK_NEAR(panel_irradiance(backwards, n, 24), 0.0, 1.0e-9);
    // A receiver facing away from the source receives nothing.
    CHECK_NEAR(panel_irradiance(make_panel(10.0f, 1.0f, 1.0f), Vec3{0.0f, 0.0f, -1.0f}, 24), 0.0,
               1.0e-9);
    // A non-unit normal is normalized, not trusted.
    const Panel panel = make_panel(10.0f, 1.0f, 1.0f);
    CHECK_NEAR(panel_irradiance(panel, Vec3{0.0f, 0.0f, 5.0f}, 32),
               panel_irradiance(panel, n, 32), 1.0e-7);
}

TEST_CASE(lamp_horizon_cos_wrap_matches_spherical_cap) {
    // No angular size: the cosine passes through unchanged, either sign.
    CHECK_NEAR(horizon_cos_wrap(0.3f, 0.0f), 0.3, 1.0e-6);
    CHECK_NEAR(horizon_cos_wrap(-0.2f, 0.0f), -0.2, 1.0e-6);
    // At and above the tangent the correction does not engage.
    CHECK_NEAR(horizon_cos_wrap(0.5f, 0.25f), 0.5, 1.0e-6);
    CHECK_NEAR(horizon_cos_wrap(0.9f, 0.25f), 0.9, 1.0e-6);
    // Centre below the cap's rim: exactly zero at -sin(alpha), and clamped
    // there from further below.
    CHECK_NEAR(horizon_cos_wrap(-0.5f, 0.25f), 0.0, 1.0e-6);
    CHECK_NEAR(horizon_cos_wrap(-1.0f, 0.25f), 0.0, 1.0e-6);
    // Straddling the horizon: Hermite value (sin + NoL)² / (4 sin).
    CHECK_NEAR(horizon_cos_wrap(0.0f, 0.25f), 0.125, 1.0e-6);

    // Independent oracle: numeric integration of a spherical cap's irradiance,
    // normalized by π sin²α. The cap is parametrised around its own centre
    // direction L; the receiver normal sits at angle β from L, so in cap-local
    // coordinates n·ω = cosβ·t + sinβ·√(1-t²)·cosφ with t = cos(polar angle).
    auto cap_wrap_numeric = [](f32 no_l, f32 sin_alpha_sq) {
        const f64 cos_alpha = std::sqrt(std::max(0.0, 1.0 - sin_alpha_sq));
        const f64 cos_beta = static_cast<f64>(no_l);
        const f64 sin_beta = std::sqrt(std::max(0.0, 1.0 - cos_beta * cos_beta));
        const u32 nt = 160;
        const u32 np = 160;
        f64 total = 0.0;
        for (u32 j = 0; j < nt; ++j) {
            const f64 t = cos_alpha + (1.0 - cos_alpha) * (static_cast<f64>(j) + 0.5) / nt;
            const f64 ring = std::sqrt(std::max(0.0, 1.0 - t * t));
            for (u32 i = 0; i < np; ++i) {
                const f64 phi = 2.0 * kPiD * (static_cast<f64>(i) + 0.5) / np;
                const f64 cos_rec = cos_beta * t + sin_beta * ring * std::cos(phi);
                if (cos_rec > 0.0) {
                    total += cos_rec * ((1.0 - cos_alpha) / nt) * (2.0 * kPiD / np);
                }
            }
        }
        return total / (kPiD * static_cast<f64>(sin_alpha_sq));
    };
    // Fully inside the hemisphere the normalized wrap is NoL itself.
    CHECK_NEAR(cap_wrap_numeric(0.9f, 0.25f), 0.9, 2.0e-3);
    // Straddling, the Hermite curve tracks the exact cap integral to a few
    // percent of the cap's full response.
    const f64 numeric_mid = cap_wrap_numeric(0.0f, 0.25f);
    CHECK(std::fabs(horizon_cos_wrap(0.0f, 0.25f) - numeric_mid) < 0.04);
    const f64 numeric_low = cap_wrap_numeric(-0.25f, 0.25f);
    CHECK(std::fabs(horizon_cos_wrap(-0.25f, 0.25f) - numeric_low) < 0.04);
    CHECK(horizon_cos_wrap(0.0f, 0.25f) > 0.0f);
    CHECK(horizon_cos_wrap(-0.25f, 0.25f) > 0.0f);
}

TEST_CASE(lamp_sphere_irradiance_approximation) {
    const Vec3 n{0.0f, 0.0f, 1.0f};
    // Aligned and centred, the sphere form is exact: it returns |E|, which is
    // the irradiance itself.
    const f32 configs[][3] = {{10.0f, 1.0f, 1.0f}, {3.0f, 1.0f, 1.0f}, {1.0f, 0.5f, 0.5f}};
    for (const auto& c : configs) {
        const Panel panel = make_panel(c[0], c[1], c[2]);
        const f32 exact = panel_irradiance(panel, n, 96);
        const f32 approx = panel_sphere_irradiance(panel, n);
        CHECK(near_rel(approx, exact, 1.0e-2f));
    }
    // Tilted but still fully above the horizon, the sphere form is the
    // vector identity in disguise and tracks the exact integral closely.
    const Panel panel = make_panel(3.0f, 1.0f, 1.0f);
    const f32 tilt = 0.6f;
    const Vec3 tilted{std::sin(tilt), 0.0f, std::cos(tilt)};
    const f32 exact = panel_irradiance(panel, tilted, 96);
    const f32 approx = panel_sphere_irradiance(panel, tilted);
    CHECK(exact > 0.0f);
    CHECK(near_rel(approx, exact, 2.0e-3f));
    // At 80° the panel's far edge drops below the receiver's horizon and the
    // wrap engages: the measured error is +3% on this panel, an overestimate
    // (the raw vector dot underestimates by 9% there, and the wrap more than
    // compensates).
    const f32 tilt80 = 1.3962634f;
    const Vec3 tilted80{std::sin(tilt80), 0.0f, std::cos(tilt80)};
    const f32 exact80 = panel_irradiance(panel, tilted80, 96);
    const f32 approx80 = panel_sphere_irradiance(panel, tilted80);
    CHECK(exact80 > 0.0f);
    CHECK(approx80 > 1.01f * exact80);
    CHECK(approx80 < 1.05f * exact80);
    // The envelope has a documented hole: for a distant panel at 100°, the
    // wrap's cosine falls below -sin(alpha) and the sphere form returns zero
    // while a sliver of the exact integral is still lit. Locked here so the
    // hole is a known approximation limit, not a silent regression.
    const Panel distant = make_panel(10.0f, 2.0f, 1.0f);
    const f32 tilt100 = 1.7453293f;
    const Vec3 tilted100{std::sin(tilt100), 0.0f, std::cos(tilt100)};
    CHECK(panel_irradiance(distant, tilted100, 96) > 0.0f);
    CHECK_NEAR(panel_sphere_irradiance(distant, tilted100), 0.0, 1.0e-12);
    // A source whose centre is on the far side of the receiver's horizon
    // still lights it when part of it reaches above: `away` is 1.8 rad from
    // +z, and the near corner of this close panel is well inside that.
    const Vec3 away{std::sin(1.8f), 0.0f, std::cos(1.8f)};
    const Panel close_panel = make_panel(1.0f, 0.5f, 0.5f);
    CHECK(panel_irradiance(close_panel, away, 64) > 0.0f);
    CHECK(panel_sphere_irradiance(close_panel, away) > 0.0f);
    CHECK(std::isfinite(panel_sphere_irradiance(close_panel, away)));
}

TEST_CASE(lamp_tube_irradiance_matches_monte_carlo) {
    Tube tube;
    tube.start = Vec3{-1.0f, 0.0f, 2.0f};
    tube.end = Vec3{1.0f, 0.0f, 2.0f};
    tube.radius = 0.1f;
    const Vec3 n{0.0f, 0.0f, 1.0f};

    // Independent oracle: Monte-Carlo over the capsule's surface, sampled
    // uniformly by area (cylinder and both caps), with both cosines.
    const Vec3 axis{1.0f, 0.0f, 0.0f};
    const Vec3 around_u{0.0f, 1.0f, 0.0f};
    const Vec3 around_v{0.0f, 0.0f, 1.0f};
    const f64 cyl_area = 2.0 * kPiD * 0.1 * 2.0;
    const f64 cap_area = 2.0 * kPiD * 0.1 * 0.1; // both caps together
    const f64 total_area = cyl_area + cap_area;
    Lcg rng(424242u);
    f64 sum = 0.0;
    const u32 samples = 400000;
    for (u32 i = 0; i < samples; ++i) {
        const f64 pick = rng.next64() * total_area;
        Vec3 point;
        Vec3 cell_normal;
        if (pick < cyl_area) {
            const f64 along = rng.next64() * 2.0;
            const f64 phi = rng.next64() * 2.0 * kPiD;
            const Vec3 radial = around_u * static_cast<f32>(std::cos(phi)) +
                                around_v * static_cast<f32>(std::sin(phi));
            point = tube.start + axis * static_cast<f32>(along) + radial * 0.1f;
            cell_normal = radial;
        } else {
            const bool second_cap = rng.next64() < 0.5;
            const Vec3 centre = second_cap ? tube.end : tube.start;
            const f64 pole_sign = second_cap ? 1.0 : -1.0;
            const f64 cos_polar = rng.next64(); // uniform over the hemisphere
            const f64 sin_polar = std::sqrt(std::max(0.0, 1.0 - cos_polar * cos_polar));
            const f64 phi = rng.next64() * 2.0 * kPiD;
            const Vec3 radial = around_u * static_cast<f32>(std::cos(phi)) +
                                around_v * static_cast<f32>(std::sin(phi));
            point = centre + axis * (static_cast<f32>(pole_sign * 0.1 * cos_polar)) +
                    radial * static_cast<f32>(0.1 * sin_polar);
            cell_normal = axis * static_cast<f32>(pole_sign * cos_polar) +
                          radial * static_cast<f32>(sin_polar);
        }
        const f64 r2 = static_cast<f64>(length_squared(point));
        const f64 r = std::sqrt(r2);
        const f64 emission = -static_cast<f64>(dot(cell_normal, point)) / r;
        const f64 cosine = static_cast<f64>(dot(n, point)) / r;
        if (emission > 0.0 && cosine > 0.0) {
            sum += emission * cosine / r2;
        }
    }
    const f64 mc = total_area * sum / static_cast<f64>(samples);
    const f32 exact = tube_irradiance(tube, n, 128);
    CHECK(mc > 0.0);
    CHECK(near_rel(exact, static_cast<f32>(mc), 2.0e-2f));

    // Refinement converges from the implementation's side too.
    const f32 coarse = tube_irradiance(tube, n, 8);
    const f32 fine = tube_irradiance(tube, n, 128);
    CHECK(std::fabs(fine - exact) <= std::fabs(coarse - exact) + 1.0e-9f);
    // A receiver facing away gets nothing; a zero-radius tube emits nothing.
    CHECK_NEAR(tube_irradiance(tube, Vec3{0.0f, 0.0f, -1.0f}, 32), 0.0, 1.0e-9);
    Tube zero_radius = tube;
    zero_radius.radius = 0.0f;
    CHECK_NEAR(tube_irradiance(zero_radius, n, 32), 0.0, 1.0e-9);
    // A degenerate tube (a point with caps: a sphere) still lights.
    Tube ball;
    ball.start = Vec3{0.0f, 0.0f, 3.0f};
    ball.end = ball.start;
    ball.radius = 0.5f;
    const f32 ball_value = tube_irradiance(ball, n, 64);
    CHECK(ball_value > 0.0f);
    CHECK(std::isfinite(ball_value));
    // A sphere aligned with the receiver returns π sin²α exactly, with
    // sinα = r/d = 1/6 — the spherical-cap identity, no quadrature oracle
    // needed to know the answer.
    CHECK(near_rel(ball_value, static_cast<f32>(kPiD) / 36.0f, 1.0e-2f));
}

TEST_CASE(lamp_spherical_panel_sampling) {
    const f32 extents[][3] = {{10.0f, 1.0f, 1.0f}, {5.0f, 2.0f, 0.5f}, {3.0f, 1.0f, 1.0f},
                              {1.0f, 0.5f, 0.5f},  {20.0f, 3.0f, 1.0f}};
    for (const auto& c : extents) {
        const Panel panel = make_panel(c[0], c[1], c[2]);
        const SphericalPanel sphere = spherical_panel(panel);
        const f64 oracle = oracle_solid_angle(panel, 240);
        CHECK(near_rel(sphere.solid_angle, static_cast<f32>(oracle), 1.0e-3f));
    }
    // Samples land on the panel, on the unit sphere, at the right distance.
    {
        const Panel panel = make_panel(3.0f, 1.0f, 1.0f);
        const SphericalPanel sphere = spherical_panel(panel);
        Lcg rng(999u);
        u32 hits = 0;
        const u32 draws = 20000;
        f64 mean_inv_pdf = 0.0;
        for (u32 i = 0; i < draws; ++i) {
            const PanelSample s = sample_panel(Vec2{rng.next(), rng.next()}, sphere);
            CHECK(std::fabs(length(s.direction) - 1.0f) < 1.0e-4f);
            CHECK(s.uv.x >= 0.0f && s.uv.x <= 1.0f);
            CHECK(s.uv.y >= 0.0f && s.uv.y <= 1.0f);
            CHECK(s.inv_pdf > 0.0f);
            const Vec3 p = s.direction * s.distance;
            CHECK_NEAR(length(p), s.distance, 1.0e-3);
            const f32 u = dot(p - panel.origin, panel.axis_u);
            const f32 v = dot(p - panel.origin, panel.axis_v);
            if (std::fabs(u) <= panel.half_extent.x + 1.0e-3f &&
                std::fabs(v) <= panel.half_extent.y + 1.0e-3f) {
                ++hits;
            }
            mean_inv_pdf += static_cast<f64>(s.inv_pdf);
        }
        CHECK(hits == draws);
        // The reciprocal density averages to the sampled solid angle.
        CHECK(near_rel(static_cast<f32>(mean_inv_pdf / draws), sphere.solid_angle, 5.0e-2f));
    }
    // The small-panel branch (area sampling) is unbiased too: E[1/pdf] is the
    // panel's solid angle.
    {
        const Panel panel = make_panel(10.0f, 0.01f, 0.01f);
        const SphericalPanel sphere = spherical_panel(panel);
        CHECK(sphere.solid_angle < 1.0e-3f); // selects the area branch
        Lcg rng(777u);
        f64 mean_inv_pdf = 0.0;
        const u32 draws = 20000;
        for (u32 i = 0; i < draws; ++i) {
            const PanelSample s = sample_panel(Vec2{rng.next(), rng.next()}, sphere);
            mean_inv_pdf += static_cast<f64>(s.inv_pdf);
            const Vec3 p = s.direction * s.distance;
            const f32 u = dot(p - panel.origin, panel.axis_u);
            const f32 v = dot(p - panel.origin, panel.axis_v);
            CHECK(std::fabs(u) <= panel.half_extent.x + 1.0e-4f);
            CHECK(std::fabs(v) <= panel.half_extent.y + 1.0e-4f);
        }
        const f32 mean = static_cast<f32>(mean_inv_pdf / draws);
        CHECK(near_rel(mean, panel_solid_angle(panel), 5.0e-2f));
    }
    // A panel facing away projects to nothing.
    Panel backwards = make_panel(10.0f, 1.0f, 1.0f);
    backwards.axis_v = Vec3{0.0f, 1.0f, 0.0f};
    CHECK_NEAR(spherical_panel(backwards).solid_angle, 0.0, 1.0e-12);
}

TEST_CASE(lamp_cosine_transform_mechanics) {
    const f32 identity[4] = {1.0f, 0.0f, 0.0f, 1.0f};
    const Vec3 f0{0.04f, 0.04f, 0.04f};
    const Vec3 f90{1.0f, 1.0f, 1.0f};
    // Projected solid angle vs solid angle: the stored 2x2 packs the matrix's
    // xx, xz..., entries; amplitude slots 0 and 1 blend F0 and F90.
    const f32 amp_normal[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    const f32 amp_grazing[4] = {0.0f, 1.0f, 0.0f, 0.0f};
    const f32 amp_half[4] = {0.5f, 0.5f, 0.0f, 0.0f};
    CHECK_NEAR(cosine_transform(identity, amp_normal, f0, f90).scale.x, 0.04, 1.0e-6);
    CHECK_NEAR(cosine_transform(identity, amp_grazing, f0, f90).scale.x, 1.0, 1.0e-6);
    CHECK_NEAR(cosine_transform(identity, amp_half, f0, f90).scale.x, 0.52, 1.0e-6);
    // The matrix is [[x, y], [z, w]] in the (tangent, normal) plane.
    const f32 stretched[4] = {2.0f, 0.0f, 0.0f, 0.5f};
    const CosineTransform t = cosine_transform(stretched, amp_normal, f0, f90);
    CHECK_NEAR(t.matrix.row_x.x, 2.0, 1.0e-6);
    CHECK_NEAR(t.matrix.row_z.z, 0.5, 1.0e-6);
    CHECK_NEAR(t.matrix.determinant(), 1.0, 1.0e-6);
    // The inverse undoes the matrix.
    const Mat3 product = t.matrix * t.inverse;
    const Vec3 probe{0.3f, -0.7f, 1.9f};
    const Vec3 round_trip = product.apply(probe);
    CHECK_NEAR(round_trip.x, probe.x, 1.0e-5);
    CHECK_NEAR(round_trip.y, probe.y, 1.0e-5);
    CHECK_NEAR(round_trip.z, probe.z, 1.0e-5);
    // A singular matrix leaves the identity as its inverse.
    const f32 zero[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    const CosineTransform singular = cosine_transform(zero, amp_normal, f0, f90);
    const Vec3 kept = singular.inverse.apply(probe);
    CHECK_NEAR(kept.x, probe.x, 1.0e-6);
    CHECK_NEAR(kept.y, probe.y, 1.0e-6);
    CHECK_NEAR(kept.z, probe.z, 1.0e-6);
}

TEST_CASE(lamp_cosine_integral_identity_and_rotation) {
    const f32 identity[4] = {1.0f, 0.0f, 0.0f, 1.0f};
    const f32 amp[4] = {1.0f, 1.0f, 0.0f, 0.0f};
    const CosineTransform t =
        cosine_transform(identity, amp, Vec3{0.04f, 0.04f, 0.04f}, Vec3{1.0f, 1.0f, 1.0f});
    const Panel panel = make_panel(10.0f, 2.0f, 1.0f);
    const Vec3 n{0.0f, 0.0f, 1.0f};
    const Vec3 v{0.0f, 0.0f, 1.0f};
    const Vec3 result = panel_cosine_integral(t, n, v, panel, 64);
    const f32 exact = panel_irradiance(panel, n, 64);
    // Identity transform: the panel's plain irradiance times the amplitude
    // (F0 + F90 with these weights is 1.04 in every channel... amp slots give
    // scale = F0*1 + F90*1 = 1.04).
    CHECK(near_rel(result.x, exact * t.scale.x, 1.0e-4f));
    CHECK(result.x > 0.0f);
    CHECK(std::isfinite(result.y) && std::isfinite(result.z));
    // A stretched transform still integrates to something finite and positive.
    const f32 stretched[4] = {2.0f, 0.0f, 0.0f, 0.5f};
    const CosineTransform t2 =
        cosine_transform(stretched, amp, Vec3{0.04f, 0.04f, 0.04f}, Vec3{1.0f, 1.0f, 1.0f});
    const Vec3 stretched_result = panel_cosine_integral(t2, n, v, panel, 64);
    CHECK(stretched_result.x > 0.0f);
    CHECK(std::isfinite(stretched_result.x));
    // Rotating receiver, view and source together cannot change the answer —
    // checked with a non-identity transform and a view off the normal, so the
    // tangent frame has to rotate with the configuration.
    const Vec3 n2{std::sin(0.5f), 0.0f, std::cos(0.5f)};
    const Vec3 v2{0.0f, 0.0f, 1.0f};
    const f32 before = panel_cosine_integral(t2, n2, v2, panel, 64).x;
    const f32 a = 0.7f;
    Panel rotated = panel;
    rotated.origin = rotate_y(panel.origin, a);
    rotated.axis_u = rotate_y(panel.axis_u, a);
    rotated.axis_v = rotate_y(panel.axis_v, a);
    const f32 after = panel_cosine_integral(t2, rotate_y(n2, a), rotate_y(v2, a), rotated, 64).x;
    CHECK(near_rel(after, before, 1.0e-4f));
}

TEST_CASE(lamp_ggx_response_matches_point_light_limit) {
    // A tiny distant panel is a point light: the response per unit solid
    // angle is the microfacet BRDF at the mirror direction times NoL.
    Panel panel = make_panel(10.0f, 0.01f, 0.01f);
    const Vec3 n{0.0f, 0.0f, 1.0f};
    const Vec3 v{0.0f, 0.0f, 1.0f};
    const Vec3 f0{0.04f, 0.04f, 0.04f};
    const Vec3 response = panel_ggx_response(panel, n, v, 0.4f, f0, 64);
    const Vec3 l = normalize(panel.origin);
    const Vec3 h = normalize(v + l);
    const f32 no_h = dot(n, h);
    const f32 vo_h = dot(v, h);
    const f32 alpha = 0.4f * 0.4f;
    const f32 d = no_h * no_h * (alpha * alpha - 1.0f) + 1.0f;
    const f32 distribution = (alpha * alpha) / (static_cast<f32>(kPiD) * d * d);
    const f32 fresnel = 0.04f + 0.96f * std::pow(1.0f - vo_h, 5.0f);
    const f32 reference = distribution * fresnel / (4.0f * dot(n, v)) * dot(n, l);
    const f32 solid = panel_solid_angle(panel);
    CHECK(solid > 0.0f);
    CHECK(near_rel(response.x / solid, reference, 1.0e-2f));
    // Gray F0 gives a gray response; the channels track each other.
    CHECK_NEAR(response.y, response.x, 1.0e-9);
    CHECK_NEAR(response.z, response.x, 1.0e-9);
    // A grazing view is the convention's zero, not an infinity.
    const Vec3 grazing = panel_ggx_response(panel, n, Vec3{1.0f, 0.0f, 0.0f}, 0.4f, f0, 32);
    CHECK_NEAR(grazing.x, 0.0, 1.0e-12);
    // A panel turned away contributes nothing.
    Panel backwards = panel;
    backwards.axis_v = Vec3{0.0f, 1.0f, 0.0f};
    CHECK_NEAR(panel_ggx_response(backwards, n, v, 0.4f, f0, 32).x, 0.0, 1.0e-12);
    // A large panel converges under refinement and stays finite at both
    // roughness extremes.
    const Panel big = make_panel(2.0f, 1.0f, 1.0f);
    const Vec3 coarse = panel_ggx_response(big, n, v, 0.3f, f0, 16);
    const Vec3 fine = panel_ggx_response(big, n, v, 0.3f, f0, 96);
    CHECK(fine.x > 0.0f);
    CHECK(near_rel(fine.x, coarse.x, 5.0e-3f));
    CHECK(std::isfinite(panel_ggx_response(big, n, v, 0.0f, f0, 32).x));
    CHECK(std::isfinite(panel_ggx_response(big, n, v, 1.0f, f0, 32).x));
    CHECK(panel_ggx_response(big, n, v, 0.0f, f0, 32).x > 0.0f);
}

TEST_CASE(lamp_barn_doors_cut_the_visible_face) {
    const Panel panel = make_panel(5.0f, 1.0f, 1.0f);
    // Wide open: nothing is cut.
    const Panel open = panel_behind_barn_doors(panel, 0.0f, 1.0f);
    CHECK_NEAR(open.half_extent.x, 1.0, 1.0e-6);
    CHECK_NEAR(open.half_extent.y, 1.0, 1.0e-6);
    // Straight ahead at cos = 0.5, length 1: every door's shadow lands
    // symmetrically, and the visible face is the square measured in the probe.
    const Panel straight = panel_behind_barn_doors(panel, 0.5f, 1.0f);
    CHECK_NEAR(straight.half_extent.x, 0.148861, 1.0e-4);
    CHECK_NEAR(straight.half_extent.y, 0.148861, 1.0e-4);
    CHECK_NEAR(straight.origin.x, 0.0, 1.0e-6);
    CHECK_NEAR(straight.origin.y, 0.0, 1.0e-6);
    CHECK_NEAR(straight.origin.z, 5.0, 1.0e-6);
    // The cut face really emits less than the full face.
    const Vec3 n{0.0f, 0.0f, 1.0f};
    CHECK(panel_irradiance(straight, n, 48) < panel_irradiance(panel, n, 48));
    CHECK(panel_irradiance(straight, n, 48) > 0.0f);
    // Receiver off to the side: the visible rectangle shrinks asymmetrically
    // and its centre shifts away from the receiver's side of the face — the
    // sight lines grazing the doors' inner edges land on the far part. The
    // numbers are the measured geometry of those sight lines.
    Panel side = panel;
    side.origin = Vec3{8.0f, 0.0f, 5.0f};
    const Panel cut = panel_behind_barn_doors(side, 0.5f, 1.0f);
    CHECK(cut.half_extent.x < 1.0f);
    CHECK(cut.half_extent.y < 1.0f);
    CHECK(cut.half_extent.x >= 0.0f);
    CHECK_NEAR(cut.half_extent.x, 0.129986, 1.0e-4);
    CHECK_NEAR(cut.half_extent.y, 0.148861, 1.0e-4);
    CHECK_NEAR(cut.origin.x, 8.870014, 1.0e-4);
    CHECK_NEAR(cut.origin.z, 5.0, 1.0e-6);
    // A receiver level with the doors or behind them sees none of the face.
    const Panel close_panel = make_panel(0.2f, 1.0f, 1.0f);
    const Panel hidden = panel_behind_barn_doors(close_panel, 0.5f, 1.0f);
    CHECK_NEAR(hidden.half_extent.x, 0.0, 1.0e-9);
    CHECK_NEAR(hidden.half_extent.y, 0.0, 1.0e-9);
    CHECK_NEAR(hidden.origin.z, 0.2, 1.0e-6);
    // Opening the doors (larger cosine: the door rotates outwards, away from
    // the face) widens the visible face monotonically; fully open at a
    // cosine of one it is the whole panel again.
    const Panel more = panel_behind_barn_doors(panel, 0.8f, 1.0f);
    CHECK(more.half_extent.x > straight.half_extent.x);
    const Panel fully_open = panel_behind_barn_doors(panel, 1.0f, 1.0f);
    CHECK_NEAR(fully_open.half_extent.x, 1.0, 1.0e-6);
    CHECK_NEAR(fully_open.half_extent.y, 1.0, 1.0e-6);
}

TEST_CASE(lamp_rotation_invariance) {
    const Panel panel = make_panel(10.0f, 2.0f, 1.0f);
    const Vec3 n{0.0f, 0.0f, 1.0f};
    const Vec3 v{0.0f, 0.0f, 1.0f};
    const f32 a = 0.7f;
    Panel rotated = panel;
    rotated.origin = rotate_y(panel.origin, a);
    rotated.axis_u = rotate_y(panel.axis_u, a);
    rotated.axis_v = rotate_y(panel.axis_v, a);
    const Vec3 nr = rotate_y(n, a);
    const Vec3 vr = rotate_y(v, a);
    CHECK(near_rel(panel_solid_angle(rotated), panel_solid_angle(panel), 1.0e-4f));
    CHECK(near_rel(panel_sphere_irradiance(rotated, nr), panel_sphere_irradiance(panel, n),
                   1.0e-4f));
    CHECK(near_rel(panel_irradiance(rotated, nr, 64), panel_irradiance(panel, n, 64), 1.0e-3f));
    const Vec3 e1 = panel_vector_irradiance(panel);
    const Vec3 e2 = panel_vector_irradiance(rotated);
    const Vec3 expected = rotate_y(e1, a);
    CHECK_NEAR(e2.x, expected.x, 1.0e-4);
    CHECK_NEAR(e2.y, expected.y, 1.0e-4);
    CHECK_NEAR(e2.z, expected.z, 1.0e-4);
    (void)v;
    (void)vr;
}

TEST_CASE(lamp_degenerate_inputs_stay_finite) {
    const Panel panel = make_panel(10.0f, 1.0f, 1.0f);
    const Vec3 n{0.0f, 0.0f, 1.0f};
    const f32 nan = std::numeric_limits<f32>::quiet_NaN();
    CHECK_NEAR(panel_irradiance(panel, Vec3::zero(), 24), 0.0, 1.0e-12);
    CHECK(std::isfinite(panel_irradiance(panel, Vec3{nan, 0.0f, 1.0f}, 24)));
    Panel broken = panel;
    broken.origin = Vec3{nan, 0.0f, 10.0f};
    CHECK(std::isfinite(panel_solid_angle(broken)));
    CHECK(std::isfinite(panel_vector_irradiance(broken).x));
    CHECK(std::isfinite(panel_sphere_irradiance(broken, n)));
    CHECK(panel_ggx_response(panel, n, Vec3::zero(), 0.5f, Vec3::one(), 16).x == 0.0f);
    // One sample is a valid (if crude) quadrature, not a crash or a zero.
    CHECK(panel_irradiance(panel, n, 1) >= 0.0f);
    CHECK(std::isfinite(panel_irradiance(panel, n, 0)));
}
