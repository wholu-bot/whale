#include "whale/orb/Orb.h"
#include "test_framework.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

namespace {

using namespace whale;
using namespace whale::orb;

constexpr f64 kPiD = 3.14159265358979323846;

// Oracles below are written from the definitions in double precision -- the
// lobe shape evaluated point by point and integrated over a Fibonacci sphere
// -- so a closed form is checked against quadrature, never against a copy of
// itself.

struct DVec {
    f64 x;
    f64 y;
    f64 z;
};

f64 dot_d(const DVec& first, const DVec& second) {
    return first.x * second.x + first.y * second.y + first.z * second.z;
}

const std::vector<DVec>& sphere_points() {
    static const std::vector<DVec> points = [] {
        const u32 count = 20000;
        std::vector<DVec> result;
        result.reserve(count);
        const f64 golden_angle = kPiD * (3.0 - std::sqrt(5.0));
        for (u32 i = 0; i < count; ++i) {
            const f64 z = 1.0 - (2.0 * static_cast<f64>(i) + 1.0) / static_cast<f64>(count);
            const f64 ring = std::sqrt(std::max(0.0, 1.0 - z * z));
            const f64 phi = golden_angle * static_cast<f64>(i);
            result.push_back({ring * std::cos(phi), ring * std::sin(phi), z});
        }
        return result;
    }();
    return points;
}

f64 oracle_evaluate(const Lobe& lobe, const DVec& direction) {
    const f64 cosine = static_cast<f64>(lobe.axis.x) * direction.x +
                       static_cast<f64>(lobe.axis.y) * direction.y +
                       static_cast<f64>(lobe.axis.z) * direction.z;
    return static_cast<f64>(lobe.amplitude) *
           std::exp(static_cast<f64>(lobe.sharpness) * (cosine - 1.0));
}

// The integral of a function over the sphere by Fibonacci quadrature.
template <typename F>
f64 sphere_integral(F&& integrand) {
    const std::vector<DVec>& points = sphere_points();
    f64 total = 0.0;
    for (const DVec& point : points) {
        total += integrand(point);
    }
    return total * (4.0 * kPiD / static_cast<f64>(points.size()));
}

f64 oracle_integral(const Lobe& lobe) {
    return sphere_integral([&](const DVec& point) { return oracle_evaluate(lobe, point); });
}

f64 oracle_dot(const Lobe& first, const Lobe& second) {
    return sphere_integral([&](const DVec& point) {
        return oracle_evaluate(first, point) * oracle_evaluate(second, point);
    });
}

// The integral of v * G(v) over the sphere, componentwise.
std::array<f64, 3> oracle_moment(const Lobe& lobe) {
    const std::vector<DVec>& points = sphere_points();
    std::array<f64, 3> total{0.0, 0.0, 0.0};
    for (const DVec& point : points) {
        const f64 weight = oracle_evaluate(lobe, point);
        total[0] += weight * point.x;
        total[1] += weight * point.y;
        total[2] += weight * point.z;
    }
    const f64 scale = 4.0 * kPiD / static_cast<f64>(points.size());
    return {total[0] * scale, total[1] * scale, total[2] * scale};
}

std::array<f64, 3> oracle_moment_sum(const Lobe& first, const Lobe& second) {
    const std::vector<DVec>& points = sphere_points();
    std::array<f64, 3> total{0.0, 0.0, 0.0};
    for (const DVec& point : points) {
        const f64 weight = oracle_evaluate(first, point) + oracle_evaluate(second, point);
        total[0] += weight * point.x;
        total[1] += weight * point.y;
        total[2] += weight * point.z;
    }
    const f64 scale = 4.0 * kPiD / static_cast<f64>(points.size());
    return {total[0] * scale, total[1] * scale, total[2] * scale};
}

// The integral of the lobe against the clamped cosine about `normal`.
f64 oracle_clamped_cosine_integral(const Lobe& lobe, const Vec3& normal) {
    const DVec n{normal.x, normal.y, normal.z};
    return sphere_integral([&](const DVec& point) {
        return oracle_evaluate(lobe, point) * std::max(dot_d(n, point), 0.0);
    });
}

// The spherical convolution of `lobe` with `kernel` at `direction`, by
// quadrature: the kernel turned to `direction` and integrated against the
// lobe over the whole sphere.
f64 oracle_convolution(const Lobe& lobe, const Lobe& kernel, const Vec3& direction) {
    const Lobe turned{direction, kernel.sharpness, kernel.amplitude};
    return oracle_dot(lobe, turned);
}

bool near_rel(f64 actual, f64 expected, f64 rel_tol) {
    if (!std::isfinite(actual) || !std::isfinite(expected)) {
        return false;
    }
    return std::fabs(actual - expected) <= rel_tol * std::max(std::fabs(expected), 1.0e-30);
}

f64 vec_error(const std::array<f64, 3>& first, const std::array<f64, 3>& second) {
    const f64 dx = first[0] - second[0];
    const f64 dy = first[1] - second[1];
    const f64 dz = first[2] - second[2];
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

f64 vec_length(const std::array<f64, 3>& value) {
    return std::sqrt(value[0] * value[0] + value[1] * value[1] + value[2] * value[2]);
}

Vec3 unit_vec(f32 x, f32 y, f32 z) { return normalize(Vec3{x, y, z}); }

Vec3 direction_at(f64 theta, f64 phi) {
    return Vec3{static_cast<f32>(std::sin(theta) * std::cos(phi)),
                static_cast<f32>(std::sin(theta) * std::sin(phi)), static_cast<f32>(std::cos(theta))};
}

// Right-handed rotation about +y, used to turn a whole configuration rigidly.
Vec3 rotate_y(Vec3 value, f32 angle) {
    const f32 cosine = std::cos(angle);
    const f32 sine = std::sin(angle);
    return {value.x * cosine + value.z * sine, value.y, -value.x * sine + value.z * cosine};
}

// Right-handed rotation about +z.
Vec3 rotate_z(Vec3 value, f32 angle) {
    const f32 cosine = std::cos(angle);
    const f32 sine = std::sin(angle);
    return {value.x * cosine - value.y * sine, value.x * sine + value.y * cosine, value.z};
}

Vec3 rotate_config(Vec3 value) { return rotate_z(rotate_y(value, 0.7f), -0.4f); }

} // namespace

TEST_CASE(orb_evaluate_and_integral_match_quadrature) {
    const Vec3 axis = unit_vec(1.0f, 2.0f, 3.0f);
    // Measured against the same quadrature in the probe: the closed form and
    // the sphere agree to better than 2e-6 relative across this grid, so a
    // 1e-4 tolerance leaves fifty times the measured gap for float rounding.
    const f64 sharpnesses[] = {0.1, 0.5, 0.81, 1.0, 2.0, 2.133, 5.0, 10.0, 20.0, 50.0};
    for (const f64 sharpness : sharpnesses) {
        const Lobe lobe{axis, static_cast<f32>(sharpness), 1.3f};
        CHECK(near_rel(integral(lobe), oracle_integral(lobe), 1.0e-4));
        // At the largest sharpnesses the axis's self-dot-product in float
        // falls a few ulps short of one, which the exponential reads as a
        // few parts in 1e6 -- hence 2e-5 rather than a tighter tolerance.
        CHECK_NEAR(evaluate(lobe, axis), 1.3, 2.0e-5);
        const f64 antipode = 1.3 * std::exp(-2.0 * sharpness);
        CHECK(near_rel(evaluate(lobe, axis * -1.0f), antipode, 1.0e-5));
    }
    // The uniform lobe: integral 4*pi*a exactly, and the L -> 0 limit of the
    // formula approached to within the linear term.
    const Lobe uniform{axis, 0.0f, 1.3f};
    CHECK_NEAR(integral(uniform), 4.0 * kPiD * 1.3, 1.0e-4);
    CHECK_NEAR(evaluate(uniform, Vec3{1.0f, 0.0f, 0.0f}), 1.3, 1.0e-7);
    const Lobe nearly_uniform{axis, 1.0e-4f, 1.3f};
    const f64 ratio = static_cast<f64>(integral(nearly_uniform)) / (4.0 * kPiD * 1.3);
    CHECK(std::fabs(ratio - 1.0) < 2.0e-4);
}

TEST_CASE(orb_normalized_integrates_to_one) {
    const Vec3 axis = unit_vec(-2.0f, 1.0f, 4.0f);
    const f64 sharpnesses[] = {0.0, 0.1, 0.81, 2.133, 10.0, 50.0};
    for (const f64 sharpness : sharpnesses) {
        const Lobe lobe{axis, static_cast<f32>(sharpness), 3.7f};
        const Lobe unit = normalized(lobe);
        CHECK_NEAR(unit.axis.x, axis.x, 1.0e-7);
        CHECK_NEAR(unit.axis.y, axis.y, 1.0e-7);
        CHECK_NEAR(unit.axis.z, axis.z, 1.0e-7);
        CHECK_NEAR(unit.sharpness, lobe.sharpness, 1.0e-7);
        CHECK_NEAR(integral(unit), 1.0, 1.0e-5);
        CHECK(near_rel(oracle_integral(unit), 1.0, 1.0e-4));
    }
    // The uniform lobe normalizes to the constant 1/(4*pi).
    const Lobe unit = normalized(Lobe{axis, 0.0f, 0.0f});
    CHECK_NEAR(unit.amplitude, 1.0 / (4.0 * kPiD), 1.0e-7);
}

TEST_CASE(orb_multiply_is_the_pointwise_product) {
    const Lobe pairs[][2] = {
        {Lobe{unit_vec(1.0f, 2.0f, 3.0f), 2.0f, 1.0f}, Lobe{unit_vec(-1.0f, 3.0f, 1.0f), 5.0f, 2.0f}},
        {Lobe{Vec3{0.0f, 0.0f, 1.0f}, 0.81f, 0.9f}, Lobe{direction_at(1.047, 0.3), 3.0f, 1.1f}},
        {Lobe{direction_at(0.4, 1.0), 10.0f, 1.5f}, Lobe{direction_at(2.2, 0.2), 4.0f, 0.5f}},
        {Lobe{direction_at(0.9, 2.4), 0.1f, 1.0f}, Lobe{direction_at(2.8, 1.1), 0.5f, 1.0f}},
        {Lobe{direction_at(0.3, 0.0), 50.0f, 2.0f}, Lobe{direction_at(0.9, 1.57), 20.0f, 1.0f}},
    };
    const std::vector<DVec>& points = sphere_points();
    for (const auto& pair : pairs) {
        const Lobe product = multiply(pair[0], pair[1]);
        f64 max_rel = 0.0;
        u32 index = 0;
        for (const DVec& point : points) {
            if ((++index % 37u) != 0u) {
                continue;
            }
            const Vec3 direction{static_cast<f32>(point.x), static_cast<f32>(point.y),
                                 static_cast<f32>(point.z)};
            const f64 expected = static_cast<f64>(evaluate(pair[0], direction)) *
                                 static_cast<f64>(evaluate(pair[1], direction));
            const f64 actual = evaluate(product, direction);
            CHECK(std::isfinite(actual));
            if (std::fabs(expected) > 1.0e-6) {
                max_rel = std::max(max_rel, std::fabs(actual - expected) / std::fabs(expected));
            }
        }
        // In double precision the identity is exact to 1e-14 relative; what
        // remains here is float rounding of the three evaluations.
        CHECK(max_rel < 1.0e-4);
    }
    // Equal opposing lobes multiply to a uniform lobe of a0*a1*exp(-2L).
    const Lobe down{Lobe{Vec3{0.0f, 0.0f, 1.0f}, 5.0f, 1.2f}};
    const Lobe up{Lobe{Vec3{0.0f, 0.0f, -1.0f}, 5.0f, 0.8f}};
    const Lobe product = multiply(down, up);
    CHECK_NEAR(product.sharpness, 0.0, 1.0e-12);
    CHECK(near_rel(product.amplitude, 1.2 * 0.8 * std::exp(-10.0), 1.0e-5));
    CHECK_NEAR(length(product.axis), 1.0, 1.0e-6);
    CHECK_NEAR(evaluate(product, Vec3{1.0f, 0.0f, 0.0f}), product.amplitude, 1.0e-9);
    CHECK_NEAR(evaluate(product, Vec3{0.0f, 1.0f, 0.0f}), product.amplitude, 1.0e-9);
}

TEST_CASE(orb_dot_matches_product_quadrature) {
    // Quadrature agreement measured in the probe is at worst 1e-5 relative
    // (the sharpest pair); 5e-4 leaves the measured gap fifty times over.
    const Lobe pairs[][2] = {
        {Lobe{Vec3{0.0f, 0.0f, 1.0f}, 1.0f, 1.3f}, Lobe{Vec3{0.0f, 0.0f, 1.0f}, 1.0f, 0.7f}},
        {Lobe{direction_at(0.6, 0.5), 2.0f, 1.0f}, Lobe{direction_at(1.2, 2.0), 5.0f, 2.0f}},
        {Lobe{Vec3{0.0f, 0.0f, 1.0f}, 0.81f, 0.9f}, Lobe{direction_at(1.047, 0.3), 3.0f, 1.1f}},
        {Lobe{direction_at(0.4, 1.0), 10.0f, 1.5f}, Lobe{direction_at(2.2, 0.2), 4.0f, 0.5f}},
        {Lobe{Vec3{0.0f, 0.0f, 1.0f}, 5.0f, 1.2f}, Lobe{Vec3{0.0f, 0.0f, -1.0f}, 5.0f, 1.2f}},
        {Lobe{Vec3{0.0f, 0.0f, 1.0f}, 5.0f, 1.2f}, Lobe{Vec3{0.0f, 0.0f, -1.0f}, 2.0f, 0.8f}},
        {Lobe{direction_at(0.9, 2.4), 0.1f, 1.0f}, Lobe{direction_at(2.8, 1.1), 0.5f, 1.0f}},
        {Lobe{direction_at(0.3, 0.0), 50.0f, 2.0f}, Lobe{direction_at(0.9, 1.57), 20.0f, 1.0f}},
    };
    for (const auto& pair : pairs) {
        CHECK(near_rel(dot(pair[0], pair[1]), oracle_dot(pair[0], pair[1]), 5.0e-4));
        CHECK_NEAR(dot(pair[0], pair[1]), dot(pair[1], pair[0]), 1.0e-12);
        CHECK(near_rel(dot(pair[0], pair[0]), integral(multiply(pair[0], pair[0])), 1.0e-4));
    }
    // The opposing-equal product is uniform, and its dot product is the
    // limit 4*pi*a0*a1*exp(-(L0+L1)) -- 5.48e-4 for these lobes.
    const f64 opposing = dot(pairs[4][0], pairs[4][1]);
    CHECK(near_rel(opposing, 4.0 * kPiD * 1.2 * 1.2 * std::exp(-10.0), 1.0e-4));
}

TEST_CASE(orb_add_preserves_integral_and_first_moment) {
    const Lobe pairs[][2] = {
        {Lobe{Vec3{0.0f, 0.0f, 1.0f}, 2.0f, 1.0f}, Lobe{Vec3{0.0f, 0.0f, 1.0f}, 8.0f, 0.5f}},
        {Lobe{direction_at(0.5, 0.3), 2.0f, 1.0f}, Lobe{direction_at(1.05, 1.2), 5.0f, 1.0f}},
        {Lobe{Vec3{0.0f, 0.0f, 1.0f}, 1.0f, 2.0f}, Lobe{direction_at(1.5708, 0.9), 3.0f, 1.0f}},
        {Lobe{Vec3{0.0f, 0.0f, 1.0f}, 4.0f, 1.0f}, Lobe{direction_at(2.6, 0.2), 4.0f, 1.0f}},
        {Lobe{Vec3{0.0f, 0.0f, 1.0f}, 3.0f, 1.0f}, Lobe{Vec3{0.0f, 0.0f, -1.0f}, 3.0f, 1.0f}},
        {Lobe{Vec3{0.0f, 0.0f, 1.0f}, 3.0f, 1.0f}, Lobe{Vec3{0.0f, 0.0f, -1.0f}, 6.0f, 1.0f}},
        {Lobe{direction_at(0.4, 1.0), 0.5f, 1.0f}, Lobe{direction_at(1.8, 2.2), 0.8f, 2.0f}},
        {Lobe{direction_at(0.2, 0.0), 20.0f, 1.0f}, Lobe{direction_at(0.5, 0.0), 30.0f, 1.0f}},
    };
    for (const auto& pair : pairs) {
        const Lobe sum = add(pair[0], pair[1]);
        CHECK(std::isfinite(sum.sharpness) && std::isfinite(sum.amplitude));
        // The integral is preserved by construction; quadrature confirms it.
        const f64 weight_oracle = oracle_integral(pair[0]) + oracle_integral(pair[1]);
        CHECK(near_rel(integral(sum), weight_oracle, 1.0e-4));
        // The first moment is preserved to the inversion's accuracy. The
        // worst configuration measured in the probe (same axis, unlike
        // sharpnesses) errs by 1.7 percent of the moment's length; the
        // tolerance below adds a small floor for the vanishing-moment cases.
        const std::array<f64, 3> moment_oracle = oracle_moment_sum(pair[0], pair[1]);
        const std::array<f64, 3> moment_sum = oracle_moment(sum);
        const f64 tolerance = 0.03 * vec_length(moment_oracle) + 0.002 * weight_oracle;
        CHECK(vec_error(moment_sum, moment_oracle) <= tolerance);
    }
    // Equal opposing lobes sum to the uniform lobe of their combined weight.
    const Lobe sum = add(pairs[4][0], pairs[4][1]);
    CHECK_NEAR(sum.sharpness, 0.0, 1.0e-9);
    CHECK(near_rel(integral(sum), 2.0 * integral(pairs[4][0]), 1.0e-5));
}

TEST_CASE(orb_from_moment_recovers_integral_and_moment) {
    const Vec3 axis = unit_vec(1.0f, -2.0f, 2.0f);
    // The probe's round trip -- sharpness to analytic moment and back --
    // recovers the sharpness to within 4.9 percent (worst at sharpness 5);
    // the recovered moment follows to about 2 percent. Tolerances sit just
    // outside those measured errors.
    const f64 sharpnesses[] = {0.1, 0.5, 0.81, 1.5, 2.133, 5.0, 10.0, 20.0, 50.0};
    for (const f64 sharpness : sharpnesses) {
        const Lobe original{axis, static_cast<f32>(sharpness), 1.7f};
        const f64 factor = 1.0 / std::tanh(sharpness) - 1.0 / sharpness;
        const Vec3 moment{static_cast<f32>(axis.x * factor), static_cast<f32>(axis.y * factor),
                          static_cast<f32>(axis.z * factor)};
        const f64 value = oracle_integral(original);
        const Lobe recovered = from_moment(moment, static_cast<f32>(value));
        CHECK(near_rel(recovered.sharpness, sharpness, 0.06));
        CHECK(near_rel(integral(recovered), value, 1.0e-4));
        CHECK_NEAR(dot(recovered.axis, axis), 1.0, 1.0e-5);
        const std::array<f64, 3> wanted{static_cast<f64>(moment.x) * value,
                                        static_cast<f64>(moment.y) * value,
                                        static_cast<f64>(moment.z) * value};
        const f64 tolerance = 0.03 * vec_length(wanted) + 0.002 * value;
        CHECK(vec_error(oracle_moment(recovered), wanted) <= tolerance);
    }
    // A zero moment is the uniform lobe of the given integral.
    const Lobe uniform = from_moment(Vec3::zero(), 3.0f);
    CHECK_NEAR(uniform.sharpness, 0.0, 1.0e-12);
    CHECK_NEAR(uniform.amplitude, 3.0 / (4.0 * kPiD), 1.0e-7);
    CHECK_NEAR(integral(uniform), 3.0, 1.0e-5);
    // Zero value is the zero lobe, whatever the moment.
    const Lobe zero = from_moment(unit_vec(1.0f, 1.0f, 0.0f) * 0.5f, 0.0f);
    CHECK_NEAR(integral(zero), 0.0, 1.0e-12);
    CHECK_NEAR(zero.amplitude, 0.0, 1.0e-12);
    // A moment longer than unit is clamped to the spike limit; it still
    // carries exactly its integral and stays finite.
    const Lobe spike = from_moment(axis * 1.5f, 2.0f);
    CHECK(std::isfinite(spike.sharpness) && spike.sharpness > 1000.0f);
    CHECK(near_rel(integral(spike), 2.0, 1.0e-4));
}

TEST_CASE(orb_convolve_matches_discrete_spherical_convolution) {
    // Sharp-lobe configurations. Measured against the discrete convolution
    // in the probe, the fit is exact at the peak and within about 0.018
    // absolute (5 percent relative where the value is appreciable) out to a
    // right angle; the integral lands within about 2 percent of the product
    // of the integrals.
    struct Config {
        Lobe lobe;
        Lobe kernel;
    };
    const Config configs[] = {
        {Lobe{unit_vec(0.0f, 0.0f, 1.0f), 5.0f, 1.0f}, Lobe{unit_vec(1.0f, 0.0f, 0.0f), 5.0f, 1.0f}},
        {Lobe{unit_vec(0.0f, 0.0f, 1.0f), 10.0f, 1.5f}, Lobe{unit_vec(0.0f, 1.0f, 0.0f), 3.0f, 0.7f}},
        {Lobe{unit_vec(0.0f, 0.0f, 1.0f), 2.133f, 1.17f}, Lobe{unit_vec(0.0f, 0.0f, -1.0f), 8.0f, 1.0f}},
    };
    const f64 angles[] = {0.0, 0.3, 0.8, 1.5};
    for (const Config& config : configs) {
        const Lobe blurred = convolve(config.lobe, config.kernel);
        CHECK_NEAR(dot(blurred.axis, config.lobe.axis), 1.0, 1.0e-7);
        for (const f64 angle : angles) {
            const Vec3 direction = direction_at(angle, 0.7);
            const f64 discrete = oracle_convolution(config.lobe, config.kernel, direction);
            const f64 fitted = evaluate(blurred, direction);
            CHECK(std::fabs(fitted - discrete) <= 0.025);
            if (angle == 0.0) {
                CHECK(near_rel(fitted, discrete, 2.0e-3));
            }
        }
        const f64 product = static_cast<f64>(integral(config.lobe)) * integral(config.kernel);
        CHECK(near_rel(integral(blurred), product, 0.04));
    }
    // Only the kernel's sharpness and amplitude enter: turning the kernel
    // changes nothing.
    const Lobe first = convolve(configs[0].lobe, Lobe{unit_vec(1.0f, 0.0f, 0.0f), 5.0f, 1.0f});
    const Lobe second = convolve(configs[0].lobe, Lobe{unit_vec(0.0f, 0.0f, -1.0f), 5.0f, 1.0f});
    CHECK_NEAR(first.sharpness, second.sharpness, 1.0e-12);
    CHECK_NEAR(first.amplitude, second.amplitude, 1.0e-12);
    // The documented drift for broad lobes: at sharpness 2 the discrete
    // convolution and the fit part by up to about 0.11 absolute.
    const Lobe broad{Lobe{Vec3{0.0f, 0.0f, 1.0f}, 2.0f, 1.0f}};
    const Lobe broad_kernel{Lobe{Vec3{1.0f, 0.0f, 0.0f}, 2.0f, 1.0f}};
    const Vec3 sideways = direction_at(1.5, 0.7);
    const f64 discrete = oracle_convolution(broad, broad_kernel, sideways);
    CHECK(std::fabs(evaluate(convolve(broad, broad_kernel), sideways) - discrete) <= 0.15);
}

TEST_CASE(orb_dot_cosine_lobe_matches_clamped_cosine_integral) {
    const Vec3 axis{0.0f, 0.0f, 1.0f};
    // Measured in the probe against the clamped-cosine integral: at most
    // 0.016 absolute error for sharpness 2.133 and above, 0.012 across the
    // sampled angles at sharpness 1.5. The tolerance sits just outside.
    const f64 sharpnesses[] = {1.5, 2.133, 5.0, 10.0, 20.0, 50.0};
    const f64 angles[] = {0.0, 0.3, 0.7, 1.0, 1.3, 1.5708, 2.0, 2.6, kPiD};
    for (const f64 sharpness : sharpnesses) {
        const Lobe unit = normalized(Lobe{axis, static_cast<f32>(sharpness), 4.25f});
        for (const f64 angle : angles) {
            const Vec3 normal = direction_at(angle, 0.4);
            const f64 oracle = oracle_clamped_cosine_integral(unit, normal);
            CHECK(std::fabs(dot_cosine_lobe(unit, normal) - oracle) <= 0.025);
        }
    }
    // The documented edge of the fit: a lobe as broad as the hemisphere fit
    // (sharpness 0.81) already drifts by about 0.11, and the fully uniform
    // normalized lobe answers a quarter from either route.
    const Lobe broad = normalized(Lobe{axis, 0.81f, 1.0f});
    f64 worst = 0.0;
    for (const f64 angle : angles) {
        const Vec3 normal = direction_at(angle, 0.4);
        worst = std::max(worst, std::fabs(dot_cosine_lobe(broad, normal) -
                                          oracle_clamped_cosine_integral(broad, normal)));
    }
    CHECK(worst <= 0.13);
    const Lobe uniform = normalized(Lobe{axis, 0.0f, 9.0f});
    CHECK_NEAR(dot_cosine_lobe(uniform, Vec3{1.0f, 0.0f, 0.0f}), 0.25, 1.0e-7);
    CHECK_NEAR(dot_cosine_lobe(uniform, axis), 0.25, 1.0e-7);
}

TEST_CASE(orb_clamped_cosine_and_hemisphere_lobes) {
    const Vec3 near_axis = unit_vec(0.0f, 0.0f, 5.0f);
    const Lobe cosine = clamped_cosine_lobe(near_axis);
    CHECK_NEAR(cosine.axis.z, 1.0, 1.0e-7);
    CHECK_NEAR(length(cosine.axis), 1.0, 1.0e-6);
    // The fit's integral: quadrature and the closed form agree, and both sit
    // about 8 percent above pi (measured 3.398) -- locked as a range so the
    // excess is a documented property of the fit, not a surprise.
    CHECK(near_rel(integral(cosine), oracle_integral(cosine), 1.0e-4));
    CHECK(integral(cosine) > 3.35f && integral(cosine) < 3.45f);
    CHECK(integral(cosine) > static_cast<f32>(kPiD) * 1.05f);
    // Pointwise against the clamped cosine itself: the probe's worst miss
    // over the cosine grid is 0.17, at the peak.
    f64 worst = 0.0;
    for (u32 i = 0; i <= 200u; ++i) {
        const f64 mu = -1.0 + 2.0 * static_cast<f64>(i) / 200.0;
        const Vec3 direction{static_cast<f32>(std::sqrt(std::max(0.0, 1.0 - mu * mu))), 0.0f,
                             static_cast<f32>(mu)};
        worst = std::max(worst, std::fabs(evaluate(cosine, direction) - std::max(mu, 0.0)));
    }
    CHECK(worst <= 0.20);

    const Lobe hemisphere = hemisphere_lobe(unit_vec(1.0f, 1.0f, 1.0f));
    CHECK_NEAR(length(hemisphere.axis), 1.0, 1.0e-6);
    // By construction the hemisphere lobe integrates to exactly 2*pi.
    CHECK_NEAR(integral(hemisphere), 2.0 * kPiD, 1.0e-5);
    CHECK(near_rel(oracle_integral(hemisphere), 2.0 * kPiD, 1.0e-4));
    // And it falls monotonically from its axis to the antipode.
    f64 previous = std::numeric_limits<f64>::infinity();
    for (const f64 mu : {1.0, 0.5, 0.0, -0.5, -1.0}) {
        // The direction at cosine `mu` to the lobe's own axis.
        const Vec3 along = hemisphere.axis * static_cast<f32>(mu) +
                           normalize(cross(hemisphere.axis, Vec3{0.0f, 1.0f, 0.0f})) *
                               static_cast<f32>(std::sqrt(std::max(0.0, 1.0 - mu * mu)));
        const f64 value = evaluate(hemisphere, along);
        CHECK(value < previous);
        previous = value;
    }
}

TEST_CASE(orb_bent_normal_ao_anchor_and_sweep) {
    const Vec3 normal{0.0f, 0.0f, 1.0f};
    const Lobe open = bent_normal_ao_lobe(normal, 1.0f);
    CHECK_NEAR(open.axis.z, 1.0, 1.0e-7);
    CHECK_NEAR(open.sharpness, 0.75, 1.0e-6);
    // The anchor, measured: at full occlusion the fitted sharpness is 0.75
    // (the hemisphere lobe's is 0.81) while the amplitude stays at the
    // hemisphere amplitude, so the integral is 6.572 -- 4.6 percent above
    // 2*pi. Locked here as the measured range, with quadrature agreeing.
    CHECK(near_rel(integral(open), oracle_integral(open), 1.0e-4));
    CHECK(integral(open) > static_cast<f32>(2.0 * kPiD) * 1.03f);
    CHECK(integral(open) < static_cast<f32>(2.0 * kPiD) * 1.06f);
    CHECK_NEAR(integral(open), 6.57238, 1.0e-3);
    // As the occlusion drops the cone narrows and the integral falls
    // monotonically; the amplitude does not move.
    f32 previous_integral = integral(open);
    for (const f32 occlusion : {0.9f, 0.75f, 0.5f, 0.25f, 0.1f}) {
        const Lobe lobe = bent_normal_ao_lobe(normal, occlusion);
        CHECK(std::isfinite(lobe.sharpness) && std::isfinite(lobe.amplitude));
        CHECK_NEAR(lobe.amplitude, open.amplitude, 1.0e-9);
        CHECK(lobe.sharpness > open.sharpness);
        CHECK(integral(lobe) < previous_integral);
        CHECK(integral(lobe) > 0.0f);
        previous_integral = integral(lobe);
    }
    // A bent normal need not arrive unit length.
    const Lobe scaled = bent_normal_ao_lobe(Vec3{0.0f, 0.0f, 4.0f}, 0.5f);
    CHECK_NEAR(scaled.axis.z, 1.0, 1.0e-7);
    CHECK_NEAR(scaled.sharpness, bent_normal_ao_lobe(normal, 0.5f).sharpness, 1.0e-6);
    // Occlusions outside [0, 1] clamp: above one is full, at or below zero
    // the zero lobe.
    CHECK_NEAR(bent_normal_ao_lobe(normal, 2.0f).sharpness, open.sharpness, 1.0e-9);
    CHECK_NEAR(integral(bent_normal_ao_lobe(normal, 0.0f)), 0.0, 1.0e-12);
    CHECK_NEAR(integral(bent_normal_ao_lobe(normal, -1.0f)), 0.0, 1.0e-12);
}

TEST_CASE(orb_cone_angle_and_rotation_invariance) {
    CHECK_NEAR(cone_angle(Lobe{Vec3{0.0f, 0.0f, 1.0f}, 2.0f, 1.0f}), 1.0, 1.0e-6);
    CHECK_NEAR(cone_angle(Lobe{Vec3{0.0f, 0.0f, 1.0f}, 50.0f, 1.0f}), 0.2, 1.0e-6);
    CHECK_NEAR(cone_angle(Lobe{Vec3{0.0f, 0.0f, 1.0f}, 0.81f, 1.0f}), std::sqrt(2.0 / 0.81), 1.0e-5);
    CHECK_NEAR(cone_angle(Lobe{Vec3{0.0f, 0.0f, 1.0f}, 0.0f, 1.0f}), kPiD, 1.0e-6);
    // sqrt(2/L) would exceed pi for a lobe this broad; the cone saturates.
    CHECK_NEAR(cone_angle(Lobe{Vec3{0.0f, 0.0f, 1.0f}, 0.1f, 1.0f}), kPiD, 1.0e-6);

    // Rotating every axis and direction together cannot change an answer.
    const Lobe first{unit_vec(1.0f, 2.0f, 3.0f), 6.0f, 1.4f};
    const Lobe second{unit_vec(-2.0f, 1.0f, 0.5f), 3.0f, 0.9f};
    const Vec3 direction = unit_vec(0.3f, -0.7f, 1.9f);
    const Lobe first_rotated{rotate_config(first.axis), first.sharpness, first.amplitude};
    const Lobe second_rotated{rotate_config(second.axis), second.sharpness, second.amplitude};
    CHECK(near_rel(dot(first_rotated, second_rotated), dot(first, second), 1.0e-4));
    CHECK(near_rel(evaluate(first_rotated, rotate_config(direction)), evaluate(first, direction),
                   1.0e-4));
    const Lobe sum = add(first, second);
    const Lobe sum_rotated = add(first_rotated, second_rotated);
    CHECK(near_rel(integral(sum_rotated), integral(sum), 1.0e-5));
    CHECK_NEAR(dot(sum_rotated.axis, rotate_config(sum.axis)), 1.0, 1.0e-4);
    const Lobe blurred = convolve(first, second);
    const Lobe blurred_rotated = convolve(first_rotated, second_rotated);
    CHECK_NEAR(dot(blurred_rotated.axis, rotate_config(blurred.axis)), 1.0, 1.0e-6);
    CHECK_NEAR(blurred_rotated.sharpness, blurred.sharpness, 1.0e-9);
    CHECK_NEAR(blurred_rotated.amplitude, blurred.amplitude, 1.0e-9);
}

TEST_CASE(orb_degenerate_inputs_stay_finite) {
    const f32 nan = std::numeric_limits<f32>::quiet_NaN();
    const Vec3 axis{0.0f, 0.0f, 1.0f};

    const Lobe zero{};
    CHECK_NEAR(evaluate(zero, axis), 0.0, 1.0e-12);
    CHECK_NEAR(integral(zero), 0.0, 1.0e-12);
    CHECK_NEAR(integral(normalized(zero)), 1.0, 1.0e-6);
    CHECK_NEAR(integral(add(zero, zero)), 0.0, 1.0e-12);
    CHECK_NEAR(dot(zero, zero), 0.0, 1.0e-12);

    const Lobe broken{Vec3{nan, 0.0f, 1.0f}, nan, nan};
    CHECK(std::isfinite(evaluate(broken, axis)));
    CHECK(std::isfinite(integral(broken)));
    CHECK(std::isfinite(normalized(broken).amplitude));
    CHECK(std::isfinite(dot(broken, broken)));
    CHECK(std::isfinite(add(broken, broken).amplitude));
    CHECK(std::isfinite(dot_cosine_lobe(broken, axis)));
    CHECK(std::isfinite(cone_angle(broken)));

    // A zero direction to build a lobe around falls back to +z.
    const Lobe cosine = clamped_cosine_lobe(Vec3::zero());
    CHECK_NEAR(cosine.axis.z, 1.0, 1.0e-9);
    CHECK_NEAR(evaluate(cosine, axis), cosine.amplitude, 1.0e-9);
    CHECK(std::isfinite(integral(from_moment(Vec3{nan, 0.0f, 0.0f}, 2.0f))));
    CHECK_NEAR(integral(bent_normal_ao_lobe(axis, nan)), 0.0, 1.0e-12);

    // An extremely sharp lobe: nothing at the antipode, its own height on
    // axis, and a positive (if minute) integral.
    const Lobe spike{axis, 1.0e30f, 1.0f};
    CHECK_NEAR(evaluate(spike, axis), 1.0, 1.0e-9);
    CHECK_NEAR(evaluate(spike, axis * -1.0f), 0.0, 1.0e-12);
    CHECK(integral(spike) > 0.0f && integral(spike) < 1.0e-20f);
    // The broad-lobe end of the cosine fit stays finite even where the fit
    // itself has left its domain.
    CHECK(std::isfinite(dot_cosine_lobe(normalized(Lobe{axis, 0.1f, 1.0f}), axis)));
}
