#include "whale/math/Math.h"
#include "whale/math/Mat4.h"
#include "whale/math/Quat.h" // complete Mat4 for the normmat bodies below
#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>

// ==== Bigint.cpp (merged into Math) ====

namespace whale::bigint {

template class BigInt<64, true>;
template class BigInt<128, true>;
template class BigInt<128, false>;
template class BigInt<256, true>;

} // namespace whale::bigint

// ==== Int128.cpp (merged into Math) ====

namespace whale::int128 {
namespace {

// Exercise the common shapes in this TU so the header is also
// compiled standalone.
[[maybe_unused]] const bool kInt128Instantiated = [] {
    const UInt128 value = UInt128{1ull << 63, 5} + UInt128{7};
    return value.hi() == (1ull << 63) && value.lo() == 12;
}();

} // namespace
} // namespace whale::int128

// ==== Guarded.cpp (merged into Math) ====


namespace whale::guarded {
namespace {

// Instantiate the common shapes in this TU so the header is also
// exercised standalone.
[[maybe_unused]] const bool kGuardedInstantiated = [] {
    const GuardedInt64 bytes = GuardedInt64{1920} * GuardedInt64{1080} * 4;
    return bytes.is_valid() && bytes.get(0) == 8294400;
}();

} // namespace
} // namespace whale::guarded

// ==== Half.cpp (merged into Math) ====


namespace whale::half {
namespace {

// Round (mantissa >> shift) to nearest even, as an integer quotient.
u32 round_shift_even(u32 mantissa, int shift) {
    if (shift <= 0) {
        return mantissa << -shift;
    }
    if (shift >= 25) {
        return 0; // mantissa is 24-bit: strictly below half a quantum
    }
    u32 quotient = mantissa >> shift;
    const u32 remainder = mantissa & ((1u << shift) - 1u);
    const u32 halfway = 1u << (shift - 1);
    if (remainder > halfway || (remainder == halfway && (quotient & 1u) != 0)) {
        ++quotient;
    }
    return quotient;
}

} // namespace

u16 float_to_half_bits(f32 value) {
    const u32 bits = std::bit_cast<u32>(value);
    const u32 sign = (bits >> 16) & 0x8000u;
    const u32 exponent = (bits >> 23) & 0xFFu;
    const u32 mantissa = bits & 0x7FFFFFu;

    if (exponent == 0xFFu) {
        if (mantissa == 0) {
            return static_cast<u16>(sign | 0x7C00u); // infinity
        }
        // NaN: keep sign, exponent all-ones, quiet bit set, top payload.
        return static_cast<u16>(sign | 0x7C00u | 0x0200u | ((mantissa >> 13) & 0x1FFu));
    }
    if (exponent == 0) {
        return static_cast<u16>(sign); // float subnormals underflow to half zero
    }

    const int e = static_cast<int>(exponent) - 127;
    const u32 full_mantissa = mantissa | 0x800000u;

    // Overflow threshold: the RTNE tie above the largest finite half
    // (65504) is 65520, which rounds to infinity (the even choice).
    if (std::abs(value) >= 65520.0f) {
        return static_cast<u16>(sign | 0x7C00u);
    }
    if (e >= -14) {
        // full_mantissa includes the implicit bit at position 23, so the
        // rounded quotient occupies bits [10..0]: bit 10 is the implicit
        // bit, the low 10 are the stored mantissa. A quotient of 2048
        // carries into the exponent.
        u32 q = round_shift_even(full_mantissa, 13); // [1024, 2048]
        int exp_field = e + 15;
        if (q >= 0x800u) {
            q = 0;
            ++exp_field;
            if (exp_field >= 31) {
                return static_cast<u16>(sign | 0x7C00u);
            }
        } else {
            q &= 0x3FFu;
        }
        return static_cast<u16>(sign | (static_cast<u32>(exp_field) << 10) | q);
    }
    // Subnormal half: quantum is 2^-24, value = full_mantissa * 2^(e-23).
    const int shift = -(e + 1);
    const u32 q = round_shift_even(full_mantissa, shift);
    return static_cast<u16>(sign | q);
}

f32 half_to_float_bits(u16 bits) {
    const u32 sign = (static_cast<u32>(bits) & 0x8000u) << 16;
    const u32 exponent = (bits >> 10) & 0x1Fu;
    const u32 mantissa = bits & 0x3FFu;
    u32 result = 0;
    if (exponent == 0) {
        if (mantissa == 0) {
            result = sign;
        } else {
            // Subnormal: value = mantissa * 2^-24, exact in f32.
            const f32 magnitude = std::ldexp(static_cast<f32>(mantissa), -24);
            return sign != 0 ? -magnitude : magnitude;
        }
    } else if (exponent == 31) {
        result = sign | 0x7F800000u | (mantissa << 13);
    } else {
        result = sign | ((exponent + 112u) << 23) | (mantissa << 13);
    }
    return std::bit_cast<f32>(result);
}

Half Half::from_float(f32 value) { return Half{float_to_half_bits(value)}; }

Half clamp_finite(Half value) {
    const u16 magnitude = static_cast<u16>(value.bits & 0x7FFFu);
    if (magnitude >= kInfinity) {
        if (magnitude == kInfinity) {
            return Half{static_cast<u16>((value.bits & 0x8000u) | kMaxFinite)};
        }
        return Half{0}; // NaN
    }
    return value;
}

Half clamp_nonnegative_finite(Half value) {
    if ((value.bits & 0x8000u) != 0) {
        return Half{0};
    }
    return clamp_finite(value);
}

} // namespace whale::half

// ==== Halfvec.cpp (merged into Math) ====

namespace whale::halfvec {

HalfVec2 HalfVec2::from_vec2(const Vec2& value) {
    return HalfVec2{half::Half::from_float(value.x), half::Half::from_float(value.y)};
}

HalfVec2 HalfVec2::from_bits(u32 packed) {
    return HalfVec2{half::Half{static_cast<u16>(packed & 0xFFFFu)},
                    half::Half{static_cast<u16>((packed >> 16u) & 0xFFFFu)}};
}

Vec2 HalfVec2::to_vec2() const { return Vec2{x.to_float(), y.to_float()}; }

u32 HalfVec2::to_bits() const {
    return static_cast<u32>(x.bits) | (static_cast<u32>(y.bits) << 16u);
}

HalfVec2 HalfVec2::clamped_finite() const {
    return HalfVec2{half::clamp_finite(x), half::clamp_finite(y)};
}

HalfColor HalfColor::from_lincolor(const lincol::LinColor& color) {
    return HalfColor{half::Half::from_float(color.r), half::Half::from_float(color.g),
                     half::Half::from_float(color.b), half::Half::from_float(color.a)};
}

HalfColor HalfColor::from_bits(u64 packed) {
    return HalfColor{half::Half{static_cast<u16>(packed & 0xFFFFull)},
                     half::Half{static_cast<u16>((packed >> 16u) & 0xFFFFull)},
                     half::Half{static_cast<u16>((packed >> 32u) & 0xFFFFull)},
                     half::Half{static_cast<u16>((packed >> 48u) & 0xFFFFull)}};
}

lincol::LinColor HalfColor::to_lincolor() const {
    return lincol::LinColor{r.to_float(), g.to_float(), b.to_float(), a.to_float()};
}

u64 HalfColor::to_bits() const {
    return static_cast<u64>(r.bits) | (static_cast<u64>(g.bits) << 16u) |
           (static_cast<u64>(b.bits) << 32u) | (static_cast<u64>(a.bits) << 48u);
}

HalfColor HalfColor::clamped_finite() const {
    return HalfColor{half::clamp_finite(r), half::clamp_finite(g), half::clamp_finite(b),
                     half::clamp_finite(a)};
}

} // namespace whale::halfvec

// ==== Floatpacker.cpp (merged into Math) ====

namespace whale::floatpacker {
namespace {

// Exercise the common shapes in this TU so the header is also
// compiled standalone.
[[maybe_unused]] const bool kFloatpackerInstantiated = [] {
    constexpr FloatPacker<5, 10, true> packer{};
    return packer.decode(packer.encode(1.0f)) == 1.0f;
}();

} // namespace
} // namespace whale::floatpacker

// ==== Polyroots.cpp (merged into Math) ====


namespace whale::polyroots {

f64 evaluate(std::span<const f64> coeffs, f64 x) {
    f64 value = 0.0;
    for (std::size_t i = coeffs.size(); i-- > 0;) {
        value = value * x + coeffs[i];
    }
    return value;
}

std::vector<f64> derivative_coefficients(std::span<const f64> coeffs) {
    if (coeffs.size() < 2) {
        return {};
    }
    std::vector<f64> result;
    result.reserve(coeffs.size() - 1);
    for (std::size_t i = 1; i < coeffs.size(); ++i) {
        result.push_back(static_cast<f64>(i) * coeffs[i]);
    }
    return result;
}

namespace {

bool all_finite(std::span<const f64> values) {
    for (const f64 value : values) {
        if (!std::isfinite(value)) {
            return false;
        }
    }
    return true;
}

// Effective degree after trimming exact-zero leading coefficients.
std::size_t effective_degree(std::span<const f64> coeffs) {
    std::size_t size = coeffs.size();
    while (size > 0 && coeffs[size - 1] == 0.0) {
        --size;
    }
    return size == 0 ? 0 : size - 1;
}

// Newton/bisection hybrid on a sign-changing bracket [begin, end]
// with f(begin) sharing begin_sign. Mirrors the engine's search:
// shrink the bracket by sign each probe, take the Newton step
// when it lands strictly inside the bracket, else bisect.
f64 solve_bracketed(std::span<const f64> coeffs, std::span<const f64> deriv_coeffs, f64 begin,
                    f64 end, f64 begin_sign, f64 tolerance, int max_iterations) {
    f64 bracket_begin = begin;
    f64 bracket_end = end;
    f64 param = 0.5 * (bracket_begin + bracket_end);
    int iterations = max_iterations;
    f64 step_size = 0.0;
    do {
        const f64 param_value = evaluate(coeffs, param);
        if (param_value * begin_sign > 0.0) {
            bracket_begin = param;
        } else {
            bracket_end = param;
        }
        const f64 deriv_value = evaluate(deriv_coeffs, param);
        f64 next_param = 0.5 * (bracket_begin + bracket_end);
        if (deriv_value != 0.0) {
            const f64 newton_param = param - param_value / deriv_value;
            if (newton_param > bracket_begin && newton_param < bracket_end) {
                next_param = newton_param;
            }
        }
        step_size = std::abs(next_param - param);
        param = next_param;
    } while (step_size > tolerance && --iterations > 0);
    return param;
}

// Recursive isolation: derivative roots partition the interval
// into monotonic segments, each contributing at most one root.
std::vector<f64> solve_recursive(std::span<const f64> coeffs, f64 range_start, f64 range_end,
                                 f64 tolerance, int max_iterations, f64 near_root_tolerance) {
    const std::size_t degree = effective_degree(coeffs);
    if (degree == 0) {
        return {};
    }
    if (degree == 1) {
        const f64 root = -coeffs[0] / coeffs[1];
        if (root > range_start && root < range_end) {
            return {root};
        }
        return {};
    }

    const std::vector<f64> deriv = derivative_coefficients(coeffs);
    const std::vector<f64> critical = solve_recursive(deriv, range_start, range_end, tolerance,
                                                      max_iterations, near_root_tolerance);

    std::vector<f64> roots;
    f64 segment_begin = range_start;
    f64 segment_begin_value = evaluate(coeffs, segment_begin);
    for (std::size_t idx = 0; idx <= critical.size(); ++idx) {
        const f64 segment_end = idx < critical.size() ? critical[idx] : range_end;
        const f64 segment_end_value = evaluate(coeffs, segment_end);
        const bool interior_boundary = idx > 0;
        if (segment_begin_value * segment_end_value < 0.0) {
            const f64 begin_sign = segment_begin_value > 0.0 ? 1.0 : -1.0;
            roots.push_back(solve_bracketed(coeffs, deriv, segment_begin, segment_end,
                                            begin_sign, tolerance, max_iterations));
        } else if (interior_boundary &&
                   std::abs(segment_begin_value) <= near_root_tolerance) {
            // Grazing/touching root at a critical point. The fabs
            // is the documented Whale fix of the engine's signed
            // comparison, which accepts any negative value.
            roots.push_back(segment_begin);
        }
        segment_begin = segment_end;
        segment_begin_value = segment_end_value;
    }
    std::sort(roots.begin(), roots.end());
    return roots;
}

} // namespace

std::vector<f64> find_roots(std::span<const f64> coeffs, f64 range_start, f64 range_end,
                            f64 tolerance, int max_iterations, f64 near_root_tolerance) {
    if (coeffs.size() < 2 || !(range_start < range_end) || !std::isfinite(range_start) ||
        !std::isfinite(range_end) || tolerance < 0.0 || !all_finite(coeffs)) {
        return {};
    }
    std::vector<f64> trimmed{coeffs.begin(), coeffs.end()};
    const std::size_t degree = effective_degree(trimmed);
    if (degree == 0) {
        return {};
    }
    trimmed.resize(degree + 1);
    if (max_iterations < 1) {
        max_iterations = 1;
    }
    if (near_root_tolerance < 0.0) {
        near_root_tolerance = 0.0;
    }
    return solve_recursive(trimmed, range_start, range_end, tolerance, max_iterations,
                           near_root_tolerance);
}

} // namespace whale::polyroots

// ==== Interpcurve.cpp (merged into Math) ====



namespace whale::interpcurve {
namespace {

constexpr f64 kKindSmallTime = 1e-4;

// UE ClampFloatTangent, in f64 (see the header note): zero at a
// crest, height-alpha threshold clamping on a slope.
f64 clamp_float_tangent(f64 prev_point_val, f64 prev_time, f64 cur_point_val, f64 cur_time,
                        f64 next_point_val, f64 next_time) noexcept {
    const f64 prev_to_next_time = std::max(kKindSmallTime, next_time - prev_time);
    const f64 prev_to_cur_time = std::max(kKindSmallTime, cur_time - prev_time);
    const f64 cur_to_next_time = std::max(kKindSmallTime, next_time - cur_time);

    const f64 prev_to_next_height = next_point_val - prev_point_val;
    const f64 prev_to_cur_height = cur_point_val - prev_point_val;
    const f64 cur_to_next_height = next_point_val - cur_point_val;

    const bool crest = (prev_to_cur_height >= 0.0 && cur_to_next_height <= 0.0) ||
                       (prev_to_cur_height <= 0.0 && cur_to_next_height >= 0.0);
    if (crest) {
        return 0.0;
    }

    const f64 cur_to_next_tangent = cur_to_next_height / cur_to_next_time;
    const f64 prev_to_cur_tangent = prev_to_cur_height / prev_to_cur_time;
    const f64 prev_to_next_tangent = prev_to_next_height / prev_to_next_time;

    f64 clamped = prev_to_next_tangent;
    const f64 height_alpha = prev_to_cur_height / prev_to_next_height;
    constexpr f64 kThreshold = 0.333;
    if (prev_to_next_height > 0.0) {
        if (height_alpha < kThreshold) {
            const f64 clamp_alpha = 1.0 - height_alpha / kThreshold;
            const f64 lower = prev_to_next_tangent +
                              (prev_to_cur_tangent - prev_to_next_tangent) * clamp_alpha;
            clamped = std::min(clamped, lower);
        }
        if (height_alpha > 1.0 - kThreshold) {
            const f64 clamp_alpha = (height_alpha - (1.0 - kThreshold)) / kThreshold;
            const f64 upper = prev_to_next_tangent +
                              (cur_to_next_tangent - prev_to_next_tangent) * clamp_alpha;
            clamped = std::min(clamped, upper);
        }
    } else {
        if (height_alpha < kThreshold) {
            const f64 clamp_alpha = 1.0 - height_alpha / kThreshold;
            const f64 lower = prev_to_next_tangent +
                              (prev_to_cur_tangent - prev_to_next_tangent) * clamp_alpha;
            clamped = std::max(clamped, lower);
        }
        if (height_alpha > 1.0 - kThreshold) {
            const f64 clamp_alpha = (height_alpha - (1.0 - kThreshold)) / kThreshold;
            const f64 upper = prev_to_next_tangent +
                              (cur_to_next_tangent - prev_to_next_tangent) * clamp_alpha;
            clamped = std::max(clamped, upper);
        }
    }
    return clamped;
}

f64 compute_curve_tangent(f64 prev_time, f64 prev_point, f64 cur_time, f64 cur_point,
                          f64 next_time, f64 next_point, f64 tension, bool want_clamping) noexcept {
    if (want_clamping) {
        return (1.0 - tension) *
               clamp_float_tangent(prev_point, prev_time, cur_point, cur_time, next_point,
                                   next_time);
    }
    const f64 time_diff = std::max(kKindSmallTime, next_time - prev_time);
    return (1.0 - tension) * ((cur_point - prev_point) + (next_point - cur_point)) / time_diff;
}

// Hermite segment in power basis: value(a) = c3 a^3 + c2 a^2 + c1 a + c0
// with tangents already scaled by the segment diff.
struct CubicCoeffs {
    f64 c0 = 0.0;
    f64 c1 = 0.0;
    f64 c2 = 0.0;
    f64 c3 = 0.0;
};

CubicCoeffs cubic_coeffs(f64 p0, f64 t0, f64 p1, f64 t1) noexcept {
    return CubicCoeffs{p0, t0, -3.0 * p0 - 2.0 * t0 - t1 + 3.0 * p1,
                       2.0 * p0 + t0 + t1 - 2.0 * p1};
}

f64 eval_cubic(const CubicCoeffs& c, f64 a) noexcept {
    return ((c.c3 * a + c.c2) * a + c.c1) * a + c.c0;
}

} // namespace

void Curve::auto_set_tangents(f64 tension, bool stationary_endpoints) {
    const int count = static_cast<int>(points_.size());
    if (count == 0) {
        return;
    }
    const int last = count - 1;
    for (int index = 0; index < count; ++index) {
        const int prev_index = index == 0 ? (looped_ ? last : 0) : index - 1;
        const int next_index = index == last ? (looped_ ? 0 : last) : index + 1;
        CurvePoint& point = points_[static_cast<usize>(index)];
        const CurvePoint& prev = points_[static_cast<usize>(prev_index)];
        const CurvePoint& next = points_[static_cast<usize>(next_index)];

        if (point.mode == InterpMode::CurveAuto ||
            point.mode == InterpMode::CurveAutoClamped) {
            const bool endpoint = index == 0 || (index == last && !looped_);
            if (stationary_endpoints && endpoint) {
                point.arrive_tangent = 0.0;
                point.leave_tangent = 0.0;
            } else if (prev.is_curve_key()) {
                const f64 prev_time =
                    (looped_ && index == 0) ? point.in - loop_key_offset_ : prev.in;
                const f64 next_time =
                    (looped_ && index == last) ? point.in + loop_key_offset_ : next.in;
                const f64 tangent =
                    compute_curve_tangent(prev_time, prev.out, point.in, point.out, next_time,
                                          next.out, tension,
                                          point.mode == InterpMode::CurveAutoClamped);
                point.arrive_tangent = tangent;
                point.leave_tangent = tangent;
            } else {
                point.arrive_tangent = prev.arrive_tangent;
                point.leave_tangent = prev.leave_tangent;
            }
        } else if (point.mode == InterpMode::Linear) {
            point.leave_tangent = next.out - point.out;
            point.arrive_tangent =
                prev.is_curve_key() ? point.leave_tangent : point.out - prev.out;
        } else if (point.mode == InterpMode::Constant) {
            point.arrive_tangent = 0.0;
            point.leave_tangent = 0.0;
        }
    }
}

void Curve::calc_bounds(f64& out_min, f64& out_max, f64 fallback) const noexcept {
    if (points_.empty()) {
        out_min = fallback;
        out_max = fallback;
        return;
    }
    if (points_.size() == 1) {
        out_min = points_.front().out;
        out_max = points_.front().out;
        return;
    }
    out_min = points_.front().out;
    out_max = points_.front().out;
    const int count = static_cast<int>(points_.size());
    const int segments = looped_ ? count : count - 1;
    for (int index = 0; index < segments; ++index) {
        const Segment segment = segment_at(index);
        const auto consider = [&](f64 value) noexcept {
            out_min = std::min(out_min, value);
            out_max = std::max(out_max, value);
        };
        consider(segment.from.out);
        consider(segment.to.out);
        if (segment.diff > 0.0 && segment.from.is_curve_key()) {
            const CubicCoeffs coeffs =
                cubic_coeffs(segment.from.out, segment.from.leave_tangent * segment.diff,
                             segment.to.out, segment.to.arrive_tangent * segment.diff);
            // Derivative roots: 3 c3 a^2 + 2 c2 a + c1 = 0.
            const f64 a = 3.0 * coeffs.c3;
            const f64 b = 2.0 * coeffs.c2;
            const f64 c = coeffs.c1;
            const auto consider_root = [&](f64 alpha) noexcept {
                if (alpha > 0.0 && alpha < 1.0) {
                    consider(eval_cubic(coeffs, alpha));
                }
            };
            if (a == 0.0) {
                if (b != 0.0) {
                    consider_root(-c / b);
                }
            } else {
                const f64 discriminant = b * b - 4.0 * a * c;
                if (discriminant >= 0.0) {
                    const f64 root = std::sqrt(discriminant);
                    consider_root((-b + root) / (2.0 * a));
                    consider_root((-b - root) / (2.0 * a));
                }
            }
        }
    }
}

std::pair<f64, f64> Curve::find_nearest_on_segment(f64 point_in_space,
                                                   int segment_index) const noexcept {
    if (points_.empty()) {
        return {0.0, std::numeric_limits<f64>::infinity()};
    }
    if (points_.size() == 1) {
        const f64 delta = points_.front().out - point_in_space;
        return {points_.front().in, delta * delta};
    }
    const int count = static_cast<int>(points_.size());
    const int segments = looped_ ? count : count - 1;
    const int index = std::clamp(segment_index, 0, segments - 1);
    const Segment segment = segment_at(index);
    const f64 next_in = (looped_ && index == count - 1)
                            ? segment.from.in + segment.diff
                            : segment.to.in;

    if (segment.from.mode == InterpMode::Constant) {
        const f64 d1 = (segment.from.out - point_in_space) * (segment.from.out - point_in_space);
        const f64 d2 = (segment.to.out - point_in_space) * (segment.to.out - point_in_space);
        return d1 < d2 ? std::pair{f64{segment.from.in}, d1} : std::pair{next_in, d2};
    }
    if (segment.from.mode == InterpMode::Linear) {
        const f64 span = segment.to.out - segment.from.out;
        const f64 denom = span * span;
        const f64 v = denom > 0.0
                          ? std::clamp(-(segment.from.out - point_in_space) * span / denom, 0.0, 1.0)
                          : 0.0;
        const f64 found = segment.from.out + span * v;
        const f64 delta = found - point_in_space;
        return {segment.from.in + v * segment.diff, delta * delta};
    }

    // Cubic: minimize |curve(a) - target|^2 by solving the
    // quintic derivative (engine parity coefficients).
    const f64 p0 = segment.from.out - point_in_space;
    const f64 p1 = segment.to.out - point_in_space;
    const f64 t0 = segment.from.leave_tangent * segment.diff;
    const f64 t1 = segment.to.arrive_tangent * segment.diff;
    const CubicCoeffs coeffs = cubic_coeffs(p0, t0, p1, t1);
    const std::array<f64, 6> quintic = {
        coeffs.c0 * coeffs.c1,
        coeffs.c1 * coeffs.c1 + 2.0 * coeffs.c0 * coeffs.c2,
        3.0 * coeffs.c2 * coeffs.c1 + 3.0 * coeffs.c3 * coeffs.c0,
        4.0 * coeffs.c3 * coeffs.c1 + 2.0 * coeffs.c2 * coeffs.c2,
        5.0 * coeffs.c3 * coeffs.c2,
        3.0 * coeffs.c3 * coeffs.c3,
    };
    f64 best_param = 0.0;
    f64 best_dist_sq = p0 * p0;
    const f64 end_dist_sq = p1 * p1;
    if (end_dist_sq < best_dist_sq) {
        best_param = 1.0;
        best_dist_sq = end_dist_sq;
    }
    for (const f64 root : polyroots::find_roots(quintic, 0.0, 1.0)) {
        const f64 found = eval_cubic(coeffs, root);
        const f64 dist_sq = found * found;
        if (dist_sq < best_dist_sq) {
            best_param = root;
            best_dist_sq = dist_sq;
        }
    }
    return {segment.from.in + best_param * segment.diff, best_dist_sq};
}

Curve::NearestResult Curve::find_nearest(f64 point_in_space) const noexcept {
    if (points_.empty()) {
        return NearestResult{0.0, std::numeric_limits<f64>::infinity(), 0};
    }
    if (points_.size() == 1) {
        const f64 delta = points_.front().out - point_in_space;
        return NearestResult{points_.front().in, delta * delta, 0};
    }
    const int count = static_cast<int>(points_.size());
    const int segments = looped_ ? count : count - 1;
    NearestResult best;
    for (int segment = 0; segment < segments; ++segment) {
        const std::pair<f64, f64> local = find_nearest_on_segment(point_in_space, segment);
        if (segment == 0 || local.second < best.distance_sq) {
            best = NearestResult{local.first, local.second, segment};
        }
    }
    return best;
}

} // namespace whale::interpcurve

// ==== Movingwindow.cpp (merged into Math) ====

namespace whale::statfloat {

template class MovingWindowAverageFast<f64, 4>;
template class MovingWindowAverageFast<f32, 8>;
template class MovingWindowAverage<f64>;

} // namespace whale::statfloat

// ==== Statfloat.cpp (merged into Math) ====

namespace whale::statfloat {
namespace {

// Instantiate the common shapes in this TU so the header is also
// exercised standalone.
[[maybe_unused]] const bool kStatfloatInstantiated = [] {
    StatisticalFloat stats;
    stats.add_sample(2.0);
    stats.add_sample(4.0);
    return stats.get_count() == 2 && stats.get_avg_value() == 3.0;
}();

} // namespace

template class StatisticalValue<f64>;
template class StatisticalValue<f32>;
template class StatisticalValue<int>;

} // namespace whale::statfloat

// ==== Scalar.cpp (merged into Math) ====


namespace whale::scalar {
namespace {

constexpr f64 kPiD = std::numbers::pi_v<f64>;

// NaN -> 0, -inf -> 0, +inf -> 1 (only used where the value feeds a
// blend factor, so these are the least surprising readings).
f64 sanitize_unit(f64 t) {
    if (std::isnan(t)) {
        return 0.0;
    }
    if (t == std::numeric_limits<f64>::infinity()) {
        return 1.0;
    }
    if (t == -std::numeric_limits<f64>::infinity()) {
        return 0.0;
    }
    return t;
}

f64 clamp01(f64 t) { return std::clamp(sanitize_unit(t), 0.0, 1.0); }

} // namespace

f64 mix(f64 a, f64 b, f64 t) {
    const f64 s = sanitize_unit(t);
    return a * (1.0 - s) + b * s;
}

f64 mix_clamped(f64 a, f64 b, f64 t) {
    const f64 s = clamp01(t);
    return a * (1.0 - s) + b * s;
}

f64 inverse_mix(f64 a, f64 b, f64 x) {
    if (!std::isfinite(a) || !std::isfinite(b) || !std::isfinite(x)) {
        return 0.0;
    }
    if (b == a) {
        return x > a ? 1.0 : 0.0;
    }
    return (x - a) / (b - a);
}

f64 inverse_mix_clamped(f64 a, f64 b, f64 x) { return clamp01(inverse_mix(a, b, x)); }

f64 remap(f64 x, f64 in_min, f64 in_max, f64 out_min, f64 out_max) {
    const f64 t = inverse_mix_clamped(in_min, in_max, x);
    return mix_clamped(out_min, out_max, t);
}

f64 smoothstep01(f64 t) {
    const f64 s = clamp01(t);
    return s * s * (3.0 - 2.0 * s);
}

f64 smoothstep(f64 edge0, f64 edge1, f64 x) {
    if (!std::isfinite(edge0) || !std::isfinite(edge1) || !std::isfinite(x)) {
        return 0.0;
    }
    if (edge0 == edge1) {
        return x >= edge0 ? 1.0 : 0.0;
    }
    return smoothstep01((x - edge0) / (edge1 - edge0));
}

f64 positive_modulo(f64 x, f64 base) {
    const f64 b = std::abs(base);
    if (b == 0.0 || !std::isfinite(x) || !std::isfinite(b)) {
        return 0.0;
    }
    f64 r = x - b * std::floor(x / b);
    if (r >= b) {
        r = 0.0; // rounding pushed it onto the seam
    }
    if (r < 0.0) {
        r = 0.0;
    }
    return r;
}

f64 wrap(f64 x, f64 lo, f64 hi) {
    if (!std::isfinite(x)) {
        return std::isfinite(lo) ? lo : 0.0;
    }
    if (lo > hi) {
        std::swap(lo, hi);
    }
    const f64 size = hi - lo;
    if (size == 0.0 || !std::isfinite(size)) {
        return hi;
    }
    if (x < lo) {
        const f64 mod = positive_modulo(lo - x, size);
        return mod == 0.0 ? lo : hi - mod;
    }
    if (x > hi) {
        const f64 mod = positive_modulo(x - hi, size);
        return mod == 0.0 ? hi : lo + mod;
    }
    return x;
}

f64 wrap_degrees(f64 degrees) { return wrap(degrees, -180.0, 180.0); }

f64 wrap_radians(f64 radians) { return wrap(radians, -kPiD, kPiD); }

f64 delta_degrees(f64 from, f64 to) { return wrap_degrees(to - from); }

f64 delta_radians(f64 from, f64 to) { return wrap_radians(to - from); }

int sign(f64 x) {
    if (std::isnan(x) || x == 0.0) {
        return 0;
    }
    return x > 0.0 ? 1 : -1;
}

f64 step(f64 edge, f64 x) { return x >= edge ? 1.0 : 0.0; }

} // namespace whale::scalar

// ==== Meridian.cpp (merged into Math) ====


namespace whale::meridian {
namespace {

bool finite(f64 value) { return std::isfinite(value); }

f64 clamp01_or_zero(f64 value) {
    if (!finite(value)) {
        return 0.0;
    }
    return std::clamp(value, 0.0, 1.0);
}

} // namespace

f64 degrees_to_radians(f64 degrees) { return degrees * (kPi / 180.0); }

f64 radians_to_degrees(f64 radians) { return radians * (180.0 / kPi); }

f64 to_full_turn_radians(f64 angle) {
    if (!finite(angle)) {
        return std::numeric_limits<f64>::quiet_NaN();
    }
    f64 wrapped = std::fmod(angle, kTwoPi);
    if (wrapped < 0.0) {
        wrapped += kTwoPi;
    }
    // fmod can round a hair below 2pi up to exactly 2pi for large inputs.
    if (wrapped >= kTwoPi) {
        wrapped -= kTwoPi;
    }
    return wrapped;
}

f64 to_half_turn_radians(f64 angle) {
    const f64 full = to_full_turn_radians(angle);
    return full > kPi ? full - kTwoPi : full;
}

f64 to_full_turn_degrees(f64 angle) {
    if (!finite(angle)) {
        return std::numeric_limits<f64>::quiet_NaN();
    }
    f64 wrapped = std::fmod(angle, 360.0);
    if (wrapped < 0.0) {
        wrapped += 360.0;
    }
    if (wrapped >= 360.0) {
        wrapped -= 360.0;
    }
    return wrapped;
}

f64 to_half_turn_degrees(f64 angle) {
    const f64 full = to_full_turn_degrees(angle);
    return full > 180.0 ? full - 360.0 : full;
}

f64 smallest_difference_radians(f64 from, f64 to) { return to_half_turn_radians(to - from); }

f64 smallest_difference_degrees(f64 from, f64 to) { return to_half_turn_degrees(to - from); }

f64 lerp_shortest_radians(f64 from, f64 to, f64 t) {
    const f64 clamped = clamp01_or_zero(t);
    if (!finite(from) || !finite(to)) {
        return std::numeric_limits<f64>::quiet_NaN();
    }
    return to_half_turn_radians(from + smallest_difference_radians(from, to) * clamped);
}

f64 lerp_shortest_degrees(f64 from, f64 to, f64 t) {
    const f64 clamped = clamp01_or_zero(t);
    if (!finite(from) || !finite(to)) {
        return std::numeric_limits<f64>::quiet_NaN();
    }
    return to_half_turn_degrees(from + smallest_difference_degrees(from, to) * clamped);
}

bool nearly_equal_radians(f64 a, f64 b, f64 tolerance) {
    if (!finite(a) || !finite(b) || !finite(tolerance) || tolerance < 0.0) {
        return false;
    }
    return std::abs(smallest_difference_radians(a, b)) <= tolerance;
}

bool nearly_equal_degrees(f64 a, f64 b, f64 tolerance) {
    if (!finite(a) || !finite(b) || !finite(tolerance) || tolerance < 0.0) {
        return false;
    }
    return std::abs(smallest_difference_degrees(a, b)) <= tolerance;
}

} // namespace whale::meridian

// ==== Numlimits.cpp (merged into Math) ====

// Header-only templates; this translation unit exists so the library
// has a source file like its siblings and so the header is compiled
// standalone in TU isolation.

// ==== Enumrange.cpp (merged into Math) ====

// Header-only templates; this translation unit exists so the library
// has a source file like its siblings and so the header is compiled
// standalone in TU isolation.

// ==== Enumarray.cpp (merged into Math) ====

namespace whale::enumarray {
namespace {

enum class InstantiateEnum { A, B, C };

// Instantiate the common shape in this TU so the header is also
// exercised standalone.
[[maybe_unused]] const bool kEnumarrayInstantiated = [] {
    const EnumArray<int, InstantiateEnum, 3> values{1, 2, 3};
    return values[InstantiateEnum::B] == 2 && values.size() == 3;
}();

} // namespace
} // namespace whale::enumarray

// ==== Flagset.cpp (merged into Math) ====

// Header-only templates; this translation unit exists so the library
// has a source file like its siblings and so the header is compiled
// standalone in TU isolation.

// ==== Frange.cpp (merged into Math) ====

// Header-only templates; this translation unit exists so the library
// has a source file like its siblings and so the header is compiled
// standalone in TU isolation.

// ==== Rangeset.cpp (merged into Math) ====

namespace whale::rangeset {
namespace {

// Instantiate the common shape in this TU so the header is also
// exercised standalone.
[[maybe_unused]] const bool kRangesetInstantiated = [] {
    RangeSet<int> set{frange::Range<int>::inclusive(1, 3), frange::Range<int>{2, 5}};
    return set.size() == 1 && set.contains(4);
}();

} // namespace
} // namespace whale::rangeset

// ==== Chclass.cpp (merged into Math) ====

// Header-only implementations; this translation unit exists so the
// library has a source file like its siblings and so the header is
// compiled standalone in TU isolation.

// ==== Kelvin.cpp (merged into Math) ====


namespace whale::kelvin {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 clamp_temperature(f32 kelvin) {
    return std::clamp(finite_or_zero(kelvin), 1000.0f, 40000.0f);
}

f32 clamp255(f32 value) { return std::clamp(value, 0.0f, 255.0f) / 255.0f; }

} // namespace

Vec3 blackbody_color(f32 kelvin) {
    const f32 t = clamp_temperature(kelvin) / 100.0f;

    f32 red = 0.0f;
    if (t <= 66.0f) {
        red = 255.0f;
    } else {
        red = 329.698727446f * std::pow(t - 60.0f, -0.1332047592f);
    }

    f32 green = 0.0f;
    if (t <= 66.0f) {
        green = 99.4708025861f * std::log(t) - 161.1195681661f;
    } else {
        green = 288.1221695283f * std::pow(t - 60.0f, -0.0755148492f);
    }

    f32 blue = 0.0f;
    if (t >= 66.0f) {
        blue = 255.0f;
    } else if (t <= 19.0f) {
        blue = 0.0f;
    } else {
        blue = 138.5177312231f * std::log(t - 10.0f) - 305.0447927307f;
    }

    return Vec3{clamp255(red), clamp255(green), clamp255(blue)};
}

Vec3 white_balance_gains(f32 source_kelvin, f32 target_kelvin) {
    const Vec3 source = blackbody_color(source_kelvin);
    const Vec3 target = blackbody_color(target_kelvin);
    Vec3 gains{1.0f, 1.0f, 1.0f};
    const f32 channels[3] = {source.x, source.y, source.z};
    const f32 wanted[3] = {target.x, target.y, target.z};
    f32* out[3] = {&gains.x, &gains.y, &gains.z};
    for (int i = 0; i < 3; ++i) {
        const f32 denominator = std::max(channels[i], 1e-4f);
        *out[i] = wanted[i] / denominator;
    }
    // Pin green to 1 (grade convention) and clamp the excursion.
    const f32 green_gain = gains.y > 0.0f ? gains.y : 1.0f;
    gains = gains / green_gain;
    gains.x = std::clamp(gains.x, 0.0f, 8.0f);
    gains.y = std::clamp(gains.y, 0.0f, 8.0f);
    gains.z = std::clamp(gains.z, 0.0f, 8.0f);
    return gains;
}

Vec3 apply_gains(const Vec3& color, const Vec3& gains) {
    return Vec3{finite_or_zero(color.x) * finite_or_zero(gains.x),
                finite_or_zero(color.y) * finite_or_zero(gains.y),
                finite_or_zero(color.z) * finite_or_zero(gains.z)};
}

void apply_white_balance(std::vector<Vec3>& image, int width, int height, f32 source_kelvin,
                         f32 target_kelvin) {
    if (width <= 0 || height <= 0 ||
        image.size() != static_cast<usize>(width) * static_cast<usize>(height)) {
        return;
    }
    const Vec3 gains = white_balance_gains(source_kelvin, target_kelvin);
    for (Vec3& pixel : image) {
        pixel = apply_gains(pixel, gains);
    }
}

} // namespace whale::kelvin

// ==== Lincol.cpp (merged into Math) ====


namespace whale::lincol {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 clamp01_nan0(f32 value) {
    if (!(value >= 0.0f)) {
        return 0.0f; // also catches NaN
    }
    return value > 1.0f ? 1.0f : value;
}

f32 clamp_channel(f32 value, f32 lo, f32 hi) {
    if (!(value >= lo)) {
        return lo;
    }
    return value > hi ? hi : value;
}

f32 clamp_unit(f32 t) { return clamp01_nan0(t); }

u8 quantize_channel(f32 value, bool round) {
    const f32 c = clamp01_nan0(finite_or_zero(value)) * 255.0f;
    const long q = round ? std::lround(c) : static_cast<long>(c);
    return static_cast<u8>(std::clamp(q, 0L, 255L));
}

f32 positive_modulo360(f32 value) {
    f32 m = std::fmod(value, 360.0f);
    if (m < 0.0f) {
        m += 360.0f;
    }
    return m;
}

} // namespace

LinColor LinColor::from_srgb8(const swatch::Rgba8& color) {
    const Vec3 linear = swatch::decode_srgb(color);
    return LinColor{linear.x, linear.y, linear.z, static_cast<f32>(color.a) / 255.0f};
}

LinColor LinColor::reinterpret8(const swatch::Rgba8& color) {
    const Vec3 linear = swatch::reinterpret_linear(color);
    return LinColor{linear.x, linear.y, linear.z, static_cast<f32>(color.a) / 255.0f};
}

LinColor LinColor::from_hsv(const HsvCoord& hsv) {
    const f32 hue = positive_modulo360(finite_or_zero(hsv.hue_degrees));
    const f32 sat = clamp01_nan0(hsv.saturation);
    const f32 val = hsv.value;
    const f32 chroma = val * sat;
    const f32 x = chroma * (1.0f - std::abs(std::fmod(hue / 60.0f, 2.0f) - 1.0f));
    const f32 m = val - chroma;
    f32 rp = 0.0f;
    f32 gp = 0.0f;
    f32 bp = 0.0f;
    if (hue < 60.0f) {
        rp = chroma;
        gp = x;
    } else if (hue < 120.0f) {
        rp = x;
        gp = chroma;
    } else if (hue < 180.0f) {
        gp = chroma;
        bp = x;
    } else if (hue < 240.0f) {
        gp = x;
        bp = chroma;
    } else if (hue < 300.0f) {
        rp = x;
        bp = chroma;
    } else {
        rp = chroma;
        bp = x;
    }
    return LinColor{rp + m, gp + m, bp + m, hsv.alpha};
}

LinColor LinColor::from_hsv(f32 hue_degrees, f32 saturation, f32 value, f32 alpha) {
    return from_hsv(HsvCoord{hue_degrees, saturation, value, alpha});
}

LinColor LinColor::make_from_hsv8(u8 h, u8 s, u8 v, f32 alpha) {
    return from_hsv(static_cast<f32>(h) * (360.0f / 256.0f), static_cast<f32>(s) / 255.0f,
                    static_cast<f32>(v) / 255.0f, alpha);
}

LinColor LinColor::from_temperature(f32 kelvin) {
    const f64 temp =
        std::isfinite(kelvin) ? std::clamp(static_cast<f64>(kelvin), 1000.0, 15000.0) : 6500.0;
    const f64 t2 = temp * temp;
    const f64 u = (0.860117757 + 1.54118254e-4 * temp + 1.28641212e-7 * t2) /
                  (1.0 + 8.42420235e-4 * temp + 7.08145163e-7 * t2);
    const f64 v = (0.317398726 + 4.22806245e-5 * temp + 4.20481691e-8 * t2) /
                  (1.0 - 2.89741816e-5 * temp + 1.61456053e-7 * t2);
    const f64 denom = 2.0 * u - 8.0 * v + 4.0;
    const f64 x = 3.0 * u / denom;
    const f64 y = 2.0 * v / denom;
    const f64 z = 1.0 - x - y;
    const f64 big_x = x / y; // Y = 1
    const f64 big_z = z / y;
    const auto chan = [](f64 v0) { return static_cast<f32>(std::max(0.0, v0)); };
    const f64 rr = 3.2404542 * big_x + -1.5371385 + -0.4985314 * big_z;
    const f64 gg = -0.9692660 * big_x + 1.8760108 + 0.0415560 * big_z;
    const f64 bb = 0.0556434 * big_x + -0.2040259 + 1.0572252 * big_z;
    return LinColor{chan(rr), chan(gg), chan(bb), 1.0f};
}

swatch::Rgba8 LinColor::to_srgb8() const {
    return swatch::from_linear_srgb(Vec3{r, g, b}, a);
}

swatch::Rgba8 LinColor::quantize_round() const {
    return swatch::Rgba8{quantize_channel(r, true), quantize_channel(g, true),
                         quantize_channel(b, true), quantize_channel(a, true)};
}

swatch::Rgba8 LinColor::quantize_floor() const {
    return swatch::Rgba8{quantize_channel(r, false), quantize_channel(g, false),
                         quantize_channel(b, false), quantize_channel(a, false)};
}

HsvCoord LinColor::to_hsv() const {
    const f32 lo = std::min({r, g, b});
    const f32 hi = std::max({r, g, b});
    const f32 range = hi - lo;
    if (!(hi > 0.0f)) {
        return HsvCoord{0.0f, 0.0f, 0.0f, a};
    }
    f32 hue = 0.0f;
    if (range != 0.0f) {
        if (hi == r) {
            hue = positive_modulo360((g - b) / range * 60.0f);
        } else if (hi == g) {
            hue = (b - r) / range * 60.0f + 120.0f;
        } else {
            hue = (r - g) / range * 60.0f + 240.0f;
        }
    }
    const f32 saturation = hi == 0.0f ? 0.0f : range / hi;
    return HsvCoord{hue, saturation, hi, a};
}

LinColor LinColor::clamped(f32 lo, f32 hi) const {
    if (hi < lo) {
        std::swap(lo, hi);
    }
    return LinColor{clamp_channel(r, lo, hi), clamp_channel(g, lo, hi),
                    clamp_channel(b, lo, hi), clamp_channel(a, lo, hi)};
}

f64 LinColor::luminance() const {
    return static_cast<f64>(finite_or_zero(r)) * 0.2126 + static_cast<f64>(finite_or_zero(g)) * 0.7152 +
           static_cast<f64>(finite_or_zero(b)) * 0.0722;
}

f32 LinColor::max_rgb() const {
    return std::max({finite_or_zero(r), finite_or_zero(g), finite_or_zero(b)});
}

bool LinColor::is_almost_black(f32 tolerance) const {
    const f32 tol = std::abs(finite_or_zero(tolerance));
    return std::abs(finite_or_zero(r)) <= tol && std::abs(finite_or_zero(g)) <= tol &&
           std::abs(finite_or_zero(b)) <= tol;
}

LinColor LinColor::desaturate(f32 amount) const {
    const f32 t = clamp_unit(amount);
    const f32 lum = static_cast<f32>(luminance());
    return LinColor{r + (lum - r) * t, g + (lum - g) * t, b + (lum - b) * t, a};
}

LinColor LinColor::premultiplied() const {
    const f32 alpha = finite_or_zero(a);
    return LinColor{r * alpha, g * alpha, b * alpha, a};
}

LinColor LinColor::unpremultiplied() const {
    if (!std::isfinite(a) || a <= 1e-6f) {
        return LinColor{0.0f, 0.0f, 0.0f, a};
    }
    return LinColor{r / a, g / a, b / a, a};
}

f32 LinColor::distance_to(const LinColor& other) const {
    const f64 dr = static_cast<f64>(finite_or_zero(r)) - finite_or_zero(other.r);
    const f64 dg = static_cast<f64>(finite_or_zero(g)) - finite_or_zero(other.g);
    const f64 db = static_cast<f64>(finite_or_zero(b)) - finite_or_zero(other.b);
    const f64 da = static_cast<f64>(finite_or_zero(a)) - finite_or_zero(other.a);
    return static_cast<f32>(std::sqrt(dr * dr + dg * dg + db * db + da * da));
}

f32 LinColor::component(int index) const {
    const f32 channels[4] = {r, g, b, a};
    return channels[static_cast<u32>(index) & 3u];
}

f32& LinColor::component(int index) {
    f32* channels[4] = {&r, &g, &b, &a};
    return *channels[static_cast<u32>(index) & 3u];
}

bool LinColor::equals(const LinColor& other, f32 tolerance) const {
    const f32 tol = std::abs(finite_or_zero(tolerance));
    return std::abs(r - other.r) <= tol && std::abs(g - other.g) <= tol &&
           std::abs(b - other.b) <= tol && std::abs(a - other.a) <= tol;
}

LinColor LinColor::operator/(const LinColor& other) const {
    const auto divide = [](f32 num, f32 den) {
        if (!std::isfinite(num) || !std::isfinite(den) || den == 0.0f) {
            return 0.0f;
        }
        return num / den;
    };
    return LinColor{divide(r, other.r), divide(g, other.g), divide(b, other.b),
                    divide(a, other.a)};
}

LinColor LinColor::operator/(f32 scalar) const {
    if (!std::isfinite(scalar) || scalar == 0.0f) {
        return LinColor{0.0f, 0.0f, 0.0f, 0.0f};
    }
    const f32 inv = 1.0f / scalar;
    return LinColor{r * inv, g * inv, b * inv, a * inv};
}

LinColor lerp(const LinColor& from, const LinColor& to, f32 t) {
    const f32 s = clamp_unit(t);
    const auto blend = [s](f32 x, f32 y) { return x + (y - x) * s; };
    return LinColor{blend(from.r, to.r), blend(from.g, to.g), blend(from.b, to.b),
                    blend(from.a, to.a)};
}

LinColor lerp_hsv(const LinColor& from, const LinColor& to, f32 t) {
    const f32 s = clamp_unit(t);
    HsvCoord a = from.to_hsv();
    const HsvCoord b = to.to_hsv();
    // Shortest hue path: shift one hue by a full turn when the direct
    // way around the ring is the long one.
    if (std::abs(a.hue_degrees - b.hue_degrees) > 180.0f) {
        if (b.hue_degrees > a.hue_degrees) {
            a.hue_degrees += 360.0f;
        } else {
            // Shift `b` instead by keeping a fixed and adjusting below.
            const f32 shifted_from = a.hue_degrees;
            const f32 shifted_to = b.hue_degrees + 360.0f;
            HsvCoord mid;
            mid.hue_degrees = shifted_from + (shifted_to - shifted_from) * s;
            mid.saturation = a.saturation + (b.saturation - a.saturation) * s;
            mid.value = a.value + (b.value - a.value) * s;
            mid.alpha = from.a + (to.a - from.a) * s;
            return LinColor::from_hsv(mid);
        }
    }
    HsvCoord mid;
    mid.hue_degrees = a.hue_degrees + (b.hue_degrees - a.hue_degrees) * s;
    mid.saturation = a.saturation + (b.saturation - a.saturation) * s;
    mid.value = a.value + (b.value - a.value) * s;
    mid.alpha = from.a + (to.a - from.a) * s;
    return LinColor::from_hsv(mid);
}

} // namespace whale::lincol

// ==== Normmat.cpp (merged into Math) ====


namespace whale::normmat {
namespace {

Vec3 clean(const Vec3& value) {
    const auto cz = [](f32 v) { return std::isfinite(v) ? v : 0.0f; };
    return Vec3{cz(value.x), cz(value.y), cz(value.z)};
}

Vec3 normalized_or_zero(const Vec3& value) {
    const Vec3 v = clean(value);
    const f64 len2 = static_cast<f64>(v.x) * v.x + static_cast<f64>(v.y) * v.y +
                     static_cast<f64>(v.z) * v.z;
    if (!(len2 > 1e-24)) {
        return Vec3{0.0f, 0.0f, 0.0f};
    }
    const f32 inv = static_cast<f32>(1.0 / std::sqrt(len2));
    return Vec3{v.x * inv, v.y * inv, v.z * inv};
}

// Deterministic unit vector perpendicular to n (n assumed unit and
// non-zero): cross with the least-aligned coordinate axis.
Vec3 arbitrary_perpendicular(const Vec3& n) {
    const Vec3 axis = (std::abs(n.x) <= std::abs(n.y) && std::abs(n.x) <= std::abs(n.z))
                          ? Vec3::unit_x()
                          : (std::abs(n.y) <= std::abs(n.z) ? Vec3::unit_y() : Vec3::unit_z());
    return normalized_or_zero(cross(n, axis));
}

bool try_inverse(const Mat4& matrix, Mat4& out_inverse) {
    const Mat4 clean_matrix = matops::sanitized(matrix);
    bool succeeded = false;
    out_inverse = clean_matrix.inverse(succeeded);
    return succeeded;
}

} // namespace

Mat4 normal_matrix(const Mat4& matrix) {
    Mat4 inverse;
    if (!try_inverse(matrix, inverse)) {
        return Mat4::identity();
    }
    return matops::sanitized(inverse.transposed());
}

Vec3 transform_normal(const Mat4& matrix, const Vec3& normal) {
    return normalized_or_zero(normal_matrix(matrix).transform_direction(clean(normal)));
}

Vec3 transform_tangent(const Mat4& matrix, const Vec3& tangent) {
    return normalized_or_zero(matops::sanitized(matrix).transform_direction(clean(tangent)));
}

Vec3 orthonormalized_tangent(const Mat4& matrix, const Vec3& tangent, const Vec3& normal) {
    const Vec3 n = transform_normal(matrix, normal);
    const Vec3 t = transform_tangent(matrix, tangent);
    if (n.x == 0.0f && n.y == 0.0f && n.z == 0.0f) {
        return t;
    }
    const Vec3 ortho = normalized_or_zero(t - n * dot(t, n));
    if (ortho.x == 0.0f && ortho.y == 0.0f && ortho.z == 0.0f) {
        return arbitrary_perpendicular(n);
    }
    return ortho;
}

Vec3 inverse_transform_position(const Mat4& matrix, const Vec3& point) {
    Mat4 inverse;
    if (!try_inverse(matrix, inverse)) {
        return point;
    }
    return inverse.transform_point(clean(point));
}

Vec3 inverse_transform_direction(const Mat4& matrix, const Vec3& direction) {
    Mat4 inverse;
    if (!try_inverse(matrix, inverse)) {
        return direction;
    }
    return inverse.transform_direction(clean(direction));
}

Mat4 cofactor_matrix(const Mat4& matrix) {
    const Mat4 m = matops::sanitized(matrix);
    const auto e = [&m](int row, int col) {
        return static_cast<f64>(m(static_cast<usize>(row), static_cast<usize>(col)));
    };
    Mat4 out = Mat4{};
    out.m[15] = 1.0f;
    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col) {
            // Minor deleting row/col, with checkerboard sign.
            f64 entries[2][2];
            int tr = 0;
            for (int r = 0; r < 3; ++r) {
                if (r == row) {
                    continue;
                }
                int tc = 0;
                for (int c = 0; c < 3; ++c) {
                    if (c == col) {
                        continue;
                    }
                    entries[tr][tc++] = e(r, c);
                }
                ++tr;
            }
            const f64 det = entries[0][0] * entries[1][1] - entries[0][1] * entries[1][0];
            const f64 sign = ((row + col) % 2 == 0) ? 1.0 : -1.0;
            out(static_cast<usize>(row), static_cast<usize>(col)) = static_cast<f32>(sign * det);
        }
    }
    return out;
}

} // namespace whale::normmat

// ==== Perlin.cpp (merged into Math) ====


namespace whale::perlin {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 fade(f32 t) { return t * t * t * (t * (t * 6.0f - 15.0f) + 10.0f); }

f32 lerp(f32 a, f32 b, f32 t) { return a + (b - a) * t; }

// splitmix32-style stream for the Fisher-Yates shuffle.
struct Shuffler {
    u32 state;
    u32 next() {
        state += 0x9E3779B9u;
        u32 z = state;
        z = (z ^ (z >> 16)) * 0x85EBCA6Bu;
        z = (z ^ (z >> 13)) * 0xC2B2AE35u;
        return z ^ (z >> 16);
    }
};

std::array<u8, 512> permutation_table(u32 seed) {
    std::array<u8, 256> base{};
    for (int i = 0; i < 256; ++i) {
        base[static_cast<usize>(i)] = static_cast<u8>(i);
    }
    Shuffler shuffler{seed};
    for (int i = 255; i > 0; --i) {
        const usize j = shuffler.next() % static_cast<u32>(i + 1);
        std::swap(base[static_cast<usize>(i)], base[j]);
    }
    std::array<u8, 512> table{};
    for (int i = 0; i < 512; ++i) {
        table[static_cast<usize>(i)] = base[static_cast<usize>(i % 256)];
    }
    return table;
}

f32 grad1(int hash, f32 x) { return (hash & 1) != 0 ? -x : x; }

// Cube-edge-midpoint gradients in 2D (the improved-noise Grad2 family).
f32 grad2(int hash, f32 x, f32 y) {
    switch (hash & 7) {
        case 0: return x;
        case 1: return x + y;
        case 2: return y;
        case 3: return -x + y;
        case 4: return -x;
        case 5: return -x - y;
        case 6: return -y;
        default: return x - y;
    }
}

} // namespace

f32 noise1d(f32 x, u32 seed) {
    const f32 fx = finite_or_zero(x);
    const std::array<u8, 512> perm = permutation_table(seed);
    const f32 floored = std::floor(fx);
    const int xi = static_cast<int>(floored) & 255;
    const f32 local = fx - floored;
    const f32 u = fade(local);
    const f32 a = static_cast<f32>(perm[static_cast<usize>(xi)]);
    const f32 b = static_cast<f32>(perm[static_cast<usize>(xi + 1)]);
    return 2.0f * lerp(grad1(static_cast<int>(a), local), grad1(static_cast<int>(b), local - 1.0f), u);
}

f32 noise2d(f32 x, f32 y, u32 seed) {
    const f32 fx = finite_or_zero(x);
    const f32 fy = finite_or_zero(y);
    const std::array<u8, 512> perm = permutation_table(seed);
    const f32 floor_x = std::floor(fx);
    const f32 floor_y = std::floor(fy);
    const int xi = static_cast<int>(floor_x) & 255;
    const int yi = static_cast<int>(floor_y) & 255;
    const f32 local_x = fx - floor_x;
    const f32 local_y = fy - floor_y;
    const f32 u = fade(local_x);
    const f32 v = fade(local_y);

    const int aa = perm[static_cast<usize>(xi)] + yi;
    const int ab = aa + 1;
    const int ba = perm[static_cast<usize>(xi + 1)] + yi;
    const int bb = ba + 1;
    const f32 x1 = local_x - 1.0f;
    const f32 y1 = local_y - 1.0f;
    return lerp(lerp(grad2(perm[static_cast<usize>(aa & 511)], local_x, local_y),
                     grad2(perm[static_cast<usize>(ba & 511)], x1, local_y), u),
                lerp(grad2(perm[static_cast<usize>(ab & 511)], local_x, y1),
                     grad2(perm[static_cast<usize>(bb & 511)], x1, y1), u),
                v);
}

f32 fbm2d(f32 x, f32 y, int octaves, f32 lacunarity, f32 gain, u32 seed) {
    const int count = std::clamp(octaves, 1, 16);
    f32 frequency = 1.0f;
    f32 step_lacunarity = finite_or_zero(lacunarity);
    if (!(step_lacunarity > 1.0f)) {
        step_lacunarity = 2.0f;
    }
    const f32 step_gain = std::clamp(finite_or_zero(gain), 0.0f, 1.0f);
    f32 amplitude = 1.0f;
    f32 sum = 0.0f;
    f32 normalization = 0.0f;
    for (int octave = 0; octave < count; ++octave) {
        sum += amplitude * noise2d(finite_or_zero(x) * frequency, finite_or_zero(y) * frequency,
                                   seed + static_cast<u32>(octave) * 0x9E3779B9u);
        normalization += amplitude;
        amplitude *= step_gain;
        frequency *= step_lacunarity;
    }
    return normalization > 0.0f ? sum / normalization : 0.0f;
}

} // namespace whale::perlin

// ==== Radix.cpp (merged into Math) ====

namespace whale::radix {
namespace {

constexpr char kAlphabet[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

bool fail(DecodeError* error, usize offset) {
    if (error != nullptr) {
        error->offset = offset;
    }
    return false;
}

int value_of(char c, bool url_safe = false) {
    if (c >= 'A' && c <= 'Z') {
        return c - 'A';
    }
    if (c >= 'a' && c <= 'z') {
        return c - 'a' + 26;
    }
    if (c >= '0' && c <= '9') {
        return c - '0' + 52;
    }
    if (url_safe ? c == '-' : c == '+') {
        return 62;
    }
    if (url_safe ? c == '_' : c == '/') {
        return 63;
    }
    return -1;
}

int hex_value(char c) {
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'a' && c <= 'f') {
        return c - 'a' + 10;
    }
    if (c >= 'A' && c <= 'F') {
        return c - 'A' + 10;
    }
    return -1;
}

} // namespace

std::string base64_encode(std::span<const u8> bytes) {
    return base64_encode(bytes, Base64Alphabet::Standard);
}

std::string base64_encode(std::span<const u8> bytes, Base64Alphabet alphabet) {
    const bool url_safe = alphabet == Base64Alphabet::UrlSafe;
    const auto pick = [url_safe](u32 value) -> char {
        if (value == 62) {
            return url_safe ? '-' : '+';
        }
        if (value == 63) {
            return url_safe ? '_' : '/';
        }
        return kAlphabet[value];
    };
    std::string out;
    out.reserve(((bytes.size() + 2) / 3) * 4);
    for (usize i = 0; i < bytes.size(); i += 3) {
        const usize remaining = bytes.size() - i;
        const u32 first = bytes[i];
        const u32 second = remaining > 1 ? bytes[i + 1] : 0u;
        const u32 third = remaining > 2 ? bytes[i + 2] : 0u;
        out.push_back(pick(first >> 2));
        out.push_back(pick(((first & 0x3u) << 4) | (second >> 4)));
        out.push_back(remaining > 1 ? pick(((second & 0xFu) << 2) | (third >> 6)) : '=');
        out.push_back(remaining > 2 ? pick(third & 0x3Fu) : '=');
    }
    return out;
}

bool base64_decode(std::string_view text, std::vector<u8>& out, DecodeError* error) {
    return base64_decode(text, out, Base64Alphabet::Standard, error);
}

bool base64_decode(std::string_view text, std::vector<u8>& out, Base64Alphabet alphabet,
                   DecodeError* error) {
    const bool url_safe = alphabet == Base64Alphabet::UrlSafe;
    out.clear();
    if (error != nullptr) {
        error->offset = 0;
    }
    if (text.size() % 4 != 0) {
        return fail(error, text.size());
    }
    usize padding = 0;
    if (!text.empty() && text.back() == '=') {
        ++padding;
        if (text.size() >= 2 && text[text.size() - 2] == '=') {
            ++padding;
        }
    }
    const usize body = text.size() - padding;
    for (usize i = 0; i < body; ++i) {
        if (value_of(text[i], url_safe) < 0) {
            return fail(error, i);
        }
    }
    // Padding is only legal in the final group, and the unused bits of
    // the last real character must be zero (canonical form).
    for (usize i = body; i < text.size(); ++i) {
        if (text[i] != '=') {
            return fail(error, i);
        }
    }
    if (padding == 1 && body >= 1 && (value_of(text[text.size() - 2], url_safe) & 0x3) != 0) {
        return fail(error, body - 1);
    }
    if (padding == 2 && body >= 1 && (value_of(text[text.size() - 3], url_safe) & 0xF) != 0) {
        return fail(error, body - 1);
    }

    out.reserve((text.size() / 4) * 3);
    for (usize i = 0; i < text.size(); i += 4) {
        const int a = value_of(text[i], url_safe);
        const int b = value_of(text[i + 1], url_safe);
        const int c = text[i + 2] == '=' ? 0 : value_of(text[i + 2], url_safe);
        const int d = text[i + 3] == '=' ? 0 : value_of(text[i + 3], url_safe);
        out.push_back(static_cast<u8>((a << 2) | (b >> 4)));
        if (text[i + 2] != '=') {
            out.push_back(static_cast<u8>(((b & 0xF) << 4) | (c >> 2)));
        }
        if (text[i + 3] != '=') {
            out.push_back(static_cast<u8>(((c & 0x3) << 6) | d));
        }
    }
    return true;
}

std::string hex_encode(std::span<const u8> bytes, bool uppercase) {
    constexpr char kLower[] = "0123456789abcdef";
    constexpr char kUpper[] = "0123456789ABCDEF";
    const char* digits = uppercase ? kUpper : kLower;
    std::string out;
    out.reserve(bytes.size() * 2);
    for (const u8 byte : bytes) {
        out.push_back(digits[byte >> 4]);
        out.push_back(digits[byte & 0xFu]);
    }
    return out;
}

std::string base32_encode(std::span<const u8> bytes) {
    constexpr char kAlphabet[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZ234567";
    std::string out;
    out.reserve(((bytes.size() + 4) / 5) * 8);
    for (usize i = 0; i < bytes.size(); i += 5) {
        const usize remaining = std::min<usize>(5, bytes.size() - i);
        u64 buffer = 0;
        for (usize b = 0; b < 5; ++b) {
            buffer = (buffer << 8) | (b < remaining ? bytes[i + b] : 0u);
        }
        const int chars = static_cast<int>(remaining * 8 / 5 + (remaining * 8 % 5 != 0 ? 1 : 0));
        for (int c = 0; c < 8; ++c) {
            if (c < chars) {
                const int shift = 35 - 5 * c;
                out.push_back(kAlphabet[(buffer >> shift) & 0x1Fu]);
            } else {
                out.push_back('=');
            }
        }
    }
    return out;
}

bool base32_decode(std::string_view text, std::vector<u8>& out, DecodeError* error) {
    out.clear();
    if (error != nullptr) {
        error->offset = 0;
    }
    if (text.size() % 8 != 0) {
        return fail(error, text.size());
    }
    const auto value_of32 = [](char c) {
        if (c >= 'A' && c <= 'Z') {
            return c - 'A';
        }
        if (c >= '2' && c <= '7') {
            return c - '2' + 26;
        }
        return -1;
    };
    for (usize group = 0; group < text.size(); group += 8) {
        const bool last_group = group + 8 == text.size();
        usize padding = 0;
        int values[8] = {0, 0, 0, 0, 0, 0, 0, 0};
        for (usize k = 0; k < 8; ++k) {
            const char c = text[group + k];
            if (c == '=') {
                if (!last_group) {
                    return fail(error, group + k);
                }
                ++padding;
                continue;
            }
            if (padding > 0) {
                return fail(error, group + k);
            }
            const int value = value_of32(c);
            if (value < 0) {
                return fail(error, group + k);
            }
            values[k] = value;
        }
        if (padding != 0 && padding != 1 && padding != 3 && padding != 4 && padding != 6) {
            return fail(error, group + 8 - padding);
        }
        const int meaningful = 8 - static_cast<int>(padding);
        const int data_bytes = meaningful * 5 / 8;
        const int total_bits = meaningful * 5;
        const int unused_bits = total_bits - data_bytes * 8;
        if (meaningful > 0 && unused_bits > 0 &&
            (values[meaningful - 1] & ((1 << unused_bits) - 1)) != 0) {
            return fail(error, group + static_cast<usize>(meaningful) - 1);
        }
        u64 buffer = 0;
        for (int k = 0; k < 8; ++k) {
            buffer = (buffer << 5) | static_cast<u64>(values[k]);
        }
        for (int b = 0; b < data_bytes; ++b) {
            const int shift = 32 - 8 * b;
            out.push_back(static_cast<u8>((buffer >> shift) & 0xFFu));
        }
    }
    return true;
}

std::string percent_encode(std::string_view text) {
    constexpr char kDigits[] = "0123456789ABCDEF";
    std::string out;
    for (const unsigned char c : text) {
        const bool unreserved = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
                                (c >= '0' && c <= '9') || c == '-' || c == '_' || c == '.' ||
                                c == '~';
        if (unreserved) {
            out.push_back(static_cast<char>(c));
        } else {
            out.push_back('%');
            out.push_back(kDigits[c >> 4]);
            out.push_back(kDigits[c & 0xFu]);
        }
    }
    return out;
}

bool percent_decode(std::string_view text, std::string& out, DecodeError* error) {
    out.clear();
    if (error != nullptr) {
        error->offset = 0;
    }
    for (usize i = 0; i < text.size(); ++i) {
        if (text[i] != '%') {
            out.push_back(text[i]);
            continue;
        }
        if (i + 2 >= text.size()) {
            return fail(error, i);
        }
        const int hi = hex_value(text[i + 1]);
        const int lo = hex_value(text[i + 2]);
        if (hi < 0 || lo < 0) {
            return fail(error, i);
        }
        out.push_back(static_cast<char>((hi << 4) | lo));
        i += 2;
    }
    return true;
}

bool hex_decode(std::string_view text, std::vector<u8>& out, DecodeError* error) {
    out.clear();
    if (error != nullptr) {
        error->offset = 0;
    }
    if (text.size() % 2 != 0) {
        return fail(error, text.size() - 1);
    }
    out.reserve(text.size() / 2);
    for (usize i = 0; i < text.size(); i += 2) {
        const int hi = hex_value(text[i]);
        if (hi < 0) {
            return fail(error, i);
        }
        const int lo = hex_value(text[i + 1]);
        if (lo < 0) {
            return fail(error, i + 1);
        }
        out.push_back(static_cast<u8>((hi << 4) | lo));
    }
    return true;
}

} // namespace whale::radix

// ==== Endian.cpp (merged into Math) ====

// Header-only inline implementations; this translation unit exists
// so the library has a source file like its siblings and so the
// header is compiled standalone in TU isolation.

// ==== Bits.cpp (merged into Math) ====


namespace whale::bits {

void BitSet::resize(usize bit_count, bool fill) {
    const usize words_needed = word_count_for(bit_count);
    if (words_needed > words_.size()) {
        words_.resize(words_needed, fill ? ~u64{0} : u64{0});
    } else if (words_needed < words_.size()) {
        words_.resize(words_needed);
    }
    if (fill && bit_count > bit_count_) {
        for (usize i = bit_count_; i < bit_count; ++i) {
            words_[i / 64] |= u64{1} << (i % 64);
        }
    }
    bit_count_ = bit_count;
    if (bit_count_ % 64 != 0 && !words_.empty()) {
        const u64 last_mask = (u64{1} << (bit_count_ % 64)) - 1u;
        words_.back() &= last_mask;
    }
}

bool BitSet::get(usize index) const {
    if (index >= bit_count_) {
        return false;
    }
    return (words_[index / 64] >> (index % 64)) & 1u;
}

void BitSet::set(usize index, bool value) {
    if (index >= bit_count_) {
        return;
    }
    if (value) {
        words_[index / 64] |= u64{1} << (index % 64);
    } else {
        words_[index / 64] &= ~(u64{1} << (index % 64));
    }
}

void BitSet::toggle(usize index) {
    if (index >= bit_count_) {
        return;
    }
    words_[index / 64] ^= u64{1} << (index % 64);
}

void BitSet::flip_all() {
    for (u64& word : words_) {
        word = ~word;
    }
    if (bit_count_ % 64 != 0 && !words_.empty()) {
        const u64 last_mask = (u64{1} << (bit_count_ % 64)) - 1u;
        words_.back() &= last_mask;
    }
}

usize BitSet::count() const {
    usize total = 0;
    for (const u64 word : words_) {
        total += static_cast<usize>(std::popcount(word));
    }
    return total;
}

void BitSet::clear_all() {
    std::fill(words_.begin(), words_.end(), u64{0});
}

BitSet& BitSet::operator&=(const BitSet& other) {
    const usize common = std::min(words_.size(), other.words_.size());
    for (usize i = 0; i < common; ++i) {
        words_[i] &= other.words_[i];
    }
    for (usize i = common; i < words_.size(); ++i) {
        words_[i] = 0;
    }
    return *this;
}

BitSet& BitSet::operator|=(const BitSet& other) {
    const usize common = std::min(words_.size(), other.words_.size());
    for (usize i = 0; i < common; ++i) {
        words_[i] |= other.words_[i];
    }
    if (bit_count_ % 64 != 0 && !words_.empty()) {
        words_.back() &= (u64{1} << (bit_count_ % 64)) - 1u;
    }
    return *this;
}

BitSet& BitSet::operator^=(const BitSet& other) {
    const usize common = std::min(words_.size(), other.words_.size());
    for (usize i = 0; i < common; ++i) {
        words_[i] ^= other.words_[i];
    }
    if (bit_count_ % 64 != 0 && !words_.empty()) {
        words_.back() &= (u64{1} << (bit_count_ % 64)) - 1u;
    }
    return *this;
}

bool BitSet::operator==(const BitSet& other) const {
    return bit_count_ == other.bit_count_ && words_ == other.words_;
}

} // namespace whale::bits

// ==== Swatch.cpp (merged into Math) ====


namespace whale::swatch {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f64 clamp01(f64 value) {
    if (!std::isfinite(value)) {
        return 0.0;
    }
    return std::clamp(value, 0.0, 1.0);
}

u8 quantize_channel(f32 value) {
    const f64 clamped = clamp01(static_cast<f64>(finite_or_zero(value)));
    return static_cast<u8>(std::lround(clamped * 255.0));
}

f64 srgb_decode_channel(u8 byte) {
    const f64 encoded = static_cast<f64>(byte) / 255.0;
    if (encoded <= 0.04045) {
        return encoded / 12.92;
    }
    return std::pow((encoded + 0.055) / 1.055, 2.4);
}

f64 srgb_encode_channel(f64 linear) {
    const f64 clamped = clamp01(linear);
    if (clamped <= 0.0031308) {
        return 12.92 * clamped;
    }
    return 1.055 * std::pow(clamped, 1.0 / 2.4) - 0.055;
}

} // namespace

Rgba8 quantize_round(const Vec3& linear_rgb, f32 alpha) {
    return Rgba8{quantize_channel(linear_rgb.x), quantize_channel(linear_rgb.y),
                 quantize_channel(linear_rgb.z), quantize_channel(alpha)};
}

Rgba8 from_linear_srgb(const Vec3& linear_rgb, f32 alpha) {
    const auto encode = [](f32 value) {
        return static_cast<u8>(std::lround(clamp01(srgb_encode_channel(finite_or_zero(value))) * 255.0));
    };
    return Rgba8{encode(linear_rgb.x), encode(linear_rgb.y), encode(linear_rgb.z),
                 quantize_channel(alpha)};
}

Vec3 reinterpret_linear(const Rgba8& color) {
    return Vec3{static_cast<f32>(color.r) / 255.0f, static_cast<f32>(color.g) / 255.0f,
                static_cast<f32>(color.b) / 255.0f};
}

Vec3 decode_srgb(const Rgba8& color) {
    return Vec3{static_cast<f32>(srgb_decode_channel(color.r)),
                static_cast<f32>(srgb_decode_channel(color.g)),
                static_cast<f32>(srgb_decode_channel(color.b))};
}

Hsv to_hsv(const Rgba8& color) {
    const f64 r = static_cast<f64>(color.r) / 255.0;
    const f64 g = static_cast<f64>(color.g) / 255.0;
    const f64 b = static_cast<f64>(color.b) / 255.0;
    const f64 maximum = std::max({r, g, b});
    const f64 minimum = std::min({r, g, b});
    const f64 delta = maximum - minimum;
    Hsv out;
    out.value = maximum;
    out.saturation = maximum > 0.0 ? delta / maximum : 0.0;
    if (delta <= 0.0) {
        out.hue = 0.0;
    } else if (maximum == r) {
        out.hue = 60.0 * std::fmod((g - b) / delta, 6.0);
    } else if (maximum == g) {
        out.hue = 60.0 * ((b - r) / delta + 2.0);
    } else {
        out.hue = 60.0 * ((r - g) / delta + 4.0);
    }
    if (out.hue < 0.0) {
        out.hue += 360.0;
    }
    return out;
}

Rgba8 from_hsv(const Hsv& hsv, u8 alpha) {
    const f64 saturation = clamp01(hsv.saturation);
    const f64 value = clamp01(hsv.value);
    f64 hue = std::fmod(std::isfinite(hsv.hue) ? hsv.hue : 0.0, 360.0);
    if (hue < 0.0) {
        hue += 360.0;
    }
    const f64 chroma = value * saturation;
    const f64 sector = hue / 60.0;
    const f64 x = chroma * (1.0 - std::abs(std::fmod(sector, 2.0) - 1.0));
    f64 r1 = 0.0;
    f64 g1 = 0.0;
    f64 b1 = 0.0;
    if (sector < 1.0) {
        r1 = chroma; g1 = x;
    } else if (sector < 2.0) {
        r1 = x; g1 = chroma;
    } else if (sector < 3.0) {
        g1 = chroma; b1 = x;
    } else if (sector < 4.0) {
        g1 = x; b1 = chroma;
    } else if (sector < 5.0) {
        r1 = x; b1 = chroma;
    } else {
        r1 = chroma; b1 = x;
    }
    const f64 m = value - chroma;
    const auto byte = [m](f64 channel) {
        return static_cast<u8>(std::lround(clamp01(channel + m) * 255.0));
    };
    return Rgba8{byte(r1), byte(g1), byte(b1), alpha};
}

Rgba8 distinct_color(i32 seed, f64 saturation, f64 value, f64 hue_rotation) {
    constexpr f64 kGoldenRatio = 1.618033988749895;
    f64 hue = std::fmod(static_cast<f64>(seed) * kGoldenRatio *
                            (std::isfinite(hue_rotation) ? hue_rotation : 0.0),
                        360.0);
    if (hue < 0.0) {
        hue += 360.0;
    }
    return from_hsv(Hsv{hue, saturation, value});
}

u32 pack(const Rgba8& color) {
    return (static_cast<u32>(color.r) << 24) | (static_cast<u32>(color.g) << 16) |
           (static_cast<u32>(color.b) << 8) | static_cast<u32>(color.a);
}

Rgba8 unpack(u32 packed) {
    return Rgba8{static_cast<u8>((packed >> 24) & 0xFFu), static_cast<u8>((packed >> 16) & 0xFFu),
                 static_cast<u8>((packed >> 8) & 0xFFu), static_cast<u8>(packed & 0xFFu)};
}

Rgba8 lerp(const Rgba8& from, const Rgba8& to, f64 t) {
    const f64 clamped = clamp01(t);
    const auto channel = [&](u8 a, u8 b) {
        return static_cast<u8>(std::lround(static_cast<f64>(a) +
                                           (static_cast<f64>(b) - static_cast<f64>(a)) * clamped));
    };
    return Rgba8{channel(from.r, to.r), channel(from.g, to.g), channel(from.b, to.b),
                 channel(from.a, to.a)};
}

} // namespace whale::swatch

