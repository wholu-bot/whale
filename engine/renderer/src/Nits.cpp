#include "whale/nits/Nits.h"

#include <algorithm>
#include <cmath>

namespace whale::nits {
namespace {

// ST 2084 constants, written as the defining fractions so no decimal
// transcription can drift: m1 = 2610/4096 * 1/4, m2 = 2523/4096 * 128,
// c1 = 2392/4096 * 32 - 2413/4096 * 32 + 1, c2 = 2413/4096 * 32,
// c3 = 2392/4096 * 32. Every term is an exact binary fraction, so each
// constant is exact in f32.
constexpr f32 kPqM1 = 2610.0f / 4096.0f * 0.25f;
constexpr f32 kPqM2 = 2523.0f / 4096.0f * 128.0f;
constexpr f32 kPqC1 = 2392.0f / 4096.0f * 32.0f - 2413.0f / 4096.0f * 32.0f + 1.0f;
constexpr f32 kPqC2 = 2413.0f / 4096.0f * 32.0f;
constexpr f32 kPqC3 = 2392.0f / 4096.0f * 32.0f;

// BT.2100 HLG constants. `b` and `c` are the values that make the branches
// meet at 1/12 with matching slope: b = 1 - 4a, c = 0.5 - a*log(4a).
constexpr f32 kHlgA = 0.17883277f;
constexpr f32 kHlgB = 0.28466892f;
constexpr f32 kHlgC = 0.559910729529562f;

// Overflow-distance saturation for the HLG pair (see the header): the
// encode log argument stays finite to a linear magnitude of 1e30, and the
// decode exponent saturates at 80 (a code near 14.9), far past any signal.
constexpr f32 kHlgMaxLinearMagnitude = 1.0e30f;
constexpr f32 kHlgMaxDecodedCode = kHlgC + kHlgA * 80.0f;

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 sign_of(f32 value) { return value > 0.0f ? 1.0f : (value < 0.0f ? -1.0f : 0.0f); }

} // namespace

f32 pq_decode_normalized(f32 pq_code) {
    const f32 code = std::clamp(finite_or_zero(pq_code), 0.0f, 1.0f);
    const f32 np = std::pow(code, 1.0f / kPqM2);
    f32 linear = std::max(0.0f, np - kPqC1);
    linear = linear / (kPqC2 - kPqC3 * np);
    return std::pow(linear, 1.0f / kPqM1);
}

f32 pq_decode_nits(f32 pq_code) { return pq_decode_normalized(pq_code) * kPqWhiteNits; }

f32 pq_encode_normalized(f32 linear_normalized) {
    const f32 linear = std::max(finite_or_zero(linear_normalized), 0.0f);
    const f32 lm = std::pow(linear, kPqM1);
    const f32 n = (kPqC1 + kPqC2 * lm) / (1.0f + kPqC3 * lm);
    return std::pow(n, kPqM2);
}

f32 pq_encode_nits(f32 nits) { return pq_encode_normalized(nits / kPqWhiteNits); }

f32 hlg_encode(f32 linear) {
    const f32 value = finite_or_zero(linear);
    const f32 magnitude = std::min(std::fabs(value), kHlgMaxLinearMagnitude);
    f32 out = 0.0f;
    if (magnitude <= 1.0f / 12.0f) {
        out = std::sqrt(3.0f * magnitude);
    } else {
        out = kHlgA * std::log(12.0f * magnitude - kHlgB) + kHlgC;
    }
    return out * sign_of(value);
}

f32 hlg_decode(f32 encoded) {
    const f32 value = finite_or_zero(encoded);
    const f32 magnitude = std::min(std::fabs(value), kHlgMaxDecodedCode);
    f32 out = 0.0f;
    if (magnitude <= 0.5f) {
        out = magnitude * magnitude / 3.0f;
    } else {
        out = (std::exp((magnitude - kHlgC) / kHlgA) + kHlgB) / 12.0f;
    }
    return out * sign_of(value);
}

Vec3 hlg_decode_with_ootf(Vec3 encoded, f32 peak_luminance, f32 system_gamma) {
    const Vec3 linear = hlg_decode(encoded);
    // BT.2020 luminance weights (ITU-R BT.2100).
    const f32 ys = 0.2627f * linear.x + 0.6780f * linear.y + 0.0593f * linear.z;
    if (!(ys > 0.0f)) {
        return Vec3::zero();
    }
    const f32 peak = std::isfinite(peak_luminance) ? std::max(peak_luminance, 0.0f) : 0.0f;
    const f32 gamma = std::isfinite(system_gamma) ? system_gamma : 1.0f;
    const f32 gain = finite_or_zero(peak * std::pow(ys, gamma - 1.0f));
    return linear * gain;
}

Vec3 pq_decode_normalized(Vec3 pq_code) {
    return {pq_decode_normalized(pq_code.x), pq_decode_normalized(pq_code.y),
            pq_decode_normalized(pq_code.z)};
}

Vec3 pq_decode_nits(Vec3 pq_code) {
    return {pq_decode_nits(pq_code.x), pq_decode_nits(pq_code.y), pq_decode_nits(pq_code.z)};
}

Vec3 pq_encode_normalized(Vec3 linear_normalized) {
    return {pq_encode_normalized(linear_normalized.x), pq_encode_normalized(linear_normalized.y),
            pq_encode_normalized(linear_normalized.z)};
}

Vec3 pq_encode_nits(Vec3 nits) {
    return {pq_encode_nits(nits.x), pq_encode_nits(nits.y), pq_encode_nits(nits.z)};
}

Vec3 hlg_encode(Vec3 linear) {
    return {hlg_encode(linear.x), hlg_encode(linear.y), hlg_encode(linear.z)};
}

Vec3 hlg_decode(Vec3 encoded) {
    return {hlg_decode(encoded.x), hlg_decode(encoded.y), hlg_decode(encoded.z)};
}

} // namespace whale::nits
