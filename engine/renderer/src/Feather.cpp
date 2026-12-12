#include "whale/feather/Feather.h"

#include <algorithm>
#include <cmath>

namespace whale::feather {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

// The transition width in pixels: UE's WidthConst. A non-positive or
// non-finite width has no geometric meaning, so it falls back to the
// source default of 1 pixel rather than widening or collapsing the band.
f32 clean_width(f32 width) {
    return (std::isfinite(width) && width > 0.0f) ? width : 1.0f;
}

} // namespace

f32 antialiased_mask(f32 value, f32 ddx, f32 ddy, f32 threshold, f32 width) {
    const f32 sample = finite_or_zero(value);
    const f32 t = finite_or_zero(threshold);

    // Anchor (Common.ush:1516-1517): sample == threshold makes the whole
    // correction term zero for any positive gradient, so the result is the
    // threshold itself. Returning it directly also keeps the zero-gradient
    // case below from producing 0/0 at the anchor.
    if (sample == t) {
        return std::clamp(t, 0.0f, 1.0f);
    }

    // Chebyshev gradient length (Common.ush:1515).
    const f32 gradient = std::max(std::fabs(finite_or_zero(ddx)), std::fabs(finite_or_zero(ddy)));

    // Zero gradient: the source divides by zero. The limit as the gradient
    // tends to 0+ saturates to a hard step at the threshold, which is the
    // extension implemented here (the anchor itself is handled above).
    const f32 denominator = clean_width(width) * gradient;
    if (!(denominator > 0.0f)) {
        return sample > t ? 1.0f : 0.0f;
    }

    // Core (Common.ush:1516-1517) factored by the width, saturated (1520).
    return std::clamp(t + (sample - t) / denominator, 0.0f, 1.0f);
}

} // namespace whale::feather
