#include "whale/stock/Stock.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace whale::stock {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

struct Curve {
    f32 slope = 0.0f;
    f32 toe_scale = 0.0f;
    f32 shoulder_scale = 0.0f;
    f32 black_clip = 0.0f;
    f32 white_clip = 0.0f;
    f32 toe_match = 0.0f;
    f32 shoulder_match = 0.0f;
    f32 straight_match = 0.0f;
    f32 low_asymptote = 0.0f; // toe segment as log -> -inf, before the floor at zero
    f32 high_asymptote = 0.0f; // shoulder segment as log -> +inf
    bool valid_slope = false;
};

// Solves the match points (see the header). Only called with a positive
// finite slope; the caller handles the degenerate-slope identity fallback.
Curve make_curve(const Params& raw) {
    Curve curve;
    curve.slope = finite_or_zero(raw.slope);
    curve.black_clip = finite_or_zero(raw.black_clip);
    curve.white_clip = finite_or_zero(raw.white_clip);
    const f32 toe = finite_or_zero(raw.toe);
    const f32 shoulder = finite_or_zero(raw.shoulder);
    curve.valid_slope = curve.slope > 0.0f;
    if (!curve.valid_slope) {
        return curve;
    }

    curve.toe_scale = 1.0f + curve.black_clip - toe;
    curve.shoulder_scale = 1.0f + curve.white_clip - shoulder;
    curve.low_asymptote = -curve.black_clip + std::min(0.0f, 2.0f * curve.toe_scale);
    curve.high_asymptote = 1.0f + curve.white_clip - 2.0f * std::min(0.0f, curve.shoulder_scale);

    const f32 log_grey = std::log10(kGreyPoint);
    // Straight-segment solve: grey at the output while on the straight
    // segment. The toe-segment solve below replaces it only when the log
    // ratio it needs is inside (-1, 1) and the toe scale is nonzero.
    const f32 straight_toe_match = (1.0f - toe - kGreyPoint) / curve.slope + log_grey;
    f32 toe_match = straight_toe_match;
    if (toe <= 0.8f && curve.toe_scale != 0.0f) {
        const f32 bt = (kGreyPoint + curve.black_clip) / curve.toe_scale - 1.0f;
        if (bt > -1.0f && bt < 1.0f) {
            toe_match = log_grey - 0.5f * std::log((1.0f + bt) / (1.0f - bt)) * (curve.toe_scale / curve.slope);
        }
    }
    curve.toe_match = toe_match;
    curve.straight_match = (1.0f - toe) / curve.slope - curve.toe_match;
    curve.shoulder_match = shoulder / curve.slope - curve.straight_match;
    return curve;
}

f32 toe_at(const Curve& curve, f32 log_value) {
    if (curve.toe_scale == 0.0f) {
        return -curve.black_clip;
    }
    const f32 exponent = (-2.0f * curve.slope / curve.toe_scale) * (log_value - curve.toe_match);
    return -curve.black_clip + (2.0f * curve.toe_scale) / (1.0f + std::exp(exponent));
}

f32 shoulder_at(const Curve& curve, f32 log_value) {
    if (curve.shoulder_scale == 0.0f) {
        return 1.0f + curve.white_clip;
    }
    const f32 exponent = (2.0f * curve.slope / curve.shoulder_scale) * (log_value - curve.shoulder_match);
    return (1.0f + curve.white_clip) -
           (2.0f * curve.shoulder_scale) / (1.0f + std::exp(exponent));
}

// The blended curve as a function of log10 input, floored at zero. The log
// is clamped far past the float input range so overflow-distance inputs
// still saturate into the branch asymptotes instead of inf * 0 blends.
f32 eval_log(const Curve& curve, f32 log_value) {
    const f32 log_clamped = std::clamp(log_value, -100.0f, 100.0f);
    const f32 straight = curve.slope * (log_clamped + curve.straight_match);
    const f32 toe_branch = log_clamped < curve.toe_match ? toe_at(curve, log_clamped) : straight;
    const f32 shoulder_branch =
        log_clamped > curve.shoulder_match ? shoulder_at(curve, log_clamped) : straight;

    f32 t = 0.0f;
    if (curve.shoulder_match == curve.toe_match) {
        t = log_clamped > curve.toe_match ? 1.0f : 0.0f;
    } else {
        t = std::clamp((log_clamped - curve.toe_match) / (curve.shoulder_match - curve.toe_match), 0.0f, 1.0f);
        if (curve.shoulder_match < curve.toe_match) {
            t = 1.0f - t;
        }
    }
    t = (3.0f - 2.0f * t) * t * t;

    f32 out = 0.0f;
    if (t <= 0.0f) {
        out = toe_branch;
    } else if (t >= 1.0f) {
        out = shoulder_branch;
    } else {
        out = toe_branch + (shoulder_branch - toe_branch) * t;
    }
    if (std::isnan(out)) {
        return 0.0f;
    }
    if (out == std::numeric_limits<f32>::infinity()) {
        return std::isfinite(curve.high_asymptote) ? std::max(0.0f, curve.high_asymptote)
                                                    : std::numeric_limits<f32>::max();
    }
    return std::max(0.0f, out);
}

} // namespace

f32 filmic_curve(f32 linear, const Params& params) {
    const f32 x = std::max(0.0f, finite_or_zero(linear));
    const Curve curve = make_curve(params);
    if (!curve.valid_slope) {
        return x;
    }
    if (x <= 0.0f) {
        const f32 low = std::max(0.0f, curve.low_asymptote);
        return std::isfinite(low) ? low : 0.0f;
    }
    return eval_log(curve, std::log10(x));
}

Vec3 filmic_curve(Vec3 linear, const Params& params) {
    return {filmic_curve(linear.x, params), filmic_curve(linear.y, params),
            filmic_curve(linear.z, params)};
}

f32 filmic_curve_inverse(f32 display, const Params& params) {
    const f32 y = std::max(0.0f, finite_or_zero(display));
    const Curve curve = make_curve(params);
    if (!curve.valid_slope) {
        return y;
    }
    if (y <= 0.0f) {
        return 0.0f;
    }
    const f32 low = std::max(0.0f, curve.low_asymptote);
    if (std::isfinite(low) && y <= low) {
        return 0.0f;
    }

    // Bisection in log10 space over the float-representable decades.
    f32 lo = -45.0f;
    f32 hi = 38.0f;
    if (y <= eval_log(curve, lo)) {
        return std::pow(10.0f, lo);
    }
    if (y >= eval_log(curve, hi)) {
        return std::pow(10.0f, hi);
    }
    for (int i = 0; i < 100; ++i) {
        const f32 mid = lo + 0.5f * (hi - lo);
        if (mid == lo || mid == hi) {
            break;
        }
        if (eval_log(curve, mid) < y) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    const f32 out = std::pow(10.0f, lo + 0.5f * (hi - lo));
    return std::isfinite(out) ? out : std::numeric_limits<f32>::max();
}

Vec3 filmic_curve_inverse(Vec3 display, const Params& params) {
    return {filmic_curve_inverse(display.x, params), filmic_curve_inverse(display.y, params),
            filmic_curve_inverse(display.z, params)};
}

} // namespace whale::stock
