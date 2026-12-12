#include "whale/spherecap/SphereCap.h"

#include <algorithm>
#include <cmath>

namespace whale::spherecap {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

// The signed direction cosines: clamped into [-1, 1], never saturated at
// zero -- a centre direction below the horizon is a legitimate input here.
f32 clean_cosine(f32 value) { return std::clamp(finite_or_zero(value), -1.0f, 1.0f); }

f32 saturate01(f32 value) {
    if (std::isnan(value)) {
        return 0.0f;
    }
    return std::clamp(value, 0.0f, 1.0f);
}

f32 clean_sin_alpha(f32 value) { return std::clamp(finite_or_zero(value), 0.0f, 1.0f); }

// Reciprocal half-vector length from `vo_l`. At `vo_l = -1` the view and
// light directions cancel and the half-vector is undefined; the reciprocal
// reads as zero so the derived cosines read as zero with it.
f32 inv_len_h(f32 vo_l) {
    const f32 length_sq = 2.0f + 2.0f * vo_l;
    if (!(length_sq > 0.0f)) {
        return 0.0f;
    }
    return 1.0f / std::sqrt(length_sq);
}

bool frame_finite(const Frame& frame) {
    return std::isfinite(frame.no_l) && std::isfinite(frame.no_v) && std::isfinite(frame.vo_l) &&
           std::isfinite(frame.no_h) && std::isfinite(frame.vo_h);
}

Frame make_frame(f32 no_v, f32 no_l, f32 vo_l) {
    Frame frame;
    frame.no_l = clean_cosine(no_l);
    frame.no_v = clean_cosine(no_v);
    frame.vo_l = clean_cosine(vo_l);
    const f32 inv = inv_len_h(frame.vo_l);
    frame.no_h = saturate01((frame.no_l + frame.no_v) * inv);
    frame.vo_h = saturate01(inv + inv * frame.vo_l);
    return frame;
}

} // namespace

Frame point_frame(f32 no_v, f32 no_l, f32 vo_l) { return make_frame(no_v, no_l, vo_l); }

Frame sphere_cap_frame(f32 no_v, f32 no_l, f32 vo_l, f32 sin_alpha, bool newton_iteration) {
    const f32 sine = clean_sin_alpha(sin_alpha);
    const Frame point = make_frame(no_v, no_l, vo_l);
    if (!(sine > 0.0f)) {
        return point;
    }

    const f32 nov = point.no_v;
    const f32 nol = point.no_l;
    const f32 vol = point.vo_l;
    const f32 cos_alpha = std::sqrt(std::max(0.0f, 1.0f - sine * sine));

    // Cosine between the perfect-reflection direction and the centre
    // direction: `2*NoL*NoV - VoL` is `R . L` for `R = 2*NoV*N - V`.
    const f32 ro_l = 2.0f * nol * nov - vol;
    if (ro_l >= cos_alpha) {
        // The reflection direction is inside the cap: `NoH = 1` is
        // reachable. The centre light cosines stay (see the header).
        Frame frame = point;
        frame.no_h = 1.0f;
        frame.vo_h = std::fabs(nov);
        return frame;
    }

    // Sine of the angle between the reflection and centre directions. Near
    // zero (reflection antipodal to the centre) the rotation direction is
    // undefined and the closed form divides by it; leave the point frame.
    const f32 sin_ro_l = std::sqrt(std::max(0.0f, 1.0f - ro_l * ro_l));
    if (!(sin_ro_l > 1.0e-6f)) {
        return point;
    }
    const f32 r_inv_length_t = sine / sin_ro_l;

    // The rotation direction's normal/view components, scaled by the sine
    // of the angular radius: `T` is the reflection direction made
    // perpendicular to the centre direction and normalised, so `N . T` is
    // `(NoV - RoL*NoL) / sin(angle(R, L))` and likewise for `V`.
    f32 no_tr = r_inv_length_t * (nov - ro_l * nol);
    f32 vo_tr = r_inv_length_t * (2.0f * nov * nov - 1.0f - ro_l * vol);

    if (newton_iteration) {
        // `|det(N, V, L)|`: the binormal component the plain rotation
        // cannot see. Zero when the three directions are coplanar, in
        // which case the refined step is the plain direction.
        const f32 nx_lo_v = std::sqrt(saturate01(1.0f - nol * nol - nov * nov - vol * vol +
                                                 2.0f * nol * nov * vol));
        const f32 no_br = r_inv_length_t * nx_lo_v;
        const f32 vo_br = r_inv_length_t * nx_lo_v * 2.0f * nov;

        const f32 no_lv_tr = nol * cos_alpha + nov + no_tr;
        const f32 vo_lv_tr = vol * cos_alpha + 1.0f + vo_tr;

        const f32 p = no_br * vo_lv_tr;
        const f32 q = no_lv_tr * vo_lv_tr;
        const f32 s = vo_br * no_lv_tr;

        const f32 x_num = q * (-0.5f * p + 0.25f * vo_br * no_lv_tr);
        const f32 x_denom =
            p * p + s * (s - 2.0f * p) +
            no_lv_tr * ((nol * cos_alpha + nov) * vo_lv_tr * vo_lv_tr +
                        q * (-0.5f * (vo_lv_tr + vol * cos_alpha) - 0.5f));
        const f32 denom_sq = x_denom * x_denom + x_num * x_num;
        if (std::isfinite(x_num) && std::isfinite(x_denom) && denom_sq > 0.0f &&
            std::isfinite(denom_sq)) {
            const f32 two_x1 = 2.0f * x_num / denom_sq;
            const f32 sin_theta = two_x1 * x_denom;
            const f32 cos_theta = 1.0f - two_x1 * x_num;
            const f32 refined_no_tr = cos_theta * no_tr + sin_theta * no_br;
            const f32 refined_vo_tr = cos_theta * vo_tr + sin_theta * vo_br;
            if (std::isfinite(sin_theta) && std::isfinite(cos_theta) &&
                std::isfinite(refined_no_tr) && std::isfinite(refined_vo_tr)) {
                no_tr = refined_no_tr;
                vo_tr = refined_vo_tr;
            }
        }
    }

    const Frame frame = make_frame(nov, nol * cos_alpha + no_tr, vol * cos_alpha + vo_tr);
    // A non-finite candidate (an infeasible cosine triple pushed through
    // the rotation) falls back to the point frame rather than propagating.
    return frame_finite(frame) ? frame : point;
}

f32 sphere_max_no_h(f32 no_v, f32 no_l, f32 vo_l, f32 sin_alpha, bool newton_iteration) {
    return sphere_cap_frame(no_v, no_l, vo_l, sin_alpha, newton_iteration).no_h;
}

} // namespace whale::spherecap
