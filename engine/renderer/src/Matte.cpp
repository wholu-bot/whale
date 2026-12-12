#include "whale/matte/Matte.h"

#include <algorithm>
#include <cmath>

namespace whale::matte {
namespace {

constexpr f32 kPi = 3.14159265358979323846f;

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 saturate01(f32 value) { return std::clamp(finite_or_zero(value), 0.0f, 1.0f); }

// Perceptual material roughness in [0, 1]; zero is kept (see the header).
f32 clean_roughness(f32 roughness) { return std::clamp(finite_or_zero(roughness), 0.0f, 1.0f); }

Vec3 clean_albedo(const Vec3& albedo) {
    return {finite_or_zero(albedo.x), finite_or_zero(albedo.y), finite_or_zero(albedo.z)};
}

Vec3 clean_result(const Vec3& value) {
    return {finite_or_zero(value.x), finite_or_zero(value.y), finite_or_zero(value.z)};
}

f32 pow5(f32 value) {
    const f32 squared = value * value;
    return squared * squared * value;
}

// The signed view-light cosine, clamped into [-1, 1] rather than saturated.
f32 clean_vo_l(f32 vo_l) { return std::clamp(finite_or_zero(vo_l), -1.0f, 1.0f); }

} // namespace

Vec3 gotanda(const Vec3& albedo, f32 roughness, f32 no_v, f32 no_l, f32 vo_h) {
    const f32 r = clean_roughness(roughness);
    const f32 nov = saturate01(no_v);
    const f32 nol = saturate01(no_l);
    const f32 voh = saturate01(vo_h);
    const Vec3 color = clean_albedo(albedo);

    const f32 a = r * r;
    const f32 a2 = a * a;
    const f32 vo_l = 2.0f * voh * voh - 1.0f;
    const f32 cos_ri = vo_l - nov * nol;

    const f32 a2_13 = a2 + 1.36053f;
    const f32 fr = (1.0f - (0.542026f * a2 + 0.303573f * a) / a2_13) *
                   (1.0f - std::pow(1.0f - nov, 5.0f - 4.0f * a2) / a2_13) *
                   ((-0.733996f * a2 * a + 1.50912f * a2 - 1.16402f * a) *
                        std::pow(1.0f - nov, 1.0f + 1.0f / (39.0f * a2 * a2 + 1.0f)) +
                    1.0f);
    const f32 lm = (std::fmax(1.0f - 2.0f * a, 0.0f) * (1.0f - pow5(1.0f - nol)) +
                    std::fmin(2.0f * a, 1.0f)) *
                   (1.0f - 0.5f * a * (nol - 1.0f)) * nol;
    const f32 vd = (a2 / ((a2 + 0.09f) * (1.31072f + 0.995584f * nov))) *
                   (1.0f - std::pow(1.0f - nol,
                                     (1.0f - 0.3726732f * nov * nov) /
                                         (0.188566f + 0.38841f * nov)));
    const f32 bp = cos_ri < 0.0f ? 1.4f * nov * nol * cos_ri : cos_ri;
    const f32 lobe = (21.0f / 20.0f) * (1.0f - 0.04f) * (fr * lm + vd + bp);

    // The fitted bracket dips slightly below zero at grazing back-scatter;
    // saturate the lobe (not the albedo) so the BRDF stays physical there.
    const f32 clamped = std::fmax(finite_or_zero(lobe), 0.0f);
    return clean_result(color * (clamped / kPi));
}

Vec3 eon(const Vec3& albedo, f32 roughness, f32 no_v, f32 no_l, f32 vo_l) {
    const f32 r = clean_roughness(roughness);
    const f32 nov = saturate01(no_v);
    const f32 nol = saturate01(no_l);
    const f32 vol = clean_vo_l(vo_l);
    const Vec3 color = clean_albedo(albedo);

    // Albedo inversion: the effective reflectance the shaping below acts on,
    // lifted slightly at roughness so smooth and rough read the same colour.
    const Vec3 rho = color * (Vec3{1.0f, 1.0f, 1.0f} +
                              (Vec3{0.189468f, 0.189468f, 0.189468f} - color * 0.189468f) * r);

    const f32 s = vol - nov * nol;
    const f32 s_over_t = std::fmax(s / std::fmax(1.0e-6f, std::fmax(nov, nol)), s);
    constexpr f32 kConstant1 = 0.5f - 2.0f / (3.0f * kPi);
    const f32 af = 1.0f - r * (1.0f - 1.0f / (1.0f + kConstant1));
    const f32 f_ss = af * (1.0f + r * s_over_t);

    constexpr f32 kG1 = 0.262048f;
    const f32 g_over_pi_v = kG1 - kG1 * nov;
    // The view-only shaping of the remainder is the non-reciprocal part.
    const f32 f_ms = 1.0f - af * (1.0f + r * g_over_pi_v);

    const Vec3 bracket{std::fmax(finite_or_zero(f_ss + rho.x * f_ms), 0.0f),
                       std::fmax(finite_or_zero(f_ss + rho.y * f_ms), 0.0f),
                       std::fmax(finite_or_zero(f_ss + rho.z * f_ms), 0.0f)};
    return clean_result(rho * bracket / kPi);
}

Vec3 ggx_rough(const Vec3& albedo, f32 roughness, f32 no_v, f32 no_l, f32 vo_h, f32 no_h,
               f32 retro_weight) {
    const f32 nov = saturate01(no_v);
    const f32 nol = saturate01(no_l);
    const f32 voh = saturate01(vo_h);
    // Saturated for symmetry with the other cosines; this form does not use it.
    (void)saturate01(no_h);
    const f32 r = clean_roughness(roughness);
    const f32 weight = saturate01(retro_weight);

    const f32 vo_l = 2.0f * voh * voh - 1.0f;
    return eon(albedo, r * 0.4f * weight, nov, nol, vo_l);
}

} // namespace whale::matte
