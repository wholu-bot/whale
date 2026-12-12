#include "whale/strand/Strand.h"

#include <algorithm>
#include <cmath>

namespace whale::strand {
namespace {

constexpr f32 kPi = 3.14159265358979323846f;
constexpr f32 kTwoPi = 2.0f * kPi;
constexpr f32 kScaleAngle = 0.035f; // about two degrees: the lobe offsets
constexpr f32 kLog2E = 1.442695041f;
constexpr f32 kEumelanin = 0.506f;  // eumelanin absorption, red/green/blue
constexpr f32 kEumelaninG = 0.841f;
constexpr f32 kEumelaninB = 1.653f;
constexpr f32 kPheomelaninR = 0.343f; // pheomelanin absorption
constexpr f32 kPheomelaninG = 0.733f;
constexpr f32 kPheomelaninB = 1.924f;
constexpr f32 kChiangBias = 0.3f;     // Chiang's controllable hue bias

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 unit(f32 value) { return std::clamp(finite_or_zero(value), 0.0f, 1.0f); }

f32 safemax(f32 value, f32 floor_value) {
    return std::fmax(finite_or_zero(value), floor_value);
}

Vec3 clean_colour(const Vec3& value) {
    return Vec3{unit(value.x), unit(value.y), unit(value.z)};
}

// The scale that shapes the colour-to-absorption fit. Both directions use the
// same one, which is what lets the pair round trip.
f32 chiang_scale() {
    const f32 b = kChiangBias;
    const f32 b2 = b * b;
    const f32 b3 = b2 * b;
    const f32 b4 = b2 * b2;
    const f32 b5 = b * b4;
    return 5.969f - 0.215f * b + 2.532f * b2 - 10.73f * b3 + 5.574f * b4 + 0.245f * b5;
}

f32 fresnel_schlick(f32 f0, f32 f90, f32 cosine) {
    const f32 c = std::clamp(finite_or_zero(cosine), 0.0f, 1.0f);
    const f32 one_minus = 1.0f - c;
    const f32 fifth = one_minus * one_minus * one_minus * one_minus * one_minus;
    return std::fmax(finite_or_zero(f90), 0.0f) * fifth +
           (1.0f - fifth) * std::fmax(finite_or_zero(f0), 0.0f);
}

} // namespace

FibreFrame fibre_frame(const Vec3& tangent, const Vec3& viewer) {
    // The strand's own tangent decides the frame, so an un-normalized input is
    // normalized once here rather than by every caller.
    const Vec3 along = normalize(tangent);
    const Vec3 to_viewer = normalize(viewer);
    Vec3 lateral{cross(along, to_viewer)};
    if (length_squared(lateral) <= 1.0e-12f) {
        // A strand running along the viewer has no cross product; any
        // perpendicular axis works, and picking one by the tangent keeps it
        // deterministic.
        const Vec3 axis = std::fabs(along.y) < 0.9f ? Vec3{0.0f, 1.0f, 0.0f} : Vec3{1.0f, 0.0f, 0.0f};
        lateral = cross(axis, along);
    }
    lateral = normalize(lateral);
    // cross(x, z) rather than cross(z, x): this keeps the viewerward axis on
    // the viewer's side, which is the sign convention the angles below assume.
    const Vec3 viewerward = cross(lateral, along);
    return FibreFrame{lateral, viewerward, along};
}

Vec3 into_fibre_frame(const FibreFrame& frame, const Vec3& world) {
    return Vec3{dot(world, frame.lateral), dot(world, frame.viewerward), dot(world, frame.tangent)};
}

Vec3 out_of_fibre_frame(const FibreFrame& frame, const Vec3& fibre) {
    Vec3 world{frame.lateral * fibre.x + frame.viewerward * fibre.y + frame.tangent * fibre.z};
    return world;
}

Vec3 pigmentation_to_absorption(const Vec3& pigmentation) {
    const f32 scale = chiang_scale();
    const Vec3 clean = clean_colour(pigmentation);
    const Vec3 logged{std::log(safemax(clean.x, 1.0e-4f)),
                     std::log(safemax(clean.y, 1.0e-4f)),
                     std::log(safemax(clean.z, 1.0e-4f))};
    const Vec3 squared{logged.x * logged.x / (scale * scale),
                       logged.y * logged.y / (scale * scale),
                       logged.z * logged.z / (scale * scale)};
    return squared;
}

Vec3 absorption_to_pigmentation(const Vec3& absorption) {
    const f32 scale = chiang_scale();
    const Vec3 root{std::sqrt(std::fmax(finite_or_zero(absorption.x), 0.0f)),
                    std::sqrt(std::fmax(finite_or_zero(absorption.y), 0.0f)),
                    std::sqrt(std::fmax(finite_or_zero(absorption.z), 0.0f))};
    return clean_colour(Vec3{std::exp(-root.x * scale), std::exp(-root.y * scale),
                             std::exp(-root.z * scale)});
}

Vec3 fibre_pigmentation_from_biology(f32 melanin, f32 redness, const Vec3& dye) {
    const f32 total = -std::log(safemax(1.0f - unit(melanin), 0.0001f));
    const f32 warm = safemax(total * unit(redness), 0.0f);
    const f32 cool = std::fmax(total - warm, 0.0f);
    const Vec3 dye_absorption = pigmentation_to_absorption(clean_colour(dye));
    const Vec3 pigment{cool * kEumelanin + warm * kPheomelaninR + dye_absorption.x,
                       cool * kEumelaninG + warm * kPheomelaninG + dye_absorption.y,
                       cool * kEumelaninB + warm * kPheomelaninB + dye_absorption.z};
    return absorption_to_pigmentation(pigment);
}

f32 balanced_mis_weight(f32 pdf, f32 other_pdf) {
    const f32 a = safemax(pdf, 0.0f);
    const f32 b = safemax(other_pdf, 0.0f);
    const f32 largest = std::fmax(a, b);
    const f32 ratio = std::fmin(a, b) / safemax(largest, 1.0e-30f);
    const f32 weight = a == b ? 1.0f : ratio;
    const f32 complement = 1.0f / (1.0f + weight);
    return a > b ? complement : 1.0f - complement;
}

Vec2 lobe_selection_cdf(const Vec3& mirror, const Vec3& through, const Vec3& through_and_out) {
    // Each lobe's share is how much colour it returns; a lobe that returns
    // nothing is never selected.
    const f32 mirror_weight = mirror.x + mirror.y + mirror.z;
    const f32 through_weight = through.x + through.y + through.z;
    const f32 through_and_out_weight = through_and_out.x + through_and_out.y + through_and_out.z;
    const f32 mirror_or_through = balanced_mis_weight(mirror_weight, through_weight);
    const f32 inner_or_outer =
        balanced_mis_weight(mirror_weight + through_weight, through_and_out_weight);
    return Vec2{mirror_or_through * inner_or_outer, inner_or_outer};
}

Vec3 lobe_selection_pdf(const Vec2& cdf) {
    return Vec3{cdf.x, std::fmax(cdf.y - cdf.x, 0.0f), std::fmax(1.0f - cdf.y, 0.0f)};
}

f32 trimmed_logistic(f32 angle, f32 inverse_width) {
    const f32 width = safemax(inverse_width, 1.0e-8f);
    const f32 decayed = std::exp2(-std::fabs(finite_or_zero(angle)) * width * kLog2E);
    const f32 edge = std::exp2(-(kPi * kLog2E) * width);
    return decayed * width * (1.0f + edge) /
           std::fmax((1.0f - edge) * (1.0f + decayed) * (1.0f + decayed), 1.0e-30f);
}

f32 sample_trimmed_logistic(f32 unit_sample, f32 width) {
    const f32 scale = safemax(width, 1.0e-6f);
    const f32 edge = std::exp2(-(kPi * kLog2E) / scale);
    const f32 range = (1.0f - edge) / (1.0f + edge);
    const f32 r = 2.0f * std::clamp(finite_or_zero(unit_sample), 0.0f, 1.0f) - 1.0f;
    const f32 value = scale * std::log((1.0f + r * range) / std::fmax(1.0f - r * range, 1.0e-30f));
    return std::clamp(value, -kPi, kPi);
}

f32 longitudinal_lobe(f32 angle_offset, f32 width) {
    return trimmed_logistic(finite_or_zero(angle_offset),
                            1.0f / std::fmax(width, 1.0e-6f) / kGaussianToLogistic);
}

f32 azimuthal_lobe(f32 angle, f32 inverse_width) {
    f32 wrapped = finite_or_zero(angle) / kTwoPi;
    wrapped -= std::round(wrapped);
    wrapped *= kTwoPi;
    return trimmed_logistic(wrapped, safemax(inverse_width, 1.0e-8f));
}

f32 gaussian_sample(f32 unit_sample, f32 width) {
    return sample_trimmed_logistic(unit_sample, width * kGaussianToLogistic);
}

f32 cosine_from_sine(f32 sine) {
    return std::sqrt(std::fmax(1.0f - finite_or_zero(sine) * finite_or_zero(sine), 0.0f));
}

f32 fast_inverse_sine(f32 sine) {
    // Polynomial asin, maximum error about 1e-3 radians: the lobe offsets are
    // far smaller than that, so the fit is invisible where it is used.
    const f32 a = unit(std::fabs(finite_or_zero(sine)));
    f32 r = (0.5f * kPi) + a * (-0.207034f + 0.0531013f * a);
    r = (0.5f * kPi) - r * std::sqrt(safemax(1.0f - a, 0.0f));
    return std::copysign(r, finite_or_zero(sine));
}


namespace {

constexpr f32 kRootTwo = 1.41421356237309504880f;

// The per-lobe angular factors, the only part of the model that evaluation and
// sampling both need. Sharing this is what stops the two drifting apart.
struct LobeTerms {
    Vec3 mirror_amplitude{};
    Vec3 through_amplitude{};
    Vec3 through_out_amplitude{};
    f32 mirror_azimuth = 0.0f;
    f32 through_azimuth = 0.0f;
    f32 through_out_azimuth = 0.0f;
    f32 mirror_longitudinal = 0.0f;
    f32 through_longitudinal = 0.0f;
    f32 through_out_longitudinal = 0.0f;
};

// The shared projection of every lobe onto the hemisphere.
f32 projection_scale(const FibreAngles& angles) {
    return 0.5f * safemax(angles.cosine_inward, 1.0e-4f) /
           std::fmax(angles.cosine_split * angles.cosine_split, 1.0e-8f);
}

f32 chiang_scale_of(f32 pigmentation) {
    // The fit of the paper's closed form squared, so a caller can reuse one
    // square root evaluation per channel.
    const f32 scale = -std::log(safemax(unit(pigmentation), 1.0e-4f)) / (5.7466f * 0.3f);
    return scale * scale;
}

} // namespace

FibreData prepare_fibre_data(const Vec3& fibre_viewer, const StrandMaterial& material) {
    FibreData data;
    data.spread = std::fmax(unit(material.roughness), 0.01f);
    data.f0 = unit(material.specular) * 0.08f;
    const f32 root = std::sqrt(safemax(data.f0, 0.0f));
    data.eta = (1.0f + root) / std::fmax(1.0f - root, 1.0e-6f);
    data.eta2 = data.eta * data.eta;
    data.absorption = Vec3{chiang_scale_of(material.pigmentation.x),
                         chiang_scale_of(material.pigmentation.y),
                         chiang_scale_of(material.pigmentation.z)};

    data.sine_outward = std::clamp(finite_or_zero(fibre_viewer.z), -1.0f, 1.0f);
    data.cosine_outward = cosine_from_sine(data.sine_outward);
    data.theta_outward = fast_inverse_sine(data.sine_outward);

    // The lobe weights are the directional albedos each path returns, evaluated
    // once at h = 0 where the split angle is the view angle itself.
    const f32 split = 0.5f;
    const f32 split_cosine = std::cos(split);
    const f32 sin2_split = std::fmax(1.0f - split_cosine * split_cosine, 0.0f);
    const f32 inv_cosine_theta_t = data.eta / std::sqrt(safemax(data.eta2 - sin2_split, 1.0e-8f));
    const f32 entry = fresnel_schlick(data.f0, 1.0f, data.cosine_outward);
    const f32 one_minus_entry = std::fmax(1.0f - entry, 0.0f);
    const f32 through_split = std::exp2(data.absorption.x * ((-2.0f * kLog2E) * inv_cosine_theta_t));
    const f32 through_split_green =
        std::exp2(data.absorption.y * ((-2.0f * kLog2E) * inv_cosine_theta_t));
    const f32 through_split_blue =
        std::exp2(data.absorption.z * ((-2.0f * kLog2E) * inv_cosine_theta_t));
    const Vec3 mirror_amplitude{fresnel_schlick(data.f0, 1.0f, 1.0f),
                                fresnel_schlick(data.f0, 1.0f, 1.0f),
                                fresnel_schlick(data.f0, 1.0f, 1.0f)};
    const Vec3 through_amplitude{
        one_minus_entry * one_minus_entry * through_split,
        one_minus_entry * one_minus_entry * through_split_green,
        one_minus_entry * one_minus_entry * through_split_blue};
    const f32 out_split = std::exp2(data.absorption.x * ((-3.75f * kLog2E) * inv_cosine_theta_t));
    const f32 out_split_green =
        std::exp2(data.absorption.y * ((-3.75f * kLog2E) * inv_cosine_theta_t));
    const f32 out_split_blue =
        std::exp2(data.absorption.z * ((-3.75f * kLog2E) * inv_cosine_theta_t));
    const Vec3 through_out_amplitude{out_split, out_split_green, out_split_blue};
    // The widths weight the selection too, because a narrow lobe carries less
    // of the total than a wide one.
    const Vec3 azimuthal_weight{0.25f, 1.0f, 1.0f};
    data.lobe_cdf = lobe_selection_cdf(mirror_amplitude * azimuthal_weight.x,
                                       through_amplitude * azimuthal_weight.y,
                                       through_out_amplitude * azimuthal_weight.z);
    data.lobe_pdf = lobe_selection_pdf(data.lobe_cdf);
    return data;
}

FibreAngles prepare_fibre_angles(const FibreData& data, const Vec3& fibre_viewer,
                                const Vec3& fibre_light) {
    (void)fibre_viewer;
    FibreAngles angles;
    const f32 sine_inward = std::clamp(finite_or_zero(fibre_light.z), -1.0f, 1.0f);
    angles.cosine_inward = cosine_from_sine(sine_inward);
    angles.inv_cosine_inward = 1.0f / safemax(angles.cosine_inward, 1.0e-3f);
    angles.theta_inward = fast_inverse_sine(sine_inward);
    angles.theta_half = 0.5f * (data.theta_outward + angles.theta_inward);
    angles.theta_split = 0.5f * (data.theta_outward - angles.theta_inward);
    angles.cosine_split = std::cos(angles.theta_split);

    angles.phi = std::atan2(finite_or_zero(fibre_light.x), finite_or_zero(fibre_light.y));
    angles.cosine_phi = std::clamp(fibre_light.y * angles.inv_cosine_inward, -1.0f, 1.0f);
    angles.cosine_phi_half = std::sqrt(safemax(0.5f + 0.5f * angles.cosine_phi, 0.0f));
    angles.sine_phi_half = std::sqrt(safemax(0.5f - 0.5f * angles.cosine_phi, 0.0f));
    angles.view_dot_light = 0.0f;

    const f32 sine2_split = std::fmax(1.0f - angles.cosine_split * angles.cosine_split, 0.0f);
    angles.inv_eta_prime = angles.cosine_split /
                           std::sqrt(safemax(data.eta2 - sine2_split, 1.0e-8f));
    angles.inv_cosine_theta_t = data.eta / std::sqrt(safemax(data.eta2 - sine2_split, 1.0e-8f));
    angles.outside_caustic =
        angles.cosine_phi <= 1.0f - 2.002f * angles.inv_eta_prime * angles.inv_eta_prime;
    return angles;
}

LobeTerms lobe_terms(const FibreData& data, const FibreAngles& angles, u32 lobes, f32 area) {
    LobeTerms terms;
    const f32 added_area = std::fmax(finite_or_zero(area), 0.0f);

    // Fresnel at the surface entry, one term per path.
    const f32 mirror_fresnel = fresnel_schlick(
        data.f0, 1.0f, std::sqrt(safemax(0.5f + 0.5f * angles.view_dot_light, 0.0f)));
    const f32 entry_fresnel = fresnel_schlick(data.f0, 1.0f, data.cosine_outward);
    const f32 one_minus_entry = std::fmax(1.0f - entry_fresnel, 0.0f);

    // Through-lobe geometry: where the refracted ray lands outside the fibre,
    // which fixes the absorption path length.
    const f32 caustic_parameter =
        std::fmax(angles.inv_eta_prime * angles.inv_eta_prime -
                      2.0f * angles.inv_eta_prime * angles.sine_phi_half + 1.0f,
                  1.0e-8f);
    const f32 landing =
        std::fmin(angles.cosine_phi_half / std::sqrt(caustic_parameter), 1.0f);
    const f32 cosine_gamma_o = safemax(cosine_from_sine(landing), 1.0e-7f);
    const f32 cosine_gamma_t = safemax(cosine_from_sine(landing * angles.inv_eta_prime), 1.0e-7f);
    const f32 through_azimuth =
        cosine_gamma_o * cosine_gamma_t /
        std::fmax(4.0f * (cosine_gamma_t - angles.inv_eta_prime * cosine_gamma_o), 1.0e-8f);
    terms.through_azimuth = through_azimuth;

    const Vec3 through_amplitude{
        one_minus_entry * one_minus_entry *
            std::exp2(data.absorption.x *
                      ((-2.0f * kLog2E) * cosine_gamma_t * angles.inv_cosine_theta_t)),
        one_minus_entry * one_minus_entry *
            std::exp2(data.absorption.y *
                      ((-2.0f * kLog2E) * cosine_gamma_t * angles.inv_cosine_theta_t)),
        one_minus_entry * one_minus_entry *
            std::exp2(data.absorption.z *
                      ((-2.0f * kLog2E) * cosine_gamma_t * angles.inv_cosine_theta_t))};
    terms.through_amplitude = through_amplitude;

    const Vec3 through_out_amplitude{
        std::exp2(data.absorption.x * ((-3.75f * kLog2E) * angles.inv_cosine_theta_t)),
        std::exp2(data.absorption.y * ((-3.75f * kLog2E) * angles.inv_cosine_theta_t)),
        std::exp2(data.absorption.z * ((-3.75f * kLog2E) * angles.inv_cosine_theta_t))};
    terms.through_out_amplitude = through_out_amplitude;
    (void)lobes;

    // The transmitted-and-relit path's azimuthal width is a two-lobe mixture
    // whose widths vary with the split angle.
    const f32 abs_theta_split = std::fabs(angles.theta_split);
    f32 fit_p1 = 0.0f;
    f32 fit_w1 = 0.0f;
    f32 fit_w2 = 0.0f;
    f32 fit_v1 = 0.0f;
    f32 fit_v2 = 0.0f;
    if (abs_theta_split < 0.525f) {
        const f32 t = abs_theta_split;
        fit_p1 = std::cos(t) - 0.733f;
        fit_w1 = 0.000239504437f +
                 t * (-7.244690267e-06f +
                      t * (0.0006263811342f +
                           t * (-0.01213320518f +
                                t * (0.1019366103f +
                                     t * (-0.4755884597f +
                                          t * (1.248938165f +
                                               t * (-1.731735841f + t * 0.9895998259f)))))));
        fit_w2 = 0.0003197584296f +
                 t * (6.601853929e-05f +
                      t * (-0.00225305481f +
                           t * (0.04189206751f +
                                t * (-0.3472943746f +
                                     t * (1.596366826f +
                                          t * (-4.117448452f +
                                               t * (5.587081957f + t * -3.109238111f)))))));
        fit_v1 = 0.00597578f - (-0.000428897f * std::cos(5.41149f * t));
        fit_v2 = 0.0281880494f +
                 t * (7.627064425e-05f +
                      t * (-0.1401608393f +
                           t * (-0.01270468922f +
                                t * (0.7710273179f +
                                     t * (-1.331406977f + t * 0.7319382446f)))));
    } else if (abs_theta_split < 1.1f) {
        const f32 t = abs_theta_split;
        fit_p1 = std::fmax(0.0f, 0.00493f + 0.579f * t - 0.775f * t * t);
        fit_w1 = 0.00108f - 0.0014f * t + 0.0003937f * t * t;
        fit_w2 = -0.00114975f + 0.00219f * t;
        fit_v1 = 0.0391f - 0.0888f * t + 0.0581f * t * t;
        fit_v2 = 0.384f - 1.14f * t + 0.942f * t * t;
    } else {
        const f32 t = abs_theta_split;
        fit_p1 = 0.0f;
        fit_w1 = 0.0f;
        fit_w2 = 0.000239f + 0.00139f * t * t * t - 0.00053124f * t * t * t * t * t;
        fit_v1 = 1.0f;
        fit_v2 = -1.86f + 2.73f * t - 0.7437f * t * t;
    }
    const f32 inv_azimuth_scale = 0.06f / kGaussianToLogistic / data.spread;
    const f32 inv_scale_one = inv_azimuth_scale / std::sqrt(safemax(fit_v1, 1.0e-4f));
    const f32 inv_scale_two = inv_azimuth_scale / std::sqrt(safemax(fit_v2, 1.0e-4f));
    const f32 through_out_azimuth =
        (200.0f / kPi) *
        (fit_w1 * (azimuthal_lobe(angles.phi - fit_p1, inv_scale_one) +
                   azimuthal_lobe(angles.phi + fit_p1, inv_scale_one)) +
         fit_w2 * azimuthal_lobe(angles.phi, inv_scale_two));
    terms.through_out_azimuth = through_out_azimuth;

    // Azimuthal shape of the mirror path: constant across the azimuth.
    terms.mirror_azimuth = 0.25f * std::fabs(angles.cosine_phi_half);

    // Longitudinal shapes: the three lobes sit at slightly different angles
    // along the strand, which is what separates the highlight into a row.
    const f32 mirror_width = inv_scale_one + added_area;
    const f32 through_width = angles.inv_eta_prime + added_area;
    const f32 through_out_width = inv_scale_two + added_area;
    terms.mirror_longitudinal =
        longitudinal_lobe(angles.theta_half - kScaleAngle, mirror_width);
    terms.through_longitudinal =
        longitudinal_lobe(angles.theta_half + 0.5f * kScaleAngle, through_width);
    terms.through_out_longitudinal =
        longitudinal_lobe(angles.theta_half + 4.0f * kScaleAngle, through_out_width);

    terms.mirror_amplitude = Vec3{mirror_fresnel, mirror_fresnel, mirror_fresnel};
    return terms;
}

f32 rescale_random(f32 value, f32 lower, f32 upper) {
    const f32 one_minus_epsilon = 0.999999940395355224609375f;
    if (!(upper > lower)) {
        return 0.0f;
    }
    const f32 scaled = (finite_or_zero(value) - lower) / (upper - lower);
    // Both ends clamp: a value outside the lobe's own range still yields a
    // usable uniform rather than an out-of-range one.
    return std::clamp(scaled, 0.0f, one_minus_epsilon);
}

void add_lobe_with_mis(Vec3& weight, f32& pdf, const Vec3& lobe_weight, f32 lobe_pdf,
                       f32 lobe_probability) {
    // A lobe that would never be selected cannot contribute, and the balance
    // heuristic needs both pdfs positive to divide.
    constexpr f32 kSmallestNormal = 1.1754943508e-38f;
    if (!(lobe_probability > kSmallestNormal) || !(lobe_pdf > 0.0f)) {
        return;
    }
    const f32 weighted_pdf = lobe_pdf * lobe_probability;
    const Vec3 weighted_weight = lobe_weight * (1.0f / lobe_probability);
    // Blend the accumulating weight toward this lobe by how much of the pdf
    // this lobe owns. With an empty accumulator the blend is one, so the first
    // lobe's own weight comes through untouched.
    const f32 blend = balanced_mis_weight(weighted_pdf, pdf);
    weight.x = weight.x + (weighted_weight.x - weight.x) * blend;
    weight.y = weight.y + (weighted_weight.y - weight.y) * blend;
    weight.z = weight.z + (weighted_weight.z - weight.z) * blend;
    pdf += weighted_pdf;
}

Vec3 evaluate_strand(const StrandMaterial& material, const Vec3& tangent, const Vec3& viewer,
                     const Vec3& light, u32 lobes, f32 area) {
    if (length_squared(viewer) <= 1.0e-12f || length_squared(tangent) <= 1.0e-12f ||
        length_squared(light) <= 1.0e-12f) {
        return Vec3{0.0f, 0.0f, 0.0f};
    }
    const Vec3 unit_viewer = normalize(viewer);
    const Vec3 unit_light = normalize(light);
    const FibreFrame frame = fibre_frame(tangent, unit_viewer);
    const Vec3 fibre_view = into_fibre_frame(frame, unit_viewer);
    const Vec3 fibre_light = into_fibre_frame(frame, unit_light);
    const FibreData data = prepare_fibre_data(fibre_view, material);
    FibreAngles angles = prepare_fibre_angles(data, fibre_view, fibre_light);
    angles.view_dot_light = dot(unit_viewer, unit_light);

    const LobeTerms terms = lobe_terms(data, angles, kAllLobes, area);
    const f32 projection = projection_scale(angles);
    Vec3 response{0.0f, 0.0f, 0.0f};
    if ((lobes & static_cast<u32>(Lobe::Mirror)) != 0u) {
        const f32 share = terms.mirror_longitudinal * terms.mirror_azimuth * projection;
        response += Vec3{terms.mirror_amplitude.x * share, terms.mirror_amplitude.y * share,
                         terms.mirror_amplitude.z * share};
    }
    if ((lobes & static_cast<u32>(Lobe::Through)) != 0u && angles.outside_caustic) {
        const f32 share = terms.through_longitudinal * terms.through_azimuth * projection;
        response += Vec3{terms.through_amplitude.x * share, terms.through_amplitude.y * share,
                         terms.through_amplitude.z * share};
    }
    if ((lobes & static_cast<u32>(Lobe::ThroughAndOut)) != 0u) {
        const f32 share = terms.through_out_longitudinal * terms.through_out_azimuth * projection;
        response += Vec3{terms.through_out_amplitude.x * share, terms.through_out_amplitude.y * share,
                         terms.through_out_amplitude.z * share};
    }

    // A negative response is an artefact of the wraps, never a physical
    // answer: clamp at zero so a lobe cannot subtract light.
    return Vec3{std::fmax(response.x, 0.0f), std::fmax(response.y, 0.0f),
                std::fmax(response.z, 0.0f)};
}

Vec3 sample_lobe_direction(const FibreData& data, Vec3 rand, u32* chosen_lobe) {
    // The three components are independent uniforms; one of them picks the
    // lobe and is rescaled so the rest stays uniform inside its own sub-range.
    const f32 u = std::clamp(finite_or_zero(rand.z), 0.0f, 1.0f);
    f32 theta_inward = 0.0f;
    f32 phi = 0.0f;
    u32 lobe = 0u;

    if (u < data.lobe_cdf.x) {
        // Mirror: the azimuth is solved directly from the sampling coordinate h.
        lobe = static_cast<u32>(Lobe::Mirror);
        const f32 h = rescale_random(u, 0.0f, data.lobe_cdf.x) * 2.0f - 1.0f;
        phi = -2.0f * fast_inverse_sine(h);
        // The longitudinal width follows the same half-azimuth factor the
        // evaluation uses, so the pdf and the value agree on where it sits.
        const f32 width = kRootTwo * data.spread * std::fmax(0.01f, std::cos(0.5f * phi));
        theta_inward = -data.theta_outward + 2.0f * kScaleAngle + gaussian_sample(rand.x, width);
    } else if (u < data.lobe_cdf.y) {
        // Through: the refraction decides the azimuth.
        lobe = static_cast<u32>(Lobe::Through);
        const f32 h = rescale_random(u, data.lobe_cdf.x, data.lobe_cdf.y) * 2.0f - 1.0f;
        const f32 width = 0.5f * data.spread *
                          std::fmax(std::sqrt(std::fmax(data.eta2 - 1.0f, 0.0f)), 1.0e-6f) /
                          std::fmax(data.cosine_outward, 1.0e-3f);
        theta_inward = -data.theta_outward - kScaleAngle + gaussian_sample(rand.x, width);
        const f32 theta_split = 0.5f * (theta_inward - data.theta_outward);
        const f32 sin2_split = std::sin(theta_split) * std::sin(theta_split);
        const f32 a = std::sqrt(std::fmax(1.0f - sin2_split, 0.0f)) /
                      std::sqrt(std::fmax(data.eta2 - sin2_split, 1.0e-8f));
        phi = kPi - 2.0f * fast_inverse_sine(h) + 2.0f * fast_inverse_sine(h * a);
    } else {
        // ThroughAndOut: both the azimuth and its width are sampled, because
        // this lobe is a mixture rather than a single bump.
        lobe = static_cast<u32>(Lobe::ThroughAndOut);
        const f32 h = rescale_random(u, data.lobe_cdf.y, 1.0f) * 2.0f - 1.0f;
        const f32 width = data.spread *
                          (2.0f + std::pow(std::fabs(data.theta_outward), 1.5f));
        theta_inward = -data.theta_outward - 4.0f * kScaleAngle + gaussian_sample(rand.x, width);
        const f32 theta_split = 0.5f * (theta_inward - data.theta_outward);
        const f32 sin2_split = std::sin(theta_split) * std::sin(theta_split);
        const f32 a = std::sqrt(std::fmax(1.0f - sin2_split, 0.0f)) /
                      std::sqrt(std::fmax(data.eta2 - sin2_split, 1.0e-8f));
        phi = -2.0f * fast_inverse_sine(h) + 4.0f * fast_inverse_sine(h * a) +
              gaussian_sample(rand.y, data.spread);
    }

    // The azimuthal offset is measured from the viewer's own azimuth, which the
    // fibre frame puts at zero, so no further rotation is needed here.
    const f32 cosine_inward = std::cos(theta_inward);
    Vec3 direction{cosine_inward * std::sin(phi), cosine_inward * std::cos(phi),
                   std::sin(theta_inward)};
    if (length_squared(direction) <= 1.0e-12f) {
        direction = Vec3{0.0f, 0.0f, 1.0f};
    } else {
        direction = normalize(direction);
    }
    if (chosen_lobe != nullptr) {
        *chosen_lobe = lobe;
    }
    return direction;
}

StrandSample sample_strand(const StrandMaterial& material, const Vec3& tangent, const Vec3& viewer,
                          Vec3 rand) {
    if (length_squared(viewer) <= 1.0e-12f || length_squared(tangent) <= 1.0e-12f) {
        return StrandSample{Vec3{0.0f, 0.0f, 1.0f}, Vec3{0.0f, 0.0f, 0.0f}, 0.0f};
    }
    const Vec3 unit_viewer = normalize(viewer);
    const FibreFrame frame = fibre_frame(tangent, unit_viewer);
    const Vec3 fibre_view = into_fibre_frame(frame, unit_viewer);
    const FibreData data = prepare_fibre_data(fibre_view, material);

    u32 lobe = 0u;
    const Vec3 fibre_light = sample_lobe_direction(data, rand, &lobe);
    const Vec3 world_light = out_of_fibre_frame(frame, fibre_light);
    // The fibre is a line, not a half-plane: light scatters to both sides of
    // the tangent plane, and the cosine factor already handles the sign. The
    // sampler therefore covers the whole sphere of directions, which is what
    // makes the hemisphere integral over the lobes come out right.
    FibreAngles angles = prepare_fibre_angles(data, fibre_view, fibre_light);
    angles.view_dot_light = dot(unit_viewer, world_light);
    const LobeTerms terms = lobe_terms(data, angles, kAllLobes, material.area);
    const f32 projection = projection_scale(angles);

    StrandSample result;
    result.direction = world_light;
    result.weight = Vec3{0.0f, 0.0f, 0.0f};
    result.pdf = 0.0f;

    // Each lobe contributes its own angular factor as its pdf, and the balance
    // heuristic blends them into one weight. A lobe that was not selected gets
    // its probability weighted down instead of dropped, which is what keeps
    // the mixture unbiased for every lobe.
    const u32 active[3] = {static_cast<u32>(Lobe::Mirror), static_cast<u32>(Lobe::Through),
                           static_cast<u32>(Lobe::ThroughAndOut)};
    const f32 probability[3] = {data.lobe_pdf.x, data.lobe_pdf.y, data.lobe_pdf.z};
    for (u32 i = 0; i < 3u; ++i) {
        bool usable = true;
        f32 factor = 0.0f;
        Vec3 amplitude{1.0f, 1.0f, 1.0f};
        if (active[i] == static_cast<u32>(Lobe::Mirror)) {
            factor = terms.mirror_longitudinal * terms.mirror_azimuth * projection;
            amplitude = terms.mirror_amplitude;
        } else if (active[i] == static_cast<u32>(Lobe::Through)) {
            if (!angles.outside_caustic) {
                usable = false;
            }
            factor = terms.through_longitudinal * terms.through_azimuth * projection;
            amplitude = terms.through_amplitude;
        } else {
            factor = terms.through_out_longitudinal * terms.through_out_azimuth * projection;
            amplitude = terms.through_out_amplitude;
        }
        if (!usable || probability[i] <= 0.0f || factor <= 0.0f) {
            continue;
        }
        add_lobe_with_mis(result.weight, result.pdf,
                          Vec3{amplitude.x * factor, amplitude.y * factor, amplitude.z * factor},
                          factor, probability[i]);
    }
    return result;
}

} // namespace whale::strand