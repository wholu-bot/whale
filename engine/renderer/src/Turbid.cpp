#include "whale/turbid/Turbid.h"

#include <algorithm>
#include <cmath>

namespace whale::turbid {
namespace {

constexpr f32 kPi = 3.14159265358979323846f;
constexpr f32 kFourPi = 4.0f * kPi;
// Floor on the extinction rate. The analytic integral divides by it, and a
// medium that removes no light at all would otherwise produce 0/0.
constexpr f32 kExtinctionFloor = 1.0e-5f;

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 non_negative(f32 value) { return std::fmax(finite_or_zero(value), 0.0f); }

Vec3 non_negative(const Vec3& value) {
    return Vec3{non_negative(value.x), non_negative(value.y), non_negative(value.z)};
}

f32 unit(f32 value) { return std::clamp(finite_or_zero(value), 0.0f, 1.0f); }

Vec3 unit(const Vec3& value) {
    return Vec3{unit(value.x), unit(value.y), unit(value.z)};
}

} // namespace

Vec3 extinction(const Medium& medium) {
    return Vec3{non_negative(medium.scattering.x) + non_negative(medium.absorption.x),
                non_negative(medium.scattering.y) + non_negative(medium.absorption.y),
                non_negative(medium.scattering.z) + non_negative(medium.absorption.z)};
}

Vec3 scattering_albedo(const Medium& medium) {
    const Vec3 remove = extinction(medium);
    const Vec3 scattered = non_negative(medium.scattering);
    return Vec3{unit(scattered.x / std::fmax(remove.x, 1.0e-30f)),
                unit(scattered.y / std::fmax(remove.y, 1.0e-30f)),
                unit(scattered.z / std::fmax(remove.z, 1.0e-30f))};
}

Vec3 transmittance(const Medium& medium, f32 path_length) {
    const Vec3 remove = extinction(medium);
    const f32 distance = std::fmax(finite_or_zero(path_length), 0.0f);
    return Vec3{std::exp(std::fmax(-remove.x * distance, -60.0f)),
                std::exp(std::fmax(-remove.y * distance, -60.0f)),
                std::exp(std::fmax(-remove.z * distance, -60.0f))};
}

Vec3 scattered_fraction(const Medium& medium, f32 depth) {
    const Vec3 remove = extinction(medium);
    const Vec3 scattered = non_negative(medium.scattering);
    const f32 distance = std::fmax(finite_or_zero(depth), 0.0f);
    // The closed form of integrating scattering along the ray. The ratio is
    // taken against a floored extinction so a medium that removes nothing at
    // all still returns a physically sensible first-order answer.
    const Vec3 optical_depth{remove.x, remove.y, remove.z};
    const Vec3 limit{optical_depth.x, optical_depth.y, optical_depth.z};
    const Vec3 fraction{
        scattered.x * (1.0f - std::exp(std::fmax(-limit.x * distance, -30.0f))) /
            std::fmax(limit.x, kExtinctionFloor),
        scattered.y * (1.0f - std::exp(std::fmax(-limit.y * distance, -30.0f))) /
            std::fmax(limit.y, kExtinctionFloor),
        scattered.z * (1.0f - std::exp(std::fmax(-limit.z * distance, -30.0f))) /
            std::fmax(limit.z, kExtinctionFloor)};
    return Vec3{unit(fraction.x), unit(fraction.y), unit(fraction.z)};
}

Vec3 mean_transmittance_to_light(const Medium& medium, f32 surface_distance) {
    return transmittance(medium, surface_distance);
}

// ---------------------------------------------------------------------------------------------
// Refraction
// ---------------------------------------------------------------------------------------------

Vec2 refraction_offset(const RefractionInputs& inputs) {
    // The view-space normal leans away from the camera by (ior - 1) of its own
    // screen-plane direction; a unit index is no refraction at all.
    const f32 index_difference = std::fmax(finite_or_zero(inputs.ior), 1.0e-4f) - 1.0f;
    if (index_difference <= 0.0f) {
        return Vec2{0.0f, 0.0f};
    }
    const Vec2 view_offset{finite_or_zero(inputs.view_normal.x) * index_difference,
                           finite_or_zero(inputs.view_normal.y) * index_difference};

    // One texel of the refraction buffer, then the user's FOV correction, which
    // is what keeps the bend identical across field-of-view settings instead of
    // widening when the camera is zoomed in.
    const Vec2 view_to_buffer{finite_or_zero(inputs.viewport_size.x) *
                                  finite_or_zero(inputs.inverse_buffer_size.x),
                              finite_or_zero(inputs.viewport_size.y) *
                                  finite_or_zero(inputs.inverse_buffer_size.y)};
    // The per-axis fudge that carries the authored offset scale. The signs
    // differ because the screen axes grow in opposite directions.
    constexpr f32 kOffsetFudge = 0.00023f;
    const Vec2 fov_fix{finite_or_zero(inputs.inverse_tan_half_fov),
                       finite_or_zero(inputs.aspect_ratio) *
                           finite_or_zero(inputs.inverse_tan_half_fov)};
    const Vec2 scale{finite_or_zero(inputs.offset_scale.x), finite_or_zero(inputs.offset_scale.y)};
    return Vec2{view_offset.x * view_to_buffer.x * scale.x * kOffsetFudge * fov_fix.x,
                view_offset.y * view_to_buffer.y * scale.y * -kOffsetFudge * fov_fix.y};
}

f32 refraction_depth_gate(f32 behind_depth, f32 surface_depth, f32 depth_bias) {
    // A soft threshold rather than a hard one: the bend fades out over the bias
    // range so a silhouette does not pop, and the depth in front of the surface
    // contributes nothing at all.
    const f32 bias = finite_or_zero(depth_bias);
    const f32 range = std::clamp(std::fabs(bias) * 0.5f, 0.0f, 50.0f);
    const f32 width = 1.0f / std::fmax(1.0f, range);
    const f32 gate =
        (finite_or_zero(behind_depth) - finite_or_zero(surface_depth)) * width + bias;
    return std::clamp(gate, 0.0f, 1.0f);
}

f32 refraction_thickness_gate(f32 thickness) {
    // A film of water bends far less than a pool of it, so the bend is scaled
    // by the crossed distance. One full thickness unit is full strength.
    constexpr f32 kFullStrengthThickness = 30.0f;
    const f32 crossed = std::fmax(finite_or_zero(thickness), 0.0f);
    return std::clamp(crossed / kFullStrengthThickness, 0.0f, 1.0f);
}

RefractionResult compute_refraction(const RefractionInputs& inputs) {
    RefractionResult result;
    result.sample_uv = inputs.screen_uv;
    result.behind_valid = finite_or_zero(inputs.behind_depth) > finite_or_zero(inputs.surface_depth);

    Vec2 offset = refraction_offset(inputs);

    // Sub-pixel bends are dropped: there is nothing a fetch could show, and the
    // caller can skip the pass entirely. The threshold is one buffer texel.
    const Vec2 texel_size{finite_or_zero(inputs.inverse_buffer_size.x),
                         finite_or_zero(inputs.inverse_buffer_size.y)};
    const bool sub_pixel = std::fabs(offset.x) < texel_size.x && std::fabs(offset.y) < texel_size.y;

    // Depth gate first, then the thickness gate, matching the order the
    // reference applies them in: both are multipliers on the same offset.
    const f32 depth = refraction_depth_gate(inputs.behind_depth, inputs.surface_depth,
                                           inputs.depth_bias);
    const f32 thickness =
        refraction_thickness_gate(inputs.behind_depth - inputs.surface_depth);
    offset.x *= depth * thickness;
    offset.y *= depth * thickness;

    // The sub-pixel test is on the gated offset: a bend the gates would have
    // removed is exactly as unnoticeable as one that never existed.
    result.clipped = sub_pixel || (depth <= 0.0f);
    result.bend = std::sqrt(offset.x * offset.x + offset.y * offset.y);
    if (result.clipped) {
        return result;
    }

    result.sample_uv = Vec2{
        std::clamp(inputs.screen_uv.x + offset.x,
                   std::fmin(finite_or_zero(inputs.uv_min.x), finite_or_zero(inputs.uv_max.x)),
                   std::fmax(finite_or_zero(inputs.uv_min.x), finite_or_zero(inputs.uv_max.x))),
        std::clamp(inputs.screen_uv.y + offset.y,
                   std::fmin(finite_or_zero(inputs.uv_min.y), finite_or_zero(inputs.uv_max.y)),
                   std::fmax(finite_or_zero(inputs.uv_min.y), finite_or_zero(inputs.uv_max.y)))};
    return result;
}

f32 isotropic_phase() { return 1.0f / kFourPi; }

f32 henyey_greenstein_phase(f32 anisotropy, f32 cosine) {
    // The PBRT convention: the cosine is between the direction light travels
    // and the direction it was scattered into, so a positive anisotropy throws
    // light forward and the peak sits at +1.
    const f32 g = std::clamp(finite_or_zero(anisotropy), -0.9999f, 0.9999f);
    const f32 c = std::clamp(finite_or_zero(cosine), -1.0f, 1.0f);
    const f32 numerator = 1.0f - g * g;
    const f32 denominator = 1.0f + g * g - 2.0f * g * c;
    if (denominator <= 0.0f) {
        return 0.0f;
    }
    const f32 value = numerator / (kFourPi * denominator * std::sqrt(denominator));
    return std::fmax(value, 0.0f);
}

f32 schlick_phase_from(f32 k, f32 cosine) {
    // Schlick's rational approximation of the Henyey-Greenstein phase. The
    // forward direction keeps the same shape at a fraction of the cost.
    const f32 parameter = std::clamp(finite_or_zero(k), -0.9999f, 0.9999f);
    const f32 c = std::clamp(finite_or_zero(cosine), -1.0f, 1.0f);
    const f32 factor = 1.0f + parameter * c;
    const f32 squared = factor * factor;
    if (squared <= 0.0f) {
        return 0.0f;
    }
    const f32 value = (1.0f - parameter * parameter) / (kFourPi * squared);
    return std::fmax(value, 0.0f);
}

f32 schlick_phase(f32 anisotropy, f32 cosine) {
    // The mapping that carries a Henyey-Greenstein anisotropy onto Schlick's
    // own parameter. The sign matters because the two forms disagree about
    // which way "forward" is: Schlick's rational peaks at K = -1, so the
    // mapping is negated relative to the raw anisotropy.
    const f32 g = std::clamp(finite_or_zero(anisotropy), -0.9999f, 0.9999f);
    const f32 k = -(1.55f * g - 0.55f * g * g * g);
    return schlick_phase_from(k, cosine);
}

f32 rayleigh_phase(f32 cosine) {
    const f32 c = std::clamp(finite_or_zero(cosine), -1.0f, 1.0f);
    return (3.0f / (16.0f * kPi)) * (1.0f + c * c);
}

f32 sample_henyey_greenstein(f32 anisotropy, f32 unit_sample) {
    const f32 g = std::clamp(finite_or_zero(anisotropy), -0.9999f, 0.9999f);
    const f32 u = std::clamp(finite_or_zero(unit_sample), 1.0e-6f, 1.0f - 1.0e-6f);
    // Isotropic scattering is the uniform-sphere inverse; the general form
    // cancels to it as g goes to zero, but the division by 2g does not, so the
    // branch is explicit.
    if (std::fabs(g) < 1.0e-4f) {
        return 1.0f - 2.0f * u;
    }
    const f32 spread = 1.0f - g * g;
    const f32 scaled = 1.0f - g + 2.0f * u * g;
    if (scaled <= 0.0f) {
        return 0.0f;
    }
    const f32 weighted = spread / scaled;
    const f32 value = (1.0f + g * g - weighted * weighted) / (2.0f * g);
    return std::clamp(value, -1.0f, 1.0f);
}

f32 specular_to_f0(f32 specular) { return std::fmax(finite_or_zero(specular), 0.0f) * 0.08f; }

f32 f0_to_ior(f32 f0) {
    const f32 root = std::sqrt(std::clamp(finite_or_zero(f0), 0.0f, 0.99f));
    return 2.0f / std::fmax(1.0f - root, 1.0e-6f) - 1.0f;
}

f32 ior_to_f0(f32 ior) {
    const f32 n = std::fmax(finite_or_zero(ior), 1.0e-4f);
    const f32 root = (n - 1.0f) / (n + 1.0f);
    return root * root;
}

VolumeResult integrate_medium(const Medium& medium, f32 depth, const Vec3& behind,
                              const VolumeLights& lights, f32 environment_brdf,
                              f32 surface_distance, bool camera_inside) {
    VolumeResult result;
    const f32 visible = std::fmax(finite_or_zero(depth), 0.0f);
    if (visible <= 0.0f) {
        // Nothing between the eye and what is behind: pass it through.
        result.luminance = behind;
        result.transmittance = Vec3{1.0f, 1.0f, 1.0f};
        result.transmittance_to_light = Vec3{1.0f, 1.0f, 1.0f};
        return result;
    }

    const Vec3 remove = extinction(medium);
    const Vec3 optical_depth = remove * visible;
    const Vec3 passes = Vec3{std::exp(std::fmax(-optical_depth.x, -60.0f)),
                             std::exp(std::fmax(-optical_depth.y, -60.0f)),
                             std::exp(std::fmax(-optical_depth.z, -60.0f))};

    // What the medium scatters into the eye, which needs the phase functions:
    // the sun contributes through the anisotropic term evaluated along the
    // refracted ray, everything else through the isotropic one.
    const f32 sun_phase = henyey_greenstein_phase(medium.anisotropy, lights.sun_refracted_cosine);
    const f32 sky_phase = isotropic_phase();
    const Vec3 sun_component =
        Vec3{lights.sun_illuminance.x * lights.sun_shadow * sun_phase,
             lights.sun_illuminance.y * lights.sun_shadow * sun_phase,
             lights.sun_illuminance.z * lights.sun_shadow * sun_phase};
    const Vec3 sky_component = Vec3{lights.sky_illuminance.x * sky_phase,
                                    lights.sky_illuminance.y * sky_phase,
                                    lights.sky_illuminance.z * sky_phase};
    const Vec3 arriving = Vec3{sun_component.x + sky_component.x, sun_component.y + sky_component.y,
                               sun_component.z + sky_component.z};
    const Vec3 scattered = scattered_fraction(medium, visible);

    // The surface Fresnel filters the two parts differently depending on which
    // side the eye is on, because it is the out-scattering toward the eye in
    // one case and the transmittance of the surface in the other.
    const f32 view_weight = std::fmax(finite_or_zero(environment_brdf), 0.0f);
    const f32 outgoing_weight = 1.0f - std::clamp(view_weight, 0.0f, 1.0f);
    Vec3 in_scattered = arriving * scattered;
    Vec3 passed = passes;
    if (camera_inside) {
        in_scattered = in_scattered * 1.0f;
        passed = passed * Vec3{outgoing_weight, outgoing_weight, outgoing_weight};
    } else {
        in_scattered = in_scattered * Vec3{outgoing_weight, outgoing_weight, outgoing_weight};
    }

    // The scene behind the medium is lit on its own, so its own light was
    // attenuated on the way in from the surface rather than from the eye.
    const Vec3 to_light = mean_transmittance_to_light(medium, surface_distance);
    const Vec3 tinted_behind = unit(behind * unit(medium.through_tint)) * to_light;

    result.luminance = Vec3{in_scattered.x + passed.x * tinted_behind.x,
                            in_scattered.y + passed.y * tinted_behind.y,
                            in_scattered.z + passed.z * tinted_behind.z};
    result.transmittance = passed;
    result.transmittance_to_light = Vec3{passed.x * to_light.x, passed.y * to_light.y,
                                        passed.z * to_light.z};
    return result;
}

} // namespace whale::turbid