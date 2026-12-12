#include "whale/moment/Moment.h"

#include <algorithm>
#include <cmath>

namespace whale::moment {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

Vec3 finite_or_zero_vec(const Vec3& value) {
    return {finite_or_zero(value.x), finite_or_zero(value.y), finite_or_zero(value.z)};
}

// A lobe with every field read through the non-finite fence, so no operator
// below has to ask whether its input is sane.
LobeStatistic cleaned(const LobeStatistic& lobe) {
    return {finite_or_zero_vec(lobe.mean), finite_or_zero_vec(lobe.energy),
            finite_or_zero(lobe.sigma)};
}

// The z that completes a projected mean (x, y) to a unit vector, on the side
// `sign_source` indicates. The radicand clamps at zero, so a projection longer
// than unit lands on the horizon instead of turning non-finite. A sign source
// of exactly zero (a mean on the horizon) rebuilds to the positive side --
// unless the projection vanishes too, in which case the zero mean stays zero.
f32 rebuilt_z(f32 sign_source, f32 xy_length_squared) {
    const f32 radicand = std::max(0.0f, 1.0f - xy_length_squared);
    const f32 root = std::sqrt(radicand);
    if (sign_source < 0.0f) {
        return -root;
    }
    if (sign_source > 0.0f) {
        return root;
    }
    return xy_length_squared > 0.0f ? root : 0.0f;
}

} // namespace

f32 roughness_to_variance(f32 roughness) {
    const f64 clamped =
        std::clamp(static_cast<f64>(finite_or_zero(roughness)), 0.0, 0.999);
    const f64 raised = std::pow(clamped, 1.1);
    return static_cast<f32>(raised / (1.0 - raised));
}

f32 variance_to_roughness(f32 variance) {
    const f64 value = static_cast<f64>(finite_or_zero(variance));
    if (!(value > 0.0)) {
        return 0.0f;
    }
    const f64 ratio = value / (1.0 + value);
    return static_cast<f32>(std::pow(ratio, 1.0 / 1.1));
}

LobeStatistic null_lobe() { return LobeStatistic{}; }

LobeStatistic dirac_lobe(const Vec3& direction) {
    return {finite_or_zero_vec(direction), Vec3{1.0f, 1.0f, 1.0f}, 0.0f};
}

LobeStatistic opposite_lobe(const LobeStatistic& lobe) {
    const LobeStatistic in = cleaned(lobe);
    return {Vec3{-in.mean.x, -in.mean.y, -in.mean.z}, in.energy, in.sigma};
}

LobeStatistic reflected_lobe(const LobeStatistic& incoming, const Vec3& interface_fdg,
                             f32 interface_roughness) {
    const LobeStatistic in = cleaned(incoming);
    const Vec3 fdg = finite_or_zero_vec(interface_fdg);
    return {{-in.mean.x, -in.mean.y, in.mean.z}, in.energy * fdg,
            in.sigma + roughness_to_variance(interface_roughness)};
}

LobeStatistic refracted_lobe(const LobeStatistic& incoming, const Vec3& interface_fdg,
                             f32 interface_roughness, f32 interface_eta12) {
    const LobeStatistic in = cleaned(incoming);
    const Vec3 fdg = finite_or_zero_vec(interface_fdg);
    f32 eta = finite_or_zero(interface_eta12);
    if (!(eta > 0.0f)) {
        eta = 1.0f;
    }
    const f32 out_x = -in.mean.x * eta;
    const f32 out_y = -in.mean.y * eta;
    const f32 out_z = rebuilt_z(-in.mean.z, out_x * out_x + out_y * out_y);
    // No directional scaling of the interface variance: the stated convention
    // in the module note, kept here as a plain unit factor.
    constexpr f32 kDirectionalScale = 1.0f;
    return {{out_x, out_y, out_z}, in.energy * (Vec3{1.0f, 1.0f, 1.0f} - fdg),
            in.sigma / eta + roughness_to_variance(kDirectionalScale * interface_roughness)};
}

LobeStatistic transmitted_lobe(const LobeStatistic& incoming, const Vec3& optical_depth) {
    const LobeStatistic in = cleaned(incoming);
    const Vec3 tau = finite_or_zero_vec(optical_depth);
    const Vec3 attenuation{static_cast<f32>(std::exp(-static_cast<f64>(tau.x))),
                           static_cast<f32>(std::exp(-static_cast<f64>(tau.y))),
                           static_cast<f32>(std::exp(-static_cast<f64>(tau.z)))};
    return {-in.mean, in.energy * attenuation, in.sigma};
}

LobeStatistic weighted_lobe(const LobeStatistic& lobe, f32 weight) {
    const LobeStatistic in = cleaned(lobe);
    const f32 w = finite_or_zero(weight);
    const f32 out_x = in.mean.x * w;
    const f32 out_y = in.mean.y * w;
    const f32 out_z = rebuilt_z(in.mean.z, out_x * out_x + out_y * out_y);
    return {{out_x, out_y, out_z}, in.energy * w, in.sigma * w};
}

LobeStatistic horizontal_mix_lobes(const LobeStatistic& first, const LobeStatistic& second,
                                   f32 mix) {
    const LobeStatistic a = cleaned(first);
    const LobeStatistic b = cleaned(second);
    const f32 t = finite_or_zero(mix);
    const f32 out_x = a.mean.x + (b.mean.x - a.mean.x) * t;
    const f32 out_y = a.mean.y + (b.mean.y - a.mean.y) * t;
    const f32 lerped_z = a.mean.z + (b.mean.z - a.mean.z) * t;
    const f32 out_z = rebuilt_z(lerped_z, out_x * out_x + out_y * out_y);
    return {{out_x, out_y, out_z}, a.energy + (b.energy - a.energy) * t,
            a.sigma + (b.sigma - a.sigma) * t};
}

} // namespace whale::moment
