#include "whale/author/Author.h"

#include <algorithm>
#include <cmath>

namespace whale::author {
namespace {

// The fits' native unit is centimetres, and everything the simulation and the
// projection module work in is millimetres. One place to change it.
constexpr f32 kCmToMm = 10.0f;

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 unit(f32 value) { return std::clamp(finite_or_zero(value), 0.0f, 1.0f); }

f32 positive_or_zero(f32 value) { return std::fmax(finite_or_zero(value), 0.0f); }

// The albedo fit is a straight line, and the path fit is a quintic in the same
// falloff colour. Both are written out as powers rather than Horner'd, because
// the point of the test suite is to compare them against a literal transcript and
// a restructured evaluation would hide a transcription error in the rounding.
f32 falloff_albedo(f32 x) { return 0.906f * x + 0.00004f; }

f32 falloff_path_cm(f32 x) {
    const f32 x2 = x * x;
    const f32 x4 = x2 * x2;
    return 10.39f * x4 * x - 15.18f * x4 + 8.332f * x2 * x - 2.039f * x2 + 0.7279f * x -
           0.0014f;
}

} // namespace

FalloffParameters parameters_from_falloff(f32 falloff_colour) {
    FalloffParameters parameters;
    const f32 falloff = unit(falloff_colour);
    // The fits apply uniformly across the range, including at zero. Special-casing
    // the ends would put a discontinuity in the middle of an authoring curve: an
    // albedo of 0.00004 at a falloff of zero, and 0.000946 at a falloff of one
    // thousandth, are two points on one line, and the author dialing between them
    // should not see a jump.
    const f32 albedo = falloff_albedo(falloff);
    const f32 path_cm = falloff_path_cm(falloff);
    // The quintic dips a hair below zero at the dark end. A negative distance is
    // not a distance, and the modules that consume one already read zero as
    // "absorbs everything", so clamping here is the semantic and not a fudge. It is
    // also the only clamp: the albedo above is not clamped to look tidy, because
    // the fit's zero is not zero and pretending otherwise breaks the curve.
    const f32 path_mm = std::fmax(path_cm, 0.0f) * kCmToMm;
    parameters.surface_albedo = Vec3{albedo, albedo, albedo};
    parameters.diffuse_mean_free_path_mm = Vec3{path_mm, path_mm, path_mm};
    return parameters;
}

f32 path_multiplier(f32 surface_albedo, f32 magic_number) {
    // Light entering perpendicular to the surface, against light entering along
    // the axis the spectral fit was measured along. The ratio is the conversion;
    // the magic number scales it, and is acknowledged as magic by the reference it
    // comes from.
    const f32 perpendicular = tap::scaling_factor(finite_or_zero(surface_albedo),
                                                  tap::Scaling::Perpendicular);
    const f32 searchlight =
        tap::scaling_factor(finite_or_zero(surface_albedo), tap::Scaling::SearchLight);
    if (searchlight <= 0.0f) {
        return 0.0f;
    }
    return finite_or_zero(magic_number) * perpendicular / searchlight;
}

Vec3 path_multiplier(const Vec3& surface_albedo, f32 magic_number) {
    return Vec3{path_multiplier(surface_albedo.x, magic_number),
                path_multiplier(surface_albedo.y, magic_number),
                path_multiplier(surface_albedo.z, magic_number)};
}

f32 simulation_path(f32 diffuse_mean_free_path_mm, f32 surface_albedo, f32 magic_number) {
    return positive_or_zero(diffuse_mean_free_path_mm) *
           path_multiplier(surface_albedo, magic_number);
}

f32 diffuse_path(f32 mean_free_path_mm, f32 surface_albedo, f32 magic_number) {
    const f32 multiplier = path_multiplier(surface_albedo, magic_number);
    if (multiplier <= 0.0f) {
        return 0.0f;
    }
    return positive_or_zero(mean_free_path_mm) / multiplier;
}

Vec3 simulation_path(const Vec3& diffuse_mean_free_path_mm, const Vec3& surface_albedo,
                     f32 magic_number) {
    return Vec3{simulation_path(diffuse_mean_free_path_mm.x, surface_albedo.x, magic_number),
                simulation_path(diffuse_mean_free_path_mm.y, surface_albedo.y, magic_number),
                simulation_path(diffuse_mean_free_path_mm.z, surface_albedo.z, magic_number)};
}

Vec3 diffuse_path(const Vec3& mean_free_path_mm, const Vec3& surface_albedo, f32 magic_number) {
    return Vec3{diffuse_path(mean_free_path_mm.x, surface_albedo.x, magic_number),
                diffuse_path(mean_free_path_mm.y, surface_albedo.y, magic_number),
                diffuse_path(mean_free_path_mm.z, surface_albedo.z, magic_number)};
}

f32 modulate_path(f32 path_mm, f32 surface_opacity) {
    // A mask retracts the profile, and a fully-retracted profile is no profile.
    return positive_or_zero(path_mm) * std::clamp(finite_or_zero(surface_opacity), 0.0f, 1.0f);
}

} // namespace whale::author