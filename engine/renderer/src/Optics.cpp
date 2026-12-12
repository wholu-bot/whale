#include "whale/optics/Optics.h"

#include <algorithm>
#include <cmath>

namespace whale::optics {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 safemax(f32 value, f32 floor_value) {
    return std::fmax(finite_or_zero(value), floor_value);
}

} // namespace

f32 circle_of_confusion(const DefocusLens& lens, f32 scene_depth) {
    const f32 distance = safemax(scene_depth, 0.0f);
    const f32 focus = std::fmax(finite_or_zero(lens.focus_distance), 0.0f);
    const f32 aperture = std::fmax(finite_or_zero(lens.aperture), 0.0f);
    const f32 rate = std::fmax(finite_or_zero(lens.depth_blur_rate), 0.0f);
    const f32 cap = std::fmax(finite_or_zero(lens.depth_blur_radius), 0.0f);

    // Focused at infinity, or at the object itself: nothing defocuses. The
    // thin-lens term is exactly zero there, and the depth term is a separate
    // effect that only a finite aperture produces.
    if (focus <= 0.0f) {
        return 0.0f;
    }

    // The thin-lens term. (d - f) / d saturating at one is the whole reason a
    // lens has a finite depth of field: a receding object stops getting bigger.
    const f32 thin_lens = distance > 0.0f ? ((distance - focus) / distance) * aperture : 0.0f;

    // The atmospheric term: a finite aperture defocuses even what is infinitely
    // far away, exponentially ramping in with distance and capped.
    const f32 atmospheric =
        distance > 0.0f ? (1.0f - std::exp2(-distance * rate)) * cap : 0.0f;

    // The far-field blur is whichever is larger; the near-field blur keeps the
    // thin lens's own sign so a gather can tell the two apart.
    const f32 magnitude = std::fmax(std::fabs(thin_lens), atmospheric);
    if (thin_lens < 0.0f) {
        return -magnitude;
    }
    return magnitude;
}

f32 defocus_radius(const DefocusLens& lens, f32 scene_depth) {
    return std::fabs(circle_of_confusion(lens, scene_depth));
}

f32 defocus_blend(f32 coc_pixels, f32 max_coc_pixels) {
    const f32 radius = std::fabs(finite_or_zero(coc_pixels));
    const f32 largest = safemax(max_coc_pixels, 0.0f);
    if (!(largest > 0.0f)) {
        return 0.0f;
    }
    return std::clamp(radius / largest, 0.0f, 1.0f);
}

f32 defocus_spill(f32 coc_radius, f32 pixel_pitch) {
    // How much of a blurred disc's energy lands *outside* its own pixel, which
    // is the fraction a single-pixel gather cannot reach. It is the disc's area
    // beyond the pixel's, over the larger of the two, so a disc smaller than a
    // pixel spills nothing and a much larger one spills nearly everything.
    const f32 radius = std::fmax(finite_or_zero(coc_radius), 0.0f);
    const f32 pitch = safemax(pixel_pitch, 1.0e-6f);
    const f32 disc_area = 3.14159265358979323846f * radius * radius;
    const f32 pixel_area = pitch * pitch;
    const f32 larger = std::fmax(disc_area, pixel_area);
    if (!(larger > 0.0f)) {
        return 0.0f;
    }
    return std::clamp((disc_area - pixel_area) / larger, 0.0f, 1.0f);
}

} // namespace whale::optics