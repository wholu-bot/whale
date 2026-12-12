#pragma once

// Turbid: light travelling through a participating medium.
//
// Water, mist, fog, smoke and stained glass share one piece of maths. Light
// entering a medium is absorbed and scattered along its path, and what comes
// back out has two parts:
//
//   * what the medium *emits* along the way -- a proportion of the light that
//     arrives from behind the viewer scatters into the eye -- and
//   * what the medium *transmits* -- the scene behind it, dimmed and tinted by
//     the path it walked first.
//
// For a homogeneous slab the classic approach is to chop it into steps and
// march. That is accurate and it is also a lot of samples for something that
// has a closed form, which is what this module uses instead: the single
// scattering along a straight ray through a constant medium integrates
// analytically, so a whole volume costs one evaluation per channel.
//
// The coefficients are kept separate from the medium's *appearance*. A medium
// with a large scattering coefficient and a small absorption looks like milk;
// the reverse looks like ink. The ratio of the two, the single-scattering
// albedo, is what decides how much of the light survives to travel at all.
//
// Everything here is graphics-independent: the CPU mirror exists so the
// energy limits, the phase-function normalisation and the coefficient
// identities can be pinned down by tests without a device.

#include "whale/core/Config.h"
#include "whale/math/Vec.h"

namespace whale::turbid {

// ---------------------------------------------------------------------------------------------
// Coefficients
// ---------------------------------------------------------------------------------------------

// Per-channel rates. Both are inverse length, so a longer path attenuates
// exponentially.
struct Medium {
    Vec3 scattering{0.0f, 0.0f, 0.0f};
    Vec3 absorption{0.0f, 0.0f, 0.0f};
    // Anisotropy of the scattering: 0 scatters evenly, positive throws light
    // forward, negative pulls it back toward the source.
    f32 anisotropy = 0.0f;
    // Tint applied to whatever is seen through the medium.
    Vec3 through_tint{1.0f, 1.0f, 1.0f};
};

// Total rate light is removed at, per channel: σ_s + σ_a.
[[nodiscard]] Vec3 extinction(const Medium& medium);

// Fraction of removed light that was scattered rather than absorbed. This is
// the medium's albedo, and it is what decides how bright the volume can look.
[[nodiscard]] Vec3 scattering_albedo(const Medium& medium);

// ---------------------------------------------------------------------------------------------
// Transmittance
// ---------------------------------------------------------------------------------------------

// Beer-Lambert transmittance of a path of `path_length` through the medium:
// exp(-σ_t * length). One at zero length, tending to zero as the path grows.
[[nodiscard]] Vec3 transmittance(const Medium& medium, f32 path_length);

// ---------------------------------------------------------------------------------------------
// The analytic integral
// ---------------------------------------------------------------------------------------------

// The fraction of light arriving at the eye that the medium scattered into it,
// integrated along a straight ray of `depth`. This is the closed form the
// marching reference approximates:
//
//   fraction = saturate(σ_s * (1 - exp(-σ_t * depth)) / σ_t)
//
// In the limit of a very short path it is σ_s * depth, so a thin slab scatters
// in proportion to its thickness; for a long path it saturates at the albedo,
// because the light that would have scattered deeper never got there.
[[nodiscard]] Vec3 scattered_fraction(const Medium& medium, f32 depth);

// Transmittance from a point inside the medium up to the surface, used when the
// scene behind the medium is lit separately.
[[nodiscard]] Vec3 mean_transmittance_to_light(const Medium& medium, f32 surface_distance);

// ---------------------------------------------------------------------------------------------
// Refraction
// ---------------------------------------------------------------------------------------------
//
// A medium with a different index bends what is behind it, and in a rasterizer
// that is done by moving the texel that is sampled rather than by bending the
// ray. The bend is proportional to how far the surface's normal leans away
// from the camera, and it has to be fenced twice: once by the depth of what is
// behind, because a distortion that samples *in front of* the surface has
// nothing valid to fetch, and once by how much medium there is, because a
// film of water should bend far less than a pool of it.
//
// The result is a UV, not a colour: the caller owns the fetch, which is what
// lets the same maths serve a scene-color texture, a depth texture, and a
// half-resolution refraction buffer.

// Everything the refraction path needs. All angles are in radians, all
// distances in the same world units the medium uses.
struct RefractionInputs {
    // The medium's normal, unit, in view space. The caller owns the
    // world-to-view transform.
    Vec3 view_normal{0.0f, 0.0f, 1.0f};
    // The medium's index of refraction.
    f32 ior = 1.0f;
    // The pixel being shaded, and the eye distance to the medium's surface and
    // to whatever is behind it.
    Vec2 screen_uv{0.5f, 0.5f};
    f32 surface_depth = 0.0f;
    f32 behind_depth = 0.0f;
    // The viewport and the refraction buffer's texel size, as the two axes
    // need them separately.
    Vec2 viewport_size{0.0f, 0.0f};
    Vec2 inverse_buffer_size{0.0f, 0.0f};
    // User FOV correction and the buffer's aspect ratio, together with the
    // per-axis scale of the authored distortion.
    f32 inverse_tan_half_fov = 1.0f;
    f32 aspect_ratio = 1.0f;
    Vec2 offset_scale{1.0f, 1.0f};
    // The depth threshold that fences the distortion against samples in front
    // of the surface. Zero disables the gate.
    f32 depth_bias = 0.0f;
    // The rectangle the corrected UV is clamped to.
    Vec2 uv_min{0.0f, 0.0f};
    Vec2 uv_max{1.0f, 1.0f};
};

struct RefractionResult {
    Vec2 sample_uv{0.5f, 0.5f}; // where to sample the scene behind
    f32 bend = 0.0f;            // length of the applied UV offset
    bool clipped = false;       // true when the bend is sub-pixel
    bool behind_valid = false;  // false when the behind depth is in front
};

// The screen-space bend for one surface point, before any gating. The offset
// is the view-space normal's screen direction, scaled by how much the index
// differs from air, by the buffer's texel size, and by the FOV correction that
// keeps the bend consistent across field-of-view settings.
[[nodiscard]] Vec2 refraction_offset(const RefractionInputs& inputs);

// Soft threshold: a distortion that would sample in front of the surface is
// faded out rather than applied, because that region has nothing valid to
// show.
[[nodiscard]] f32 refraction_depth_gate(f32 behind_depth, f32 surface_depth, f32 depth_bias);

// Thickness gate: the bend is scaled by how much medium the ray crosses, so a
// film of water bends far less than a pool of it. `thickness` is the crossed
// distance; one medium thickness unit is full strength.
[[nodiscard]] f32 refraction_thickness_gate(f32 thickness);

// The composed path: offset, gated by depth and thickness, then clamped to the
// valid rectangle. This is the UV the caller samples.
[[nodiscard]] RefractionResult compute_refraction(const RefractionInputs& inputs);

// ---------------------------------------------------------------------------------------------
// Phase functions
// ---------------------------------------------------------------------------------------------

// How a medium redirects light. All of them are normalised over the sphere, so
// a photon that scatters must go somewhere.
[[nodiscard]] f32 isotropic_phase();
[[nodiscard]] f32 henyey_greenstein_phase(f32 anisotropy, f32 cosine);
[[nodiscard]] f32 schlick_phase(f32 anisotropy, f32 cosine);
[[nodiscard]] f32 rayleigh_phase(f32 cosine);

// The Schlick phase function evaluated directly from its own K parameter,
// which is what lets a caller reuse a K it already has.
[[nodiscard]] f32 schlick_phase_from(f32 k, f32 cosine);

// Inverse of the Henyey-Greenstein CDF, for sampling a scattering direction
// from a unit random.
[[nodiscard]] f32 sample_henyey_greenstein(f32 anisotropy, f32 unit);

// ---------------------------------------------------------------------------------------------
// Surface conversions
// ---------------------------------------------------------------------------------------------

// The specular authoring value maps to a dielectric F0 of 0.08 at full
// strength, which is the usual glass/water reflectance at normal incidence.
[[nodiscard]] f32 specular_to_f0(f32 specular);
[[nodiscard]] f32 f0_to_ior(f32 f0);
[[nodiscard]] f32 ior_to_f0(f32 ior);

// ---------------------------------------------------------------------------------------------
// Volume integration
// ---------------------------------------------------------------------------------------------

// Light that reaches the medium from around it.
struct VolumeLights {
    Vec3 sun_illuminance{1.0f, 1.0f, 1.0f};
    Vec3 sky_illuminance{1.0f, 1.0f, 1.0f};
    // Direction light *travels*, in world space.
    Vec3 sun_direction{0.0f, -1.0f, 0.0f};
    // Cosine between the sun's direction of travel and the direction light
    // takes inside the medium once refracted at the surface. Positive means the
    // medium is throwing light forward.
    f32 sun_refracted_cosine = 0.0f;
    // Shadow term on the sun.
    f32 sun_shadow = 1.0f;
};

struct VolumeResult {
    Vec3 luminance{0.0f, 0.0f, 0.0f};      // what arrives at the eye
    Vec3 transmittance{1.0f, 1.0f, 1.0f}; // medium to eye
    Vec3 transmittance_to_light{1.0f, 1.0f, 1.0f}; // medium to light
};

// Integrates a slab of the medium.
//
// `depth` is the distance from the eye through the medium to whatever is
// behind it (zero when nothing is behind). `behind` is the luminance already
// arriving from that scene, before the medium. `environment_brdf` is the
// Fresnel term at the eye's incidence: looking straight at a surface gives 0,
// looking along it gives 1, and the two are weighted differently above and
// below the surface because the medium's own out-scattering is what gets
// filtered. `surface_distance` is the vertical distance from the behind-scene
// point to the medium's top, used for the separate light transmittance.
VolumeResult integrate_medium(const Medium& medium, f32 depth, const Vec3& behind,
                              const VolumeLights& lights, f32 environment_brdf,
                              f32 surface_distance, bool camera_inside);

} // namespace whale::turbid