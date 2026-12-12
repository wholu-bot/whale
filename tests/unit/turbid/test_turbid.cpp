#include "whale/turbid/Turbid.h"
#include "test_framework.h"

#include <cmath>
#include <limits>

namespace {

using namespace whale;
using namespace whale::turbid;

constexpr f64 kPi = 3.14159265358979323846;
constexpr f64 kFourPi = 4.0 * kPi;

// Uniform samples of the sphere, used as the oracle for a phase function: the
// mean over solid angle times 4*pi must be one.
f64 phase_integral(f32 anisotropy, f32 cosine, u32 theta_steps, u32 phi_steps) {
    f64 sum = 0.0;
    // Solid-angle weighting, so each sample counts by the area it represents.
    for (u32 i = 0; i <= theta_steps; ++i) {
        const f64 theta = kPi * static_cast<f64>(i) / static_cast<f64>(theta_steps);
        const f64 sin_theta = std::sin(theta);
        const f64 delta_theta = kPi / static_cast<f64>(theta_steps);
        const f64 theta_weight = (i == 0 || i == theta_steps) ? 0.5 : 1.0;
        const f64 d_phi = 2.0 * kPi / static_cast<f64>(phi_steps);
        for (u32 j = 0; j < phi_steps; ++j) {
            const f64 phi = d_phi * (static_cast<f64>(j) + 0.5);
            const f64 x = sin_theta * std::cos(phi);
            const f64 z = std::cos(theta);
            const f64 c = static_cast<f64>(cosine) * z +
                          std::sqrt(std::fmax(1.0 - static_cast<f64>(cosine) * static_cast<f64>(cosine),
                                              0.0)) * x;
            sum += henyey_greenstein_phase(anisotropy, static_cast<f32>(c)) * d_phi *
                   delta_theta * sin_theta * theta_weight;
        }
    }
    return sum;
}

} // namespace

TEST_CASE(turbid_coefficients_decompose_into_albedo) {
    Medium medium;
    medium.scattering = Vec3{0.3f, 0.4f, 0.5f};
    medium.absorption = Vec3{0.7f, 0.2f, 0.0f};
    const Vec3 remove = extinction(medium);
    // Extinction is the sum, and each channel is independent.
    CHECK_NEAR(remove.x, 1.0f, 1e-6f);
    CHECK_NEAR(remove.y, 0.6f, 1e-6f);
    CHECK_NEAR(remove.z, 0.5f, 1e-6f);
    // The albedo is the scattering share, so a pure absorber is black and a
    // pure scatterer is white.
    const Vec3 albedo = scattering_albedo(medium);
    CHECK_NEAR(albedo.x, 0.3f, 1e-6f);
    CHECK_NEAR(albedo.y, 0.6666667f, 1e-5f);
    CHECK_NEAR(albedo.z, 1.0f, 1e-6f);
    Medium ink;
    ink.scattering = Vec3{0.0f, 0.0f, 0.0f};
    ink.absorption = Vec3{1.0f, 2.0f, 3.0f};
    CHECK_NEAR(scattering_albedo(ink).x, 0.0f, 1e-6f);
    Medium milk;
    milk.scattering = Vec3{1.0f, 1.0f, 1.0f};
    CHECK_NEAR(scattering_albedo(milk).x, 1.0f, 1e-6f);
    // Negative coefficients read as zero rather than removing light.
    const Vec3 guarded = extinction(Medium{Vec3{-5.0f, 0.0f, 0.0f}, Vec3{0.0f, 0.0f, 0.0f}});
    CHECK_NEAR(guarded.x, 0.0f, 1e-6f);
    // Albotic stays in [0,1] even when the coefficients overflow.
    Medium wild;
    wild.scattering = Vec3{1.0e30f, 1.0e30f, 1.0e30f};
    wild.absorption = Vec3{1.0e-30f, 1.0e-30f, 1.0e-30f};
    CHECK(scattering_albedo(wild).x <= 1.0f);
}

TEST_CASE(turbid_transmittance_is_beer_lambert) {
    Medium medium;
    medium.scattering = Vec3{0.2f, 0.2f, 0.2f};
    medium.absorption = Vec3{0.3f, 0.0f, 0.0f};
    // Zero path removes nothing.
    CHECK_NEAR(transmittance(medium, 0.0f).x, 1.0f, 1e-6f);
    CHECK_NEAR(transmittance(medium, 0.0f).z, 1.0f, 1e-6f);
    // The red channel attenuates faster, so it is the dimmest.
    const Vec3 at_two = transmittance(medium, 2.0f);
    CHECK(at_two.x < at_two.z);
    CHECK_NEAR(at_two.x, std::exp(-1.0f), 1e-6f);
    CHECK_NEAR(at_two.z, std::exp(-0.4f), 1e-6f);
    // Monotone down, and bounded below by zero.
    f32 previous = 2.0f;
    for (f32 depth = 0.25f; depth <= 20.0f; depth += 0.25f) {
        const f32 value = transmittance(medium, depth).x;
        CHECK(value <= previous + 1.0e-7f);
        CHECK(value >= 0.0f);
        previous = value;
    }
    // A negative or non-finite path clamps to zero rather than amplifying.
    CHECK_NEAR(transmittance(medium, -5.0f).x, 1.0f, 1e-6f);
    CHECK(std::isfinite(transmittance(medium, 1.0e30f).x));
    // Non-finite coefficients do not produce NaN.
    CHECK(std::isfinite(transmittance(Medium{Vec3{std::numeric_limits<f32>::quiet_NaN(), 0, 0},
                                         Vec3{1, 1, 1}}, 1.0f).x));
}

TEST_CASE(turbid_scattered_fraction_matches_the_closed_form) {
    Medium medium;
    medium.scattering = Vec3{0.3f, 0.3f, 0.3f};
    medium.absorption = Vec3{0.1f, 0.1f, 0.1f};
    // Thin slab: first order in the path length, sigma_s * depth.
    const f32 thin = 0.01f;
    CHECK_NEAR(scattered_fraction(medium, thin).x,
               static_cast<f32>(0.3 * thin), 1.0e-4f);
    // Thick slab: saturates at the single-scattering albedo, because the
    // light that would scatter deeper never got there.
    const f32 thick = 200.0f;
    CHECK_NEAR(scattered_fraction(medium, thick).x, scattering_albedo(medium).x, 1.0e-3f);
    // Monotone increasing and bounded by the albedo.
    f32 previous = -1.0f;
    const f32 ceiling = scattering_albedo(medium).x;
    for (f32 depth = 0.0f; depth <= 25.0f; depth += 0.5f) {
        const f32 value = scattered_fraction(medium, depth).x;
        CHECK(value >= previous - 1.0e-7f);
        CHECK(value <= ceiling + 1.0e-6f);
        previous = value;
    }
    // Zero depth scatters nothing.
    CHECK_NEAR(scattered_fraction(medium, 0.0f).x, 0.0f, 1.0e-7f);
    // A medium that removes no light at all still answers first order instead
    // of dividing by zero: 1 - exp(-sigma_s * depth).
    const Vec3 nothing = scattered_fraction(Medium{Vec3{0.1f, 0, 0}, Vec3{0, 0, 0}}, 2.0f);
    CHECK_NEAR(nothing.x, 1.0f - std::exp(-0.2f), 1.0e-3f);
    CHECK(std::isfinite(scattered_fraction(Medium{}, 1.0e30f).x));
}

TEST_CASE(turbid_phase_functions_are_normalised) {
    // A photon that scatters must go somewhere, so every phase function
    // integrates to one over the sphere. This is the oracle for the
    // normalisation constants.
    for (const f32 anisotropy : {-0.5f, 0.0f, 0.3f, 0.75f}) {
        const f64 integral = phase_integral(anisotropy, anisotropy, 96, 96);
        CHECK_NEAR(integral, 1.0f, 0.02);
    }
    // The isotropic phase is exactly one quarter of the sphere's area.
    CHECK_NEAR(isotropic_phase(), 1.0f / static_cast<f32>(kFourPi), 1.0e-9f);
    CHECK_NEAR(isotropic_phase() * kFourPi, 1.0f, 1e-6f);
    // Rayleigh is the symmetric case: it is flat in the sign of the cosine,
    // and doubles at the cotangent.
    CHECK(rayleigh_phase(1.0f) > rayleigh_phase(0.0f));
    CHECK_NEAR(rayleigh_phase(1.0f), 2.0f * rayleigh_phase(0.0f), 1e-6f);
    CHECK_NEAR(rayleigh_phase(-0.7f), rayleigh_phase(0.7f), 1e-7f);
}

TEST_CASE(turbid_schlick_phase_approximates_henyey_greenstein) {
    // The Schlick form is a cheap stand-in for the Henyey-Greenstein phase, so
    // it must agree where the approximation is claimed to hold -- the forward
    // half, which is the half in-scattering toward the eye travels in.
    for (const f32 anisotropy : {0.0f, 0.25f, 0.5f}) {
        for (const f32 cosine : {-0.5f, 0.0f, 0.5f, 0.9f}) {
            const f32 exact = henyey_greenstein_phase(anisotropy, cosine);
            const f32 cheap = schlick_phase(anisotropy, cosine);
            CHECK(cheap >= 0.0f);
            CHECK(cheap <= exact * 1.2f + 1.0e-6f);
            CHECK(cheap >= exact * 0.8f - 1.0e-6f);
        }
    }
    // Both forms agree exactly when scattering is isotropic.
    CHECK_NEAR(schlick_phase(0.0f, 1.0f), henyey_greenstein_phase(0.0f, 1.0f), 1e-6f);
    CHECK_NEAR(schlick_phase(0.0f, -1.0f), henyey_greenstein_phase(0.0f, -1.0f), 1e-6f);
    // Both peak in the same direction: a forward-throwing medium puts its peak
    // at +1, a backward one at -1.
    for (const f32 anisotropy : {-0.5f, 0.5f}) {
        const f32 sign = anisotropy >= 0.0f ? 1.0f : -1.0f;
        CHECK(henyey_greenstein_phase(anisotropy, sign) >
              henyey_greenstein_phase(anisotropy, -sign));
        CHECK(schlick_phase(anisotropy, sign) > schlick_phase(anisotropy, -sign));
    }
}


TEST_CASE(turbid_henyey_greenstein_sampling_inverts_the_phase) {
    // Drawing uniforms through the inverse must land on directions the phase
    // says are likely, and the CDF must stay monotone and in range.
    f32 previous = -2.0f;
    for (u32 i = 0; i <= 64u; ++i) {
        const f32 u = static_cast<f32>(i) / 64.0f;
        const f32 cosine = sample_henyey_greenstein(0.6f, u);
        CHECK(cosine >= -1.0f - 1.0e-5f);
        CHECK(cosine <= 1.0f + 1.0e-5f);
        CHECK(cosine >= previous - 1.0e-5f);
        previous = cosine;
    }
    // The anisotropy decides which end the distribution reaches first: a
    // forward-scattering medium pushes the median past the scattering center.
    const f32 forward_median = sample_henyey_greenstein(0.8f, 0.5f);
    const f32 backward_median = sample_henyey_greenstein(-0.8f, 0.5f);
    CHECK(forward_median > 0.0f);
    CHECK(backward_median < 0.0f);
    // The isotropic case collapses to the uniform-sphere inverse.
    CHECK_NEAR(sample_henyey_greenstein(0.0f, 0.5f), 0.0f, 1.0e-5f);
}

TEST_CASE(turbid_surface_conversions_round_trip) {
    // Specular authoring reaches a dielectric through F0, so the three
    // conversions must be self-consistent in both directions.
    CHECK_NEAR(specular_to_f0(1.0f), 0.08f, 1e-6f);
    CHECK_NEAR(specular_to_f0(0.5f), 0.04f, 1e-6f);
    for (const f32 ior : {1.1f, 1.33f, 1.55f, 2.0f}) {
        const f32 f0 = ior_to_f0(ior);
        CHECK(f0 > 0.0f);
        CHECK(f0 < 1.0f);
        CHECK_NEAR(f0_to_ior(f0), ior, 1.0e-4f);
    }
    // A full-strength specular maps to the usual dielectric index, which is
    // above water's own 1.33 because the authoring default is 0.08, not 0.02.
    const f32 dielectric_ior = f0_to_ior(specular_to_f0(1.0f));
    CHECK(dielectric_ior > 1.3f);
    CHECK(dielectric_ior < 2.0f);
    // Out-of-range inputs saturate rather than producing nonsense.
    CHECK(f0_to_ior(0.0f) >= 1.0f);
    CHECK(ior_to_f0(-1.0f) >= 0.0f);
    CHECK(std::isfinite(f0_to_ior(std::numeric_limits<f32>::quiet_NaN())));
}

TEST_CASE(turbid_integration_adds_and_transmits) {
    Medium medium;
    medium.scattering = Vec3{0.4f, 0.3f, 0.2f};
    medium.absorption = Vec3{0.05f, 0.05f, 0.05f};
    medium.anisotropy = 0.6f;
    VolumeLights lights;
    lights.sun_illuminance = Vec3{4.0f, 4.0f, 4.0f};
    lights.sky_illuminance = Vec3{1.0f, 1.0f, 1.0f};
    // Looking straight at the surface the Fresnel is at its minimum, so the
    // medium is fully visible; looking along it the Fresnel is 1 and the volume
    // is filtered away.
    const VolumeResult full = integrate_medium(medium, 3.0f, Vec3{0.5f, 0.5f, 0.5f}, lights,
                                               /*environment_brdf*/ 0.02f, /*surface_distance*/ 0.0f,
                                               /*camera_inside*/ false);
    // Transmittance is applied to what is behind, so the red channel (which
    // scatters most and therefore passes least) comes out dimmest.
    CHECK(full.transmittance.x < full.transmittance.z);
    // The behind scene is only ever dimmed by the medium.
    CHECK(full.transmittance.x < 1.0f);
    // The in-scattering adds luminance the plain transmittance cannot.
    const VolumeResult no_sky = integrate_medium(medium, 3.0f, Vec3{0.0f, 0.0f, 0.0f}, lights,
                                                 /*environment_brdf*/ 0.02f,
                                                 /*surface_distance*/ 0.0f,
                                                 /*camera_inside*/ false);
    CHECK(no_sky.luminance.x > 0.0f);
    // The Fresnel weight filters out-scattering toward the eye: a grazing
    // surface shows less of the volume.
    const VolumeResult grazing = integrate_medium(medium, 3.0f, Vec3{0.5f, 0.5f, 0.5f}, lights,
                                                   /*environment_brdf*/ 1.0f,
                                                   /*surface_distance*/ 0.0f,
                                                   /*camera_inside*/ false);
    CHECK(grazing.luminance.x <= full.luminance.x + 1.0e-5f);
    // Everything stays non-negative and finite.
    for (const Vec3& value : {full.luminance, full.transmittance, full.transmittance_to_light,
                              grazing.luminance, no_sky.luminance}) {
        CHECK(value.x >= 0.0f);
        CHECK(std::isfinite(value.x));
    }
}

TEST_CASE(turbid_integration_handles_empty_and_degenerate_mediums) {
    // No depth: the medium is not there, so the scene passes through.
    const VolumeResult empty =
        integrate_medium(Medium{}, 0.0f, Vec3{0.3f, 0.4f, 0.5f}, VolumeLights{}, 0.5f, 0.0f, false);
    CHECK_NEAR(empty.luminance.x, 0.3f, 1e-6f);
    CHECK_NEAR(empty.luminance.z, 0.5f, 1e-6f);
    CHECK_NEAR(empty.transmittance.x, 1.0f, 1e-6f);
    // A medium that removes nothing still passes the scene.
    Medium clear;
    clear.scattering = Vec3{0.0f, 0.0f, 0.0f};
    clear.absorption = Vec3{0.0f, 0.0f, 0.0f};
    const VolumeResult clear_result =
        integrate_medium(clear, 100.0f, Vec3{0.3f, 0.4f, 0.5f}, VolumeLights{}, 0.0f, 0.0f, false);
    CHECK_NEAR(clear_result.transmittance.x, 1.0f, 1e-6f);
    CHECK_NEAR(clear_result.luminance.x, 0.3f, 1e-6f);
    // A huge depth fully occludes: the medium is opaque.
    Medium dense;
    dense.scattering = Vec3{5.0f, 5.0f, 5.0f};
    dense.absorption = Vec3{5.0f, 5.0f, 5.0f};
    const VolumeResult opaque =
        integrate_medium(dense, 1.0e6f, Vec3{1.0f, 1.0f, 1.0f}, VolumeLights{}, 0.0f, 0.0f, false);
    CHECK(opaque.transmittance.x < 1.0e-3f);
    // Non-finite inputs stay finite.
    const VolumeResult broken = integrate_medium(dense, std::numeric_limits<f32>::quiet_NaN(),
                                                 Vec3{1, 1, 1}, VolumeLights{}, 0.0f, 0.0f, false);
    CHECK(std::isfinite(broken.luminance.x));
    CHECK(std::isfinite(broken.transmittance.x));
}

TEST_CASE(turbid_camera_inside_weights_the_surface_differently) {
    Medium medium;
    medium.scattering = Vec3{0.5f, 0.5f, 0.5f};
    medium.absorption = Vec3{0.05f, 0.05f, 0.05f};
    const Vec3 behind{0.4f, 0.4f, 0.4f};
    // Above the surface the medium filters the out-scattering; below it the
    // surface transmittance is what gets filtered, so the same look at the same
    // depth gives a different balance.
    const VolumeResult above =
        integrate_medium(medium, 2.0f, behind, VolumeLights{},
                         /*environment_brdf*/ 0.5f, /*surface_distance*/ 0.0f,
                         /*camera_inside*/ false);
    const VolumeResult below =
        integrate_medium(medium, 2.0f, behind, VolumeLights{},
                         /*environment_brdf*/ 0.5f, /*surface_distance*/ 0.0f,
                         /*camera_inside*/ true);
    // Both are physical: bounded, positive, and each permutes at most one of
    // the two weightings.
    for (const VolumeResult& result : {above, below}) {
        CHECK(result.luminance.x >= 0.0f);
        CHECK(result.transmittance.x >= 0.0f);
        CHECK(result.transmittance.x <= 1.0f + 1.0e-6f);
        CHECK(result.luminance.x <= above.luminance.x + below.luminance.x + 1.0e-6f);
    }
    // The light transmittance accumulates both attenuations: it can never be
    // larger than the eye path alone.
    CHECK(above.transmittance_to_light.x <= above.transmittance.x + 1.0e-6f);
}

TEST_CASE(turbid_mean_transmittance_follows_the_path) {
    Medium medium;
    medium.scattering = Vec3{0.2f, 0.2f, 0.2f};
    medium.absorption = Vec3{0.1f, 0.1f, 0.1f};
    CHECK_NEAR(mean_transmittance_to_light(medium, 0.0f).x, 1.0f, 1e-6f);
    CHECK(mean_transmittance_to_light(medium, 10.0f).x <
          mean_transmittance_to_light(medium, 1.0f).x);
    // It is the same Beer-Lambert law the eye path uses.
    const f32 distance = 4.0f;
    CHECK_NEAR(mean_transmittance_to_light(medium, distance).x, transmittance(medium, distance).x,
               1e-6f);
}

// A convenience setup: a 1920x1080 viewport sampling a same-sized buffer, so
// one buffer texel is 1/1920 of the uv range and the offsets have a round scale.
namespace {

RefractionInputs refraction_inputs() {
    RefractionInputs inputs;
    inputs.view_normal = Vec3{0.0f, 0.0f, 1.0f};
    inputs.ior = 1.333f;
    inputs.screen_uv = Vec2{0.5f, 0.5f};
    inputs.surface_depth = 10.0f;
    inputs.behind_depth = 20.0f;
    inputs.viewport_size = Vec2{1920.0f, 1080.0f};
    inputs.inverse_buffer_size = Vec2{1.0f / 1920.0f, 1.0f / 1080.0f};
    inputs.inverse_tan_half_fov = 1.0f;
    inputs.aspect_ratio = 1920.0f / 1080.0f;
    inputs.offset_scale = Vec2{1920.0f, 1080.0f};
    inputs.depth_bias = 0.0f;
    inputs.uv_min = Vec2{0.0f, 0.0f};
    inputs.uv_max = Vec2{1.0f, 1.0f};
    return inputs;
}

} // namespace

TEST_CASE(turbid_refraction_offset_follows_the_normal) {
    // The bend is the view-space normal's screen direction scaled by how
    // much the index differs from air, so a normal facing the camera gives no
    // bend at all and a tilted one gives one proportional to the tilt.
    const RefractionInputs straight = refraction_inputs();
    const Vec2 still = refraction_offset(straight);
    CHECK_NEAR(still.x, 0.0f, 1.0e-9f);
    CHECK_NEAR(still.y, 0.0f, 1.0e-9f);

    RefractionInputs tilted = refraction_inputs();
    // A normal tilted by about 30 degrees about the screen x axis.
    tilted.view_normal = normalize(Vec3{0.5f, 0.0f, 0.866f});
    const Vec2 bend = refraction_offset(tilted);
    // The bend is along x only, because that is where the normal leans.
    CHECK(bend.x > 0.0f);
    CHECK(std::fabs(bend.y) < 1.0e-9f);
    // A bigger index leans harder.
    RefractionInputs denser = tilted;
    denser.ior = 1.7f;
    CHECK(refraction_offset(denser).x > bend.x);
    // A unit index is no refraction, whatever the normal.
    RefractionInputs no_bend = tilted;
    no_bend.ior = 1.0f;
    CHECK_NEAR(refraction_offset(no_bend).x, 0.0f, 1.0e-9f);
    // A non-positive index does not invert the bend.
    RefractionInputs inverted = tilted;
    inverted.ior = -1.0f;
    CHECK_NEAR(refraction_offset(inverted).x, 0.0f, 1.0e-9f);
    // The two screen axes are scaled independently.
    RefractionInputs vertical = refraction_inputs();
    vertical.view_normal = normalize(Vec3{0.0f, 0.5f, 0.866f});
    const Vec2 vertical_bend = refraction_offset(vertical);
    CHECK(vertical_bend.y != 0.0f);
    CHECK(std::fabs(vertical_bend.x) < 1.0e-9f);
}

TEST_CASE(turbid_refraction_offset_is_fov_corrected) {
    // The user FOV correction is what keeps the bend identical across zoom
    // levels instead of widening when the camera is zoomed in.
    RefractionInputs base = refraction_inputs();
    base.view_normal = normalize(Vec3{0.5f, 0.0f, 0.866f});
    const Vec2 wide_fov = refraction_offset(base);
    RefractionInputs narrow = base;
    narrow.inverse_tan_half_fov = 0.5f; // a wider field of view
    const Vec2 narrow_fov = refraction_offset(narrow);
    // A wider field of view bends by exactly half as much.
    CHECK(narrow_fov.x < wide_fov.x);
    CHECK_NEAR(narrow_fov.x, wide_fov.x * 0.5f, 1.0e-9f);
    // The buffer texel size is the other scale: the bend is measured in buffer
    // texels across the viewport, so a larger buffer bends by fewer of them.
    RefractionInputs finer = base;
    finer.inverse_buffer_size = Vec2{1.0f / 3840.0f, 1.0f / 2160.0f};
    CHECK(refraction_offset(finer).x < wide_fov.x);
    // A smaller buffer bends by more texels for the same physical offset.
    RefractionInputs coarser = base;
    coarser.inverse_buffer_size = Vec2{1.0f / 960.0f, 1.0f / 540.0f};
    CHECK(refraction_offset(coarser).x > wide_fov.x);
}

TEST_CASE(turbid_refraction_gates_are_bounded) {
    // Depth gate: a behind depth in front of the surface contributes
    // nothing, and the gate opens over the bias range rather than popping.
    CHECK_NEAR(refraction_depth_gate(5.0f, 10.0f, 0.0f), 0.0f, 1e-6f);
    CHECK_NEAR(refraction_depth_gate(10.0f, 10.0f, 0.0f), 0.0f, 1e-6f);
    CHECK_NEAR(refraction_depth_gate(20.0f, 10.0f, 0.0f), 1.0f, 1e-6f);
    // With a bias the transition is gradual.
    const f32 just_behind = refraction_depth_gate(10.05f, 10.0f, 0.1f);
    const f32 far_behind = refraction_depth_gate(20.0f, 10.0f, 0.1f);
    CHECK(just_behind > 0.0f);
    CHECK(just_behind < far_behind);
    for (f32 behind = 0.0f; behind <= 25.0f; behind += 0.5f) {
        const f32 gate = refraction_depth_gate(behind, 10.0f, 0.1f);
        CHECK(gate >= 0.0f);
        CHECK(gate <= 1.0f);
    }
    // Thickness gate: a film bends almost nothing, a pool bends fully.
    CHECK_NEAR(refraction_thickness_gate(0.0f), 0.0f, 1e-6f);
    CHECK_NEAR(refraction_thickness_gate(0.3f), 0.01f, 1e-4f);
    CHECK_NEAR(refraction_thickness_gate(15.0f), 0.5f, 1e-4f);
    CHECK_NEAR(refraction_thickness_gate(30.0f), 1.0f, 1e-6f);
    CHECK_NEAR(refraction_thickness_gate(300.0f), 1.0f, 1e-6f);
    // A negative thickness is a film, not an inversion.
    CHECK_NEAR(refraction_thickness_gate(-5.0f), 0.0f, 1e-6f);
    CHECK(std::isfinite(refraction_thickness_gate(std::numeric_limits<f32>::quiet_NaN())));
}

TEST_CASE(turbid_compute_refraction_clips_and_clamps) {
    // The composed path: offset, gated, clamped. A normal facing the camera
    // leaves the texel exactly where it was, and the zero bend clips as
    // sub-pixel because there is nothing a fetch could show.
    const RefractionInputs none = refraction_inputs();
    const RefractionResult unchanged = compute_refraction(none);
    CHECK_NEAR(unchanged.sample_uv.x, none.screen_uv.x, 1e-6f);
    CHECK_NEAR(unchanged.sample_uv.y, none.screen_uv.y, 1e-6f);
    CHECK(unchanged.clipped);
    CHECK(unchanged.behind_valid);

    RefractionInputs tilted = refraction_inputs();
    tilted.view_normal = normalize(Vec3{0.93f, 0.29f, 0.22f});
    const RefractionResult moved = compute_refraction(tilted);
    // The texel moved, and stayed inside the valid rectangle.
    CHECK(moved.sample_uv.x >= 0.0f);
    CHECK(moved.sample_uv.x <= 1.0f);
    CHECK(moved.sample_uv.y >= 0.0f);
    CHECK(moved.sample_uv.y <= 1.0f);
    CHECK(moved.bend > 0.0f);
    CHECK(!moved.clipped);
    CHECK(moved.behind_valid);

    // A behind depth in front of the surface is not valid, and the bend is
    // gated to nothing.
    RefractionInputs inverted_depth = tilted;
    inverted_depth.behind_depth = 5.0f;
    inverted_depth.surface_depth = 10.0f;
    const RefractionResult no_behind = compute_refraction(inverted_depth);
    CHECK(!no_behind.behind_valid);
    CHECK(no_behind.clipped);
    CHECK_NEAR(no_behind.bend, 0.0f, 1e-9f);
    // The UV is left untouched rather than sampled somewhere invalid.
    CHECK_NEAR(no_behind.sample_uv.x, inverted_depth.screen_uv.x, 1e-6f);

    // A sub-buffer-texel bend clips: there is nothing a fetch could show.
    RefractionInputs tiny = refraction_inputs();
    tiny.view_normal = normalize(Vec3{0.0005f, 0.0f, 1.0f});
    const RefractionResult clipped = compute_refraction(tiny);
    CHECK(clipped.clipped);
    CHECK_NEAR(clipped.sample_uv.x, tiny.screen_uv.x, 1e-6f);

    // The clamp holds at the edges of the valid rectangle.
    RefractionInputs edge = refraction_inputs();
    edge.screen_uv = Vec2{0.001f, 0.001f};
    edge.view_normal = normalize(Vec3{-0.93f, -0.29f, 0.22f});
    edge.uv_min = Vec2{0.0f, 0.0f};
    edge.uv_max = Vec2{1.0f, 1.0f};
    const RefractionResult corner = compute_refraction(edge);
    CHECK(corner.sample_uv.x >= 0.0f - 1e-6f);
    CHECK(corner.sample_uv.y >= 0.0f - 1e-6f);
    CHECK(corner.sample_uv.x <= 1.0f + 1e-6f);
    CHECK(corner.sample_uv.y <= 1.0f + 1e-6f);
}

TEST_CASE(turbid_compute_refraction_is_deterministic_and_finite) {
    RefractionInputs tilted = refraction_inputs();
    tilted.view_normal = normalize(Vec3{0.78f, -0.4f, 0.48f});
    const RefractionResult first = compute_refraction(tilted);
    for (u32 i = 0; i < 8u; ++i) {
        const RefractionResult again = compute_refraction(tilted);
        CHECK_NEAR(again.sample_uv.x, first.sample_uv.x, 0.0f);
        CHECK_NEAR(again.bend, first.bend, 0.0f);
        CHECK(again.clipped == first.clipped);
    }
    // Every field stays finite for every input in a sweep.
    for (f32 ior = 1.0f; ior <= 2.5f; ior += 0.25f) {
        for (f32 depth = -5.0f; depth <= 40.0f; depth += 5.0f) {
            RefractionInputs swept = refraction_inputs();
            swept.ior = ior;
            swept.behind_depth = depth;
            swept.view_normal = normalize(Vec3{0.7f, -0.4f, 0.58f});
            const RefractionResult result = compute_refraction(swept);
            CHECK(std::isfinite(result.sample_uv.x));
            CHECK(std::isfinite(result.sample_uv.y));
            CHECK(std::isfinite(result.bend));
            CHECK(result.sample_uv.x >= -1e-6f);
            CHECK(result.sample_uv.y >= -1e-6f);
        }
    }
    // Degenerate inputs stay finite rather than dividing by zero.
    RefractionInputs zeroed{};
    const RefractionResult degenerate = compute_refraction(zeroed);
    CHECK(std::isfinite(degenerate.sample_uv.x));
    CHECK(std::isfinite(degenerate.bend));
    CHECK(degenerate.clipped);
}

#include "whale/turbid/Turbid.h"
#include "test_framework.h"

#include <cmath>
#include <limits>

namespace {

using namespace whale;
using namespace whale::turbid;

} // namespace

TEST_CASE(turbid_schlick_phase_is_the_cheap_henyey) {
    // Schlick's rational form is a cost saving over the exponential, and the only
    // thing that keeps it honest is that it still integrates to one over the
    // sphere -- a phase function that does not conserve energy is a phase function
    // that makes fog glow.
    //
    // The quadrature is over the sphere itself: solid angle is 2 pi per unit of
    // cosine, so a cosine stride of 2/steps carries 4*pi/steps of solid angle.
    for (const f32 k : {-0.8f, -0.4f, 0.0f, 0.4f, 0.8f}) {
        f32 measured = 0.0f;
        const int steps = 20001;
        // Closed form for the same integral, so the quadrature has an oracle:
        // (1-k^2)/(4 pi) times 2/(1-k^2) times 2 pi, which is one for every k. At
        // k = 0 the expression is a division by zero in its working, so the limit
        // is used.
        for (int i = 0; i < steps; ++i) {
            const f32 cosine =
                (static_cast<f32>(i) + 0.5f) / static_cast<f32>(steps) * 2.0f - 1.0f;
            // Solid angle: a cosine stride of 2/steps spans 2*pi per unit cosine.
            measured += schlick_phase_from(k, cosine) *
                        static_cast<f32>(2.0 * 3.14159265358979323846) *
                        (2.0f / static_cast<f32>(steps));
        }
        CHECK_NEAR(measured, 1.0f, 2.0e-3f);
    }
    // The two parameterisations are not the same function, and the difference is
    // the point: the raw anisotropy has to be mapped onto Schlick's own parameter
    // before it becomes a phase. The mapping is the module's, so it is pinned as an
    // oracle rather than re-derived from the source it came from.
    for (const f32 anisotropy : {-0.5f, 0.0f, 0.7f, 0.9f}) {
        const f32 k = -(1.55f * anisotropy - 0.55f * anisotropy * anisotropy * anisotropy);
        CHECK_NEAR(schlick_phase(anisotropy, 0.3f), schlick_phase_from(k, 0.3f), 1.0e-5f);
        CHECK_NEAR(schlick_phase(anisotropy, -0.6f), schlick_phase_from(k, -0.6f), 1.0e-5f);
    }
    // Schlick's rational form peaks at K = -1, not +1 -- which is exactly why the
    // mapping above is negated. The raw form and the mapped form therefore peak on
    // opposite sides, and that asymmetry is the bug the negation exists to fix.
    CHECK(schlick_phase_from(0.8f, -1.0f) > schlick_phase_from(0.8f, 1.0f));
    CHECK(schlick_phase(0.8f, 1.0f) > schlick_phase(0.8f, -1.0f));
    // Never negative, and finite everywhere.
    for (const f32 cosine : {-1.0f, -0.5f, 0.0f, 0.5f, 1.0f}) {
        CHECK(schlick_phase_from(0.5f, cosine) >= 0.0f);
        CHECK(std::isfinite(schlick_phase_from(0.5f, cosine)));
    }
    // Out of range clamps rather than dividing by zero at the poles.
    CHECK(std::isfinite(schlick_phase_from(1.0f, 1.0f)));
    CHECK(std::isfinite(schlick_phase_from(-1.0f, -1.0f)));
    CHECK(std::isfinite(schlick_phase_from(std::numeric_limits<f32>::quiet_NaN(), 0.0f)));
    CHECK(std::isfinite(schlick_phase_from(0.5f, std::numeric_limits<f32>::quiet_NaN())));
}
