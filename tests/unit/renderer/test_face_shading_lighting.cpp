#include "whale/renderer/FaceShading.h"
#include "test_framework.h"

#include <cmath>

using namespace whale;

// Composed lighting entry points of whale::renderer::face (skin/eye/teeth/lip/
// hair, FaceShading.h:363-494) that tests/unit/visage/test_face_shading.cpp and
// test_face_shading_surfaces.cpp do not reach. The header documents these only
// as "mirrors of the shipping face_*_lighting functions" (FaceShading.h:349),
// so no tint/gain constant is copied into an oracle here. Instead each case
// pins a property that follows from the documented contracts alone:
//
//   * zero radiance gives zero output, at front and back light alike;
//   * the whole output is linear in light_color: every term in all five
//     bodies is `radiance * (terms that never read light_color)`, and nothing
//     downstream clamps or saturates the radiance, so doubling the light
//     doubles every channel and doubling one channel touches only that
//     channel. (The saturates in these functions act on geometry/material
//     inputs, which stay fixed during the scale.)
//   * a zero second-lobe gain removes exactly that lobe: hair `secondary`
//     (documented at FaceShading.h:467), the eye corneal rim via
//     `refraction` (FaceShading.h:140), teeth translucency and lip scatter
//     where the surface contracts make them the backlit second term;
//   * at NoL = -1 the wrapped-diffuse branch saturates to 0. Where a
//     compensating term cannot be authored away in the composed signature
//     (skin scatter is fixed, hair transmission tint is fixed, eye diffuse
//     keeps its 0.35 floor) that is pinned as an inequality on the diffuse
//     excess over the albedo=0 run at identical geometry, which cancels the
//     specular term exactly;
//   * non-finite inputs collapse through finite_or_zero/finite_vec3
//     (FaceShading.h:31,357) to the same result as the zeroed input, and
//     clamped scalars (ao, secondary, roughness) saturate at their bounds.
//
// Geometry inputs are unit vectors, per the header precondition
// (FaceShading.h:351): face.frag passes normalized N/V/L. The dedicated
// huge-geometry case at the end of this file additionally pins that a
// direction scaled by 1e30 reads the same as the unit direction.
//
// This is a separate file from test_face_shading_surfaces.cpp because that
// file pins the surface primitives with exact hand-derived values, while the
// composed entry points (a separate header section, FaceShading.h:345+) only
// admit the property oracles above.

#define CHECK_VEC3_NEAR(actual, expected, epsilon)    \
    do {                                              \
        CHECK_NEAR((actual).x, (expected).x, epsilon); \
        CHECK_NEAR((actual).y, (expected).y, epsilon); \
        CHECK_NEAR((actual).z, (expected).z, epsilon); \
    } while (false)

TEST_CASE(face_skin_lighting_zero_linear_and_backlight_clamp) {
    const Vec3 normal{0.0f, 0.0f, 1.0f};
    const Vec3 view{0.0f, 0.0f, 1.0f};
    const Vec3 front{0.0f, 0.0f, 1.0f};
    const Vec3 back{0.0f, 0.0f, -1.0f};
    const Vec3 albedo{0.8f, 0.6f, 0.5f};
    const Vec3 albedo_zero{0.0f, 0.0f, 0.0f};
    const Vec3 radiance{0.9f, 0.7f, 0.5f};
    const Vec3 zero3{0.0f, 0.0f, 0.0f};
    const renderer::face::FaceMaterialParams params;

    auto skin = [&](Vec3 light, Vec3 base, Vec3 color) {
        return renderer::face::skin_lighting(normal, view, light, base, color, 0.5f, 1.0f, params);
    };

    // Zero radiance kills every term, diffuse and specular, front or back.
    CHECK_VEC3_NEAR(skin(front, albedo, zero3), zero3, 1.0e-6f);
    CHECK_VEC3_NEAR(skin(back, albedo, zero3), zero3, 1.0e-6f);

    // Non-vacuous front output, then the documented linearity in light colour.
    const Vec3 lit = skin(front, albedo, radiance);
    CHECK(lit.x > 0.0f && lit.y > 0.0f && lit.z > 0.0f);
    CHECK_VEC3_NEAR(skin(front, albedo, radiance * 2.0f), lit * 2.0f, 1.0e-6f);
    const Vec3 back_lit = skin(back, albedo, radiance);
    CHECK_VEC3_NEAR(skin(back, albedo, radiance * 2.0f), back_lit * 2.0f, 1.0e-6f);
    const Vec3 radiance_red{1.8f, 0.7f, 0.5f};
    const Vec3 red_doubled = skin(front, albedo, radiance_red);
    CHECK_NEAR(red_doubled.x, lit.x * 2.0f, 1.0e-6f);
    CHECK_NEAR(red_doubled.y, lit.y, 1.0e-6f);
    CHECK_NEAR(red_doubled.z, lit.z, 1.0e-6f);

    // Backlight: the wrap branch saturates to 0 at NoL=-1, but the documented
    // scatter (<= 0.5) and transmission (<= 0.35) lobes survive, tint-weighted
    // by convex mixes whose components are <= 1, so the backlit diffuse
    // excess stays strictly between 0 and the front excess (wrap 1, the other
    // lobes 0). The excess over the albedo=0 run cancels the specular term,
    // which is identical at the same geometry.
    const Vec3 front_excess = lit - skin(front, albedo_zero, radiance);
    const Vec3 back_excess = back_lit - skin(back, albedo_zero, radiance);
    CHECK(back_excess.x > 0.0f && back_excess.y > 0.0f && back_excess.z > 0.0f);
    CHECK(back_excess.x < front_excess.x);
    CHECK(back_excess.y < front_excess.y);
    CHECK(back_excess.z < front_excess.z);

    // Thickness attenuates only the transmission lobe (exp(-3*thickness),
    // FaceShading.h:219): at full backlight the excess shrinks strictly from
    // thickness 0 to 1 while staying positive (scatter remains).
    renderer::face::FaceMaterialParams thin = params;
    thin.skin_thickness = 0.0f;
    renderer::face::FaceMaterialParams thick = params;
    thick.skin_thickness = 1.0f;
    const Vec3 thin_excess = renderer::face::skin_lighting(normal, view, back, albedo, radiance,
                                                           0.5f, 1.0f, thin) -
                             skin(back, albedo_zero, radiance);
    const Vec3 thick_excess = renderer::face::skin_lighting(normal, view, back, albedo, radiance,
                                                            0.5f, 1.0f, thick) -
                              skin(back, albedo_zero, radiance);
    CHECK(thin_excess.x > thick_excess.x && thick_excess.x > 0.0f);
    CHECK(thin_excess.y > thick_excess.y && thick_excess.y > 0.0f);
    CHECK(thin_excess.z > thick_excess.z && thick_excess.z > 0.0f);

    // With no albedo the diffuse term is zero and only the achromatic
    // specular survives, so a grey radiance gives three equal channels.
    const Vec3 grey{0.8f, 0.8f, 0.8f};
    const Vec3 spec_only = skin(front, albedo_zero, grey);
    CHECK_NEAR(spec_only.x, spec_only.y, 1.0e-6f);
    CHECK_NEAR(spec_only.y, spec_only.z, 1.0e-6f);

    // Sanitize identities: NaN albedo reads as zero albedo; a NaN/Inf radiance
    // component reads as 0 in that component only; NaN roughness reads as
    // roughness 0 (finite_or_zero before the face_specular clamp); ao is
    // finite_or_zero then clamped to [0, 1], so NaN/Inf ao reads as 0 and
    // ao above 1 reads as 1; NaN thickness reads as thickness 0.
    const f32 nan = std::nanf("");
    const Vec3 albedo_nan{nan, nan, nan};
    const Vec3 albedo_nan_out = skin(front, albedo_nan, radiance);
    CHECK_VEC3_NEAR(albedo_nan_out, skin(front, albedo_zero, radiance), 1.0e-6f);
    const Vec3 radiance_inf_x{INFINITY, 0.7f, 0.5f};
    const Vec3 radiance_zero_x{0.0f, 0.7f, 0.5f};
    CHECK_VEC3_NEAR(skin(front, albedo, radiance_inf_x), skin(front, albedo, radiance_zero_x),
                    1.0e-6f);
    const Vec3 rough_zero = renderer::face::skin_lighting(normal, view, front, albedo, radiance,
                                                          0.0f, 1.0f, params);
    const Vec3 rough_nan = renderer::face::skin_lighting(normal, view, front, albedo, radiance,
                                                         nan, 1.0f, params);
    CHECK_VEC3_NEAR(rough_nan, rough_zero, 1.0e-6f);
    const Vec3 ao_zero = renderer::face::skin_lighting(normal, view, front, albedo, radiance,
                                                       0.5f, 0.0f, params);
    CHECK_VEC3_NEAR(renderer::face::skin_lighting(normal, view, front, albedo, radiance, 0.5f,
                                                  nan, params),
                    ao_zero, 1.0e-6f);
    CHECK_VEC3_NEAR(renderer::face::skin_lighting(normal, view, front, albedo, radiance, 0.5f,
                                                  INFINITY, params),
                    ao_zero, 1.0e-6f);
    CHECK_VEC3_NEAR(renderer::face::skin_lighting(normal, view, front, albedo, radiance, 0.5f, 2.0f,
                                                  params),
                    lit, 1.0e-6f);
    renderer::face::FaceMaterialParams thick_nan = params;
    thick_nan.skin_thickness = nan;
    CHECK_VEC3_NEAR(renderer::face::skin_lighting(normal, view, back, albedo, radiance, 0.5f,
                                                  1.0f, thick_nan),
                    renderer::face::skin_lighting(normal, view, back, albedo, radiance, 0.5f, 1.0f,
                                                  thin),
                    1.0e-6f);
}

TEST_CASE(face_eye_lighting_zero_linear_and_backlight_floor) {
    const Vec3 normal{0.0f, 0.0f, 1.0f};
    const Vec3 tangent{1.0f, 0.0f, 0.0f};
    const Vec3 bitangent{0.0f, 1.0f, 0.0f};
    const Vec3 view{0.0f, 0.0f, 1.0f};
    const Vec3 front{0.0f, 0.0f, 1.0f};
    const Vec3 back{0.0f, 0.0f, -1.0f};
    const Vec2 uv_center{0.5f, 0.5f};
    const Vec2 uv_sclera{0.02f, 0.5f};
    const Vec2 gaze_zero{0.0f, 0.0f};
    const Vec3 iris_tint{0.35f, 0.22f, 0.12f};
    const Vec3 radiance{0.9f, 0.7f, 0.5f};
    const Vec3 zero3{0.0f, 0.0f, 0.0f};
    const renderer::face::EyeParams eye_params;
    renderer::face::EyeParams no_refraction = eye_params;
    no_refraction.refraction = 0.0f;

    auto eye = [&](Vec3 light, Vec2 uv, Vec3 color, const renderer::face::EyeParams& p) {
        return renderer::face::eye_lighting(normal, tangent, bitangent, view, light, uv, gaze_zero,
                                            p, iris_tint, color);
    };

    // Zero radiance gives zero at both masks and both light extremes. The eye
    // masks and catchlight are computed inside eye_shading from directions
    // only, never from light_color, so the whole output stays linear in it.
    CHECK_VEC3_NEAR(eye(front, uv_center, zero3, eye_params), zero3, 1.0e-6f);
    CHECK_VEC3_NEAR(eye(back, uv_center, zero3, eye_params), zero3, 1.0e-6f);
    CHECK_VEC3_NEAR(eye(front, uv_sclera, zero3, eye_params), zero3, 1.0e-6f);
    CHECK_VEC3_NEAR(eye(back, uv_sclera, zero3, eye_params), zero3, 1.0e-6f);

    const Vec3 lit = eye(front, uv_center, radiance, eye_params);
    CHECK(lit.x > 0.0f && lit.y > 0.0f && lit.z > 0.0f);
    CHECK_VEC3_NEAR(eye(front, uv_center, radiance * 2.0f, eye_params), lit * 2.0f, 1.0e-6f);
    const Vec3 radiance_red{1.8f, 0.7f, 0.5f};
    const Vec3 red_doubled = eye(front, uv_sclera, radiance_red, eye_params);
    const Vec3 sclera_lit = eye(front, uv_sclera, radiance, eye_params);
    CHECK_NEAR(red_doubled.x, sclera_lit.x * 2.0f, 1.0e-6f);
    CHECK_NEAR(red_doubled.y, sclera_lit.y, 1.0e-6f);
    CHECK_NEAR(red_doubled.z, sclera_lit.z, 1.0e-6f);

    // Backlight branch: composed eye clamps NoL at 0 (FaceShading.h:414) but
    // the diffuse factor keeps its positive floor, so the backlit output is
    // strictly positive, not Lambert-zero. At the head-on front geometry the
    // specular and catchlight also peak while at head-on backlight the half
    // vector degenerates, so front strictly exceeds back per channel.
    const Vec3 back_center = eye(back, uv_center, radiance, eye_params);
    CHECK(back_center.x > 0.0f && back_center.y > 0.0f && back_center.z > 0.0f);
    CHECK(lit.x > back_center.x && lit.y > back_center.y && lit.z > back_center.z);
    const Vec3 back_sclera = eye(back, uv_sclera, radiance, eye_params);
    CHECK(back_sclera.x > 0.0f && back_sclera.y > 0.0f && back_sclera.z > 0.0f);
    CHECK(sclera_lit.x > back_sclera.x && sclera_lit.y > back_sclera.y &&
          sclera_lit.z > back_sclera.z);

    // refraction = 0 removes the corneal rim exactly (FaceShading.h:140). With
    // zero gaze the lens offset is zero at both gains, so the masks are
    // identical and the difference is the rim term alone: strictly positive
    // per channel (the rim factor is a positive Fresnel term at head-on view).
    const Vec3 rim_center = lit - eye(front, uv_center, radiance, no_refraction);
    CHECK(rim_center.x > 0.0f && rim_center.y > 0.0f && rim_center.z > 0.0f);
    const Vec3 rim_sclera_back = back_sclera - eye(back, uv_sclera, radiance, no_refraction);
    CHECK(rim_sclera_back.x > 0.0f && rim_sclera_back.y > 0.0f && rim_sclera_back.z > 0.0f);

    // Sanitize identities: NaN uv/gaze/iris read as 0 (finite_or_zero inside
    // eye_shading and finite_vec3 on the tint); NaN EyeParams fields read as
    // the all-zero field values after their individual clamps.
    const f32 nan = std::nanf("");
    const Vec2 uv_nan{nan, nan};
    const Vec2 gaze_nan{nan, nan};
    const Vec2 uv_zero{0.0f, 0.0f};
    const Vec3 uv_nan_out = renderer::face::eye_lighting(normal, tangent, bitangent, view, front,
                                                         uv_nan, gaze_zero, eye_params, iris_tint,
                                                         radiance);
    const Vec3 uv_zero_out = renderer::face::eye_lighting(normal, tangent, bitangent, view, front,
                                                          uv_zero, gaze_zero, eye_params, iris_tint,
                                                          radiance);
    CHECK_VEC3_NEAR(uv_nan_out, uv_zero_out, 1.0e-6f);
    const Vec3 gaze_nan_out = renderer::face::eye_lighting(normal, tangent, bitangent, view, front,
                                                           uv_center, gaze_nan, eye_params,
                                                           iris_tint, radiance);
    CHECK_VEC3_NEAR(gaze_nan_out, lit, 1.0e-6f);
    const Vec3 iris_nan{nan, nan, nan};
    const Vec3 iris_zero{0.0f, 0.0f, 0.0f};
    CHECK_VEC3_NEAR(renderer::face::eye_lighting(normal, tangent, bitangent, view, front, uv_center,
                                                 gaze_zero, eye_params, iris_nan, radiance),
                    renderer::face::eye_lighting(normal, tangent, bitangent, view, front, uv_center,
                                                 gaze_zero, eye_params, iris_zero, radiance),
                    1.0e-6f);
    renderer::face::EyeParams nan_params;
    nan_params.iris_radius = nan;
    nan_params.pupil_radius = nan;
    nan_params.limbal_width = nan;
    nan_params.parallax = nan;
    nan_params.cornea_ior = nan;
    nan_params.refraction = nan;
    renderer::face::EyeParams zero_params;
    zero_params.iris_radius = 0.0f;
    zero_params.pupil_radius = 0.0f;
    zero_params.limbal_width = 0.0f;
    zero_params.parallax = 0.0f;
    zero_params.cornea_ior = 0.0f;
    zero_params.refraction = 0.0f;
    CHECK_VEC3_NEAR(eye(front, uv_center, radiance, nan_params),
                    eye(front, uv_center, radiance, zero_params), 1.0e-6f);
}

TEST_CASE(face_teeth_lighting_zero_linear_and_backlight_clamp) {
    const Vec3 normal{0.0f, 0.0f, 1.0f};
    const Vec3 view{0.0f, 0.0f, 1.0f};
    const Vec3 front{0.0f, 0.0f, 1.0f};
    const Vec3 back{0.0f, 0.0f, -1.0f};
    const Vec3 albedo{0.85f, 0.82f, 0.75f};
    const Vec3 albedo_zero{0.0f, 0.0f, 0.0f};
    const Vec3 radiance{0.9f, 0.7f, 0.5f};
    const Vec3 zero3{0.0f, 0.0f, 0.0f};

    auto teeth = [&](Vec3 light, Vec3 base, Vec3 color, f32 roughness, f32 translucency) {
        renderer::face::FaceMaterialParams params;
        params.teeth_translucency = translucency;
        return renderer::face::teeth_lighting(normal, view, light, base, color, roughness, params);
    };

    CHECK_VEC3_NEAR(teeth(front, albedo, zero3, 0.0f, 0.25f), zero3, 1.0e-6f);
    CHECK_VEC3_NEAR(teeth(back, albedo, zero3, 0.0f, 0.25f), zero3, 1.0e-6f);

    const Vec3 lit = teeth(front, albedo, radiance, 0.0f, 0.25f);
    CHECK(lit.x > 0.0f && lit.y > 0.0f && lit.z > 0.0f);
    CHECK_VEC3_NEAR(teeth(front, albedo, radiance * 2.0f, 0.0f, 0.25f), lit * 2.0f, 1.0e-6f);
    const Vec3 radiance_red{1.8f, 0.7f, 0.5f};
    const Vec3 red_doubled = teeth(front, albedo, radiance_red, 0.0f, 0.25f);
    CHECK_NEAR(red_doubled.x, lit.x * 2.0f, 1.0e-6f);
    CHECK_NEAR(red_doubled.y, lit.y, 1.0e-6f);
    CHECK_NEAR(red_doubled.z, lit.z, 1.0e-6f);

    // Backlight: the wrapped diffuse saturates to 0 at NoL=-1 and the dentine
    // translucency is the only surviving diffuse term. Zeroing the authored
    // translucency therefore zeroes the diffuse exactly: the result equals
    // the albedo=0 run at the same geometry (specular only, still positive
    // because the enamel specular factor keeps its base at enamel=0), and it
    // does not depend on translucency at front light, where behind=0.
    const Vec3 back_spec = teeth(back, albedo_zero, radiance, 0.0f, 0.25f);
    CHECK(back_spec.x > 0.0f && back_spec.y > 0.0f && back_spec.z > 0.0f);
    const Vec3 back_no_trans = teeth(back, albedo, radiance, 0.0f, 0.0f);
    CHECK_VEC3_NEAR(back_no_trans, back_spec, 1.0e-6f);
    const Vec3 back_excess = teeth(back, albedo, radiance, 0.0f, 1.0f) - back_spec;
    CHECK(back_excess.x > 0.0f && back_excess.y > 0.0f && back_excess.z > 0.0f);
    const Vec3 front_excess = lit - teeth(front, albedo_zero, radiance, 0.0f, 0.25f);
    CHECK(front_excess.x > back_excess.x && front_excess.y > back_excess.y &&
          front_excess.z > back_excess.z);
    CHECK_VEC3_NEAR(teeth(front, albedo, radiance, 0.0f, 0.0f),
                    teeth(front, albedo, radiance, 0.0f, 1.0f), 1.0e-6f);

    // Coating branch: roughness below 0.25 takes the wet factor, above it the
    // drier one (FaceShading.h:434), so the front diffuse excess is strictly
    // larger wet than dry at identical geometry.
    const Vec3 dry_excess = teeth(front, albedo, radiance, 0.5f, 0.25f) -
                            teeth(front, albedo_zero, radiance, 0.5f, 0.25f);
    CHECK(front_excess.x > dry_excess.x && front_excess.y > dry_excess.y &&
          front_excess.z > dry_excess.z);

    // Sanitize identities: NaN roughness reads as 0 (wet branch) through
    // finite_or_zero; NaN translucency reads as 0; NaN albedo as zero albedo.
    const f32 nan = std::nanf("");
    CHECK_VEC3_NEAR(teeth(front, albedo, radiance, nan, 0.25f), lit, 1.0e-6f);
    CHECK_VEC3_NEAR(teeth(back, albedo, radiance, 0.0f, nan), back_no_trans, 1.0e-6f);
    const Vec3 albedo_nan{nan, nan, nan};
    CHECK_VEC3_NEAR(teeth(front, albedo_nan, radiance, 0.0f, 0.25f),
                    teeth(front, albedo_zero, radiance, 0.0f, 0.25f), 1.0e-6f);
}

TEST_CASE(face_lip_lighting_zero_linear_and_backlight_clamp) {
    const Vec3 normal{0.0f, 0.0f, 1.0f};
    const Vec3 view{0.0f, 0.0f, 1.0f};
    const Vec3 front{0.0f, 0.0f, 1.0f};
    const Vec3 back{0.0f, 0.0f, -1.0f};
    const Vec3 albedo{0.75f, 0.45f, 0.42f};
    const Vec3 albedo_zero{0.0f, 0.0f, 0.0f};
    const Vec3 radiance{0.9f, 0.7f, 0.5f};
    const Vec3 zero3{0.0f, 0.0f, 0.0f};

    auto lip = [&](Vec3 light, Vec3 base, Vec3 color, f32 roughness, f32 scatter) {
        renderer::face::FaceMaterialParams params;
        params.lip_scatter = scatter;
        return renderer::face::lip_lighting(normal, view, light, base, color, roughness, params);
    };

    CHECK_VEC3_NEAR(lip(front, albedo, zero3, 0.3f, 0.35f), zero3, 1.0e-6f);
    CHECK_VEC3_NEAR(lip(back, albedo, zero3, 0.3f, 0.35f), zero3, 1.0e-6f);

    const Vec3 lit = lip(front, albedo, radiance, 0.3f, 0.35f);
    CHECK(lit.x > 0.0f && lit.y > 0.0f && lit.z > 0.0f);
    CHECK_VEC3_NEAR(lip(front, albedo, radiance * 2.0f, 0.3f, 0.35f), lit * 2.0f, 1.0e-6f);
    const Vec3 radiance_red{1.8f, 0.7f, 0.5f};
    const Vec3 red_doubled = lip(front, albedo, radiance_red, 0.3f, 0.35f);
    CHECK_NEAR(red_doubled.x, lit.x * 2.0f, 1.0e-6f);
    CHECK_NEAR(red_doubled.y, lit.y, 1.0e-6f);
    CHECK_NEAR(red_doubled.z, lit.z, 1.0e-6f);

    // Backlight: the wrapped diffuse saturates to 0 at NoL=-1 and only the
    // terminator scatter term survives in diffuse. Zeroing lip_scatter
    // therefore zeroes the diffuse exactly: the result equals the albedo=0
    // run (specular only, still positive through the gloss floor), and the
    // output does not depend on scatter at front light, where the terminator
    // factor is 0. With scatter authored, the back excess is positive but
    // below the front excess (front bracket 1; scatter is capped at 0.5 and
    // tint-weighted by <= 1 components).
    const Vec3 back_spec = lip(back, albedo_zero, radiance, 0.3f, 0.35f);
    CHECK(back_spec.x > 0.0f && back_spec.y > 0.0f && back_spec.z > 0.0f);
    const Vec3 back_no_scatter = lip(back, albedo, radiance, 0.3f, 0.0f);
    CHECK_VEC3_NEAR(back_no_scatter, back_spec, 1.0e-6f);
    const Vec3 back_excess = lip(back, albedo, radiance, 0.3f, 0.5f) - back_spec;
    CHECK(back_excess.x > 0.0f && back_excess.y > 0.0f && back_excess.z > 0.0f);
    const Vec3 front_excess = lit - lip(front, albedo_zero, radiance, 0.3f, 0.35f);
    CHECK(front_excess.x > back_excess.x && front_excess.y > back_excess.y &&
          front_excess.z > back_excess.z);
    CHECK_VEC3_NEAR(lip(front, albedo, radiance, 0.3f, 0.0f), lip(front, albedo, radiance, 0.3f, 1.0f),
                    1.0e-6f);

    // Gloss gate: composed lip feeds gloss = 1 - roughness into lip_surface,
    // which saturates it, so roughness >= 1 zeroes the specular; with zero
    // albedo there is then nothing left at all.
    CHECK_VEC3_NEAR(lip(front, albedo_zero, radiance, 1.0f, 0.35f), zero3, 1.0e-6f);
    CHECK_VEC3_NEAR(lip(front, albedo_zero, radiance, 2.0f, 0.35f), zero3, 1.0e-6f);

    // Sanitize identities: NaN roughness reads as 0 through finite_or_zero
    // (gloss input 1); NaN lip_scatter reads as 0; NaN albedo as zero albedo.
    const f32 nan = std::nanf("");
    CHECK_VEC3_NEAR(lip(front, albedo, radiance, nan, 0.35f),
                    lip(front, albedo, radiance, 0.0f, 0.35f), 1.0e-6f);
    CHECK_VEC3_NEAR(lip(back, albedo, radiance, 0.3f, nan), back_no_scatter, 1.0e-6f);
    const Vec3 albedo_nan{nan, nan, nan};
    CHECK_VEC3_NEAR(lip(front, albedo_nan, radiance, 0.3f, 0.35f),
                    lip(front, albedo_zero, radiance, 0.3f, 0.35f), 1.0e-6f);
}

TEST_CASE(face_hair_lighting_zero_linear_secondary_and_backlight) {
    const Vec3 normal{0.0f, 0.0f, 1.0f};
    const Vec3 tangent{0.0f, 1.0f, 0.0f};
    const Vec3 view{0.0f, 0.0f, 1.0f};
    const Vec3 front{0.0f, 0.0f, 1.0f};
    const Vec3 back{0.0f, 0.0f, -1.0f};
    const Vec3 albedo{0.8f, 0.6f, 0.5f};
    const Vec3 albedo_zero{0.0f, 0.0f, 0.0f};
    const Vec3 radiance{0.9f, 0.7f, 0.5f};
    const Vec3 zero3{0.0f, 0.0f, 0.0f};
    const renderer::face::FaceMaterialParams params;

    auto hair = [&](Vec3 light, Vec3 base, Vec3 color, const renderer::face::HairParams& hair_params) {
        return renderer::face::hair_lighting(normal, tangent, view, light, base, color, 0.5f,
                                             hair_params, params);
    };
    auto with_secondary = [&](f32 secondary) {
        renderer::face::HairParams hair_params;
        hair_params.shift = 0.06f;
        hair_params.secondary = secondary;
        hair_params.opacity = 0.85f;
        return hair_params;
    };

    CHECK_VEC3_NEAR(hair(front, albedo, zero3, with_secondary(0.12f)), zero3, 1.0e-6f);
    CHECK_VEC3_NEAR(hair(back, albedo, zero3, with_secondary(0.12f)), zero3, 1.0e-6f);

    const Vec3 lit = hair(front, albedo, radiance, with_secondary(0.12f));
    CHECK(lit.x > 0.0f && lit.y > 0.0f && lit.z > 0.0f);
    CHECK_VEC3_NEAR(hair(front, albedo, radiance * 2.0f, with_secondary(0.12f)), lit * 2.0f,
                    1.0e-6f);
    const Vec3 radiance_red{1.8f, 0.7f, 0.5f};
    const Vec3 red_doubled = hair(front, albedo, radiance_red, with_secondary(0.12f));
    CHECK_NEAR(red_doubled.x, lit.x * 2.0f, 1.0e-6f);
    CHECK_NEAR(red_doubled.y, lit.y, 1.0e-6f);
    CHECK_NEAR(red_doubled.z, lit.z, 1.0e-6f);

    // Secondary lobe contract (FaceShading.h:467): secondary == 0 removes the
    // wider shifted lobe exactly and nothing else. At this head-on geometry
    // both lobes are positive, so turning the gain on adds a strictly
    // positive increment per channel, and the increment is linear in the
    // gain because the gain is clamped to [0, 1] and then multiplies only the
    // secondary term. Gains outside [0, 1] saturate to the endpoints, and a
    // NaN/Inf gain reads as 0 through finite_or_zero.
    const Vec3 sec0 = hair(front, albedo, radiance, with_secondary(0.0f));
    const Vec3 sec25 = hair(front, albedo, radiance, with_secondary(0.25f));
    const Vec3 sec50 = hair(front, albedo, radiance, with_secondary(0.5f));
    const Vec3 sec1 = hair(front, albedo, radiance, with_secondary(1.0f));
    const Vec3 inc25 = sec25 - sec0;
    const Vec3 inc50 = sec50 - sec0;
    const Vec3 inc100 = sec1 - sec0;
    CHECK(inc100.x > 0.0f && inc100.y > 0.0f && inc100.z > 0.0f);
    CHECK(sec50.x > sec0.x && sec50.y > sec0.y && sec50.z > sec0.z);
    CHECK_VEC3_NEAR(inc50, inc25 * 2.0f, 1.0e-6f);
    CHECK_VEC3_NEAR(hair(front, albedo, radiance, with_secondary(2.0f)), sec1, 1.0e-6f);
    CHECK_VEC3_NEAR(hair(front, albedo, radiance, with_secondary(-1.0f)), sec0, 1.0e-6f);
    const f32 nan = std::nanf("");
    CHECK_VEC3_NEAR(hair(front, albedo, radiance, with_secondary(nan)), sec0, 1.0e-6f);
    CHECK_VEC3_NEAR(hair(front, albedo, radiance, with_secondary(INFINITY)), sec0, 1.0e-6f);

    // The primary lobe stays at secondary == 0: with shift 0, a strand
    // tangent perpendicular to the half vector gives primary lobe 1 while a
    // tangent parallel to it gives 0, and diffuse/backlit do not read the
    // tangent at all, so the perpendicular run must exceed the parallel run
    // per channel even though the secondary gain is 0 in both.
    renderer::face::HairParams no_shift_sec0;
    no_shift_sec0.shift = 0.0f;
    no_shift_sec0.secondary = 0.0f;
    no_shift_sec0.opacity = 0.85f;
    const Vec3 perpendicular = renderer::face::hair_lighting(normal, tangent, view, front, albedo,
                                                             radiance, 0.5f, no_shift_sec0, params);
    const Vec3 parallel = renderer::face::hair_lighting(normal, front, view, front, albedo, radiance,
                                                        0.5f, no_shift_sec0, params);
    CHECK(perpendicular.x > parallel.x && perpendicular.y > parallel.y &&
          perpendicular.z > parallel.z);

    // Backlight: the wrapped diffuse saturates to 0 at NoL=-1, but backlit
    // strand transmission (documented cap 0.35) and the highlight survive.
    // With shift 0 and secondary 0 the specular is identical front and back
    // (front half vector is perpendicular to the tangent; back half vector
    // degenerates to zero, and dot with the tangent is 0 either way, giving
    // lobe 1), so the back excess over albedo=0 is positive yet strictly
    // below the front excess, whose diffuse bracket is 1.
    const Vec3 front_excess = perpendicular - hair(front, albedo_zero, radiance, no_shift_sec0);
    const Vec3 back_excess = hair(back, albedo, radiance, no_shift_sec0) -
                             hair(back, albedo_zero, radiance, no_shift_sec0);
    CHECK(back_excess.x > 0.0f && back_excess.y > 0.0f && back_excess.z > 0.0f);
    CHECK(front_excess.x > back_excess.x && front_excess.y > back_excess.y &&
          front_excess.z > back_excess.z);

    // Sanitize identities: Inf shift reads as 0 through finite_or_zero (not
    // as the +1 clamp end); NaN anisotropy reads as 0; NaN roughness reads
    // as roughness 0 before the lobe roughness clamp.
    renderer::face::HairParams inf_params;
    inf_params.shift = INFINITY;
    inf_params.secondary = INFINITY;
    inf_params.opacity = 0.85f;
    renderer::face::HairParams zero_params;
    zero_params.shift = 0.0f;
    zero_params.secondary = 0.0f;
    zero_params.opacity = 0.85f;
    CHECK_VEC3_NEAR(hair(front, albedo, radiance, inf_params), hair(front, albedo, radiance, zero_params),
                    1.0e-6f);
    renderer::face::FaceMaterialParams aniso_nan = params;
    aniso_nan.hair_anisotropy = nan;
    CHECK_VEC3_NEAR(renderer::face::hair_lighting(normal, tangent, view, front, albedo, radiance,
                                                  0.5f, with_secondary(0.12f), aniso_nan),
                    lit, 1.0e-6f);
    CHECK_VEC3_NEAR(renderer::face::hair_lighting(normal, tangent, view, front, albedo, radiance,
                                                  nan, with_secondary(0.12f), params),
                    renderer::face::hair_lighting(normal, tangent, view, front, albedo, radiance,
                                                  0.0f, with_secondary(0.12f), params),
                    1.0e-6f);
    const Vec3 albedo_nan{nan, nan, nan};
    CHECK_VEC3_NEAR(hair(front, albedo_nan, radiance, with_secondary(0.12f)),
                    hair(front, albedo_zero, radiance, with_secondary(0.12f)), 1.0e-6f);
}

TEST_CASE(face_composed_lighting_nonfinite_and_extreme_inputs_stay_finite) {
    const Vec3 normal{0.0f, 0.0f, 1.0f};
    const Vec3 tangent{1.0f, 0.0f, 0.0f};
    const Vec3 bitangent{0.0f, 1.0f, 0.0f};
    const Vec3 strand{0.0f, 1.0f, 0.0f};
    const Vec3 view{0.0f, 0.0f, 1.0f};
    const Vec3 front{0.0f, 0.0f, 1.0f};
    const Vec3 albedo{0.8f, 0.6f, 0.5f};
    const Vec3 radiance{0.9f, 0.7f, 0.5f};
    const Vec3 zero3{0.0f, 0.0f, 0.0f};
    const f32 nan = std::nanf("");
    const Vec3 nan3{nan, nan, nan};
    const renderer::face::FaceMaterialParams params;
    const renderer::face::EyeParams eye_params;
    const renderer::face::HairParams hair_params;

    auto all_finite = [](Vec3 value) {
        return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
    };

    // Degenerate zero geometry: normalize() of a zero vector is zero, every
    // dot is 0, and the surface saturates keep the results finite. Fully NaN
    // geometry sanitizes componentwise to exactly that zero geometry.
    const Vec3 skin_zero = renderer::face::skin_lighting(zero3, zero3, zero3, albedo, radiance,
                                                         0.5f, 1.0f, params);
    CHECK(all_finite(skin_zero));
    CHECK_VEC3_NEAR(renderer::face::skin_lighting(nan3, nan3, nan3, albedo, radiance, 0.5f, 1.0f,
                                                  params),
                    skin_zero, 1.0e-6f);
    const Vec3 eye_zero = renderer::face::eye_lighting(zero3, zero3, zero3, zero3, zero3,
                                                       Vec2{0.5f, 0.5f}, Vec2{0.0f, 0.0f}, eye_params,
                                                       albedo, radiance);
    CHECK(all_finite(eye_zero));
    CHECK_VEC3_NEAR(renderer::face::eye_lighting(nan3, nan3, nan3, nan3, nan3, Vec2{0.5f, 0.5f},
                                                 Vec2{0.0f, 0.0f}, eye_params, albedo, radiance),
                    eye_zero, 1.0e-6f);
    const Vec3 teeth_zero = renderer::face::teeth_lighting(zero3, zero3, zero3, albedo, radiance,
                                                           0.5f, params);
    CHECK(all_finite(teeth_zero));
    CHECK_VEC3_NEAR(renderer::face::teeth_lighting(nan3, nan3, nan3, albedo, radiance, 0.5f,
                                                   params),
                    teeth_zero, 1.0e-6f);
    const Vec3 lip_zero = renderer::face::lip_lighting(zero3, zero3, zero3, albedo, radiance, 0.5f,
                                                       params);
    CHECK(all_finite(lip_zero));
    CHECK_VEC3_NEAR(renderer::face::lip_lighting(nan3, nan3, nan3, albedo, radiance, 0.5f, params),
                    lip_zero, 1.0e-6f);
    const Vec3 hair_zero = renderer::face::hair_lighting(zero3, zero3, zero3, zero3, albedo, radiance,
                                                         0.5f, hair_params, params);
    CHECK(all_finite(hair_zero));
    CHECK_VEC3_NEAR(renderer::face::hair_lighting(nan3, nan3, nan3, nan3, albedo, radiance, 0.5f,
                                                  hair_params, params),
                    hair_zero, 1.0e-6f);

    // An Inf radiance component sanitizes to 0 in that component only, for
    // every composed entry point (finite_vec3 before any arithmetic).
    const Vec3 radiance_inf_x{INFINITY, 0.7f, 0.5f};
    const Vec3 radiance_zero_x{0.0f, 0.7f, 0.5f};
    CHECK_VEC3_NEAR(renderer::face::skin_lighting(normal, view, front, albedo, radiance_inf_x, 0.5f,
                                                  1.0f, params),
                    renderer::face::skin_lighting(normal, view, front, albedo, radiance_zero_x, 0.5f,
                                                  1.0f, params),
                    1.0e-6f);
    CHECK_VEC3_NEAR(renderer::face::eye_lighting(normal, tangent, bitangent, view, front,
                                                 Vec2{0.5f, 0.5f}, Vec2{0.0f, 0.0f}, eye_params,
                                                 albedo, radiance_inf_x),
                    renderer::face::eye_lighting(normal, tangent, bitangent, view, front,
                                                 Vec2{0.5f, 0.5f}, Vec2{0.0f, 0.0f}, eye_params,
                                                 albedo, radiance_zero_x),
                    1.0e-6f);
    CHECK_VEC3_NEAR(renderer::face::teeth_lighting(normal, view, front, albedo, radiance_inf_x, 0.0f,
                                                   params),
                    renderer::face::teeth_lighting(normal, view, front, albedo, radiance_zero_x, 0.0f,
                                                   params),
                    1.0e-6f);
    CHECK_VEC3_NEAR(renderer::face::lip_lighting(normal, view, front, albedo, radiance_inf_x, 0.3f,
                                                 params),
                    renderer::face::lip_lighting(normal, view, front, albedo, radiance_zero_x, 0.3f,
                                                 params),
                    1.0e-6f);
    CHECK_VEC3_NEAR(renderer::face::hair_lighting(normal, strand, view, front, albedo,
                                                  radiance_inf_x, 0.5f, hair_params, params),
                    renderer::face::hair_lighting(normal, strand, view, front, albedo,
                                                  radiance_zero_x, 0.5f, hair_params, params),
                    1.0e-6f);

    // Extreme finite radiance stays finite: radiance is never clamped, so a
    // huge but representable light colour scales the bounded bracket.
    const Vec3 huge{1.0e30f, 1.0e30f, 1.0e30f};
    CHECK(all_finite(renderer::face::skin_lighting(normal, view, front, albedo, huge, 0.5f, 1.0f,
                                                   params)));
    CHECK(all_finite(renderer::face::eye_lighting(normal, tangent, bitangent, view, front,
                                                  Vec2{0.5f, 0.5f}, Vec2{0.0f, 0.0f}, eye_params,
                                                  albedo, huge)));
    CHECK(all_finite(renderer::face::teeth_lighting(normal, view, front, albedo, huge, 0.0f,
                                                    params)));
    CHECK(all_finite(renderer::face::lip_lighting(normal, view, front, albedo, huge, 0.3f, params)));
    CHECK(all_finite(renderer::face::hair_lighting(normal, strand, view, front, albedo, huge, 0.5f,
                                                   hair_params, params)));

    // Extreme roughness scalars clamp inside face_specular / saturate in the
    // surface terms, so the outputs stay finite at both ends.
    for (const f32 roughness : {-1.0e30f, 1.0e30f}) {
        CHECK(all_finite(renderer::face::skin_lighting(normal, view, front, albedo, radiance,
                                                       roughness, 1.0f, params)));
        CHECK(all_finite(renderer::face::teeth_lighting(normal, view, front, albedo, radiance,
                                                        roughness, params)));
        CHECK(all_finite(renderer::face::lip_lighting(normal, view, front, albedo, radiance,
                                                      roughness, params)));
        CHECK(all_finite(renderer::face::hair_lighting(normal, strand, view, front, albedo, radiance,
                                                       roughness, hair_params, params)));
    }
}

TEST_CASE(face_composed_lighting_huge_geometry_matches_unit_direction) {
    // A geometry direction scaled by 1e30 is the same direction at unit
    // length. Every composed entry point dots its directions (directly, or
    // through the eye tangent-frame dots in eye_lighting), so at that scale
    // the unscaled dots are inf/NaN and the output used to be NaN for the
    // eye (inf / inf in the tangent-frame normalize) and silently wrong for
    // the rest. The composed calls now rescale a direction whose squared
    // length overflowed before any dot, so the huge run must stay finite and
    // match the unit run. The tolerance is float-rounding scale: the rescale
    // rounds through a max-component division, and the hair lobe pow
    // amplifies a rounding step by its exponent.
    const f32 scale = 1.0e30f;
    const Vec3 albedo{0.8f, 0.6f, 0.5f};
    const Vec3 radiance{0.9f, 0.7f, 0.5f};
    const Vec2 uv_center{0.5f, 0.5f};
    const Vec2 uv_sclera{0.02f, 0.5f};
    const Vec2 gaze_zero{0.0f, 0.0f};
    const renderer::face::FaceMaterialParams params;
    const renderer::face::EyeParams eye_params;
    const renderer::face::HairParams hair_params;

    auto all_finite = [](Vec3 value) {
        return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
    };
    auto scaled = [scale](Vec3 value) { return value * scale; };

    // One frame at a time: unit expectations are the same calls with the
    // unscaled directions, huge expectations with every direction scaled.
    auto check_frame = [&](Vec3 normal, Vec3 tangent, Vec3 bitangent, Vec3 view, Vec3 light) {
        const Vec3 skin_unit = renderer::face::skin_lighting(normal, view, light, albedo, radiance,
                                                             0.5f, 1.0f, params);
        const Vec3 skin_huge = renderer::face::skin_lighting(scaled(normal), scaled(view),
                                                             scaled(light), albedo, radiance, 0.5f,
                                                             1.0f, params);
        CHECK(all_finite(skin_huge));
        CHECK_VEC3_NEAR(skin_huge, skin_unit, 1.0e-5f);

        const Vec3 eye_unit = renderer::face::eye_lighting(normal, tangent, bitangent, view, light,
                                                           uv_center, gaze_zero, eye_params, albedo,
                                                           radiance);
        const Vec3 eye_huge =
            renderer::face::eye_lighting(scaled(normal), scaled(tangent), scaled(bitangent),
                                         scaled(view), scaled(light), uv_center, gaze_zero,
                                         eye_params, albedo, radiance);
        CHECK(all_finite(eye_huge));
        CHECK_VEC3_NEAR(eye_huge, eye_unit, 1.0e-5f);
        const Vec3 eye_sclera_huge =
            renderer::face::eye_lighting(scaled(normal), scaled(tangent), scaled(bitangent),
                                         scaled(view), scaled(light), uv_sclera, gaze_zero,
                                         eye_params, albedo, radiance);
        CHECK(all_finite(eye_sclera_huge));
        CHECK_VEC3_NEAR(eye_sclera_huge,
                        renderer::face::eye_lighting(normal, tangent, bitangent, view, light,
                                                     uv_sclera, gaze_zero, eye_params, albedo,
                                                     radiance),
                        1.0e-5f);

        const Vec3 teeth_unit =
            renderer::face::teeth_lighting(normal, view, light, albedo, radiance, 0.0f, params);
        const Vec3 teeth_huge = renderer::face::teeth_lighting(scaled(normal), scaled(view),
                                                               scaled(light), albedo, radiance,
                                                               0.0f, params);
        CHECK(all_finite(teeth_huge));
        CHECK_VEC3_NEAR(teeth_huge, teeth_unit, 1.0e-5f);

        const Vec3 lip_unit =
            renderer::face::lip_lighting(normal, view, light, albedo, radiance, 0.3f, params);
        const Vec3 lip_huge = renderer::face::lip_lighting(scaled(normal), scaled(view),
                                                           scaled(light), albedo, radiance, 0.3f,
                                                           params);
        CHECK(all_finite(lip_huge));
        CHECK_VEC3_NEAR(lip_huge, lip_unit, 1.0e-5f);

        const Vec3 hair_unit = renderer::face::hair_lighting(normal, tangent, view, light, albedo,
                                                             radiance, 0.5f, hair_params, params);
        const Vec3 hair_huge =
            renderer::face::hair_lighting(scaled(normal), scaled(tangent), scaled(view),
                                          scaled(light), albedo, radiance, 0.5f, hair_params,
                                          params);
        CHECK(all_finite(hair_huge));
        CHECK_VEC3_NEAR(hair_huge, hair_unit, 1.0e-5f);
    };

    // Axis frame, head-on front and back light.
    const Vec3 axis_normal{0.0f, 0.0f, 1.0f};
    const Vec3 axis_tangent{1.0f, 0.0f, 0.0f};
    const Vec3 axis_bitangent{0.0f, 1.0f, 0.0f};
    check_frame(axis_normal, axis_tangent, axis_bitangent, axis_normal, axis_normal);
    check_frame(axis_normal, axis_tangent, axis_bitangent, axis_normal, Vec3{0.0f, 0.0f, -1.0f});

    // Oblique orthonormal frame: no dot component is axis-aligned, so the
    // tangent-frame dots overflow with mixed signs at this scale.
    const Vec3 oblique_normal = normalize(Vec3{1.0f, 2.0f, 3.0f});
    const Vec3 oblique_tangent =
        normalize(Vec3{1.0f, 0.0f, 0.0f} - oblique_normal * dot(Vec3{1.0f, 0.0f, 0.0f}, oblique_normal));
    const Vec3 oblique_bitangent = normalize(cross(oblique_normal, oblique_tangent));
    const Vec3 oblique_view = normalize(Vec3{0.3f, -0.2f, 1.0f});
    check_frame(oblique_normal, oblique_tangent, oblique_bitangent, oblique_view,
                normalize(Vec3{-0.4f, 0.5f, 1.0f}));
    check_frame(oblique_normal, oblique_tangent, oblique_bitangent, oblique_view,
                normalize(Vec3{0.2f, -0.3f, -1.0f}));

    // Rescaling is per-direction: with the frame at unit length and only the
    // view/light enormous, the eye tangent-frame dots alone would overflow.
    const Vec3 eye_mixed = renderer::face::eye_lighting(axis_normal, axis_tangent, axis_bitangent,
                                                        scaled(axis_normal), scaled(axis_normal),
                                                        uv_center, gaze_zero, eye_params, albedo,
                                                        radiance);
    CHECK(all_finite(eye_mixed));
    CHECK_VEC3_NEAR(eye_mixed,
                    renderer::face::eye_lighting(axis_normal, axis_tangent, axis_bitangent,
                                                 axis_normal, axis_normal, uv_center, gaze_zero,
                                                 eye_params, albedo, radiance),
                    1.0e-5f);
    const Vec3 skin_mixed = renderer::face::skin_lighting(axis_normal, scaled(axis_normal),
                                                          scaled(axis_normal), albedo, radiance,
                                                          0.5f, 1.0f, params);
    CHECK(all_finite(skin_mixed));
    CHECK_VEC3_NEAR(skin_mixed,
                    renderer::face::skin_lighting(axis_normal, axis_normal, axis_normal, albedo,
                                                  radiance, 0.5f, 1.0f, params),
                    1.0e-5f);
}
