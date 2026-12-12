#include "whale/renderer/FaceShading.h"
#include "test_framework.h"

#include <algorithm>
#include <cmath>

using namespace whale;

// Surface-level primitives of whale::renderer::face that the visage suite
// (tests/unit/visage/test_face_shading.cpp) does not reach: skin/teeth/lip
// samples, the Kajiya-Kay hair lobes and their composed specular, and the
// backlit-strand transmission. Oracles are hand-derived from the documented
// contracts in FaceShading.h (skin transmission formula, energy saturation,
// lobe geometry) at points where the arithmetic is exact in rationals/powers.

TEST_CASE(face_skin_surface_endpoints_and_thickness_falloff) {
    // Normal incidence: wrapped diffuse saturates to 1 for any wrap >= 0,
    // the terminator scatter vanishes (1 - saturate(NoL) = 0), and there is
    // no backlight because the light is not behind the surface.
    const renderer::face::SkinSample lit = renderer::face::skin_surface(1.0f, 0.45f, 0.4f, 0.3f);
    CHECK_NEAR(lit.wrap, 1.0f, 1.0e-6f);
    CHECK_NEAR(lit.scatter, 0.0f, 1.0e-6f);
    CHECK_NEAR(lit.transmission, 0.0f, 1.0e-6f);
    CHECK_NEAR(lit.energy, 1.0f, 1.0e-6f);

    // Full backlight, flat/thin, full scatter:
    //   wrap        saturate((-1 + w) / (1 + w)) = 0 for any w in [0, 1]
    //   scatter     terminator 1, curvature falloff 1 -> capped at 0.5
    //   transmission documented: scatter * 0.35 * (-NoL) * exp(-3*thickness)
    //               = 1 * 0.35 * 1 * exp(0) = 0.35
    //   energy      saturate(0 + 0.5 + 0.35) = 0.85
    const renderer::face::SkinSample thin = renderer::face::skin_surface(-1.0f, 0.0f, 0.0f, 1.0f);
    CHECK_NEAR(thin.wrap, 0.0f, 1.0e-6f);
    CHECK_NEAR(thin.scatter, 0.5f, 1.0e-6f);
    CHECK_NEAR(thin.transmission, 0.35f, 1.0e-6f);
    CHECK_NEAR(thin.energy, 0.85f, 1.0e-6f);

    // Same point at maximum thickness: transmission picks up exp(-3).
    const renderer::face::SkinSample thick =
        renderer::face::skin_surface(-1.0f, 0.0f, 1.0f, 1.0f);
    CHECK_NEAR(thick.transmission, 0.35f * std::exp(-3.0f), 1.0e-6f);
    CHECK_NEAR(thick.energy, 0.5f + 0.35f * std::exp(-3.0f), 1.0e-6f);

    // Half scatter at the same backlit point: 0.5 * 0.35 = 0.175, and the
    // scatter lobe itself reaches its 0.5 cap (0.5 * 1 * falloff 1).
    const renderer::face::SkinSample half =
        renderer::face::skin_surface(-1.0f, 0.0f, 0.0f, 0.5f);
    CHECK_NEAR(half.scatter, 0.5f, 1.0e-6f);
    CHECK_NEAR(half.transmission, 0.175f, 1.0e-6f);
    CHECK_NEAR(half.energy, 0.675f, 1.0e-6f);

    // Curvature widens the terminator falloff: at NoL=0 with scatter 1,
    // curvature 0 gives the 0.5 cap, curvature 1 gives 1 / (1 + 2) = 1/3.
    CHECK_NEAR(renderer::face::skin_surface(0.0f, 0.0f, 0.0f, 1.0f).scatter, 0.5f, 1.0e-6f);
    CHECK_NEAR(renderer::face::skin_surface(0.0f, 1.0f, 0.0f, 1.0f).scatter, 1.0f / 3.0f, 1.0e-6f);

    // Zero scatter kills both the scatter lobe and the transmission term,
    // and transmission is identically zero whenever NoL >= 0 (front light).
    for (const f32 no_l : {-1.0f, -0.5f, 0.0f, 0.5f, 1.0f}) {
        const renderer::face::SkinSample none = renderer::face::skin_surface(no_l, 0.45f, 0.0f, 0.0f);
        CHECK_NEAR(none.scatter, 0.0f, 1.0e-6f);
        CHECK_NEAR(none.transmission, 0.0f, 1.0e-6f);
    }
    for (f32 no_l = 0.0f; no_l <= 1.0f; no_l += 0.1f) {
        CHECK_NEAR(renderer::face::skin_surface(no_l, 0.45f, 0.0f, 1.0f).transmission, 0.0f, 1.0e-6f);
    }

    // Thickness attenuates transmission strictly (exp(-3t) is decreasing).
    const f32 t0 = renderer::face::skin_surface(-1.0f, 0.0f, 0.0f, 1.0f).transmission;
    const f32 t_half = renderer::face::skin_surface(-1.0f, 0.0f, 0.5f, 1.0f).transmission;
    const f32 t1 = renderer::face::skin_surface(-1.0f, 0.0f, 1.0f, 1.0f).transmission;
    CHECK(t0 > t_half);
    CHECK(t_half > t1);

    // Documented energy identity and field bounds over a grid, plus
    // non-finite inputs collapsing to finite bounded output.
    for (const f32 curvature : {0.0f, 0.45f, 1.0f}) {
        for (const f32 thickness : {0.0f, 0.4f, 1.0f}) {
            for (const f32 scatter : {0.0f, 0.3f, 1.0f}) {
                for (f32 no_l = -1.0f; no_l <= 1.0f; no_l += 0.25f) {
                    const renderer::face::SkinSample s =
                        renderer::face::skin_surface(no_l, curvature, thickness, scatter);
                    CHECK(std::isfinite(s.wrap) && std::isfinite(s.scatter) &&
                          std::isfinite(s.transmission) && std::isfinite(s.energy));
                    CHECK(s.wrap >= 0.0f && s.wrap <= 1.0f);
                    CHECK(s.scatter >= 0.0f && s.scatter <= 0.5f);
                    CHECK(s.transmission >= 0.0f && s.transmission <= 0.35f);
                    CHECK(s.energy >= 0.0f && s.energy <= 1.0f);
                    const f32 expected = std::min(
                        std::max(s.wrap + s.scatter + s.transmission, 0.0f), 1.0f);
                    CHECK_NEAR(s.energy, expected, 1.0e-6f);
                }
            }
        }
    }
    const renderer::face::SkinSample bad =
        renderer::face::skin_surface(std::nanf(""), std::nanf(""), std::nanf(""), std::nanf(""));
    CHECK(std::isfinite(bad.wrap) && std::isfinite(bad.scatter) && std::isfinite(bad.energy));
    CHECK(bad.transmission >= 0.0f && bad.transmission <= 0.35f);
}

TEST_CASE(face_teeth_surface_backlight_and_enamel_oracle) {
    // Fully wet enamel at normal incidence: diffuse reaches 1 (wrapped
    // diffuse is 1 at NoL=1 and the wet factor is 0.86 + 0.14 = 1), the
    // enamel weight is coating * saturate(NoL) = 1, and backlit dentine
    // transmission is zero in front light.
    const renderer::face::TeethSample wet =
        renderer::face::teeth_surface(1.0f, 1.0f, 1.0f);
    CHECK_NEAR(wet.diffuse, 1.0f, 1.0e-6f);
    CHECK_NEAR(wet.translucency, 0.0f, 1.0e-6f);
    CHECK_NEAR(wet.enamel, 1.0f, 1.0e-6f);

    // Dry enamel keeps the 0.86 diffuse floor and no enamel weight.
    const renderer::face::TeethSample dry =
        renderer::face::teeth_surface(1.0f, 0.0f, 1.0f);
    CHECK_NEAR(dry.diffuse, 0.86f, 1.0e-6f);
    CHECK_NEAR(dry.enamel, 0.0f, 1.0e-6f);

    // Full backlight: diffuse wrap is off (NoL=-1), dentine transmission is
    // translucency * 0.30 * behind^2, halved when fully coated (1 - 0.5).
    const renderer::face::TeethSample back_dry =
        renderer::face::teeth_surface(-1.0f, 0.0f, 1.0f);
    CHECK_NEAR(back_dry.diffuse, 0.0f, 1.0e-6f);
    CHECK_NEAR(back_dry.translucency, 0.30f, 1.0e-6f);
    CHECK_NEAR(back_dry.enamel, 0.0f, 1.0e-6f);
    CHECK_NEAR(renderer::face::teeth_surface(-1.0f, 1.0f, 1.0f).translucency, 0.15f, 1.0e-6f);
    CHECK_NEAR(renderer::face::teeth_surface(-1.0f, 0.0f, 0.5f).translucency, 0.15f, 1.0e-6f);
    // Half behind: behind^2 = 0.25, so 0.30 * 0.25 = 0.075.
    CHECK_NEAR(renderer::face::teeth_surface(-0.5f, 0.0f, 1.0f).translucency, 0.075f, 1.0e-6f);

    // Terminator: wrap(0, 0.3) = 0.3 / 1.3 by hand; enamel is 0 facing-wise.
    const renderer::face::TeethSample term =
        renderer::face::teeth_surface(0.0f, 1.0f, 0.25f);
    CHECK_NEAR(term.diffuse, 0.3f / 1.3f, 1.0e-6f);
    CHECK_NEAR(term.translucency, 0.0f, 1.0e-6f);
    CHECK_NEAR(term.enamel, 0.0f, 1.0e-6f);

    // Halfway facing: enamel = 1 * 0.5, diffuse = (0.5 + 0.3) / 1.3.
    const renderer::face::TeethSample half =
        renderer::face::teeth_surface(0.5f, 1.0f, 1.0f);
    CHECK_NEAR(half.enamel, 0.5f, 1.0e-6f);
    CHECK_NEAR(half.diffuse, 0.8f / 1.3f, 1.0e-6f);
    CHECK_NEAR(half.translucency, 0.0f, 1.0e-6f);

    // Coating is saturated: 2 reads as wet, -1 as dry.
    CHECK_NEAR(renderer::face::teeth_surface(1.0f, 2.0f, 0.0f).enamel, 1.0f, 1.0e-6f);
    CHECK_NEAR(renderer::face::teeth_surface(1.0f, -1.0f, 0.0f).diffuse, 0.86f, 1.0e-6f);

    // Bounds and front-light zero transmission over a grid; coating suppresses
    // backlit transmission monotonically.
    for (const f32 coating : {0.0f, 0.6f, 1.0f}) {
        for (f32 no_l = -1.0f; no_l <= 1.0f; no_l += 0.25f) {
            const renderer::face::TeethSample s =
                renderer::face::teeth_surface(no_l, coating, 1.0f);
            CHECK(std::isfinite(s.diffuse) && std::isfinite(s.translucency) &&
                  std::isfinite(s.enamel));
            CHECK(s.diffuse >= 0.0f && s.diffuse <= 1.0f);
            CHECK(s.translucency >= 0.0f && s.translucency <= 0.30f);
            CHECK(s.enamel >= 0.0f && s.enamel <= 1.0f);
            if (no_l >= 0.0f) {
                CHECK_NEAR(s.translucency, 0.0f, 1.0e-6f);
            }
        }
    }
    CHECK(renderer::face::teeth_surface(-1.0f, 0.0f, 1.0f).translucency >
          renderer::face::teeth_surface(-1.0f, 0.6f, 1.0f).translucency);
    CHECK(renderer::face::teeth_surface(-1.0f, 0.6f, 1.0f).translucency >
          renderer::face::teeth_surface(-1.0f, 1.0f, 1.0f).translucency);

    const renderer::face::TeethSample bad =
        renderer::face::teeth_surface(std::nanf(""), std::nanf(""), std::nanf(""));
    CHECK(std::isfinite(bad.diffuse) && std::isfinite(bad.translucency) &&
          std::isfinite(bad.enamel));
}

TEST_CASE(face_lip_surface_gloss_and_scatter_oracle) {
    // Normal incidence: diffuse 1 for any wrap, scatter terminator off, and
    // gloss reaches the full gloss input (0.35 + 0.65 * saturate(1) = 1).
    const renderer::face::LipSample lit = renderer::face::lip_surface(1.0f, 0.35f, 1.0f);
    CHECK_NEAR(lit.diffuse, 1.0f, 1.0e-6f);
    CHECK_NEAR(lit.scatter, 0.0f, 1.0e-6f);
    CHECK_NEAR(lit.gloss, 1.0f, 1.0e-6f);
    CHECK_NEAR(renderer::face::lip_surface(1.0f, 0.35f, 0.0f).gloss, 0.0f, 1.0e-6f);

    // Terminator: diffuse = 0.45 / 1.45; scatter = 0.35 * 1^2 / (1 + 2*0.2)
    // = 0.35 / 1.4 = 0.25; gloss keeps its 0.35 base at saturate(NoL) = 0.
    const renderer::face::LipSample term = renderer::face::lip_surface(0.0f, 0.35f, 1.0f);
    CHECK_NEAR(term.diffuse, 0.45f / 1.45f, 1.0e-6f);
    CHECK_NEAR(term.scatter, 0.25f, 1.0e-6f);
    CHECK_NEAR(term.gloss, 0.35f, 1.0e-6f);

    // Backlit: diffuse wrap clamps to 0, scatter peaks at the terminator
    // value above, gloss is still the 0.35 base.
    const renderer::face::LipSample back = renderer::face::lip_surface(-1.0f, 0.35f, 1.0f);
    CHECK_NEAR(back.diffuse, 0.0f, 1.0e-6f);
    CHECK_NEAR(back.scatter, 0.25f, 1.0e-6f);
    CHECK_NEAR(back.gloss, 0.35f, 1.0e-6f);

    // Half facing, gloss 0.5: diffuse = 0.95 / 1.45; scatter terminator is
    // (1 - 0.5)^2 = 0.25, times 1 / 1.4 falloff at scatter input 1; gloss is
    // 0.5 * (0.35 + 0.65 * 0.5) = 0.3375.
    const renderer::face::LipSample half = renderer::face::lip_surface(0.5f, 1.0f, 0.5f);
    CHECK_NEAR(half.diffuse, 0.95f / 1.45f, 1.0e-6f);
    CHECK_NEAR(half.scatter, 0.25f / 1.4f, 1.0e-6f);
    CHECK_NEAR(half.gloss, 0.3375f, 1.0e-6f);

    // Gloss input saturates: 2 reads as 1, -1 as 0.
    CHECK_NEAR(renderer::face::lip_surface(1.0f, 0.0f, 2.0f).gloss, 1.0f, 1.0e-6f);
    CHECK_NEAR(renderer::face::lip_surface(1.0f, 0.0f, -1.0f).gloss, 0.0f, 1.0e-6f);

    // Gloss grows strictly with facing (for a full gloss input) and all
    // fields stay in their documented ranges over a grid.
    CHECK(renderer::face::lip_surface(0.0f, 0.0f, 1.0f).gloss <
          renderer::face::lip_surface(0.5f, 0.0f, 1.0f).gloss);
    CHECK(renderer::face::lip_surface(0.5f, 0.0f, 1.0f).gloss <
          renderer::face::lip_surface(1.0f, 0.0f, 1.0f).gloss);
    for (const f32 gloss : {0.0f, 0.5f, 1.0f}) {
        for (f32 no_l = -1.0f; no_l <= 1.0f; no_l += 0.25f) {
            const renderer::face::LipSample s = renderer::face::lip_surface(no_l, 1.0f, gloss);
            CHECK(std::isfinite(s.diffuse) && std::isfinite(s.scatter) && std::isfinite(s.gloss));
            CHECK(s.diffuse >= 0.0f && s.diffuse <= 1.0f);
            CHECK(s.scatter >= 0.0f && s.scatter <= 0.5f);
            CHECK(s.gloss >= 0.0f && s.gloss <= 1.0f);
        }
    }

    const renderer::face::LipSample bad =
        renderer::face::lip_surface(std::nanf(""), std::nanf(""), std::nanf(""));
    CHECK(std::isfinite(bad.diffuse) && std::isfinite(bad.scatter) && std::isfinite(bad.gloss));
}

TEST_CASE(face_hair_strand_lobes_geometry_oracle) {
    const Vec3 tangent{0.0f, 1.0f, 0.0f};
    const Vec3 normal{0.0f, 0.0f, 1.0f};

    // Half-vector perpendicular to the (unshifted) strand: dot = 0, the
    // Kajiya-Kay base sqrt(1 - d^2) is 1, and pow(1, any exponent) = 1.
    const renderer::face::HairLobes perp =
        renderer::face::hair_strand_lobes(tangent, normal, {1.0f, 0.0f, 0.0f},
                                          {1.0f, 0.0f, 0.0f}, 0.5f, 0.0f, 0.0f);
    CHECK_NEAR(perp.primary, 1.0f, 1.0e-6f);
    CHECK_NEAR(perp.secondary, 1.0f, 1.0e-6f);
    const renderer::face::HairLobes perp_aniso =
        renderer::face::hair_strand_lobes(tangent, normal, {1.0f, 0.0f, 0.0f},
                                          {1.0f, 0.0f, 0.0f}, 1.0f, 0.0f, 1.0f);
    CHECK_NEAR(perp_aniso.primary, 1.0f, 1.0e-6f);
    CHECK_NEAR(perp_aniso.secondary, 1.0f, 1.0e-6f);

    // Half-vector along the strand: dot = 1, base 0, both lobes vanish.
    const renderer::face::HairLobes aligned =
        renderer::face::hair_strand_lobes(tangent, normal, tangent, tangent, 0.5f, 0.0f, 0.0f);
    CHECK_NEAR(aligned.primary, 0.0f, 1.0e-6f);
    CHECK_NEAR(aligned.secondary, 0.0f, 1.0e-6f);

    // Half-vector at 60 degrees to the strand (dot = 0.5, base = sqrt(0.75)).
    // At roughness 1 the exponents are 8 and 4, and (sqrt(0.75))^8 = 0.75^4,
    // (sqrt(0.75))^4 = 0.75^2 -- exact rationals by hand.
    const Vec3 mid{0.0f, 0.5f, 0.8660254f};
    const renderer::face::HairLobes at_r1 =
        renderer::face::hair_strand_lobes(tangent, normal, mid, mid, 1.0f, 0.0f, 0.0f);
    CHECK_NEAR(at_r1.primary, 0.31640625f, 1.0e-5f);
    CHECK_NEAR(at_r1.secondary, 0.5625f, 1.0e-5f);
    // The primary is the tight lobe: same base, larger exponent, lower value.
    CHECK(at_r1.primary < at_r1.secondary);

    // Positive anisotropy tightens the primary lobe (exponent x 1.35 at
    // roughness 1: 0.75^5.4); negative widens it (x 0.65: 0.75^2.6).
    const renderer::face::HairLobes tight =
        renderer::face::hair_strand_lobes(tangent, normal, mid, mid, 1.0f, 0.0f, 1.0f);
    const renderer::face::HairLobes wide =
        renderer::face::hair_strand_lobes(tangent, normal, mid, mid, 1.0f, 0.0f, -1.0f);
    CHECK_NEAR(tight.primary, 0.21150996f, 1.0e-5f);
    CHECK_NEAR(wide.primary, 0.47332483f, 1.0e-5f);
    CHECK(tight.primary < at_r1.primary);
    CHECK(at_r1.primary < wide.primary);

    // The secondary lobe moves opposite the primary: exponent2 is
    // 4 * (1 - 0.25a) at roughness 1, so positive anisotropy lowers the
    // exponent and widens/raises the lobe, negative raises it and narrows.
    //   a =  1: exponent2 3   -> (sqrt(0.75))^3   = 0.75^1.5  = 0.64951905
    //   a = -1: exponent2 5   -> (sqrt(0.75))^5   = 0.75^2.5  = 0.48713929
    //   a =  0.5: exponent2 3.5 / exponent1 9.4  -> 0.75^1.75 = 0.60444559,
    //             0.75^4.7 = 0.25869494
    //   a = -0.5: exponent2 4.5 / exponent1 6.6  -> 0.75^2.25 = 0.52346523,
    //             0.75^3.3 = 0.38699216
    CHECK_NEAR(tight.secondary, 0.64951905f, 1.0e-5f);
    CHECK_NEAR(wide.secondary, 0.48713929f, 1.0e-5f);
    CHECK(tight.secondary > at_r1.secondary);
    CHECK(at_r1.secondary > wide.secondary);
    const renderer::face::HairLobes half_tight =
        renderer::face::hair_strand_lobes(tangent, normal, mid, mid, 1.0f, 0.0f, 0.5f);
    const renderer::face::HairLobes half_wide =
        renderer::face::hair_strand_lobes(tangent, normal, mid, mid, 1.0f, 0.0f, -0.5f);
    CHECK_NEAR(half_tight.primary, 0.25869494f, 1.0e-5f);
    CHECK_NEAR(half_tight.secondary, 0.60444559f, 1.0e-5f);
    CHECK_NEAR(half_wide.primary, 0.38699216f, 1.0e-5f);
    CHECK_NEAR(half_wide.secondary, 0.52346523f, 1.0e-5f);
    CHECK(half_tight.primary < at_r1.primary);
    CHECK(at_r1.primary < half_wide.primary);
    CHECK(half_tight.secondary > at_r1.secondary);
    CHECK(at_r1.secondary > half_wide.secondary);

    // Shift geometry with the half-vector along the normal (+Z):
    //   shift +1: t1 = normalize(Y+Z), dot = 1/sqrt(2), base^2 = 0.5, so
    //             primary = 0.5^4 = 0.0625 at roughness 1; t2 = normalize(
    //             Y - 0.5Z) has negative dot -> saturated 0 -> secondary 1.
    //   shift -1 swaps the roles: primary 1, secondary = (0.8)^2 = 0.64
    //             (t2 dot = 0.5/sqrt(1.25), base^2 = 0.8, exponent 4).
    const Vec3 zaxis{0.0f, 0.0f, 1.0f};
    const renderer::face::HairLobes shifted_pos =
        renderer::face::hair_strand_lobes(tangent, normal, zaxis, zaxis, 1.0f, 1.0f, 0.0f);
    CHECK_NEAR(shifted_pos.primary, 0.0625f, 1.0e-5f);
    CHECK_NEAR(shifted_pos.secondary, 1.0f, 1.0e-6f);
    const renderer::face::HairLobes shifted_neg =
        renderer::face::hair_strand_lobes(tangent, normal, zaxis, zaxis, 1.0f, -1.0f, 0.0f);
    CHECK_NEAR(shifted_neg.primary, 1.0f, 1.0e-6f);
    CHECK_NEAR(shifted_neg.secondary, 0.64f, 1.0e-5f);

    // Both lobes are pow() of a base in [0, 1], hence in [0, 1] and finite
    // over a roughness/shift/anisotropy grid, including clamped inputs.
    for (const f32 roughness : {0.0f, 0.5f, 1.0f, 2.0f}) {
        for (const f32 shift : {-1.0f, -0.3f, 0.0f, 0.4f, 1.0f}) {
            for (const f32 anisotropy : {-1.0f, 0.0f, 1.0f}) {
                const renderer::face::HairLobes lobes = renderer::face::hair_strand_lobes(
                    tangent, normal, {0.3f, 0.5f, 0.8f}, mid, roughness, shift, anisotropy);
                CHECK(std::isfinite(lobes.primary) && std::isfinite(lobes.secondary));
                CHECK(lobes.primary >= 0.0f && lobes.primary <= 1.0f);
                CHECK(lobes.secondary >= 0.0f && lobes.secondary <= 1.0f);
            }
        }
    }
    const renderer::face::HairLobes bad = renderer::face::hair_strand_lobes(
        {std::nanf(""), 0.0f, 0.0f}, normal, zaxis, zaxis, std::nanf(""), std::nanf(""),
        std::nanf(""));
    CHECK(std::isfinite(bad.primary) && std::isfinite(bad.secondary));
}

TEST_CASE(face_hair_anisotropic_specular_gains_oracle) {
    const Vec3 tangent{0.0f, 1.0f, 0.0f};
    const Vec3 normal{0.0f, 0.0f, 1.0f};
    const Vec3 perp{1.0f, 0.0f, 0.0f};

    // Perpendicular half-vector: both lobes are 1 (see lobes case), so the
    // composed value is pure gain arithmetic, by hand:
    //   a =  0: 0.60 + 0.12 = 0.72
    //   a =  1: 0.60 * 0.75 + 0.12 * 1.10 = 0.45 + 0.132 = 0.582
    //   a = -1: 0.60 * 1.25 + 0.12 * 0.90 = 0.75 + 0.108 = 0.858
    CHECK_NEAR(renderer::face::hair_anisotropic_specular(tangent, normal, perp, perp, 0.5f,
                                                         0.0f, 0.0f),
               0.72f, 1.0e-6f);
    CHECK_NEAR(renderer::face::hair_anisotropic_specular(tangent, normal, perp, perp, 0.5f,
                                                         0.0f, 1.0f),
               0.582f, 1.0e-6f);
    CHECK_NEAR(renderer::face::hair_anisotropic_specular(tangent, normal, perp, perp, 0.5f,
                                                         0.0f, -1.0f),
               0.858f, 1.0e-6f);

    // Aligned half-vector: both lobes vanish, so the specular is exactly 0.
    CHECK_NEAR(renderer::face::hair_anisotropic_specular(tangent, normal, tangent, tangent,
                                                         0.5f, 0.0f, 0.0f),
               0.0f, 1.0e-6f);
    CHECK_NEAR(renderer::face::hair_anisotropic_specular(tangent, normal, tangent, tangent,
                                                         0.5f, 0.0f, 1.0f),
               0.0f, 1.0e-6f);

    // Mid geometry at roughness 1 (lobes 0.31640625 / 0.5625 by hand):
    // 0.60 * 0.31640625 + 0.12 * 0.5625 = 0.25734375.
    const Vec3 mid{0.0f, 0.5f, 0.8660254f};
    CHECK_NEAR(renderer::face::hair_anisotropic_specular(tangent, normal, mid, mid, 1.0f, 0.0f,
                                                         0.0f),
               0.25734375f, 1.0e-5f);

    // Documented legacy wrapper identity: anisotropy 0 is hair_strand_specular.
    for (const f32 roughness : {0.1f, 0.5f, 0.9f}) {
        for (const f32 shift : {-0.2f, 0.0f, 0.3f}) {
            CHECK_NEAR(renderer::face::hair_anisotropic_specular(tangent, normal, mid, perp,
                                                                 roughness, shift, 0.0f),
                       renderer::face::hair_strand_specular(tangent, normal, mid, perp,
                                                            roughness, shift),
                       1.0e-6f);
        }
    }

    // Saturated output stays in [0, 1] and finite over anisotropy extremes.
    for (const f32 anisotropy : {-1.0f, -0.5f, 0.0f, 0.5f, 1.0f}) {
        const f32 value = renderer::face::hair_anisotropic_specular(
            tangent, normal, {0.3f, 0.5f, 0.8f}, mid, 0.4f, 0.06f, anisotropy);
        CHECK(std::isfinite(value));
        CHECK(value >= 0.0f && value <= 1.0f);
    }
    CHECK(std::isfinite(renderer::face::hair_anisotropic_specular(
        {std::nanf(""), 0.0f, 0.0f}, normal, perp, perp, std::nanf(""), std::nanf(""),
        std::nanf(""))));
}

TEST_CASE(face_hair_strand_transmission_backlight_oracle) {
    // Behind^2 * (0.45 + 0.55 * view) * 0.35 * tint, all factors saturated.
    // Full backlight, head-on view, full tint: 1 * 1 * 0.35 * 1 = 0.35.
    CHECK_NEAR(renderer::face::hair_strand_transmission(-1.0f, 1.0f, 1.0f), 0.35f, 1.0e-6f);
    // Grazing view keeps only the 0.45 base: 0.45 * 0.35 = 0.1575.
    CHECK_NEAR(renderer::face::hair_strand_transmission(-1.0f, 0.0f, 1.0f), 0.1575f, 1.0e-6f);
    // Half behind: 0.5^2 * 0.35 = 0.0875. Half tint at full backlight: 0.175.
    CHECK_NEAR(renderer::face::hair_strand_transmission(-0.5f, 1.0f, 1.0f), 0.0875f, 1.0e-6f);
    CHECK_NEAR(renderer::face::hair_strand_transmission(-1.0f, 1.0f, 0.5f), 0.175f, 1.0e-6f);

    // No backlight, no transmission -- the documented gate.
    CHECK_NEAR(renderer::face::hair_strand_transmission(0.0f, 1.0f, 1.0f), 0.0f, 1.0e-6f);
    CHECK_NEAR(renderer::face::hair_strand_transmission(1.0f, 1.0f, 1.0f), 0.0f, 1.0e-6f);
    CHECK_NEAR(renderer::face::hair_strand_transmission(-1.0f, 1.0f, 0.0f), 0.0f, 1.0e-6f);

    // Inputs saturate: behind beyond -1, view beyond 1, tint beyond 1 all
    // read as 1; negative view/tint read as 0.
    CHECK_NEAR(renderer::face::hair_strand_transmission(-2.0f, 2.0f, 2.0f), 0.35f, 1.0e-6f);
    CHECK_NEAR(renderer::face::hair_strand_transmission(-1.0f, -1.0f, 1.0f), 0.1575f, 1.0e-6f);
    CHECK_NEAR(renderer::face::hair_strand_transmission(-1.0f, 1.0f, -1.0f), 0.0f, 1.0e-6f);

    // Strictly increasing in how far behind the light is (view/tint fixed):
    // 0.25^2 * 0.35 = 0.021875 < 0.0875 < 0.35.
    CHECK(renderer::face::hair_strand_transmission(-0.25f, 1.0f, 1.0f) <
          renderer::face::hair_strand_transmission(-0.5f, 1.0f, 1.0f));
    CHECK(renderer::face::hair_strand_transmission(-0.5f, 1.0f, 1.0f) <
          renderer::face::hair_strand_transmission(-1.0f, 1.0f, 1.0f));

    // Every factor is in [0, 1] and (0.45 + 0.55) = 1, so 0.35 is the ceiling.
    for (f32 no_l = -1.0f; no_l <= 1.0f; no_l += 0.25f) {
        for (const f32 no_v : {0.0f, 0.5f, 1.0f}) {
            for (const f32 tint : {0.0f, 0.5f, 1.0f}) {
                const f32 value = renderer::face::hair_strand_transmission(no_l, no_v, tint);
                CHECK(std::isfinite(value));
                CHECK(value >= 0.0f && value <= 0.35f);
            }
        }
    }
    CHECK(std::isfinite(renderer::face::hair_strand_transmission(std::nanf(""), std::nanf(""),
                                                                  std::nanf(""))));
}
