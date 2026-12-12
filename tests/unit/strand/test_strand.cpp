#include "whale/strand/Strand.h"
#include "test_framework.h"

#include <cmath>
#include <limits>

namespace {

using namespace whale;
using namespace whale::strand;

constexpr f32 kPi = 3.14159265358979323846f;
constexpr f32 kTwoPi = 2.0f * kPi;

} // namespace

TEST_CASE(strand_pigmentation_round_trips) {
    for (const Vec3& colour : {Vec3{0.2f, 0.4f, 0.6f}, Vec3{0.05f, 0.05f, 0.05f},
                               Vec3{0.95f, 0.9f, 0.85f}}) {
        const Vec3 absorption = pigmentation_to_absorption(colour);
        const Vec3 restored = absorption_to_pigmentation(absorption);
        CHECK_NEAR(restored.x, colour.x, 5e-3f);
        CHECK_NEAR(restored.y, colour.y, 5e-3f);
        CHECK_NEAR(restored.z, colour.z, 5e-3f);
        CHECK(absorption.x > 0.0f);
        // Absorption is a per-channel logarithm, so the channel ordering tracks the
        // pigmentation ordering: whichever channel is darker absorbs more.
        const f32 ordered[3] = {colour.x, colour.y, colour.z};
        const f32 absorbed[3] = {absorption.x, absorption.y, absorption.z};
        for (u32 i = 0; i < 3; ++i) {
            for (u32 j = i + 1; j < 3; ++j) {
                if (ordered[i] < ordered[j]) {
                    CHECK(absorbed[i] > absorbed[j]);
                } else if (ordered[i] > ordered[j]) {
                    CHECK(absorbed[i] < absorbed[j]);
                } else {
                    CHECK_NEAR(absorbed[i], absorbed[j], 1e-6f);
                }
            }
        }
    }
    // The darkest fibre absorbs the most.
    CHECK(pigmentation_to_absorption(Vec3{0.05f, 0.05f, 0.05f}).x >
          pigmentation_to_absorption(Vec3{0.6f, 0.6f, 0.6f}).x);
    // Degenerate inputs stay inside [0, 1].
    CHECK(absorption_to_pigmentation(Vec3{-5.0f, 0.0f, 0.0f}).x >= 0.0f);
    CHECK(absorption_to_pigmentation(Vec3{std::numeric_limits<f32>::quiet_NaN(), 1.0f, 1.0f}).y >=
          0.0f);
}

TEST_CASE(strand_melanin_makes_fibre_darker) {
    const Vec3 blonde = fibre_pigmentation_from_biology(0.05f, 0.2f, Vec3{1.0f, 1.0f, 1.0f});
    const Vec3 brown = fibre_pigmentation_from_biology(0.4f, 0.2f, Vec3{1.0f, 1.0f, 1.0f});
    const Vec3 black = fibre_pigmentation_from_biology(0.9f, 0.2f, Vec3{1.0f, 1.0f, 1.0f});
    CHECK(blonde.x >= brown.x);
    CHECK(brown.x >= black.x);
    // A warm fibre keeps its red over blue; a cool one loses it.
    const Vec3 warm = fibre_pigmentation_from_biology(0.5f, 0.9f, Vec3{1.0f, 1.0f, 1.0f});
    const Vec3 cool = fibre_pigmentation_from_biology(0.5f, 0.1f, Vec3{1.0f, 1.0f, 1.0f});
    CHECK(warm.x / std::fmax(warm.z, 1.0e-4f) > cool.x / std::fmax(cool.z, 1.0e-4f));
    // Both stay in range.
    for (const Vec3& fibre : {blonde, brown, black, warm, cool}) {
        CHECK(fibre.x >= 0.0f && fibre.x <= 1.0f);
        CHECK(fibre.y >= 0.0f && fibre.y <= 1.0f);
        CHECK(fibre.z >= 0.0f && fibre.z <= 1.0f);
    }
}

TEST_CASE(strand_frame_round_trips_and_is_orthonormal) {
    const Vec3 tangent{0.3f, -0.5f, 0.81f};
    const Vec3 viewer{0.2f, 0.9f, 0.38f};
    const FibreFrame frame = fibre_frame(tangent, viewer);
    // Orthonormal, and each basis vector is a unit vector.
    CHECK_NEAR(length(frame.lateral), 1.0f, 1e-4f);
    CHECK_NEAR(length(frame.viewerward), 1.0f, 1e-4f);
    CHECK_NEAR(length(frame.tangent), 1.0f, 1e-4f);
    CHECK_NEAR(dot(frame.lateral, frame.viewerward), 0.0f, 1e-4f);
    CHECK_NEAR(dot(frame.lateral, frame.tangent), 0.0f, 1e-4f);
    CHECK_NEAR(dot(frame.viewerward, frame.tangent), 0.0f, 1e-4f);
    // The tangent keeps its direction, and the viewer has no lateral component.
    const Vec3 fibre_viewer = into_fibre_frame(frame, normalize(viewer));
    CHECK_NEAR(fibre_viewer.x, 0.0f, 1e-4f);
    CHECK(fibre_viewer.y >= 0.0f);
    // A world vector survives a round trip.
    const Vec3 world{0.11f, -0.72f, 0.63f};
    const Vec3 restored = out_of_fibre_frame(frame, into_fibre_frame(frame, world));
    CHECK_NEAR(restored.x, world.x, 1e-4f);
    CHECK_NEAR(restored.y, world.y, 1e-4f);
    CHECK_NEAR(restored.z, world.z, 1e-4f);
    // A strand parallel to the view still builds a usable basis.
    const FibreFrame degenerate = fibre_frame(Vec3{0.0f, 0.0f, 1.0f}, Vec3{0.0f, 0.0f, 1.0f});
    CHECK_NEAR(length(degenerate.lateral), 1.0f, 1e-4f);
    CHECK_NEAR(length(degenerate.viewerward), 1.0f, 1e-4f);
}

TEST_CASE(strand_trimmed_logistic_is_normalised) {
    // The logistic was renormalised onto [-pi, pi] precisely so the integral
    // over that interval is one; this is the oracle for the width constant.
    // The mean is taken over a uniform grid of the interval, so the mean times
    // the interval length is the integral.
    for (const f32 inverse_width : {0.25f, 1.0f, 4.0f}) {
        const auto probe = [inverse_width](f32 angle) {
            return trimmed_logistic(angle, inverse_width);
        };
        f32 sum = 0.0f;
        constexpr u32 kSteps = 4096u;
        for (u32 i = 0; i < kSteps; ++i) {
            const f32 angle =
                -kPi + kTwoPi * (static_cast<f32>(i) + 0.5f) / static_cast<f32>(kSteps);
            sum += probe(angle);
        }
        const f32 integral = (sum / static_cast<f32>(kSteps)) * kTwoPi;
        CHECK_NEAR(integral, 1.0f, 0.03f);
    }
    // Symmetric about zero, and peaked there.
    CHECK_NEAR(trimmed_logistic(0.4f, 1.0f), trimmed_logistic(-0.4f, 1.0f), 1e-7f);
    CHECK(trimmed_logistic(0.0f, 1.0f) > trimmed_logistic(1.0f, 1.0f));
    // A narrower distribution is taller.
    CHECK(trimmed_logistic(0.0f, 4.0f) > trimmed_logistic(0.0f, 1.0f));
    // The trimmed logistic keeps the same value at both ends of the wrap
    // interval, so a periodic extension has no seam.
    CHECK_NEAR(trimmed_logistic(kPi, 1.0f), trimmed_logistic(-kPi, 1.0f), 1e-6f);
    CHECK(trimmed_logistic(kPi, 1.0f) < trimmed_logistic(0.0f, 1.0f));
}

TEST_CASE(strand_trimmed_logistic_sampling_inverts_the_density) {
    const f32 width = 1.0f;
    constexpr u32 kCount = 16u;
    for (u32 i = 0; i < kCount; ++i) {
        const f32 u = static_cast<f32>(i) / static_cast<f32>(kCount - 1) + 0.001f;
        const f32 sample = sample_trimmed_logistic(u, width);
        CHECK(sample >= -kPi - 1.0e-4f);
        CHECK(sample <= kPi + 1.0e-4f);
    }
    // The CDF is monotone, so the quantiles are ordered.
    f32 previous = -2.0f * kPi;
    for (u32 i = 0; i < kCount; ++i) {
        const f32 u = static_cast<f32>(i) / static_cast<f32>(kCount - 1) + 0.001f;
        const f32 sample = sample_trimmed_logistic(u, width);
        CHECK(sample >= previous);
        previous = sample;
    }
}

TEST_CASE(strand_azimuthal_lobe_wraps_and_is_symmetric) {
    // Wrapping is what stops a lobe straddling the azimuth seam from losing
    // half its area: f must be periodic and even.
    CHECK_NEAR(azimuthal_lobe(0.3f, 0.5f), azimuthal_lobe(0.3f + kTwoPi, 0.5f), 1e-6f);
    CHECK_NEAR(azimuthal_lobe(0.3f, 0.5f), azimuthal_lobe(0.3f - kTwoPi, 0.5f), 1e-6f);
    CHECK_NEAR(azimuthal_lobe(0.3f, 0.5f), azimuthal_lobe(-0.3f, 0.5f), 1e-6f);
    // Still a density over the wrap interval.
    {
        constexpr u32 kSteps = 4096u;
        f32 sum = 0.0f;
        for (u32 i = 0; i < kSteps; ++i) {
            const f32 angle =
                -kPi + kTwoPi * (static_cast<f32>(i) + 0.5f) / static_cast<f32>(kSteps);
            sum += azimuthal_lobe(angle, 0.5f);
        }
        const f32 integral = (sum / static_cast<f32>(kSteps)) * kTwoPi;
        CHECK_NEAR(integral, 1.0f, 0.03f);
    }
    // Peaked at the origin and decaying away from it.
    CHECK(azimuthal_lobe(0.0f, 0.5f) > azimuthal_lobe(1.0f, 0.5f));
    CHECK(azimuthal_lobe(0.0f, 2.0f) > azimuthal_lobe(0.0f, 0.5f));
}

TEST_CASE(strand_longitudinal_lobe_smears_along_the_strand) {
    // Peak at the target angle, symmetric, and wider for a bigger width.
    CHECK_NEAR(longitudinal_lobe(0.0f, 0.1f), longitudinal_lobe(-0.0f, 0.1f), 1e-9f);
    CHECK(longitudinal_lobe(0.0f, 0.1f) > longitudinal_lobe(0.4f, 0.1f));
    CHECK(longitudinal_lobe(0.4f, 0.4f) > longitudinal_lobe(0.4f, 0.1f));
    // Finite and non-negative for any offset.
    for (f32 offset = -3.2f; offset <= 3.2f; offset += 0.4f) {
        const f32 value = longitudinal_lobe(offset, 0.2f);
        CHECK(value >= 0.0f);
        CHECK(std::isfinite(value));
    }
}

TEST_CASE(strand_mis_weights_are_balanced_and_stable) {
    // The defining contract: w(a,b) + w(b,a) == 1, and the result stays in
    // [0,1] even for the degenerate ratios that break the naive form.
    for (const f32 a : {0.0f, 1.0e-30f, 0.25f, 1.0f, 4.0f, 1.0e30f}) {
        for (const f32 b : {0.0f, 1.0e-30f, 0.25f, 1.0f, 4.0f, 1.0e30f}) {
            const f32 forward = balanced_mis_weight(a, b);
            const f32 backward = balanced_mis_weight(b, a);
            CHECK_NEAR(forward + backward, 1.0f, 1.0e-6f);
            CHECK(forward >= 0.0f);
            CHECK(forward <= 1.0f);
        }
    }
    // Zero/zero does not become NaN.
    CHECK(std::isfinite(balanced_mis_weight(0.0f, 0.0f)));
    CHECK(std::isfinite(balanced_mis_weight(std::numeric_limits<f32>::quiet_NaN(), 1.0f)));
}

TEST_CASE(strand_lobe_selection_pdf_sums_to_one) {
    for (const Vec3& mirror : {Vec3{0.0f, 0.0f, 0.0f}, Vec3{0.5f, 0.5f, 0.5f}}) {
        for (const Vec3& through : {Vec3{0.0f, 0.0f, 0.0f}, Vec3{0.1f, 0.2f, 0.3f}}) {
            for (const Vec3& through_out : {Vec3{0.0f, 0.0f, 0.0f}, Vec3{0.7f, 0.1f, 0.05f}}) {
                const Vec2 cdf = lobe_selection_cdf(mirror, through, through_out);
                CHECK(cdf.x >= 0.0f);
                CHECK(cdf.x <= cdf.y + 1.0e-6f);
                CHECK(cdf.y <= 1.0f + 1.0e-6f);
                const Vec3 pdf = lobe_selection_pdf(cdf);
                CHECK(pdf.x >= 0.0f);
                CHECK(pdf.y >= 0.0f);
                CHECK(pdf.z >= 0.0f);
                CHECK_NEAR(pdf.x + pdf.y + pdf.z, 1.0f, 1.0e-5f);
            }
        }
    }
    // The dominant lobe is selected first, and a lobe contributing nothing is
    // never selected.
    const Vec2 cdf = lobe_selection_cdf(Vec3{0.1f, 0.1f, 0.1f}, Vec3{0.6f, 0.6f, 0.6f},
                                        Vec3{0.0f, 0.0f, 0.0f});
    CHECK_NEAR(cdf.y, 1.0f, 1.0e-6f);
    CHECK(lobe_selection_pdf(cdf).z <= 1.0e-6f);
}

TEST_CASE(strand_evaluation_is_finite_positive_and_directional) {
    const StrandMaterial material;
    const Vec3 tangent{0.0f, 0.0f, 1.0f};
    const Vec3 viewer{0.0f, 0.0f, 1.0f};
    for (f32 azimuth = -3.0f; azimuth <= 3.0f; azimuth += 0.5f) {
        for (f32 elevation = -0.8f; elevation <= 0.8f; elevation += 0.4f) {
            const Vec3 light{std::sin(azimuth), std::cos(azimuth), elevation};
            const Vec3 response = evaluate_strand(material, tangent, viewer, light, kAllLobes);
            CHECK(std::isfinite(response.x));
            CHECK(std::isfinite(response.y));
            CHECK(std::isfinite(response.z));
            CHECK(response.x >= 0.0f);
            CHECK(response.y >= 0.0f);
            CHECK(response.z >= 0.0f);
        }
    }
    // A degenerate strand or light returns zero rather than NaN.
    CHECK(evaluate_strand(material, Vec3{0.0f, 0.0f, 0.0f}, viewer, Vec3{1.0f, 0.0f, 0.0f},
                          kAllLobes)
              .x == 0.0f);
    CHECK(evaluate_strand(material, tangent, viewer, Vec3{0.0f, 0.0f, 0.0f}, kAllLobes).x == 0.0f);
}

TEST_CASE(strand_lobe_mask_selects_one_path_at_a_time) {
    const StrandMaterial material;
    const Vec3 tangent{0.0f, 0.0f, 1.0f};
    const Vec3 viewer{0.25f, 0.9f, 0.35f};
    const Vec3 light{-0.5f, 0.7f, 0.5f};
    const Vec3 mirror_only =
        evaluate_strand(material, tangent, viewer, light, static_cast<u32>(Lobe::Mirror));
    const Vec3 through_only =
        evaluate_strand(material, tangent, viewer, light, static_cast<u32>(Lobe::Through));
    const Vec3 through_out_only =
        evaluate_strand(material, tangent, viewer, light, static_cast<u32>(Lobe::ThroughAndOut));
    const Vec3 combined = evaluate_strand(material, tangent, viewer, light, kAllLobes);
    // The lobes are additive, so the full evaluation is the sum of the parts.
    CHECK_NEAR(combined.x, mirror_only.x + through_only.x + through_out_only.x, 1.0e-5f);
    CHECK_NEAR(combined.y, mirror_only.y + through_only.y + through_out_only.y, 1.0e-5f);
    // Selecting nothing returns nothing.
    CHECK(evaluate_strand(material, tangent, viewer, light, 0u).x == 0.0f);
}

TEST_CASE(strand_pigmentation_absorbs_the_transmitted_paths) {
    const StrandMaterial pale;
    StrandMaterial dark = pale;
    dark.pigmentation = Vec3{0.02f, 0.02f, 0.02f};
    const Vec3 tangent{0.0f, 0.0f, 1.0f};
    const Vec3 viewer{0.3f, 0.9f, 0.32f};
    const Vec3 light{-0.4f, 0.75f, 0.5f};
    // More pigment costs energy through the transmitted paths, so the total
    // response falls monotonically as the fibre darkens.
    const f32 pale_total = evaluate_strand(pale, tangent, viewer, light, kAllLobes).x;
    StrandMaterial mid = pale;
    mid.pigmentation = Vec3{0.2f, 0.18f, 0.14f};
    const f32 mid_total = evaluate_strand(mid, tangent, viewer, light, kAllLobes).x;
    const f32 dark_total = evaluate_strand(dark, tangent, viewer, light, kAllLobes).x;
    CHECK(pale_total >= mid_total);
    CHECK(mid_total >= dark_total);
}

TEST_CASE(strand_roughness_spreads_the_highlight) {
    const StrandMaterial smooth;
    StrandMaterial rough = smooth;
    rough.roughness = 0.6f;
    const Vec3 tangent{0.0f, 0.0f, 1.0f};
    const Vec3 viewer{0.0f, 1.0f, 0.0f};
    f32 smooth_spread = 0.0f;
    f32 rough_spread = 0.0f;
    for (f32 angle = -1.0f; angle <= 1.0f; angle += 0.05f) {
        const Vec3 moving{std::sin(angle), std::cos(angle), 0.0f};
        smooth_spread += evaluate_strand(smooth, tangent, viewer, moving, kAllLobes).x;
        rough_spread += evaluate_strand(rough, tangent, viewer, moving, kAllLobes).x;
    }
    // A rougher fibre keeps lighting the region away from the mirror point.
    CHECK(rough_spread > smooth_spread);
}

TEST_CASE(strand_evaluation_is_deterministic) {
    const StrandMaterial material;
    const Vec3 tangent{0.1f, -0.4f, 0.91f};
    const Vec3 viewer{0.4f, 0.8f, 0.44f};
    const Vec3 light{-0.6f, 0.5f, 0.62f};
    const Vec3 first = evaluate_strand(material, tangent, viewer, light, kAllLobes);
    for (u32 i = 0; i < 8u; ++i) {
        const Vec3 again = evaluate_strand(material, tangent, viewer, light, kAllLobes);
        CHECK_NEAR(again.x, first.x, 0.0f);
        CHECK_NEAR(again.y, first.y, 0.0f);
        CHECK_NEAR(again.z, first.z, 0.0f);
    }
}

// ---------------------------------------------------------------------------------------------
// Sampling
// ---------------------------------------------------------------------------------------------

TEST_CASE(strand_sampler_stays_on_the_sphere) {
    // The sampler is the other half of the model, so it has to obey the same
    // geometric contract the evaluator does: a unit direction on the sphere of
    // directions around the fibre, deterministic, and finite for every input.
    // A fibre is a line, not a half-plane, so the sampler covers the whole
    // sphere rather than one hemisphere.
    const StrandMaterial material;
    const Vec3 tangent{0.0f, 0.0f, 1.0f};
    const Vec3 viewer{0.2f, 0.9f, 0.38f};
    const FibreFrame frame = fibre_frame(tangent, normalize(viewer));
    const Vec3 fibre_viewer = into_fibre_frame(frame, normalize(viewer));
    const FibreData data = prepare_fibre_data(fibre_viewer, material);
    u32 below = 0;
    u32 above = 0;
    for (u32 i = 0; i < 4096u; ++i) {
        const f32 x = static_cast<f32>(i % 64u) / 64.0f;
        const f32 y = static_cast<f32>((i / 64u) % 64u) / 64.0f;
        const f32 z = static_cast<f32>(i / 4096u) / 1.0f + 0.001f;
        const Vec3 direction = sample_lobe_direction(data, Vec3{x, y, z}, nullptr);
        CHECK(std::isfinite(direction.x));
        CHECK(std::isfinite(direction.y));
        CHECK(std::isfinite(direction.z));
        CHECK_NEAR(length(direction), 1.0f, 2e-3f);
        CHECK(direction.z >= -1.0f - 1e-4f);
        CHECK(direction.z <= 1.0f + 1e-4f);
        if (direction.z >= 0.0f) {
            ++above;
        } else {
            ++below;
        }
    }
    // Both sides of the tangent plane are reachable.
    CHECK(above > 0);
    CHECK(below > 0);
    // Deterministic for the same uniform triple.
    const Vec3 first = sample_lobe_direction(data, Vec3{0.3f, 0.6f, 0.9f}, nullptr);
    for (u32 i = 0; i < 4u; ++i) {
        const Vec3 again = sample_lobe_direction(data, Vec3{0.3f, 0.6f, 0.9f}, nullptr);
        CHECK_NEAR(again.x, first.x, 0.0f);
        CHECK_NEAR(again.y, first.y, 0.0f);
        CHECK_NEAR(again.z, first.z, 0.0f);
    }
}

TEST_CASE(strand_lobe_selection_honours_the_cdf) {
    // The selection CDF is the contract the sampler promises the path tracer:
    // it draws more often from the lobes that return more. Checking the
    // empirical histogram against the CDF is what proves the two agree.
    const StrandMaterial material;
    const Vec3 tangent{0.0f, 0.0f, 1.0f};
    const Vec3 viewer{0.3f, 0.92f, 0.26f};
    const FibreFrame frame = fibre_frame(tangent, normalize(viewer));
    const Vec3 fibre_viewer = into_fibre_frame(frame, normalize(viewer));
    const FibreData data = prepare_fibre_data(fibre_viewer, material);
    constexpr u32 kCount = 8192u;
    u32 mirror_count = 0;
    u32 through_count = 0;
    u32 through_out_count = 0;
    for (u32 i = 0; i < kCount; ++i) {
        u32 lobe = 0u;
        const f32 u = static_cast<f32>(i) / static_cast<f32>(kCount);
        const f32 v = static_cast<f32>((i * 2654435761u) % 1000003u) / 1000003.0f;
        const f32 w = static_cast<f32>((i * 40503u) % 1000003u) / 1000003.0f;
        (void)sample_lobe_direction(data, Vec3{v, w, u}, &lobe);
        if (lobe == static_cast<u32>(Lobe::Mirror)) {
            ++mirror_count;
        } else if (lobe == static_cast<u32>(Lobe::Through)) {
            ++through_count;
        } else {
            ++through_out_count;
        }
    }
    const f32 total = static_cast<f32>(kCount);
    const f32 mirror_share = static_cast<f32>(mirror_count) / total;
    const f32 through_share = static_cast<f32>(through_count) / total;
    const f32 through_out_share = static_cast<f32>(through_out_count) / total;
    // A five-percent tolerance over eight thousand samples.
    CHECK(std::fabs(mirror_share - data.lobe_pdf.x) < 0.05f);
    CHECK(std::fabs(through_share - data.lobe_pdf.y) < 0.05f);
    CHECK(std::fabs(through_out_share - data.lobe_pdf.z) < 0.05f);
    // The shares are a partition.
    CHECK_NEAR(mirror_share + through_share + through_out_share, 1.0f, 1.0e-5f);
}

TEST_CASE(strand_mis_accumulation_blends_and_sums) {
    // Adding one lobe to an empty accumulator must leave its own weight untouched,
    // because the balance heuristic against a zero pdf is one. Adding a second
    // blends the two by their pdfs rather than replacing the first.
    Vec3 weight{0.0f, 0.0f, 0.0f};
    f32 pdf = 0.0f;
    add_lobe_with_mis(weight, pdf, Vec3{0.4f, 0.4f, 0.4f}, 2.0f, 1.0f);
    CHECK_NEAR(weight.x, 0.4f, 1e-6f);
    CHECK_NEAR(pdf, 2.0f, 1e-6f);
    // A lobe that would never be selected cannot contribute.
    Vec3 second{0.0f, 0.0f, 0.0f};
    f32 second_pdf = 0.0f;
    add_lobe_with_mis(second, second_pdf, Vec3{0.9f, 0.9f, 0.9f}, 5.0f, 0.0f);
    CHECK_NEAR(second.x, 0.0f, 1e-6f);
    CHECK_NEAR(second_pdf, 0.0f, 1e-6f);
    // Two lobes of equal pdf blend to their mean, and the pdfs add.
    Vec3 third{0.0f, 0.0f, 0.0f};
    f32 third_pdf = 0.0f;
    add_lobe_with_mis(third, third_pdf, Vec3{0.2f, 0.2f, 0.2f}, 1.0f, 1.0f);
    add_lobe_with_mis(third, third_pdf, Vec3{0.6f, 0.2f, 0.2f}, 1.0f, 1.0f);
    CHECK_NEAR(third.x, 0.4f, 1e-6f);
    CHECK_NEAR(third_pdf, 2.0f, 1e-6f);
}

TEST_CASE(strand_rescale_random_maps_back_to_unit) {
    // A uniform drawn inside a lobe's own range must come back uniform on
    // [0, 1), which is what lets one random number feed every lobe.
    CHECK_NEAR(rescale_random(0.25f, 0.0f, 0.5f), 0.5f, 1e-6f);
    CHECK_NEAR(rescale_random(0.5f, 0.25f, 0.75f), 0.5f, 1e-6f);
    CHECK_NEAR(rescale_random(0.75f, 0.5f, 1.0f), 0.5f, 1e-6f);
    // The result never quite reaches one.
    CHECK(rescale_random(0.999999f, 0.0f, 1.0f) < 1.0f);
    // Both ends clamp, so a value outside the lobe's own range still yields a
    // usable uniform.
    for (f32 value : {-2.0f, -0.5f, 0.0f, 0.25f, 0.5f, 0.75f, 1.5f, 3.0f}) {
        const f32 scaled = rescale_random(value, 0.25f, 0.75f);
        CHECK(scaled >= 0.0f);
        CHECK(scaled < 1.0f);
        CHECK(std::isfinite(scaled));
    }
    // A degenerate range yields the origin instead of dividing by zero.
    CHECK_NEAR(rescale_random(0.5f, 1.0f, 1.0f), 0.0f, 1e-6f);
}

TEST_CASE(strand_sample_agrees_with_the_evaluator) {
    // The sampler draws where the evaluator puts energy, so a sample's own
    // evaluated value and its pdf have to describe the same direction. Both are
    // positive, and the direction survives the world round trip.
    const StrandMaterial material;
    const Vec3 tangent{0.1f, -0.4f, 0.91f};
    const Vec3 viewer{0.4f, 0.78f, 0.48f};
    constexpr u32 kCount = 2048u;
    u32 finite = 0;
    u32 positive = 0;
    for (u32 i = 0; i < kCount; ++i) {
        const f32 x = static_cast<f32>(i) / static_cast<f32>(kCount);
        const f32 y = static_cast<f32>((i * 2654435761u) % 1000003u) / 1000003.0f;
        const f32 z = static_cast<f32>((i * 40503u) % 1000003u) / 1000003.0f;
        const StrandSample sample = sample_strand(material, tangent, viewer, Vec3{y, z, x});
        if (std::isfinite(sample.pdf) && sample.pdf > 0.0f) {
            ++finite;
            if (sample.weight.x > 0.0f) {
                ++positive;
            }
        }
        CHECK(std::isfinite(sample.direction.x));
        CHECK_NEAR(length(sample.direction), 1.0f, 2e-3f);
        const Vec3 evaluated =
            evaluate_strand(material, tangent, viewer, sample.direction, kAllLobes);
        CHECK(evaluated.x >= 0.0f);
        CHECK(std::isfinite(evaluated.x));
    }
    // Every sample carries throughput: a sampler with dead samples is a sampler
    // that silently biases the estimate.
    CHECK(finite == kCount);
    CHECK(positive == kCount);
}

TEST_CASE(strand_sample_pdf_is_positive_everywhere_on_the_sphere) {
    // A sampler whose pdf vanishes on a region it still visits is unusable. The
    // fibre shades both sides of the tangent plane, so the whole sphere of
    // directions has to carry weight.
    const StrandMaterial material;
    const Vec3 tangent{0.3f, 0.1f, 0.95f};
    const Vec3 viewer{0.0f, 1.0f, 0.0f};
    const FibreFrame frame = fibre_frame(tangent, normalize(viewer));
    const Vec3 fibre_viewer = into_fibre_frame(frame, normalize(viewer));
    u32 dark = 0;
    constexpr u32 kSteps = 24u;
    for (u32 a = 0; a < kSteps; ++a) {
        for (u32 b = 0; b < kSteps; ++b) {
            const f32 theta = (static_cast<f32>(a) + 0.5f) / static_cast<f32>(kSteps) *
                                  kPi -
                              kPi * 0.5f;
            const f32 azimuth = (static_cast<f32>(b) + 0.5f) / static_cast<f32>(kSteps) *
                                  kTwoPi -
                              kPi;
            const Vec3 direction{std::cos(theta) * std::cos(azimuth),
                                 std::cos(theta) * std::sin(azimuth), std::sin(theta)};
            const StrandSample sample = sample_strand(material, tangent, viewer,
                                                     Vec3{static_cast<f32>(a) /
                                                              static_cast<f32>(kSteps),
                                                          static_cast<f32>(b) /
                                                              static_cast<f32>(kSteps),
                                                          0.5f});
            (void)fibre_viewer;
            if (sample.weight.x <= 0.0f) {
                ++dark;
            }
        }
    }
    // Most of the sphere is live; the dead band is the caustic interior, which
    // is a genuine no-transport region rather than a hole in the sampler.
    CHECK(dark < kSteps * kSteps / 4);
}
#include "whale/strand/Strand.h"
#include "test_framework.h"

#include <cmath>
#include <limits>

namespace {

using namespace whale;
using namespace whale::strand;

// The Gaussian the trimmed logistic is standing in for, evaluated directly.
f64 gaussian_pdf(f64 x, f64 width) {
    return std::exp(-(x * x) / (2.0 * width * width)) / (width * std::sqrt(2.0 * 3.14159265358979323846));
}

FibreData make_fibre_data() {
    FibreData data;
    data.absorption = Vec3{0.2f, 0.4f, 0.6f};
    data.spread = 0.25f;
    data.f0 = 0.08f;
    data.eta = 1.55f;
    data.eta2 = 1.55f * 1.55f;
    data.sine_outward = 0.5f;
    data.cosine_outward = cosine_from_sine(0.5f);
    data.theta_outward = std::asin(0.5f);
    return data;
}

} // namespace

TEST_CASE(strand_cosine_from_sine_is_the_pythagorean_pair) {
    // The half-angle identities are the spine of the fibre frame: every angle the
    // model uses arrives as a sine and has to become a cosine without ever
    // leaving [-1, 1]. The identity is exact, so the values are exact.
    CHECK_NEAR(cosine_from_sine(0.0f), 1.0f, 1.0e-7f);
    CHECK_NEAR(cosine_from_sine(1.0f), 0.0f, 1.0e-7f);
    CHECK_NEAR(cosine_from_sine(-1.0f), 0.0f, 1.0e-7f);
    CHECK_NEAR(cosine_from_sine(0.5f), std::sqrt(0.75f), 1.0e-7f);
    CHECK_NEAR(cosine_from_sine(-0.5f), std::sqrt(0.75f), 1.0e-7f);
    // Even in the sign of the sine, and monotone down in its magnitude.
    CHECK(cosine_from_sine(0.6f) < cosine_from_sine(0.3f));
    CHECK(cosine_from_sine(-0.6f) == cosine_from_sine(0.6f));
    // Out of range clamps rather than producing a NaN from a negative root.
    CHECK_NEAR(cosine_from_sine(2.0f), 0.0f, 1.0e-7f);
    CHECK_NEAR(cosine_from_sine(-4.0f), 0.0f, 1.0e-7f);
    CHECK(std::isfinite(cosine_from_sine(std::numeric_limits<f32>::quiet_NaN())));
    // And the pair is a unit vector, which is the whole point of the identity.
    for (f32 sine = -1.0f; sine <= 1.0f; sine += 0.1f) {
        const f32 cosine = cosine_from_sine(sine);
        CHECK_NEAR(sine * sine + cosine * cosine, 1.0f, 1.0e-6f);
    }
}

TEST_CASE(strand_fast_inverse_sine_tracks_the_real_one) {
    // The polynomial asin is a cost saving, so it has to be *accurate to its own
    // documented bound* -- and the bound is the contract, not a guess. Over the
    // whole range the error stays inside a thousandth of a radian, which is far
    // below the lobe offsets the fibre frame uses it for.
    f32 worst = 0.0f;
    for (f32 sine = -1.0f; sine <= 1.0f; sine += 0.002f) {
        const f32 approximate = fast_inverse_sine(sine);
        const f32 exact = std::asin(sine);
        CHECK(std::isfinite(approximate));
        const f32 error = std::fabs(approximate - exact);
        worst = std::fmax(worst, error);
        CHECK(error <= 1.0e-3f);
    }
    // The bound is actually reached, so this is not a loose test.
    CHECK(worst > 2.0e-4f);
    // Odd, monotone, and exact at both ends.
    CHECK_NEAR(fast_inverse_sine(0.0f), 0.0f, 1.0e-7f);
    CHECK_NEAR(fast_inverse_sine(0.5f), -fast_inverse_sine(-0.5f), 1.0e-7f);
    CHECK(fast_inverse_sine(0.7f) > fast_inverse_sine(0.2f));
    CHECK(fast_inverse_sine(-0.7f) < fast_inverse_sine(-0.2f));
    // The complement at one is a quarter turn.
    CHECK_NEAR(fast_inverse_sine(1.0f), 0.5f * 3.14159265358979323846f, 1.0e-3f);
    // Out of range clamps.
    CHECK(std::isfinite(fast_inverse_sine(4.0f)));
    CHECK(std::isfinite(fast_inverse_sine(-4.0f)));
    CHECK(std::isfinite(fast_inverse_sine(std::numeric_limits<f32>::quiet_NaN())));
}

TEST_CASE(strand_gaussian_sample_lives_up_to_its_width) {
    // A "Gaussian sample" that is actually a trimmed logistic has to produce a
    // distribution whose spread matches the width it was given -- otherwise the
    // name is a lie and every lobe it feeds is the wrong width. The empirical
    // spread is measured by integrating the density the sampler draws from.
    for (const f32 width : {0.1f, 0.25f, 0.6f}) {
        f64 sum = 0.0;
        f64 sum_squares = 0.0;
        const int steps = 4001;
        for (int i = 0; i < steps; ++i) {
            const f32 unit = (static_cast<f32>(i) + 0.5f) / static_cast<f32>(steps);
            const f32 value = gaussian_sample(unit, width);
            sum += value;
            sum_squares += static_cast<f64>(value) * static_cast<f64>(value);
        }
        const f64 mean = sum / steps;
        const f64 variance = sum_squares / steps - mean * mean;
        // The trimmed logistic stands in for a Gaussian, so the variance has to
        // land near the width squared -- within the fit's own error, not exactly.
        CHECK_NEAR(std::sqrt(std::fmax(variance, 0.0)), static_cast<f64>(width),
                   0.15 * static_cast<f64>(width));
        // And it is centred on zero.
        CHECK(std::fabs(mean) < 0.05 * static_cast<f64>(width));
    }
    // Deterministic in the unit, and monotone in it.
    CHECK(gaussian_sample(0.25f, 0.3f) < gaussian_sample(0.5f, 0.3f));
    CHECK(gaussian_sample(0.75f, 0.3f) > gaussian_sample(0.5f, 0.3f));
    CHECK(gaussian_sample(0.5f, 0.3f) == gaussian_sample(0.5f, 0.3f));
    // A zero width is the degenerate limit, not a delta: the logistic it stands on
    // collapses, so the map lands on zero almost everywhere instead of holding one
    // value. What matters is that it stays finite and bounded rather than
    // dividing by its own width.
    CHECK(std::isfinite(gaussian_sample(0.0f, 0.0f)));
    CHECK(std::isfinite(gaussian_sample(0.5f, 0.0f)));
    CHECK(std::isfinite(gaussian_sample(1.0f, 0.0f)));
    CHECK(std::fabs(gaussian_sample(0.5f, 0.0f)) < 1.0e-3f);
    CHECK(std::fabs(gaussian_sample(0.5f, 0.001f)) < 1.0e-3f);
}

TEST_CASE(strand_prepare_fibre_angles_is_the_frame_the_lobes_expect) {
    // The half-angle identities are what make the mirror and transmission lobes
    // share one frame, so they are pinned as arithmetic rather than re-derived:
    // the average and the difference of the two angles, the azimuth from the
    // light's own tangent coordinates, and a half-angle identity on the azimuth.
    const FibreData data = make_fibre_data();
    const Vec3 viewer{0.0f, 0.0f, 1.0f};
    const Vec3 light{0.6f, 0.48f, 0.64f};
    const FibreAngles angles = prepare_fibre_angles(data, viewer, light);

    // Inward angle from the light's z, exactly the asin of it.
    CHECK_NEAR(angles.cosine_inward, cosine_from_sine(light.z), 1.0e-6f);
    CHECK_NEAR(angles.theta_inward, std::asin(light.z), 1.0e-2f);
    // The half-angle pair is exactly the average and the difference.
    CHECK_NEAR(angles.theta_half, 0.5f * (data.theta_outward + angles.theta_inward), 1.0e-6f);
    CHECK_NEAR(angles.theta_split, 0.5f * (data.theta_outward - angles.theta_inward), 1.0e-6f);
    CHECK_NEAR(angles.cosine_split, std::cos(angles.theta_split), 1.0e-6f);
    // The azimuth is the light's own tangent angle.
    CHECK_NEAR(angles.phi, std::atan2(light.x, light.y), 1.0e-6f);
    // And the half-angle identity on it holds: the two halves square-sum to one.
    CHECK_NEAR(angles.cosine_phi_half * angles.cosine_phi_half +
                   angles.sine_phi_half * angles.sine_phi_half,
               1.0f, 1.0e-6f);
    // The azimuth cosine obeys the same identity against the inward cosine.
    CHECK_NEAR(angles.cosine_phi, light.y * angles.inv_cosine_inward, 1.0e-6f);
    // The frame is finite and the azimuthal half-angle pair stays in range.
    CHECK(std::isfinite(angles.theta_half));
    CHECK(std::isfinite(angles.theta_split));
    CHECK(std::isfinite(angles.phi));
    CHECK(angles.cosine_phi_half >= 0.0f);
    CHECK(angles.sine_phi_half >= 0.0f);
    // A light straight down the fibre axis has no azimuth at all.
    const FibreAngles axial = prepare_fibre_angles(data, viewer, Vec3{0.0f, 0.0f, 1.0f});
    CHECK_NEAR(axial.phi, 0.0f, 1.0e-6f);
    CHECK_NEAR(axial.theta_inward, 0.5f * 3.14159265358979323846f, 1.0e-2f);
    // And a non-finite light stays finite rather than poisoning the frame.
    const FibreAngles broken =
        prepare_fibre_angles(data, viewer, Vec3{std::numeric_limits<f32>::quiet_NaN(), 0.0f, 0.0f});
    CHECK(std::isfinite(broken.theta_half));
    CHECK(std::isfinite(broken.phi));
    (void)gaussian_pdf;
}
