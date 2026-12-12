#include "whale/stash/Stash.h"
#include "test_framework.h"

#include <cmath>
#include <limits>

namespace {

using namespace whale;
using namespace whale::stash;

// A scene colour and its specular split, in the shape a lit surface actually has:
// mostly diffuse with a small specular on top.
struct Split {
    Vec3 scene;
    Vec3 specular;
};

const Split kDiffuseDominant{Vec3{2.63f, 3.00f, 3.97f}, Vec3{0.036f, 0.042f, 0.055f}};

const Split kQuarterSpecular{Vec3{2.63f, 3.00f, 3.97f}, Vec3{0.263f, 0.300f, 0.397f}};

const Split kPureSpecular{Vec3{2.63f, 3.00f, 3.97f}, Vec3{2.63f, 3.00f, 3.97f}};

const Split kDarkDiffuse{Vec3{0.05f, 0.06f, 0.08f}, Vec3{0.0005f, 0.0006f, 0.0008f}};

} // namespace

TEST_CASE(stash_luminance_is_the_weighted_dot_product) {
    // Luminance is a dot product with weights that say what "brightness" means, so
    // the weights are a parameter and the test checks the arithmetic against its own
    // definition rather than against a constant in the source.
    const Vec3 rgb{0.25f, 0.5f, 1.0f};
    const Vec3 weights{0.2f, 0.3f, 0.5f};
    CHECK_NEAR(luminance(rgb, weights), 0.25 * 0.2 + 0.5 * 0.3 + 1.0 * 0.5, 1.0e-6f);
    // The shipped factors sum to one, which is what makes a luminance of a white
    // scene equal to white rather than something else.
    const f32 weight_sum =
        kLuminanceFactors.x + kLuminanceFactors.y + kLuminanceFactors.z;
    CHECK_NEAR(weight_sum, 1.0f, 1.0e-6f);
    CHECK_NEAR(luminance(Vec3{1.0f, 1.0f, 1.0f}, kLuminanceFactors), 1.0f, 1.0e-6f);
    CHECK_NEAR(luminance(Vec3{0.0f, 0.0f, 0.0f}, kLuminanceFactors), 0.0f, 1.0e-6f);
    // A non-finite channel does not poison the rest of the sum.
    CHECK(std::isfinite(luminance(Vec3{std::numeric_limits<f32>::quiet_NaN(), 0.5f, 0.5f},
                                  kLuminanceFactors)));
}

TEST_CASE(stash_quantiser_is_the_nearest_eleven_bit_float) {
    // The quantiser is the whole effect: it is what an R11G11B10 buffer does to a
    // value, and every error this module is about comes from it. Five mantissa bits
    // means a step of one part in sixteen, so the relative error is bounded by that
    // and the quantisation is its own fixed point.
    f32 worst = 0.0f;
    for (int power = -60; power <= 60; ++power) {
        const f32 magnitude = std::pow(2.0f, static_cast<f32>(power) * 0.25f);
        for (const f32 sign : {1.0f, -1.0f}) {
            const f32 value = sign * magnitude;
            const f32 quantized = quantize_float11(value);
            if (quantized != 0.0f) {
                const f32 relative = std::fabs(quantized - value) / std::fabs(value);
                CHECK(relative <= 1.0f / 16.0f + 1.0e-6f);
                worst = std::fmax(worst, relative);
                // Idempotent: quantizing a quantized value changes nothing.
                CHECK_NEAR(quantize_float11(quantized), quantized, 0.0f);
                // The sign survives.
                CHECK((quantized > 0.0f) == (value > 0.0f));
            }
        }
    }
    CHECK(worst > 1.0f / 32.0f); // the bound is actually reached, not a floor below
    // Zero, subnormals and non-finite values are handled without a crash.
    CHECK_NEAR(quantize_float11(0.0f), 0.0f, 1e-12f);
    CHECK_NEAR(quantize_float11(1.0e-30f), 0.0f, 1e-12f);
    CHECK(std::isfinite(quantize_float11(std::numeric_limits<f32>::quiet_NaN())));
    CHECK(std::isfinite(quantize_float11(std::numeric_limits<f32>::infinity())));
    const Vec3 rgb = quantize_float11_rgb(Vec3{2.63f, 3.00f, 3.97f});
    CHECK_NEAR(rgb.x, quantize_float11(2.63f), 0.0f);
    CHECK_NEAR(rgb.y, quantize_float11(3.00f), 0.0f);
}

TEST_CASE(stash_round_trips_without_quantisation) {
    // Before the store is modelled, the two encodings are inverses of each other by
    // construction -- one stores the value and the other stores the remainder of
    // the same two terms. That is the property the storage trick is built on, so it
    // is pinned with no quantiser in the way.
    for (const Split& split : {kDiffuseDominant, kQuarterSpecular, kPureSpecular, kDarkDiffuse}) {
        const f32 diffuse =
            luminance(split.scene - split.specular, kLuminanceFactors);
        for (const Encoding encoding : {Encoding::DiffuseLuminance, Encoding::SpecularLuminance}) {
            const Packed packed = pack(split.scene, diffuse, encoding);
            CHECK_NEAR(recovered_diffuse(packed, encoding), diffuse, 1.0e-5f);
            CHECK_NEAR(recovered_specular(packed, encoding),
                       luminance(split.specular, kLuminanceFactors), 1.0e-5f);
        }
    }
    // A stored buffer survives its own store and comes back the same terms.
    const f32 diffuse = luminance(kDiffuseDominant.scene - kDiffuseDominant.specular,
                                 kLuminanceFactors);
    const Packed stored =
        quantize_packed(pack(kDiffuseDominant.scene, diffuse, Encoding::SpecularLuminance));
    CHECK_NEAR(recovered_specular(stored, Encoding::SpecularLuminance),
               luminance(kDiffuseDominant.specular, kLuminanceFactors), 2.0e-2f);
}

TEST_CASE(stash_keeps_the_small_value_precise) {
    // The reason the encoding exists: when the diffuse is nearly the whole scene,
    // reading the specular as the difference of two nearly equal luminances carries
    // both roundings and neither cancels the other. Storing the remainder instead
    // reads it off the channel. The measured amplification is large, and the packed
    // specular's relative error stays near its own precision while the naive one
    // runs away.
    for (const Split& split : {kDiffuseDominant, kDarkDiffuse}) {
        const f32 diffuse = luminance(split.scene - split.specular, kLuminanceFactors);
        const f32 specular = luminance(split.specular, kLuminanceFactors);
        const Packed naive =
            quantize_packed(pack(split.scene, diffuse, Encoding::DiffuseLuminance));
        const Packed packed =
            quantize_packed(pack(split.scene, diffuse, Encoding::SpecularLuminance));
        const f32 naive_specular = recovered_specular(naive, Encoding::DiffuseLuminance);
        const f32 packed_specular = recovered_specular(packed, Encoding::SpecularLuminance);
        const f32 naive_error = std::fabs(naive_specular - specular);
        const f32 packed_error = std::fabs(packed_specular - specular);
        // The naive round-trip loses the small value badly.
        CHECK(naive_error / specular > 0.4f);
        // The packed one keeps it within its own 11-bit precision.
        CHECK(packed_error / specular < 0.05f);
        CHECK(packed_error < naive_error);
        CHECK(naive_error / packed_error > 10.0f);
        // And the diffuse it was stolen from is still accurate, because the diffuse
        // is the term that is large enough for the amplified error not to matter.
        const f32 recovered = recovered_diffuse(packed, Encoding::SpecularLuminance);
        CHECK(std::fabs(recovered - diffuse) / diffuse < 0.05f);
    }
    // The same trick does not help a pure specular -- there is no small value to
    // protect -- and the packed path is no worse there.
    const f32 pure_diffuse = luminance(kPureSpecular.scene - kPureSpecular.specular,
                                       kLuminanceFactors);
    const Packed naive = quantize_packed(
        pack(kPureSpecular.scene, pure_diffuse, Encoding::DiffuseLuminance));
    const Packed packed =
        quantize_packed(pack(kPureSpecular.scene, pure_diffuse, Encoding::SpecularLuminance));
    const f32 naive_error = std::fabs(
        recovered_specular(naive, Encoding::DiffuseLuminance) - luminance(kPureSpecular.specular,
                                                                         kLuminanceFactors));
    const f32 packed_error = std::fabs(
        recovered_specular(packed, Encoding::SpecularLuminance) - luminance(kPureSpecular.specular,
                                                                           kLuminanceFactors));
    CHECK(packed_error <= naive_error * 1.5f);
}

TEST_CASE(stash_is_deterministic_and_degenerate_safe) {
    // The same scene and split always pack the same way, because a buffer whose
    // contents drifted between two frames is a bug nobody can find.
    const f32 diffuse =
        luminance(kDiffuseDominant.scene - kDiffuseDominant.specular, kLuminanceFactors);
    const Packed first =
        quantize_packed(pack(kDiffuseDominant.scene, diffuse, Encoding::SpecularLuminance));
    for (u32 i = 0; i < 4u; ++i) {
        const Packed again =
            quantize_packed(pack(kDiffuseDominant.scene, diffuse, Encoding::SpecularLuminance));
        CHECK_NEAR(again.channel, first.channel, 0.0f);
        CHECK_NEAR(again.scene_rgb.x, first.scene_rgb.x, 0.0f);
    }
    // A scene that is its whole luminance, or has no diffuse at all, round trips in
    // both directions and stays finite.
    for (const f32 diffuse_value : {0.0f, 2.99f}) {
        for (const Encoding encoding : {Encoding::DiffuseLuminance, Encoding::SpecularLuminance}) {
            const Packed packed = pack(kDiffuseDominant.scene, diffuse_value, encoding);
            CHECK(std::isfinite(packed.channel));
            CHECK(std::isfinite(recovered_diffuse(packed, encoding)));
            CHECK(std::isfinite(recovered_specular(packed, encoding)));
        }
    }
    // Non-finite inputs stay finite rather than poisoning the buffer.
    const Vec3 nan_scene{std::numeric_limits<f32>::quiet_NaN(), 1.0f, 1.0f};
    const Packed broken = quantize_packed(pack(nan_scene, 1.0f, Encoding::SpecularLuminance));
    CHECK(std::isfinite(broken.channel));
    CHECK(std::isfinite(broken.scene_rgb.x));
    CHECK(std::isfinite(recovered_specular(broken, Encoding::SpecularLuminance)));
    // A zero scene luminance stores a zero channel, not a NaN.
    const Packed empty = pack(Vec3{0.0f, 0.0f, 0.0f}, 0.0f, Encoding::SpecularLuminance);
    CHECK_NEAR(empty.channel, 0.0f, 1e-9f);
}