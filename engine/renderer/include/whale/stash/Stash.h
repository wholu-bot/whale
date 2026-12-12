#pragma once

// Stash: putting a second image in the channel a renderer cannot spare.
//
// A diffuse pass has to write its result somewhere, and the only place left is the
// alpha channel of the buffer that already holds the scene colour. One channel
// holds one number, so the question is which number to put there -- and the choice
// is not cosmetic, because of what the *reconstruction* costs.
//
// The obvious choice is the diffuse itself. It is also the expensive one: the
// specular is what is left after the diffuse is taken away, and when the diffuse is
// almost the whole scene -- which is exactly when a surface is lit mostly by
// indirect light -- the specular is the difference of two nearly equal numbers. In
// an 11-bit float colour buffer, where each of those numbers carries its own
// rounding, that difference carries *both* roundings and neither cancels the other.
// The specular's relative error ends up amplified by the ratio of the two, and for
// a lit surface that ratio is not five, it is seventy.
//
// The cheap alternative is to store the *remainder* instead: the specular
// luminance. Then the small value -- the one carrying the highlights a viewer
// actually notices -- is read back exactly off the channel, and the error lands on
// the diffuse instead, where it is amplified by the same ratio against a value that
// is large enough not to care. Same channel, same buffer, same reconstruction cost,
// and the perceptually important half is exact.
//
// The quantiser is part of the module rather than a test detail, because the whole
// effect is a property of the *storage* precision and cannot be seen at all without
// one. With a quantiser in hand, the amplification is a number the tests can hold,
// rather than a claim in a comment.

#include "whale/core/Config.h"
#include "whale/math/Vec.h"

namespace whale::stash {

// Which number goes in the spare channel.
enum class Encoding : u32 {
    // The diffuse luminance directly. The obvious choice, and the expensive one.
    DiffuseLuminance = 0,
    // The specular luminance -- the scene's luminance with the diffuse taken away,
    // which is the remainder of the room rather than the light that fills it.
    SpecularLuminance = 1,
};

// What a packed buffer holds.
struct Packed {
    // The scene colour, as the buffer stores it.
    Vec3 scene_rgb{0.0f, 0.0f, 0.0f};
    // The spare channel's contents, in the encoding the caller chose.
    f32 channel = 0.0f;
};

// Luminance: the dot product with a set of weights. The weights are the choice of
// what "brightness" means, so they are a parameter and not a literal.
[[nodiscard]] f32 luminance(const Vec3& linear_rgb, const Vec3& factors);

// The sRGB/Rec.709 primaries, which is what a linear scene colour is lit in when
// the working colour space is sRGB.
constexpr Vec3 kLuminanceFactors{0.2126390059f, 0.7151686788f, 0.0721923154f};

// Packs a diffuse luminance into the spare channel alongside a scene colour, in the
// encoding asked for.
[[nodiscard]] Packed pack(const Vec3& scene_rgb, f32 diffuse_luminance, Encoding encoding,
                          const Vec3& factors = kLuminanceFactors);

// The diffuse luminance back out of a packed buffer.
[[nodiscard]] f32 recovered_diffuse(const Packed& packed, Encoding encoding,
                                   const Vec3& factors = kLuminanceFactors);

// The specular luminance back out of a packed buffer. This is the value whose
// precision the encoding is actually about.
[[nodiscard]] f32 recovered_specular(const Packed& packed, Encoding encoding,
                                     const Vec3& factors = kLuminanceFactors);

// The nearest value an 11-bit float can hold: the precision of an R11G11B10 colour
// buffer's float11 channels. Every error in this module comes from here.
[[nodiscard]] f32 quantize_float11(f32 value);

// A whole scene colour through the channel quantiser, as a float11 buffer would
// store it.
[[nodiscard]] Vec3 quantize_float11_rgb(const Vec3& linear_rgb);

// A packed buffer as it is actually *stored*: the scene colour and the spare
// channel each rounded to what 11 bits can hold. Without this step the two
// encodings are the same arithmetic written twice, and neither has any error to
// compare -- which is exactly how a storage trick looks if it is never stored.
[[nodiscard]] Packed quantize_packed(const Packed& packed);

} // namespace whale::stash