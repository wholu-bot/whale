#pragma once

#include "whale/core/Config.h"
#include "whale/math/Vec.h"

#include <span>
#include <array>
#include <optional>
#include <string_view>
#include <string>
#include <utility>
#include <variant>
#include <vector>

// CPU reference for the R9 post effects.
//
// The GPU shaders in `shaders/glsl/post_*.frag` implement the same equations. Every CPU
// function here is the oracle for a unit test, and the grading LUT baker is used by the runtime
// itself, so the two paths cannot drift without a test failing.
namespace whale::renderer {

// ---------------------------------------------------------------------------------------------
// Depth
// ---------------------------------------------------------------------------------------------

// Converts a [0,1] depth-buffer value to view-space metres. The engine uses a forward-Z
// projection (0 = near, 1 = far, depth clear 1.0 with LessOrEqual), not the reverse-Z layout
// described for the future GBuffer in renderer2-spec 2.2.
[[nodiscard]] f32 linearize_depth(f32 depth01, f32 near_plane, f32 far_plane);

// ---------------------------------------------------------------------------------------------
// Depth of field
// ---------------------------------------------------------------------------------------------

// Thin-lens parameters. Mirrors the reference `FViewUniformShaderParameters` depth-of-field fields:
// focal distance, focal region, near/far transition, focal length in millimetres, and
// `DepthOfFieldScale` as the aperture term.
struct DepthOfFieldParams {
    f32 focal_distance = 8.0f;    // metres
    f32 focal_region = 1.5f;      // metres held in focus past the focal distance
    f32 near_transition = 2.0f;   // metres
    f32 far_transition = 6.0f;    // metres
    f32 focal_length_mm = 35.0f;
    f32 aperture = 0.5f;
    f32 max_coc_pixels = 8.0f;
};

// 0 = in focus, 1 = maximum blur. `scene_depth` is in metres.
[[nodiscard]] f32 dof_coc_normalized(const DepthOfFieldParams& params, f32 scene_depth);

// Signed circle-of-confusion radius in pixels: negative in front of the focal plane, positive
// behind it, matching the sign convention Godot's bokeh pass stores in alpha.
[[nodiscard]] f32 dof_coc_pixels(const DepthOfFieldParams& params, f32 scene_depth);

// renderer2-spec section 3: DoF is skipped above 0.5 m/frame of camera motion so the CoC does
// not fight the motion-blur vectors.
[[nodiscard]] bool dof_skipped_for_camera_speed(f32 camera_speed_m_per_frame,
                                                f32 limit_m_per_frame = 0.5f);

inline constexpr u32 kDofTapCount = 9;

// Nine golden-angle disk taps in a unit disk, ordered by increasing radius. Golden angle
// 2.39996323 rad is the constant Godot's circular bokeh uses.
[[nodiscard]] std::span<const Vec2> dof_gather_disk();

// ---------------------------------------------------------------------------------------------
// Colour grading (log-shaper LUT)
// ---------------------------------------------------------------------------------------------

inline constexpr u32 kGradingLutSize = 32;
// the reference `LinToLog`/`LogToLin` from GammaCorrectionCommon.ush: 14 stops, grey at 0.18, index grey
// at 444/1023. The offset `LogToLin(0)` keeps black inside the shaper's range.
inline constexpr f32 kLogShaperLinearRange = 14.0f;
inline constexpr f32 kLogShaperLinearGrey = 0.18f;
inline constexpr f32 kLogShaperExposureGrey = 444.0f;

[[nodiscard]] f32 lin_to_log(f32 linear);
[[nodiscard]] f32 log_to_lin(f32 encoded);

struct ColorGradingParams {
    f32 exposure = 1.0f;
    f32 contrast = 1.0f;
    f32 saturation = 1.0f;
    f32 gamma = 1.0f;
    f32 gain = 1.0f;
    Vec3 white_balance{1.0f, 1.0f, 1.0f};
};

// Applies exposure, white balance, gain, gamma, contrast (pivoted on 0.18 linear) and
// saturation (Rec.709 luma) to a scene-referred linear colour.
[[nodiscard]] Vec3 grade_linear(const ColorGradingParams& params, Vec3 linear);

// True when the parameters leave colour untouched. The runtime uses this to skip the pass and
// tests use it to assert the identity path is exact.
[[nodiscard]] bool grading_is_identity(const ColorGradingParams& params);

// Strip layout: 32 slices of 32x32, laid out horizontally, i.e. 1024x32 RGBA8. This is the 2D
// unwrap the reference documents in `UnwrappedTexture3DSample` ("16x16x16 -> 256x16").
[[nodiscard]] u32 grading_lut_width(u32 size);
[[nodiscard]] u32 grading_lut_height(u32 size);

// Bakes `size^3 * 4` RGBA8 bytes. `out` must be exactly that large.
void bake_grading_lut(const ColorGradingParams& params, u32 size, std::span<u8> out);

// Samples the baked LUT exactly like the shader: log-encode, bilinear within two adjacent
// slices, lerp on blue, log-decode.
[[nodiscard]] Vec3 sample_grading_lut(std::span<const u8> rgba, u32 size, Vec3 linear);

// Same, with an already log-encoded coordinate in [0,1]. Used by the decode test.
[[nodiscard]] Vec3 sample_grading_lut_encoded(std::span<const u8> rgba, u32 size, Vec3 encoded);

// Exact (unquantised) grading result for a linear input. The LUT must match this within
// quantisation error.
[[nodiscard]] Vec3 evaluate_grading_reference(const ColorGradingParams& params, Vec3 linear);

// ---------------------------------------------------------------------------------------------
// Vignette
// ---------------------------------------------------------------------------------------------

struct VignetteParams {
    f32 intensity = 0.35f;
    f32 softness = 1.0f; // exponent on the cosine-fourth weight; 1 = the reference behaviour
    f32 aspect_ratio = 16.0f / 9.0f;
 // Border tint. Black darkens towards black (the usual vignette); a colour tints the border.
    Vec3 color{0.0f, 0.0f, 0.0f};
};

// `u`,`v` are [0,1] screen coordinates with a top-left origin. Returns the mask weight where 1
// is unmodified and lower values darken the border.
[[nodiscard]] f32 vignette_weight(const VignetteParams& params, f32 u, f32 v);

// The coloured mask factor applied to the linear colour.
[[nodiscard]] Vec3 vignette_mask(const VignetteParams& params, f32 u, f32 v);

// ---------------------------------------------------------------------------------------------
// Film grain
// ---------------------------------------------------------------------------------------------

struct FilmGrainParams {
    f32 shadows = 0.06f;
    f32 midtones = 0.04f;
    f32 highlights = 0.02f;
    f32 shadows_max = 0.25f;    // luma below this is "shadows"
    f32 highlights_min = 0.70f; // luma above this starts "highlights"
    f32 highlights_max = 1.00f;
    u32 seed = 0;
    u32 frame = 0;
 // Opt-in shape of the deviate. false (the default) is the uniform/rectangular
 // distribution on [-0.25, 0.25]; true is the reference's triangular deviate on the same
 // excursion, which concentrates the grain near the centre of the range the way a
 // sum of two draws does. Off by default so every existing capture is unchanged.
    bool triangular = false;
};

// Luma-weighted grain strength for a linear colour (the reference ComputeFilmGrainIntensity).
[[nodiscard]] f32 film_grain_intensity(const FilmGrainParams& params, Vec3 linear);

// Deterministic 24-bit integer hash in [0,1). The GLSL shader reproduces this bit for bit.
[[nodiscard]] f32 film_grain_noise(u32 x, u32 y, u32 frame, u32 seed);

// Uniform deviate from a [0,1) noise sample, on [-1,1]. This is the rectangular shape.
[[nodiscard]] f32 film_grain_deviate_uniform(f32 noise);

// Triangular deviate from an already-uniform [-1,1] sample, on [-1,1].
//
// the reference's form (PostProcessTonemap.usf / PostProcessUpscale.usf, re-derived):
// sign - sign * sqrt(saturate(1 - |x|))
// which maps a rectangular draw to a triangular one. The SIGN is an explicit
// comparison, not `clamp(x * INF, -1, 1)`: at x == 0 the multiply form is
// 0 * infinity = NaN, and the NaN survives the sqrt and the blend to turn the pixel
// black. That is the bug the reference-414804 fixed; the test pin for it is
// film_grain_deviate_triangular(0.0f), which must be exactly 1 and finite.
[[nodiscard]] f32 film_grain_deviate_triangular(f32 uniform);

// Triangular deviate straight from a [0,1) noise sample, on [-1,1].
[[nodiscard]] f32 film_grain_deviate(f32 noise);

// Energy-conserving grain: mean multiplier is 1, so the frame's average luma is unchanged.
// Amplitude is +/- 0.25 (grain multiplier range 0.75..1.25).
inline constexpr f32 kFilmGrainAmplitude = 0.5f;

// The triangular deviate carries the SAME +/- 0.25 excursion on its multiplier, not
// kFilmGrainAmplitude's wider range: the deviate is on [-1,1] where the uniform
// (noise - 0.5) is on [-0.5, 0.5], so the two constants differ by exactly that factor.
inline constexpr f32 kFilmGrainTriangularAmplitude = 0.25f;

[[nodiscard]] Vec3 apply_film_grain(const FilmGrainParams& params, Vec3 linear, u32 x, u32 y);

// ---------------------------------------------------------------------------------------------
// Sharpen
// ---------------------------------------------------------------------------------------------

// the reference `SharpenDiv6`: the 1/6 normalisation is folded into the strength on the CPU.
[[nodiscard]] f32 sharpen_lerp_factor(f32 edge_mask, f32 strength01);

// Four-neighbour cross sharpen with the HDR edge mask from PostProcessTonemap.usf. Bright HDR
// edges are protected because the mask fades out as the local luminance difference grows.
[[nodiscard]] Vec3 sharpen_cross(Vec3 center, Vec3 left, Vec3 right, Vec3 up, Vec3 down,
                                 f32 strength01, f32 exposure_scale = 1.0f);

// ---------------------------------------------------------------------------------------------
// Motion blur
// ---------------------------------------------------------------------------------------------

struct MotionBlurParams {
    f32 shutter = 0.5f;      // fraction of a frame the shutter is open
    f32 max_pixels = 32.0f;  // clamp on screen-space velocity
    u32 taps = 8;
    u32 tile_size = 16;      // the reference motion-blur filter tile size
};

// Converts a UV-space velocity (0.5 * NDC delta, the convention pbr.vert writes) into a
// clamped pixel-space vector including the shutter scale.
[[nodiscard]] Vec2 clamp_motion_vector(const MotionBlurParams& params, Vec2 uv_velocity, u32 width,
                                       u32 height);

// Tile reduction keeps the vector with the largest length, preserving its direction.
[[nodiscard]] Vec2 max_motion_vector_by_length(Vec2 current, Vec2 candidate);

// Symmetric tap positions along the vector in [-0.5, +0.5]. Each tap has weight 1/taps.
[[nodiscard]] std::span<const f32> motion_blur_tap_offsets(u32 taps);

// ---------------------------------------------------------------------------------------------
// Display transform
// ---------------------------------------------------------------------------------------------

// ACES fitted RRT+ODT followed by the sRGB transfer function. Mirrors shaders/glsl/tonemap.frag
// so the CPU golden pipeline and the GPU path produce the same display-referred image.
[[nodiscard]] Vec3 aces_fitted(Vec3 linear);
[[nodiscard]] Vec3 linear_to_srgb(Vec3 linear);

} // namespace whale::renderer

// ==== amber (merged into PostReference.h) ====


// Amber: Burley's normalized dipole profile for subsurface scattering.
//
// Light entering skin, wax, or marble random-walks below the surface and
// exits some distance away, tinted by how far each wavelength travelled.
// The dipole approximation captures that with one radial profile per
// channel:
//
//   R(r) = (exp(-r/d) + exp(-r/(3d))) / (8 * pi * d * r)
//
// where r is the entry-to-exit distance and d the channel's diffusion
// length (mean free path scale). The profile is normalized: integrating
// R(r) * 2*pi*r dr from 0 to infinity yields exactly 1 for every d, so
// longer diffusion lengths spread the same energy wider instead of
// creating or destroying it. Skin reads correctly because red travels
// farther than blue; wax because everything travels far.
//
// This is the general material term; the face-specific preintegrated
// scatter in the renderer is a specialized approximation of the same
// physics for cheeks and ears.



namespace whale::amber {

// Single-channel dipole reflectance profile at distance `radius` for
// diffusion length `diffusion` (same units). Non-positive or non-finite
// arguments degrade gracefully: radius clamps to a small positive value,
// diffusion to a small positive floor.
[[nodiscard]] f32 diffuse_profile(f32 diffusion, f32 radius);

// Per-channel reflectance: albedo * profile(d_c, radius) per channel,
// where `diffusion` holds each channel's diffusion length.
[[nodiscard]] Vec3 dipole_reflectance(const Vec3& albedo, const Vec3& diffusion, f32 radius);

// Dipole "wrap" lighting factor for a surface point: how much of a light
// direction reaches this point through the volume, saturating the classic
// wrap term (ndl + w) / (1 + w) but letting the wrap widen with the mean
// diffusion length relative to the texel scale. `light_radius` is the
// distance light travelled inside the material to reach the point.
// Callers typically feed the result to a Lambert-like diffuse.
[[nodiscard]] f32 dipole_wrap(f32 ndl, f32 mean_diffusion, f32 light_radius);

// ---------------------------------------------------------------------------------------------
// Skin profile: the screen-space companion to the dipole above.
//
// A SkinProfile describes how far light diffuses per channel and how the surface responds to
// it. From that description this module derives the diffusion and transmission profiles, a
// mirrored energy-normalized separable kernel, a transmission lookup table for thin back-lit
// geometry, and the reference two-pass blur that softens skin lighting.
// ---------------------------------------------------------------------------------------------

// Which surface model estimates the distance light travels between entering and leaving.
enum class ScalingModel : u32 {
    Perpendicular = 0,  // light enters normal to the surface
    DiffuseSurface = 1, // ideal diffuse transmission at the surface
    SearchLight = 2,    // spectral mean free path averaged at the surface
};

[[nodiscard]] f32 scaling_factor(f32 surface_albedo,
                                 ScalingModel model = ScalingModel::SearchLight);
[[nodiscard]] Vec3 scaling_factor(const Vec3& surface_albedo,
                                 ScalingModel model = ScalingModel::SearchLight);

// Distance-weighted diffusion profile r*R(r), in inverse millimetres. `mean_free_path_mm` is
// the per-channel diffusion distance and `radius_mm` the entry-to-exit distance.
[[nodiscard]] Vec3 diffusion_profile_rr(const Vec3& surface_albedo, const Vec3& mean_free_path_mm,
                                        f32 radius_mm);

// Fraction of light that survives a slab of `optical_depth_mm`.
[[nodiscard]] Vec3 transmission_profile(const Vec3& surface_albedo,
                                        const Vec3& mean_free_path_mm, f32 optical_depth_mm);

// Radial CDF of the normalized diffusion profile and its analytic inverse (importance
// sampling). `radius_mm` and the returned radius are in millimetres.
[[nodiscard]] f32 diffusion_cdf(f32 mean_free_path_mm, f32 radius_mm);
[[nodiscard]] f32 diffusion_radius_from_cdf(f32 mean_free_path_mm, f32 unit_random);

// Authoring description of one skin profile.
struct SkinProfile {
    Vec3 surface_albedo{0.8f, 0.8f, 0.8f};
    // Skin-like: red travels roughly twice as far as green and four times as far as blue.
    Vec3 mean_free_path_mm{8.0f, 4.0f, 2.0f};
    Vec3 transmission_tint{1.0f, 1.0f, 1.0f};
    f32 world_unit_scale = 1.0f; // centimetres per world unit
    f32 extinction_scale = 1.0f;
    f32 boundary_color_bleed = 1.0f;
    f32 roughness0 = 0.5f;
    f32 roughness1 = 0.2f;
    f32 lobe_mix = 0.5f;
};

// One sample of the mirrored separable kernel.
struct KernelTap {
    f32 offset_mm = 0.0f;  // distance from the centre tap along the blur direction
    Vec3 weight{};        // per-channel weight; each tap is sampled on both sides
};

// Mirrored separable kernel with `taps` samples per side (the total is 2*taps-1). The centre tap
// comes first, followed by the positive half in increasing distance. `taps` is clamped to the
// range the profile is defined for (2..32).
[[nodiscard]] std::vector<KernelTap> build_separable_kernel(const SkinProfile& profile, u32 taps);

struct TransmissionSample {
    Vec3 colour{};      // tinted transmittance
    f32 opacity = 0.0f; // exp(-distance * extinction)
};

// `size`-sample transmission table spanning the profile's maximum optical depth. The final
// sample is black so geometry thicker than the table contributes nothing.
[[nodiscard]] std::vector<TransmissionSample> build_transmission_lut(const SkinProfile& profile,
                                                                     u32 size = 32);

struct DualSpecular {
    f32 roughness0 = 0.5f;
    f32 roughness1 = 0.2f;
    f32 mix = 0.5f;
};

// Splits a material roughness into the two specular lobes of skin. Both lobes fade to the
// material roughness as opacity drops, so a transparent surface cannot keep a sharp highlight.
[[nodiscard]] DualSpecular dual_specular(f32 roughness, f32 opacity, f32 lobe0, f32 lobe1,
                                        f32 lobe_mix);

// One colour+depth sample fed to the separable blur.
struct SkinSample {
    Vec3 colour{};
    f32 depth = 0.0f;   // view depth in world units
    u32 profile_id = 0; // 0 means "not a skin sample"
};

// Reference separable blur in one direction over a width x height image. Every rejected sample
// (wrong profile, no mask, depth discontinuity) is removed from both the colour and the
// normalization sum, so a silhouette cannot darken or tint the skin. `scale_px_per_mm` converts
// the kernel's millimetre offsets to pixels at unit depth; `strength` scales them further.
// `depth_falloff` (0 disables) rejects samples whose depth differs from the centre.
[[nodiscard]] std::vector<SkinSample> separable_blur(const std::vector<SkinSample>& input, int width,
                                                    int height,
                                                    const std::vector<KernelTap>& kernel,
                                                    Vec2 direction, f32 scale_px_per_mm,
                                                    f32 strength, const Vec3& boundary_color_bleed,
                                                    f32 depth_falloff = 0.0f);

// Profile parameter packing, kept identical on both sides of the CPU/GPU boundary.
[[nodiscard]] f32 encode_world_unit_scale(f32 world_unit_scale);
[[nodiscard]] f32 decode_world_unit_scale(f32 encoded);
[[nodiscard]] Vec3 encode_mean_free_path(const Vec3& mean_free_path_mm);
[[nodiscard]] Vec3 decode_mean_free_path(const Vec3& encoded);
[[nodiscard]] f32 encode_scattering_distribution(f32 anisotropy);
[[nodiscard]] f32 decode_scattering_distribution(f32 encoded);
[[nodiscard]] f32 encode_extinction_scale(f32 extinction_scale);
[[nodiscard]] f32 decode_extinction_scale(f32 encoded);

} // namespace whale::amber

// ==== sepia (merged into PostReference.h) ====

// Sepia: aged-photo toning with the classic sepia matrix.
//
//   | 0.393 0.769 0.189 |
//   | 0.349 0.686 0.168 |
//   | 0.272 0.534 0.131 |
//
// applied per pixel and blended with the original by `intensity`
// (0 = untouched, 1 = full sepia). The matrix rows overshoot 1.0 on
// bright colours (white maps to (1.351, 1.203, 0.937)), so results clamp
// to [0, 1] per channel — the familiar warm cast with blown highlights.
// Greys stay warm-neutral in hue (equal channels map to a warm tint).
// Non-finite channels read as zero before the matrix.



namespace whale::sepia {

// Full-strength sepia-mapped colour (matrix applied, clamped).
[[nodiscard]] Vec3 sepia_color(const Vec3& color);

// Colour blended toward its sepia mapping by `intensity` in [0, 1].
[[nodiscard]] Vec3 toned_color(const Vec3& color, f32 intensity);

// Whole-buffer pass. A size mismatch leaves the buffer untouched.
void apply_sepia(std::vector<Vec3>& image, int width, int height, f32 intensity = 1.0f);

} // namespace whale::sepia


// ==== equalize (merged into PostReference.h) ====

// Equalize: histogram equalization — stretch the tones the image
// actually has across the full [0, 1] range.
//
// The luminance histogram (256 bins over clamped [0, 1] Rec.709 luma)
// is integrated into a CDF; each pixel's luminance is replaced by the CDF
// value at its bin and its colour rescaled by new/old luminance so hue
// survives. A dark, flat photo gains contrast; a full-range ramp passes
// through almost unchanged (its CDF is the identity). Pure black pixels
// (luminance 0) become grey at their CDF height instead of dividing by
// zero. Inputs saturate; non-finite channels read as zero.



namespace whale::equalize {

inline constexpr int kHistogramBins = 256;

// Normalized cumulative histogram: entry i is the fraction of pixels
// with luminance bin <= i. Empty image yields all zeros.
[[nodiscard]] std::array<f32, kHistogramBins> luminance_cdf(const std::vector<Vec3>& image);

// Equalized luminance for a source luminance under the given CDF.
[[nodiscard]] f32 equalized_luminance(f32 lum, const std::array<f32, kHistogramBins>& cdf);

// Whole-image equalization. A size mismatch leaves it untouched.
void apply_equalize(std::vector<Vec3>& image, int width, int height);

} // namespace whale::equalize


// ==== vibrance (merged into PostReference.h) ====

// Vibrance: saturation that protects the already-vivid.
//
// Plain saturation multiplies every pixel's saturation by the same
// factor, so skies blow out while skin stays dull. Vibrance instead
// scales each pixel's HSL saturation by 1 + amount * (1 - S): muted
// colours (small S) receive nearly the full boost, saturated colours
// barely move, and greys (S = 0) are untouched at any amount. Negative
// amounts desaturate uniformly (scale clamps at 0).
//
// The HSL conversions are exposed because every saturation-adjacent
// tool (grading, picking, palette work) ends up needing them.



namespace whale::vibrance {

struct Hsl {
    f32 hue = 0.0f;        // [0, 360)
    f32 saturation = 0.0f; // [0, 1]
    f32 lightness = 0.0f;  // [0, 1]
};

[[nodiscard]] Hsl rgb_to_hsl(const Vec3& color);
[[nodiscard]] Vec3 hsl_to_rgb(const Hsl& hsl);

// Vibrance-adjusted colour. `amount` > 0 boosts muted colour, < 0
// desaturates toward grey; the result's HSL saturation is
// clamp01(S * (1 + amount * (1 - S))) for amount >= 0 and
// clamp01(S * (1 + amount)) for amount < 0.
[[nodiscard]] Vec3 apply_vibrance(const Vec3& color, f32 amount);

// Whole-buffer pass. A size mismatch leaves the buffer untouched.
void apply_vibrance_image(std::vector<Vec3>& image, int width, int height, f32 amount);

} // namespace whale::vibrance


// ==== wash (merged into PostReference.h) ====

// Wash: the classic Kuwahara filter, the painterly post effect that turns
// noisy gradients into flat watercolor regions with intact edges.
//
// For every pixel the filter looks at the four square quadrants anchored
// at that pixel (top-left, top-right, bottom-left, bottom-right, each
// (radius+1) x (radius+1) texels, centre texel shared). Each quadrant is
// scored by its per-channel variance summed over RGB; the output is the
// mean of the most uniform quadrant. Flat areas therefore flatten to
// their local mean, while at an edge the quadrant that stays on one side
// wins outright — edges survive where a box blur would smear them.
//
// Coordinates clamp at the image borders. The filter works on a snapshot
// of the input (quadrant statistics never see already-filtered pixels),
// which keeps the result independent of traversal order.



namespace whale::wash {

// Filtered value at (x, y) of a row-major image. x/y clamp into range; an
// empty image or a size mismatch yields black. radius < 1 yields the
// source pixel itself.
[[nodiscard]] Vec3 kuwahara_pixel(const std::vector<Vec3>& image, int width, int height, int x,
                                  int y, int radius);

// Filters the whole buffer in place from a snapshot. A size mismatch or
// radius < 1 leaves the image untouched.
void kuwahara_filter(std::vector<Vec3>& image, int width, int height, int radius);

} // namespace whale::wash


// ==== parchment (merged into PostReference.h) ====

// Parchment: JSON documents as plain values — parse strictly, write back
// faithfully.
//
// Value is a self-owning tree (null/bool/number/string/array/object) with
// object entries kept in document order. parse() implements the JSON
// grammar strictly: numbers may not have leading zeros, strings reject
// unescaped control characters and lone surrogates, and trailing garbage
// after the top-level value is an error carrying the byte offset.
// Duplicate object keys keep the last value (at the first key's position).
// Numbers are f64; integral values within the exact-integer range
// serialize without a decimal point, everything else uses the shortest
// round-trip representation. Serialization is compact by default, or
// pretty-printed with an indent step when one is given.



namespace whale::parchment {

enum class Kind : u8 {
    Null = 0,
    Bool,
    Number,
    String,
    Array,
    Object,
};

class Value {
public:
    using Array = std::vector<Value>;
    using Object = std::vector<std::pair<std::string, Value>>;

    Value() = default;

    [[nodiscard]] static Value null() { return Value{}; }
    [[nodiscard]] static Value boolean(bool value) { return Value(value); }
    [[nodiscard]] static Value number(f64 value) { return Value(value); }
    [[nodiscard]] static Value string(std::string value) { return Value(std::move(value)); }
    [[nodiscard]] static Value array(Array value) { return Value(std::move(value)); }
    [[nodiscard]] static Value object(Object value) { return Value(std::move(value)); }

    [[nodiscard]] Kind kind() const {
        switch (storage_.index()) {
            case 0: return Kind::Null;
            case 1: return Kind::Bool;
            case 2: return Kind::Number;
            case 3: return Kind::String;
            case 4: return Kind::Array;
            default: return Kind::Object;
        }
    }

    [[nodiscard]] bool is_null() const { return kind() == Kind::Null; }
    [[nodiscard]] bool is_bool() const { return kind() == Kind::Bool; }
    [[nodiscard]] bool is_number() const { return kind() == Kind::Number; }
    [[nodiscard]] bool is_string() const { return kind() == Kind::String; }
    [[nodiscard]] bool is_array() const { return kind() == Kind::Array; }
    [[nodiscard]] bool is_object() const { return kind() == Kind::Object; }

    [[nodiscard]] bool as_bool() const { return std::get<bool>(storage_); }
    [[nodiscard]] f64 as_number() const { return std::get<f64>(storage_); }
    [[nodiscard]] const std::string& as_string() const { return std::get<std::string>(storage_); }
    [[nodiscard]] const Array& as_array() const { return std::get<Array>(storage_); }
    [[nodiscard]] const Object& as_object() const { return std::get<Object>(storage_); }

    // Array append; false for other kinds.
    bool push(Value value);
    // Object insert-or-replace (keeps the first position on replace);
    // false for other kinds.
    bool set(std::string key, Value value);
    // Object lookup; nullptr when absent or not an object.
    [[nodiscard]] const Value* find(std::string_view key) const;
    [[nodiscard]] Value* find(std::string_view key);

    bool operator==(const Value& other) const;
    bool operator!=(const Value& other) const { return !(*this == other); }

private:
    using Storage = std::variant<std::monostate, bool, f64, std::string, Array, Object>;

    explicit Value(bool value) : storage_(value) {}
    explicit Value(f64 value) : storage_(value) {}
    explicit Value(std::string value) : storage_(std::move(value)) {}
    explicit Value(Array value) : storage_(std::move(value)) {}
    explicit Value(Object value) : storage_(std::move(value)) {}

    Storage storage_;
};

enum class ErrorCode : u8 {
    None = 0,
    UnexpectedEnd,
    UnexpectedChar,
    InvalidNumber,
    InvalidString,
    InvalidEscape,
    LoneSurrogate,
    ControlChar,
    TooDeep,
    TrailingData,
};

struct Error {
    ErrorCode code = ErrorCode::None;
    usize offset = 0;

    [[nodiscard]] bool ok() const { return code == ErrorCode::None; }
};

inline constexpr u32 kMaxParseDepth = 256;

// Parses one complete JSON document. std::nullopt (with `error` set when
// given) on any grammar violation.
[[nodiscard]] std::optional<Value> parse(std::string_view text, Error* error = nullptr);

// Compact serialization (indent_step 0), or pretty with `indent_step`
// spaces per level when > 0.
[[nodiscard]] std::string serialize(const Value& value, int indent_step = 0);

} // namespace whale::parchment


// ==== bayer (merged into PostReference.h) ====

// Bayer: ordered dithering, the classic way to hide banding by trading it
// for a fine, regular grain.
//
// A Bayer threshold matrix permutes 0..n^2-1 over an n x n tile so that
// thresholds are as evenly spread as possible (every prefix forms a
// dispersed-dot pattern). Comparing a pixel's value against the tile's
// growing threshold breaks smooth gradients into a stipple whose local
// average still matches the original tone — banding disappears into
// texture the eye accepts, which is exactly what flat NPR gradients and
// retro palettes need.
//
// threshold_at returns the tile value normalized into (0, 1) cell-centre
// style: (rank + 0.5) / n^2. dithered_quantize offsets a value by
// (threshold - 0.5) / (levels - 1) before rounding to `levels` steps, so
// at mid-grey exactly half the tile rounds up. Matrix sizes are powers of
// two from 2 to 16; anything else falls back to 4.



namespace whale::bayer {

// Normalized Bayer threshold in (0, 1) for pixel (x, y) of a
// `matrix_size` x `matrix_size` tile. Negative coordinates wrap.
[[nodiscard]] f32 threshold_at(int x, int y, int matrix_size);

// Quantizes `value` to `levels` steps after a threshold dither offset.
// levels < 2 is the identity (input saturated); value saturates to [0, 1].
[[nodiscard]] f32 dithered_quantize(f32 value, int levels, f32 threshold);

// Per-channel dithered posterization in linear space. A size mismatch
// leaves the buffer untouched.
void apply_dithered_posterize(std::vector<Vec3>& image, int width, int height, int levels,
                              int matrix_size = 8);

} // namespace whale::bayer


// ==== emboss (merged into PostReference.h) ====

// Emboss: relief shading from a flat image, built on a tiny convolution.
//
// apply_convolution runs any 3x3 kernel (row-major, centre last-ish at
// index 4) with scale and bias, edges clamped, from a snapshot:
//   out = saturate(sum_k kernel[k] * neighbour[k] * scale + bias)
// per channel. Identity, sharpen, laplacian, and blur kernels all ride
// on it.
//
// emboss_kernel builds the classic directional emboss from a light
// direction: for each neighbour offset o (8 around the centre),
//   w(o) = -strength * dot(normalize(o), light_dir) / |o|
// and the centre tap is 0. The kernel is antisymmetric (weights sum to
// zero), so flat areas come out at exactly the bias (mid-grey relief
// background) and only slopes cast light/shadow — the bas-relief look.
// Diagonal neighbours weigh 1/sqrt(2) of axial ones through the /|o|
// term. apply_emboss is the convenience form.



namespace whale::emboss {

using Kernel3 = std::array<f32, 9>;

// Directional emboss kernel for a light at `angle_radians` in image
// space (0 = from the right, positive rotates toward increasing y/down),
// scaled by `strength`. Weights sum to zero by construction.
[[nodiscard]] Kernel3 emboss_kernel(f32 angle_radians, f32 strength);

// Convolution sample at (x, y) with clamped coordinates.
[[nodiscard]] Vec3 convolve_pixel(const std::vector<Vec3>& image, int width, int height, int x,
                                  int y, const Kernel3& kernel, f32 scale, f32 bias);

// Whole-image convolution. A size mismatch leaves the buffer untouched.
void apply_convolution(std::vector<Vec3>& image, int width, int height, const Kernel3& kernel,
                       f32 scale, f32 bias);

// Relief pass: emboss_kernel(angle, strength) with a mid-grey bias.
void apply_emboss(std::vector<Vec3>& image, int width, int height, f32 angle_radians,
                  f32 strength, f32 bias = 0.5f);

} // namespace whale::emboss


// ==== eclipse (merged into PostReference.h) ====

// Eclipse: solarization, the darkroom accident turned style.
//
// A print exposed twice (or a film pulled mid-development) inverts its
// highlights: tones above a threshold wrap back down through mid-grey
// into negative colours. Per channel the curve is the identity below the
// threshold and (1 - v) above it — continuous at the threshold only when
// threshold = 0.5, deliberately discontinuous otherwise, which is where
// the signature hard contour lines come from.
//
// `amount` blends between the original and the solarized value for a
// controllable dose. Thresholds clamp to [0, 1] (1 = classic full
// negative per channel edge case: only pure white stays put) and inputs
// saturate; non-finite reads as zero.



namespace whale::eclipse {

// One channel: v below threshold, 1 - v at/above it, blended by amount.
[[nodiscard]] f32 solarize_value(f32 value, f32 threshold, f32 amount = 1.0f);

// Per-channel solarization of a colour.
[[nodiscard]] Vec3 solarize_color(const Vec3& color, f32 threshold, f32 amount = 1.0f);

// Whole-buffer pass. A size mismatch leaves the buffer untouched.
void apply_solarize(std::vector<Vec3>& image, int width, int height, f32 threshold,
                    f32 amount = 1.0f);

} // namespace whale::eclipse


// ==== umbra (merged into PostReference.h) ====

// Umbra: how soft a shadow edge should be, from geometry alone.
//
// A point light casts razor shadows; an area light of radius R casts a
// penumbra whose width grows with the gap between blocker and receiver
// and shrinks to zero at contact:
//
//   penumbra = R * (receiver_distance - blocker_distance) / blocker_distance
//
// This is the contact-hardening relation shadow systems use to widen
// their PCF kernels exactly where the geometry says edges must soften —
// tight and dark at contact, broad and faint further away — instead of
// one constant blur everywhere. Distances are along the light direction
// in any consistent unit; the width comes back in that same unit.
//
// Degenerate geometry (blocker at or behind the receiver, non-positive
// distances, non-finite input) reads as a hard shadow: width zero.


namespace whale::umbra {

// World-space penumbra width for a light disc of `light_radius` whose
// shadow is cast by a blocker at `blocker_distance` onto a receiver at
// `receiver_distance` (distances from the light, along its direction).
[[nodiscard]] f32 penumbra_width(f32 light_radius, f32 blocker_distance, f32 receiver_distance);

// Normalized softness in [0, 1]: penumbra_width scaled by `max_width`.
// Useful directly as a PCF kernel scale or a blur strength.
[[nodiscard]] f32 shadow_softness(f32 light_radius, f32 blocker_distance, f32 receiver_distance,
                                  f32 max_width);

// Penumbra width expressed in texels of `texel_world_size`. A
// non-positive texel size returns the width unchanged.
[[nodiscard]] f32 shadow_radius_texels(f32 penumbra_world, f32 texel_world_size);

// Scales a unit PCF tap offset by a radius in texels.
[[nodiscard]] Vec2 scaled_tap_offset(Vec2 tap_offset, f32 radius_texels);

} // namespace whale::umbra


// ==== sumi (merged into PostReference.h) ====

// Sumi: ink edges drawn from the image itself.
//
// The renderer's outline pass finds depth/normal discontinuities. Sumi
// complements it on the colour side: a Sobel gradient over luminance
// marks where tones change inside the picture — brush edges, cel-shadow
// borders, silhouette against sky — and the apply step pulls those pixels
// toward an ink colour at their own brightness, so the edge reads as ink
// laid over the painting rather than a black outline stamped on top.
//
// edge_strength returns the Sobel magnitude scaled by 1/4 (a full 0->1
// step edge responds 1.0 before clamping). apply_ink_edges blends each
// pixel toward ink * luminance(pixel) by clamp(strength * scale), from a
// snapshot of the input. Coordinates clamp at the borders; a size
// mismatch leaves the image untouched.



namespace whale::sumi {

// Per-pixel Sobel magnitude over luminance, scaled by 1/4. Empty on a
// size mismatch.
[[nodiscard]] std::vector<f32> edge_strength(const std::vector<Vec3>& image, int width, int height);

// Darkens edges toward `ink` at the pixel's own luminance:
//   out = mix(pixel, ink * luminance(pixel), clamp01(strength * scale))
void apply_ink_edges(std::vector<Vec3>& image, int width, int height, const Vec3& ink, f32 scale);

} // namespace whale::sumi


// ==== ukiyo (merged into PostReference.h) ====

// Ukiyo: the shading vocabulary of anime/toon rendering, as plain functions
// over cosines (the renderer evaluates the same terms per fragment).
//
// The look rests on a few decisions this module encodes once:
//
//  - Light wraps. A wrap term softens the terminator so shadowed forms keep
//    readable silhouettes instead of going black at NdotL = 0.
//  - Brightness is banded. The lit range is quantized into a few flat
//    steps; softness widens each step edge into a short smooth ramp so
//    bands can still slide naturally over curved forms.
//  - Shadow is coloured, not just darker. The darkest band multiplies by a
//    cool shadow tint rather than by neutral grey.
//  - Specular is a shape, not a falloff: a hardened cel band that exists
//    only inside the lit bands.
//  - Rim light is added at silhouettes, independent of the diffuse bands.
//  - Outlines keep a constant screen width: the world-space offset grows
//    linearly with distance and with the vertical field of view.
//
// Every input is sanitized (non-finite reads as zero, cosines saturate,
// counts and ranges clamp), so a stray NaN degrades to a flat tone instead
// of poisoning the frame.


namespace whale::ukiyo {

// Wrapped diffuse term: (NdotL + wrap) / (1 + wrap), saturated. wrap is
// clamped to [0, 1]; 0 is the plain Lambert cosine.
[[nodiscard]] f32 wrap_dot(f32 ndl, f32 wrap);

// Quantizes x in [0, 1] into `bands` flat levels (0 and 1 are always
// levels when bands >= 2). `softness` in [0, 0.5] widens the transition at
// each midpoint between levels; 0 is a hard step. bands < 1 behaves as 1
// (a single soft step at the centre).
[[nodiscard]] f32 banded(f32 x, int bands, f32 softness);

// Gooch two-tone shading: blends a cool shadow tint into a warm lit tint by
// t = (NdotL + 1) / 2, then multiplies by albedo. The tints are the
// multipliers themselves (a cool tint below 1.0 in red, say, reads blue).
[[nodiscard]] Vec3 gooch_shading(const Vec3& albedo, f32 ndl, const Vec3& cool_tint,
                                 const Vec3& warm_tint);

// Fresnel-style rim factor: (1 - NdotV)^power, saturated. Zero facing the
// viewer, one at the silhouette.
[[nodiscard]] f32 rim_factor(f32 ndv, f32 power);

// Cel specular band: pow(NdotH, exponent) pushed through a soft threshold
// at 0.5. `softness` in [0, 1] is the threshold edge width.
[[nodiscard]] f32 cel_specular_factor(f32 ndh, f32 exponent, f32 softness);

// World-space outline offset that keeps `outline_width_px` of screen width
// at `distance`, for a vertical field of view and viewport height in
// pixels: width_px * 2 * distance * tan(fov/2) / height_px.
[[nodiscard]] f32 outline_offset(f32 distance, f32 vertical_fov_radians, f32 viewport_height_px,
                                 f32 outline_width_px);

struct ToonLight {
    Vec3 color{1.0f, 1.0f, 1.0f};
    // Multiplication tint of the darkest band (the coloured shadow).
    Vec3 shadow_tint{0.35f, 0.38f, 0.55f};
    f32 wrap = 0.0f;
    int bands = 2;
    f32 band_softness = 0.05f;
    Vec3 specular_color{0.0f, 0.0f, 0.0f};
    f32 specular_exponent = 32.0f;
    f32 specular_softness = 0.08f;
    Vec3 rim_color{0.0f, 0.0f, 0.0f};
    f32 rim_power = 3.0f;
    f32 rim_strength = 0.0f;
};

// Full toon sum for one light: banded, tinted diffuse plus the cel specular
// band (gated by the diffuse band so highlights never float in shadow)
// plus rim light at the silhouette.
[[nodiscard]] Vec3 shade_toon(const Vec3& albedo, const ToonLight& light, f32 ndl, f32 ndv, f32 ndh);

} // namespace whale::ukiyo


// ==== spectrum (merged into PostReference.h) ====

// Spectrum: gradient-map toning — replace luminance with a colour ramp.
//
// The classic Photoshop-style move: every pixel's luminance indexes a
// multi-stop gradient (shadow colour -> midtone -> highlight), so a
// grayscale ramp or a duotone poster falls out of any photo by choosing
// stops. Stops may be given in any order (evaluation sorts a copy);
// positions clamp to [0, 1] and colours saturate per channel. An empty
// stop list evaluates to black; a single stop is a flat tint.
//
// apply_gradient_map blends the mapped colour with the (saturated)
// original by `intensity` for partial toning.



namespace whale::spectrum {

struct Stop {
    f32 position = 0.0f; // luminance position in [0, 1] (clamped)
    Vec3 color{0.0f, 0.0f, 0.0f};
};

// Ramp colour at luminance `t` (clamped to [0, 1]); piecewise-linear
// between neighbouring stops after sorting by position.
[[nodiscard]] Vec3 eval_gradient(std::span<const Stop> stops, f32 t);

// Whole-buffer gradient map by Rec.709 luminance. A size mismatch leaves
// the buffer untouched.
void apply_gradient_map(std::vector<Vec3>& image, int width, int height,
                        std::span<const Stop> stops, f32 intensity = 1.0f);

} // namespace whale::spectrum

