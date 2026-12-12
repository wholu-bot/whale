#pragma once

#include "whale/core/Config.h"
#include "whale/math/Vec.h"
#include "whale/renderer/ColorPipeline.h"
#include "whale/renderer/OutlineEdge.h"

#include <array>
#include <filesystem>
#include <span>
#include <string>
#include <string_view>
#include <functional>

// Versioned style profile asset. One renderer core, several authored looks: the profile selects
// the shading model, display transform, grading, outline response and toon ramp by data, so the
// PBR and stylized paths share the same pipeline.
//
// The data model and all parsers are CPU-only (no RHI, no windowing, no ImGui). The sample and a
// future editor call resolve_style_profile() (or StyleProfileController) and push the resulting
// scalar block into the existing tonemap, grading, outline and material uniforms.
namespace whale::renderer {

// v2 adds `outline_mode` (off/depth/stencil/both) and reads v1 files unchanged: a
// v1 profile without the key derives depth when outline is on and off otherwise.
inline constexpr u32 kStyleProfileVersion = 2;
inline constexpr u32 kStyleProfileMinVersion = 1;

// Small authored ramp. Stops are uniformly spaced over NdotL in [0,1]; the sample expands them
// to the 256-texel GPU LUT. Eight stops are enough for the three- and four-band looks while
// staying readable in a text file.
inline constexpr u32 kStyleRampStops = 8;

enum class ShadingModel : u32 {
    Pbr = 0,
    Toon = 1,
    Hybrid = 2,
};

enum class StyleHairMode : u32 {
    Off = 0,
    Strand = 1,
    Card = 2,
};

enum class StyleEyeMode : u32 {
    Off = 0,
    ParallaxIris = 1,
};

// Material feature bits use the renderer material-flag positions so a profile can be ORed into
// MaterialUniforms::flags without a second translation table. The header deliberately does not
// include Material.h, which would pull the RHI into this CPU-only asset.
enum StyleMaterialFeature : u32 {
    StyleMaterialToon = 1u << 6,
    StyleMaterialHair = 1u << 7,
    StyleMaterialSkin = 1u << 8,
    StyleMaterialEye = 1u << 10,
    // Continuous GGX specular on top of the cel ramp. Used by the hybrid profile.
    StyleMaterialPbrSpecular = 1u << 12,
};

inline constexpr u32 kStyleMaterialFeatureAll =
    StyleMaterialToon | StyleMaterialHair | StyleMaterialSkin | StyleMaterialEye | StyleMaterialPbrSpecular;

struct StyleProfile {
    u32 version = kStyleProfileVersion;
    // Short author-facing id, also the file stem for an exported profile.
    std::string name = "custom";

    ShadingModel shading_model = ShadingModel::Pbr;

    // Display transform.
    color::TonemapOperator tonemap = color::TonemapOperator::Aces;
    f32 exposure = 1.0f;
    f32 white_point = 1.0f;

    // Grading. `tint` is a per-channel multiplier (white balance) and is applied before gamma.
    f32 grade_exposure = 1.0f;
    f32 grade_contrast = 1.0f;
    f32 grade_saturation = 1.0f;
    f32 grade_gamma = 1.0f;
    f32 grade_gain = 1.0f;
    Vec3 grade_tint{1.0f, 1.0f, 1.0f};

    // Screen-space outline. The depth threshold is the relative linear-depth change that starts
    // an edge; the normal threshold gates the reconstructed-normal crease term. `outline_mode`
    // selects the depth edge, the per-object object-mask ("stencil") dilation, or both.
    bool outline_enabled = false;
    OutlineMode outline_mode = OutlineMode::Off;
    f32 outline_width = 2.0f;
    Vec3 outline_color{0.035f, 0.025f, 0.045f};
    f32 outline_depth_threshold = 0.05f;
    f32 outline_normal_threshold = 0.35f;

    // Non-decreasing cel ramp over NdotL. Plateaus are intentional (hard bands).
    std::array<f32, kStyleRampStops> toon_ramp{0.00f, 0.14f, 0.29f, 0.43f, 0.57f, 0.71f, 0.86f, 1.00f};

    // Shadow band tint and the ramp's band hardness (0 = smooth, 1 = stepped). SSS scale is the
    // skin tint blend weight; hair/eye modes select the corresponding material sub-path.
    Vec3 shadow_tint{0.35f, 0.40f, 0.55f};
    f32 shadow_banding = 0.0f;
    f32 sss_scale = 1.0f;
    StyleHairMode hair_mode = StyleHairMode::Off;
    StyleEyeMode eye_mode = StyleEyeMode::Off;

    // Renderer material feature mask (StyleMaterialFeature bits).
    u32 material_features = 0;
};

// Flattened, validated values ready to copy into the existing passes. `material_flags` is the
// feature mask above; `hash` is the deterministic FNV-1a of the canonical serialized profile.
struct StyleProfileUniforms {
    u32 version = kStyleProfileVersion;
    ShadingModel shading_model = ShadingModel::Pbr;

    color::TonemapOperator tonemap = color::TonemapOperator::Aces;
    f32 exposure = 1.0f;
    f32 white_point = 1.0f;

    f32 grade_exposure = 1.0f;
    f32 grade_contrast = 1.0f;
    f32 grade_saturation = 1.0f;
    f32 grade_gamma = 1.0f;
    f32 grade_gain = 1.0f;
    Vec3 grade_tint{1.0f, 1.0f, 1.0f};

    bool outline_enabled = false;
    OutlineMode outline_mode = OutlineMode::Off;
    f32 outline_width = 2.0f;
    Vec3 outline_color{0.035f, 0.025f, 0.045f};
    f32 outline_depth_threshold = 0.05f;
    f32 outline_normal_threshold = 0.35f;

    std::array<f32, kStyleRampStops> toon_ramp{};
    Vec3 shadow_tint{0.35f, 0.40f, 0.55f};
    f32 shadow_banding = 0.0f;
    f32 sss_scale = 1.0f;

    StyleHairMode hair_mode = StyleHairMode::Off;
    StyleEyeMode eye_mode = StyleEyeMode::Off;

    u32 material_flags = 0;
    u32 hash = 0;
};

[[nodiscard]] std::string_view shading_model_name(ShadingModel model);
[[nodiscard]] std::string_view style_tonemap_key(color::TonemapOperator op);
[[nodiscard]] std::string_view style_hair_mode_name(StyleHairMode mode);
[[nodiscard]] std::string_view style_eye_mode_name(StyleEyeMode mode);

[[nodiscard]] bool parse_shading_model(std::string_view text, ShadingModel& out);
[[nodiscard]] bool parse_style_tonemap(std::string_view text, color::TonemapOperator& out);
[[nodiscard]] bool parse_style_hair_mode(std::string_view text, StyleHairMode& out);
[[nodiscard]] bool parse_style_eye_mode(std::string_view text, StyleEyeMode& out);

// Range, enum, version, ramp-monotonicity and feature-mask checks. On failure `error` explains the
// offending field; nothing is silently clamped.
[[nodiscard]] bool validate_style_profile(const StyleProfile& profile, std::string* error = nullptr);

// `.whalestyle` key=value text. Unknown, duplicate and malformed keys are rejected with the line
// number. `version` is required; every other key defaults to StyleProfile's defaults.
[[nodiscard]] bool parse_style_profile(std::string_view text, StyleProfile& out,
                                       std::string* error = nullptr);
[[nodiscard]] std::string serialize_style_profile(const StyleProfile& profile);

[[nodiscard]] bool load_style_profile(const std::filesystem::path& path, StyleProfile& out,
                                      std::string* error = nullptr);
[[nodiscard]] bool save_style_profile(const std::filesystem::path& path, const StyleProfile& profile,
                                      std::string* error = nullptr);

// Built-ins ship in the binary, so `--style anime` never needs a file. The returned pointer is
// null for an unknown name; callers that accept a path use load_style_profile_or_builtin().
[[nodiscard]] const StyleProfile* find_builtin_style_profile(std::string_view name);
[[nodiscard]] std::span<const StyleProfile> builtin_style_profiles();

[[nodiscard]] bool load_style_profile_or_builtin(std::string_view name_or_path, StyleProfile& out,
                                                 std::string* error = nullptr);

[[nodiscard]] StyleProfileUniforms resolve_style_profile(const StyleProfile& profile);

// Deterministic across runs and machines: FNV-1a 32 over the canonical serialized text.
[[nodiscard]] u32 style_profile_hash(const StyleProfile& profile);

// Small runtime holder for the sample and editor. Invalid profiles are rejected and leave the
// previous state untouched.
class StyleProfileController {
public:
    StyleProfileController() = default;

    [[nodiscard]] bool set(const StyleProfile& profile, std::string* error = nullptr);
    [[nodiscard]] bool set_builtin(std::string_view name, std::string* error = nullptr);
    [[nodiscard]] bool load(const std::filesystem::path& path, std::string* error = nullptr);

    [[nodiscard]] bool active() const { return active_; }
    [[nodiscard]] const StyleProfile& profile() const { return profile_; }
    [[nodiscard]] const StyleProfileUniforms& uniforms() const { return uniforms_; }

private:
    StyleProfile profile_{};
    StyleProfileUniforms uniforms_{};
    bool active_ = false;
};

} // namespace whale::renderer

// ==== matcap (merged into StyleProfile.h) ====

// Matcap: shaded "material capture" balls faked onto a surface.
//
// A matcap texture is a photograph (or render) of a sphere under studio
// lighting; sampling it with the right 2D coordinates sells a whole
// lighting rig for one texture fetch. Three classic coordinate choices are
// provided:
//
//  - sphere_uv: the view-space normal's xy, remapped to [0, 1]. The direct
//    mapping — what you see on the capture ball is what the surface shows.
//  - half_vector_uv: the half-vector between the normal and the view
//    direction, expressed in a caller-supplied tangent frame. Frames the
//    capture around the highlight instead of the silhouette centre.
//  - reflection_uv: the view-space reflection vector's xy. The capture
//    behaves like a mirrored environment ball.
//
// All three land inside the unit disc centred on (0.5, 0.5) and degrade to
// the disc centre for degenerate input. sample_bilinear then filters a
// capture image on the CPU (texel-centre convention, clamped edges), and
// shade_matcap combines mapping + sampling + tint in one call.


namespace whale::matcap {

// A borrowed row-major RGB image; row 0 is v = 0. pixels may be null.
struct Image {
    const Vec3* pixels = nullptr;
    int width = 0;
    int height = 0;
};

// View-space normal (need not be normalized) -> sphere-mapping UV.
[[nodiscard]] Vec2 sphere_uv(const Vec3& view_normal);

// Half-vector between `normal` and `view_dir` (direction toward the
// viewer), projected onto tangent/bitangent -> UV. Degenerate frames or
// directions return the disc centre {0.5, 0.5}.
[[nodiscard]] Vec2 half_vector_uv(const Vec3& normal, const Vec3& view_dir, const Vec3& tangent,
                                  const Vec3& bitangent);

// Reflection of the view direction about `view_normal`, both in view space
// -> UV via the same disc mapping.
[[nodiscard]] Vec2 reflection_uv(const Vec3& view_normal, const Vec3& view_dir);

// Bilinear sample with texel-centre UVs and clamped edges. An empty image
// samples as black.
[[nodiscard]] Vec3 sample_bilinear(const Image& image, Vec2 uv);

// tint * capture sampled at sphere_uv(view_normal).
[[nodiscard]] Vec3 shade_matcap(const Image& capture, const Vec3& view_normal, const Vec3& tint);

} // namespace whale::matcap


// ==== triplanar (merged into StyleProfile.h) ====

// Triplanar: texture mapping for geometry that has no good UVs.
//
// The surface point is projected onto the three axis planes (world XY, YZ,
// ZX), each plane sampled from the same texture, and the three results
// are blended by weights derived from the normal:
//
//   w_i = |n_i|^sharpness / sum_j |n_j|^sharpness
//
// A face pointing up (+Y) therefore reads almost entirely from the XZ
// projection, diagonal faces blend, and no seam ever needs authoring —
// the standard trick for terrain, rock, and cliff faces. `sharpness`
// trades blend width against projection stretching: 1 is broad and soft,
// ~4-8 keeps faces crisp with narrow transition bands.
//
// sample_triplanar takes a sampler callback (axis: 0 = YZ camera plane
// i.e. the X facing projection with coords (z, y), 1 = (x, z), 2 = (x, y);
// u, v already scaled by `scale`) so the module stays renderer-agnostic.
// A degenerate normal falls back to equal weights.



namespace whale::triplanar {

using Sampler = std::function<Vec3(int axis, f32 u, f32 v)>;

// Normalized blend weights (|nx|^s, |ny|^s, |nz|^s) / sum, in (x, y, z)
// axis order matching the sampler axes. Sharpness clamps to [0, 32].
[[nodiscard]] Vec3 triplanar_weights(const Vec3& normal, f32 sharpness);

// Blended sample at a world position. `scale` multiplies world coords
// into UV space per axis as documented above.
[[nodiscard]] Vec3 sample_triplanar(const Vec3& normal, const Vec3& world_position, f32 scale,
                                    f32 sharpness, const Sampler& sampler);

} // namespace whale::triplanar


// ==== velvet (merged into StyleProfile.h) ====

// Velvet: roughness that knows how blurry the normals got.
//
// A normal map sampled over a large footprint averages many different
// normals. Feeding the *mean* normal into a sharp GGX lobe is wrong twice:
// the highlight stays mirror-tight (sparkle) and carries energy those
// scattered microfacets never had. Toksvig-style filtering fixes both by
// measuring the normal variance inside the footprint:
//
//   variance     = 1 - |mean_normal|^2     (mean of *unit* normals, mip)
//   alpha'^2     = alpha^2 + variance * (1 - alpha^2),  alpha = roughness^2
//   attenuation  = alpha^2 / alpha'^2
//
// Widening the lobe by the variance and scaling its peak by the same
// factor keeps the highlight's energy roughly where the scattered
// microfacets put it. Variance 0 is the identity. Inputs sanitize like
// the other shading helpers.


namespace whale::velvet {

// Variance of unit normals whose (unrenormalized) mean is `mean_normal`:
// clamp01(1 - |mean|^2). A constant normal field has |mean| = 1 and
// variance 0; a fully scattered field averages toward 0 and variance 1.
[[nodiscard]] f32 variance_from_mean_normal(const Vec3& mean_normal);

// Roughness widened by `variance` (clamped to [0, 1]).
[[nodiscard]] f32 filtered_roughness(f32 roughness, f32 variance);

// Peak attenuation paired with the widened lobe, in [0, 1]: multiply the
// specular term evaluated at filtered_roughness by this factor.
[[nodiscard]] f32 specular_attenuation(f32 roughness, f32 variance);

} // namespace whale::velvet


// ==== lustre (merged into StyleProfile.h) ====

// Lustre: diffuse reflectance models, from the plain Lambert term to the
// rough-surface models used by film and physically based renderers.
//
// Three models are provided, all returning a BRDF value (multiply by the
// incoming radiance and by NdotL for outgoing light):
//
//  - Lambert: albedo / pi. The flat, perfectly diffuse ideal.
//  - Burley (Disney diffuse): Lambert modulated by a retroreflective
//    Schlick-like factor. As roughness grows, grazing view/light pairs get
//    progressively brighter — the pale rim real rough surfaces show. The
//    renderer baseline in PbrMath is Lambert-only; this is the missing lobe.
//  - Oren-Nayar: the classic rough-surface model. The writers' sigma is a
//    standard-deviation slope angle in radians; the term depends on the
//    azimuth difference between view and light, so it needs the direction
//    vectors, not just their cosines with the normal.
//
// All inputs are sanitized the way the renderer's shading helpers sanitize
// theirs: non-finite values read as zero, cosines saturate into [0, 1], and
// roughness clamps into [0, 1] (except Oren-Nayar's sigma, see its note).


namespace whale::lustre {

enum class DiffuseModel : u8 {
    Lambert = 0,
    Burley,
    OrenNayar,
};

// Lambert BRDF: albedo / pi.
[[nodiscard]] Vec3 lambert(const Vec3& albedo);

// Burley/Disney diffuse BRDF from cosines only.
//   fd90    = 0.5 + 2 * roughness^2 * HdotV^2
//   Fd      = mix(1, fd90, (1 - NdotL)^5) * mix(1, fd90, (1 - NdotV)^5)
//   result  = albedo * Fd / pi
// At normal incidence (NdotL = NdotV = 1) this is exactly Lambert; toward
// grazing angles the retroreflective factor lifts it above Lambert.
[[nodiscard]] Vec3 burley(const Vec3& albedo, f32 roughness, f32 ndv, f32 ndl, f32 hdv);

// Oren-Nayar BRDF. `sigma` is the slope standard deviation in radians
// (non-finite reads as 0, negative clamps to 0; values past ~1.5 rad are
// accepted but the model stops being meaningful there). Directions need
// not be normalized; a degenerate direction yields zero. Sigma 0 reduces
// exactly to Lambert.
[[nodiscard]] Vec3 oren_nayar(const Vec3& albedo, f32 sigma, const Vec3& normal, const Vec3& view,
                              const Vec3& light);

// Vector-form dispatch: derives the cosines (and, for Oren-Nayar, the
// azimuth term) from the directions. `roughness` is clamped [0, 1] here;
// for OrenNayar it is mapped sigma = roughness * pi / 2 inside the call, so
// roughness 1 is the roughest meaningful slope.
[[nodiscard]] Vec3 evaluate_diffuse(DiffuseModel model, const Vec3& albedo, f32 roughness,
                                    const Vec3& normal, const Vec3& view, const Vec3& light);

} // namespace whale::lustre


// ==== prism (merged into StyleProfile.h) ====

// Prism: thin-film interference tint for coated PBR surfaces.
//
// A transparent film a few hundred nanometres thick splits reflected light
// into two paths that recombine with a wavelength-dependent phase shift,
// so the reflectance spectrum ripples and the coating flashes colour as it
// tilts. This module is a compact approximation of that physics: it samples
// the interference term at three representative wavelengths (650/510/460
// nm), one per colour channel, instead of integrating a full spectrum.
//
// For wavelength lambda the round-trip phase inside the film is
//   phi = 4 * pi * n * d * cos(theta_inside) / lambda
// with Snell refraction at the surface (cos from the incident cosine and
// the film IOR). The channel factor 0.5 + 0.5*cos(phi) is 1 where the two
// paths reinforce and 0 where they cancel; at zero thickness every channel
// is 1 (no film, no tint), which is the neutral anchor of the model.
//
// thin_film_tint returns those per-channel factors. iridescent_f0 blends
// them into a material F0 by `strength` (0 = the plain surface, 1 = full
// film tint), ready to feed a Schlick Fresnel term. Inputs are sanitized:
// non-finite or negative thickness reads as no film, a film IOR at or
// below 1 cannot refract and reads as no film, and cosines saturate.


namespace whale::prism {

// Per-channel interference factors in [0, 1] for a film of `thickness_nm`
// nanometres and index of refraction `ior`, seen at incident cosine
// `cos_theta` against the surface normal (the half-vector cosine a
// microfacet evaluation would use).
[[nodiscard]] Vec3 thin_film_tint(f32 thickness_nm, f32 ior, f32 cos_theta);

// F0 modulated by the film tint: f0 * mix(1, tint, strength), component-wise.
[[nodiscard]] Vec3 iridescent_f0(const Vec3& f0, f32 thickness_nm, f32 ior, f32 cos_theta,
                                 f32 strength);

} // namespace whale::prism


// ==== quartz (merged into StyleProfile.h) ====

// Quartz: the optics of a dielectric interface, without the renderer.
//
//  - reflect_vec / refract_vec: the two geometric laws (mirror reflection
//    and Snell's law), with directions normalized internally. Refraction
//    past the critical angle has no transmitted ray; refract_vec returns
//    the zero vector there, which callers test for to fall back to pure
//    reflection.
//  - fresnel_dielectric: the *exact* unpolarized Fresnel reflectance for
//    an air->medium boundary (the Schlick approximation in PbrMath is the
//    cheap stand-in; this is the closed form to check it against, and the
//    right answer for transmissive materials). Reflectance tends to 1 at
//    grazing incidence; total internal reflection only arises from inside
//    the medium and is reported by refract_vec instead.
//  - cauchy_ior / refract_wavelengths: dispersion. Cauchy's relation
//    n(lambda) = A + B/lambda^2 + C/lambda^4 gives the IOR per wavelength,
//    and refract_wavelengths bends the red/green/blue representatives
//    through the same interface so chromatic fringing falls out directly.
//
// `eta` is n_incident / n_transmitted. IORs clamp to >= 1 (no gain media
// here); cosines saturate; non-finite input reads as zero.



namespace whale::quartz {

// Mirror reflection of `incident` about `normal` (both normalized inside).
[[nodiscard]] Vec3 reflect_vec(const Vec3& incident, const Vec3& normal);

// Snell refraction of `incident` through a surface with the given normal
// (both normalized inside) and index ratio eta = n1 / n2. Returns the zero
// vector on total internal reflection.
[[nodiscard]] Vec3 refract_vec(const Vec3& incident, const Vec3& normal, f32 eta);

// Exact unpolarized dielectric Fresnel reflectance, air (n=1) to a medium
// of index `ior`, at incident cosine `cos_theta` (saturated to [0, 1]).
[[nodiscard]] f32 fresnel_dielectric(f32 ior, f32 cos_theta);

// Cauchy dispersion: n = A + B/lambda^2 + C/lambda^4 with lambda in
// nanometres. B and C default to 0 (achromatic). Result clamps to >= 1;
// a non-positive wavelength degrades to A.
[[nodiscard]] f32 cauchy_ior(f32 a, f32 wavelength_nm, f32 b_nm2 = 0.0f, f32 c_nm4 = 0.0f);

// Refracted directions for the red (650 nm), green (510 nm), and blue
// (460 nm) representatives, entering a medium whose Cauchy coefficients
// describe its dispersion from air. One interface, three rays, rainbow
// fringe included.
[[nodiscard]] std::array<Vec3, 3> refract_wavelengths(const Vec3& incident, const Vec3& normal, f32 a,
                                                      f32 b_nm2, f32 c_nm4);

} // namespace whale::quartz

