#pragma once

// Bulge: the geometry of a microfacet ellipsoid -- its projected area, its
// surface area, the density of the micro-normals a view can see, and the
// drawing of one.
//
// A microfacet distribution can be read as an ellipsoid of *axes*
// `(alpha, alpha, 1)`: the normal direction is the long axis, and the two
// tangent directions are scaled by `alpha`. Every quantity in this module is
// a statement about that ellipsoid, written in terms of `alpha2 = alpha^2`,
// the same squared scale the isotropic normal distribution carries. Zero is
// a needle along the normal, one is a sphere.
//
// The central quantity is the projected area,
//
//     projected_area(a2, NoV) = sqrt(NoV^2 + a2 * (1 - NoV^2)),
//
// the ellipsoid's silhouette area (without a factor of pi) as seen along a
// view whose cosine with the normal is `NoV`. It is more than a silhouette:
// it is the whole-sphere integral of the view-weighted density,
//
//     integral over the whole sphere of saturate(V . M) * D(M.z) d_omega,
//
// with `D` the isotropic GGX density (`whale::renderer::pbr::distribution_ggx`
// -- this module does not carry a second copy of it). The whole sphere, not
// the hemisphere: the part above the horizon, `M.z > 0`, contributes exactly
// `(NoV + projected_area) / 2` for `0 <= NoV <= 1`, and the rest lies below
// it. Confusing the two domains is the easiest way to be wrong here by a
// factor that only shows up at grazing views.
//
// The visible density is built on that integral:
//
//     visible_density(a2, NoV, VoM, NoM)
//         = saturate(VoM) * D(NoM) / projected_area(a2, NoV).
//
// It is normalized over the *whole* sphere -- micro-normals below the
// horizon carry real mass in it -- and its share above the horizon is
// `(NoV + PA) / (2 * PA)`, which is one only on axis or for a sphere. A
// density normalized on the hemisphere instead is this one rescaled by
// `2 * PA / (NoV + PA)`; the two agree on axis and differ by up to a factor
// of two at grazing views, so they must not be interchanged.
//
// `sample_visible` draws from the visible density by stretching the view
// into the ellipsoid's sphere, drawing a cosine-weighted direction about
// the stretched view (a uniform sphere direction reflected through it),
// and unstretching the result. The drawn micro-normal is therefore *not*
// clamped to the hemisphere: off axis, a substantial share of draws cross
// below it, and the reported `pdf` is the visible density of the draw.
//
// `surface_area` is an approximation, and says so: the closed form
//
//     (1 - 1/sqrt(3)) * (2*alpha + 1) + (1 + 1/sqrt(3)) * sqrt(2*a2 + 1)
//
// tracks `(1/pi) * integral of |a . u| over the sphere` -- and, to the same
// accuracy, the whole-sphere integral of the density itself -- to within
// about 2.1 percent for `alpha` in [0, 1] (measured; the worst point is
// near `alpha = 0.15`). It is exact at the needle (2) and the sphere (4).
// It is a usable denominator, not the ellipsoid's true surface area.
//
// `combined_alpha2` widens a material width by a geometric one:
//
//     (g^2 + g*m + m^2) / (1 + g*m + g^2*m^2),   g = sqrt(geo), m = sqrt(mat).
//
// Zero on either side is the identity, one on either side saturates to one,
// and the result never falls below the wider of the two widths: a
// convolution of widths only widens. It is a different widening from the
// single-width variance form used for normal filtering, and the two are
// not interchangeable -- they differ by up to about 0.14 in the middle of
// the domain, which the tests pin.
//
// `diffuse_sphere_factor` is a fitted multiplier in a cosine `t` between
// two directions: `0.115 * (t + 1)^2 + 0.1 * (t + 1)`. It approximates the
// cosine-weighted average of a clamped cosine about a direction at cosine
// `t` -- the hemisphere integral of `saturate(M . L)` against a cosine
// density -- to within about 0.007 *absolutely* over `[-1, 1]` (measured;
// the largest deviation sits near `t = -0.7`, where the values themselves
// are small, so the error must never be read relatively). At `t = 1` the
// fit reads 0.66 against the integral's exact 2/3. Read the input as a
// cosine of unit vectors; anything else is clamped into range first.
//
// Conventions. `alpha2` is clamped to [0, 1] in every function, and zero
// is a legitimate width here (the fitted areas keep their anchors at zero)
// -- but a zero width has no usable density: `visible_density` and the
// sampler's `pdf` read zero, so a caller that needs a density floors its
// width before calling. Non-finite inputs read as zero throughout. The
// axes forms clamp each axis to be non-negative and reduce to the scalar
// forms exactly on `(alpha, alpha, 1)`.

#include "whale/core/Config.h"
#include "whale/math/Vec.h"

namespace whale::bulge {

// The projected area of the `(sqrt(alpha2), sqrt(alpha2), 1)` ellipsoid
// along a view at cosine `no_v` with the normal: the whole-sphere integral
// of the view-weighted density, as above. Even in `no_v`, one on axis and
// for a sphere, `sqrt(alpha2)` edge-on, and `|no_v|` for a needle.
[[nodiscard]] f32 projected_area(f32 alpha2, f32 no_v);

// The same area for a general ellipsoid of the given `axes` along `dir`:
// the length of the componentwise product. On `(alpha, alpha, 1)` this is
// the scalar form above with `no_v = dir.z`, for a unit `dir`.
[[nodiscard]] f32 projected_area(const Vec3& axes, const Vec3& dir);

// The fitted area of the `(sqrt(alpha2), sqrt(alpha2), 1)` ellipsoid: two
// for a needle, four for a sphere, within about 2.1 percent of
// `(1/pi) * integral of |a . u|` in between. See the module note.
[[nodiscard]] f32 surface_area(f32 alpha2);

// The same fit for a general ellipsoid: `(1 - 1/sqrt(3)) * (a.x + a.y + a.z)`
// plus `(1 + 1/sqrt(3)) * |a|`. Reduces to the scalar form on
// `(alpha, alpha, 1)`.
[[nodiscard]] f32 surface_area(const Vec3& axes);

// The density of a visible micro-normal at the given cosines: the GGX
// density at `no_m`, weighted by how much of it the view sees
// (`saturate(vo_m)`) and divided by the projected area at `no_v`. It
// integrates to one over the whole sphere -- including below the horizon
// -- for every `no_v`, and to `(no_v + PA) / (2 * PA)` above it. Zero when
// the view cannot see the normal, and at a needle width.
[[nodiscard]] f32 visible_density(f32 alpha2, f32 no_v, f32 vo_m, f32 no_m);

// One draw from the visible density: the micro-normal, in the tangent
// frame, and its density there.
struct VisibleSample {
    Vec3 micro_normal{0.0f, 0.0f, 1.0f};
    f32 pdf = 0.0f;
};

// Draws a micro-normal from `visible_density` at width `alpha2` for the
// given `view` in the tangent frame (its `z` is `no_v`; it is normalized
// on entry). `e` is a pair of uniform samples in [0, 1). The draw is not
// clamped above the horizon -- off axis it crosses below it -- and `pdf`
// is the visible density of the draw that comes back, so the pair is
// self-consistent. A zero width draws a degenerate normal with `pdf` zero
// (see the module note on flooring widths); a zero or non-finite view
// returns the normal axis with `pdf` zero.
[[nodiscard]] VisibleSample sample_visible(Vec2 e, f32 alpha2, Vec3 view);

// The width left after a geometric width `geo_alpha2` convolves with a
// material width `mat_alpha2`, as in the module note: identity at zero,
// saturated at one, symmetric, and never narrower than either side.
[[nodiscard]] f32 combined_alpha2(f32 geo_alpha2, f32 mat_alpha2);

// The fitted cosine factor at `sphere_vo_l`, a cosine between two unit
// directions, clamped to [-1, 1]: zero at -1, 0.215 at 0, 0.66 at 1 (the
// integral it fits reads exactly 2/3 there). Monotone non-negative on its
// domain; see the module note for the size and character of its error.
[[nodiscard]] f32 diffuse_sphere_factor(f32 sphere_vo_l);

} // namespace whale::bulge
