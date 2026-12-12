#pragma once

// Lamp: a light source with a shape.
//
// A point light is a fiction a renderer can afford, because the lamp it stands
// for is small. The moment the source is *big* -- a window, a softbox, a
// fluorescent tube, a street lamp seen from underneath -- the fiction breaks in
// ways that are visible:
//
//   * the highlight on a glossy floor stretches into a bar instead of staying a
//     dot, because the source covers a range of directions rather than one;
//   * the diffuse response stops being `max(0, N.L)` and becomes an integral
//     over the source's solid angle;
//   * the falloff across a wall stops being a smooth gradient and becomes an
//     edge, because part of the source is much closer than the rest.
//
// So a shaped source needs three different answers to three different
// questions, and this module keeps them apart because conflating them is how
// area lights end up looking wrong:
//
//   * The *closed form* -- how much of the sky the source covers (its solid
//     angle), and which way it lies (its vector irradiance). Both are exact,
//     both are cheap enough for every pixel, and both are what a real-time
//     shading path wants.
//
//   * The *exact form* -- the irradiance a receiver at an arbitrary angle
//     actually receives. There is no closed form for this in general: the
//     cosine-weighted integral of a rectangle over an arbitrary hemisphere.
//     It is computed here by quadrature, which is the reference every
//     approximation is measured against.
//
//   * The *sampling form* -- a uniform draw over the source's solid angle, so
//     a path tracer does not spend its samples on a light that subtends half
//     the sky.
//
//   * The *transformed form* -- a linearly transformed cosine, the
//     approximation that lets a rough GGX lobe be integrated against a
//     rectangle without a lookup table of fits, and the machinery that
//     consumes one when a table does exist.
//
// Conventions. A source has unit radiance: it emits one watt per square metre
// per steradian. An irradiance is therefore measured in the same units as a
// solid angle, and a receiver's answer to a unit-radiance source is the
// cosine-weighted integral of the source's solid angle.
//
// Everything is measured *from the shading point*. A source's `origin` is the
// vector from the shading point to the source's centre, not a world position.
// That keeps the module free of any notion of a scene, and it buys a
// property worth testing: rotating the receiver, the view and the source
// together cannot change the answer.
//
// Two source shapes are covered. A `Panel` is a rectangle -- a window, a
// softbox, a screen. A `Tube` is a capsule -- a fluorescent tube, a strip
// light, a long bulb. Both radiate into their own hemisphere: a source whose
// normal faces away from the receiver contributes nothing, exactly as a real
// emitter would.

#include "whale/core/Config.h"
#include "whale/math/Vec.h"

namespace whale::lamp {

// ---------------------------------------------------------------------------------------------
// Matrices
// ---------------------------------------------------------------------------------------------

// A 3x3 matrix acting on column vectors. Row-major storage, so `apply` is the
// sum of the rows weighted by the vector's components.
struct Mat3 {
    Vec3 row_x{1.0f, 0.0f, 0.0f};
    Vec3 row_y{0.0f, 1.0f, 0.0f};
    Vec3 row_z{0.0f, 0.0f, 1.0f};

    [[nodiscard]] Vec3 apply(const Vec3& value) const;
    [[nodiscard]] Mat3 operator*(const Mat3& other) const;
    [[nodiscard]] Mat3 transposed() const;
    [[nodiscard]] f32 determinant() const;
};

// ---------------------------------------------------------------------------------------------
// Source shapes
// ---------------------------------------------------------------------------------------------

// A rectangular source. `origin` is the vector from the shading point to the
// rectangle's centre; the axes are unit vectors with the rectangle's normal
// along `axis_u x axis_v`, and the rectangle is one-sided along that normal.
struct Panel {
    Vec3 origin{};
    Vec3 axis_u{1.0f, 0.0f, 0.0f};
    Vec3 axis_v{0.0f, 1.0f, 0.0f};
    Vec2 half_extent{0.5f, 0.5f};

    // The rectangle's normal, pointing the way the source emits.
    [[nodiscard]] Vec3 axis_n() const { return cross(axis_u, axis_v); }

    // The four corners, wound so that the cross product of consecutive corner
    // directions points along the normal: index 0 is (-u, -v), 1 is (+u, -v),
    // 2 is (+u, +v), 3 is (-u, +v).
    [[nodiscard]] Vec3 corner(u32 index) const;

    // The rectangle's area, in square units.
    [[nodiscard]] f32 area() const;
};

// A capsule-shaped source: a segment with a radius, emitting along the
// segment's outward direction. The two hemispherical caps are part of it.
struct Tube {
    Vec3 start{};
    Vec3 end{};
    f32 radius = 0.0f;

    // The segment's length.
    [[nodiscard]] f32 length() const;

    // The total surface area: the cylinder plus the two caps.
    [[nodiscard]] f32 area() const;
};

// ---------------------------------------------------------------------------------------------
// Closed forms
// ---------------------------------------------------------------------------------------------

// The vector irradiance of the source: the integral of the incoming direction
// over the source's solid angle. The result points *towards* the source.
//
// This is Lambert's polygonal formula, exact for a rectangle: the sum over the
// edges of the angle each one subtends, weighted by the edge's own normal,
// halved. It is the same quantity the real-time path uses for the mean light
// direction, and it is cheap enough to evaluate per pixel.
//
// The dot product of this vector with a receiver's normal is that receiver's
// irradiance, exactly, for any planar source the receiver can see the whole
// of. That is the property the quadrature path is measured against.
//
// For a source far enough away that its shape is small on the sky, its length
// is the source's solid angle -- the quantity a point light would have got for
// free.
[[nodiscard]] Vec3 panel_vector_irradiance(const Panel& panel);

// The solid angle the source covers, in steradians. Exact for a rectangle: the
// area of the spherical polygon its corners project to.
//
// This is the source's "size" in the only sense that matters to a shading
// equation -- how many directions it covers. A panel that covers a large
// solid angle needs its own integral; one that covers a small one can be
// treated as a point light without much error.
[[nodiscard]] f32 panel_solid_angle(const Panel& panel);

// The cosine a spherical source of the given angular radius returns to a
// receiver whose normal is `no_l` away. `sin_alpha_sq` is the sine of the
// source's angular radius, squared.
//
// A source with no angular size returns `no_l` unchanged. A source wide enough
// to straddle the receiver's horizon still lights it, even when the centre of
// the source is below the horizon: the part of it that is above is what is
// seen. The wrap is a Hermite approximation of the exact spherical-cap
// integral, good to a few percent for radii below about half a hemisphere.
[[nodiscard]] f32 horizon_cos_wrap(f32 no_l, f32 sin_alpha_sq);

// ---------------------------------------------------------------------------------------------
// Exact integrals
// ---------------------------------------------------------------------------------------------

// The irradiance a receiver with the given normal receives from a unit-radiance
// panel: the cosine-weighted integral of the panel's solid angle.
//
// There is no closed form for this at an arbitrary angle, so it is computed by
// quadrature over the panel. `samples` is the number of cells per axis; the
// cost is samples squared.
//
// The receiver's normal is assumed to be the unit vector it is given; a
// non-unit vector is normalized rather than trusted. A panel turned away from
// the receiver contributes nothing, and a panel that reaches past the
// receiver's horizon contributes only the part of it that is still in front.
[[nodiscard]] f32 panel_irradiance(const Panel& panel, Vec3 normal, u32 samples = 24);

// The same for a capsule-shaped source, integrated over the cylinder and the
// two caps.
[[nodiscard]] f32 tube_irradiance(const Tube& tube, Vec3 normal, u32 samples = 24);

// The specular response of a GGX surface to a unit-radiance panel: the
// integral of the microfacet BRDF over the panel's directions.
//
// This is the physical answer a transformed-cosine approximation is trying to
// stand in for, and it is the only honest way to say how good an
// approximation is. `roughness` is the perceptual roughness in [0, 1] and
// `f0` is the reflectance at normal incidence.
[[nodiscard]] Vec3 panel_ggx_response(const Panel& panel, Vec3 normal, Vec3 view, f32 roughness,
                                      Vec3 f0, u32 samples = 24);

// ---------------------------------------------------------------------------------------------
// The fast approximation
// ---------------------------------------------------------------------------------------------

// The irradiance a receiver receives from a unit-radiance panel, computed in
// closed form by treating the panel as a sphere of the same angular size.
//
// A rectangle is not a sphere, so this is an approximation: it is right when
// the panel is small or far away, and it drifts when the panel is large and
// seen edge-on, where the real answer falls off faster than a sphere's does.
//
// It exists because it is what a real-time shading path can afford, and
// because the difference between it and the exact answer is the error a
// renderer inherits.
[[nodiscard]] f32 panel_sphere_irradiance(const Panel& panel, Vec3 normal);

// ---------------------------------------------------------------------------------------------
// Sampling
// ---------------------------------------------------------------------------------------------

// A panel projected onto the unit sphere around the shading point, with the
// data needed to sample it uniformly by solid angle.
//
// The rectangle is described in the frame of its own normal, with the plane's
// signed distance along that normal: a panel in front of the receiver has a
// negative `z0`, because the frame's z axis points away from the receiver.
struct SphericalPanel {
    Vec3 axis_u{1.0f, 0.0f, 0.0f};
    Vec3 axis_v{0.0f, 1.0f, 0.0f};
    Vec3 axis_n{0.0f, 0.0f, 1.0f};

    f32 x0 = 0.0f;
    f32 x1 = 0.0f;
    f32 y0 = 0.0f;
    f32 y1 = 0.0f;
    f32 z0 = 0.0f;

    f32 b0 = 0.0f;
    f32 b1 = 0.0f;
    f32 k = 0.0f;
    f32 solid_angle = 0.0f;
};

// Projects the panel onto the sphere. A panel facing away from the receiver
// projects to nothing: a zero solid angle and an unusable frame.
[[nodiscard]] SphericalPanel spherical_panel(const Panel& panel);

// One sample of a panel's solid angle.
struct PanelSample {
    Vec3 direction{}; // unit vector from the receiver to the sampled point
    f32 distance = 0.0f; // the receiver's distance to that point
    Vec2 uv{}; // where on the panel the sample landed, in [0, 1]
    f32 inv_pdf = 0.0f; // the density's reciprocal, for weighted estimators
};

// Draws a direction uniformly over the panel's solid angle. `e` is a pair of
// uniform samples in [0, 1).
//
// The density is the solid angle itself when the panel is big enough to
// sample by solid angle, and the area-weighted density when it is so small
// that the solid-angle parameterisation falls apart. Either way `inv_pdf` is
// the reciprocal of the density the sample was drawn from, so an estimator
// built on it is unbiased.
[[nodiscard]] PanelSample sample_panel(Vec2 e, const SphericalPanel& sphere);

// ---------------------------------------------------------------------------------------------
// Transformed cosines
// ---------------------------------------------------------------------------------------------

// A linearly transformed cosine: a 3x3 matrix that reshapes a cosine lobe,
// plus the per-channel amplitude that scales the result.
//
// The matrix lives in the *surface tangent frame*, the frame a shading point
// builds from its normal and its view. The amplitude is what a fit supplies:
// a table of fits gives a matrix and a scale per (roughness, view angle) pair,
// and the module supplies everything between the table and the answer.
struct CosineTransform {
    Mat3 matrix{};
    Mat3 inverse{};
    Vec3 scale{1.0f, 1.0f, 1.0f};
};

// Builds a transform from the four matrix coefficients and four amplitude
// coefficients of a fit, and the surface's reflectance.
//
// The coefficients are the usual packed form: the matrix carries three
// independent entries in a four-slot array, and the amplitude carries the
// weight at normal incidence in its first slot and the weight at grazing
// incidence in its second. The two weights blend the surface's reflectance at
// normal incidence and at grazing incidence into the single per-channel
// scalar a cosine lobe needs; the remaining two slots are reserved, so a
// four-slot fit can be handed over untouched.
//
// A singular matrix -- one with no inverse -- is reported by leaving the
// inverse as the identity, which leaves the geometry alone and lets the
// amplitude carry the answer.
[[nodiscard]] CosineTransform cosine_transform(const f32 matrix[4], const f32 amplitude[4], Vec3 f0,
                                                Vec3 f90);

// The response of a transformed-cosine lobe to a unit-radiance panel.
//
// The transform maps a canonical frame -- the frame in which a cosine lobe is
// a plain cosine -- onto the surface's tangent frame, reshaping the lobe as
// it goes. The source is pushed back through the transform's inverse, so the
// integral is taken in the frame the lobe is defined in, and the result is
// scaled by the square of the transform's determinant: pushing a solid angle
// through a transform scales it by the determinant, and the lobe itself is
// scaled by the same factor.
//
// Rotating the receiver, the view and the source together cannot change the
// answer, because the tangent frame rotates with them.
//
// The identity transform returns the panel's plain irradiance multiplied by
// the amplitude, which is the check that the machinery is wired correctly.
[[nodiscard]] Vec3 panel_cosine_integral(const CosineTransform& transform, Vec3 normal, Vec3 view,
                                         const Panel& panel, u32 samples = 24);

// ---------------------------------------------------------------------------------------------
// Barn doors
// ---------------------------------------------------------------------------------------------

// The part of the panel a receiver can actually see when the source has barn
// doors -- the flaps that keep a studio lamp from spilling where it should
// not.
//
// A door is hinged at the source's edge and reaches inwards over its face and
// forwards away from it, so it casts a shadow across the face. What the
// receiver sees is the face with those shadows removed, which is a smaller
// rectangle shifted away from the receiver's side of the face: the sight
// lines that graze the doors' inner edges are what bound it, and they land
// on the far part of the face.
//
// `barn_cos_angle` is the cosine of the door's angle from the source's
// outward normal, and `barn_length` is how far the door reaches from its
// hinge. A door swung fully open (cosine near one) points straight out in
// front of the source and hides nothing; closing it rotates the door inwards
// over the face, and a cosine near zero lays it flat across the face and
// hides nearly all of it. The visible face therefore grows monotonically with
// the cosine, with one honest wrinkle: below a small threshold the doors are
// treated as fully open, so the cut jumps rather than fading through that
// corner.
[[nodiscard]] Panel panel_behind_barn_doors(const Panel& panel, f32 barn_cos_angle,
                                             f32 barn_length);

} // namespace whale::lamp
