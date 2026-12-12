#pragma once

// Cowl: how the lens tube clips an out-of-focus disc.
//
// A point of light that is not on the focal plane spreads into a disc, and the
// disc is only round when nothing stands in its way. Real optics does stand in
// its way: the barrel is a tube of finite radius and length in front of the
// lens, and a matte-box flag is a panel hinged at the tube's rim and reaching
// forward. A ray that would have passed through the aperture disc but meets
// the tube wall or the flag panel never lands on the sensor, so the disc loses
// a bite on the side the occluder is on and becomes the familiar cat's eye:
// round near the centre of the frame, crescented towards the corners, where
// the sight lines are longest and the tube cuts deepest.
//
// The module answers one question per path, and keeps the two paths apart
// because they trade exactness for speed:
//
//   * The *direct* path traces real rays against the real geometry -- a ray
//     against the cylindrical wall, a ray against the flag's plane. It is the
//     reference every approximation is measured against.
//
//   * The *projected* path projects the whole disc onto the plane of the
//     barrel's rim once, per bokeh, and then tests samples against that plane:
//     a disc test for the barrel, a half-plane test for the flag. It costs a
//     square or a cross product per sample instead of a ray intersection, at
//     the price of a thin band of disagreement hugging each edge.
//
// Conventions. The barrel frame has its axis along +z, from the lens at z = 0
// towards the scene; the rim is the plane z = barrel length, and the tube is
// the cylinder of the given radius around the axis. The direct cylinder test
// takes a ray origin in the aperture plane (only its xy is needed, because the
// aperture plane is z = 0) and a direction towards the scene.
//
// Circle-of-confusion radii and pixel offsets are in pixels, with the sign
// convention of the defocus model: negative in front of the focal plane,
// positive behind it. Every other length -- barrel radius and length, sensor
// size, focus, lens image distance, the physical aperture diameter and the
// flag's length -- is in one shared world unit, and a sample's position at the
// barrel rim is measured in that unit, against the barrel radius.
//
// The projection factor is negative whenever the disc's radius at the rim is
// positive, foreground and background alike: the denominator is the magnitude
// of the CoC, so the sign of the CoC never enters it, and a pixel offset lands
// on the opposite side of the rim centre from where it sits on the sensor --
// the lens inversion, carried in the sign.
//
// Every visibility answer is a mask: 1 where the sample is seen, 0 where the
// tube or the flag takes it, ready to be multiplied into a gather. A flag test
// is only meaningful for a flag that is there; a flag of zero length occludes
// nothing on the direct path, and callers skip its projected test.
//
// Degenerate inputs degrade instead of poisoning the frame: non-finite values
// read as zero, negative lengths as zero, a vanishing CoC gives a zero factor
// (the whole disc has shrunk to its centre, so every sample takes the centre's
// visibility), and a bokeh exactly at the infinity radius -- where the sample
// depth formula divides by zero -- takes the aperture radius itself, which is
// the limit the formula tends to.

#include "whale/core/Config.h"
#include "whale/math/Vec.h"

namespace whale::cowl {

// ---------------------------------------------------------------------------------------------
// The barrel
// ---------------------------------------------------------------------------------------------

// The tube in front of the lens, plus the lens geometry the projection needs.
// All lengths share one world unit; `aperture` is the physical aperture
// diameter in that unit, not a pixel radius.
struct Barrel {
    f32 radius = 0.04f; // tube radius
    f32 length = 0.10f; // lens to rim, along the axis
    Vec2 sensor_size{0.036f, 0.024f};
    f32 aperture = 0.05f;
    f32 lens_image_distance = 0.05f;
};

// A bokeh disc projected onto the rim plane: where the disc's centre lands
// there, and the factor a pixel offset is scaled by to land there too. The
// factor carries the units that turn pixels into world lengths at the rim.
struct BarrelProjection {
    Vec2 centre_at_barrel_end{};
    f32 factor = 0.0f;
};

// Where a ray from the aperture plane crosses the barrel wall, measured back
// from the rim: the barrel length minus the ray's height at the crossing. A
// positive answer is a wall hit before the rim -- the ray is taken by the
// tube; a negative one leaves through the rim opening first. A ray that never
// crosses the wall (running along the axis, missing backwards, or missing the
// cylinder altogether) returns a very large negative sentinel. The direction
// need not be unit length; the answer is unchanged by positive rescaling.
[[nodiscard]] f32 cylinder_hit_height(Vec2 ray_origin_xy, Vec3 ray_direction, f32 barrel_radius,
                                      f32 barrel_length);

// Projects one bokeh disc onto the rim plane. `bokeh_centre_clip` is the
// disc centre in clip coordinates (-1..1 across the sensor), `coc_radius`
// the signed CoC in pixels and `coc_infinity_radius` its saturation value in
// pixels; `focus` is in the barrel's world unit. The disc's radius at the rim
// shrinks as the sample depth falls short of the barrel radius, which is what
// bends a near foreground disc further than a far background one of the same
// pixel size.
[[nodiscard]] BarrelProjection project_barrel(const Barrel& barrel, Vec2 bokeh_centre_clip,
                                              f32 coc_radius, f32 focus,
                                              f32 coc_infinity_radius);

// Where one disc sample -- a pixel offset from the bokeh centre, in pixels --
// sits on the rim plane, in world units.
[[nodiscard]] Vec2 barrel_end_position(Vec2 pixel_offset, const BarrelProjection& projection);

// 1 where the sample's rim position falls inside the tube opening, 0 outside
// it. A sample exactly on the rim counts as taken.
[[nodiscard]] f32 barrel_visibility(Vec2 pixel_offset, const BarrelProjection& projection,
                                    f32 barrel_radius);

// ---------------------------------------------------------------------------------------------
// The matte-box flag
// ---------------------------------------------------------------------------------------------

// One flag panel at the rim. `pitch` is the angle from the flag plane's normal
// to the barrel axis: zero lays the plane flat across the rim (an edge-on
// nothing, with an empty occlusion window), a quarter turn stands the panel
// along the axis reaching forward. `roll` is the azimuth of the panel's radial
// direction around the axis. `plane_length` is how far the panel reaches from
// its hinge at the rim, measured along the plane.
struct MatteBoxFlag {
    f32 pitch = 0.0f;
    f32 roll = 0.0f;
    f32 plane_length = 0.0f;
};

// A flag reduced to the rim plane: the point where the flag's far edge lands
// when projected there along the object's direction, and the direction of
// that edge. The visible side of the edge line is the side opposite the hinge.
struct ProjectedMatteBoxFlag {
    Vec2 barrel_point{};
    Vec2 edge_direction{};
};

// 1 where the ray passes the flag, 0 where it meets the panel. The panel is
// the plane through the rim at the flag's pitch and roll; a ray is taken when
// it meets that plane in front of the lens and between the rim and the flag's
// far edge. A missing flag, a plane-parallel ray and a backwards hit all pass.
[[nodiscard]] f32 matte_box_flag_visibility(Vec3 ray_origin, Vec3 ray_direction, f32 barrel_radius,
                                            f32 barrel_length, const MatteBoxFlag& flag);

// Projects a flag onto the rim plane along `object_direction` -- the direction
// from the lens towards the bokeh's object point, not necessarily unit length
// (the projection is unchanged by rescaling it). A direction with no forward
// component never reaches the rim plane; the flag's own point is used instead.
[[nodiscard]] ProjectedMatteBoxFlag project_matte_box_flag(Vec3 object_direction,
                                                           f32 barrel_radius, f32 barrel_length,
                                                           const MatteBoxFlag& flag);

// 1 where the rim sample sits on the visible side of the flag's edge line, 0
// on the panel's side or exactly on the line. The test is a half-plane, which
// is the panel's strip seen from inside the tube opening; apply it to samples
// that already passed the barrel test.
[[nodiscard]] f32 projected_matte_box_flag_visibility(Vec2 sample_position_at_barrel_end,
                                                      const ProjectedMatteBoxFlag& flag);

} // namespace whale::cowl
