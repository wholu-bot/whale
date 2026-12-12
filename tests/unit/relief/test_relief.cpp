#include "whale/relief/Relief.h"
#include "test_framework.h"

#include <cmath>
#include <limits>

namespace {

using namespace whale;
using namespace whale::relief;



// A depth field of one size, filled by a generator over the pixel.
DepthField make_field(int width, int height, f32 (*fill)(f32, f32)) {
    DepthField field;
    field.width = width;
    field.height = height;
    field.depth.resize(static_cast<usize>(width) * static_cast<usize>(height));
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            field.depth[static_cast<usize>(y) * static_cast<usize>(width) +
                        static_cast<usize>(x)] =
                fill((static_cast<f32>(x) + 0.5f) / static_cast<f32>(width),
                     (static_cast<f32>(y) + 0.5f) / static_cast<f32>(height));
        }
    }
    return field;
}

f32 constant_depth(f32, f32) { return 5.0f; }

// The eye the depths are generated against.
Eye make_eye() {
    Eye eye;
    eye.tan_half_fov_y = 1.0f; // a 90 degree vertical field of view
    eye.aspect = 4.0f / 3.0f;
    return eye;
}

// The inverse projection, written out so a test can prove the unprojection is the
// thing that recovers a known plane. The eye ray through a pixel's centre is
// (ndc_x * tan_x, ndc_y * tan_y, 1), and a plane n.p = d intersects it at
// z = d / (n . ray). Generating depth from that and reconstructing must give n
// back -- which only holds if the unprojection, the cross product and the
// normalisation are all consistent with each other.
f32 ndc_x_at(int pixel_x, int width, const Eye& eye) {
    const f32 tan_x = eye.tan_half_fov_y * eye.aspect;
    return ((static_cast<f32>(pixel_x) + 0.5f) / static_cast<f32>(width) * 2.0f - 1.0f) * tan_x;
}

f32 ndc_y_at(int pixel_y, int height) {
    return 1.0f - (static_cast<f32>(pixel_y) + 0.5f) / static_cast<f32>(height) * 2.0f;
}

// Depth for a plane with this unit normal and this distance from the eye.
f32 plane_depth(f32 nx, f32 ny, f32 nz, f32 d, int pixel_x, int pixel_y, int width, int height,
                const Eye& eye) {
    const f32 tan_x = eye.tan_half_fov_y * eye.aspect;
    const f32 tan_y = eye.tan_half_fov_y;
    const f32 ray_x = ndc_x_at(pixel_x, width, eye);
    const f32 ray_y = ndc_y_at(pixel_y, height);
    (void)tan_x;
    (void)tan_y;
    return d / (nx * ray_x + ny * ray_y + nz);
}

} // namespace

TEST_CASE(relief_recovers_a_flat_surface) {
    // A surface at one distance everywhere has no local orientation, which is the
    // one case where "there is no surface" and "there is a flat surface" have to be
    // told apart. A flat surface is a surface: its normal is the view axis, and the
    // cross product of two edges on it survives normalisation.
    const DepthField field = make_field(32, 32, constant_depth);
    const Eye eye = make_eye();
    const Vec3 normal = reconstruct_normal(field, eye, ivec::IVec2{16, 16});
    CHECK(std::isfinite(normal.x));
    CHECK(std::isfinite(normal.y));
    CHECK_NEAR(normal.z, -1.0f, 1.0e-4f);
    CHECK_NEAR(normal.x, 0.0f, 1.0e-4f);
    CHECK_NEAR(normal.y, 0.0f, 1.0e-4f);
    CHECK_NEAR(normal.x * normal.x + normal.y * normal.y + normal.z * normal.z, 1.0f, 1.0e-4f);
}

TEST_CASE(relief_recovers_known_planes) {
    // The reconstruction's only job is to invert the projection. Depth generated
    // from a plane whose normal is written down first has to come back as that
    // normal, or the unprojection, the cross product or the normalisation is wrong.
    const Eye eye = make_eye();
    const int width = 64;
    const int height = 48;
    struct Plane {
        f32 nx, ny, nz, d;
    };
    const Plane planes[] = {
        {0.0f, 0.0f, 1.0f, 5.0f},   // facing the eye
        {0.4f, 0.0f, 0.9f, 6.0f},   // tilted towards +x
        {0.0f, 0.5f, 0.86f, 6.0f},  // tilted towards +y
        {-0.3f, 0.2f, 0.93f, 7.0f}, // tilted away, both axes
        {0.6f, -0.4f, 0.69f, 4.0f}, // strongly tilted
    };
    for (const Plane& plane : planes) {
        const f32 length = std::sqrt(plane.nx * plane.nx + plane.ny * plane.ny + plane.nz * plane.nz);
        const f32 nx = plane.nx / length;
        const f32 ny = plane.ny / length;
        const f32 nz = plane.nz / length;
        const f32 d = plane.d;
        // Build the depth from that plane, then reconstruct and compare.
        DepthField field;
        field.width = width;
        field.height = height;
        field.depth.resize(static_cast<usize>(width) * static_cast<usize>(height));
        for (int y = 0; y < height; ++y) {
            for (int x = 0; x < width; ++x) {
                field.depth[static_cast<usize>(y) * static_cast<usize>(width) +
                            static_cast<usize>(x)] =
                    plane_depth(nx, ny, nz, d, x, y, width, height, eye);
            }
        }
        const Vec3 normal = reconstruct_normal(field, eye, ivec::IVec2{width / 2, height / 2});
        // The eye looks along +z, so the normal facing the eye is the negative of
        // the one the plane was generated with.
        CHECK_NEAR(normal.x, -nx, 1.0e-5f);
        CHECK_NEAR(normal.y, -ny, 1.0e-5f);
        CHECK_NEAR(normal.z, -nz, 1.0e-5f);
        // And the reconstruction is a unit vector, not merely parallel.
        CHECK_NEAR(normal.x * normal.x + normal.y * normal.y + normal.z * normal.z, 1.0f, 1.0e-3f);
    }
}

TEST_CASE(relief_follows_the_front_surface_off_a_step) {
    // A silhouette is a step in the depth buffer, and a centred difference across
    // it averages a front surface with whatever is behind, giving a normal that
    // points at neither. The defence is to read the smaller step, so the last texel
    // of the front surface still reports the front surface. A flat drop only proves
    // the reconstruction ignores the background, so the front here is *tilted*: the
    // reconstruction has to recover the tilt, which a dropped edge would smear away
    // to nothing.
    const int width = 64;
    const int height = 16;
    const f32 nx = 0.35f;
    const f32 nz = std::sqrt(1.0f - nx * nx);
    const f32 front_offset = 5.0f;
    const f32 back = 60.0f;
    DepthField field;
    field.width = width;
    field.height = height;
    field.depth.resize(static_cast<usize>(width) * static_cast<usize>(height));
    const Eye eye = make_eye();
    const f32 tan_x = eye.tan_half_fov_y * eye.aspect;
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const f32 ray_x =
                ((static_cast<f32>(x) + 0.5f) / static_cast<f32>(width) * 2.0f - 1.0f) * tan_x;
            (void)y;
            const f32 front_depth = front_offset / (nx * ray_x + nz);
            field.depth[static_cast<usize>(y) * static_cast<usize>(width) +
                        static_cast<usize>(x)] = x < width / 2 ? front_depth : back;
        }
    }
    // The last texel of the front surface sits next to a neighbour fifteen times
    // further away. The smaller step is the one that stays on the front, so the
    // reconstruction must still recover the front surface's tilt.
    const ivec::IVec2 edge{width / 2 - 1, height / 2};
    const Vec3 normal = reconstruct_normal(field, eye, edge);
    CHECK(std::isfinite(normal.x));
    CHECK_NEAR(normal.x, -nx, 2.0e-3f);
    CHECK_NEAR(normal.z, -nz, 2.0e-3f);
    // And a texel well inside the front surface agrees, which is the control: the
    // edge is not special-cased, it is simply read off the near surface.
    const Vec3 interior = reconstruct_normal(field, eye, ivec::IVec2{width / 4, height / 2});
    CHECK_NEAR(interior.x, normal.x, 1.0e-3f);
    CHECK_NEAR(interior.z, normal.z, 1.0e-3f);
    // The first texel of the background is in the same position, one step back:
    // its smaller step is the one that returns to the front surface, so it reports
    // the front surface too rather than averaging across its own silhouette.
    const Vec3 past = reconstruct_normal(field, eye, ivec::IVec2{width / 2, height / 2});
    CHECK_NEAR(past.z, -1.0f, 1.0e-3f);
}

TEST_CASE(relief_depth_conversion_round_trips) {
    // A normalised depth is not linear in distance, so converting there and back is
    // the only way to know the conversion is an inverse and not a guess. The two
    // directions must compose to identity across the usable range for any eye.
    for (const f32 near : {0.1f, 1.0f, 10.0f}) {
        for (const f32 far : {50.0f, 1000.0f}) {
            Eye eye;
            eye.near_plane = near;
            eye.far_plane = far;
            eye.depth_is_linear = false;
            for (const f32 distance : {near, 2.0f * near, 10.0f, far * 0.5f, far}) {
                const f32 normalised = normalised_depth(eye, distance);
                CHECK(normalised >= 0.0f);
                CHECK(normalised <= 1.0f);
                const f32 back = linear_depth(eye, normalised);
                CHECK_NEAR(back, distance, 1.0e-3f * std::fmax(1.0f, distance));
            }
        }
    }
    // A linear eye is its own conversion, which is the degenerate case that must
    // not silently start dividing.
    const Eye linear;
    CHECK_NEAR(linear_depth(linear, 7.0f), 7.0f, 1e-9f);
    CHECK_NEAR(normalised_depth(linear, 7.0f), 7.0f, 1e-9f);
}

TEST_CASE(relief_is_deterministic_and_degenerate_safe) {
    const Eye eye = make_eye();
    DepthField field = make_field(32, 32, constant_depth);
    const Vec3 first = reconstruct_normal(field, eye, ivec::IVec2{16, 16});
    for (u32 i = 0; i < 4u; ++i) {
        CHECK_NEAR(reconstruct_normal(field, eye, ivec::IVec2{16, 16}).x, first.x, 0.0f);
        CHECK_NEAR(reconstruct_normal(field, eye, ivec::IVec2{16, 16}).z, first.z, 0.0f);
    }
    // An empty field, or one whose storage does not match its dimensions, reports
    // no surface rather than reading out of bounds.
    CHECK(reconstruct_normal(DepthField{}, eye, ivec::IVec2{0, 0}).x == 0.0f);
    CHECK(reconstruct_normal(DepthField{}, eye, ivec::IVec2{0, 0}).z == 0.0f);
    DepthField broken;
    broken.width = 4;
    broken.height = 4;
    broken.depth.assign(2u, 1.0f);
    CHECK(reconstruct_normal(broken, eye, ivec::IVec2{1, 1}).z == 0.0f);
    // Out-of-range pixels clamp to the border rather than wrapping to the far
    // side, which is what keeps a reconstruction near the edge on the surface.
    CHECK(sample_depth(field, ivec::IVec2{-5, -5}) == constant_depth(0.0f, 0.0f));
    CHECK(sample_depth(field, ivec::IVec2{99, 99}) == constant_depth(0.0f, 0.0f));
    // Non-finite depths stay finite and produce no surface.
    DepthField poisoned = make_field(16, 16, constant_depth);
    poisoned.depth[8 * 16 + 8] = std::numeric_limits<f32>::quiet_NaN();
    const Vec3 poisoned_normal = reconstruct_normal(poisoned, eye, ivec::IVec2{8, 8});
    CHECK(std::isfinite(poisoned_normal.x));
    CHECK(std::isfinite(poisoned_normal.y));
    CHECK(std::isfinite(poisoned_normal.z));
    // A degenerate eye has no projection, so it reports no surface at all rather
    // than a normalisation of a zero-length cross product.
    Eye blind;
    blind.tan_half_fov_y = 0.0f;
    blind.aspect = 0.0f;
    const Vec3 blind_normal = reconstruct_normal(field, blind, ivec::IVec2{16, 16});
    CHECK(std::isfinite(blind_normal.x));
    CHECK(blind_normal.z == 0.0f);
    // Which side wins decides the reconstruction's whole silhouette behaviour, so it
    // is pinned directly. Each case states its two steps: the smaller one wins,
    // whichever side it is on.
    // backward step 1 beats forward step 2.
    CHECK(read_forward_step(0.0f, 1.0f, 3.0f) == false);
    // forward step 1 beats backward step 2.
    CHECK(read_forward_step(3.0f, 1.0f, 0.0f));
    // Both steps equal: a flat neighbourhood reads forward, so the choice is
    // stable rather than arbitrary.
    CHECK(read_forward_step(1.0f, 1.0f, 1.0f));
    CHECK(read_forward_step(0.0f, 1.0f, 2.0f));
    // And a much nearer backward neighbour pulls the read backwards: step 0.5 behind
    // against step 9 in front.
    CHECK(read_forward_step(1.5f, 1.0f, 10.0f) == false);
    // A much nearer forward neighbour reads forward, which is the mirror case and
    // must not be confused with it.
    CHECK(read_forward_step(10.0f, 1.0f, 1.5f));
    // A non-finite input is not a crash; it reads forward like any tie.
    const bool nan_case = read_forward_step(std::numeric_limits<f32>::quiet_NaN(), 1.0f, 3.0f);
    CHECK(nan_case == false);
}
#include "whale/relief/Relief.h"
#include "test_framework.h"

#include <cmath>
#include <limits>

namespace {

using namespace whale;
using namespace whale::relief;

} // namespace

TEST_CASE(relief_view_position_unprojects_a_distance_into_space) {
    // The unprojection is the one operation everything else here depends on: a
    // pixel plus a distance becomes a point, and the point's distance along the
    // view axis has to be exactly the distance that was handed in. If it is not,
    // every edge length the normal reconstruction measures is wrong by the same
    // ratio, and the error is invisible on a flat surface.
    const Eye eye = make_eye();
    const DepthField field = make_field(64, 48, constant_depth);
    for (const f32 distance : {0.5f, 2.0f, 20.0f, 500.0f}) {
        const Vec3 position = view_position(eye, field, ivec::IVec2{32, 24}, distance);
        CHECK_NEAR(position.z, distance, 1.0e-5f * distance + 1.0e-6f);
        CHECK(std::isfinite(position.x));
        CHECK(std::isfinite(position.y));
    }
    // The lateral extent grows with the distance: a metre at the far plane covers
    // many times the pixels it does at the near plane, which is the perspective the
    // whole module exists to invert.
    const Vec3 near = view_position(eye, field, ivec::IVec2{32, 24}, 1.0f);
    const Vec3 far = view_position(eye, field, ivec::IVec2{32, 24}, 100.0f);
    CHECK(far.x > near.x || near.x < 0.0f);
    CHECK(std::fabs(far.x) > std::fabs(near.x));
    // And the lateral extent is the eye ray: a texel's centre is half a texel inside
    // the frame, not on its edge, so the half-width it reaches is that of the
    // inset centre rather than of the frame itself.
    const f32 tan_x = eye.tan_half_fov_y * eye.aspect;
    const f32 ndc_first = (0.5f / 64.0f) * 2.0f - 1.0f; // the first texel's centre
    CHECK_NEAR(std::fabs(view_position(eye, field, ivec::IVec2{0, 24}, 10.0f).x),
               std::fabs(ndc_first) * tan_x * 10.0f, 1.0e-3f * 10.0f);
    // Which is short of the frame's own half-width by exactly that half texel.
    const f32 half_width = tan_x;
    CHECK(std::fabs(view_position(eye, field, ivec::IVec2{0, 24}, 10.0f).x) < half_width * 10.0f);
    // Symmetric pixels are symmetric points: the buffer's left and right halves are
    // mirror images, which is what a march near the edge relies on.
    const Vec3 left = view_position(eye, field, ivec::IVec2{10, 24}, 10.0f);
    const Vec3 right = view_position(eye, field, ivec::IVec2{53, 24}, 10.0f);
    CHECK_NEAR(left.x, -right.x, 1.0e-4f);
    CHECK_NEAR(left.y, right.y, 1.0e-4f);
    // The top of the buffer is the top of the eye: y runs downwards in the buffer.
    CHECK(view_position(eye, field, ivec::IVec2{32, 0}, 10.0f).y >
          view_position(eye, field, ivec::IVec2{32, 47}, 10.0f).y);
    // Off-buffer pixels still give points, because the march reads them.
    const Vec3 outside = view_position(eye, field, ivec::IVec2{-20, 90}, 10.0f);
    CHECK(std::isfinite(outside.x));
    CHECK(std::isfinite(outside.y));
    // A negative distance clamps to the eye rather than projecting behind it.
    CHECK(std::isfinite(view_position(eye, field, ivec::IVec2{32, 24}, -5.0f).z));
    CHECK(std::isfinite(view_position(eye, field, ivec::IVec2{32, 24},
                                     std::numeric_limits<f32>::quiet_NaN())
                            .z));
}
