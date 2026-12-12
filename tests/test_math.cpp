#include <cmath>

#include "whale/math/MathTypes.h"
#include "test_framework.h"

using namespace whale;

namespace {

bool matrix_approx_equal(const Mat4& a, const Mat4& b, f32 epsilon = 1.0e-5f) {
    for (usize index = 0; index < 16; ++index) {
        const f32 diff = std::fabs(a.m[index] - b.m[index]);
        if (!(std::isfinite(diff) && diff <= epsilon)) {
            return false;
        }
    }
    return true;
}

} // namespace

TEST_CASE(vec3_basics) {
    const Vec3 a{1.0f, 0.0f, 0.0f};
    const Vec3 b{0.0f, 1.0f, 0.0f};

    CHECK_NEAR(dot(a, b), 0.0f, 1.0e-6f);
    CHECK_NEAR(length(cross(a, b)), 1.0f, 1.0e-6f);
    CHECK_NEAR(dot(a, a), 1.0f, 1.0e-6f);

    const Vec3 normalized = normalize(Vec3{3.0f, 4.0f, 0.0f});
    CHECK_NEAR(length(normalized), 1.0f, 1.0e-6f);
    CHECK_NEAR(normalized.x, 0.6f, 1.0e-6f);
    CHECK_NEAR(normalized.y, 0.8f, 1.0e-6f);
}

TEST_CASE(matrix_identity_and_multiplication) {
    const Mat4 identity = Mat4::identity();
    const Vec4 point{1.0f, 2.0f, 3.0f, 1.0f};
    const Vec4 transformed = identity * point;

    CHECK_NEAR(transformed.x, 1.0f, 1.0e-6f);
    CHECK_NEAR(transformed.y, 2.0f, 1.0e-6f);
    CHECK_NEAR(transformed.z, 3.0f, 1.0e-6f);
    CHECK_NEAR(transformed.w, 1.0f, 1.0e-6f);

    const Mat4 translation = Mat4::translation({10.0f, 0.0f, 0.0f});
    const Mat4 scale = Mat4::scale({2.0f, 2.0f, 2.0f});
    const Vec3 result = (translation * scale).transform_point({1.0f, 0.0f, 0.0f});
    CHECK_NEAR(result.x, 12.0f, 1.0e-6f);
    CHECK_NEAR(result.y, 0.0f, 1.0e-6f);
    CHECK_NEAR(result.z, 0.0f, 1.0e-6f);
}

TEST_CASE(perspective_depth_range) {
    const Mat4 projection = Mat4::perspective_rh_zo(kHalfPi, 1.0f, 0.1f, 100.0f);

    const Vec3 near_point = projection.transform_point({0.0f, 0.0f, -0.1f});
    const Vec3 far_point = projection.transform_point({0.0f, 0.0f, -100.0f});

    CHECK_NEAR(near_point.z, 0.0f, 1.0e-5f);
    CHECK_NEAR(far_point.z, 1.0f, 1.0e-5f);
}

TEST_CASE(look_at_view_matrix) {
    const Mat4 view = Mat4::look_at_rh({0.0f, 0.0f, 5.0f}, {0.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f});

    const Vec3 origin_in_view = view.transform_point({0.0f, 0.0f, 0.0f});
    CHECK_NEAR(origin_in_view.x, 0.0f, 1.0e-5f);
    CHECK_NEAR(origin_in_view.y, 0.0f, 1.0e-5f);
    CHECK_NEAR(origin_in_view.z, -5.0f, 1.0e-5f);

    const Vec3 forward = view.transform_direction({0.0f, 0.0f, -1.0f});
    CHECK_NEAR(forward.x, 0.0f, 1.0e-5f);
    CHECK_NEAR(forward.y, 0.0f, 1.0e-5f);
    CHECK_NEAR(forward.z, -1.0f, 1.0e-5f);
}

TEST_CASE(matrix_inverse) {
    const Mat4 model = Mat4::translation({1.0f, 2.0f, 3.0f}) * Mat4::rotation_y(0.7f) *
                       Mat4::scale({2.0f, 3.0f, 4.0f});
    const Mat4 inverse = model.inverse();

    CHECK(matrix_approx_equal(model * inverse, Mat4::identity(), 1.0e-4f));
    CHECK(matrix_approx_equal(inverse * model, Mat4::identity(), 1.0e-4f));

    const Vec3 point{1.5f, -2.0f, 0.25f};
    const Vec3 round_trip = inverse.transform_point(model.transform_point(point));
    CHECK_NEAR(round_trip.x, point.x, 1.0e-4f);
    CHECK_NEAR(round_trip.y, point.y, 1.0e-4f);
    CHECK_NEAR(round_trip.z, point.z, 1.0e-4f);
}

TEST_CASE(quaternion_rotation) {
    const Quat rotation = Quat::from_axis_angle(Vec3::unit_z(), kHalfPi);
    const Vec3 rotated = rotation.rotate({1.0f, 0.0f, 0.0f});

    CHECK_NEAR(rotated.x, 0.0f, 1.0e-5f);
    CHECK_NEAR(rotated.y, 1.0f, 1.0e-5f);
    CHECK_NEAR(rotated.z, 0.0f, 1.0e-5f);

    const Vec3 via_matrix = rotation.to_mat4().transform_direction({1.0f, 0.0f, 0.0f});
    CHECK_NEAR(via_matrix.x, rotated.x, 1.0e-5f);
    CHECK_NEAR(via_matrix.y, rotated.y, 1.0e-5f);
    CHECK_NEAR(via_matrix.z, rotated.z, 1.0e-5f);

    const Vec3 back = rotation.conjugate().rotate(rotated);
    CHECK_NEAR(back.x, 1.0f, 1.0e-5f);
    CHECK_NEAR(back.y, 0.0f, 1.0e-5f);
}

TEST_CASE(transform_composition) {
    Transform transform;
    transform.position = {1.0f, 2.0f, 3.0f};
    transform.rotation = Quat::from_axis_angle(Vec3::unit_z(), kHalfPi);
    transform.scale = {2.0f, 2.0f, 2.0f};

    // Scale (1,0,0) -> (2,0,0), rotate 90 deg around Z -> (0,2,0), translate -> (1,4,3).
    const Vec3 point = transform.transform_point({1.0f, 0.0f, 0.0f});
    CHECK_NEAR(point.x, 1.0f, 1.0e-5f);
    CHECK_NEAR(point.y, 4.0f, 1.0e-5f);
    CHECK_NEAR(point.z, 3.0f, 1.0e-5f);
}

TEST_CASE(aabb_transform) {
    const AABB box = AABB::from_min_max({-1.0f, -1.0f, -1.0f}, {1.0f, 1.0f, 1.0f});
    const AABB moved = box.transformed(Mat4::translation({10.0f, 0.0f, 0.0f}));

    CHECK_NEAR(moved.min.x, 9.0f, 1.0e-5f);
    CHECK_NEAR(moved.max.x, 11.0f, 1.0e-5f);
    CHECK(moved.contains({10.0f, 0.0f, 0.0f}));
    CHECK(box.intersects(AABB::from_min_max({0.0f, 0.0f, 0.0f}, {2.0f, 2.0f, 2.0f})));
    CHECK(!box.intersects(AABB::from_min_max({5.0f, 5.0f, 5.0f}, {6.0f, 6.0f, 6.0f})));
}

TEST_CASE(frustum_culling) {
    const Mat4 view = Mat4::look_at_rh({0.0f, 0.0f, 5.0f}, {0.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f});
    const Mat4 projection = Mat4::perspective_rh_zo(kHalfPi, 1.0f, 0.1f, 100.0f);
    const Frustum frustum = Frustum::from_view_projection(projection * view);

    const AABB visible = AABB::from_center_extents({0.0f, 0.0f, 0.0f}, {0.5f, 0.5f, 0.5f});
    CHECK(frustum.intersects(visible));

    const AABB behind = AABB::from_center_extents({0.0f, 0.0f, 10.0f}, {0.5f, 0.5f, 0.5f});
    CHECK(!frustum.intersects(behind));

    const AABB far_right = AABB::from_center_extents({100.0f, 0.0f, -10.0f}, {0.5f, 0.5f, 0.5f});
    CHECK(!frustum.intersects(far_right));
}

TEST_CASE(quat_euler_yxz_round_trip) {
    const f32 cases[][3] = {
        {0.0f, 0.0f, 0.0f},
        {0.3f, -0.7f, 1.1f},
        {-1.2f, 2.8f, -0.4f},
        {1.4f, 0.2f, 2.9f},
    };
    for (const auto& angles : cases) {
        const Quat original = Quat::from_euler(angles[0], angles[1], angles[2]);
        const Vec3 euler = original.to_euler_yxz();
        CHECK_NEAR(euler.x, angles[0], 1.0e-4f);
        CHECK_NEAR(euler.y, angles[1], 1.0e-4f);
        CHECK_NEAR(euler.z, angles[2], 1.0e-4f);
        const Quat rebuilt = Quat::from_euler(euler.x, euler.y, euler.z);
        CHECK(std::abs(std::abs(original.dot(rebuilt)) - 1.0f) < 1.0e-5f);
    }

    // Near gimbal lock the recovered angles may differ, but the rotation
    // itself must round-trip.
    const Quat steep = Quat::from_euler(1.55f, 0.4f, -0.9f);
    const Vec3 steep_euler = steep.to_euler_yxz();
    const Quat rebuilt = Quat::from_euler(steep_euler.x, steep_euler.y, steep_euler.z);
    CHECK(std::abs(std::abs(steep.dot(rebuilt)) - 1.0f) < 1.0e-4f);
}
