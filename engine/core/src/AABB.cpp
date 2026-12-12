#include "whale/math/AABB.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

// ==== Sphere.cpp (merged into AABB) ====


namespace whale::sphere {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

Vec3 clean(const Vec3& value) {
    return Vec3{finite_or_zero(value.x), finite_or_zero(value.y), finite_or_zero(value.z)};
}

f32 sane_radius(f32 radius) { return std::max(finite_or_zero(radius), 0.0f); }

f32 distance_between(const Vec3& a, const Vec3& b) { return length(clean(a) - clean(b)); }

} // namespace

bool Sphere::operator==(const Sphere& other) const {
    return center.x == other.center.x && center.y == other.center.y && center.z == other.center.z &&
           radius == other.radius;
}

Sphere Sphere::from_points(std::span<const Vec3> points) {
    if (points.empty()) {
        return Sphere{};
    }
    Sphere result{clean(points[0]), 0.0f};
    for (usize i = 1; i < points.size(); ++i) {
        result.expand_to_include(points[i]);
    }
    return result;
}

Sphere Sphere::merged(const Sphere& a, const Sphere& b) {
    const Vec3 ca = clean(a.center);
    const Vec3 cb = clean(b.center);
    const f32 ra = sane_radius(a.radius);
    const f32 rb = sane_radius(b.radius);
    const f32 d = distance_between(ca, cb);
    if (d + rb <= ra) {
        return Sphere{ca, ra};
    }
    if (d + ra <= rb) {
        return Sphere{cb, rb};
    }
    const f32 new_radius = (d + ra + rb) * 0.5f;
    const f32 shift = new_radius - ra;
    Sphere out;
    out.radius = new_radius;
    out.center = d > 0.0f ? ca + (cb - ca) * (shift / d) : ca;
    return out;
}

bool Sphere::contains_point(const Vec3& point, f32 tolerance) const {
    const f32 limit = sane_radius(radius) + std::max(finite_or_zero(tolerance), 0.0f);
    const Vec3 delta = clean(point) - clean(center);
    return dot(delta, delta) <= limit * limit;
}

bool Sphere::contains_sphere(const Sphere& other, f32 tolerance) const {
    const f32 tol = std::max(finite_or_zero(tolerance), 0.0f);
    const f32 ra = sane_radius(radius);
    const f32 rb = sane_radius(other.radius);
    if (rb > ra + tol) {
        return false;
    }
    const f32 remaining = ra + tol - rb;
    const Vec3 delta = clean(other.center) - clean(center);
    return dot(delta, delta) <= remaining * remaining;
}

bool Sphere::intersects(const Sphere& other, f32 tolerance) const {
    const f32 combined =
        std::max(sane_radius(radius) + sane_radius(other.radius) + finite_or_zero(tolerance), 0.0f);
    const Vec3 delta = clean(other.center) - clean(center);
    return dot(delta, delta) <= combined * combined;
}

f64 Sphere::volume() const {
    const f64 r = static_cast<f64>(sane_radius(radius));
    return (4.0 / 3.0) * std::numbers::pi_v<f64> * r * r * r;
}

f64 Sphere::surface_area() const {
    const f64 r = static_cast<f64>(sane_radius(radius));
    return 4.0 * std::numbers::pi_v<f64> * r * r;
}

Sphere& Sphere::expand_to_include(const Vec3& point) {
    const Vec3 target = clean(point);
    const Vec3 c = clean(center);
    const f32 r = sane_radius(radius);
    const Vec3 delta = target - c;
    const f32 d = length(delta);
    if (d <= r) {
        center = c;
        radius = r;
        return *this;
    }
    const f32 new_radius = (r + d) * 0.5f;
    center = d > 0.0f ? c + delta * ((new_radius - r) / d) : c;
    radius = new_radius;
    return *this;
}

Sphere Sphere::transformed(const Mat4& matrix) const {
    const Vec3 lengths{length(Vec3{matrix.m[0], matrix.m[1], matrix.m[2]}),
                       length(Vec3{matrix.m[4], matrix.m[5], matrix.m[6]}),
                       length(Vec3{matrix.m[8], matrix.m[9], matrix.m[10]})};
    const f32 scale = std::max({lengths.x, lengths.y, lengths.z});
    Sphere out;
    out.center = matrix.transform_point(clean(center));
    out.radius = sane_radius(radius) * (std::isfinite(scale) ? scale : 0.0f);
    return out;
}

} // namespace whale::sphere

// ==== Bounds3.cpp (merged into AABB) ====


namespace whale::bounds3 {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

bool finite_vec(const Vec3& value) {
    return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
}

Vec3 clean_amount(const Vec3& value) {
    return Vec3{finite_or_zero(value.x), finite_or_zero(value.y), finite_or_zero(value.z)};
}

// Replace non-finite components with the box center's component.
Vec3 sanitized_point(const AABB& box, const Vec3& point) {
    const Vec3 c = box.center();
    return Vec3{std::isfinite(point.x) ? point.x : c.x, std::isfinite(point.y) ? point.y : c.y,
                std::isfinite(point.z) ? point.z : c.z};
}

} // namespace

AABB from_points(std::span<const Vec3> points) {
    AABB out;
    for (const Vec3& point : points) {
        if (finite_vec(point)) {
            out.expand(point);
        }
    }
    return out;
}

AABB hull(const AABB& a, const AABB& b) {
    if (!a.is_valid()) {
        return b;
    }
    if (!b.is_valid()) {
        return a;
    }
    AABB out = a;
    out.expand(b);
    return out;
}

f64 volume(const AABB& box) {
    if (!box.is_valid()) {
        return 0.0;
    }
    const Vec3 s = box.size();
    return static_cast<f64>(s.x) * s.y * s.z;
}

f64 surface_area(const AABB& box) {
    if (!box.is_valid()) {
        return 0.0;
    }
    const Vec3 s = box.size();
    const f64 x = s.x;
    const f64 y = s.y;
    const f64 z = s.z;
    return 2.0 * (x * y + y * z + z * x);
}

f32 diagonal_length(const AABB& box) {
    if (!box.is_valid()) {
        return 0.0f;
    }
    return length(box.size());
}

Vec3 closest_point(const AABB& box, const Vec3& point) {
    if (!box.is_valid()) {
        return point;
    }
    const Vec3 p = sanitized_point(box, point);
    return Vec3{std::clamp(p.x, box.min.x, box.max.x), std::clamp(p.y, box.min.y, box.max.y),
                std::clamp(p.z, box.min.z, box.max.z)};
}

f64 distance_squared_to(const AABB& box, const Vec3& point) {
    if (!box.is_valid()) {
        return 0.0;
    }
    const Vec3 closest = closest_point(box, point);
    const Vec3 p = sanitized_point(box, point);
    const f64 dx = static_cast<f64>(p.x) - closest.x;
    const f64 dy = static_cast<f64>(p.y) - closest.y;
    const f64 dz = static_cast<f64>(p.z) - closest.z;
    return dx * dx + dy * dy + dz * dz;
}

f64 distance_to(const AABB& box, const Vec3& point) {
    return std::sqrt(distance_squared_to(box, point));
}

bool contains_interior(const AABB& box, const Vec3& point) {
    return box.is_valid() && point.x > box.min.x && point.x < box.max.x && point.y > box.min.y &&
           point.y < box.max.y && point.z > box.min.z && point.z < box.max.z;
}

bool contains_box(const AABB& box, const AABB& other) {
    if (!box.is_valid() || !other.is_valid()) {
        return false;
    }
    return box.contains(other.min) && box.contains(other.max);
}

std::optional<AABB> overlap_box(const AABB& a, const AABB& b) {
    if (!a.is_valid() || !b.is_valid() || !a.intersects(b)) {
        return std::nullopt;
    }
    AABB out;
    out.min = Vec3{std::max(a.min.x, b.min.x), std::max(a.min.y, b.min.y),
                   std::max(a.min.z, b.min.z)};
    out.max = Vec3{std::min(a.max.x, b.max.x), std::min(a.max.y, b.max.y),
                   std::min(a.max.z, b.max.z)};
    return out;
}

AABB expanded_uniform(const AABB& box, f32 amount) {
    const f32 a = finite_or_zero(amount);
    return expanded_by(box, Vec3{a, a, a});
}

AABB expanded_by(const AABB& box, const Vec3& amount) {
    return expanded_asymmetric(box, amount, amount);
}

AABB expanded_asymmetric(const AABB& box, const Vec3& negative, const Vec3& positive) {
    if (!box.is_valid()) {
        return box;
    }
    const Vec3 neg = clean_amount(negative);
    const Vec3 pos = clean_amount(positive);
    AABB out;
    out.min = Vec3{box.min.x - neg.x, box.min.y - neg.y, box.min.z - neg.z};
    out.max = Vec3{box.max.x + pos.x, box.max.y + pos.y, box.max.z + pos.z};
    // Sides that crossed under shrinkage collapse at the center plane.
    const Vec3 c = box.center();
    if (out.min.x > out.max.x) {
        out.min.x = c.x;
        out.max.x = c.x;
    }
    if (out.min.y > out.max.y) {
        out.min.y = c.y;
        out.max.y = c.y;
    }
    if (out.min.z > out.max.z) {
        out.min.z = c.z;
        out.max.z = c.z;
    }
    return out;
}

AABB shifted_by(const AABB& box, const Vec3& offset) {
    if (!box.is_valid()) {
        return box;
    }
    const Vec3 o = clean_amount(offset);
    AABB out;
    out.min = box.min + o;
    out.max = box.max + o;
    return out;
}

AABB moved_to(const AABB& box, const Vec3& destination) {
    if (!box.is_valid()) {
        return box;
    }
    const Vec3 dest = sanitized_point(box, destination);
    return shifted_by(box, dest - box.center());
}

std::array<Vec3, 8> corners(const AABB& box) {
    std::array<Vec3, 8> out{};
    for (usize i = 0; i < 8; ++i) {
        out[i] = Vec3{(i & 1u) != 0 ? box.max.x : box.min.x, (i & 2u) != 0 ? box.max.y : box.min.y,
                      (i & 4u) != 0 ? box.max.z : box.min.z};
    }
    return out;
}

} // namespace whale::bounds3

// ==== Boxsphere.cpp (merged into AABB) ====


namespace whale::boxsphere {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

Vec3 clean(const Vec3& value) {
    return Vec3{finite_or_zero(value.x), finite_or_zero(value.y), finite_or_zero(value.z)};
}

Vec3 extent_of(const Vec3& value) {
    const Vec3 c = clean(value);
    return Vec3{std::abs(c.x), std::abs(c.y), std::abs(c.z)};
}

f32 sane_radius(f32 radius) { return std::max(finite_or_zero(radius), 0.0f); }

f32 length_of(const Vec3& value) {
    const Vec3 c = clean(value);
    return std::sqrt(static_cast<f64>(c.x) * c.x + static_cast<f64>(c.y) * c.y +
                     static_cast<f64>(c.z) * c.z);
}

f32 distance_between(const Vec3& a, const Vec3& b) { return length_of(clean(a) - clean(b)); }

} // namespace

BoxSphere BoxSphere::from_center_extents_radius(Vec3 center, Vec3 box_extent,
                                                f32 sphere_radius) {
    BoxSphere out;
    out.center = clean(center);
    out.box_extent = extent_of(box_extent);
    out.sphere_radius = sane_radius(sphere_radius);
    return out;
}

BoxSphere BoxSphere::from_aabb(const AABB& box) {
    if (!box.is_valid()) {
        return BoxSphere{};
    }
    BoxSphere out;
    out.center = clean(box.center());
    out.box_extent = extent_of(box.extents());
    out.sphere_radius = length_of(out.box_extent);
    return out;
}

BoxSphere BoxSphere::from_sphere(const sphere::Sphere& sphere) {
    const f32 r = sane_radius(sphere.radius);
    BoxSphere out;
    out.center = clean(sphere.center);
    out.box_extent = Vec3{r, r, r};
    out.sphere_radius = r;
    return out;
}

BoxSphere BoxSphere::from_aabb_and_sphere(const AABB& box, const sphere::Sphere& sphere) {
    BoxSphere out = from_aabb(box);
    if (!box.is_valid()) {
        return out;
    }
    const f32 reach = distance_between(sphere.center, out.center) + sane_radius(sphere.radius);
    out.sphere_radius = std::min(length_of(out.box_extent), reach);
    return out;
}

BoxSphere BoxSphere::from_points(std::span<const Vec3> points) {
    const AABB fitted = bounds3::from_points(points);
    if (!fitted.is_valid()) {
        return BoxSphere{};
    }
    BoxSphere out;
    out.center = clean(fitted.center());
    out.box_extent = extent_of(fitted.extents());
    f64 farthest_sq = 0.0;
    for (const Vec3& point : points) {
        const Vec3 p = clean(point);
        if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
            continue;
        }
        const Vec3 d = p - out.center;
        const f64 sq = static_cast<f64>(d.x) * d.x + static_cast<f64>(d.y) * d.y +
                       static_cast<f64>(d.z) * d.z;
        farthest_sq = std::max(farthest_sq, sq);
    }
    out.sphere_radius = static_cast<f32>(std::sqrt(farthest_sq));
    return out;
}

AABB BoxSphere::get_box() const {
    const Vec3 c = clean(center);
    const Vec3 e = extent_of(box_extent);
    return AABB::from_min_max(c - e, c + e);
}

sphere::Sphere BoxSphere::get_sphere() const {
    return sphere::Sphere{clean(center), sane_radius(sphere_radius)};
}

BoxSphere BoxSphere::merged(const BoxSphere& other) const {
    AABB combined = bounds3::hull(get_box(), other.get_box());
    BoxSphere out;
    out.center = clean(combined.center());
    out.box_extent = extent_of(combined.extents());
    const f32 reach_a = distance_between(center, out.center) + sane_radius(sphere_radius);
    const f32 reach_b = distance_between(other.center, out.center) + sane_radius(other.sphere_radius);
    out.sphere_radius = std::min(length_of(out.box_extent), std::max(reach_a, reach_b));
    return out;
}

BoxSphere BoxSphere::expanded_by(f32 amount) const {
    const f32 a = finite_or_zero(amount);
    BoxSphere out;
    out.center = clean(center);
    const Vec3 e = extent_of(box_extent);
    out.box_extent = Vec3{std::max(e.x + a, 0.0f), std::max(e.y + a, 0.0f),
                          std::max(e.z + a, 0.0f)};
    out.sphere_radius = std::max(sane_radius(sphere_radius) + a, 0.0f);
    return out;
}

BoxSphere BoxSphere::transformed(const Mat4& matrix) const {
    Mat4 m = matrix;
    for (f32& entry : m.m) {
        entry = finite_or_zero(entry);
    }
    BoxSphere out;
    out.center = m.transform_point(clean(center));
    const Vec3 e = extent_of(box_extent);
    const f32 ext[3] = {e.x, e.y, e.z};
    f32 new_ext[3] = {0.0f, 0.0f, 0.0f};
    for (int row = 0; row < 3; ++row) {
        f32 sum = 0.0f;
        for (int col = 0; col < 3; ++col) {
            sum += std::abs(m.m[col * 4 + row]) * ext[col];
        }
        new_ext[row] = sum;
    }
    out.box_extent = Vec3{new_ext[0], new_ext[1], new_ext[2]};
    const f32 scale = std::max({length_of(Vec3{m.m[0], m.m[1], m.m[2]}),
                                length_of(Vec3{m.m[4], m.m[5], m.m[6]}),
                                length_of(Vec3{m.m[8], m.m[9], m.m[10]})});
    const f32 scaled = sane_radius(sphere_radius) * scale;
    out.sphere_radius = std::min(scaled, length_of(out.box_extent));
    return out;
}

bool BoxSphere::contains(const Vec3& point) const { return get_box().contains(clean(point)); }

bool BoxSphere::contains_in_sphere(const Vec3& point) const {
    return get_sphere().contains_point(clean(point));
}

f64 BoxSphere::distance_squared_to_point(const Vec3& point) const {
    return bounds3::distance_squared_to(get_box(), clean(point));
}

bool BoxSphere::is_degenerate() const {
    const Vec3 e = extent_of(box_extent);
    return e.x == 0.0f && e.y == 0.0f && e.z == 0.0f && sane_radius(sphere_radius) == 0.0f;
}

bool spheres_intersect(const BoxSphere& a, const BoxSphere& b, f32 tolerance) {
    const f32 combined = std::max(
        sane_radius(a.sphere_radius) + sane_radius(b.sphere_radius) + finite_or_zero(tolerance),
        0.0f);
    const Vec3 d = clean(a.center) - clean(b.center);
    const f64 dist_sq = static_cast<f64>(d.x) * d.x + static_cast<f64>(d.y) * d.y +
                        static_cast<f64>(d.z) * d.z;
    return dist_sq <= static_cast<f64>(combined) * combined;
}

bool boxes_intersect(const BoxSphere& a, const BoxSphere& b) {
    return a.get_box().intersects(b.get_box());
}

Builder& Builder::operator+=(const BoxSphere& other) {
    current = current.has_value() ? current->merged(other) : other;
    return *this;
}

Builder& Builder::operator+=(const AABB& box) { return *this += BoxSphere::from_aabb(box); }

Builder& Builder::operator+=(const sphere::Sphere& sphere) {
    return *this += BoxSphere::from_sphere(sphere);
}

Builder& Builder::operator+=(const Vec3& point) {
    return *this += BoxSphere::from_center_extents_radius(point, Vec3{0, 0, 0}, 0.0f);
}

BoxSphere Builder::build() const { return current.value_or(BoxSphere{}); }

} // namespace whale::boxsphere

// ==== Box2d.cpp (merged into AABB) ====


namespace whale::box2d {
namespace {

bool finite_vec2(Vec2 value) { return std::isfinite(value.x) && std::isfinite(value.y); }

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

} // namespace

Box2 Box2::from_min_max(Vec2 a, Vec2 b) {
    Box2 out;
    out.min = Vec2{std::min(a.x, b.x), std::min(a.y, b.y)};
    out.max = Vec2{std::max(a.x, b.x), std::max(a.y, b.y)};
    out.valid = finite_vec2(out.min) && finite_vec2(out.max);
    if (!out.valid) {
        out.min = Vec2{};
        out.max = Vec2{};
    }
    return out;
}

Box2 Box2::from_center_extents(Vec2 center, Vec2 extents) {
    const Vec2 half{std::abs(finite_or_zero(extents.x)), std::abs(finite_or_zero(extents.y))};
    return from_min_max(Vec2{center.x - half.x, center.y - half.y},
                         Vec2{center.x + half.x, center.y + half.y});
}

Box2 Box2::from_points(std::span<const Vec2> points) {
    Box2 out;
    for (const Vec2& point : points) {
        out.expand_to_include(point);
    }
    return out;
}

Vec2 Box2::size() const {
    if (!valid) {
        return Vec2{};
    }
    return Vec2{max.x - min.x, max.y - min.y};
}

Vec2 Box2::center() const {
    if (!valid) {
        return Vec2{};
    }
    // min + half the size avoids overflow for large same-sign coords.
    return min + size() * 0.5f;
}

f32 Box2::area() const {
    if (!valid) {
        return 0.0f;
    }
    const Vec2 s = size();
    return s.x * s.y;
}

bool Box2::contains(Vec2 point) const {
    return valid && point.x >= min.x && point.x <= max.x && point.y >= min.y && point.y <= max.y;
}

bool Box2::contains_interior(Vec2 point) const {
    return valid && point.x > min.x && point.x < max.x && point.y > min.y && point.y < max.y;
}

bool Box2::contains_box(const Box2& other) const {
    return valid && other.valid && contains(other.min) && contains(other.max);
}

bool Box2::intersects(const Box2& other) const {
    if (!valid || !other.valid) {
        return false;
    }
    return min.x <= other.max.x && other.min.x <= max.x && min.y <= other.max.y &&
           other.min.y <= max.y;
}

std::optional<Box2> Box2::overlap(const Box2& other) const {
    if (!intersects(other)) {
        return std::nullopt;
    }
    Box2 out;
    out.min = Vec2{std::max(min.x, other.min.x), std::max(min.y, other.min.y)};
    out.max = Vec2{std::min(max.x, other.max.x), std::min(max.y, other.max.y)};
    out.valid = true;
    return out;
}

Vec2 Box2::closest_point(Vec2 point) const {
    if (!valid) {
        return point;
    }
    return Vec2{std::clamp(point.x, min.x, max.x), std::clamp(point.y, min.y, max.y)};
}

f32 Box2::distance_squared_to(Vec2 point) const {
    if (!valid) {
        return 0.0f;
    }
    const Vec2 closest = closest_point(point);
    const f32 dx = point.x - closest.x;
    const f32 dy = point.y - closest.y;
    return dx * dx + dy * dy;
}

Box2& Box2::expand_to_include(Vec2 point) {
    if (!finite_vec2(point)) {
        return *this;
    }
    if (!valid) {
        min = point;
        max = point;
        valid = true;
        return *this;
    }
    min.x = std::min(min.x, point.x);
    min.y = std::min(min.y, point.y);
    max.x = std::max(max.x, point.x);
    max.y = std::max(max.y, point.y);
    return *this;
}

Box2& Box2::include_box(const Box2& other) {
    if (!other.valid) {
        return *this;
    }
    if (!valid) {
        *this = other;
        return *this;
    }
    expand_to_include(other.min);
    expand_to_include(other.max);
    return *this;
}

Box2 Box2::expanded_by(f32 amount) const { return expanded_by(Vec2{amount, amount}); }

Box2 Box2::expanded_by(Vec2 amount) const {
    if (!valid) {
        return *this;
    }
    const f32 ax = finite_or_zero(amount.x);
    const f32 ay = finite_or_zero(amount.y);
    Box2 out = *this;
    out.min = Vec2{min.x - ax, min.y - ay};
    out.max = Vec2{max.x + ax, max.y + ay};
    // Shrinking past zero: collapse crossed sides at the center line
    // instead of inverting the box.
    const Vec2 c = center();
    if (out.min.x > out.max.x) {
        out.min.x = c.x;
        out.max.x = c.x;
    }
    if (out.min.y > out.max.y) {
        out.min.y = c.y;
        out.max.y = c.y;
    }
    return out;
}

Box2 Box2::shifted_by(Vec2 offset) const {
    if (!valid) {
        return *this;
    }
    Box2 out = *this;
    out.min = min + offset;
    out.max = max + offset;
    return out;
}

Box2 Box2::moved_to(Vec2 destination) const {
    if (!valid || !finite_vec2(destination)) {
        return *this;
    }
    return shifted_by(destination - center());
}

bool Box2::near_equal(const Box2& other, f32 tolerance) const {
    if (valid != other.valid) {
        return false;
    }
    if (!valid) {
        return true;
    }
    const f32 tol = std::abs(finite_or_zero(tolerance));
    return std::abs(min.x - other.min.x) <= tol && std::abs(min.y - other.min.y) <= tol &&
           std::abs(max.x - other.max.x) <= tol && std::abs(max.y - other.max.y) <= tol;
}

} // namespace whale::box2d

// ==== Rect.cpp (merged into AABB) ====


namespace whale::rect {

IntRect IntRect::clipped(const IntRect& other) const {
    IntRect out;
    out.min = ivec::IVec2{std::max(min.x, other.min.x), std::max(min.y, other.min.y)};
    out.max = ivec::IVec2{std::max(out.min.x, std::min(max.x, other.max.x)),
                          std::max(out.min.y, std::min(max.y, other.max.y))};
    return out;
}

IntRect IntRect::hull(const IntRect& other) const {
    return IntRect{{std::min(min.x, other.min.x), std::min(min.y, other.min.y)},
                   {std::max(max.x, other.max.x), std::max(max.y, other.max.y)}};
}

ivec::IVec2 IntRect::center() const {
    return ivec::IVec2{min.x + static_cast<i32>((static_cast<i64>(max.x) - min.x) / 2),
                       min.y + static_cast<i32>((static_cast<i64>(max.y) - min.y) / 2)};
}

ivec::IVec2 IntRect::extents() const {
    return ivec::IVec2{static_cast<i32>((static_cast<i64>(max.x) - min.x) / 2),
                       static_cast<i32>((static_cast<i64>(max.y) - min.y) / 2)};
}

} // namespace whale::rect

// ==== Plane.cpp (merged into AABB) ====


namespace whale::plane {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

Vec3 clean(const Vec3& value) {
    return Vec3{finite_or_zero(value.x), finite_or_zero(value.y), finite_or_zero(value.z)};
}

bool normalize_into(Vec3& out, const Vec3& value) {
    const f32 magnitude = length(value);
    if (!(magnitude > 1e-12f) || !std::isfinite(magnitude)) {
        return false;
    }
    out = value / magnitude;
    return true;
}

Vec3 transform_point(const Mat4& m, const Vec3& p) {
    return Vec3{m.m[0] * p.x + m.m[4] * p.y + m.m[8] * p.z + m.m[12],
                m.m[1] * p.x + m.m[5] * p.y + m.m[9] * p.z + m.m[13],
                m.m[2] * p.x + m.m[6] * p.y + m.m[10] * p.z + m.m[14]};
}

} // namespace

Plane from_normal_and_point(const Vec3& normal, const Vec3& point) {
    Vec3 unit;
    if (!normalize_into(unit, normal)) {
        return Plane{};
    }
    Plane plane;
    plane.normal = unit;
    plane.distance = -dot(unit, clean(point));
    return plane;
}

std::optional<Plane> from_triplet(const Vec3& a, const Vec3& b, const Vec3& c) {
    Vec3 unit;
    if (!normalize_into(unit, cross(clean(b) - clean(a), clean(c) - clean(a)))) {
        return std::nullopt;
    }
    Plane plane;
    plane.normal = unit;
    plane.distance = -dot(unit, clean(a));
    return plane;
}

Vec3 closest_point(const Plane& plane, const Vec3& point) {
    const Vec3 p = clean(point);
    Vec3 unit;
    if (!normalize_into(unit, plane.normal)) {
        return p;
    }
    const f32 magnitude = length(plane.normal);
    const f32 signed_distance = dot(unit, p) + finite_or_zero(plane.distance) / magnitude;
    return p - unit * signed_distance;
}

f32 distance_to_point(const Plane& plane, const Vec3& point) {
    return std::abs(plane.signed_distance(clean(point)));
}

Plane flipped(const Plane& plane) {
    Plane out;
    out.normal = plane.normal * -1.0f;
    out.distance = -finite_or_zero(plane.distance);
    return out;
}

Plane transformed(const Plane& plane, const Mat4& matrix) {
    Plane normalized = plane;
    normalized.normalize();
    const Vec3 n = normalized.normal;
    if (!(length(n) > 1e-12f)) {
        return plane;
    }
    // Upper 3x3 rows: row r = (m[r], m[4+r], m[8+r]).
    const Vec3 row0{matrix.m[0], matrix.m[4], matrix.m[8]};
    const Vec3 row1{matrix.m[1], matrix.m[5], matrix.m[9]};
    const Vec3 row2{matrix.m[2], matrix.m[6], matrix.m[10]};
    const f32 det = dot(row0, cross(row1, row2));
    if (!(std::abs(det) > 1e-18f) || !std::isfinite(det)) {
        return plane;
    }
    // Cofactor matrix (the inverse-transpose up to the determinant sign).
    Vec3 cof0 = cross(row1, row2);
    Vec3 cof1 = cross(row2, row0);
    Vec3 cof2 = cross(row0, row1);
    if (det < 0.0f) {
        cof0 = cof0 * -1.0f;
        cof1 = cof1 * -1.0f;
        cof2 = cof2 * -1.0f;
    }
    // Apply cofactor matrix rows to the normal.
    const Vec3 transformed_normal{dot(cof0, n), dot(cof1, n), dot(cof2, n)};
    Vec3 new_normal;
    if (!normalize_into(new_normal, transformed_normal)) {
        return plane;
    }
    const Vec3 on_plane = n * (-normalized.distance);
    const Vec3 moved_point = transform_point(matrix, on_plane);
    Plane out;
    out.normal = new_normal;
    out.distance = -dot(new_normal, moved_point);
    return out;
}

} // namespace whale::plane

// ==== Closest.cpp (merged into AABB) ====


namespace whale::closest {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

Vec3 clean(const Vec3& value) {
    return Vec3{finite_or_zero(value.x), finite_or_zero(value.y), finite_or_zero(value.z)};
}

f32 distance_squared_to(const Vec3& a, const Vec3& b) {
    const Vec3 diff = a - b;
    return dot(diff, diff);
}

} // namespace

SegmentHit closest_on_segment(const Vec3& point, const Vec3& a, const Vec3& b) {
    const Vec3 p = clean(point);
    const Vec3 start = clean(a);
    const Vec3 end = clean(b);
    const Vec3 ab = end - start;
    const f32 length_squared = dot(ab, ab);
    SegmentHit hit;
    hit.t = length_squared > 0.0f ? std::clamp(dot(p - start, ab) / length_squared, 0.0f, 1.0f) : 0.0f;
    hit.point = start + ab * hit.t;
    hit.distance = length(p - hit.point);
    return hit;
}

f32 distance_to_segment(const Vec3& point, const Vec3& a, const Vec3& b) {
    return closest_on_segment(point, a, b).distance;
}

Vec3 closest_on_aabb(const Vec3& point, const AABB& box) {
    const Vec3 p = clean(point);
    return Vec3{std::clamp(p.x, box.min.x, box.max.x), std::clamp(p.y, box.min.y, box.max.y),
                std::clamp(p.z, box.min.z, box.max.z)};
}

Vec3 closest_on_sphere(const Vec3& point, const Vec3& center, f32 radius) {
    const Vec3 p = clean(point);
    const Vec3 c = clean(center);
    const f32 r = std::max(finite_or_zero(radius), 0.0f);
    const Vec3 offset = p - c;
    const f32 magnitude = length(offset);
    if (!(magnitude > 1e-12f)) {
        return Vec3{c.x + r, c.y, c.z};
    }
    return c + offset * (r / magnitude);
}

Vec3 closest_on_triangle(const Vec3& point, const Vec3& a, const Vec3& b, const Vec3& c) {
    const Vec3 p = clean(point);
    const Vec3 pa = clean(a);
    const Vec3 pb = clean(b);
    const Vec3 pc = clean(c);

    Vec3 best = closest_on_segment(p, pa, pb).point;
    f32 best_distance = distance_squared_to(p, best);
    const auto consider = [&](const Vec3& candidate) {
        const f32 d = distance_squared_to(p, candidate);
        if (d < best_distance) {
            best_distance = d;
            best = candidate;
        }
    };
    consider(closest_on_segment(p, pb, pc).point);
    consider(closest_on_segment(p, pc, pa).point);

    const Vec3 ab = pb - pa;
    const Vec3 ac = pc - pa;
    const Vec3 normal = cross(ab, ac);
    if (dot(normal, normal) > 1e-24f) {
        const Vec3 unit = normal / length(normal);
        const Vec3 projected = p - unit * dot(p - pa, unit);
        const Vec3 ap = projected - pa;
        const f32 d00 = dot(ab, ab);
        const f32 d01 = dot(ab, ac);
        const f32 d11 = dot(ac, ac);
        const f32 d20 = dot(ap, ab);
        const f32 d21 = dot(ap, ac);
        const f32 denom = d00 * d11 - d01 * d01;
        if (std::abs(denom) > 1e-24f) {
            const f32 v = (d11 * d20 - d01 * d21) / denom;
            const f32 w = (d00 * d21 - d01 * d20) / denom;
            if (v >= 0.0f && w >= 0.0f && v + w <= 1.0f) {
                consider(pa + ab * v + ac * w);
            }
        }
    }
    return best;
}

f32 distance_to_triangle(const Vec3& point, const Vec3& a, const Vec3& b, const Vec3& c) {
    return length(clean(point) - closest_on_triangle(point, a, b, c));
}

} // namespace whale::closest

// ==== Capsule.cpp (merged into AABB) ====


namespace whale::capsule {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

Vec3 clean(const Vec3& value) {
    return Vec3{finite_or_zero(value.x), finite_or_zero(value.y), finite_or_zero(value.z)};
}

bool normalize_into(Vec3& out, const Vec3& value) {
    const f32 magnitude = length(value);
    if (!(magnitude > 1e-12f) || !std::isfinite(magnitude)) {
        return false;
    }
    out = value / magnitude;
    return true;
}

f32 sane_radius(f32 radius) { return std::max(finite_or_zero(radius), 0.0f); }

} // namespace

Capsule Capsule::from_segment(const Vec3& a, const Vec3& b, f32 radius) {
    const Vec3 start = clean(a);
    const Vec3 end = clean(b);
    Capsule capsule;
    capsule.center = (start + end) * 0.5f;
    capsule.radius = sane_radius(radius);
    Vec3 axis;
    if (normalize_into(axis, end - start)) {
        capsule.axis = axis;
        capsule.half_length = length(end - start) * 0.5f;
    } else {
        capsule.axis = Vec3{1.0f, 0.0f, 0.0f};
        capsule.half_length = 0.0f;
    }
    return capsule;
}

Capsule Capsule::from_axis(const Vec3& center, const Vec3& axis, f32 half_length, f32 radius) {
    Capsule capsule;
    capsule.center = clean(center);
    Vec3 unit;
    capsule.axis = normalize_into(unit, axis) ? unit : Vec3{0.0f, 1.0f, 0.0f};
    capsule.half_length = std::max(finite_or_zero(half_length), 0.0f);
    capsule.radius = sane_radius(radius);
    return capsule;
}

std::pair<Vec3, Vec3> Capsule::segment_endpoints() const {
    const Vec3 offset = axis * half_length;
    return {center - offset, center + offset};
}

f32 Capsule::signed_distance(const Vec3& point) const {
    const auto [a, b] = segment_endpoints();
    return closest::distance_to_segment(clean(point), a, b) - sane_radius(radius);
}

bool Capsule::contains(const Vec3& point, f32 tolerance) const {
    return signed_distance(point) <= std::max(finite_or_zero(tolerance), 0.0f);
}

Vec3 Capsule::closest_surface_point(const Vec3& point) const {
    const auto [a, b] = segment_endpoints();
    const Vec3 p = clean(point);
    const closest::SegmentHit spine = closest::closest_on_segment(p, a, b);
    const f32 r = sane_radius(radius);
    Vec3 direction = p - spine.point;
    if (!(length(direction) > 1e-12f)) {
        // Point is on the spine: pick any unit perpendicular to the axis
        // (least-aligned basis axis cross the capsule axis).
        const Vec3 basis[3] = {Vec3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}};
        int best_index = 0;
        f32 best_alignment = std::abs(dot(axis, basis[0]));
        for (int i = 1; i < 3; ++i) {
            const f32 alignment = std::abs(dot(axis, basis[i]));
            if (alignment < best_alignment) {
                best_alignment = alignment;
                best_index = i;
            }
        }
        Vec3 perpendicular;
        if (!normalize_into(perpendicular, cross(axis, basis[best_index]))) {
            perpendicular = Vec3{1, 0, 0};
        }
        direction = perpendicular;
    } else {
        direction = direction / length(direction);
    }
    return spine.point + direction * r;
}

} // namespace whale::capsule

// ==== Convexhull.cpp (merged into AABB) ====

namespace whale::convexhull {
namespace {

// Exercise the common shapes in this TU so the header is also
// compiled standalone.
[[maybe_unused]] const bool kConvexhullInstantiated = [] {
    const Vec2 points[] = {{0.0f, 0.0f}, {2.0f, 0.0f}, {1.0f, 1.0f}, {0.0f, 2.0f}, {2.0f, 2.0f}};
    return hull_indices(points).size() == 4;
}();

} // namespace
} // namespace whale::convexhull

// ==== Axis.cpp (merged into AABB) ====

namespace whale::axisedge {
namespace {

// Exercise the common shapes in this TU so the header is also
// compiled standalone.
[[maybe_unused]] const bool kAxisInstantiated = [] {
    const Edge edge{Vec3{0.0f, 0.0f, 0.0f}, Vec3{3.0f, 4.0f, 0.0f}};
    return from_axis_list(AxisList::Forward) == Axis::X && edge.length() == 5.0f;
}();

} // namespace
} // namespace whale::axisedge

