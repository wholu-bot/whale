#include "whale/cone/Cone.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

namespace whale::cone {
namespace {

constexpr double kEps = 1.0e-9;
constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;

struct D3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

D3 operator+(const D3& a, const D3& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
D3 operator-(const D3& a, const D3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
D3 operator*(const D3& a, double s) { return {a.x * s, a.y * s, a.z * s}; }
double dot(const D3& a, const D3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
D3 cross(const D3& a, const D3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
double length2_of(const D3& a) { return dot(a, a); }
double coord(const D3& a, int axis_index) {
    return axis_index == 0 ? a.x : (axis_index == 1 ? a.y : a.z);
}

double finite_or_zero(f32 value) { return std::isfinite(value) ? static_cast<double>(value) : 0.0; }

D3 clean_point(Vec3 value) {
    return {finite_or_zero(value.x), finite_or_zero(value.y), finite_or_zero(value.z)};
}

double clean_non_negative(f32 value) { return std::max(0.0, finite_or_zero(value)); }

// A cone with its axis normalised and its half-angle cosines resolved.
// `valid` is false for a degenerate axis.
struct Prepared {
    D3 apex{};
    D3 axis{};
    double cos_t = 1.0;
    double sin_t = 0.0;
    bool valid = false;
};

Prepared prepare(const Cone& cone) {
    Prepared prepared;
    prepared.apex = clean_point(cone.apex);
    const D3 axis = clean_point(cone.axis);
    const double length2 = length2_of(axis);
    if (!(length2 > 0.0) || !std::isfinite(length2)) {
        return prepared;
    }
    prepared.axis = axis * (1.0 / std::sqrt(length2));
    prepared.cos_t = std::clamp(finite_or_zero(cone.cos_half_angle), 0.0, 1.0);
    prepared.sin_t = std::sqrt(std::max(0.0, 1.0 - prepared.cos_t * prepared.cos_t));
    prepared.valid = true;
    return prepared;
}

// Closed point-in-cone: forward side of the apex, and within the
// half-angle (squared, so the apex itself reads as inside).
bool point_in_cone(const Prepared& cone, const D3& point) {
    const D3 d = point - cone.apex;
    const double axial = dot(d, cone.axis);
    if (axial < 0.0) {
        return false;
    }
    return cone.cos_t * cone.cos_t * length2_of(d) <= axial * axial;
}

bool point_in_curved(const Prepared& cone, const D3& point, double reach) {
    const D3 d = point - cone.apex;
    const double scale = std::max(1.0, reach * reach);
    return length2_of(d) <= reach * reach + kEps * scale && point_in_cone(cone, point);
}

// ---------------------------------------------------------------------------
// Ray against the infinite cone, in double. The inside stretch is where
// the quadratic (within the half-angle) and the linear bound (forward of
// the apex) both hold; classify the open stretches between their roots
// plus the roots themselves, and merge over t >= 0.
// ---------------------------------------------------------------------------

struct IntervalD {
    bool hit = false;
    double lo = 0.0;
    double hi = 0.0;
};

bool ray_point_in_cone(const Prepared& cone, const D3& oa, const D3& rd, double t) {
    const D3 w = oa + rd * t;
    const double axial = dot(w, cone.axis);
    if (axial < 0.0) {
        return false;
    }
    return cone.cos_t * cone.cos_t * length2_of(w) <= axial * axial;
}

IntervalD ray_interval_d(const Prepared& cone, const D3& origin, const D3& direction) {
    IntervalD result;
    const D3 oa = origin - cone.apex;
    const D3 rd = direction;
    if (length2_of(rd) == 0.0) {
        if (ray_point_in_cone(cone, oa, rd, 0.0)) {
            result.hit = true;
            result.lo = 0.0;
            result.hi = 0.0;
        }
        return result;
    }

    const double z0 = dot(oa, cone.axis);
    const double zd = dot(rd, cone.axis);
    const double c2 = cone.cos_t * cone.cos_t;
    // q(t) = axial(t)^2 - cos^2 * |oa + t rd|^2, a quadratic in t.
    const double a2 = zd * zd - c2 * length2_of(rd);
    const double a1 = 2.0 * (z0 * zd - c2 * dot(oa, rd));
    const double a0 = z0 * z0 - c2 * length2_of(oa);

    std::vector<double> critical{0.0};
    if (zd != 0.0) {
        critical.push_back(-z0 / zd);
    }
    if (a2 == 0.0) {
        if (a1 != 0.0) {
            critical.push_back(-a0 / a1);
        }
    } else {
        const double discriminant = a1 * a1 - 4.0 * a2 * a0;
        if (discriminant > 0.0) {
            const double root = std::sqrt(discriminant);
            // The cancellation-safe pairing: whichever of -a1 -/+ root
            // loses less against -a1 carries the smaller magnitude root.
            const double q = a1 >= 0.0 ? -0.5 * (a1 + root) : -0.5 * (a1 - root);
            critical.push_back(q / a2);
            critical.push_back(a0 / (q == 0.0 ? 1.0 : q));
        } else if (discriminant == 0.0) {
            critical.push_back(-a1 / (2.0 * a2));
        }
    }
    std::sort(critical.begin(), critical.end());
    critical.erase(std::unique(critical.begin(), critical.end()), critical.end());

    const double infinity = std::numeric_limits<double>::infinity();
    // Pieces in order: each critical point, then the open stretch after
    // it. Clip each piece to t >= 0 and merge the inside ones.
    for (std::size_t i = 0; i < critical.size(); ++i) {
        const double point_t = critical[i];
        const double seg_hi = i + 1 < critical.size() ? critical[i + 1] : infinity;
        const double samples[2] = {point_t, std::isfinite(seg_hi) ? 0.5 * (point_t + seg_hi)
                                                                  : point_t + 1.0 + std::fabs(point_t)};
        const double bounds[2][2] = {{point_t, point_t}, {point_t, seg_hi}};
        for (int piece = 0; piece < 2; ++piece) {
            const double piece_lo = std::max(bounds[piece][0], 0.0);
            const double piece_hi = bounds[piece][1];
            if (piece_hi < 0.0 || piece_hi < piece_lo) {
                continue;
            }
            if (!ray_point_in_cone(cone, oa, rd, samples[piece])) {
                continue;
            }
            if (!result.hit) {
                result.hit = true;
                result.lo = piece_lo;
                result.hi = piece_hi;
            } else {
                result.hi = piece_hi;
            }
        }
    }
    return result;
}

// ---------------------------------------------------------------------------
// Slab tests and the angular sweeps the face and rim curves are read by.
// A curve parametrised by an angle phi carries each coordinate as
// a + b cos(phi) + c sin(phi); inside-ness of a point on the curve can
// only change where one of those expressions reaches a bound, so
// checking every such critical angle plus one midpoint per arc between
// consecutive critical angles decides the whole curve.
// ---------------------------------------------------------------------------

void add_critical(std::vector<double>& angles, double a, double b, double c, double target) {
    const double amplitude = std::hypot(b, c);
    if (!(amplitude > 0.0)) {
        return;
    }
    double ratio = (target - a) / amplitude;
    if (ratio < -1.0 || ratio > 1.0) {
        if (ratio < -1.0 - 1.0e-12 || ratio > 1.0 + 1.0e-12) {
            return;
        }
        ratio = std::clamp(ratio, -1.0, 1.0);
    }
    const double base = std::atan2(c, b);
    const double delta = std::acos(std::clamp(ratio, -1.0, 1.0));
    for (double angle : {base + delta, base - delta}) {
        double wrapped = std::fmod(angle, kTwoPi);
        if (wrapped < 0.0) {
            wrapped += kTwoPi;
        }
        angles.push_back(wrapped);
    }
}

// The critical angles and one midpoint per arc between them (cyclically),
// plus a lone representative angle when nothing crosses a bound.
std::vector<double> sweep_candidates(std::vector<double> critical) {
    if (critical.empty()) {
        return {0.0};
    }
    std::sort(critical.begin(), critical.end());
    std::vector<double> candidates = critical;
    const std::size_t count = critical.size();
    for (std::size_t i = 0; i < count; ++i) {
        const double from = critical[i];
        double to = critical[(i + 1) % count];
        if (i + 1 == count) {
            to += kTwoPi;
        }
        if (to - from > 1.0e-12) {
            candidates.push_back(std::fmod(0.5 * (from + to), kTwoPi));
        }
    }
    return candidates;
}

bool segment_hits_box(const D3& origin, const D3& direction, double t_max, const D3& lo,
                      const D3& hi) {
    double t_lo = 0.0;
    double t_hi = t_max;
    const double o[3] = {origin.x, origin.y, origin.z};
    const double d[3] = {direction.x, direction.y, direction.z};
    const double b_lo[3] = {lo.x, lo.y, lo.z};
    const double b_hi[3] = {hi.x, hi.y, hi.z};
    for (int axis_index = 0; axis_index < 3; ++axis_index) {
        if (d[axis_index] == 0.0) {
            if (o[axis_index] < b_lo[axis_index] || o[axis_index] > b_hi[axis_index]) {
                return false;
            }
            continue;
        }
        double near_t = (b_lo[axis_index] - o[axis_index]) / d[axis_index];
        double far_t = (b_hi[axis_index] - o[axis_index]) / d[axis_index];
        if (near_t > far_t) {
            std::swap(near_t, far_t);
        }
        t_lo = std::max(t_lo, near_t);
        t_hi = std::min(t_hi, far_t);
        if (t_lo > t_hi) {
            return false;
        }
    }
    return true;
}

bool point_in_box_tol(const D3& point, const D3& lo, const D3& hi, double eps) {
    return point.x >= lo.x - eps && point.x <= hi.x + eps && point.y >= lo.y - eps &&
           point.y <= hi.y + eps && point.z >= lo.z - eps && point.z <= hi.z + eps;
}

// An orthonormal pair perpendicular to a unit axis.
void perpendicular_basis(const D3& axis, D3& e1, D3& e2) {
    const D3 helper = std::fabs(axis.x) <= std::fabs(axis.y) && std::fabs(axis.x) <= std::fabs(axis.z)
                          ? D3{1.0, 0.0, 0.0}
                          : (std::fabs(axis.y) <= std::fabs(axis.z) ? D3{0.0, 1.0, 0.0}
                                                                     : D3{0.0, 0.0, 1.0});
    const D3 u = cross(axis, helper);
    const double len = std::sqrt(length2_of(u));
    e1 = u * (1.0 / len);
    e2 = cross(axis, e1);
}

} // namespace

bool sphere_intersects_cone(const Cone& cone, Vec3 center, f32 radius) {
    const Prepared prepared = prepare(cone);
    if (!prepared.valid) {
        return false;
    }
    const double r = clean_non_negative(radius);
    const D3 d = clean_point(center) - prepared.apex;
    if (point_in_cone(prepared, clean_point(center))) {
        return true;
    }
    // Outside: the closest cone point lies on the lateral ray, in the
    // meridian plane. Its parameter along that ray is the projection of
    // the centre onto the ray direction, clamped at the apex.
    const double axial = dot(d, prepared.axis);
    const double radial = std::sqrt(std::max(0.0, length2_of(d) - axial * axial));
    const double along = axial * prepared.cos_t + radial * prepared.sin_t;
    double distance2 = length2_of(d);
    if (along > 0.0) {
        distance2 -= along * along;
    }
    return distance2 <= r * r;
}

RayInterval ray_cone_interval(const Cone& cone, Vec3 origin, Vec3 direction) {
    RayInterval result;
    const Prepared prepared = prepare(cone);
    if (!prepared.valid) {
        return result;
    }
    const IntervalD interval =
        ray_interval_d(prepared, clean_point(origin), clean_point(direction));
    if (!interval.hit) {
        return result;
    }
    result.hit = true;
    result.lo = static_cast<f32>(std::max(0.0, interval.lo));
    result.hi = static_cast<f32>(interval.hi);
    return result;
}

bool aabb_intersects_curved_cone(const Cone& cone, f32 reach, const AABB& box) {
    const Prepared prepared = prepare(cone);
    if (!prepared.valid || !box.is_valid()) {
        return false;
    }
    const double box_lo_f[3] = {box.min.x, box.min.y, box.min.z};
    const double box_hi_f[3] = {box.max.x, box.max.y, box.max.z};
    for (int i = 0; i < 3; ++i) {
        if (!std::isfinite(box_lo_f[i]) || !std::isfinite(box_hi_f[i])) {
            return false;
        }
    }
    const D3 lo = clean_point(box.min);
    const D3 hi = clean_point(box.max);
    const double r = clean_non_negative(reach);
    const double scale = std::max({1.0, std::fabs(lo.x), std::fabs(hi.x), std::fabs(lo.y),
                                   std::fabs(hi.y), std::fabs(lo.z), std::fabs(hi.z),
                                   std::fabs(prepared.apex.x), std::fabs(prepared.apex.y),
                                   std::fabs(prepared.apex.z), r});
    const double eps = kEps * scale;

    // The apex and the axis segment: the cone's own spine inside the box
    // (the segment includes the apex and the reach sphere's pole).
    // The axis segment (apex included) is part of the curved cone.
    if (segment_hits_box(prepared.apex, prepared.axis, r, lo, hi)) {
        return true;
    }

    const auto in_curved = [&](const D3& point) { return point_in_curved(prepared, point, r); };

    // Corners (also the ends of the edges below).
    for (int mask = 0; mask < 8; ++mask) {
        const D3 corner{(mask & 1) ? hi.x : lo.x, (mask & 2) ? hi.y : lo.y,
                        (mask & 4) ? hi.z : lo.z};
        if (in_curved(corner)) {
            return true;
        }
    }

    // Edges: each edge's stretch inside the infinite cone against its
    // stretch inside the reach sphere, closed intervals throughout.
    {
        const D3 dirs[3] = {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
        for (int dir_axis = 0; dir_axis < 3; ++dir_axis) {
            const int other1 = (dir_axis + 1) % 3;
            const int other2 = (dir_axis + 2) % 3;
            const double span = coord(hi, dir_axis) - coord(lo, dir_axis);
            for (int corner_mask = 0; corner_mask < 4; ++corner_mask) {
                const double o1 = (corner_mask & 1) ? coord(hi, other1) : coord(lo, other1);
                const double o2 = (corner_mask & 2) ? coord(hi, other2) : coord(lo, other2);
                // The edge origin: lo along its own axis, the chosen
                // corner along the other two.
                double oc[3] = {coord(lo, 0), coord(lo, 1), coord(lo, 2)};
                oc[dir_axis] = coord(lo, dir_axis);
                oc[other1] = o1;
                oc[other2] = o2;
                const D3 origin{oc[0], oc[1], oc[2]};

                const IntervalD cone_iv = ray_interval_d(prepared, origin, dirs[dir_axis]);
                if (!cone_iv.hit) {
                    continue;
                }
                const D3 rel = origin - prepared.apex;
                const double b = dot(rel, dirs[dir_axis]);
                const double cc = length2_of(rel) - r * r;
                const double disc = b * b - cc;
                if (disc < 0.0) {
                    continue;
                }
                const double root = std::sqrt(disc);
                const double s_lo = std::max(-b - root, 0.0);
                const double s_hi = std::min(-b + root, span);
                if (s_lo > s_hi) {
                    continue;
                }
                if (std::max(cone_iv.lo, s_lo) <= std::min(cone_iv.hi, s_hi) + eps) {
                    return true;
                }
            }
        }
    }

    D3 e1{};
    D3 e2{};
    perpendicular_basis(prepared.axis, e1, e2);

    // The rim circle, where the lateral surface meets the reach sphere:
    // decided by the same angular sweep against the box slabs.
    if (r > 0.0 && prepared.sin_t > 0.0) {
        const D3 centre = prepared.apex + prepared.axis * (r * prepared.cos_t);
        const double rim_radius = r * prepared.sin_t;
        std::vector<double> critical;
        const double ccoord[3] = {centre.x, centre.y, centre.z};
        const double e1c[3] = {e1.x, e1.y, e1.z};
        const double e2c[3] = {e2.x, e2.y, e2.z};
        const double lo_c[3] = {lo.x, lo.y, lo.z};
        const double hi_c[3] = {hi.x, hi.y, hi.z};
        for (int i = 0; i < 3; ++i) {
            add_critical(critical, ccoord[i], rim_radius * e1c[i], rim_radius * e2c[i], lo_c[i]);
            add_critical(critical, ccoord[i], rim_radius * e1c[i], rim_radius * e2c[i], hi_c[i]);
        }
        for (double angle : sweep_candidates(critical)) {
            const D3 point = centre + (e1 * std::cos(angle) + e2 * std::sin(angle)) * rim_radius;
            if (point_in_box_tol(point, lo, hi, eps) && in_curved(point)) {
                return true;
            }
        }
    }

    // Faces: the reach sphere's circle on the face, and the lateral
    // surface's conic on the face, each swept against the face rectangle.
    const D3 face_dirs[3] = {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
    for (int n = 0; n < 3; ++n) {
        const int u_axis = (n + 1) % 3;
        const int v_axis = (n + 2) % 3;
        const D3& n_dir = face_dirs[n];
        const D3& u_dir = face_dirs[u_axis];
        const D3& v_dir = face_dirs[v_axis];
        const double plane_vals[2] = {coord(lo, n), coord(hi, n)};
        const double u_lo = coord(lo, u_axis);
        const double u_hi = coord(hi, u_axis);
        const double v_lo = coord(lo, v_axis);
        const double v_hi = coord(hi, v_axis);
        for (int side = 0; side < 2; ++side) {
            const double plane = plane_vals[side];
            const double h = plane - coord(prepared.apex, n);

            // Sphere circle on the face.
            if (r > 0.0 && h * h <= r * r) {
                D3 centre = prepared.apex;
                double cc[3] = {centre.x, centre.y, centre.z};
                cc[n] = plane;
                centre = {cc[0], cc[1], cc[2]};
                const double circle_radius = std::sqrt(std::max(0.0, r * r - h * h));
                const double axial_c = dot(centre - prepared.apex, prepared.axis);
                const double axial_u = circle_radius * dot(u_dir, prepared.axis);
                const double axial_v = circle_radius * dot(v_dir, prepared.axis);
                const double axial_target = r * prepared.cos_t;
                std::vector<double> critical;
                add_critical(critical, coord(centre, u_axis), circle_radius, 0.0, u_lo);
                add_critical(critical, coord(centre, u_axis), circle_radius, 0.0, u_hi);
                add_critical(critical, coord(centre, v_axis), 0.0, circle_radius, v_lo);
                add_critical(critical, coord(centre, v_axis), 0.0, circle_radius, v_hi);
                add_critical(critical, axial_c, axial_u, axial_v, axial_target);
                for (double angle : sweep_candidates(critical)) {
                    const D3 point = centre + u_dir * (circle_radius * std::cos(angle)) +
                                     v_dir * (circle_radius * std::sin(angle));
                    const double axial = dot(point - prepared.apex, prepared.axis);
                    if (coord(point, u_axis) < u_lo - eps || coord(point, u_axis) > u_hi + eps ||
                        coord(point, v_axis) < v_lo - eps || coord(point, v_axis) > v_hi + eps ||
                        axial < axial_target - eps) {
                        continue;
                    }
                    if (in_curved(point)) {
                        return true;
                    }
                }
            }

            // Lateral conic on the face, parametrised by generator
            // direction around the cone. A generator at angle psi meets
            // the face plane at apex + t d(psi) with t = h / (d . n);
            // every rectangle or reach boundary along the way is an
            // affine equation in (cos psi, sin psi).
            if (prepared.sin_t > 0.0 && r > 0.0) {
                const double axis_n = dot(prepared.axis, n_dir);
                const double e1_n = dot(e1, n_dir);
                const double e2_n = dot(e2, n_dir);
                const double dn0 = prepared.cos_t * axis_n;
                const double dn1 = prepared.sin_t * e1_n;
                const double dn2 = prepared.sin_t * e2_n;
                auto generator = [&](double psi) {
                    return prepared.axis * prepared.cos_t +
                           (e1 * std::cos(psi) + e2 * std::sin(psi)) * prepared.sin_t;
                };
                if (h == 0.0) {
                    // The plane runs through the apex: the lateral
                    // surface meets it in generator rays from the apex.
                    std::vector<D3> rays;
                    if (dn1 == 0.0 && dn2 == 0.0 && dn0 == 0.0) {
                        const D3 line = cross(n_dir, prepared.axis);
                        const double line_len = std::sqrt(length2_of(line));
                        if (line_len > 0.0) {
                            rays.push_back(line * (1.0 / line_len));
                            rays.push_back(line * (-1.0 / line_len));
                        }
                    } else {
                        std::vector<double> critical;
                        add_critical(critical, dn0, dn1, dn2, 0.0);
                        for (double angle : critical) {
                            rays.push_back(generator(angle));
                        }
                    }
                    for (const D3& ray_dir : rays) {
                        // Ray against the face rectangle, t in [0, r].
                        double t_lo = 0.0;
                        double t_hi = r;
                        bool ok = true;
                        const double oc[3] = {prepared.apex.x, prepared.apex.y, prepared.apex.z};
                        const double dc[3] = {ray_dir.x, ray_dir.y, ray_dir.z};
                        const double r_lo[3] = {lo.x, lo.y, lo.z};
                        const double r_hi[3] = {hi.x, hi.y, hi.z};
                        for (int ax : {u_axis, v_axis}) {
                            if (dc[ax] == 0.0) {
                                if (oc[ax] < r_lo[ax] || oc[ax] > r_hi[ax]) {
                                    ok = false;
                                }
                                continue;
                            }
                            double t0 = (r_lo[ax] - oc[ax]) / dc[ax];
                            double t1 = (r_hi[ax] - oc[ax]) / dc[ax];
                            if (t0 > t1) {
                                std::swap(t0, t1);
                            }
                            t_lo = std::max(t_lo, t0);
                            t_hi = std::min(t_hi, t1);
                            if (t_lo > t_hi) {
                                ok = false;
                            }
                        }
                        if (ok && t_lo <= t_hi) {
                            const D3 point = prepared.apex + ray_dir * t_lo;
                            if (in_curved(point)) {
                                return true;
                            }
                        }
                    }
                } else {
                    const double axis_u = dot(prepared.axis, u_dir);
                    const double e1_u = dot(e1, u_dir);
                    const double e2_u = dot(e2, u_dir);
                    const double du0 = prepared.cos_t * axis_u;
                    const double du1 = prepared.sin_t * e1_u;
                    const double du2 = prepared.sin_t * e2_u;
                    const double axis_v = dot(prepared.axis, v_dir);
                    const double e1_v = dot(e1, v_dir);
                    const double e2_v = dot(e2, v_dir);
                    const double dv0 = prepared.cos_t * axis_v;
                    const double dv1 = prepared.sin_t * e1_v;
                    const double dv2 = prepared.sin_t * e2_v;
                    const double apex_u = coord(prepared.apex, u_axis);
                    const double apex_v = coord(prepared.apex, v_axis);

                    std::vector<double> critical;
                    add_critical(critical, dn0, dn1, dn2, 0.0);
                    // u = bound: h * du(psi) - (bound - apex_u) * dn(psi) = 0
                    for (double bound : {u_lo, u_hi}) {
                        add_critical(critical, h * du0 - (bound - apex_u) * dn0,
                                     h * du1 - (bound - apex_u) * dn1,
                                     h * du2 - (bound - apex_u) * dn2, 0.0);
                    }
                    for (double bound : {v_lo, v_hi}) {
                        add_critical(critical, h * dv0 - (bound - apex_v) * dn0,
                                     h * dv1 - (bound - apex_v) * dn1,
                                     h * dv2 - (bound - apex_v) * dn2, 0.0);
                    }
                    // t = r: dn(psi) = h / r
                    add_critical(critical, dn0, dn1, dn2, h / r);

                    for (double psi : sweep_candidates(critical)) {
                        const D3 d = generator(psi);
                        const double dn = dot(d, n_dir);
                        if (std::fabs(dn) <= 1.0e-12 * (1.0 + std::fabs(h))) {
                            continue;
                        }
                        const double t = h / dn;
                        if (t < -eps || t > r + eps) {
                            continue;
                        }
                        const D3 point = prepared.apex + d * t;
                        if (coord(point, u_axis) < u_lo - eps || coord(point, u_axis) > u_hi + eps ||
                            coord(point, v_axis) < v_lo - eps || coord(point, v_axis) > v_hi + eps) {
                            continue;
                        }
                        if (in_curved(point)) {
                            return true;
                        }
                    }
                }
            }
        }
    }
    return false;
}

} // namespace whale::cone
