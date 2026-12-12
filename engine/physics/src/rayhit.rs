//! Ray queries: where a ray first meets a primitive, for picking, probes,
//! and shadow/visibility queries that do not need the full renderer.
//!
//! Every query returns the nearest hit in front of the origin (`t >= 0`,
//! measured in world units along the *normalized* direction), with the
//! surface point, the outward normal there, and whether the ray arrives
//! from the front face. Conventions worth knowing:
//!
//! - Sphere: an origin inside the sphere reports the exit point (back
//!   face, `t` = distance to the far side).
//! - Plane: single-sided by default — the normal must face the ray; pass
//!   `two_sided` to hit from behind (the normal flips to face the ray).
//! - AABB: slab test; an origin inside the box reports `t = 0` with
//!   `normal = -direction`.
//! - Triangle: Moller-Trumbore; `cull_backface` (default) rejects rays
//!   arriving from behind.
//!
//! Degenerate input (zero direction, non-positive radius, non-finite
//! coordinates) misses cleanly.

use crate::math::{Aabb, Vec3};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ray {
    pub origin: Vec3,
    pub direction: Vec3,
}
impl Default for Ray {
    fn default() -> Self {
        Self {
            origin: Vec3::zero(),
            direction: Vec3::new(1.0, 0.0, 0.0),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hit {
    pub t: f32,
    pub point: Vec3,
    pub normal: Vec3,
    pub front_face: bool,
}
impl Default for Hit {
    fn default() -> Self {
        Self {
            t: 0.0,
            point: Vec3::zero(),
            normal: Vec3::zero(),
            front_face: true,
        }
    }
}

fn finite_or_zero(value: f32) -> f32 {
    if value.is_finite() {
        value
    } else {
        0.0
    }
}

fn clean(value: Vec3) -> Vec3 {
    Vec3::new(
        finite_or_zero(value.x),
        finite_or_zero(value.y),
        finite_or_zero(value.z),
    )
}

fn try_normalize(value: Vec3) -> Option<Vec3> {
    let magnitude = value.length();
    if !(magnitude > 1e-12) || !magnitude.is_finite() {
        return None;
    }
    Some(value / magnitude)
}

pub fn intersect_sphere(ray: &Ray, center: Vec3, radius: f32) -> Option<Hit> {
    let dir = try_normalize(ray.direction)?;
    let r = finite_or_zero(radius);
    if !(r > 0.0) {
        return None;
    }
    let origin = clean(ray.origin);
    let c = clean(center);
    let oc = origin - c;
    let b = oc.dot(dir);
    let discriminant = b * b - (oc.dot(oc) - r * r);
    if discriminant < 0.0 {
        return None;
    }
    let root = discriminant.sqrt();
    let mut t = -b - root;
    let mut front_face = true;
    if t < 0.0 {
        t = -b + root;
        front_face = false;
        if t < 0.0 {
            return None;
        }
    }
    let point = origin + dir * t;
    Some(Hit {
        t,
        point,
        normal: (point - c) / r,
        front_face,
    })
}

pub fn intersect_plane(
    ray: &Ray,
    plane_point: Vec3,
    plane_normal: Vec3,
    two_sided: bool,
) -> Option<Hit> {
    let dir = try_normalize(ray.direction)?;
    let normal = try_normalize(plane_normal)?;
    let denom = normal.dot(dir);
    if denom.abs() < 1e-12 {
        return None;
    }
    let facing = denom < 0.0;
    if !facing && !two_sided {
        return None;
    }
    let origin = clean(ray.origin);
    let t = (clean(plane_point) - origin).dot(normal) / denom;
    if t < 0.0 {
        return None;
    }
    Some(Hit {
        t,
        point: origin + dir * t,
        normal: if facing { normal } else { -normal },
        front_face: facing,
    })
}

pub fn intersect_aabb(ray: &Ray, bounds: &Aabb) -> Option<Hit> {
    if !bounds.is_valid() {
        return None;
    }
    let dir = try_normalize(ray.direction)?;
    let origin = clean(ray.origin);
    let lo = [bounds.min.x, bounds.min.y, bounds.min.z];
    let hi = [bounds.max.x, bounds.max.y, bounds.max.z];
    let org = [origin.x, origin.y, origin.z];
    let dirv = [dir.x, dir.y, dir.z];

    let inside = (0..3).all(|axis| org[axis] >= lo[axis] && org[axis] <= hi[axis]);
    if inside {
        return Some(Hit {
            t: 0.0,
            point: origin,
            normal: -dir,
            front_face: false,
        });
    }

    let mut t_near = f32::NEG_INFINITY;
    let mut t_far = f32::INFINITY;
    let mut near_axis: i32 = -1;
    let mut near_sign = 0.0f32;
    for axis in 0..3 {
        if dirv[axis].abs() < 1e-12 {
            if org[axis] < lo[axis] || org[axis] > hi[axis] {
                return None;
            }
            continue;
        }
        let inv = 1.0 / dirv[axis];
        let mut t1 = (lo[axis] - org[axis]) * inv;
        let mut t2 = (hi[axis] - org[axis]) * inv;
        let mut sign = -1.0f32; // entering through the min face when dir > 0
        if t1 > t2 {
            std::mem::swap(&mut t1, &mut t2);
            sign = 1.0;
        }
        if t1 > t_near {
            t_near = t1;
            near_axis = axis as i32;
            near_sign = sign;
        }
        t_far = t_far.min(t2);
    }
    if near_axis < 0 || t_far < t_near || t_far < 0.0 || t_near < 0.0 {
        return None;
    }
    let mut normal_components = [0.0f32; 3];
    normal_components[near_axis as usize] = near_sign;
    Some(Hit {
        t: t_near,
        point: origin + dir * t_near,
        normal: Vec3::new(
            normal_components[0],
            normal_components[1],
            normal_components[2],
        ),
        front_face: true,
    })
}

pub fn intersect_triangle(
    ray: &Ray,
    v0: Vec3,
    v1: Vec3,
    v2: Vec3,
    cull_backface: bool,
) -> Option<Hit> {
    let dir = try_normalize(ray.direction)?;
    let a = clean(v0);
    let edge1 = clean(v1) - a;
    let edge2 = clean(v2) - a;
    let pvec = dir.cross(edge2);
    let determinant = edge1.dot(pvec);
    if determinant.abs() < 1e-12 {
        return None;
    }
    let inv_det = 1.0 / determinant;
    let origin = clean(ray.origin);
    let tvec = origin - a;
    let u = tvec.dot(pvec) * inv_det;
    if u < 0.0 || u > 1.0 {
        return None;
    }
    let qvec = tvec.cross(edge1);
    let v = dir.dot(qvec) * inv_det;
    if v < 0.0 || u + v > 1.0 {
        return None;
    }
    let t = edge2.dot(qvec) * inv_det;
    if t < 0.0 {
        return None;
    }
    let normal = try_normalize(edge1.cross(edge2))?;
    let front_face = determinant > 0.0;
    if !front_face && cull_backface {
        return None;
    }
    Some(Hit {
        t,
        point: origin + dir * t,
        normal: if front_face { normal } else { -normal },
        front_face,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ray(origin: Vec3, direction: Vec3) -> Ray {
        Ray { origin, direction }
    }

    #[test]
    fn sphere_front_back_and_miss() {
        let hit = intersect_sphere(
            &ray(Vec3::new(-5.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0)),
            Vec3::zero(),
            2.0,
        )
        .expect("front hit");
        assert!((hit.t - 3.0).abs() < 1e-6);
        assert!(hit.front_face);
        assert!((hit.normal.x + 1.0).abs() < 1e-6);

        // Origin inside: exit point on the back face.
        let inside = intersect_sphere(
            &ray(Vec3::zero(), Vec3::new(0.0, 1.0, 0.0)),
            Vec3::zero(),
            2.0,
        )
        .expect("exit hit");
        assert!((inside.t - 2.0).abs() < 1e-6);
        assert!(!inside.front_face);

        assert!(intersect_sphere(
            &ray(Vec3::new(-5.0, 0.0, 0.0), Vec3::new(-1.0, 0.0, 0.0)),
            Vec3::zero(),
            2.0
        )
        .is_none());
        assert!(intersect_sphere(
            &ray(Vec3::new(-5.0, 0.0, 0.0), Vec3::zero()),
            Vec3::zero(),
            2.0
        )
        .is_none());
        assert!(intersect_sphere(
            &ray(Vec3::new(-5.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0)),
            Vec3::zero(),
            0.0
        )
        .is_none());
    }

    #[test]
    fn plane_single_and_two_sided() {
        let r = ray(Vec3::new(0.0, 3.0, 0.0), Vec3::new(0.0, -1.0, 0.0));
        let hit = intersect_plane(&r, Vec3::zero(), Vec3::new(0.0, 1.0, 0.0), false)
            .expect("plane hit");
        assert!((hit.t - 3.0).abs() < 1e-6);
        assert!(hit.front_face);

        let behind = ray(Vec3::new(0.0, -3.0, 0.0), Vec3::new(0.0, 1.0, 0.0));
        assert!(intersect_plane(&behind, Vec3::zero(), Vec3::new(0.0, 1.0, 0.0), false).is_none());
        let flipped = intersect_plane(&behind, Vec3::zero(), Vec3::new(0.0, 1.0, 0.0), true)
            .expect("two-sided hit");
        assert!(!flipped.front_face);
        assert!((flipped.normal.y + 1.0).abs() < 1e-6);
    }

    #[test]
    fn aabb_slab_and_inside() {
        let bounds = Aabb {
            min: Vec3::new(-1.0, -1.0, -1.0),
            max: Vec3::new(1.0, 1.0, 1.0),
        };
        let hit = intersect_aabb(
            &ray(Vec3::new(-5.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0)),
            &bounds,
        )
        .expect("box hit");
        assert!((hit.t - 4.0).abs() < 1e-6);
        assert!((hit.normal.x + 1.0).abs() < 1e-6);
        assert!(hit.front_face);

        let inside = intersect_aabb(
            &ray(Vec3::zero(), Vec3::new(0.0, 0.0, 1.0)),
            &bounds,
        )
        .expect("inside hit");
        assert_eq!(inside.t, 0.0);
        assert!(!inside.front_face);

        assert!(intersect_aabb(
            &ray(Vec3::new(-5.0, 3.0, 0.0), Vec3::new(1.0, 0.0, 0.0)),
            &bounds
        )
        .is_none());
        let inverted = Aabb {
            min: Vec3::new(1.0, 1.0, 1.0),
            max: Vec3::new(-1.0, -1.0, -1.0),
        };
        assert!(intersect_aabb(
            &ray(Vec3::new(-5.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0)),
            &inverted
        )
        .is_none());
    }

    #[test]
    fn triangle_barycentric_and_culling() {
        let v0 = Vec3::zero();
        let v1 = Vec3::new(2.0, 0.0, 0.0);
        let v2 = Vec3::new(0.0, 2.0, 0.0);
        let r = ray(Vec3::new(0.5, 0.5, 3.0), Vec3::new(0.0, 0.0, -1.0));
        let hit = intersect_triangle(&r, v0, v1, v2, true).expect("triangle hit");
        assert!((hit.t - 3.0).abs() < 1e-6);
        assert!(intersect_triangle(&r, v0, v1, v2, false).is_some());

        let from_behind = ray(Vec3::new(0.5, 0.5, -3.0), Vec3::new(0.0, 0.0, 1.0));
        assert!(intersect_triangle(&from_behind, v0, v1, v2, true).is_none());
        let back = intersect_triangle(&from_behind, v0, v1, v2, false).expect("back hit");
        assert!(!back.front_face);

        let outside = ray(Vec3::new(3.0, 3.0, 3.0), Vec3::new(0.0, 0.0, -1.0));
        assert!(intersect_triangle(&outside, v0, v1, v2, false).is_none());
    }
}
