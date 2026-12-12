//! Oriented box: center, three unit axes, half-extents — the tight bound
//! for rotated objects that AABBs waste.
//!
//! Factories orthonormalize the supplied axes (Gram-Schmidt from X, Z
//! rebuilt as XcrossY) and take absolute extents; the struct's public
//! fields are trusted to stay orthonormal if set directly.
//! `project(axis)` gives the exact shadow interval on an axis (center
//! projection +- sum |extent_i * axis_i|). Ray hits reuse
//! [`crate::rayhit::Hit`] (`t` along the normalized direction).

use crate::math::{Extent, Vec3};
use crate::rayhit::{Hit, Ray};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OrientedBox {
    pub center: Vec3,
    pub axis_x: Vec3,
    pub axis_y: Vec3,
    pub axis_z: Vec3,
    /// Half-extents along each axis.
    pub extents: Vec3,
}
impl Default for OrientedBox {
    fn default() -> Self {
        Self {
            center: Vec3::zero(),
            axis_x: Vec3::unit_x(),
            axis_y: Vec3::unit_y(),
            axis_z: Vec3::unit_z(),
            extents: Vec3::one(),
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

impl OrientedBox {
    /// Orthonormalizing factory; `None` when the X/Y axes are degenerate
    /// or parallel. The supplied Z axis is ignored (rebuilt as XcrossY so
    /// the frame is right-handed). Extents are taken absolute.
    pub fn from_axes(
        center: Vec3,
        axis_x: Vec3,
        axis_y: Vec3,
        _axis_z: Vec3,
        extents: Vec3,
    ) -> Option<Self> {
        let x_axis = try_normalize(axis_x)?;
        let y_clean = clean(axis_y);
        let y_axis = try_normalize(y_clean - x_axis * x_axis.dot(y_clean))?;
        Some(Self {
            center: clean(center),
            axis_x: x_axis,
            axis_y: y_axis,
            axis_z: x_axis.cross(y_axis),
            extents: Vec3::new(
                finite_or_zero(extents.x).abs(),
                finite_or_zero(extents.y).abs(),
                finite_or_zero(extents.z).abs(),
            ),
        })
    }

    /// Eight corners, sign loops x outer, then y, then z inner
    /// (first = center -x-y-z, last = center +x+y+z).
    pub fn vertices(&self) -> [Vec3; 8] {
        let signs = [-1.0f32, 1.0f32];
        let mut verts = [Vec3::zero(); 8];
        let mut index = 0;
        for a in signs {
            for b in signs {
                for c in signs {
                    verts[index] = self.center
                        + self.axis_x * (a * self.extents.x)
                        + self.axis_y * (b * self.extents.y)
                        + self.axis_z * (c * self.extents.z);
                    index += 1;
                }
            }
        }
        verts
    }

    /// Shadow interval of the box along `axis` (normalized inside; a
    /// degenerate axis gives the zero point extent).
    pub fn project(&self, axis: Vec3) -> Extent {
        let Some(unit) = try_normalize(axis) else {
            return Extent::point(0.0);
        };
        let c = self.center.dot(unit) as f64;
        let radius = (self.extents.x.abs() * self.axis_x.dot(unit).abs()
            + self.extents.y.abs() * self.axis_y.dot(unit).abs()
            + self.extents.z.abs() * self.axis_z.dot(unit).abs()) as f64;
        Extent::new(c - radius, c + radius)
    }

    /// Coordinates in the box frame (dot products with each axis).
    pub fn local_coords(&self, point: Vec3) -> Vec3 {
        let delta = clean(point) - self.center;
        Vec3::new(
            delta.dot(self.axis_x),
            delta.dot(self.axis_y),
            delta.dot(self.axis_z),
        )
    }

    pub fn contains_point(&self, point: Vec3) -> bool {
        let local = self.local_coords(point);
        local.x.abs() <= self.extents.x.abs()
            && local.y.abs() <= self.extents.y.abs()
            && local.z.abs() <= self.extents.z.abs()
    }

    pub fn closest_point(&self, point: Vec3) -> Vec3 {
        let local = self.local_coords(point);
        let clamped = Vec3::new(
            local.x.clamp(-self.extents.x.abs(), self.extents.x.abs()),
            local.y.clamp(-self.extents.y.abs(), self.extents.y.abs()),
            local.z.clamp(-self.extents.z.abs(), self.extents.z.abs()),
        );
        self.center
            + self.axis_x * clamped.x
            + self.axis_y * clamped.y
            + self.axis_z * clamped.z
    }

    pub fn intersect_ray(&self, ray: &Ray) -> Option<Hit> {
        let dir = try_normalize(ray.direction)?;
        let origin = clean(ray.origin);
        let c = clean(self.center);
        let org = [
            (origin - c).dot(self.axis_x),
            (origin - c).dot(self.axis_y),
            (origin - c).dot(self.axis_z),
        ];
        let dirv = [
            dir.dot(self.axis_x),
            dir.dot(self.axis_y),
            dir.dot(self.axis_z),
        ];
        let ext = [
            self.extents.x.abs(),
            self.extents.y.abs(),
            self.extents.z.abs(),
        ];

        let inside = org[0].abs() <= ext[0] && org[1].abs() <= ext[1] && org[2].abs() <= ext[2];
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
                if org[axis].abs() > ext[axis] {
                    return None;
                }
                continue;
            }
            let inv = 1.0 / dirv[axis];
            let mut t1 = (-ext[axis] - org[axis]) * inv;
            let mut t2 = (ext[axis] - org[axis]) * inv;
            let mut sign = -1.0f32;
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
        let axes = [self.axis_x, self.axis_y, self.axis_z];
        Some(Hit {
            t: t_near,
            point: origin + dir * t_near,
            normal: axes[near_axis as usize] * near_sign,
            front_face: true,
        })
    }

    pub fn intersects_sphere(&self, center: Vec3, radius: f32) -> bool {
        let r = finite_or_zero(radius).max(0.0);
        let closest = self.closest_point(center);
        let delta = clean(center) - closest;
        delta.dot(delta) <= r * r
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rayhit::Ray;

    fn unit_box() -> OrientedBox {
        OrientedBox::default()
    }

    #[test]
    fn from_axes_orthonormalizes_and_rejects_degenerate() {
        let rotated = OrientedBox::from_axes(
            Vec3::new(1.0, 2.0, 3.0),
            Vec3::new(2.0, 0.0, 0.0),
            Vec3::new(1.0, 1.0, 0.0),
            Vec3::new(0.0, 0.0, -5.0),
            Vec3::new(-1.0, 2.0, -3.0),
        )
        .expect("valid axes");
        assert_eq!(rotated.axis_x, Vec3::unit_x());
        assert!((rotated.axis_y.x).abs() < 1e-6);
        assert!((rotated.axis_y.y - 1.0).abs() < 1e-6);
        // Right-handed rebuild: Z = X x Y regardless of the supplied Z.
        assert_eq!(rotated.axis_z, Vec3::unit_z());
        assert_eq!(rotated.extents, Vec3::new(1.0, 2.0, 3.0));

        assert!(OrientedBox::from_axes(
            Vec3::zero(),
            Vec3::zero(),
            Vec3::unit_y(),
            Vec3::unit_z(),
            Vec3::one()
        )
        .is_none());
        assert!(OrientedBox::from_axes(
            Vec3::zero(),
            Vec3::unit_x(),
            Vec3::unit_x() * 3.0,
            Vec3::unit_z(),
            Vec3::one()
        )
        .is_none());
    }

    #[test]
    fn vertices_enumerate_x_outer() {
        let verts = unit_box().vertices();
        assert_eq!(verts[0], Vec3::new(-1.0, -1.0, -1.0));
        assert_eq!(verts[7], Vec3::new(1.0, 1.0, 1.0));
        assert_eq!(verts[1], Vec3::new(-1.0, -1.0, 1.0));
    }

    #[test]
    fn project_is_the_exact_shadow_interval() {
        let extent = unit_box().project(Vec3::unit_x());
        assert!((extent.min + 1.0).abs() < 1e-9);
        assert!((extent.max - 1.0).abs() < 1e-9);
        let degenerate = unit_box().project(Vec3::zero());
        assert!(degenerate.is_degenerate());
    }

    #[test]
    fn contains_and_closest_point() {
        let b = unit_box();
        assert!(b.contains_point(Vec3::new(0.5, 0.0, 0.0)));
        assert!(!b.contains_point(Vec3::new(2.0, 0.0, 0.0)));
        assert_eq!(
            b.closest_point(Vec3::new(5.0, 0.25, 0.0)),
            Vec3::new(1.0, 0.25, 0.0)
        );
    }

    #[test]
    fn ray_hit_and_sphere_overlap() {
        let b = unit_box();
        let hit = b
            .intersect_ray(&Ray {
                origin: Vec3::new(-4.0, 0.0, 0.0),
                direction: Vec3::unit_x(),
            })
            .expect("ray hit");
        assert!((hit.t - 3.0).abs() < 1e-6);
        assert!((hit.normal.x + 1.0).abs() < 1e-6);

        let inside = b
            .intersect_ray(&Ray {
                origin: Vec3::zero(),
                direction: Vec3::unit_y(),
            })
            .expect("inside hit");
        assert_eq!(inside.t, 0.0);
        assert!(!inside.front_face);

        assert!(b.intersects_sphere(Vec3::new(1.5, 0.0, 0.0), 0.6));
        assert!(!b.intersects_sphere(Vec3::new(3.0, 0.0, 0.0), 0.6));
    }
}
