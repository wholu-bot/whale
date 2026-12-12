//! Math subset (Vec3/Vec4/Quat/Mat4 column-major/Transform/Aabb) matching
//! `engine/core/include/whale/math/` conventions used by scene components.

use std::ops::{Add, Div, Mul, Sub};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec3 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}
impl Vec3 {
    pub const fn new(x: f32, y: f32, z: f32) -> Self {
        Self { x, y, z }
    }
    pub const fn zero() -> Self {
        Self::new(0.0, 0.0, 0.0)
    }
    pub const fn one() -> Self {
        Self::new(1.0, 1.0, 1.0)
    }
    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.z.is_finite()
    }
    pub const fn unit_x() -> Self {
        Self::new(1.0, 0.0, 0.0)
    }
    pub const fn unit_y() -> Self {
        Self::new(0.0, 1.0, 0.0)
    }
    pub const fn unit_z() -> Self {
        Self::new(0.0, 0.0, 1.0)
    }
    pub fn dot(self, o: Self) -> f32 {
        self.x * o.x + self.y * o.y + self.z * o.z
    }
    pub fn cross(self, o: Self) -> Self {
        Self::new(
            self.y * o.z - self.z * o.y,
            self.z * o.x - self.x * o.z,
            self.x * o.y - self.y * o.x,
        )
    }
    pub fn length_squared(self) -> f32 {
        self.dot(self)
    }
    pub fn length(self) -> f32 {
        self.length_squared().sqrt()
    }
    pub fn normalized(self) -> Self {
        let s = self.length_squared();
        if s <= 0.0 {
            Self::zero()
        } else {
            self / s.sqrt()
        }
    }
    pub fn distance(self, o: Self) -> f32 {
        (self - o).length()
    }
    pub fn component_min(self, o: Self) -> Self {
        Self::new(self.x.min(o.x), self.y.min(o.y), self.z.min(o.z))
    }
    pub fn component_max(self, o: Self) -> Self {
        Self::new(self.x.max(o.x), self.y.max(o.y), self.z.max(o.z))
    }
}
impl std::ops::AddAssign for Vec3 {
    fn add_assign(&mut self, o: Self) {
        *self = *self + o;
    }
}
impl std::ops::Neg for Vec3 {
    type Output = Self;
    fn neg(self) -> Self {
        Self::new(-self.x, -self.y, -self.z)
    }
}
impl Add for Vec3 {
    type Output = Self;
    fn add(self, o: Self) -> Self {
        Self::new(self.x + o.x, self.y + o.y, self.z + o.z)
    }
}
impl Sub for Vec3 {
    type Output = Self;
    fn sub(self, o: Self) -> Self {
        Self::new(self.x - o.x, self.y - o.y, self.z - o.z)
    }
}
impl Mul<f32> for Vec3 {
    type Output = Self;
    fn mul(self, s: f32) -> Self {
        Self::new(self.x * s, self.y * s, self.z * s)
    }
}
impl Div<f32> for Vec3 {
    type Output = Self;
    fn div(self, s: f32) -> Self {
        Self::new(self.x / s, self.y / s, self.z / s)
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec4 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub w: f32,
}
impl Vec4 {
    pub const fn new(x: f32, y: f32, z: f32, w: f32) -> Self {
        Self { x, y, z, w }
    }
    pub const fn white() -> Self {
        Self::new(1.0, 1.0, 1.0, 1.0)
    }
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Quat {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub w: f32,
}
impl Default for Quat {
    fn default() -> Self {
        Self::identity()
    }
}
impl Quat {
    pub const fn new(x: f32, y: f32, z: f32, w: f32) -> Self {
        Self { x, y, z, w }
    }
    pub const fn identity() -> Self {
        Self::new(0.0, 0.0, 0.0, 1.0)
    }
    pub fn length_squared(self) -> f32 {
        self.x * self.x + self.y * self.y + self.z * self.z + self.w * self.w
    }
    pub fn normalized(self) -> Self {
        let s = self.length_squared();
        if s <= 0.0 {
            Self::identity()
        } else {
            let inv = 1.0 / s.sqrt();
            Self::new(self.x * inv, self.y * inv, self.z * inv, self.w * inv)
        }
    }
    pub fn to_mat4(self) -> Mat4 {
        let (xx, yy, zz) = (self.x * self.x, self.y * self.y, self.z * self.z);
        let (xy, xz, yz) = (self.x * self.y, self.x * self.z, self.y * self.z);
        let (wx, wy, wz) = (self.w * self.x, self.w * self.y, self.w * self.z);
        let mut r = Mat4::identity();
        r.m[0] = 1.0 - 2.0 * (yy + zz);
        r.m[1] = 2.0 * (xy + wz);
        r.m[2] = 2.0 * (xz - wy);
        r.m[4] = 2.0 * (xy - wz);
        r.m[5] = 1.0 - 2.0 * (xx + zz);
        r.m[6] = 2.0 * (yz + wx);
        r.m[8] = 2.0 * (xz + wy);
        r.m[9] = 2.0 * (yz - wx);
        r.m[10] = 1.0 - 2.0 * (xx + yy);
        r
    }
    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.z.is_finite() && self.w.is_finite()
    }
    /// Rotates `value` by this quaternion.
    #[must_use]
    pub fn rotate(self, value: Vec3) -> Vec3 {
        self.to_mat4().transform_point(value)
    }
    /// Quaternion product (`self * o`, applies `o` first).
    #[must_use]
    pub fn mul_quat(self, o: Self) -> Self {
        Self::new(
            self.w * o.x + self.x * o.w + self.y * o.z - self.z * o.y,
            self.w * o.y - self.x * o.z + self.y * o.w + self.z * o.x,
            self.w * o.z + self.x * o.y - self.y * o.x + self.z * o.w,
            self.w * o.w - self.x * o.x - self.y * o.y - self.z * o.z,
        )
    }
    /// Normalized lerp (nlerp) with sign correction.
    #[must_use]
    pub fn nlerp(self, other: Self, t: f32) -> Self {
        let sign =
            if self.x * other.x + self.y * other.y + self.z * other.z + self.w * other.w < 0.0 {
                -1.0
            } else {
                1.0
            };
        Self::new(
            self.x + (sign * other.x - self.x) * t,
            self.y + (sign * other.y - self.y) * t,
            self.z + (sign * other.z - self.z) * t,
            self.w + (sign * other.w - self.w) * t,
        )
        .normalized()
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mat4 {
    pub m: [f32; 16],
}
impl Default for Mat4 {
    fn default() -> Self {
        Self::zero()
    }
}
impl Mat4 {
    pub const fn zero() -> Self {
        Self { m: [0.0; 16] }
    }
    pub const fn identity() -> Self {
        Self {
            m: [
                1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0,
            ],
        }
    }
    pub fn translation(v: Vec3) -> Self {
        let mut r = Self::identity();
        r.m[12] = v.x;
        r.m[13] = v.y;
        r.m[14] = v.z;
        r
    }
    pub fn scale(v: Vec3) -> Self {
        let mut r = Self::identity();
        r.m[0] = v.x;
        r.m[5] = v.y;
        r.m[10] = v.z;
        r
    }
    pub fn mul_mat(self, o: Self) -> Self {
        let mut r = Self::zero();
        for col in 0..4 {
            for row in 0..4 {
                let mut v = 0.0;
                for k in 0..4 {
                    v += self.m[k * 4 + row] * o.m[col * 4 + k];
                }
                r.m[col * 4 + row] = v;
            }
        }
        r
    }
    pub fn transform_point(self, p: Vec3) -> Vec3 {
        let x = self.m[0] * p.x + self.m[4] * p.y + self.m[8] * p.z + self.m[12];
        let y = self.m[1] * p.x + self.m[5] * p.y + self.m[9] * p.z + self.m[13];
        let z = self.m[2] * p.x + self.m[6] * p.y + self.m[10] * p.z + self.m[14];
        let w = self.m[3] * p.x + self.m[7] * p.y + self.m[11] * p.z + self.m[15];
        if w.abs() > 1e-6 && (w - 1.0).abs() > 1e-6 && w != 0.0 {
            Vec3::new(x / w, y / w, z / w)
        } else {
            Vec3::new(x, y, z)
        }
    }
}
impl Mul for Mat4 {
    type Output = Self;
    fn mul(self, o: Self) -> Self {
        self.mul_mat(o)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Transform {
    pub position: Vec3,
    pub rotation: Quat,
    pub scale: Vec3,
}
impl Default for Transform {
    fn default() -> Self {
        Self {
            position: Vec3::zero(),
            rotation: Quat::identity(),
            scale: Vec3::one(),
        }
    }
}
impl Transform {
    pub fn matrix(self) -> Mat4 {
        Mat4::translation(self.position) * self.rotation.to_mat4() * Mat4::scale(self.scale)
    }
    pub fn is_finite(self) -> bool {
        self.position.is_finite() && self.rotation.is_finite() && self.scale.is_finite()
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Aabb {
    pub min: Vec3,
    pub max: Vec3,
}
impl Aabb {
    pub fn is_valid(&self) -> bool {
        self.min.x <= self.max.x && self.min.y <= self.max.y && self.min.z <= self.max.z
    }
    pub fn expand_point(&mut self, p: Vec3) {
        if !self.is_valid() && self.min == Vec3::zero() && self.max == Vec3::zero() {
            self.min = p;
            self.max = p;
            return;
        }
        self.min = Vec3::new(
            self.min.x.min(p.x),
            self.min.y.min(p.y),
            self.min.z.min(p.z),
        );
        self.max = Vec3::new(
            self.max.x.max(p.x),
            self.max.y.max(p.y),
            self.max.z.max(p.z),
        );
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec2 {
    pub x: f32,
    pub y: f32,
}
impl Vec2 {
    pub const fn new(x: f32, y: f32) -> Self {
        Self { x, y }
    }
    pub const fn one() -> Self {
        Self::new(1.0, 1.0)
    }
}
