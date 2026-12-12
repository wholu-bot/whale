//! Math subset needed by cloth (Vec2/Vec3/Mat4 column-major), matching
//! `engine/core/include/whale/math/` conventions.

use std::ops::{Add, AddAssign, Div, DivAssign, Mul, MulAssign, Neg, Sub, SubAssign};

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
    pub const fn unit_x() -> Self {
        Self::new(1.0, 0.0, 0.0)
    }
    pub const fn unit_y() -> Self {
        Self::new(0.0, 1.0, 0.0)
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
    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.z.is_finite()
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
impl Neg for Vec3 {
    type Output = Self;
    fn neg(self) -> Self {
        Self::new(-self.x, -self.y, -self.z)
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
impl AddAssign for Vec3 {
    fn add_assign(&mut self, o: Self) {
        *self = *self + o;
    }
}
impl SubAssign for Vec3 {
    fn sub_assign(&mut self, o: Self) {
        *self = *self - o;
    }
}
impl MulAssign<f32> for Vec3 {
    fn mul_assign(&mut self, s: f32) {
        *self = *self * s;
    }
}
impl DivAssign<f32> for Vec3 {
    fn div_assign(&mut self, s: f32) {
        *self = *self / s;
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
    pub fn mul_vec4(self, v: [f32; 4]) -> [f32; 4] {
        [
            self.m[0] * v[0] + self.m[4] * v[1] + self.m[8] * v[2] + self.m[12] * v[3],
            self.m[1] * v[0] + self.m[5] * v[1] + self.m[9] * v[2] + self.m[13] * v[3],
            self.m[2] * v[0] + self.m[6] * v[1] + self.m[10] * v[2] + self.m[14] * v[3],
            self.m[3] * v[0] + self.m[7] * v[1] + self.m[11] * v[2] + self.m[15] * v[3],
        ]
    }
    pub fn transform_point(self, p: Vec3) -> Vec3 {
        let r = self.mul_vec4([p.x, p.y, p.z, 1.0]);
        if r[3].abs() > 1e-6 && (r[3] - 1.0).abs() > 1e-6 && r[3] != 0.0 {
            Vec3::new(r[0] / r[3], r[1] / r[3], r[2] / r[3])
        } else {
            Vec3::new(r[0], r[1], r[2])
        }
    }
    pub fn is_finite(self) -> bool {
        self.m.iter().all(|v| v.is_finite())
    }
}
