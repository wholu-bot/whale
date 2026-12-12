//! Minimal math ported from `engine/core/include/whale/math/` (Vec, Quat,
//! Mat4 column-major, Transform = T*R*S). Same conventions as the C++:
//! column vectors, right-handed, Y up.

use std::ops::{Add, AddAssign, Div, Mul, Neg, Sub, SubAssign};

pub fn clamp(v: f32, lo: f32, hi: f32) -> f32 {
    v.clamp(lo, hi)
}
pub fn lerp(a: f32, b: f32, t: f32) -> f32 {
    a + (b - a) * t
}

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
    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.z.is_finite()
    }
    pub fn component_min(self, o: Self) -> Self {
        Self::new(self.x.min(o.x), self.y.min(o.y), self.z.min(o.z))
    }
    pub fn component_max(self, o: Self) -> Self {
        Self::new(self.x.max(o.x), self.y.max(o.y), self.z.max(o.z))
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
impl Mul<Vec3> for Vec3 {
    type Output = Self;
    fn mul(self, o: Self) -> Self {
        Self::new(self.x * o.x, self.y * o.y, self.z * o.z)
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
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec2 {
    pub x: f32,
    pub y: f32,
}
impl Vec2 {
    pub const fn new(x: f32, y: f32) -> Self {
        Self { x, y }
    }
    pub fn dot(self, o: Self) -> f32 {
        self.x * o.x + self.y * o.y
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
            Self::default()
        } else {
            Self::new(self.x / s.sqrt(), self.y / s.sqrt())
        }
    }
}
impl Add for Vec2 {
    type Output = Self;
    fn add(self, o: Self) -> Self {
        Self::new(self.x + o.x, self.y + o.y)
    }
}
impl Sub for Vec2 {
    type Output = Self;
    fn sub(self, o: Self) -> Self {
        Self::new(self.x - o.x, self.y - o.y)
    }
}
impl Mul<f32> for Vec2 {
    type Output = Self;
    fn mul(self, s: f32) -> Self {
        Self::new(self.x * s, self.y * s)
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
    pub const fn from_xyz(v: Vec3, w: f32) -> Self {
        Self::new(v.x, v.y, v.z, w)
    }
    pub fn xyz(self) -> Vec3 {
        Vec3::new(self.x, self.y, self.z)
    }
    pub fn dot(self, o: Self) -> f32 {
        self.x * o.x + self.y * o.y + self.z * o.z + self.w * o.w
    }
}
impl Add for Vec4 {
    type Output = Self;
    fn add(self, o: Self) -> Self {
        Self::new(self.x + o.x, self.y + o.y, self.z + o.z, self.w + o.w)
    }
}
impl Sub for Vec4 {
    type Output = Self;
    fn sub(self, o: Self) -> Self {
        Self::new(self.x - o.x, self.y - o.y, self.z - o.z, self.w - o.w)
    }
}
impl Mul<f32> for Vec4 {
    type Output = Self;
    fn mul(self, s: f32) -> Self {
        Self::new(self.x * s, self.y * s, self.z * s, self.w * s)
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
    pub fn from_axis_angle(axis: Vec3, angle: f32) -> Self {
        let a = axis.normalized();
        let half = angle * 0.5;
        let s = half.sin();
        Self::new(a.x * s, a.y * s, a.z * s, half.cos())
    }
    pub fn from_euler(pitch: f32, yaw: f32, roll: f32) -> Self {
        Self::from_axis_angle(Vec3::unit_y(), yaw)
            * Self::from_axis_angle(Vec3::unit_x(), pitch)
            * Self::from_axis_angle(Vec3::unit_z(), roll)
    }
    pub fn length_squared(self) -> f32 {
        self.x * self.x + self.y * self.y + self.z * self.z + self.w * self.w
    }
    pub fn length(self) -> f32 {
        self.length_squared().sqrt()
    }
    pub fn dot(self, o: Self) -> f32 {
        self.x * o.x + self.y * o.y + self.z * o.z + self.w * o.w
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
    pub const fn conjugate(self) -> Self {
        Self::new(-self.x, -self.y, -self.z, self.w)
    }
    pub fn inverse(self) -> Self {
        self.conjugate().normalized()
    }
    pub fn rotate(self, v: Vec3) -> Vec3 {
        let qv = Vec3::new(self.x, self.y, self.z);
        let t = qv.cross(v) * 2.0;
        v + t * self.w + qv.cross(t)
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
    pub fn slerp(a: Self, b: Self, t: f32) -> Self {
        let mut target = b;
        let mut cosine = a.dot(b);
        if cosine < 0.0 {
            target = Self::new(-b.x, -b.y, -b.z, -b.w);
            cosine = -cosine;
        }
        if cosine > 0.9995 {
            return Self::new(
                a.x + (target.x - a.x) * t,
                a.y + (target.y - a.y) * t,
                a.z + (target.z - a.z) * t,
                a.w + (target.w - a.w) * t,
            )
            .normalized();
        }
        let theta = cosine.clamp(-1.0, 1.0).acos();
        let sine = theta.sin();
        if sine.abs() < 1e-8 {
            return a;
        }
        let wa = ((1.0 - t) * theta).sin() / sine;
        let wb = (t * theta).sin() / sine;
        Self::new(
            a.x * wa + target.x * wb,
            a.y * wa + target.y * wb,
            a.z * wa + target.z * wb,
            a.w * wa + target.w * wb,
        )
    }
    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.z.is_finite() && self.w.is_finite()
    }
}
impl Mul for Quat {
    type Output = Self;
    fn mul(self, o: Self) -> Self {
        Self::new(
            self.w * o.x + self.x * o.w + self.y * o.z - self.z * o.y,
            self.w * o.y - self.x * o.z + self.y * o.w + self.z * o.x,
            self.w * o.z + self.x * o.y - self.y * o.x + self.z * o.w,
            self.w * o.w - self.x * o.x - self.y * o.y - self.z * o.z,
        )
    }
}
impl Neg for Quat {
    type Output = Self;
    fn neg(self) -> Self {
        Self::new(-self.x, -self.y, -self.z, -self.w)
    }
}

/// Column-major 4x4: `m[col*4+row]`, column vectors.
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
    pub fn rotation_x(a: f32) -> Self {
        let (c, s) = (a.cos(), a.sin());
        let mut r = Self::identity();
        r.m[5] = c;
        r.m[6] = s;
        r.m[9] = -s;
        r.m[10] = c;
        r
    }
    pub fn rotation_y(a: f32) -> Self {
        let (c, s) = (a.cos(), a.sin());
        let mut r = Self::identity();
        r.m[0] = c;
        r.m[2] = -s;
        r.m[8] = s;
        r.m[10] = c;
        r
    }
    pub fn rotation_z(a: f32) -> Self {
        let (c, s) = (a.cos(), a.sin());
        let mut r = Self::identity();
        r.m[0] = c;
        r.m[1] = s;
        r.m[4] = -s;
        r.m[5] = c;
        r
    }
    pub fn at(&self, row: usize, col: usize) -> f32 {
        self.m[col * 4 + row]
    }
    pub fn set(&mut self, row: usize, col: usize, v: f32) {
        self.m[col * 4 + row] = v;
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
    pub fn mul_vec4(self, v: Vec4) -> Vec4 {
        Vec4::new(
            self.m[0] * v.x + self.m[4] * v.y + self.m[8] * v.z + self.m[12] * v.w,
            self.m[1] * v.x + self.m[5] * v.y + self.m[9] * v.z + self.m[13] * v.w,
            self.m[2] * v.x + self.m[6] * v.y + self.m[10] * v.z + self.m[14] * v.w,
            self.m[3] * v.x + self.m[7] * v.y + self.m[11] * v.z + self.m[15] * v.w,
        )
    }
    pub fn transform_point(self, p: Vec3) -> Vec3 {
        let r = self.mul_vec4(Vec4::from_xyz(p, 1.0));
        if r.w.abs() > 1e-6 && (r.w - 1.0).abs() > 1e-6 && r.w != 0.0 {
            Vec3::new(r.x / r.w, r.y / r.w, r.z / r.w)
        } else {
            r.xyz()
        }
    }
    pub fn transform_direction(self, d: Vec3) -> Vec3 {
        self.mul_vec4(Vec4::from_xyz(d, 0.0)).xyz()
    }
    pub fn transposed(self) -> Self {
        let mut r = Self::zero();
        for col in 0..4 {
            for row in 0..4 {
                r.m[row * 4 + col] = self.m[col * 4 + row];
            }
        }
        r
    }
    pub fn determinant3(self) -> f32 {
        self.m[0] * (self.m[5] * self.m[10] - self.m[9] * self.m[6])
            - self.m[4] * (self.m[1] * self.m[10] - self.m[9] * self.m[2])
            + self.m[8] * (self.m[1] * self.m[6] - self.m[5] * self.m[2])
    }
    pub fn is_finite(self) -> bool {
        self.m.iter().all(|v| v.is_finite())
    }
    /// Gauss-Jordan inverse; zero matrix when singular (pivot floor 1e-8).
    pub fn inverse(self) -> Self {
        const FLOOR: f32 = 1e-8;
        let mut a = [[0.0f32; 8]; 4];
        for row in 0..4 {
            for col in 0..4 {
                a[row][col] = self.m[col * 4 + row];
            }
            a[row][4 + row] = 1.0;
        }
        let mut determinant = 1.0f32;
        for col in 0..4 {
            let mut pivot_row = col;
            let mut pivot_value = a[pivot_row][col].abs();
            for row in (col + 1)..4 {
                let cand = a[row][col].abs();
                if cand > pivot_value {
                    pivot_value = cand;
                    pivot_row = row;
                }
            }
            if !pivot_value.is_finite() || pivot_value < FLOOR {
                return Self::zero();
            }
            if pivot_row != col {
                determinant = -determinant;
                a.swap(pivot_row, col);
            }
            determinant *= a[col][col];
            let inv_pivot = 1.0 / a[col][col];
            for k in 0..8 {
                a[col][k] *= inv_pivot;
            }
            for row in 0..4 {
                if row == col {
                    continue;
                }
                let factor = a[row][col];
                if factor == 0.0 {
                    continue;
                }
                for k in 0..8 {
                    let c = a[col][k];
                    a[row][k] -= factor * c;
                }
            }
        }
        if !determinant.is_finite() {
            return Self::zero();
        }
        let mut r = Self::zero();
        for row in 0..4 {
            for col in 0..4 {
                r.m[col * 4 + row] = a[row][4 + col];
            }
        }
        r
    }
}
impl Mul for Mat4 {
    type Output = Self;
    fn mul(self, o: Self) -> Self {
        self.mul_mat(o)
    }
}
impl Mul<Vec4> for Mat4 {
    type Output = Vec4;
    fn mul(self, v: Vec4) -> Vec4 {
        self.mul_vec4(v)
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
    pub const fn new(position: Vec3, rotation: Quat, scale: Vec3) -> Self {
        Self {
            position,
            rotation,
            scale,
        }
    }
    pub fn matrix(self) -> Mat4 {
        Mat4::translation(self.position) * self.rotation.to_mat4() * Mat4::scale(self.scale)
    }
    pub fn inverse_matrix(self) -> Mat4 {
        self.matrix().inverse()
    }
    pub fn transform_point(self, p: Vec3) -> Vec3 {
        self.matrix().transform_point(p)
    }
    pub fn transform_direction(self, d: Vec3) -> Vec3 {
        self.rotation.rotate(d * self.scale)
    }
    pub fn is_finite(self) -> bool {
        self.position.is_finite() && self.rotation.is_finite() && self.scale.is_finite()
    }
    /// Compose `self * other` (apply other first, then self) in TRS space.
    pub fn compose(self, other: Self) -> Self {
        Self {
            position: self.transform_point(other.position),
            rotation: (self.rotation * other.rotation).normalized(),
            scale: self.scale * other.scale,
        }
    }
}

/// Decompose a TRS matrix (mirrors the C++ Skeleton decompose, including
/// folding a reflection into negative x scale).
pub fn decompose(m: Mat4) -> Transform {
    let col_x = Vec3::new(m.m[0], m.m[1], m.m[2]);
    let col_y = Vec3::new(m.m[4], m.m[5], m.m[6]);
    let col_z = Vec3::new(m.m[8], m.m[9], m.m[10]);
    let mut scale = Vec3::new(col_x.length(), col_y.length(), col_z.length());
    let mut rotation = Mat4::identity();
    if scale.x > 1e-8 {
        rotation.m[0] = col_x.x / scale.x;
        rotation.m[1] = col_x.y / scale.x;
        rotation.m[2] = col_x.z / scale.x;
    }
    if scale.y > 1e-8 {
        rotation.m[4] = col_y.x / scale.y;
        rotation.m[5] = col_y.y / scale.y;
        rotation.m[6] = col_y.z / scale.y;
    }
    if scale.z > 1e-8 {
        rotation.m[8] = col_z.x / scale.z;
        rotation.m[9] = col_z.y / scale.z;
        rotation.m[10] = col_z.z / scale.z;
    }
    let det = rotation.m[0] * (rotation.m[5] * rotation.m[10] - rotation.m[6] * rotation.m[9])
        - rotation.m[4] * (rotation.m[1] * rotation.m[10] - rotation.m[2] * rotation.m[9])
        + rotation.m[8] * (rotation.m[1] * rotation.m[6] - rotation.m[2] * rotation.m[5]);
    if det < 0.0 {
        rotation.m[0] = -rotation.m[0];
        rotation.m[1] = -rotation.m[1];
        rotation.m[2] = -rotation.m[2];
        scale.x = -scale.x;
    }
    Transform {
        position: Vec3::new(m.m[12], m.m[13], m.m[14]),
        rotation: quat_from_rotation(rotation),
        scale,
    }
}

pub fn quat_from_rotation(m: Mat4) -> Quat {
    let trace = m.m[0] + m.m[5] + m.m[10];
    let mut q = Quat::identity();
    if trace > 0.0 {
        let s = (trace + 1.0).sqrt() * 2.0;
        q.w = 0.25 * s;
        q.x = (m.m[6] - m.m[9]) / s;
        q.y = (m.m[8] - m.m[2]) / s;
        q.z = (m.m[1] - m.m[4]) / s;
    } else if m.m[0] > m.m[5] && m.m[0] > m.m[10] {
        let s = (1.0 + m.m[0] - m.m[5] - m.m[10]).sqrt() * 2.0;
        q.w = (m.m[6] - m.m[9]) / s;
        q.x = 0.25 * s;
        q.y = (m.m[4] + m.m[1]) / s;
        q.z = (m.m[8] + m.m[2]) / s;
    } else if m.m[5] > m.m[10] {
        let s = (1.0 + m.m[5] - m.m[0] - m.m[10]).sqrt() * 2.0;
        q.w = (m.m[8] - m.m[2]) / s;
        q.x = (m.m[4] + m.m[1]) / s;
        q.y = 0.25 * s;
        q.z = (m.m[6] + m.m[9]) / s;
    } else {
        let s = (1.0 + m.m[10] - m.m[0] - m.m[5]).sqrt() * 2.0;
        q.w = (m.m[1] - m.m[4]) / s;
        q.x = (m.m[8] + m.m[2]) / s;
        q.y = (m.m[6] + m.m[9]) / s;
        q.z = 0.25 * s;
    }
    q.normalized()
}

/// Shortest rotation mapping unit `from` onto unit `to` (antiparallel handled).
pub fn quat_from_to(from: Vec3, to: Vec3) -> Quat {
    let f = from.normalized();
    let t = to.normalized();
    if f.length_squared() == 0.0 || t.length_squared() == 0.0 {
        return Quat::identity();
    }
    let d = f.dot(t);
    if d > 0.999999 {
        return Quat::identity();
    }
    if d < -0.999999 {
        // 180 degrees about any axis perpendicular to f.
        let axis = if f.x.abs() < 0.9 {
            f.cross(Vec3::unit_x()).normalized()
        } else {
            f.cross(Vec3::unit_y()).normalized()
        };
        return Quat::from_axis_angle(axis, std::f32::consts::PI);
    }
    let axis = f.cross(t).normalized();
    let angle = d.clamp(-1.0, 1.0).acos();
    Quat::from_axis_angle(axis, angle)
}
