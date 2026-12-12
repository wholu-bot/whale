//! Math subset matching `engine/core/include/whale/math/` conventions.

use std::ops::{Add, AddAssign, Div, Mul, Neg, Sub};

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
impl AddAssign for Vec3 {
    fn add_assign(&mut self, o: Self) {
        *self = *self + o;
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
    pub fn rotate(self, v: Vec3) -> Vec3 {
        let qv = Vec3::new(self.x, self.y, self.z);
        let t = qv.cross(v) * 2.0;
        v + t * self.w + qv.cross(t)
    }
    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.z.is_finite() && self.w.is_finite()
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
        self.min = self.min.component_min(p);
        self.max = self.max.component_max(p);
    }
    pub fn from_points(points: &[Vec3]) -> Self {
        let mut b = Aabb::default();
        if let Some(first) = points.first() {
            b.min = *first;
            b.max = *first;
            for p in &points[1..] {
                b.expand_point(*p);
            }
        }
        b
    }
}

/// 2D vector for the partition grid's XZ-plane coordinates.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec2 {
    pub x: f32,
    pub y: f32,
}
impl Vec2 {
    pub const fn new(x: f32, y: f32) -> Self {
        Self { x, y }
    }
    pub const fn zero() -> Self {
        Self::new(0.0, 0.0)
    }
    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite()
    }
}

/// A 1D interval with an explicit invalid state (`min > max`, the default):
/// that is how "no range" is represented, and every operation is defined on
/// invalid inputs instead of panicking — `contains` is false, `intersect`
/// stays invalid on disjoint or invalid inputs, `offset`/`expand` are
/// no-ops, `hull` adopts the valid side. Bounds are inclusive on both ends;
/// a point interval (`min == max`) is valid and degenerate, not empty.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Extent {
    pub min: f64,
    pub max: f64,
}
impl Default for Extent {
    fn default() -> Self {
        Self {
            min: f64::MAX,
            max: f64::MIN,
        }
    }
}
impl Extent {
    pub const fn new(min: f64, max: f64) -> Self {
        Self { min, max }
    }
    pub const fn point(value: f64) -> Self {
        Self {
            min: value,
            max: value,
        }
    }
    pub fn is_valid(self) -> bool {
        self.min <= self.max
    }
    pub fn is_degenerate(self) -> bool {
        self.is_valid() && self.min == self.max
    }
    pub fn size(self) -> f64 {
        self.max - self.min
    }
    pub fn contains(self, value: f64) -> bool {
        self.is_valid() && value >= self.min && value <= self.max
    }
    pub fn contains_extent(self, other: Self) -> bool {
        self.is_valid()
            && other.is_valid()
            && other.min >= self.min
            && other.max <= self.max
    }
    pub fn overlaps(self, other: Self) -> bool {
        self.is_valid()
            && other.is_valid()
            && self.min <= other.max
            && other.min <= self.max
    }
    /// Intersection; invalid when disjoint or either side is invalid.
    pub fn intersect(self, other: Self) -> Self {
        Self::new(self.min.max(other.min), self.max.min(other.max))
    }
    /// Smallest interval covering both; an invalid side yields the other.
    pub fn hull(self, other: Self) -> Self {
        if !self.is_valid() {
            return other;
        }
        if !other.is_valid() {
            return self;
        }
        Self::new(self.min.min(other.min), self.max.max(other.max))
    }
    pub fn offset(&mut self, delta: f64) {
        if self.is_valid() {
            self.min += delta;
            self.max += delta;
        }
    }
    /// Widens both ends by `amount` per side (negative shrinks).
    pub fn expand(&mut self, amount: f64) {
        if self.is_valid() {
            self.min -= amount;
            self.max += amount;
        }
    }
    /// Grows to include `value`; an invalid extent becomes the point.
    pub fn expand_to_include(&mut self, value: f64) {
        if !self.is_valid() {
            self.min = value;
            self.max = value;
            return;
        }
        if value < self.min {
            self.min = value;
        }
        if value > self.max {
            self.max = value;
        }
    }
    /// Nearest endpoint-clamped value; invalid extents pass it through.
    pub fn clamp(self, value: f64) -> f64 {
        if self.is_valid() {
            value.min(self.max).max(self.min)
        } else {
            value
        }
    }
    pub fn center(self) -> f64 {
        if self.is_valid() {
            (self.min + self.max) * 0.5
        } else {
            f64::NAN
        }
    }
    /// Point at clamped fraction `t` of the interval; NaN when invalid.
    pub fn lerp(self, t: f64) -> f64 {
        if !self.is_valid() {
            return f64::NAN;
        }
        let clamped = t.min(1.0).max(0.0);
        self.min + (self.max - self.min) * clamped
    }
}
