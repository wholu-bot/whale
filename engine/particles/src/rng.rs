//! PCG32 (XSH-RR), ported exactly from `ParticleRng.cpp`.

use crate::math::{EPSILON, Vec3, clamp};

const MULTIPLIER: u64 = 6364136223846793005;

fn rotate_right(value: u32, amount: u32) -> u32 {
    (value >> amount) | (value << ((32 - amount) & 31))
}
fn make_basis(axis: Vec3) -> (Vec3, Vec3, Vec3) {
    let normalized = if axis.length_squared() > EPSILON {
        axis.normalized()
    } else {
        Vec3::unit_y()
    };
    let reference = if normalized.y.abs() < 0.9 {
        Vec3::unit_y()
    } else {
        Vec3::unit_x()
    };
    let mut tangent = reference.cross(normalized).normalized();
    if tangent.length_squared() <= EPSILON {
        tangent = Vec3::unit_x();
    }
    let bitangent = normalized.cross(tangent);
    (normalized, tangent, bitangent)
}

#[derive(Clone, Copy, Debug)]
pub struct Pcg32 {
    state: u64,
    increment: u64,
}
impl Default for Pcg32 {
    fn default() -> Self {
        Self {
            state: 0x853c49e6748fea9b,
            increment: 0xda3e39cb94b95bdb,
        }
    }
}
impl Pcg32 {
    pub fn new(seed_value: u64, stream: u64) -> Self {
        let mut rng = Self::default();
        rng.seed(seed_value, stream);
        rng
    }
    pub fn seed(&mut self, seed_value: u64, stream: u64) {
        self.state = 0;
        self.increment = (stream << 1) | 1;
        let _ = self.next_u32();
        self.state = self.state.wrapping_add(seed_value);
        let _ = self.next_u32();
    }
    pub fn next_u32(&mut self) -> u32 {
        let old = self.state;
        self.state = old.wrapping_mul(MULTIPLIER).wrapping_add(self.increment);
        let xorshifted = (((old >> 18) ^ old) >> 27) as u32;
        let rotation = (old >> 59) as u32;
        rotate_right(xorshifted, rotation)
    }
    pub fn next_u64(&mut self) -> u64 {
        let high = self.next_u32() as u64;
        let low = self.next_u32() as u64;
        (high << 32) | low
    }
    pub fn next_f32(&mut self) -> f32 {
        (self.next_u32() >> 8) as f32 * (1.0 / 16777216.0)
    }
    pub fn range(&mut self, min: f32, max: f32) -> f32 {
        if max <= min {
            return min;
        }
        min + (max - min) * self.next_f32()
    }
    pub fn range_u32(&mut self, min: u32, max: u32) -> u32 {
        if max <= min {
            return min;
        }
        let span = (max as u64) - (min as u64) + 1;
        let product = (self.next_u32() as u64) * span;
        min + (product >> 32) as u32
    }
    pub fn unit_vector(&mut self) -> Vec3 {
        let z = 2.0 * self.next_f32() - 1.0;
        let azimuth = 2.0 * std::f32::consts::PI * self.next_f32();
        let radius = (1.0f32 - z * z).max(0.0).sqrt();
        Vec3::new(radius * azimuth.cos(), radius * azimuth.sin(), z)
    }
    pub fn point_in_unit_sphere(&mut self) -> Vec3 {
        for _ in 0..64 {
            let candidate = Vec3::new(
                2.0 * self.next_f32() - 1.0,
                2.0 * self.next_f32() - 1.0,
                2.0 * self.next_f32() - 1.0,
            );
            if candidate.length_squared() <= 1.0 {
                return candidate;
            }
        }
        Vec3::zero()
    }
    pub fn point_in_hemisphere(&mut self, axis: Vec3) -> Vec3 {
        let normalized = if axis.length_squared() > EPSILON {
            axis.normalized()
        } else {
            Vec3::unit_y()
        };
        let mut point = self.point_in_unit_sphere();
        if point.dot(normalized) < 0.0 {
            point = -point;
        }
        point
    }
    pub fn point_in_box(&mut self, extents: Vec3) -> Vec3 {
        Vec3::new(
            self.range(-extents.x, extents.x),
            self.range(-extents.y, extents.y),
            self.range(-extents.z, extents.z),
        )
    }
    pub fn point_in_disc(&mut self, normal: Vec3, radius: f32) -> Vec3 {
        let (_axis, tangent, bitangent) = make_basis(normal);
        let distance = radius * self.next_f32().sqrt();
        let angle = 2.0 * std::f32::consts::PI * self.next_f32();
        tangent * (distance * angle.cos()) + bitangent * (distance * angle.sin())
    }
    pub fn cone_direction(&mut self, axis: Vec3, half_angle_radians: f32) -> Vec3 {
        let (normalized, tangent, bitangent) = make_basis(axis);
        let half = clamp(half_angle_radians, 0.0, std::f32::consts::PI);
        let cos_half = half.cos();
        let cos_theta = 1.0 - self.next_f32() * (1.0 - cos_half);
        let sin_theta = (1.0 - cos_theta * cos_theta).max(0.0).sqrt();
        let azimuth = 2.0 * std::f32::consts::PI * self.next_f32();
        normalized * cos_theta
            + tangent * (sin_theta * azimuth.cos())
            + bitangent * (sin_theta * azimuth.sin())
    }
    /// Rebuilds a generator from raw state/increment (used by the C ABI
    /// bridge, whose C++ object owns the two words).
    #[must_use]
    pub const fn from_state(state: u64, increment: u64) -> Self {
        Self { state, increment }
    }
    pub fn state(&self) -> u64 {
        self.state
    }
    pub fn increment(&self) -> u64 {
        self.increment
    }
    pub fn set_state(&mut self, state: u64) {
        self.state = state;
    }
}

pub const fn mix_particle_seed(seed: u64, emitter_id: u64) -> u64 {
    let mut value =
        seed.wrapping_add(0x9E3779B97F4A7C15u64.wrapping_mul(emitter_id.wrapping_add(1)));
    value ^= value >> 30;
    value = value.wrapping_mul(0xBF58476D1CE4E5B9);
    value ^= value >> 27;
    value = value.wrapping_mul(0x94D049BB133111EB);
    value ^= value >> 31;
    value
}
