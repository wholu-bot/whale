//! Cloth types, ported from `Cloth.h`.

use crate::math::{Mat4, Vec2, Vec3};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ConstraintKind {
    Edge,
    Shear,
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Constraint {
    pub a: u32,
    pub b: u32,
    pub rest_length: f32,
    pub compliance: f32,
    pub kind: ConstraintKind,
    pub lambda: f32,
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BendConstraint {
    pub a: u32,
    pub b: u32,
    pub rest_length: f32,
    pub compliance: f32,
    pub lambda: f32,
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SkinBinding {
    pub joint: [u32; 4],
    pub weight: [f32; 4],
}
impl Default for SkinBinding {
    fn default() -> Self {
        Self {
            joint: [0; 4],
            weight: [0.0; 4],
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct ClothDesc {
    pub rest_positions: Vec<Vec3>,
    pub indices: Vec<u32>,
    pub uvs: Vec<Vec2>,
    pub pinned: Vec<u8>,
    pub skin: Vec<SkinBinding>,
    pub animation_weights: Vec<f32>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ColliderKind {
    Sphere,
    Capsule,
    Plane,
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Collider {
    pub kind: ColliderKind,
    pub a: Vec3,
    pub b: Vec3,
    pub normal: Vec3,
    pub radius: f32,
    pub offset: f32,
    pub enabled: bool,
}
impl Default for Collider {
    fn default() -> Self {
        Self {
            kind: ColliderKind::Sphere,
            a: Vec3::zero(),
            b: Vec3::zero(),
            normal: Vec3::unit_y(),
            radius: 0.0,
            offset: 0.0,
            enabled: true,
        }
    }
}
impl Collider {
    pub fn sphere(center: Vec3, radius: f32) -> Self {
        Self {
            kind: ColliderKind::Sphere,
            a: center,
            radius,
            ..Default::default()
        }
    }
    pub fn capsule(a: Vec3, b: Vec3, radius: f32) -> Self {
        Self {
            kind: ColliderKind::Capsule,
            a,
            b,
            radius,
            ..Default::default()
        }
    }
    pub fn plane(normal: Vec3, offset: f32) -> Self {
        Self {
            kind: ColliderKind::Plane,
            normal,
            offset,
            ..Default::default()
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ClothParams {
    pub gravity: Vec3,
    pub wind: Vec3,
    pub wind_drag: f32,
    pub air_drag: f32,
    pub damping: f32,
    pub thickness: f32,
    pub friction: f32,
    pub max_acceleration: f32,
    pub max_speed: f32,
    pub edge_compliance: f32,
    pub shear_compliance: f32,
    pub bend_compliance: f32,
    pub tether_scale: f32,
    pub max_stretch: f32,
    pub teleport_threshold: f32,
    pub anim_drive_stiffness: f32,
    pub substeps: u32,
    pub iterations: u32,
    pub sleep_frames: u32,
    pub sleep_speed: f32,
    pub enable_lra: bool,
}
impl Default for ClothParams {
    fn default() -> Self {
        Self {
            gravity: Vec3::new(0.0, -9.81, 0.0),
            wind: Vec3::zero(),
            wind_drag: 1.1,
            air_drag: 0.04,
            damping: 0.15,
            thickness: 0.015,
            friction: 0.35,
            max_acceleration: 250.0,
            max_speed: 45.0,
            edge_compliance: 0.0,
            shear_compliance: 0.00001,
            bend_compliance: 0.0008,
            tether_scale: 1.04,
            max_stretch: 1.10,
            teleport_threshold: 0.6,
            anim_drive_stiffness: 12.0,
            substeps: 3,
            iterations: 5,
            sleep_frames: 30,
            sleep_speed: 0.02,
            enable_lra: true,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ClothStats {
    pub step_ms: f32,
    pub max_stretch: f32,
    pub max_speed: f32,
    pub vertices: u32,
    pub edge_constraints: u32,
    pub shear_constraints: u32,
    pub bend_constraints: u32,
    pub pinned_vertices: u32,
    pub resets: u32,
    pub sub_steps_used: u32,
    pub iterations_used: u32,
    pub sleeping: bool,
}

pub type PaletteMat4 = Mat4;
