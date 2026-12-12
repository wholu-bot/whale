//! Procedural cape + character capsule, ported from `ClothCharacter.cpp`.

use crate::math::{Mat4, Vec2, Vec3};
use crate::types::{ClothDesc, Collider, ColliderKind, SkinBinding};

#[derive(Clone, Copy, Debug)]
pub struct CapeDesc {
    pub columns: u32,
    pub rows: u32,
    pub width: f32,
    pub length: f32,
    pub top_center: Vec3,
    pub right: Vec3,
    pub down: Vec3,
    pub pinned_rows: u32,
    pub upper_joint: u32,
    pub lower_joint: u32,
    pub blend_rows: f32,
}
impl Default for CapeDesc {
    fn default() -> Self {
        Self {
            columns: 100,
            rows: 50,
            width: 0.95,
            length: 1.30,
            top_center: Vec3::new(0.0, 1.56, -0.17),
            right: Vec3::unit_x(),
            down: Vec3::new(0.0, -1.0, 0.0),
            pinned_rows: 1,
            upper_joint: 0,
            lower_joint: 0,
            blend_rows: 7.0,
        }
    }
}

pub fn make_cape(desc: &CapeDesc) -> ClothDesc {
    let mut result = ClothDesc::default();
    if desc.columns < 2 || desc.rows < 2 || desc.width <= 0.0 || desc.length <= 0.0 {
        return result;
    }
    let (columns, rows) = (desc.columns, desc.rows);
    let right = if desc.right.length_squared() > 0.0 {
        desc.right.normalized()
    } else {
        Vec3::unit_x()
    };
    let down = if desc.down.length_squared() > 0.0 {
        desc.down.normalized()
    } else {
        Vec3::new(0.0, -1.0, 0.0)
    };
    let inv_cols = 1.0 / (columns - 1) as f32;
    let inv_rows = 1.0 / (rows - 1) as f32;
    let blend_rows = desc.blend_rows.max(0.0);
    for row in 0..rows {
        let v = row as f32 * inv_rows;
        for col in 0..columns {
            let u = col as f32 * inv_cols;
            let position =
                desc.top_center + right * ((u - 0.5) * desc.width) + down * (v * desc.length);
            result.rest_positions.push(position);
            result.uvs.push(Vec2::new(u, v));
            let pinned = row < desc.pinned_rows;
            result.pinned.push(if pinned { 1 } else { 0 });
            let mut binding = SkinBinding::default();
            binding.joint[0] = desc.upper_joint;
            binding.joint[1] = desc.lower_joint;
            let lower_weight = if desc.upper_joint == desc.lower_joint {
                0.0
            } else {
                v
            };
            binding.weight[0] = 1.0 - lower_weight;
            binding.weight[1] = lower_weight;
            result.skin.push(binding);
            let animation_weight = if pinned {
                1.0
            } else if blend_rows > 0.0 {
                let row_below = (row - desc.pinned_rows + 1) as f32;
                (1.0 - row_below / blend_rows).clamp(0.0, 1.0)
            } else {
                0.0
            };
            result.animation_weights.push(animation_weight);
        }
    }
    for row in 0..rows - 1 {
        for col in 0..columns - 1 {
            let i0 = row * columns + col;
            let (i1, i2, i3) = (i0 + 1, i0 + columns, i0 + columns + 1);
            result.indices.extend_from_slice(&[i0, i1, i2, i1, i3, i2]);
        }
    }
    result
}

pub fn make_character_capsule(
    palette: &[Mat4],
    joint_a: u32,
    bind_a: Vec3,
    joint_b: u32,
    bind_b: Vec3,
    radius: f32,
) -> Option<Collider> {
    if radius <= 0.0 || joint_a as usize >= palette.len() || joint_b as usize >= palette.len() {
        return None;
    }
    let mut out = Collider {
        kind: ColliderKind::Capsule,
        a: palette[joint_a as usize].transform_point(bind_a),
        b: palette[joint_b as usize].transform_point(bind_b),
        radius,
        enabled: true,
        ..Default::default()
    };
    if !out.a.is_finite() || !out.b.is_finite() {
        return None;
    }
    if out.a.distance(out.b) <= 1e-5 {
        return None;
    }
    out.kind = ColliderKind::Capsule;
    Some(out)
}
