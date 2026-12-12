//! Shape geometry registry + validation, ported (logic core) from
//! `ShapeFactory.cpp`: hull point validation (4..256 finite, non-degenerate
//! volume), mesh index validation, quantized shape cache keys. Jolt shape
//! creation itself stays in the C++ factory.

use crate::math::{Aabb, Vec3};
use crate::types::{ShapeDesc, ShapeType};
use std::collections::HashMap;

pub const K_MAX_CONVEX_HULL_POINTS: usize = 256;
const MIN_HULL_VOLUME: f32 = 1e-9;

fn finite(v: Vec3) -> bool {
    v.is_finite()
}
fn quantize(value: f32) -> i32 {
    let scaled = (value * 10_000.0).round();
    if scaled > 2e9 {
        2_000_000_000
    } else if scaled < -2e9 {
        -2_000_000_000
    } else {
        scaled as i32
    }
}

/// Degeneracy probe: largest tetrahedron volume over triples offset from
/// the first point. Zero for coplanar/collinear point sets.
fn max_tetra_volume(points: &[Vec3]) -> f32 {
    if points.len() < 4 {
        return 0.0;
    }
    let origin = points[0];
    let mut best = 0.0f32;
    for i in 1..points.len() {
        for j in (i + 1)..points.len() {
            for k in (j + 1)..points.len() {
                let a = points[i] - origin;
                let b = points[j] - origin;
                let c = points[k] - origin;
                let v = a.dot(b.cross(c)).abs() / 6.0;
                if v > best {
                    best = v;
                }
            }
        }
    }
    best
}

#[derive(Clone, Debug)]
struct GeometryEntry {
    bounds: Aabb,
    point_count: usize,
    is_mesh: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct ShapeKey {
    pub ty: u8,
    pub geometry: u64,
    pub values: [i32; 12],
}

#[derive(Clone, Debug, Default)]
pub struct ShapeRegistry {
    geometries: HashMap<u64, GeometryEntry>,
    next_geometry: u64,
    cache: HashMap<ShapeKey, u64>,
    next_shape: u64,
}
impl ShapeRegistry {
    pub fn new() -> Self {
        Self {
            next_geometry: 1,
            next_shape: 1,
            ..Default::default()
        }
    }
    pub fn geometry_count(&self) -> u32 {
        self.geometries.len() as u32
    }
    pub fn contains(&self, geometry: u64) -> bool {
        self.geometries.contains_key(&geometry)
    }
    pub fn add_convex_hull(&mut self, points: &[Vec3]) -> Result<u64, String> {
        if points.len() < 4 {
            return Err("convex hull needs at least 4 points".to_string());
        }
        if points.len() > K_MAX_CONVEX_HULL_POINTS {
            return Err(format!(
                "convex hull has {} points; maximum is {K_MAX_CONVEX_HULL_POINTS}",
                points.len()
            ));
        }
        for (i, p) in points.iter().enumerate() {
            if !finite(*p) {
                return Err(format!("convex hull point {i} is not finite"));
            }
        }
        if max_tetra_volume(points) <= MIN_HULL_VOLUME {
            return Err("convex hull is degenerate".to_string());
        }
        let id = self.next_geometry;
        self.next_geometry += 1;
        self.geometries.insert(
            id,
            GeometryEntry {
                bounds: Aabb::from_points(points),
                point_count: points.len(),
                is_mesh: false,
            },
        );
        Ok(id)
    }
    pub fn add_mesh(&mut self, vertices: &[Vec3], indices: &[u32]) -> Result<u64, String> {
        if vertices.is_empty() {
            return Err("mesh needs at least one vertex".to_string());
        }
        for (i, v) in vertices.iter().enumerate() {
            if !finite(*v) {
                return Err(format!("mesh vertex {i} is not finite"));
            }
        }
        if indices.len() % 3 != 0 {
            return Err("mesh indices must be a triangle list".to_string());
        }
        for &idx in indices {
            if idx as usize >= vertices.len() {
                return Err("mesh index out of range".to_string());
            }
        }
        let id = self.next_geometry;
        self.next_geometry += 1;
        self.geometries.insert(
            id,
            GeometryEntry {
                bounds: Aabb::from_points(vertices),
                point_count: vertices.len(),
                is_mesh: true,
            },
        );
        Ok(id)
    }
    pub fn release(&mut self, geometry: u64) {
        self.geometries.remove(&geometry);
    }
    pub fn geometry_bounds(&self, geometry: u64) -> Option<Aabb> {
        self.geometries.get(&geometry).map(|g| g.bounds)
    }
    pub fn geometry_point_count(&self, geometry: u64) -> Option<usize> {
        self.geometries.get(&geometry).map(|g| g.point_count)
    }
    pub fn is_mesh(&self, geometry: u64) -> Option<bool> {
        self.geometries.get(&geometry).map(|g| g.is_mesh)
    }

    pub fn make_key(desc: &ShapeDesc) -> ShapeKey {
        let mut values = [0i32; 12];
        values[0] = quantize(desc.half_extents.x);
        values[1] = quantize(desc.half_extents.y);
        values[2] = quantize(desc.half_extents.z);
        values[3] = quantize(desc.radius);
        values[4] = quantize(desc.half_height);
        values[5] = quantize(desc.offset.x);
        values[6] = quantize(desc.offset.y);
        values[7] = quantize(desc.offset.z);
        values[8] = quantize(desc.rotation.x);
        values[9] = quantize(desc.rotation.y);
        values[10] = quantize(desc.rotation.z);
        values[11] = quantize(desc.rotation.w);
        ShapeKey {
            ty: desc.ty as u8,
            geometry: desc.geometry,
            values,
        }
    }

    pub fn validate(&self, desc: &ShapeDesc) -> Result<(), String> {
        match desc.ty {
            ShapeType::Box => {
                for (label, v) in [
                    ("half_extents.x", desc.half_extents.x),
                    ("half_extents.y", desc.half_extents.y),
                    ("half_extents.z", desc.half_extents.z),
                ] {
                    if !v.is_finite() || v <= 0.0 {
                        return Err(format!("box {label} must be positive and finite"));
                    }
                }
            }
            ShapeType::Sphere => {
                if !desc.radius.is_finite() || desc.radius <= 0.0 {
                    return Err("sphere radius must be positive and finite".to_string());
                }
            }
            ShapeType::Capsule => {
                if !desc.radius.is_finite() || desc.radius <= 0.0 {
                    return Err("capsule radius must be positive and finite".to_string());
                }
                if !desc.half_height.is_finite() || desc.half_height < 0.0 {
                    return Err("capsule half_height must be finite and non-negative".to_string());
                }
            }
            ShapeType::ConvexHull | ShapeType::Mesh => {
                if !self.geometries.contains_key(&desc.geometry) {
                    return Err(format!("geometry {} is not registered", desc.geometry));
                }
            }
        }
        if !desc.offset.is_finite() || !desc.rotation.is_finite() {
            return Err("shape offset/rotation must be finite".to_string());
        }
        Ok(())
    }

    /// Cached shape id for a descriptor (the C++ factory caches Jolt shapes
    /// under the quantized key; here the cache holds stable ids).
    /// Mesh shapes with `allow_mesh = false` resolve to their geometry id
    /// directly (the caller falls back to the convex hull, as in C++).
    pub fn get_shape(&mut self, desc: &ShapeDesc, allow_mesh: bool) -> Result<u64, String> {
        self.validate(desc)?;
        if desc.ty == ShapeType::Mesh && !allow_mesh {
            return Ok(desc.geometry);
        }
        let key = Self::make_key(desc);
        if let Some(id) = self.cache.get(&key) {
            return Ok(*id);
        }
        let id = self.next_shape;
        self.next_shape += 1;
        self.cache.insert(key, id);
        Ok(id)
    }
    pub fn cache_size(&self) -> usize {
        self.cache.len()
    }
    pub fn shape_volume(&self, desc: &ShapeDesc) -> f32 {
        match desc.ty {
            ShapeType::ConvexHull | ShapeType::Mesh => match self.geometry_bounds(desc.geometry) {
                Some(b) => {
                    let e = b.max - b.min;
                    (e.x * e.y * e.z).max(0.0)
                }
                None => 0.0,
            },
            _ => desc.analytic_volume(),
        }
    }
    pub fn shape_mass(&self, desc: &ShapeDesc, density: f32) -> f32 {
        self.shape_volume(desc) * density
    }
}
