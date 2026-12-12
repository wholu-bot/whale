//! Analytic foot ground field, ported from `FootGround.h/.cpp`:
//! sphere/box/plane/vertical-cylinder ray tests, closest hit wins
//! (ties keep the lower primitive index), mask overlap required.

use crate::math::Vec3;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FootGroundSample {
    pub hit: bool,
    pub point: Vec3,
    pub normal: Vec3,
}
impl FootGroundSample {
    pub fn new(point: Vec3, normal: Vec3) -> Self {
        Self {
            hit: true,
            point,
            normal,
        }
    }
}

fn safe_normal(v: Vec3) -> Vec3 {
    if !v.is_finite() {
        return Vec3::unit_y();
    }
    let m = v.length();
    if m < 1e-6 { Vec3::unit_y() } else { v / m }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FootGroundPrimitiveKind {
    Sphere = 0,
    Box,
    Plane,
    Cylinder,
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FootGroundPrimitive {
    pub kind: FootGroundPrimitiveKind,
    pub center: Vec3,
    pub half_extents: Vec3,
    pub radius: f32,
    pub normal: Vec3,
    pub collision_mask: u32,
}
impl Default for FootGroundPrimitive {
    fn default() -> Self {
        Self {
            kind: FootGroundPrimitiveKind::Sphere,
            center: Vec3::zero(),
            half_extents: Vec3::new(0.5, 0.5, 0.5),
            radius: 0.5,
            normal: Vec3::unit_y(),
            collision_mask: 0xFFFF_FFFF,
        }
    }
}

fn ray_sphere(
    origin: Vec3,
    dir: Vec3,
    center: Vec3,
    radius: f32,
    max_distance: f32,
) -> Option<(f32, Vec3)> {
    if !radius.is_finite() || radius <= 0.0 {
        return None;
    }
    let offset = origin - center;
    let b = offset.dot(dir);
    let c = offset.length_squared() - radius * radius;
    let disc = b * b - c;
    if !disc.is_finite() || disc < 0.0 {
        return None;
    }
    let root = disc.sqrt();
    let mut t = -b - root;
    if t < 0.0 {
        t = -b + root;
    }
    if !t.is_finite() || t < 0.0 || t > max_distance {
        return None;
    }
    let hit = origin + dir * t;
    Some((t, safe_normal(hit - center)))
}

fn ray_box(
    origin: Vec3,
    dir: Vec3,
    center: Vec3,
    half: Vec3,
    max_distance: f32,
) -> Option<(f32, Vec3)> {
    let minimum = center - half;
    let maximum = center + half;
    let mut near_t = 0.0f32;
    let mut far_t = max_distance;
    let mut near_axis: Option<usize> = None;
    let o = [origin.x, origin.y, origin.z];
    let d = [dir.x, dir.y, dir.z];
    let mn = [minimum.x, minimum.y, minimum.z];
    let mx = [maximum.x, maximum.y, maximum.z];
    for axis in 0..3 {
        if d[axis].abs() < 1e-8 {
            if o[axis] < mn[axis] || o[axis] > mx[axis] {
                return None;
            }
            continue;
        }
        let inverse = 1.0 / d[axis];
        let mut t0 = (mn[axis] - o[axis]) * inverse;
        let mut t1 = (mx[axis] - o[axis]) * inverse;
        if t0 > t1 {
            std::mem::swap(&mut t0, &mut t1);
        }
        if t0 > near_t {
            near_t = t0;
            near_axis = Some(axis);
        }
        far_t = far_t.min(t1);
        if near_t > far_t {
            return None;
        }
    }
    let t = if near_t >= 0.0 && near_axis.is_some() {
        near_t
    } else {
        far_t
    };
    if !t.is_finite() || t < 0.0 || t > max_distance {
        return None;
    }
    let hit = origin + dir * t;
    let normal = match near_axis {
        Some(0) => Vec3::new(if hit.x >= center.x { 1.0 } else { -1.0 }, 0.0, 0.0),
        Some(1) => Vec3::new(0.0, if hit.y >= center.y { 1.0 } else { -1.0 }, 0.0),
        Some(2) => Vec3::new(0.0, 0.0, if hit.z >= center.z { 1.0 } else { -1.0 }),
        _ => safe_normal(-dir),
    };
    Some((t, normal))
}

fn ray_plane(
    origin: Vec3,
    dir: Vec3,
    point: Vec3,
    normal: Vec3,
    max_distance: f32,
) -> Option<(f32, Vec3)> {
    let denom = dir.dot(normal);
    if !denom.is_finite() || denom.abs() < 1e-8 {
        return None;
    }
    let t = (point - origin).dot(normal) / denom;
    if !t.is_finite() || t < 0.0 || t > max_distance {
        return None;
    }
    Some((t, if denom < 0.0 { normal } else { -normal }))
}

fn ray_cylinder(
    origin: Vec3,
    dir: Vec3,
    center: Vec3,
    radius: f32,
    half_height: f32,
    max_distance: f32,
) -> Option<(f32, Vec3)> {
    if !radius.is_finite() || radius <= 0.0 || !half_height.is_finite() || half_height < 0.0 {
        return None;
    }
    let low = center.y - half_height;
    let high = center.y + half_height;
    let mut best = max_distance;
    let mut best_normal = Vec3::unit_y();
    let mut found = false;
    let accept =
        |t: f32, normal: Vec3, best: &mut f32, best_normal: &mut Vec3, found: &mut bool| {
            if t > 1e-6 && t < *best {
                *best = t;
                *best_normal = normal;
                *found = true;
            }
        };
    let dx = origin.x - center.x;
    let dz = origin.z - center.z;
    let a = dir.x * dir.x + dir.z * dir.z;
    if a > 1e-12 {
        let b = 2.0 * (dx * dir.x + dz * dir.z);
        let c = dx * dx + dz * dz - radius * radius;
        let disc = b * b - 4.0 * a * c;
        if disc >= 0.0 {
            let root = disc.sqrt();
            for t in [(-b - root) / (2.0 * a), (-b + root) / (2.0 * a)] {
                let y = origin.y + t * dir.y;
                if t <= 1e-6 || t >= best || y < low || y > high {
                    continue;
                }
                let point = Vec3::new(
                    origin.x + t * dir.x - center.x,
                    0.0,
                    origin.z + t * dir.z - center.z,
                );
                accept(
                    t,
                    safe_normal(point),
                    &mut best,
                    &mut best_normal,
                    &mut found,
                );
            }
        }
    }
    if dir.y.abs() > 1e-12 {
        for cap in [low, high] {
            let t = (cap - origin.y) / dir.y;
            if t <= 1e-6 || t >= best {
                continue;
            }
            let px = origin.x + t * dir.x - center.x;
            let pz = origin.z + t * dir.z - center.z;
            if px * px + pz * pz <= radius * radius {
                accept(
                    t,
                    Vec3::new(0.0, if cap == high { 1.0 } else { -1.0 }, 0.0),
                    &mut best,
                    &mut best_normal,
                    &mut found,
                );
            }
        }
    }
    if found {
        Some((best, best_normal))
    } else {
        None
    }
}

#[derive(Clone, Debug, Default)]
pub struct FootGroundField {
    primitives: Vec<FootGroundPrimitive>,
}
impl FootGroundField {
    pub const K_MAX_PRIMITIVES: u32 = 64;
    pub fn new() -> Self {
        Self::default()
    }
    pub fn clear(&mut self) {
        self.primitives.clear();
    }
    pub fn primitive_count(&self) -> u32 {
        self.primitives.len() as u32
    }
    pub fn primitive(&self, index: u32) -> &FootGroundPrimitive {
        &self.primitives[index as usize]
    }
    fn full(&self) -> bool {
        self.primitives.len() >= Self::K_MAX_PRIMITIVES as usize
    }
    pub fn add_sphere(&mut self, center: Vec3, radius: f32, collision_mask: u32) -> bool {
        if self.full() || !center.is_finite() || !radius.is_finite() || radius <= 0.0 {
            return false;
        }
        self.primitives.push(FootGroundPrimitive {
            kind: FootGroundPrimitiveKind::Sphere,
            center,
            radius,
            collision_mask,
            ..Default::default()
        });
        true
    }
    pub fn add_box(&mut self, center: Vec3, half_extents: Vec3, collision_mask: u32) -> bool {
        if self.full() || !center.is_finite() || !half_extents.is_finite() {
            return false;
        }
        self.primitives.push(FootGroundPrimitive {
            kind: FootGroundPrimitiveKind::Box,
            center,
            half_extents: Vec3::new(
                half_extents.x.abs(),
                half_extents.y.abs(),
                half_extents.z.abs(),
            ),
            collision_mask,
            ..Default::default()
        });
        true
    }
    pub fn add_plane(&mut self, point_on_plane: Vec3, normal: Vec3, collision_mask: u32) -> bool {
        if self.full() || !point_on_plane.is_finite() || !normal.is_finite() {
            return false;
        }
        let magnitude = normal.length();
        if magnitude < 1e-6 {
            return false;
        }
        self.primitives.push(FootGroundPrimitive {
            kind: FootGroundPrimitiveKind::Plane,
            center: point_on_plane,
            normal: normal / magnitude,
            collision_mask,
            ..Default::default()
        });
        true
    }
    pub fn add_cylinder(
        &mut self,
        center: Vec3,
        radius: f32,
        half_height: f32,
        collision_mask: u32,
    ) -> bool {
        if self.full()
            || !center.is_finite()
            || !radius.is_finite()
            || radius <= 0.0
            || !half_height.is_finite()
            || half_height < 0.0
            || collision_mask == 0
        {
            return false;
        }
        self.primitives.push(FootGroundPrimitive {
            kind: FootGroundPrimitiveKind::Cylinder,
            center,
            radius,
            half_extents: Vec3::new(0.5, half_height, 0.5),
            collision_mask,
            ..Default::default()
        });
        true
    }
    pub fn trace(
        &self,
        origin: Vec3,
        direction: Vec3,
        max_distance: f32,
        collision_mask: u32,
    ) -> Option<FootGroundSample> {
        if !origin.is_finite()
            || !direction.is_finite()
            || !max_distance.is_finite()
            || max_distance <= 0.0
            || collision_mask == 0
        {
            return None;
        }
        let direction_length = direction.length();
        if direction_length < 1e-6 {
            return None;
        }
        let ray_direction = direction / direction_length;
        let mut best_t = max_distance;
        let mut best_normal = Vec3::unit_y();
        let mut found = false;
        for primitive in &self.primitives {
            if primitive.collision_mask & collision_mask == 0 {
                continue;
            }
            let hit = match primitive.kind {
                FootGroundPrimitiveKind::Sphere => ray_sphere(
                    origin,
                    ray_direction,
                    primitive.center,
                    primitive.radius,
                    best_t,
                ),
                FootGroundPrimitiveKind::Box => ray_box(
                    origin,
                    ray_direction,
                    primitive.center,
                    primitive.half_extents,
                    best_t,
                ),
                FootGroundPrimitiveKind::Plane => ray_plane(
                    origin,
                    ray_direction,
                    primitive.center,
                    primitive.normal,
                    best_t,
                ),
                FootGroundPrimitiveKind::Cylinder => ray_cylinder(
                    origin,
                    ray_direction,
                    primitive.center,
                    primitive.radius,
                    primitive.half_extents.y,
                    best_t,
                ),
            };
            let Some((t, normal)) = hit else { continue };
            if found && t >= best_t {
                continue;
            }
            found = true;
            best_t = t;
            best_normal = normal;
        }
        if !found {
            return None;
        }
        Some(FootGroundSample {
            hit: true,
            point: origin + ray_direction * best_t,
            normal: safe_normal(best_normal),
        })
    }
}

/// Caller-supplied ground query (closure form of the C++ fn-pointer +
/// user-data pair). The closure receives origin/direction/max_distance/
/// mask and returns a hit sample.
pub type FootTraceFn = dyn Fn(Vec3, Vec3, f32, u32) -> Option<FootGroundSample>;

pub struct FootGroundQuery {
    pub trace: Option<Box<FootTraceFn>>,
    pub collision_mask: u32,
    pub trace_distance: f32,
    pub max_slope_degrees: f32,
}
impl Default for FootGroundQuery {
    fn default() -> Self {
        Self {
            trace: None,
            collision_mask: 0xFFFF_FFFF,
            trace_distance: 0.60,
            max_slope_degrees: 55.0,
        }
    }
}
impl FootGroundQuery {
    pub fn from_field(field: std::rc::Rc<FootGroundField>) -> Self {
        Self {
            trace: Some(Box::new(move |origin, dir, max_distance, mask| {
                field.trace(origin, dir, max_distance, mask)
            })),
            ..Default::default()
        }
    }
    pub fn valid(&self) -> bool {
        self.trace.is_some() && self.collision_mask != 0 && self.trace_distance > 0.0
    }
    pub fn trace(
        &self,
        origin: Vec3,
        direction: Vec3,
        max_distance: f32,
        mask: u32,
    ) -> Option<FootGroundSample> {
        self.trace
            .as_ref()
            .and_then(|f| f(origin, direction, max_distance, mask))
    }
}

/// Slope test: a hit steeper than `max_slope_degrees` against +Y is a wall.
pub fn acceptable_normal(normal: Vec3, max_slope_degrees: f32) -> bool {
    if !normal.is_finite() {
        return false;
    }
    let magnitude = normal.length();
    if magnitude < 1e-6 {
        return false;
    }
    let limit = max_slope_degrees.clamp(0.0, 90.0);
    let cosine = (normal / magnitude).dot(Vec3::unit_y()).clamp(-1.0, 1.0);
    cosine >= (limit * std::f32::consts::PI / 180.0).cos()
}

pub fn safe_normal_up(v: Vec3) -> Vec3 {
    if !v.is_finite() {
        return Vec3::unit_y();
    }
    let m = v.length();
    if m < 1e-5 {
        return Vec3::unit_y();
    }
    let n = v / m;
    if n.y < 0.0 { -n } else { n }
}
