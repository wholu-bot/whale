//! Render packets, ported from `ParticleRender.cpp` (billboards with view
//! right/up basis, mesh instances, sort modes, distance cull, packet budget
//! clip, append/merge). Frustum culling takes an optional AABB predicate
//! closure instead of the C++ Frustum type; callers supply VP-plane tests.

use crate::asset::{EmitterAsset, ParticleRenderMode, ParticleSortMode};
use crate::math::{Aabb, EPSILON, Mat4, Vec2, Vec3, Vec4, clamp};
use crate::system::Particle;

#[derive(Clone, Copy, Debug)]
pub struct ParticleRenderContext {
    pub view: Mat4,
    pub camera_position: Vec3,
    pub cull_by_distance: bool,
    pub budget: u32,
}
impl Default for ParticleRenderContext {
    fn default() -> Self {
        Self {
            view: Mat4::identity(),
            camera_position: Vec3::zero(),
            cull_by_distance: true,
            budget: 0,
        }
    }
}
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ParticleBillboardVertex {
    pub position: Vec3,
    pub uv: Vec2,
    pub color: Vec4,
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ParticleMeshInstance {
    pub world: Mat4,
    pub color: Vec4,
    pub mesh: u32,
}
impl Default for ParticleMeshInstance {
    fn default() -> Self {
        Self {
            world: Mat4::identity(),
            color: Vec4::white(),
            mesh: 0,
        }
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ParticleDrawBatch {
    pub material: u32,
    pub mesh: u32,
    pub first: u32,
    pub count: u32,
    pub mode: ParticleRenderMode,
}
#[derive(Clone, Debug, Default)]
pub struct ParticleRenderPacket {
    pub billboard_vertices: Vec<ParticleBillboardVertex>,
    pub mesh_instances: Vec<ParticleMeshInstance>,
    pub batches: Vec<ParticleDrawBatch>,
    pub bounds: Aabb,
    pub source_particles: u32,
    pub culled_particles: u32,
    pub budget_dropped: u32,
    pub culled_emitter: bool,
}
impl ParticleRenderPacket {
    pub fn clear(&mut self) {
        self.billboard_vertices.clear();
        self.mesh_instances.clear();
        self.batches.clear();
        self.bounds = Aabb::default();
        self.source_particles = 0;
        self.culled_particles = 0;
        self.budget_dropped = 0;
        self.culled_emitter = false;
    }
}

fn particle_size(p: &Particle, asset: &EmitterAsset) -> f32 {
    let life = if p.lifetime > 0.0 {
        clamp(p.age / p.lifetime, 0.0, 1.0)
    } else {
        1.0
    };
    asset.initial_size.eval(life, p.size_random).max(0.0)
}
fn particle_color(p: &Particle, asset: &EmitterAsset) -> Vec4 {
    let life = if p.lifetime > 0.0 {
        clamp(p.age / p.lifetime, 0.0, 1.0)
    } else {
        1.0
    };
    let g = asset.color_over_life.eval(life);
    g * asset.tint
}
fn particle_bounds(particles: &[Particle], asset: &EmitterAsset) -> Aabb {
    let mut bounds = Aabb::default();
    for p in particles {
        let extent = particle_size(p, asset) * 0.75;
        bounds.expand_point(p.position + Vec3::new(extent, extent, extent));
        bounds.expand_point(p.position - Vec3::new(extent, extent, extent));
    }
    bounds
}

struct Visible {
    index: usize,
    distance_squared: f32,
    serial: u32,
}
fn sort_visible(visible: &mut [Visible], mode: ParticleSortMode) {
    match mode {
        ParticleSortMode::BackToFront => visible.sort_by(|a, b| {
            b.distance_squared
                .partial_cmp(&a.distance_squared)
                .unwrap_or(std::cmp::Ordering::Equal)
                .then_with(|| a.serial.cmp(&b.serial))
        }),
        ParticleSortMode::FrontToBack => visible.sort_by(|a, b| {
            a.distance_squared
                .partial_cmp(&b.distance_squared)
                .unwrap_or(std::cmp::Ordering::Equal)
                .then_with(|| a.serial.cmp(&b.serial))
        }),
        ParticleSortMode::None | ParticleSortMode::ByMaterial => visible.sort_by_key(|v| v.serial),
    }
}

fn append_billboard(
    out: &mut ParticleRenderPacket,
    p: &Particle,
    asset: &EmitterAsset,
    right: Vec3,
    up: Vec3,
) {
    let size = particle_size(p, asset);
    let color = particle_color(p, asset);
    let half = size * 0.5;
    let (cosine, sine) = (p.rotation.cos(), p.rotation.sin());
    let corners = [(-1.0f32, -1.0f32), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)];
    let mut positions = [Vec3::zero(); 4];
    for (i, &(cx, cy)) in corners.iter().enumerate() {
        let x = cx * cosine - cy * sine;
        let y = cx * sine + cy * cosine;
        positions[i] = p.position + right * (x * half) + up * (y * half);
    }
    let uvs = [
        Vec2::new(0.0, 1.0),
        Vec2::new(1.0, 1.0),
        Vec2::new(1.0, 0.0),
        Vec2::new(0.0, 0.0),
    ];
    for &corner in &[0usize, 1, 2, 0, 2, 3] {
        out.billboard_vertices.push(ParticleBillboardVertex {
            position: positions[corner],
            uv: uvs[corner],
            color,
        });
    }
}
fn append_mesh(out: &mut ParticleRenderPacket, p: &Particle, asset: &EmitterAsset) {
    let size = particle_size(p, asset);
    let world = Mat4::translation(p.position)
        * Mat4::rotation_y(p.rotation)
        * Mat4::scale(Vec3::new(size, size, size));
    out.mesh_instances.push(ParticleMeshInstance {
        world,
        color: particle_color(p, asset),
        mesh: asset.mesh,
    });
}

pub fn build_particle_render_data(
    particles: &[Particle],
    asset: &EmitterAsset,
    context: &ParticleRenderContext,
    frustum_intersects: Option<&dyn Fn(&Aabb) -> bool>,
    out: &mut ParticleRenderPacket,
) {
    out.clear();
    out.source_particles = particles.len() as u32;
    if particles.is_empty() {
        return;
    }
    if let Some(pred) = frustum_intersects {
        let emitter_bounds = particle_bounds(particles, asset);
        if !pred(&emitter_bounds) {
            out.culled_emitter = true;
            out.culled_particles = particles.len() as u32;
            return;
        }
    }
    let cull_d2 = if asset.cull_distance > 0.0 {
        asset.cull_distance * asset.cull_distance
    } else {
        0.0
    };
    let mut visible: Vec<Visible> = Vec::new();
    let mut culled = 0u32;
    for (index, p) in particles.iter().enumerate() {
        if particle_size(p, asset) <= 0.0 {
            culled += 1;
            continue;
        }
        let offset = p.position - context.camera_position;
        let d2 = offset.length_squared();
        if context.cull_by_distance && cull_d2 > 0.0 && d2 > cull_d2 {
            culled += 1;
            continue;
        }
        visible.push(Visible {
            index,
            distance_squared: d2,
            serial: p.serial,
        });
    }
    sort_visible(&mut visible, asset.sort_mode);
    if context.budget != 0 && visible.len() > context.budget as usize {
        out.budget_dropped = visible.len() as u32 - context.budget;
        visible.truncate(context.budget as usize);
    }
    out.culled_particles = culled;
    if visible.is_empty() {
        return;
    }
    let (mut right, mut up) = (Vec3::unit_x(), Vec3::unit_y());
    if asset.render_mode == ParticleRenderMode::Billboard {
        let view_right = Vec3::new(context.view.m[0], context.view.m[4], context.view.m[8]);
        let view_up = Vec3::new(context.view.m[1], context.view.m[5], context.view.m[9]);
        right = if view_right.length_squared() > EPSILON {
            view_right.normalized()
        } else {
            Vec3::unit_x()
        };
        up = if view_up.length_squared() > EPSILON {
            view_up.normalized()
        } else {
            Vec3::unit_y()
        };
    }
    let mut bounds = Aabb::default();
    for entry in &visible {
        let p = &particles[entry.index];
        if asset.render_mode == ParticleRenderMode::Mesh {
            append_mesh(out, p, asset);
        } else {
            append_billboard(out, p, asset, right, up);
        }
        let extent = particle_size(p, asset) * 0.75;
        bounds.expand_point(p.position + Vec3::new(extent, extent, extent));
        bounds.expand_point(p.position - Vec3::new(extent, extent, extent));
    }
    out.bounds = bounds;
    let batch = ParticleDrawBatch {
        material: asset.material,
        mesh: if asset.render_mode == ParticleRenderMode::Mesh {
            asset.mesh
        } else {
            0
        },
        first: 0,
        count: if asset.render_mode == ParticleRenderMode::Mesh {
            out.mesh_instances.len() as u32
        } else {
            out.billboard_vertices.len() as u32
        },
        mode: asset.render_mode,
    };
    if batch.count > 0 {
        out.batches.push(batch);
    }
}

pub fn append_particle_render_packet(
    destination: &mut ParticleRenderPacket,
    mut source: ParticleRenderPacket,
) {
    let vertex_base = destination.billboard_vertices.len() as u32;
    let instance_base = destination.mesh_instances.len() as u32;
    for batch in &mut source.batches {
        batch.first += if batch.mode == ParticleRenderMode::Billboard {
            vertex_base
        } else {
            instance_base
        };
    }
    destination.batches.append(&mut source.batches);
    destination
        .billboard_vertices
        .append(&mut source.billboard_vertices);
    destination
        .mesh_instances
        .append(&mut source.mesh_instances);
    if source.bounds.is_valid() {
        if destination.bounds.is_valid() {
            destination.bounds.expand(source.bounds);
        } else {
            destination.bounds = source.bounds;
        }
    }
    destination.source_particles += source.source_particles;
    destination.culled_particles += source.culled_particles;
    destination.budget_dropped += source.budget_dropped;
    destination.culled_emitter = destination.culled_emitter || source.culled_emitter;
}
