//! CPU particle system, ported from `ParticleSystem.cpp`.

use crate::asset::{EmissionShape, EmitterAsset};
use crate::math::{Aabb, EPSILON, Mat4, Vec3, clamp};
use crate::playback::{PlaybackMode, PlaybackResolution, resolve_asset_playback_type};
use crate::rng::{Pcg32, mix_particle_seed};

pub const K_MAX_PARTICLE_SUBSTEPS: u32 = 32;
const MIN_LIFETIME: f32 = 1e-4;

fn radians(deg: f32) -> f32 {
    deg * std::f32::consts::PI / 180.0
}
fn safe_normalize(v: Vec3, fallback: Vec3) -> Vec3 {
    if v.length_squared() <= EPSILON {
        fallback
    } else {
        v.normalized()
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Particle {
    pub position: Vec3,
    pub velocity: Vec3,
    pub age: f32,
    pub lifetime: f32,
    pub rotation: f32,
    pub angular_velocity: f32,
    pub size_random: f32,
    pub serial: u32,
}
impl Default for Particle {
    fn default() -> Self {
        Self {
            position: Vec3::zero(),
            velocity: Vec3::zero(),
            age: 0.0,
            lifetime: 1.0,
            rotation: 0.0,
            angular_velocity: 0.0,
            size_random: 0.5,
            serial: 0,
        }
    }
}
#[derive(Clone, Copy, Debug, Default)]
pub struct ParticleSystemStats {
    pub spawned: u64,
    pub killed: u64,
    pub dropped: u64,
    pub manual_bursts: u64,
    pub active: u32,
    pub emitter_time: f32,
    pub burst_cycles_fired: u32,
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ParticleBurstRuntime {
    pub fired_cycles: u32,
}

#[derive(Clone)]
pub struct ParticleSystem {
    asset: EmitterAsset,
    particles: Vec<Particle>,
    burst_runtime: Vec<ParticleBurstRuntime>,
    transform: Mat4,
    seed: u64,
    next_serial: u32,
    max_particles_override: u32,
    emitter_time: f32,
    start_delay_remaining: f32,
    emission_accumulator: f32,
    advance_accumulator: f32,
    time_scale: f32,
    fixed_step: f32,
    playing: bool,
    emitting: bool,
    bounds: Aabb,
    bounds_valid: bool,
    emission_rng: Pcg32,
    stats: ParticleSystemStats,
    playback_resolution: PlaybackResolution,
    completion_enabled: bool,
}
impl Default for ParticleSystem {
    fn default() -> Self {
        Self {
            asset: EmitterAsset::default(),
            particles: Vec::new(),
            burst_runtime: Vec::new(),
            transform: Mat4::identity(),
            seed: 1,
            next_serial: 0,
            max_particles_override: 0,
            emitter_time: 0.0,
            start_delay_remaining: 0.0,
            emission_accumulator: 0.0,
            advance_accumulator: 0.0,
            time_scale: 1.0,
            fixed_step: 1.0 / 60.0,
            playing: true,
            emitting: true,
            bounds: Aabb::default(),
            bounds_valid: false,
            emission_rng: Pcg32::default(),
            stats: ParticleSystemStats::default(),
            playback_resolution: PlaybackResolution::default(),
            completion_enabled: false,
        }
    }
}
impl ParticleSystem {
    pub fn new(asset: EmitterAsset, seed: u64) -> Self {
        let mut s = Self::default();
        s.set_asset(asset);
        s.set_seed(seed);
        s
    }
    pub fn set_asset(&mut self, asset: EmitterAsset) {
        self.asset = asset;
        self.refresh_playback();
        self.max_particles_override = 0;
        self.particles.clear();
        self.burst_runtime = vec![ParticleBurstRuntime::default(); self.asset.bursts.len()];
        self.stats = ParticleSystemStats::default();
        self.bounds = Aabb::default();
        self.bounds_valid = false;
        self.reset_emission();
    }
    pub fn asset(&self) -> &EmitterAsset {
        &self.asset
    }
    pub fn set_seed(&mut self, seed: u64) {
        self.seed = seed;
        self.restart(true);
    }
    pub fn seed(&self) -> u64 {
        self.seed
    }
    pub fn effective_seed(&self) -> u64 {
        mix_particle_seed(self.seed, self.asset.random_seed)
    }
    fn refresh_playback(&mut self) {
        self.playback_resolution = resolve_asset_playback_type(&self.asset);
        crate::playback::refresh_playback_resolution(&mut self.asset);
    }
    pub fn set_playback_mode(&mut self, mode: PlaybackMode) {
        if self.asset.playback_mode == mode {
            return;
        }
        self.asset.playback_mode = mode;
        self.refresh_playback();
    }
    pub fn playback_mode(&self) -> PlaybackMode {
        self.asset.playback_mode
    }
    pub fn playback_resolution(&self) -> &PlaybackResolution {
        &self.playback_resolution
    }
    pub fn is_finished(&self) -> bool {
        !self.emitting && self.particles.is_empty()
    }
    pub fn is_completed(&self) -> bool {
        self.completion_enabled
            && self.is_finished()
            && self.playback_resolution.effective_type()
                == crate::playback::ResolvedPlaybackType::OneShot
    }
    pub fn set_playback_completion_enabled(&mut self, e: bool) {
        self.completion_enabled = e;
    }
    pub fn playback_completion_enabled(&self) -> bool {
        self.completion_enabled
    }
    pub fn restart(&mut self, keep_seed: bool) {
        if !keep_seed {
            self.seed = mix_particle_seed(self.seed, 0xA5A5A5A5);
        }
        self.clear_particles();
        self.stats = ParticleSystemStats::default();
        self.bounds = Aabb::default();
        self.bounds_valid = false;
        self.advance_accumulator = 0.0;
        self.reset_emission();
    }
    pub fn set_playing(&mut self, playing: bool) {
        self.playing = playing;
    }
    pub fn playing(&self) -> bool {
        self.playing
    }
    pub fn set_time_scale(&mut self, scale: f32) {
        self.time_scale = if !scale.is_finite() || scale < 0.0 {
            0.0
        } else {
            scale
        };
    }
    pub fn time_scale(&self) -> f32 {
        self.time_scale
    }
    pub fn set_transform(&mut self, world: Mat4) {
        self.transform = world;
    }
    pub fn transform(&self) -> &Mat4 {
        &self.transform
    }
    pub fn step(&mut self, dt: f32) {
        if !self.playing || !(dt > 0.0) || !dt.is_finite() {
            return;
        }
        self.integrate(dt);
        self.compact_dead();
        if self.emitting {
            self.emit_for_interval(dt);
        }
        self.rebuild_bounds();
        self.stats.active = self.particles.len() as u32;
    }
    pub fn advance(&mut self, delta: f32) {
        if !self.playing || !(delta > 0.0) || !delta.is_finite() || self.time_scale <= 0.0 {
            return;
        }
        self.advance_accumulator += delta * self.time_scale;
        let max_backlog = self.fixed_step * K_MAX_PARTICLE_SUBSTEPS as f32;
        if self.advance_accumulator > max_backlog {
            self.advance_accumulator = max_backlog;
        }
        let mut steps = 0u32;
        while self.advance_accumulator >= self.fixed_step && steps < K_MAX_PARTICLE_SUBSTEPS {
            self.step(self.fixed_step);
            self.advance_accumulator -= self.fixed_step;
            steps += 1;
        }
    }
    pub fn burst(&mut self, count: u32) {
        self.stats.manual_bursts += 1;
        self.spawn_particles(count);
    }
    pub fn particles(&self) -> &[Particle] {
        &self.particles
    }
    pub fn particles_mut(&mut self) -> &mut Vec<Particle> {
        &mut self.particles
    }
    pub fn active_count(&self) -> usize {
        self.particles.len()
    }
    pub fn capacity_particles(&self) -> u32 {
        if self.max_particles_override == 0 {
            self.asset.max_particles
        } else {
            self.max_particles_override.min(self.asset.max_particles)
        }
    }
    pub fn set_max_particles_override(&mut self, limit: u32) {
        self.max_particles_override = limit;
    }
    pub fn max_particles_override(&self) -> u32 {
        self.max_particles_override
    }
    pub fn bounds(&self) -> &Aabb {
        &self.bounds
    }
    pub fn bounds_valid(&self) -> bool {
        self.bounds_valid
    }
    pub fn stats(&self) -> ParticleSystemStats {
        let mut s = self.stats;
        s.active = self.particles.len() as u32;
        s.emitter_time = self.emitter_time;
        s
    }
    pub fn emitter_time(&self) -> f32 {
        self.emitter_time
    }
    pub fn burst_runtime(&self) -> &[ParticleBurstRuntime] {
        &self.burst_runtime
    }

    fn clear_particles(&mut self) {
        self.particles.clear();
        self.next_serial = 0;
    }
    fn reset_emission(&mut self) {
        self.emitter_time = 0.0;
        self.start_delay_remaining = self.asset.start_delay;
        self.emission_accumulator = 0.0;
        self.emitting = true;
        self.burst_runtime = vec![ParticleBurstRuntime::default(); self.asset.bursts.len()];
        self.emission_rng = Pcg32::new(self.effective_seed(), 0);
        self.stats.emitter_time = 0.0;
        self.stats.burst_cycles_fired = 0;
    }
    fn emit_for_interval(&mut self, dt: f32) {
        let mut remaining = dt;
        let mut guard = 0u32;
        while remaining > 1e-7 && self.emitting && guard < 1024 {
            guard += 1;
            if self.start_delay_remaining > 0.0 {
                let skipped = remaining.min(self.start_delay_remaining);
                self.start_delay_remaining -= skipped;
                remaining -= skipped;
                if self.start_delay_remaining > 0.0 {
                    break;
                }
                continue;
            }
            if self.asset.duration > 0.0 && self.emitter_time >= self.asset.duration - 1e-6 {
                if self.asset.looping {
                    self.emitter_time = 0.0;
                    self.emission_accumulator = 0.0;
                    self.burst_runtime =
                        vec![ParticleBurstRuntime::default(); self.asset.bursts.len()];
                    continue;
                }
                self.emitting = false;
                break;
            }
            let limit = if self.asset.duration > 0.0 {
                self.asset.duration - self.emitter_time
            } else {
                remaining
            };
            let chunk = remaining.min(limit);
            let previous_time = self.emitter_time;
            self.emitter_time += chunk;
            remaining -= chunk;
            self.fire_due_bursts(previous_time);
            let rate = self
                .asset
                .emission_rate
                .sample(self.emission_rng.next_f32())
                .max(0.0);
            self.emission_accumulator += rate * chunk;
            let whole = self.emission_accumulator.floor();
            if whole >= 1.0 {
                let spawn_count = whole as u32;
                self.emission_accumulator -= whole;
                self.spawn_particles(spawn_count);
            }
            if self.asset.duration > 0.0 && self.emitter_time >= self.asset.duration - 1e-6 {
                self.emitter_time = self.asset.duration;
                if self.asset.looping {
                    self.emitter_time = 0.0;
                    self.emission_accumulator = 0.0;
                    self.burst_runtime =
                        vec![ParticleBurstRuntime::default(); self.asset.bursts.len()];
                } else {
                    self.emitting = false;
                }
            }
        }
        self.stats.emitter_time = self.emitter_time;
    }
    fn fire_due_bursts(&mut self, previous_time: f32) {
        for index in 0..self.asset.bursts.len() {
            let burst = self.asset.bursts[index];
            if index >= self.burst_runtime.len() {
                self.burst_runtime
                    .resize(index + 1, ParticleBurstRuntime::default());
            }
            let mut fired = self.burst_runtime[index].fired_cycles;
            if burst.cycles != 0 && fired >= burst.cycles {
                continue;
            }
            let mut trigger = burst.time + burst.interval * fired as f32;
            let mut guard = 0u32;
            while (burst.cycles == 0 || fired < burst.cycles)
                && trigger <= self.emitter_time + 1e-6
                && guard < 4096
            {
                guard += 1;
                if trigger >= previous_time - 1e-6 {
                    let count = self
                        .emission_rng
                        .range_u32(burst.count_min, burst.count_max);
                    self.spawn_particles(count);
                    self.stats.burst_cycles_fired += 1;
                }
                fired += 1;
                self.burst_runtime[index].fired_cycles = fired;
                if burst.interval <= 0.0 {
                    break;
                }
                trigger = burst.time + burst.interval * fired as f32;
            }
            self.burst_runtime[index].fired_cycles = fired;
        }
    }
    fn spawn_particles(&mut self, count: u32) {
        if count == 0 {
            return;
        }
        let capacity = self.capacity_particles() as usize;
        for index in 0..count {
            if self.particles.len() >= capacity {
                self.stats.dropped += (count - index) as u64;
                break;
            }
            self.spawn_one();
            self.stats.spawned += 1;
        }
        self.stats.active = self.particles.len() as u32;
    }
    fn spawn_one(&mut self) {
        let serial = self.next_serial;
        self.next_serial += 1;
        let mut rng = Pcg32::new(self.effective_seed(), serial as u64 * 2 + 1);
        let lifetime = MIN_LIFETIME.max(self.asset.lifetime.sample(rng.next_f32()));
        let size_random = rng.next_f32();
        let rotation = radians(self.asset.rotation.sample(rng.next_f32()));
        let angular_velocity = radians(self.asset.angular_velocity.sample(rng.next_f32()));
        let speed = self.asset.initial_speed.sample(rng.next_f32()).max(0.0);
        let mut local_direction = Vec3::unit_y();
        let local_position = self.sample_shape_position(&mut rng, &mut local_direction);
        let mut direction = self.transform.transform_direction(local_direction);
        direction = safe_normalize(
            direction,
            safe_normalize(self.asset.direction, Vec3::unit_y()),
        );
        if self.asset.spread_deg > 0.0 {
            direction = rng.cone_direction(direction, radians(self.asset.spread_deg));
        }
        direction = safe_normalize(direction, Vec3::unit_y());
        let particle = Particle {
            serial,
            lifetime,
            size_random,
            rotation,
            angular_velocity,
            position: self.transform.transform_point(local_position),
            velocity: direction * speed,
            ..Particle::default()
        };
        self.particles.push(particle);
    }
    fn sample_shape_position(&self, rng: &mut Pcg32, direction: &mut Vec3) -> Vec3 {
        let axis = safe_normalize(self.asset.direction, Vec3::unit_y());
        *direction = axis;
        match self.asset.shape {
            EmissionShape::Point => Vec3::zero(),
            EmissionShape::Sphere => {
                let point = rng.point_in_unit_sphere() * self.asset.shape_radius;
                *direction = safe_normalize(point, axis);
                point
            }
            EmissionShape::Hemisphere => {
                let point = rng.point_in_hemisphere(axis) * self.asset.shape_radius;
                *direction = safe_normalize(point, axis);
                point
            }
            EmissionShape::Box => rng.point_in_box(self.asset.shape_extents),
            EmissionShape::Cone => {
                *direction = rng.cone_direction(axis, radians(self.asset.cone_angle_deg));
                Vec3::zero()
            }
            EmissionShape::Circle => rng.point_in_disc(axis, self.asset.shape_radius),
        }
    }
    fn integrate(&mut self, dt: f32) {
        let damping = if self.asset.drag > 0.0 {
            (-self.asset.drag * dt).exp()
        } else {
            1.0
        };
        for p in &mut self.particles {
            p.velocity *= damping;
            p.velocity += self.asset.gravity * dt;
            p.position += p.velocity * dt;
            p.rotation += p.angular_velocity * dt;
            p.age += dt;
        }
    }
    fn compact_dead(&mut self) {
        let mut write = 0usize;
        for read in 0..self.particles.len() {
            let p = self.particles[read];
            if p.age >= p.lifetime {
                self.stats.killed += 1;
                continue;
            }
            if write != read {
                self.particles[write] = p;
            }
            write += 1;
        }
        self.particles.truncate(write);
    }
    fn rebuild_bounds(&mut self) {
        if self.particles.is_empty() {
            self.bounds = Aabb::default();
            self.bounds_valid = false;
            return;
        }
        let mut bounds = Aabb::default();
        for p in &self.particles {
            let life = clamp(p.age / p.lifetime, 0.0, 1.0);
            let size = self.asset.initial_size.eval(life, p.size_random).max(0.0);
            let extent = size * 0.75;
            bounds.expand_point(p.position + Vec3::new(extent, extent, extent));
            bounds.expand_point(p.position - Vec3::new(extent, extent, extent));
        }
        self.bounds = bounds;
        self.bounds_valid = bounds.is_valid();
    }
}
