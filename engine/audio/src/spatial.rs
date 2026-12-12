//! Deterministic spatial source: distance attenuation, equal-power pan,
//! air absorption, occluder optical depth with one-pole smoothing, doppler.
//! Ported from `AudioSpatial.h/.cpp`.

use std::sync::{Mutex, OnceLock};

use crate::types::{
    AudioAttenuationCurve, AudioListener, Quat, Vec3, attenuation_gain_curve_data, clamp_finite,
    db_to_linear, doppler_rate, equal_power_pan, linear_to_db, occlusion_cutoff_hz, source_azimuth,
};

pub const kAudioMaxOccluders: usize = 32;
const MAX_TRAVERSAL_METERS: f32 = 1e6;
const MAX_OPTICAL_DEPTH_DB: f32 = 1e6;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AudioOccluderShape {
    Sphere = 0,
    Box = 1,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AudioOccluderMaterial {
    Generic = 0,
    Fabric = 1,
    Wood = 2,
    Concrete = 3,
    Glass = 4,
    Metal = 5,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct AudioOccluderMaterialInfo {
    pub hf_loss_db_per_meter: f32,
    pub level_loss_db_per_meter: f32,
}

#[derive(Clone, Copy, Debug)]
pub struct AudioOccluder {
    pub shape: AudioOccluderShape,
    pub center: Vec3,
    pub half_extents: Vec3,
    pub rotation: Quat,
    pub radius: f32,
    pub material: AudioOccluderMaterial,
    pub attenuation_db_per_meter: f32,
    pub level_loss_db_per_meter: f32,
    pub enabled: bool,
}

impl Default for AudioOccluder {
    fn default() -> Self {
        Self {
            shape: AudioOccluderShape::Sphere,
            center: Vec3::default(),
            half_extents: Vec3 {
                x: 0.5,
                y: 0.5,
                z: 0.5,
            },
            rotation: Quat::identity(),
            radius: 0.5,
            material: AudioOccluderMaterial::Generic,
            attenuation_db_per_meter: -1.0,
            level_loss_db_per_meter: -1.0,
            enabled: true,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct AudioSpatialConfig {
    pub ref_distance: f32,
    pub max_distance: f32,
    pub rolloff: f32,
    pub curve: AudioAttenuationCurve,
    pub air_absorption_distance: f32,
    pub air_absorption_min_hz: f32,
    pub occlusion_attack_seconds: f32,
    pub occlusion_release_seconds: f32,
    pub occlusion_gain_db: f32,
    pub occlusion_depth_reference_db: f32,
    pub occlusion_min_cutoff_hz: f32,
    pub occlusion_level_attack_seconds: f32,
    pub occlusion_level_release_seconds: f32,
    pub enable_air_absorption: bool,
    pub enable_occlusion: bool,
}

impl Default for AudioSpatialConfig {
    fn default() -> Self {
        Self {
            ref_distance: 1.0,
            max_distance: 30.0,
            rolloff: 1.0,
            curve: AudioAttenuationCurve::Inverse,
            air_absorption_distance: 120.0,
            air_absorption_min_hz: 1500.0,
            occlusion_attack_seconds: 0.04,
            occlusion_release_seconds: 0.18,
            occlusion_gain_db: -9.0,
            occlusion_depth_reference_db: 2.0,
            occlusion_min_cutoff_hz: 200.0,
            occlusion_level_attack_seconds: 0.04,
            occlusion_level_release_seconds: 0.18,
            enable_air_absorption: true,
            enable_occlusion: true,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct AudioSpatialState {
    pub distance: f32,
    pub azimuth: f32,
    pub gain: f32,
    pub gain_db: f32,
    pub left_gain: f32,
    pub right_gain: f32,
    pub air_cutoff_hz: f32,
    pub occlusion: f32,
    pub occlusion_cutoff_hz: f32,
    pub low_pass_hz: f32,
    pub doppler_rate: f32,
    pub occlusion_depth_db: f32,
    pub occlusion_level_loss_db: f32,
    pub occlusion_gain_db: f32,
    pub occluded: bool,
}

impl Default for AudioSpatialState {
    fn default() -> Self {
        Self {
            distance: 0.0,
            azimuth: 0.0,
            gain: 1.0,
            gain_db: 0.0,
            left_gain: std::f32::consts::FRAC_1_SQRT_2,
            right_gain: std::f32::consts::FRAC_1_SQRT_2,
            air_cutoff_hz: 20000.0,
            occlusion: 0.0,
            occlusion_cutoff_hz: 20000.0,
            low_pass_hz: 20000.0,
            doppler_rate: 1.0,
            occlusion_depth_db: 0.0,
            occlusion_level_loss_db: 0.0,
            occlusion_gain_db: 0.0,
            occluded: false,
        }
    }
}

fn material_overrides() -> &'static Mutex<[Option<AudioOccluderMaterialInfo>; 6]> {
    static TABLE: OnceLock<Mutex<[Option<AudioOccluderMaterialInfo>; 6]>> = OnceLock::new();
    TABLE.get_or_init(|| Mutex::new([None; 6]))
}

pub fn set_occluder_material_info(
    material: AudioOccluderMaterial,
    info: AudioOccluderMaterialInfo,
) -> bool {
    if !info.hf_loss_db_per_meter.is_finite()
        || !info.level_loss_db_per_meter.is_finite()
        || info.hf_loss_db_per_meter < 0.0
        || info.level_loss_db_per_meter < 0.0
    {
        return false;
    }
    material_overrides()
        .lock()
        .expect("material table poisoned")[material as usize] = Some(info);
    true
}

pub fn occluder_material_overridden(material: AudioOccluderMaterial) -> bool {
    material_overrides()
        .lock()
        .expect("material table poisoned")[material as usize]
        .is_some()
}

pub fn reset_occluder_material_overrides() {
    *material_overrides()
        .lock()
        .expect("material table poisoned") = [None; 6];
}

#[must_use]
pub fn occluder_material_info(material: AudioOccluderMaterial) -> AudioOccluderMaterialInfo {
    if let Some(info) = material_overrides()
        .lock()
        .expect("material table poisoned")[material as usize]
    {
        return info;
    }
    let (hf, level) = match material {
        AudioOccluderMaterial::Fabric => (4.0, 1.0),
        AudioOccluderMaterial::Wood => (9.0, 4.0),
        AudioOccluderMaterial::Concrete => (14.0, 7.0),
        AudioOccluderMaterial::Glass => (5.0, 2.0),
        AudioOccluderMaterial::Metal => (24.0, 12.0),
        AudioOccluderMaterial::Generic => (6.0, 2.0),
    };
    AudioOccluderMaterialInfo {
        hf_loss_db_per_meter: hf,
        level_loss_db_per_meter: level,
    }
}

fn finite_vec(value: Vec3) -> bool {
    value.x.is_finite() && value.y.is_finite() && value.z.is_finite()
}

fn sanitize_vec(value: Vec3) -> Vec3 {
    if finite_vec(value) {
        value
    } else {
        Vec3::default()
    }
}

fn sub(a: Vec3, b: Vec3) -> Vec3 {
    Vec3 {
        x: a.x - b.x,
        y: a.y - b.y,
        z: a.z - b.z,
    }
}
fn add(a: Vec3, b: Vec3) -> Vec3 {
    Vec3 {
        x: a.x + b.x,
        y: a.y + b.y,
        z: a.z + b.z,
    }
}
fn scale(a: Vec3, s: f32) -> Vec3 {
    Vec3 {
        x: a.x * s,
        y: a.y * s,
        z: a.z * s,
    }
}

fn one_pole_coefficient(seconds: f32, dt: f32) -> f32 {
    if seconds.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater)
        || dt.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater)
    {
        return 1.0;
    }
    1.0 - (-dt / seconds).exp()
}

fn segment_hits_sphere(a: Vec3, b: Vec3, center: Vec3, radius: f32) -> bool {
    if !finite_vec(a)
        || !finite_vec(b)
        || !finite_vec(center)
        || !radius.is_finite()
        || radius < 0.0
    {
        return false;
    }
    let direction = sub(b, a);
    let length_squared = direction.dot(direction);
    if length_squared <= 1e-12 {
        return sub(a, center).length() <= radius;
    }
    let offset = sub(a, center);
    let b_term = offset.dot(direction);
    let c_term = offset.dot(offset) - radius * radius;
    if c_term <= 0.0 {
        return true;
    }
    if b_term > 0.0 {
        return false;
    }
    let discriminant = b_term * b_term - length_squared * c_term;
    if discriminant < 0.0 {
        return false;
    }
    let near_t = (-b_term - discriminant.sqrt()) / length_squared;
    (0.0..=1.0).contains(&near_t)
}

fn segment_box_interval(a: Vec3, b: Vec3, center: Vec3, half_extents: Vec3) -> Option<(f32, f32)> {
    let extents = Vec3 {
        x: half_extents.x.max(0.0),
        y: half_extents.y.max(0.0),
        z: half_extents.z.max(0.0),
    };
    let low = sub(center, extents);
    let high = add(center, extents);
    let origin = [a.x, a.y, a.z];
    let delta = [b.x - a.x, b.y - a.y, b.z - a.z];
    let lo = [low.x, low.y, low.z];
    let hi = [high.x, high.y, high.z];
    let mut t_enter = 0.0f32;
    let mut t_exit = 1.0f32;
    for axis in 0..3 {
        if delta[axis].abs() <= 1e-12 {
            if origin[axis] < lo[axis] || origin[axis] > hi[axis] {
                return None;
            }
            continue;
        }
        let inverse = 1.0 / delta[axis];
        let mut t0 = (lo[axis] - origin[axis]) * inverse;
        let mut t1 = (hi[axis] - origin[axis]) * inverse;
        if t0 > t1 {
            std::mem::swap(&mut t0, &mut t1);
        }
        t_enter = t_enter.max(t0);
        t_exit = t_exit.min(t1);
        if t_enter > t_exit {
            return None;
        }
    }
    if t_exit >= 0.0 && t_enter <= 1.0 {
        Some((t_enter, t_exit))
    } else {
        None
    }
}

fn segment_hits_box(a: Vec3, b: Vec3, center: Vec3, half_extents: Vec3) -> bool {
    if !finite_vec(a) || !finite_vec(b) || !finite_vec(center) || !finite_vec(half_extents) {
        return false;
    }
    segment_box_interval(a, b, center, half_extents).is_some()
}

fn segment_thickness_sphere(a: Vec3, b: Vec3, center: Vec3, radius: f32) -> f32 {
    if !finite_vec(a)
        || !finite_vec(b)
        || !finite_vec(center)
        || !radius.is_finite()
        || radius <= 0.0
    {
        return 0.0;
    }
    let direction = sub(b, a);
    let length_squared = direction.dot(direction);
    if length_squared.partial_cmp(&1e-12) != Some(std::cmp::Ordering::Greater) {
        return 0.0;
    }
    let segment_length = length_squared.sqrt();
    let offset = sub(a, center);
    let b_term = offset.dot(direction);
    let c_term = offset.dot(offset) - radius * radius;
    let discriminant = b_term * b_term - length_squared * c_term;
    if !discriminant.is_finite() || discriminant < 0.0 {
        return 0.0;
    }
    let root = discriminant.sqrt();
    let (t_enter, t_exit) = if c_term <= 0.0 {
        (0.0, ((-b_term + root) / length_squared).min(1.0))
    } else {
        let near_t = (-b_term - root) / length_squared;
        let far_t = (-b_term + root) / length_squared;
        if far_t.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater) {
            return 0.0;
        }
        (near_t.max(0.0), far_t.min(1.0))
    };
    if t_exit.partial_cmp(&t_enter) != Some(std::cmp::Ordering::Greater) {
        return 0.0;
    }
    ((t_exit - t_enter) * segment_length).clamp(0.0, MAX_TRAVERSAL_METERS)
}

fn segment_thickness_box(a: Vec3, b: Vec3, center: Vec3, half_extents: Vec3) -> f32 {
    if !finite_vec(a) || !finite_vec(b) || !finite_vec(center) || !finite_vec(half_extents) {
        return 0.0;
    }
    let direction = sub(b, a);
    let length_squared = direction.dot(direction);
    if length_squared.partial_cmp(&1e-12) != Some(std::cmp::Ordering::Greater) {
        return 0.0;
    }
    let Some((t_enter, t_exit)) = segment_box_interval(a, b, center, half_extents) else {
        return 0.0;
    };
    if t_exit.partial_cmp(&t_enter) != Some(std::cmp::Ordering::Greater) {
        return 0.0;
    }
    ((t_exit - t_enter) * length_squared.sqrt()).clamp(0.0, MAX_TRAVERSAL_METERS)
}

#[derive(Default)]
struct OcclusionAccumulation {
    hit: bool,
    depth_db: f32,
    level_loss_db: f32,
}

pub struct AudioSpatialSource {
    config: AudioSpatialConfig,
    listener: AudioListener,
    position: Vec3,
    velocity: Vec3,
    occluders: Vec<AudioOccluder>,
    occlusion: f32,
    level_loss_db: f32,
    state: AudioSpatialState,
}

impl Default for AudioSpatialSource {
    fn default() -> Self {
        Self::new(AudioSpatialConfig::default())
    }
}

impl AudioSpatialSource {
    #[must_use]
    pub fn new(config: AudioSpatialConfig) -> Self {
        let mut source = Self {
            config: AudioSpatialConfig::default(),
            listener: AudioListener::default(),
            position: Vec3::default(),
            velocity: Vec3::default(),
            occluders: Vec::new(),
            occlusion: 0.0,
            level_loss_db: 0.0,
            state: AudioSpatialState::default(),
        };
        source.set_config(config);
        source
    }

    pub fn set_config(&mut self, config: AudioSpatialConfig) {
        let mut config = config;
        config.ref_distance = clamp_finite(config.ref_distance, 0.0, 100000.0);
        config.max_distance = clamp_finite(config.max_distance, 0.0, 1000000.0);
        config.rolloff = clamp_finite(config.rolloff, 0.0, 100.0);
        config.air_absorption_distance =
            clamp_finite(config.air_absorption_distance, 1.0, 1000000.0);
        config.air_absorption_min_hz = clamp_finite(config.air_absorption_min_hz, 20.0, 20000.0);
        config.occlusion_attack_seconds = clamp_finite(config.occlusion_attack_seconds, 0.0, 10.0);
        config.occlusion_release_seconds =
            clamp_finite(config.occlusion_release_seconds, 0.0, 10.0);
        config.occlusion_gain_db = clamp_finite(config.occlusion_gain_db, -96.0, 24.0);
        config.occlusion_depth_reference_db =
            clamp_finite(config.occlusion_depth_reference_db, 0.001, 1000.0);
        config.occlusion_min_cutoff_hz =
            clamp_finite(config.occlusion_min_cutoff_hz, 20.0, 20000.0);
        config.occlusion_level_attack_seconds =
            clamp_finite(config.occlusion_level_attack_seconds, 0.0, 10.0);
        config.occlusion_level_release_seconds =
            clamp_finite(config.occlusion_level_release_seconds, 0.0, 10.0);
        self.config = config;
    }

    #[must_use]
    pub fn config(&self) -> &AudioSpatialConfig {
        &self.config
    }

    pub fn set_listener(&mut self, listener: AudioListener) {
        let mut listener = listener;
        listener.position = sanitize_vec(listener.position);
        listener.velocity = sanitize_vec(listener.velocity);
        if !finite_vec(listener.forward) || listener.forward.length_squared() <= 1e-12 {
            listener.forward = Vec3 {
                x: 0.0,
                y: 0.0,
                z: -1.0,
            };
        }
        if !finite_vec(listener.up) || listener.up.length_squared() <= 1e-12 {
            listener.up = Vec3::unit_y();
        }
        self.listener = listener;
    }

    #[must_use]
    pub fn listener(&self) -> &AudioListener {
        &self.listener
    }

    pub fn set_position(&mut self, position: Vec3) {
        self.position = sanitize_vec(position);
    }

    pub fn set_velocity(&mut self, velocity: Vec3) {
        self.velocity = sanitize_vec(velocity);
    }

    #[must_use]
    pub fn position(&self) -> Vec3 {
        self.position
    }

    #[must_use]
    pub fn velocity(&self) -> Vec3 {
        self.velocity
    }

    pub fn set_occluders(&mut self, occluders: &[AudioOccluder]) {
        self.occluders.clear();
        for copy in occluders {
            if self.occluders.len() >= kAudioMaxOccluders {
                break;
            }
            if !copy.enabled || !finite_vec(copy.center) || !finite_vec(copy.half_extents) {
                continue;
            }
            let mut copy = *copy;
            copy.radius = clamp_finite(copy.radius, 0.0, 1000000.0);
            copy.half_extents = Vec3 {
                x: clamp_finite(copy.half_extents.x, 0.0, 1000000.0),
                y: clamp_finite(copy.half_extents.y, 0.0, 1000000.0),
                z: clamp_finite(copy.half_extents.z, 0.0, 1000000.0),
            };
            if !copy.attenuation_db_per_meter.is_finite() || copy.attenuation_db_per_meter < 0.0 {
                copy.attenuation_db_per_meter = -1.0;
            } else {
                copy.attenuation_db_per_meter = copy.attenuation_db_per_meter.min(1000.0);
            }
            if !copy.level_loss_db_per_meter.is_finite() || copy.level_loss_db_per_meter < 0.0 {
                copy.level_loss_db_per_meter = -1.0;
            } else {
                copy.level_loss_db_per_meter = copy.level_loss_db_per_meter.min(1000.0);
            }
            self.occluders.push(copy);
        }
    }

    #[must_use]
    pub fn occluder_count(&self) -> usize {
        self.occluders.len()
    }

    fn accumulate_occlusion(
        &self,
        listener_position: Vec3,
        source_position: Vec3,
    ) -> OcclusionAccumulation {
        let mut result = OcclusionAccumulation::default();
        for occluder in &self.occluders {
            let oriented = occluder.rotation.x != 0.0
                || occluder.rotation.y != 0.0
                || occluder.rotation.z != 0.0;
            let (thickness, hit) = if occluder.shape == AudioOccluderShape::Box {
                if oriented {
                    let inverse = occluder.rotation.conjugate();
                    let local_a = add(
                        occluder.center,
                        inverse.rotate(sub(listener_position, occluder.center)),
                    );
                    let local_b = add(
                        occluder.center,
                        inverse.rotate(sub(source_position, occluder.center)),
                    );
                    (
                        segment_thickness_box(
                            local_a,
                            local_b,
                            occluder.center,
                            occluder.half_extents,
                        ),
                        segment_hits_box(local_a, local_b, occluder.center, occluder.half_extents),
                    )
                } else {
                    (
                        segment_thickness_box(
                            listener_position,
                            source_position,
                            occluder.center,
                            occluder.half_extents,
                        ),
                        segment_hits_box(
                            listener_position,
                            source_position,
                            occluder.center,
                            occluder.half_extents,
                        ),
                    )
                }
            } else {
                (
                    segment_thickness_sphere(
                        listener_position,
                        source_position,
                        occluder.center,
                        occluder.radius,
                    ),
                    segment_hits_sphere(
                        listener_position,
                        source_position,
                        occluder.center,
                        occluder.radius,
                    ),
                )
            };
            if hit {
                result.hit = true;
            }
            if thickness.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater) {
                continue;
            }
            let info = occluder_material_info(occluder.material);
            let attenuation = if occluder.attenuation_db_per_meter >= 0.0 {
                occluder.attenuation_db_per_meter
            } else {
                info.hf_loss_db_per_meter
            };
            let level_rate = if occluder.level_loss_db_per_meter >= 0.0 {
                occluder.level_loss_db_per_meter
            } else {
                info.level_loss_db_per_meter
            };
            let depth = thickness * attenuation;
            if depth.is_finite() && depth > 0.0 {
                result.depth_db += depth.min(MAX_OPTICAL_DEPTH_DB);
            }
            let level = thickness * level_rate;
            if level.is_finite() && level > 0.0 {
                result.level_loss_db += level.min(MAX_OPTICAL_DEPTH_DB);
            }
        }
        result.depth_db = result.depth_db.clamp(0.0, MAX_OPTICAL_DEPTH_DB);
        result.level_loss_db = result.level_loss_db.clamp(0.0, MAX_OPTICAL_DEPTH_DB);
        result
    }

    pub fn update(&mut self, delta_seconds: f32) -> AudioSpatialState {
        let listener_position = self.listener.position;
        let relative = sub(self.position, listener_position);
        let raw_distance = relative.length();
        let listener_distance = if raw_distance.is_finite() {
            raw_distance
        } else {
            0.0
        };
        let direction = if listener_distance > 1e-6 {
            scale(relative, 1.0 / listener_distance)
        } else {
            Vec3::default()
        };

        let forward_length = self.listener.forward.length();
        let forward = if forward_length > 1e-6 && forward_length.is_finite() {
            scale(self.listener.forward, 1.0 / forward_length)
        } else {
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: -1.0,
            }
        };
        let mut right = forward.cross(self.listener.up);
        let right_length = right.length();
        if right_length > 1e-6 && right_length.is_finite() {
            right = scale(right, 1.0 / right_length);
        } else {
            right = Vec3 {
                x: 1.0,
                y: 0.0,
                z: 0.0,
            };
        }

        let azimuth = source_azimuth(forward, right, direction);
        let attenuation = attenuation_gain_curve_data(
            listener_distance,
            self.config.ref_distance,
            self.config.max_distance,
            self.config.rolloff,
            self.config.curve,
            None,
        );

        let accumulation = if self.config.enable_occlusion {
            self.accumulate_occlusion(listener_position, self.position)
        } else {
            OcclusionAccumulation::default()
        };

        let mut target_occlusion = 0.0f32;
        if accumulation.depth_db > 0.0 {
            let normalized = accumulation.depth_db / self.config.occlusion_depth_reference_db;
            target_occlusion = (1.0 - (-normalized).exp()).clamp(0.0, 1.0);
        }
        let dt = clamp_finite(delta_seconds, 0.0, 0.25);
        if dt > 0.0 {
            let time_constant = if target_occlusion > self.occlusion {
                self.config.occlusion_attack_seconds
            } else {
                self.config.occlusion_release_seconds
            };
            let coefficient = one_pole_coefficient(time_constant, dt);
            self.occlusion += (target_occlusion - self.occlusion) * coefficient;
            self.occlusion = self.occlusion.clamp(0.0, 1.0);

            let level_time_constant = if accumulation.level_loss_db > self.level_loss_db {
                self.config.occlusion_level_attack_seconds
            } else {
                self.config.occlusion_level_release_seconds
            };
            let level_coefficient = one_pole_coefficient(level_time_constant, dt);
            self.level_loss_db +=
                (accumulation.level_loss_db - self.level_loss_db) * level_coefficient;
            self.level_loss_db = self.level_loss_db.clamp(0.0, MAX_OPTICAL_DEPTH_DB);
        }
        if self.occluders.is_empty() && dt <= 0.0 {
            self.occlusion = 0.0;
            self.level_loss_db = 0.0;
        }

        let mut air_cutoff = 20000.0f32;
        if self.config.enable_air_absorption && listener_distance > self.config.ref_distance {
            let excess = listener_distance - self.config.ref_distance;
            air_cutoff = 20000.0 * (-excess / self.config.air_absorption_distance).exp();
            air_cutoff = air_cutoff.clamp(self.config.air_absorption_min_hz, 20000.0);
        }

        let occlusion_cutoff = clamp_finite(
            occlusion_cutoff_hz(self.occlusion),
            self.config.occlusion_min_cutoff_hz,
            20000.0,
        );
        let occlusion_gain_db = clamp_finite(
            self.config.occlusion_gain_db * self.occlusion - self.level_loss_db,
            -96.0,
            24.0,
        );
        let low_pass = air_cutoff.min(occlusion_cutoff);
        let occlusion_gain = db_to_linear(occlusion_gain_db);

        let (left_gain, right_gain) = equal_power_pan(azimuth);

        let radial = sub(self.velocity, self.listener.velocity);
        let radial_velocity = radial.dot(direction);
        let mut rate = doppler_rate(radial_velocity, 1.0);
        if !rate.is_finite() {
            rate = 1.0;
        }

        self.state = AudioSpatialState {
            distance: listener_distance,
            azimuth,
            gain: clamp_finite(attenuation * occlusion_gain, 0.0, 4.0),
            gain_db: linear_to_db(clamp_finite(attenuation * occlusion_gain, 0.0, 4.0)),
            left_gain,
            right_gain,
            air_cutoff_hz: air_cutoff,
            occlusion: self.occlusion,
            occlusion_cutoff_hz: occlusion_cutoff,
            low_pass_hz: low_pass,
            doppler_rate: rate,
            occlusion_depth_db: accumulation.depth_db,
            occlusion_level_loss_db: self.level_loss_db,
            occlusion_gain_db,
            occluded: accumulation.hit,
        };
        self.state
    }

    #[must_use]
    pub fn state(&self) -> AudioSpatialState {
        self.state
    }
}
