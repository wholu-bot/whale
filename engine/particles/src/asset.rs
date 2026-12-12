//! Emitter asset + binary codec, ported from `EmitterAsset.h/.cpp`
//! (v1.1 little-endian payload, magic `WHLE`).

use crate::curve::{ColorGradient, ScalarCurve, ScalarRange};
use crate::math::{Vec3, Vec4};
use crate::playback::{
    PlaybackMode, PlaybackReason, ResolvedPlaybackType, refresh_playback_resolution,
};

pub const K_EMITTER_ASSET_MAJOR: u16 = 1;
pub const K_EMITTER_ASSET_MINOR: u16 = 1;
pub const K_EMITTER_MAGIC: u32 = 0x454C_4857; // 'W','H','L','E' LE
pub const K_MAX_CURVE_KEYS: u32 = 4096;
pub const K_MAX_BURSTS: u32 = 256;
pub const K_MAX_EMITTER_PARTICLES: u32 = 1_000_000;
const MAX_STRING: u32 = 4096;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum EmissionShape {
    #[default]
    Point = 0,
    Sphere = 1,
    Hemisphere = 2,
    Box = 3,
    Cone = 4,
    Circle = 5,
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ParticleRenderMode {
    #[default]
    Billboard = 0,
    Mesh = 1,
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ParticleSortMode {
    None = 0,
    #[default]
    BackToFront = 1,
    FrontToBack = 2,
    ByMaterial = 3,
}
pub fn emission_shape_name(s: EmissionShape) -> &'static str {
    match s {
        EmissionShape::Point => "Point",
        EmissionShape::Sphere => "Sphere",
        EmissionShape::Hemisphere => "Hemisphere",
        EmissionShape::Box => "Box",
        EmissionShape::Cone => "Cone",
        EmissionShape::Circle => "Circle",
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ParticleBurst {
    pub time: f32,
    pub count_min: u32,
    pub count_max: u32,
    pub cycles: u32,
    pub interval: f32,
}
impl Default for ParticleBurst {
    fn default() -> Self {
        Self {
            time: 0.0,
            count_min: 1,
            count_max: 1,
            cycles: 1,
            interval: 1.0,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct EmitterAsset {
    pub name: String,
    pub duration: f32,
    pub looping: bool,
    pub start_delay: f32,
    pub emission_rate: ScalarRange,
    pub bursts: Vec<ParticleBurst>,
    pub max_particles: u32,
    pub lifetime: ScalarRange,
    pub initial_speed: ScalarRange,
    pub initial_size: ScalarRange,
    pub rotation: ScalarRange,
    pub angular_velocity: ScalarRange,
    pub gravity: Vec3,
    pub drag: f32,
    pub friction: f32,
    pub shape: EmissionShape,
    pub direction: Vec3,
    pub shape_extents: Vec3,
    pub shape_radius: f32,
    pub cone_angle_deg: f32,
    pub spread_deg: f32,
    pub size_over_life: ScalarCurve,
    pub color_over_life: ColorGradient,
    pub tint: Vec4,
    pub render_mode: ParticleRenderMode,
    pub sort_mode: ParticleSortMode,
    pub material: u32,
    pub mesh: u32,
    pub cull_distance: f32,
    pub priority: u32,
    pub random_seed: u64,
    pub playback_mode: PlaybackMode,
    pub resolved_playback_type: ResolvedPlaybackType,
    pub playback_reason: PlaybackReason,
    pub playback_warning: String,
}
impl Default for EmitterAsset {
    fn default() -> Self {
        Self {
            name: String::new(),
            duration: 0.0,
            looping: true,
            start_delay: 0.0,
            emission_rate: ScalarRange::new(20.0, 20.0),
            bursts: Vec::new(),
            max_particles: 1000,
            lifetime: ScalarRange::new(1.0, 1.0),
            initial_speed: ScalarRange::new(0.0, 0.0),
            initial_size: ScalarRange::new(0.25, 0.25),
            rotation: ScalarRange::new(0.0, 0.0),
            angular_velocity: ScalarRange::new(0.0, 0.0),
            gravity: Vec3::new(0.0, -9.81, 0.0),
            drag: 0.0,
            friction: 0.0,
            shape: EmissionShape::Point,
            direction: Vec3::unit_y(),
            shape_extents: Vec3::new(0.5, 0.5, 0.5),
            shape_radius: 0.5,
            cone_angle_deg: 25.0,
            spread_deg: 0.0,
            size_over_life: ScalarCurve::constant(1.0),
            color_over_life: ColorGradient::white(),
            tint: Vec4::white(),
            render_mode: ParticleRenderMode::Billboard,
            sort_mode: ParticleSortMode::BackToFront,
            material: 0,
            mesh: 0,
            cull_distance: 100.0,
            priority: 0,
            random_seed: 1,
            playback_mode: PlaybackMode::Auto,
            resolved_playback_type: ResolvedPlaybackType::Undefined,
            playback_reason: PlaybackReason::None,
            playback_warning: String::new(),
        }
    }
}

pub fn normalize_emitter_asset(asset: &mut EmitterAsset) {
    asset.bursts.sort_by(|a, b| {
        a.time
            .partial_cmp(&b.time)
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    asset.emission_rate.curve.normalize();
    asset.lifetime.curve.normalize();
    asset.initial_speed.curve.normalize();
    asset.initial_size.curve.normalize();
    asset.rotation.curve.normalize();
    asset.angular_velocity.curve.normalize();
    asset.size_over_life.normalize();
    asset.color_over_life.normalize();
    refresh_playback_resolution(asset);
}

fn require_finite(label: &str, v: f32) -> Result<(), String> {
    if v.is_finite() {
        Ok(())
    } else {
        Err(format!("{label} must be finite"))
    }
}
fn require_range(label: &str, r: &ScalarRange, non_negative: bool) -> Result<(), String> {
    require_finite(label, r.min)?;
    require_finite(label, r.max)?;
    if r.max < r.min {
        return Err(format!("{label} max must be >= min"));
    }
    if non_negative && r.min < 0.0 {
        return Err(format!("{label} must be non-negative"));
    }
    r.curve.valid()
}

pub fn validate_emitter_asset(asset: &EmitterAsset) -> Result<(), String> {
    if asset.name.len() > MAX_STRING as usize {
        return Err("asset name is too long".to_string());
    }
    require_finite("duration", asset.duration)?;
    if asset.duration < 0.0 {
        return Err("duration must be >= 0 (0 means infinite)".to_string());
    }
    require_finite("start delay", asset.start_delay)?;
    if asset.start_delay < 0.0 {
        return Err("start delay must be >= 0".to_string());
    }
    if asset.max_particles == 0 || asset.max_particles > K_MAX_EMITTER_PARTICLES {
        return Err(format!(
            "max_particles must be in [1, {K_MAX_EMITTER_PARTICLES}]"
        ));
    }
    require_range("emission rate", &asset.emission_rate, true)?;
    require_range("lifetime", &asset.lifetime, true)?;
    require_range("initial speed", &asset.initial_speed, true)?;
    require_range("initial size", &asset.initial_size, true)?;
    require_range("rotation", &asset.rotation, false)?;
    require_range("angular velocity", &asset.angular_velocity, false)?;
    if asset.lifetime.min <= 0.0 {
        return Err("lifetime must be greater than zero".to_string());
    }
    if asset.bursts.len() > K_MAX_BURSTS as usize {
        return Err(format!("at most {K_MAX_BURSTS} bursts are supported"));
    }
    for (i, burst) in asset.bursts.iter().enumerate() {
        require_finite("burst time", burst.time)?;
        if burst.time < 0.0 {
            return Err(format!("burst {i} time must be >= 0"));
        }
        if burst.count_max < burst.count_min {
            return Err(format!("burst {i} count_max must be >= count_min"));
        }
        require_finite("burst interval", burst.interval)?;
        if burst.interval < 0.0 {
            return Err(format!("burst {i} interval must be >= 0"));
        }
        if burst.cycles != 1 && burst.interval <= 0.0 {
            return Err(format!(
                "burst {i} needs a positive interval when repeating"
            ));
        }
    }
    for (label, v) in [
        ("gravity x", asset.gravity.x),
        ("gravity y", asset.gravity.y),
        ("gravity z", asset.gravity.z),
    ] {
        require_finite(label, v)?;
    }
    require_finite("drag", asset.drag)?;
    if asset.drag < 0.0 {
        return Err("drag must be >= 0".to_string());
    }
    require_finite("friction", asset.friction)?;
    if !(0.0..=1.0).contains(&asset.friction) {
        return Err("friction must be in [0, 1]".to_string());
    }
    if asset.direction.length_squared() <= crate::math::EPSILON {
        return Err("direction must not be zero".to_string());
    }
    if !asset.shape_extents.is_finite()
        || asset.shape_extents.x < 0.0
        || asset.shape_extents.y < 0.0
        || asset.shape_extents.z < 0.0
    {
        return Err("shape extents must be finite and non-negative".to_string());
    }
    require_finite("shape radius", asset.shape_radius)?;
    if asset.shape_radius < 0.0 {
        return Err("shape radius must be >= 0".to_string());
    }
    require_finite("cone angle", asset.cone_angle_deg)?;
    if !(0.0..=180.0).contains(&asset.cone_angle_deg) {
        return Err("cone angle must be in [0, 180]".to_string());
    }
    require_finite("spread", asset.spread_deg)?;
    if !(0.0..=180.0).contains(&asset.spread_deg) {
        return Err("spread must be in [0, 180]".to_string());
    }
    asset.size_over_life.valid()?;
    for key in &asset.size_over_life.keys {
        if key.value < 0.0 {
            return Err("size over life must be non-negative".to_string());
        }
    }
    asset.color_over_life.valid()?;
    if asset.render_mode == ParticleRenderMode::Mesh && asset.mesh == 0 {
        return Err("mesh render mode requires a non-zero mesh handle".to_string());
    }
    require_finite("cull distance", asset.cull_distance)?;
    if asset.cull_distance < 0.0 {
        return Err("cull distance must be >= 0".to_string());
    }
    Ok(())
}

// ---- Binary codec ----
struct Writer {
    data: Vec<u8>,
}
impl Writer {
    fn u8(&mut self, v: u8) {
        self.data.push(v);
    }
    fn u16(&mut self, v: u16) {
        self.data.extend_from_slice(&v.to_le_bytes());
    }
    fn u32(&mut self, v: u32) {
        self.data.extend_from_slice(&v.to_le_bytes());
    }
    fn u64(&mut self, v: u64) {
        self.data.extend_from_slice(&v.to_le_bytes());
    }
    fn f32(&mut self, v: f32) {
        self.u32(v.to_bits());
    }
    fn string(&mut self, s: &str) {
        self.u32(s.len() as u32);
        self.data.extend_from_slice(s.as_bytes());
    }
    fn vec3(&mut self, v: Vec3) {
        self.f32(v.x);
        self.f32(v.y);
        self.f32(v.z);
    }
    fn vec4(&mut self, v: Vec4) {
        self.f32(v.x);
        self.f32(v.y);
        self.f32(v.z);
        self.f32(v.w);
    }
    fn patch_u32(&mut self, off: usize, v: u32) {
        self.data[off..off + 4].copy_from_slice(&v.to_le_bytes());
    }
    fn curve(&mut self, c: &ScalarCurve) {
        self.u32(c.keys.len() as u32);
        for k in &c.keys {
            self.f32(k.time);
            self.f32(k.value);
            self.f32(k.in_tangent);
            self.f32(k.out_tangent);
        }
    }
    fn gradient(&mut self, g: &ColorGradient) {
        self.u32(g.keys.len() as u32);
        for k in &g.keys {
            self.f32(k.time);
            self.vec4(k.color);
        }
    }
    fn range(&mut self, r: &ScalarRange) {
        self.f32(r.min);
        self.f32(r.max);
        self.u8(r.curve_enabled as u8);
        self.curve(&r.curve);
    }
}
struct Reader<'a> {
    bytes: &'a [u8],
    off: usize,
}
impl<'a> Reader<'a> {
    fn remaining(&self) -> usize {
        self.bytes.len() - self.off
    }
    fn u8(&mut self) -> Option<u8> {
        let v = *self.bytes.get(self.off)?;
        self.off += 1;
        Some(v)
    }
    fn u16(&mut self) -> Option<u16> {
        let s = self.bytes.get(self.off..self.off + 2)?;
        self.off += 2;
        Some(u16::from_le_bytes(s.try_into().ok()?))
    }
    fn u32(&mut self) -> Option<u32> {
        let s = self.bytes.get(self.off..self.off + 4)?;
        self.off += 4;
        Some(u32::from_le_bytes(s.try_into().ok()?))
    }
    fn u64(&mut self) -> Option<u64> {
        let s = self.bytes.get(self.off..self.off + 8)?;
        self.off += 8;
        Some(u64::from_le_bytes(s.try_into().ok()?))
    }
    fn f32(&mut self) -> Option<f32> {
        Some(f32::from_bits(self.u32()?))
    }
    fn string(&mut self) -> Option<String> {
        let len = self.u32()? as usize;
        if len > MAX_STRING as usize || self.remaining() < len {
            return None;
        }
        let s = std::str::from_utf8(self.bytes.get(self.off..self.off + len)?)
            .ok()?
            .to_string();
        self.off += len;
        Some(s)
    }
    fn vec3(&mut self) -> Option<Vec3> {
        Some(Vec3::new(self.f32()?, self.f32()?, self.f32()?))
    }
    fn vec4(&mut self) -> Option<Vec4> {
        Some(Vec4::new(
            self.f32()?,
            self.f32()?,
            self.f32()?,
            self.f32()?,
        ))
    }
    fn curve(&mut self) -> Option<ScalarCurve> {
        let count = self.u32()?;
        if count > K_MAX_CURVE_KEYS {
            return None;
        }
        let mut c = ScalarCurve::default();
        for _ in 0..count {
            c.keys.push(crate::curve::ScalarCurveKey {
                time: self.f32()?,
                value: self.f32()?,
                in_tangent: self.f32()?,
                out_tangent: self.f32()?,
            });
        }
        Some(c)
    }
    fn gradient(&mut self) -> Option<ColorGradient> {
        let count = self.u32()?;
        if count > K_MAX_CURVE_KEYS {
            return None;
        }
        let mut g = ColorGradient::default();
        for _ in 0..count {
            g.keys.push(crate::curve::ColorKey {
                time: self.f32()?,
                color: self.vec4()?,
            });
        }
        Some(g)
    }
    fn range(&mut self) -> Option<ScalarRange> {
        Some(ScalarRange {
            min: self.f32()?,
            max: self.f32()?,
            curve_enabled: self.u8()? != 0,
            curve: self.curve()?,
        })
    }
}

pub fn encode_emitter_asset(asset: &EmitterAsset) -> Vec<u8> {
    let mut w = Writer { data: Vec::new() };
    w.u32(K_EMITTER_MAGIC);
    w.u16(K_EMITTER_ASSET_MAJOR);
    w.u16(K_EMITTER_ASSET_MINOR);
    let payload_off = w.data.len();
    w.u32(0);
    let payload_start = w.data.len();
    w.string(&asset.name);
    w.f32(asset.duration);
    w.u8(asset.looping as u8);
    w.f32(asset.start_delay);
    w.range(&asset.emission_rate);
    w.u32(asset.bursts.len() as u32);
    for b in &asset.bursts {
        w.f32(b.time);
        w.u32(b.count_min);
        w.u32(b.count_max);
        w.u32(b.cycles);
        w.f32(b.interval);
    }
    w.u32(asset.max_particles);
    w.range(&asset.lifetime);
    w.range(&asset.initial_speed);
    w.range(&asset.initial_size);
    w.range(&asset.rotation);
    w.range(&asset.angular_velocity);
    w.vec3(asset.gravity);
    w.f32(asset.drag);
    w.f32(asset.friction);
    w.u8(asset.shape as u8);
    w.vec3(asset.direction);
    w.vec3(asset.shape_extents);
    w.f32(asset.shape_radius);
    w.f32(asset.cone_angle_deg);
    w.f32(asset.spread_deg);
    w.curve(&asset.size_over_life);
    w.gradient(&asset.color_over_life);
    w.vec4(asset.tint);
    w.u8(asset.render_mode as u8);
    w.u8(asset.sort_mode as u8);
    w.u32(asset.material);
    w.u32(asset.mesh);
    w.f32(asset.cull_distance);
    w.u32(asset.priority);
    w.u64(asset.random_seed);
    let payload_size = (w.data.len() - payload_start) as u32;
    w.patch_u32(payload_off, payload_size);
    w.data
}

// Sequential stream decode assigns fields as they are read.
#[allow(clippy::field_reassign_with_default)]
pub fn decode_emitter_asset(bytes: &[u8]) -> Result<EmitterAsset, String> {
    let mut r = Reader { bytes, off: 0 };
    let magic = r.u32().ok_or("truncated emitter asset header")?;
    let major = r.u16().ok_or("truncated emitter asset header")?;
    let minor = r.u16().ok_or("truncated emitter asset header")?;
    let payload_size = r.u32().ok_or("truncated emitter asset header")? as usize;
    if magic != K_EMITTER_MAGIC {
        return Err("not an emitter asset (bad magic)".to_string());
    }
    if major != K_EMITTER_ASSET_MAJOR {
        return Err(format!("unsupported emitter asset major version {major}"));
    }
    if minor > K_EMITTER_ASSET_MINOR {
        return Err(format!("unsupported emitter asset minor version {minor}"));
    }
    if payload_size != r.remaining() {
        return Err("emitter asset payload size mismatch".to_string());
    }
    let mut a = EmitterAsset::default();
    a.name = r.string().ok_or("malformed emitter asset")?;
    a.duration = r.f32().ok_or("malformed emitter asset")?;
    a.looping = r.u8().ok_or("malformed emitter asset")? != 0;
    a.start_delay = r.f32().ok_or("malformed emitter asset")?;
    a.emission_rate = r.range().ok_or("malformed emitter asset")?;
    let burst_count = r.u32().ok_or("malformed emitter asset")?;
    if burst_count > K_MAX_BURSTS {
        return Err("malformed emitter asset".to_string());
    }
    for _ in 0..burst_count {
        a.bursts.push(ParticleBurst {
            time: r.f32().ok_or("malformed emitter burst")?,
            count_min: r.u32().ok_or("malformed emitter burst")?,
            count_max: r.u32().ok_or("malformed emitter burst")?,
            cycles: r.u32().ok_or("malformed emitter burst")?,
            interval: r.f32().ok_or("malformed emitter burst")?,
        });
    }
    a.max_particles = r.u32().ok_or("malformed emitter asset payload")?;
    a.lifetime = r.range().ok_or("malformed emitter asset payload")?;
    a.initial_speed = r.range().ok_or("malformed emitter asset payload")?;
    a.initial_size = r.range().ok_or("malformed emitter asset payload")?;
    a.rotation = r.range().ok_or("malformed emitter asset payload")?;
    a.angular_velocity = r.range().ok_or("malformed emitter asset payload")?;
    a.gravity = r.vec3().ok_or("malformed emitter asset payload")?;
    a.drag = r.f32().ok_or("malformed emitter asset payload")?;
    if minor >= 1 {
        a.friction = r.f32().ok_or("malformed emitter friction")?;
    }
    let shape = r.u8().ok_or("malformed emitter asset payload")?;
    a.direction = r.vec3().ok_or("malformed emitter asset payload")?;
    a.shape_extents = r.vec3().ok_or("malformed emitter asset payload")?;
    a.shape_radius = r.f32().ok_or("malformed emitter asset payload")?;
    a.cone_angle_deg = r.f32().ok_or("malformed emitter asset payload")?;
    a.spread_deg = r.f32().ok_or("malformed emitter asset payload")?;
    a.size_over_life = r.curve().ok_or("malformed emitter asset payload")?;
    a.color_over_life = r.gradient().ok_or("malformed emitter asset payload")?;
    a.tint = r.vec4().ok_or("malformed emitter asset payload")?;
    let render_mode = r.u8().ok_or("malformed emitter asset payload")?;
    let sort_mode = r.u8().ok_or("malformed emitter asset payload")?;
    a.material = r.u32().ok_or("malformed emitter asset payload")?;
    a.mesh = r.u32().ok_or("malformed emitter asset payload")?;
    a.cull_distance = r.f32().ok_or("malformed emitter asset payload")?;
    a.priority = r.u32().ok_or("malformed emitter asset payload")?;
    a.random_seed = r.u64().ok_or("malformed emitter asset payload")?;
    a.shape = match shape {
        0 => EmissionShape::Point,
        1 => EmissionShape::Sphere,
        2 => EmissionShape::Hemisphere,
        3 => EmissionShape::Box,
        4 => EmissionShape::Cone,
        5 => EmissionShape::Circle,
        _ => return Err("invalid enum in emitter asset".to_string()),
    };
    a.render_mode = match render_mode {
        0 => ParticleRenderMode::Billboard,
        1 => ParticleRenderMode::Mesh,
        _ => return Err("invalid enum in emitter asset".to_string()),
    };
    a.sort_mode = match sort_mode {
        0 => ParticleSortMode::None,
        1 => ParticleSortMode::BackToFront,
        2 => ParticleSortMode::FrontToBack,
        3 => ParticleSortMode::ByMaterial,
        _ => return Err("invalid enum in emitter asset".to_string()),
    };
    validate_emitter_asset(&a)?;
    a.playback_mode = PlaybackMode::Auto;
    refresh_playback_resolution(&mut a);
    Ok(a)
}
