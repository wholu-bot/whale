//! Audio constants, buses, listener/transform/play params, attenuation
//! curves and scalar helpers. Ported from `AudioTypes.h` and the free
//! functions in `AudioMixer.cpp`.

use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};

pub const kAudioSampleRate: u32 = 48000;
pub const kAudioChannels: u32 = 2;
pub const kAudioSpeedOfSound: f32 = 343.0;
pub const kAudioFadeSeconds: f32 = 0.005;
pub const kAudioFadeFrames: u32 = 240;
pub const kAudioStreamChunkFrames: u32 = 1024;
pub const kAudioStreamChunkCount: u32 = 4;
pub const kAudioStreamCrossfadeFrames: u32 = 480;
pub const kAudioMaxLogicalVoices: usize = 128;
pub const kAudioMaxRealVoices: usize = 64;
pub const kAudioMaxStreams: u32 = 8;
pub const kAudioResidentBudgetBytes: usize = 32 * 1024 * 1024;
pub const kAudioMaxResidentClipBytes: usize = 8 * 1024 * 1024;

pub type AudioSourceId = u64;
pub const kInvalidAudioSourceId: AudioSourceId = 0;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec3 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

impl Vec3 {
    #[must_use]
    pub const fn zero() -> Self {
        Self {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        }
    }
    #[must_use]
    pub fn distance(self, other: Self) -> f32 {
        let dx = self.x - other.x;
        let dy = self.y - other.y;
        let dz = self.z - other.z;
        (dx * dx + dy * dy + dz * dz).sqrt()
    }
    #[must_use]
    pub fn new(x: f32, y: f32, z: f32) -> Self {
        Self { x, y, z }
    }
    #[must_use]
    pub fn unit_y() -> Self {
        Self {
            x: 0.0,
            y: 1.0,
            z: 0.0,
        }
    }
    #[must_use]
    pub fn unit_z() -> Self {
        Self {
            x: 0.0,
            y: 0.0,
            z: 1.0,
        }
    }
    #[must_use]
    pub fn dot(self, other: Self) -> f32 {
        self.x * other.x + self.y * other.y + self.z * other.z
    }
    #[must_use]
    pub fn cross(self, other: Self) -> Self {
        Self {
            x: self.y * other.z - self.z * other.y,
            y: self.z * other.x - self.x * other.z,
            z: self.x * other.y - self.y * other.x,
        }
    }
    #[must_use]
    pub fn length_squared(self) -> f32 {
        self.dot(self)
    }
    #[must_use]
    pub fn length(self) -> f32 {
        self.length_squared().sqrt()
    }
    #[must_use]
    pub fn normalized(self) -> Self {
        let length = self.length();
        if length > 0.0 && length.is_finite() {
            Self {
                x: self.x / length,
                y: self.y / length,
                z: self.z / length,
            }
        } else {
            Self::default()
        }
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
    #[must_use]
    pub fn identity() -> Self {
        Self {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            w: 1.0,
        }
    }

    #[must_use]
    pub fn normalized(self) -> Self {
        let length = (self.x * self.x + self.y * self.y + self.z * self.z + self.w * self.w).sqrt();
        if length > 0.0 && length.is_finite() {
            Self {
                x: self.x / length,
                y: self.y / length,
                z: self.z / length,
                w: self.w / length,
            }
        } else {
            Self::identity()
        }
    }

    #[must_use]
    pub fn conjugate(self) -> Self {
        Self {
            x: -self.x,
            y: -self.y,
            z: -self.z,
            w: self.w,
        }
    }

    #[must_use]
    pub fn rotate(self, value: Vec3) -> Vec3 {
        let q = self.normalized();
        let u = Vec3 {
            x: q.x,
            y: q.y,
            z: q.z,
        };
        let t = u.cross(value);
        let t = Vec3 {
            x: 2.0 * t.x,
            y: 2.0 * t.y,
            z: 2.0 * t.z,
        };
        let cross = u.cross(t);
        Vec3 {
            x: value.x + q.w * t.x + cross.x,
            y: value.y + q.w * t.y + cross.y,
            z: value.z + q.w * t.z + cross.z,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum AudioBus {
    Music = 0,
    Sfx = 1,
    Ui = 2,
    Ambient = 3,
    Voice = 4,
}

pub const kAudioBusCount: usize = 5;
pub const kInvalidAudioVoice: u32 = u32::MAX;

#[must_use]
pub fn audio_bus_name(bus: AudioBus) -> &'static str {
    match bus {
        AudioBus::Music => "Music",
        AudioBus::Sfx => "SFX",
        AudioBus::Ui => "UI",
        AudioBus::Ambient => "Ambient",
        AudioBus::Voice => "Voice",
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct AudioTransform {
    pub position: Vec3,
    pub velocity: Vec3,
}

#[derive(Clone, Copy, Debug)]
pub struct AudioListener {
    pub position: Vec3,
    pub forward: Vec3,
    pub up: Vec3,
    pub velocity: Vec3,
    pub gain_db: f32,
}

impl Default for AudioListener {
    fn default() -> Self {
        Self {
            position: Vec3::default(),
            forward: Vec3 {
                x: 0.0,
                y: 0.0,
                z: -1.0,
            },
            up: Vec3::unit_y(),
            velocity: Vec3::default(),
            gain_db: 0.0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AudioAttenuationCurve {
    Linear = 0,
    Inverse = 1,
    Logarithmic = 2,
    Custom = 3,
}

pub const kAudioMaxAttenuationPoints: usize = 8;

#[derive(Clone, Copy, Debug, Default)]
pub struct AudioAttenuationPoint {
    pub x: f32,
    pub gain: f32,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct AudioAttenuationCurveData {
    pub points: [AudioAttenuationPoint; kAudioMaxAttenuationPoints],
    pub count: u32,
}

impl AudioAttenuationCurveData {
    pub fn add_point(&mut self, x: f32, gain: f32) -> bool {
        if self.count as usize >= kAudioMaxAttenuationPoints
            || !x.is_finite()
            || !gain.is_finite()
            || !(0.0..=1.0).contains(&x)
        {
            return false;
        }
        let point = AudioAttenuationPoint {
            x: x.clamp(0.0, 1.0),
            gain: gain.clamp(0.0, 1.0),
        };
        let mut index = self.count as usize;
        while index > 0 && self.points[index - 1].x > point.x {
            self.points[index] = self.points[index - 1];
            index -= 1;
        }
        self.points[index] = point;
        self.count += 1;
        true
    }

    pub fn clear(&mut self) {
        self.count = 0;
    }

    #[must_use]
    pub fn evaluate_normalized(&self, mut x: f32) -> f32 {
        if self.count == 0 {
            return 1.0;
        }
        if !x.is_finite() {
            x = 0.0;
        }
        let last = (self.count - 1) as usize;
        if x <= self.points[0].x {
            return self.points[0].gain;
        }
        if x >= self.points[last].x {
            return self.points[last].gain;
        }
        for index in 1..self.count as usize {
            if x <= self.points[index].x {
                let a = self.points[index - 1];
                let b = self.points[index];
                let span = b.x - a.x;
                if span <= 1e-8 {
                    return b.gain;
                }
                let t = (x - a.x) / span;
                return (a.gain + (b.gain - a.gain) * t).clamp(0.0, 1.0);
            }
        }
        self.points[last].gain
    }

    #[must_use]
    pub fn evaluate(&self, distance: f32, ref_distance: f32, max_distance: f32) -> f32 {
        if !distance.is_finite() || distance <= 0.0 {
            return self.evaluate_normalized(0.0);
        }
        let reference = if ref_distance.is_finite() && ref_distance > 0.0 {
            ref_distance
        } else {
            0.0
        };
        if distance <= reference || !max_distance.is_finite() || max_distance <= reference {
            return self.evaluate_normalized(0.0);
        }
        let t = ((distance - reference) / (max_distance - reference)).clamp(0.0, 1.0);
        self.evaluate_normalized(t)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct AudioPlayParams {
    pub bus: AudioBus,
    pub gain_db: f32,
    pub pitch: f32,
    pub ref_distance: f32,
    pub max_distance: f32,
    pub rolloff: f32,
    pub start_offset: f32,
    pub priority: u32,
    pub send_level: f32,
    pub occlusion: f32,
    pub low_pass_hz: f32,
    pub curve: AudioAttenuationCurve,
    pub attenuation_curve: Option<AudioAttenuationCurveData>,
    pub loop_: bool,
    pub spatial: bool,
    pub hrtf: bool,
}

impl Default for AudioPlayParams {
    fn default() -> Self {
        Self {
            bus: AudioBus::Sfx,
            gain_db: 0.0,
            pitch: 1.0,
            ref_distance: 1.0,
            max_distance: 30.0,
            rolloff: 1.0,
            start_offset: 0.0,
            priority: 0,
            send_level: 0.0,
            occlusion: 0.0,
            low_pass_hz: 20000.0,
            curve: AudioAttenuationCurve::Inverse,
            attenuation_curve: None,
            loop_: false,
            spatial: true,
            hrtf: false,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct AudioStatsSnapshot {
    pub logical_voices: u32,
    pub real_voices: u32,
    pub virtual_voices: u32,
    pub active_voices: u32,
    pub underruns: u32,
    pub frames_rendered: u64,
    pub callback_ms_last: f32,
    pub callback_ms_p50: f32,
    pub callback_ms_p99: f32,
    pub callback_ms_peak: f32,
    pub bus_peak_db: [f32; kAudioBusCount],
    pub bus_gain: [f32; kAudioBusCount],
    pub dsp_ms_last: f32,
    pub dsp_ms_peak: f32,
    pub effect_nodes: u32,
    pub hrtf_voices: u32,
    pub resident_bytes: u32,
    pub stream_bytes: u32,
    pub device_sample_rate: u32,
    pub period_frames: u32,
    pub device_lost: bool,
}

impl Default for AudioStatsSnapshot {
    fn default() -> Self {
        Self {
            logical_voices: 0,
            real_voices: 0,
            virtual_voices: 0,
            active_voices: 0,
            underruns: 0,
            frames_rendered: 0,
            callback_ms_last: 0.0,
            callback_ms_p50: 0.0,
            callback_ms_p99: 0.0,
            callback_ms_peak: 0.0,
            bus_peak_db: [-120.0; kAudioBusCount],
            bus_gain: [1.0; kAudioBusCount],
            dsp_ms_last: 0.0,
            dsp_ms_peak: 0.0,
            effect_nodes: 0,
            hrtf_voices: 0,
            resident_bytes: 0,
            stream_bytes: 0,
            device_sample_rate: kAudioSampleRate,
            period_frames: 480,
            device_lost: false,
        }
    }
}

/// Atomic stats block written once per callback, read by UI/logs.
pub struct AudioStats {
    logical_voices: AtomicU32,
    real_voices: AtomicU32,
    virtual_voices: AtomicU32,
    active_voices: AtomicU32,
    underruns: AtomicU32,
    frames_rendered: AtomicU64,
    callback_ms_last: AtomicU32,
    callback_ms_p50: AtomicU32,
    callback_ms_p99: AtomicU32,
    callback_ms_peak: AtomicU32,
    bus_peak_db: [AtomicU32; kAudioBusCount],
    bus_gain: [AtomicU32; kAudioBusCount],
    dsp_ms_last: AtomicU32,
    dsp_ms_peak: AtomicU32,
    effect_nodes: AtomicU32,
    hrtf_voices: AtomicU32,
    resident_bytes: AtomicU32,
    stream_bytes: AtomicU32,
    device_sample_rate: AtomicU32,
    period_frames: AtomicU32,
    device_lost: AtomicBool,
}

fn atomic_f32(value: f32, slot: &AtomicU32) {
    slot.store(value.to_bits(), Ordering::Relaxed);
}
fn load_f32(slot: &AtomicU32) -> f32 {
    f32::from_bits(slot.load(Ordering::Relaxed))
}

impl Default for AudioStats {
    fn default() -> Self {
        Self::new()
    }
}

impl AudioStats {
    #[must_use]
    pub fn new() -> Self {
        let stats = Self {
            logical_voices: AtomicU32::new(0),
            real_voices: AtomicU32::new(0),
            virtual_voices: AtomicU32::new(0),
            active_voices: AtomicU32::new(0),
            underruns: AtomicU32::new(0),
            frames_rendered: AtomicU64::new(0),
            callback_ms_last: AtomicU32::new(0),
            callback_ms_p50: AtomicU32::new(0),
            callback_ms_p99: AtomicU32::new(0),
            callback_ms_peak: AtomicU32::new(0),
            bus_peak_db: Default::default(),
            bus_gain: Default::default(),
            dsp_ms_last: AtomicU32::new(0),
            dsp_ms_peak: AtomicU32::new(0),
            effect_nodes: AtomicU32::new(0),
            hrtf_voices: AtomicU32::new(0),
            resident_bytes: AtomicU32::new(0),
            stream_bytes: AtomicU32::new(0),
            device_sample_rate: AtomicU32::new(kAudioSampleRate),
            period_frames: AtomicU32::new(480),
            device_lost: AtomicBool::new(false),
        };
        for bus in 0..kAudioBusCount {
            stats.bus_peak_db[bus].store((-120.0f32).to_bits(), Ordering::Relaxed);
            stats.bus_gain[bus].store(1.0f32.to_bits(), Ordering::Relaxed);
        }
        stats
    }

    pub fn publish(&self, values: &AudioStatsSnapshot) {
        self.logical_voices
            .store(values.logical_voices, Ordering::Relaxed);
        self.real_voices
            .store(values.real_voices, Ordering::Relaxed);
        self.virtual_voices
            .store(values.virtual_voices, Ordering::Relaxed);
        self.active_voices
            .store(values.active_voices, Ordering::Relaxed);
        self.underruns.store(values.underruns, Ordering::Relaxed);
        self.frames_rendered
            .store(values.frames_rendered, Ordering::Relaxed);
        atomic_f32(values.callback_ms_last, &self.callback_ms_last);
        atomic_f32(values.callback_ms_p50, &self.callback_ms_p50);
        atomic_f32(values.callback_ms_p99, &self.callback_ms_p99);
        atomic_f32(values.callback_ms_peak, &self.callback_ms_peak);
        for bus in 0..kAudioBusCount {
            atomic_f32(values.bus_peak_db[bus], &self.bus_peak_db[bus]);
            atomic_f32(values.bus_gain[bus], &self.bus_gain[bus]);
        }
        atomic_f32(values.dsp_ms_last, &self.dsp_ms_last);
        atomic_f32(values.dsp_ms_peak, &self.dsp_ms_peak);
        self.effect_nodes
            .store(values.effect_nodes, Ordering::Relaxed);
        self.hrtf_voices
            .store(values.hrtf_voices, Ordering::Relaxed);
        self.resident_bytes
            .store(values.resident_bytes, Ordering::Relaxed);
        self.stream_bytes
            .store(values.stream_bytes, Ordering::Relaxed);
        self.device_sample_rate
            .store(values.device_sample_rate, Ordering::Relaxed);
        self.period_frames
            .store(values.period_frames, Ordering::Relaxed);
        self.device_lost
            .store(values.device_lost, Ordering::Release);
    }

    #[must_use]
    pub fn snapshot(&self) -> AudioStatsSnapshot {
        let mut bus_peak_db = [0f32; kAudioBusCount];
        let mut bus_gain = [0f32; kAudioBusCount];
        for bus in 0..kAudioBusCount {
            bus_peak_db[bus] = load_f32(&self.bus_peak_db[bus]);
            bus_gain[bus] = load_f32(&self.bus_gain[bus]);
        }
        AudioStatsSnapshot {
            logical_voices: self.logical_voices.load(Ordering::Relaxed),
            real_voices: self.real_voices.load(Ordering::Relaxed),
            virtual_voices: self.virtual_voices.load(Ordering::Relaxed),
            active_voices: self.active_voices.load(Ordering::Relaxed),
            underruns: self.underruns.load(Ordering::Relaxed),
            frames_rendered: self.frames_rendered.load(Ordering::Relaxed),
            callback_ms_last: load_f32(&self.callback_ms_last),
            callback_ms_p50: load_f32(&self.callback_ms_p50),
            callback_ms_p99: load_f32(&self.callback_ms_p99),
            callback_ms_peak: load_f32(&self.callback_ms_peak),
            bus_peak_db,
            bus_gain,
            dsp_ms_last: load_f32(&self.dsp_ms_last),
            dsp_ms_peak: load_f32(&self.dsp_ms_peak),
            effect_nodes: self.effect_nodes.load(Ordering::Relaxed),
            hrtf_voices: self.hrtf_voices.load(Ordering::Relaxed),
            resident_bytes: self.resident_bytes.load(Ordering::Relaxed),
            stream_bytes: self.stream_bytes.load(Ordering::Relaxed),
            device_sample_rate: self.device_sample_rate.load(Ordering::Relaxed),
            period_frames: self.period_frames.load(Ordering::Relaxed),
            device_lost: self.device_lost.load(Ordering::Acquire),
        }
    }

    pub fn set_device_lost(&self, lost: bool) {
        self.device_lost.store(lost, Ordering::Release);
    }

    #[must_use]
    pub fn device_lost(&self) -> bool {
        self.device_lost.load(Ordering::Acquire)
    }

    pub fn set_resident_bytes(&self, bytes: u32) {
        self.resident_bytes.store(bytes, Ordering::Relaxed);
    }

    pub fn set_device_info(&self, sample_rate: u32, period_frames: u32) {
        self.device_sample_rate
            .store(sample_rate, Ordering::Relaxed);
        self.period_frames.store(period_frames, Ordering::Relaxed);
    }

    pub fn set_stream_bytes(&self, bytes: u32) {
        self.stream_bytes.store(bytes, Ordering::Relaxed);
    }
}

#[must_use]
pub fn db_to_linear(db: f32) -> f32 {
    if !db.is_finite() {
        return 0.0;
    }
    10f32.powf(db / 20.0)
}

#[must_use]
pub fn linear_to_db(linear: f32) -> f32 {
    if !linear.is_finite() || linear <= 1e-6 {
        return -120.0;
    }
    20.0 * linear.log10()
}

#[must_use]
pub fn attenuation_gain(distance: f32, ref_distance: f32, max_distance: f32, rolloff: f32) -> f32 {
    attenuation_gain_curve(
        distance,
        ref_distance,
        max_distance,
        rolloff,
        AudioAttenuationCurve::Inverse,
    )
}

#[must_use]
pub fn attenuation_gain_curve(
    distance: f32,
    ref_distance: f32,
    max_distance: f32,
    rolloff: f32,
    curve: AudioAttenuationCurve,
) -> f32 {
    attenuation_gain_curve_data(distance, ref_distance, max_distance, rolloff, curve, None)
}

#[must_use]
pub fn attenuation_gain_curve_data(
    distance: f32,
    ref_distance: f32,
    max_distance: f32,
    rolloff: f32,
    curve: AudioAttenuationCurve,
    data: Option<&AudioAttenuationCurveData>,
) -> f32 {
    if curve == AudioAttenuationCurve::Custom {
        if let Some(data) = data {
            return data.evaluate(distance, ref_distance, max_distance);
        }
    }
    if !distance.is_finite() || distance <= 0.0 {
        return 1.0;
    }
    let reference = if ref_distance.is_finite() && ref_distance > 0.0 {
        ref_distance
    } else {
        0.0
    };
    if distance <= reference {
        return 1.0;
    }
    let bounded = max_distance.is_finite() && max_distance > reference;
    if bounded && distance >= max_distance {
        return 0.0;
    }
    if !rolloff.is_finite() || rolloff <= 0.0 {
        return 1.0;
    }
    let safe_ref = if reference <= 0.0 { 0.001 } else { reference };
    match curve {
        AudioAttenuationCurve::Linear | AudioAttenuationCurve::Custom => {
            if !bounded {
                return 1.0;
            }
            let t = (distance - safe_ref) / (max_distance - safe_ref);
            (1.0 - t).clamp(0.0, 1.0)
        }
        AudioAttenuationCurve::Logarithmic => {
            if !bounded {
                return 1.0;
            }
            let t = ((distance - safe_ref) / (max_distance - safe_ref)).clamp(0.0, 1.0);
            (1.0 - (1.0 + 9.0 * t).log10()).clamp(0.0, 1.0)
        }
        AudioAttenuationCurve::Inverse => safe_ref / (safe_ref + rolloff * (distance - safe_ref)),
    }
}

#[must_use]
pub fn occlusion_cutoff_hz(occlusion: f32) -> f32 {
    // f32::clamp forwards NaN rather than clamping it, so a non-finite occlusion
    // would poison the whole cutoff. Treat it as "no occlusion" instead.
    let factor = if occlusion.is_finite() {
        occlusion.clamp(0.0, 1.0)
    } else {
        0.0
    };
    20000.0 * 0.035f32.powf(factor)
}

#[must_use]
pub fn equal_power_pan(azimuth: f32) -> (f32, f32) {
    let azimuth = if azimuth.is_finite() { azimuth } else { 0.0 };
    let angle = std::f32::consts::FRAC_PI_4 + azimuth * 0.5;
    (angle.cos(), angle.sin())
}

#[must_use]
pub fn source_azimuth(forward: Vec3, right: Vec3, direction: Vec3) -> f32 {
    let forward = forward.normalized();
    let right = right.normalized();
    let side = direction.dot(right);
    let front = direction.dot(forward);
    if side.abs() < 1e-7 && front.abs() < 1e-7 {
        return 0.0;
    }
    side.atan2(front.abs())
}

#[must_use]
pub fn doppler_rate(relative_radial_velocity: f32, pitch: f32) -> f32 {
    let safe_pitch = if pitch.is_finite() && pitch > 0.0 {
        pitch
    } else {
        1.0
    };
    let velocity = if relative_radial_velocity.is_finite() {
        relative_radial_velocity.clamp(-300.0, 300.0)
    } else {
        0.0
    };
    let rate = kAudioSpeedOfSound / (kAudioSpeedOfSound + velocity);
    rate.clamp(0.5, 2.0) * safe_pitch
}

#[must_use]
pub fn soft_clip(sample: f32) -> f32 {
    if !sample.is_finite() {
        return 0.0;
    }
    if sample <= -1.0 {
        return -2.0 / 3.0;
    }
    if sample >= 1.0 {
        return 2.0 / 3.0;
    }
    sample - sample * sample * sample / 3.0
}

#[must_use]
pub fn flush_denormal(sample: f32) -> f32 {
    if !sample.is_finite() {
        return 0.0;
    }
    if sample.abs() < 1e-20 { 0.0 } else { sample }
}

pub(crate) fn clamp_finite(value: f32, low: f32, high: f32) -> f32 {
    if !value.is_finite() {
        return if low > 0.0 { low } else { 0.0 };
    }
    value.clamp(low, high)
}
