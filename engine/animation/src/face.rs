//! Facial expression set and procedural layers for the visage lane.
//!
//! The registry is deliberately data-only: it names and groups the
//! shapes that an imported morph set provides. A missing target is a
//! content error, not a runtime failure; the rig still evaluates
//! because weights are name-hashed and resolved lazily.
//!
//! 48 shapes across 8 regions (brow, eyelid, cheek, jaw, lip, tongue,
//! nose, ear). This is an original anime-oriented set with its own
//! names and layout, not a clone of any vendor rig or naming table.

use crate::math::{Vec2, Vec3};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum FaceRegion {
    Brow = 0,
    Eyelid = 1,
    Cheek = 2,
    Jaw = 3,
    Lip = 4,
    Tongue = 5,
    Nose = 6,
    Ear = 7,
}

pub const K_FACE_REGION_COUNT: usize = 8;
pub const K_FACE_SHAPE_COUNT: usize = 48;
pub const K_INVALID_FACE_SHAPE: u8 = 0xFF;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FaceShape {
    pub name: &'static str,
    pub region: FaceRegion,
    /// Authored neutral offset, reserved for rigs that need a non-zero
    /// resting shape. The demo rig keeps every offset at zero and lets
    /// the procedural blink/breath layers supply the idle motion.
    pub neutral: f32,
}

pub const K_FACE_SHAPES: [FaceShape; K_FACE_SHAPE_COUNT] = [
    // Brow (6)
    FaceShape { name: "brow_inner_up_L", region: FaceRegion::Brow, neutral: 0.0 },
    FaceShape { name: "brow_inner_up_R", region: FaceRegion::Brow, neutral: 0.0 },
    FaceShape { name: "brow_outer_up_L", region: FaceRegion::Brow, neutral: 0.0 },
    FaceShape { name: "brow_outer_up_R", region: FaceRegion::Brow, neutral: 0.0 },
    FaceShape { name: "brow_down_L", region: FaceRegion::Brow, neutral: 0.0 },
    FaceShape { name: "brow_down_R", region: FaceRegion::Brow, neutral: 0.0 },
    // Eyelid (6)
    FaceShape { name: "eyelid_upper_close_L", region: FaceRegion::Eyelid, neutral: 0.0 },
    FaceShape { name: "eyelid_upper_close_R", region: FaceRegion::Eyelid, neutral: 0.0 },
    FaceShape { name: "eyelid_lower_up_L", region: FaceRegion::Eyelid, neutral: 0.0 },
    FaceShape { name: "eyelid_lower_up_R", region: FaceRegion::Eyelid, neutral: 0.0 },
    FaceShape { name: "eyelid_squint_L", region: FaceRegion::Eyelid, neutral: 0.0 },
    FaceShape { name: "eyelid_squint_R", region: FaceRegion::Eyelid, neutral: 0.0 },
    // Cheek (6)
    FaceShape { name: "cheek_puff_L", region: FaceRegion::Cheek, neutral: 0.0 },
    FaceShape { name: "cheek_puff_R", region: FaceRegion::Cheek, neutral: 0.0 },
    FaceShape { name: "cheek_suck_L", region: FaceRegion::Cheek, neutral: 0.0 },
    FaceShape { name: "cheek_suck_R", region: FaceRegion::Cheek, neutral: 0.0 },
    FaceShape { name: "cheek_raise_L", region: FaceRegion::Cheek, neutral: 0.0 },
    FaceShape { name: "cheek_raise_R", region: FaceRegion::Cheek, neutral: 0.0 },
    // Jaw (6)
    FaceShape { name: "jaw_open", region: FaceRegion::Jaw, neutral: 0.0 },
    FaceShape { name: "jaw_forward", region: FaceRegion::Jaw, neutral: 0.0 },
    FaceShape { name: "jaw_back", region: FaceRegion::Jaw, neutral: 0.0 },
    FaceShape { name: "jaw_left", region: FaceRegion::Jaw, neutral: 0.0 },
    FaceShape { name: "jaw_right", region: FaceRegion::Jaw, neutral: 0.0 },
    FaceShape { name: "jaw_clench", region: FaceRegion::Jaw, neutral: 0.0 },
    // Lip (6)
    FaceShape { name: "lip_upper_up", region: FaceRegion::Lip, neutral: 0.0 },
    FaceShape { name: "lip_upper_down", region: FaceRegion::Lip, neutral: 0.0 },
    FaceShape { name: "lip_lower_down", region: FaceRegion::Lip, neutral: 0.0 },
    FaceShape { name: "lip_lower_up", region: FaceRegion::Lip, neutral: 0.0 },
    FaceShape { name: "lip_corner_pull_L", region: FaceRegion::Lip, neutral: 0.0 },
    FaceShape { name: "lip_corner_pull_R", region: FaceRegion::Lip, neutral: 0.0 },
    // Tongue (6)
    FaceShape { name: "tongue_forward", region: FaceRegion::Tongue, neutral: 0.0 },
    FaceShape { name: "tongue_back", region: FaceRegion::Tongue, neutral: 0.0 },
    FaceShape { name: "tongue_left", region: FaceRegion::Tongue, neutral: 0.0 },
    FaceShape { name: "tongue_right", region: FaceRegion::Tongue, neutral: 0.0 },
    FaceShape { name: "tongue_roll", region: FaceRegion::Tongue, neutral: 0.0 },
    FaceShape { name: "tongue_tip_up", region: FaceRegion::Tongue, neutral: 0.0 },
    // Nose (6)
    FaceShape { name: "nose_sneer_L", region: FaceRegion::Nose, neutral: 0.0 },
    FaceShape { name: "nose_sneer_R", region: FaceRegion::Nose, neutral: 0.0 },
    FaceShape { name: "nose_wrinkle", region: FaceRegion::Nose, neutral: 0.0 },
    FaceShape { name: "nose_flare_L", region: FaceRegion::Nose, neutral: 0.0 },
    FaceShape { name: "nose_flare_R", region: FaceRegion::Nose, neutral: 0.0 },
    FaceShape { name: "nose_down", region: FaceRegion::Nose, neutral: 0.0 },
    // Ear (6)
    FaceShape { name: "ear_up_L", region: FaceRegion::Ear, neutral: 0.0 },
    FaceShape { name: "ear_up_R", region: FaceRegion::Ear, neutral: 0.0 },
    FaceShape { name: "ear_back_L", region: FaceRegion::Ear, neutral: 0.0 },
    FaceShape { name: "ear_back_R", region: FaceRegion::Ear, neutral: 0.0 },
    FaceShape { name: "ear_out_L", region: FaceRegion::Ear, neutral: 0.0 },
    FaceShape { name: "ear_out_R", region: FaceRegion::Ear, neutral: 0.0 },
];

pub fn face_shape_index(name: &str) -> u8 {
    for (index, shape) in K_FACE_SHAPES.iter().enumerate() {
        if shape.name == name {
            return index as u8;
        }
    }
    K_INVALID_FACE_SHAPE
}

pub fn find_face_shape(name: &str) -> Option<&'static FaceShape> {
    let index = face_shape_index(name);
    if index == K_INVALID_FACE_SHAPE {
        None
    } else {
        K_FACE_SHAPES.get(index as usize)
    }
}

pub fn find_face_shape_by_index(index: u8) -> Option<&'static FaceShape> {
    K_FACE_SHAPES.get(index as usize)
}

pub fn face_region_name(region: FaceRegion) -> &'static str {
    match region {
        FaceRegion::Brow => "brow",
        FaceRegion::Eyelid => "eyelid",
        FaceRegion::Cheek => "cheek",
        FaceRegion::Jaw => "jaw",
        FaceRegion::Lip => "lip",
        FaceRegion::Tongue => "tongue",
        FaceRegion::Nose => "nose",
        FaceRegion::Ear => "ear",
    }
}

pub fn face_region_color(region: FaceRegion) -> Vec3 {
    match region {
        FaceRegion::Brow => Vec3::new(0.92, 0.62, 0.35),
        FaceRegion::Eyelid => Vec3::new(0.45, 0.72, 0.95),
        FaceRegion::Cheek => Vec3::new(0.95, 0.48, 0.55),
        FaceRegion::Jaw => Vec3::new(0.55, 0.85, 0.50),
        FaceRegion::Lip => Vec3::new(0.95, 0.45, 0.75),
        FaceRegion::Tongue => Vec3::new(0.85, 0.35, 0.40),
        FaceRegion::Nose => Vec3::new(0.85, 0.78, 0.35),
        FaceRegion::Ear => Vec3::new(0.55, 0.55, 0.90),
    }
}

/// Dense per-shape weight vector in registry order. This is the
/// CPU-side contract the demo's slider panel and the morph resolver use.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FaceWeights {
    pub values: [f32; K_FACE_SHAPE_COUNT],
}
impl Default for FaceWeights {
    fn default() -> Self {
        Self {
            values: [0.0; K_FACE_SHAPE_COUNT],
        }
    }
}
impl FaceWeights {
    pub fn get(&self, name: &str) -> f32 {
        let index = face_shape_index(name);
        if index == K_INVALID_FACE_SHAPE {
            0.0
        } else {
            self.values[index as usize]
        }
    }
    pub fn set(&mut self, name: &str, weight: f32) {
        let index = face_shape_index(name);
        if index != K_INVALID_FACE_SHAPE {
            self.values[index as usize] = if weight.is_finite() {
                weight.clamp(0.0, 1.0)
            } else {
                0.0
            };
        }
    }
    pub fn add(&mut self, name: &str, weight: f32) {
        let index = face_shape_index(name);
        if index != K_INVALID_FACE_SHAPE {
            let clean = if weight.is_finite() { weight } else { 0.0 };
            let slot = &mut self.values[index as usize];
            *slot = (*slot + clean).clamp(0.0, 1.0);
        }
    }
    pub fn clear(&mut self) {
        self.values = [0.0; K_FACE_SHAPE_COUNT];
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FaceKey {
    pub shape: u8,
    pub weight: f32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FaceExpression {
    pub name: &'static str,
    pub keys: &'static [FaceKey],
    pub region: FaceRegion,
}

const SMILE_KEYS: [FaceKey; 7] = [
    FaceKey { shape: 28, weight: 0.85 },
    FaceKey { shape: 29, weight: 0.85 },
    FaceKey { shape: 16, weight: 0.45 },
    FaceKey { shape: 17, weight: 0.45 },
    FaceKey { shape: 8, weight: 0.35 },
    FaceKey { shape: 9, weight: 0.35 },
    FaceKey { shape: 24, weight: 0.15 },
];
const ANGRY_KEYS: [FaceKey; 8] = [
    FaceKey { shape: 4, weight: 0.85 },
    FaceKey { shape: 5, weight: 0.85 },
    FaceKey { shape: 10, weight: 0.55 },
    FaceKey { shape: 11, weight: 0.55 },
    FaceKey { shape: 23, weight: 0.55 },
    FaceKey { shape: 36, weight: 0.35 },
    FaceKey { shape: 37, weight: 0.35 },
    FaceKey { shape: 27, weight: 0.25 },
];
const SAD_KEYS: [FaceKey; 8] = [
    FaceKey { shape: 0, weight: 0.85 },
    FaceKey { shape: 1, weight: 0.85 },
    FaceKey { shape: 2, weight: 0.20 },
    FaceKey { shape: 3, weight: 0.20 },
    FaceKey { shape: 26, weight: 0.35 },
    FaceKey { shape: 18, weight: 0.10 },
    FaceKey { shape: 8, weight: 0.25 },
    FaceKey { shape: 9, weight: 0.25 },
];
const SURPRISE_KEYS: [FaceKey; 9] = [
    FaceKey { shape: 0, weight: 0.80 },
    FaceKey { shape: 1, weight: 0.80 },
    FaceKey { shape: 2, weight: 0.80 },
    FaceKey { shape: 3, weight: 0.80 },
    FaceKey { shape: 18, weight: 0.70 },
    FaceKey { shape: 24, weight: 0.40 },
    FaceKey { shape: 26, weight: 0.55 },
    FaceKey { shape: 39, weight: 0.25 },
    FaceKey { shape: 40, weight: 0.25 },
];
const DISGUST_KEYS: [FaceKey; 7] = [
    FaceKey { shape: 36, weight: 0.90 },
    FaceKey { shape: 37, weight: 0.70 },
    FaceKey { shape: 38, weight: 0.60 },
    FaceKey { shape: 4, weight: 0.45 },
    FaceKey { shape: 5, weight: 0.45 },
    FaceKey { shape: 24, weight: 0.50 },
    FaceKey { shape: 18, weight: 0.10 },
];
const JOY_KEYS: [FaceKey; 8] = [
    FaceKey { shape: 28, weight: 0.90 },
    FaceKey { shape: 29, weight: 0.90 },
    FaceKey { shape: 16, weight: 0.55 },
    FaceKey { shape: 17, weight: 0.55 },
    FaceKey { shape: 10, weight: 0.35 },
    FaceKey { shape: 11, weight: 0.35 },
    FaceKey { shape: 12, weight: 0.20 },
    FaceKey { shape: 13, weight: 0.20 },
];
const FOCUS_KEYS: [FaceKey; 7] = [
    FaceKey { shape: 4, weight: 0.40 },
    FaceKey { shape: 5, weight: 0.40 },
    FaceKey { shape: 10, weight: 0.40 },
    FaceKey { shape: 11, weight: 0.40 },
    FaceKey { shape: 23, weight: 0.30 },
    FaceKey { shape: 27, weight: 0.20 },
    FaceKey { shape: 25, weight: 0.20 },
];
const WINK_KEYS: [FaceKey; 4] = [
    FaceKey { shape: 6, weight: 1.00 },
    FaceKey { shape: 8, weight: 0.65 },
    FaceKey { shape: 29, weight: 0.35 },
    FaceKey { shape: 17, weight: 0.20 },
];
const KISS_KEYS: [FaceKey; 5] = [
    FaceKey { shape: 25, weight: 0.65 },
    FaceKey { shape: 27, weight: 0.65 },
    FaceKey { shape: 28, weight: 0.25 },
    FaceKey { shape: 29, weight: 0.25 },
    FaceKey { shape: 18, weight: 0.08 },
];
const SMIRK_KEYS: [FaceKey; 4] = [
    FaceKey { shape: 28, weight: 0.70 },
    FaceKey { shape: 16, weight: 0.30 },
    FaceKey { shape: 10, weight: 0.18 },
    FaceKey { shape: 2, weight: 0.12 },
];

/// Expression presets. Keys are additive inside a preset and clamped
/// once. `neutral` is empty; the others layer on top of it.
pub const K_FACE_EXPRESSIONS: [FaceExpression; 11] = [
    FaceExpression { name: "neutral", keys: &[], region: FaceRegion::Brow },
    FaceExpression { name: "smile", keys: &SMILE_KEYS, region: FaceRegion::Lip },
    FaceExpression { name: "angry", keys: &ANGRY_KEYS, region: FaceRegion::Brow },
    FaceExpression { name: "sad", keys: &SAD_KEYS, region: FaceRegion::Brow },
    FaceExpression { name: "surprise", keys: &SURPRISE_KEYS, region: FaceRegion::Eyelid },
    FaceExpression { name: "disgust", keys: &DISGUST_KEYS, region: FaceRegion::Nose },
    FaceExpression { name: "joy", keys: &JOY_KEYS, region: FaceRegion::Cheek },
    FaceExpression { name: "focus", keys: &FOCUS_KEYS, region: FaceRegion::Brow },
    FaceExpression { name: "wink", keys: &WINK_KEYS, region: FaceRegion::Eyelid },
    FaceExpression { name: "kiss", keys: &KISS_KEYS, region: FaceRegion::Lip },
    FaceExpression { name: "smirk", keys: &SMIRK_KEYS, region: FaceRegion::Lip },
];

pub fn find_face_expression(name: &str) -> Option<&'static FaceExpression> {
    K_FACE_EXPRESSIONS.iter().find(|expression| expression.name == name)
}

pub fn face_expression_default() -> &'static FaceExpression {
    &K_FACE_EXPRESSIONS[0]
}

/// Adds a preset to `out` (clamped) without clearing it first.
pub fn apply_face_expression(expression: &FaceExpression, out: &mut FaceWeights) {
    for key in expression.keys {
        if (key.shape as usize) < K_FACE_SHAPE_COUNT {
            let slot = &mut out.values[key.shape as usize];
            *slot = (*slot + key.weight).clamp(0.0, 1.0);
        }
    }
}

// ---------------------------------------------------------------------------
// Procedural layers
// ---------------------------------------------------------------------------

/// Deterministic hash -> [0, 1). Used by blink intervals and saccade
/// targets; the same (seed, counter) always yields the same value on
/// every platform.
pub fn face_hash01(seed: u32, counter: u32) -> f32 {
    // SplitMix32 finalizer. The constants are the standard avalanche mix,
    // not an engine-specific table; the exact sequence is part of the
    // facial rig's determinism contract and is tested.
    let mut value = seed.wrapping_add(counter.wrapping_mul(0x9E37_79B9));
    value ^= value >> 16;
    value = value.wrapping_mul(0x7FEB_352D);
    value ^= value >> 15;
    value = value.wrapping_mul(0x846C_A68B);
    value ^= value >> 16;
    ((value & 0x00FF_FFFF) as f32) * (1.0 / 16_777_216.0)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BlinkParams {
    pub base_interval: f32,
    pub interval_jitter: f32,
    pub close_time: f32,
    pub hold_time: f32,
    pub open_time: f32,
    pub double_chance: f32,
    pub double_gap: f32,
    pub left_gain: f32,
    pub right_gain: f32,
    pub right_delay: f32,
}
impl Default for BlinkParams {
    fn default() -> Self {
        Self {
            base_interval: 3.60,
            interval_jitter: 1.40,
            close_time: 0.055,
            hold_time: 0.025,
            open_time: 0.120,
            double_chance: 0.18,
            double_gap: 0.22,
            left_gain: 1.00,
            right_gain: 0.96,
            right_delay: 0.018,
        }
    }
}

fn saturate(value: f32) -> f32 {
    value.clamp(0.0, 1.0)
}

fn smoothstep01(value: f32) -> f32 {
    let t = saturate(value);
    t * t * (3.0 - 2.0 * t)
}

fn wrap_time(time: f64, duration: f64) -> f32 {
    if duration <= 0.0 {
        return 0.0;
    }
    let mut wrapped = time % duration;
    if wrapped < 0.0 {
        wrapped += duration;
    }
    wrapped as f32
}

// A single blink pulse with a short hold. Returns 0 outside the pulse window.
fn blink_pulse(local_time: f32, params: &BlinkParams) -> f32 {
    if local_time < 0.0 {
        return 0.0;
    }
    let close_end = params.close_time;
    if local_time < close_end {
        return smoothstep01(local_time / params.close_time.max(1.0e-4));
    }
    let hold_end = close_end + params.hold_time;
    if local_time < hold_end {
        return 1.0;
    }
    let open_end = hold_end + params.open_time;
    if local_time < open_end {
        return 1.0 - smoothstep01((local_time - hold_end) / params.open_time.max(1.0e-4));
    }
    0.0
}

/// Blink column for one eye in [0, 1]. `side` selects the left (0) or
/// right (1) eye. The function recomputes from time every call; it is
/// never stateful.
pub fn blink_weight(time: f64, params: &BlinkParams, seed: u32, side: u32) -> f32 {
    let delay = if side == 0 {
        0.0
    } else {
        params.right_delay.max(0.0)
    };
    let mut local_time = time + f64::from(delay);
    if local_time < 0.0 {
        local_time = 0.0;
    }

    // Eight blinking slots make the interval jitter deterministic
    // without storing state. The slot durations sum to one loop period.
    const SLOTS: usize = 8;
    let mut intervals = [0.0f32; SLOTS];
    let mut period = 0.0f32;
    for (slot, interval) in intervals.iter_mut().enumerate() {
        *interval = (params.base_interval
            + params.interval_jitter * (face_hash01(seed, slot as u32) * 2.0 - 1.0))
            .max(0.35);
        period += *interval;
    }
    let loop_time = wrap_time(local_time, f64::from(period));

    let mut cursor = 0.0f32;
    for (slot, &interval) in intervals.iter().enumerate() {
        if loop_time < cursor + interval {
            let local = loop_time - cursor;
            let mut weight = blink_pulse(local, params);
            let first_duration = params.close_time + params.hold_time + params.open_time;
            if face_hash01(seed, 101 + slot as u32) < params.double_chance {
                let second = local - (first_duration + params.double_gap);
                weight = weight.max(blink_pulse(second, params));
            }
            let gain = if side == 0 {
                params.left_gain
            } else {
                params.right_gain
            };
            return saturate(weight * gain);
        }
        cursor += interval;
    }
    0.0
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SaccadeParams {
    pub interval: f32,
    pub transition: f32,
    pub yaw_amplitude: f32,
    pub pitch_amplitude: f32,
}
impl Default for SaccadeParams {
    fn default() -> Self {
        Self {
            interval: 0.52,
            transition: 0.055,
            yaw_amplitude: 0.16,
            pitch_amplitude: 0.10,
        }
    }
}

/// Deterministic gaze in radians (yaw, pitch). Targets are hashed per
/// interval and eased across `transition` seconds.
pub fn saccade_gaze(time: f64, params: &SaccadeParams, seed: u32) -> Vec2 {
    let interval = params.interval.max(0.05);
    if time <= 0.0 {
        return Vec2::new(0.0, 0.0);
    }
    let step = (time / f64::from(interval)) as u32;
    let local = (time - f64::from(step) * f64::from(interval)) as f32;
    let ease = smoothstep01(local / params.transition.max(1.0e-4));

    let target = |index: u32| {
        let yaw = (face_hash01(seed, index * 2 + 1) * 2.0 - 1.0) * params.yaw_amplitude;
        let pitch = (face_hash01(seed, index * 2 + 2) * 2.0 - 1.0) * params.pitch_amplitude;
        Vec2::new(yaw, pitch)
    };
    let previous = target(if step == 0 { 0 } else { step - 1 });
    let next = target(step + 1);
    Vec2::new(
        previous.x + (next.x - previous.x) * ease,
        previous.y + (next.y - previous.y) * ease,
    )
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BreathParams {
    pub period: f32,
    pub nose_gain: f32,
    pub cheek_gain: f32,
    pub jaw_gain: f32,
}
impl Default for BreathParams {
    fn default() -> Self {
        Self {
            period: 4.2,
            nose_gain: 0.10,
            cheek_gain: 0.06,
            jaw_gain: 0.03,
        }
    }
}

pub fn breath_phase(time: f64, params: &BreathParams) -> f32 {
    let period = params.period.max(0.1);
    0.5 - 0.5 * (2.0 * std::f32::consts::PI * (time as f32) / period).cos()
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Phoneme {
    Silence = 0,
    A,
    E,
    I,
    O,
    U,
    M,
    F,
    L,
    W,
    N,
    R,
    T,
    H,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PhonemeEvent {
    pub start: f32,
    pub duration: f32,
    pub phoneme: Phoneme,
}
impl Default for PhonemeEvent {
    fn default() -> Self {
        Self {
            start: 0.0,
            duration: 0.08,
            phoneme: Phoneme::Silence,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct LipFlapTrack {
    pub events: Vec<PhonemeEvent>,
    pub duration: f32,
    pub looping: bool,
}

// Four slots per phoneme (jaw / lip upper / lip lower / tongue or cheek).
fn phoneme_shape(phoneme: Phoneme, slot: u32) -> u8 {
    use Phoneme::*;
    match phoneme {
        A => match slot {
            0 => 18,
            1 => 26,
            2 => 24,
            _ => K_INVALID_FACE_SHAPE,
        },
        E => match slot {
            0 => 18,
            1 => 28,
            2 => 24,
            _ => K_INVALID_FACE_SHAPE,
        },
        I => match slot {
            0 => 18,
            1 => 29,
            2 => 24,
            _ => K_INVALID_FACE_SHAPE,
        },
        O | U | F => match slot {
            0 => 18,
            1 => 25,
            2 => 27,
            _ => K_INVALID_FACE_SHAPE,
        },
        M | W => match slot {
            1 => 25,
            2 => 27,
            _ => K_INVALID_FACE_SHAPE,
        },
        L => match slot {
            0 => 18,
            1 => 35,
            2 => 26,
            _ => K_INVALID_FACE_SHAPE,
        },
        N | T => match slot {
            0 => 18,
            1 => 25,
            2 => 27,
            _ => 35,
        },
        R => match slot {
            0 => 18,
            1 => 28,
            2 => 29,
            _ => 34,
        },
        H => match slot {
            0 => 18,
            1 => 26,
            2 => 24,
            _ => 31,
        },
        Silence => K_INVALID_FACE_SHAPE,
    }
}

fn phoneme_gain(phoneme: Phoneme, slot: u32) -> f32 {
    use Phoneme::*;
    match phoneme {
        A => match slot {
            0 => 0.50,
            1 => 0.42,
            2 => 0.18,
            _ => 0.0,
        },
        E => match slot {
            0 => 0.26,
            1 => 0.30,
            2 => 0.14,
            _ => 0.0,
        },
        I => match slot {
            0 => 0.14,
            1 => 0.34,
            2 => 0.12,
            _ => 0.0,
        },
        O => match slot {
            0 => 0.40,
            1 => 0.38,
            2 => 0.36,
            _ => 0.0,
        },
        U => match slot {
            0 => 0.20,
            1 => 0.46,
            2 => 0.44,
            _ => 0.0,
        },
        M => match slot {
            1 | 2 => 0.62,
            _ => 0.0,
        },
        F => match slot {
            0 => 0.06,
            1 => 0.28,
            2 => 0.28,
            _ => 0.0,
        },
        L => match slot {
            0 => 0.20,
            1 => 0.48,
            2 => 0.22,
            _ => 0.0,
        },
        W => match slot {
            1 | 2 => 0.44,
            _ => 0.0,
        },
        N => match slot {
            0 | 1 | 2 => 0.10,
            _ => 0.34,
        },
        R => match slot {
            0 | 1 | 2 => 0.16,
            _ => 0.30,
        },
        T => match slot {
            0 => 0.08,
            1 | 2 => 0.12,
            _ => 0.46,
        },
        H => match slot {
            0 => 0.24,
            1 => 0.10,
            2 => 0.08,
            _ => 0.12,
        },
        Silence => 0.0,
    }
}

/// A tiny deterministic phoneme track used by the demo and tests. The
/// words are placeholders; only the timing and viseme sequence matter.
pub fn make_demo_lip_flap_track() -> LipFlapTrack {
    let sequence = [
        Phoneme::E,
        Phoneme::L,
        Phoneme::N,
        Phoneme::A,
        Phoneme::R,
        Phoneme::U,
        Phoneme::M,
        Phoneme::E,
        Phoneme::T,
        Phoneme::A,
        Phoneme::H,
        Phoneme::U,
    ];
    let durations = [0.10f32, 0.08, 0.08, 0.12, 0.08, 0.10, 0.12, 0.08, 0.07, 0.12, 0.08, 0.10];
    let mut track = LipFlapTrack {
        events: Vec::with_capacity(sequence.len()),
        duration: 0.0,
        looping: true,
    };
    let mut cursor = 0.04f32;
    for (index, &phoneme) in sequence.iter().enumerate() {
        let gap = if index == 0 { 0.0 } else { 0.035 };
        cursor += gap;
        track.events.push(PhonemeEvent {
            start: cursor,
            duration: durations[index],
            phoneme,
        });
        cursor += durations[index];
    }
    track.duration = cursor + 0.12;
    track
}

/// Samples a viseme track into `out` (adds weights, clamped 0..1).
/// Events cross-fade over 35 ms so a fast track does not click.
pub fn sample_lip_flap(track: &LipFlapTrack, time: f64, out: &mut FaceWeights, gain: f32) {
    if track.events.is_empty() || track.duration <= 0.0 {
        return;
    }
    // A non-looping track is a one-shot: sample at the real elapsed
    // time (clamped inside the clip).
    let local = if track.looping {
        wrap_time(time, f64::from(track.duration))
    } else {
        (time as f32).clamp(0.0, track.duration)
    };
    let fade = 0.035f32;
    for event in &track.events {
        let end = event.start + event.duration.max(0.0);
        let mut amount = 0.0f32;
        if local >= event.start && local <= end {
            let fade_in = smoothstep01((local - event.start) / fade.max(1.0e-4));
            let fade_out = smoothstep01((end - local) / fade.max(1.0e-4));
            amount = fade_in.min(fade_out);
        } else if !track.looping && local > end {
            continue;
        }
        if amount <= 0.0 {
            continue;
        }
        for slot in 0..4 {
            let shape = phoneme_shape(event.phoneme, slot);
            if shape != K_INVALID_FACE_SHAPE {
                let weight = phoneme_gain(event.phoneme, slot) * amount * gain;
                let value = &mut out.values[shape as usize];
                *value = (*value + weight).clamp(0.0, 1.0);
            }
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ProceduralFaceParams {
    pub blink: BlinkParams,
    pub saccade: SaccadeParams,
    pub breath: BreathParams,
    pub lip_gain: f32,
}
impl Default for ProceduralFaceParams {
    fn default() -> Self {
        Self {
            blink: BlinkParams::default(),
            saccade: SaccadeParams::default(),
            breath: BreathParams::default(),
            lip_gain: 0.85,
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct ProceduralFaceState {
    pub left_blink: f32,
    pub right_blink: f32,
    pub gaze: Vec2,
    pub breath: f32,
    pub lip: FaceWeights,
}

pub fn evaluate_procedural_face(
    time: f64,
    params: &ProceduralFaceParams,
    seed: u32,
    lip_track: Option<&LipFlapTrack>,
) -> ProceduralFaceState {
    let mut state = ProceduralFaceState {
        left_blink: blink_weight(time, &params.blink, seed, 0),
        right_blink: blink_weight(time, &params.blink, seed, 1),
        gaze: saccade_gaze(time, &params.saccade, seed),
        breath: breath_phase(time, &params.breath),
        lip: FaceWeights::default(),
    };
    if let Some(track) = lip_track {
        sample_lip_flap(track, time, &mut state.lip, params.lip_gain);
    }
    state
}

/// Adds the procedural layers to `out`: blink/breath are additive,
/// lip-flap is additive but limited to lip/tongue/jaw shapes. Call
/// after the base preset.
pub fn apply_procedural_face(
    state: &ProceduralFaceState,
    params: &ProceduralFaceParams,
    out: &mut FaceWeights,
) {
    fn add(out: &mut FaceWeights, shape: u8, weight: f32) {
        if (shape as usize) < K_FACE_SHAPE_COUNT {
            let slot = &mut out.values[shape as usize];
            *slot = (*slot + weight).clamp(0.0, 1.0);
        }
    }

    // Blink is split between the upper lid (primary) and the lower lid
    // (a smaller counter-motion) so a closed eye reads as a lid meeting,
    // not a shrinking eyeball.
    add(out, face_shape_index("eyelid_upper_close_L"), state.left_blink);
    add(out, face_shape_index("eyelid_lower_up_L"), state.left_blink * 0.55);
    add(out, face_shape_index("eyelid_upper_close_R"), state.right_blink);
    add(out, face_shape_index("eyelid_lower_up_R"), state.right_blink * 0.55);

    add(out, face_shape_index("nose_flare_L"), state.breath * params.breath.nose_gain);
    add(out, face_shape_index("nose_flare_R"), state.breath * params.breath.nose_gain);
    add(out, face_shape_index("cheek_raise_L"), state.breath * params.breath.cheek_gain);
    add(out, face_shape_index("cheek_raise_R"), state.breath * params.breath.cheek_gain);
    add(out, face_shape_index("jaw_open"), state.breath * params.breath.jaw_gain);

    for (index, &weight) in state.lip.values.iter().enumerate() {
        add(out, index as u8, weight);
    }
}

// ---------------------------------------------------------------------------
// Rig
// ---------------------------------------------------------------------------

/// Evaluates one frame from immutable inputs. Order is fixed so results
/// are deterministic:
/// 1. expression preset (additive keys, clamped)
/// 2. procedural blink / breath / lip-flap (additive)
/// 3. user overrides (replace that shape's weight)
/// 4. final clamp to [0, 1]
pub struct FaceRigInput<'a> {
    pub expression: Option<&'a FaceExpression>,
    pub overrides: &'a [f32],
    /// 0 = no override for that shape; 1 = replace with `overrides[i]`.
    pub override_mask: &'a [u8],
    pub time: f64,
    pub seed: u32,
    pub procedural: Option<&'a ProceduralFaceParams>,
    pub lip_track: Option<&'a LipFlapTrack>,
}
impl Default for FaceRigInput<'_> {
    fn default() -> Self {
        Self {
            expression: None,
            overrides: &[],
            override_mask: &[],
            time: 0.0,
            seed: 0,
            procedural: None,
            lip_track: None,
        }
    }
}

pub fn evaluate_face_rig(input: &FaceRigInput, out: &mut FaceWeights) {
    out.clear();
    let expression: &FaceExpression = match input.expression {
        Some(expression) => expression,
        None => face_expression_default(),
    };
    apply_face_expression(expression, out);

    let default_params = ProceduralFaceParams::default();
    let params = input.procedural.unwrap_or(&default_params);
    let state = evaluate_procedural_face(input.time, params, input.seed, input.lip_track);
    apply_procedural_face(&state, params, out);

    for index in 0..K_FACE_SHAPE_COUNT {
        if index < input.override_mask.len()
            && input.override_mask[index] != 0
            && index < input.overrides.len()
            && input.overrides[index].is_finite()
        {
            out.values[index] = input.overrides[index].clamp(0.0, 1.0);
        }
    }
    for value in out.values.iter_mut() {
        *value = if value.is_finite() {
            value.clamp(0.0, 1.0)
        } else {
            0.0
        };
    }
}

/// Stateful convenience wrapper over [`evaluate_face_rig`]: holds the
/// selected expression, per-shape overrides, procedural parameters and
/// the last evaluated weights/state.
pub struct FaceRig {
    expression: FaceExpression,
    overrides: [f32; K_FACE_SHAPE_COUNT],
    override_mask: [u8; K_FACE_SHAPE_COUNT],
    params: ProceduralFaceParams,
    lip_track: Option<LipFlapTrack>,
    time: f64,
    seed: u32,
    weights: FaceWeights,
    state: ProceduralFaceState,
}
impl Default for FaceRig {
    fn default() -> Self {
        Self {
            expression: *face_expression_default(),
            overrides: [0.0; K_FACE_SHAPE_COUNT],
            override_mask: [0; K_FACE_SHAPE_COUNT],
            params: ProceduralFaceParams::default(),
            lip_track: None,
            time: 0.0,
            seed: 0,
            weights: FaceWeights::default(),
            state: ProceduralFaceState::default(),
        }
    }
}

impl FaceRig {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn set_expression(&mut self, expression: &FaceExpression) {
        self.expression = *expression;
    }
    pub fn set_expression_by_name(&mut self, name: &str) -> bool {
        match find_face_expression(name) {
            Some(expression) => {
                self.expression = *expression;
                true
            }
            None => false,
        }
    }
    pub fn expression(&self) -> &FaceExpression {
        &self.expression
    }

    pub fn set_override(&mut self, shape: u8, weight: f32) {
        if (shape as usize) >= K_FACE_SHAPE_COUNT {
            return;
        }
        self.overrides[shape as usize] = if weight.is_finite() {
            weight.clamp(0.0, 1.0)
        } else {
            0.0
        };
        self.override_mask[shape as usize] = 1;
    }
    pub fn set_override_by_name(&mut self, shape: &str, weight: f32) {
        let index = face_shape_index(shape);
        if index != K_INVALID_FACE_SHAPE {
            self.set_override(index, weight);
        }
    }
    pub fn clear_override(&mut self, shape: &str) {
        let index = face_shape_index(shape);
        if index != K_INVALID_FACE_SHAPE {
            self.override_mask[index as usize] = 0;
        }
    }
    pub fn clear_overrides(&mut self) {
        self.override_mask = [0; K_FACE_SHAPE_COUNT];
        self.overrides = [0.0; K_FACE_SHAPE_COUNT];
    }
    pub fn has_override(&self, shape: u8) -> bool {
        (shape as usize) < K_FACE_SHAPE_COUNT && self.override_mask[shape as usize] != 0
    }

    pub fn set_time(&mut self, time: f64) {
        self.time = time;
    }
    pub fn set_seed(&mut self, seed: u32) {
        self.seed = seed;
    }
    pub fn set_lip_track(&mut self, track: Option<&LipFlapTrack>) {
        self.lip_track = track.cloned();
    }
    pub fn set_procedural_params(&mut self, params: ProceduralFaceParams) {
        self.params = params;
    }

    pub fn evaluate(&mut self) {
        let input = FaceRigInput {
            expression: Some(&self.expression),
            overrides: &self.overrides,
            override_mask: &self.override_mask,
            time: self.time,
            seed: self.seed,
            procedural: Some(&self.params),
            lip_track: self.lip_track.as_ref(),
        };
        evaluate_face_rig(&input, &mut self.weights);
        self.state =
            evaluate_procedural_face(self.time, &self.params, self.seed, self.lip_track.as_ref());
    }
    pub fn weights(&self) -> &FaceWeights {
        &self.weights
    }
    pub fn state(&self) -> &ProceduralFaceState {
        &self.state
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn registry_shape_lookup() {
        assert_eq!(K_FACE_SHAPES.len(), 48);
        assert_eq!(face_shape_index("jaw_open"), 18);
        assert_eq!(face_shape_index("tongue_tip_up"), 35);
        assert_eq!(face_shape_index("no_such_shape"), K_INVALID_FACE_SHAPE);
        assert_eq!(find_face_shape("ear_out_R").unwrap().region, FaceRegion::Ear);
        assert!(find_face_shape_by_index(48).is_none());
        assert_eq!(face_region_name(FaceRegion::Lip), "lip");
    }

    #[test]
    fn weights_get_set_add_clamp() {
        let mut weights = FaceWeights::default();
        weights.set("jaw_open", 0.5);
        assert!((weights.get("jaw_open") - 0.5).abs() < 1e-6);
        weights.add("jaw_open", 0.8);
        assert_eq!(weights.get("jaw_open"), 1.0);
        weights.set("jaw_open", f32::NAN);
        assert_eq!(weights.get("jaw_open"), 0.0);
        assert_eq!(weights.get("missing"), 0.0);
    }

    #[test]
    fn presets_apply_additively() {
        let smile = find_face_expression("smile").expect("smile preset");
        assert_eq!(smile.name, "smile");
        let mut weights = FaceWeights::default();
        apply_face_expression(smile, &mut weights);
        assert!((weights.get("lip_corner_pull_L") - 0.85).abs() < 1e-6);
        assert!((weights.get("cheek_raise_R") - 0.45).abs() < 1e-6);
        assert_eq!(face_expression_default().name, "neutral");
        assert!(find_face_expression("nope").is_none());
    }

    #[test]
    fn hash_is_deterministic_in_unit_range() {
        assert_eq!(face_hash01(42, 7), face_hash01(42, 7));
        for counter in 0..100 {
            let value = face_hash01(123, counter);
            assert!((0.0..1.0).contains(&value), "value={value}");
        }
    }

    #[test]
    fn blink_pulse_and_gaze_are_bounded() {
        let params = BlinkParams::default();
        for step in 0..2000 {
            let time = step as f64 * 0.01;
            let left = blink_weight(time, &params, 7, 0);
            assert!((0.0..=1.0).contains(&left), "left={left} at {time}");
        }
        let gaze = saccade_gaze(1.25, &SaccadeParams::default(), 3);
        assert!(gaze.x.abs() <= 0.16 + 1e-6);
        assert!(gaze.y.abs() <= 0.10 + 1e-6);
        let breath = breath_phase(1.05, &BreathParams::default());
        assert!((0.0..=1.0).contains(&breath));
    }

    #[test]
    fn lip_flap_sampling_writes_visemes() {
        let track = make_demo_lip_flap_track();
        assert!(!track.events.is_empty());
        let mut weights = FaceWeights::default();
        sample_lip_flap(&track, 0.09, &mut weights, 1.0);
        let total: f32 = weights.values.iter().sum();
        assert!(total > 0.0, "expected some viseme weight, got {total}");
    }

    #[test]
    fn rig_evaluate_applies_preset_procedural_and_override() {
        let mut rig = FaceRig::new();
        assert!(rig.set_expression_by_name("smile"));
        assert!(!rig.set_expression_by_name("nope"));
        rig.set_time(0.0);
        rig.set_override_by_name("jaw_open", 0.7);
        assert!(rig.has_override(face_shape_index("jaw_open")));
        rig.evaluate();
        let weights = rig.weights();
        assert!((weights.get("lip_corner_pull_L") - 0.85).abs() < 1e-4);
        assert!((weights.get("jaw_open") - 0.7).abs() < 1e-4);
        rig.clear_overrides();
        assert!(!rig.has_override(face_shape_index("jaw_open")));
    }
}
