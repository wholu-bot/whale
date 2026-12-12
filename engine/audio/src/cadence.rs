//! Cadence cue assets + variation picker, ported from `Cadence.h/.cpp`.
//! Variations reference mixer clips by id (the C++ holds `AudioClip*`);
//! a variation is playable when its clip id is non-zero and weight > 0.

use crate::types::{AudioAttenuationCurve, AudioAttenuationCurveData, AudioBus};

pub type SoundParamId = u32;
pub const K_INVALID_SOUND_PARAM: SoundParamId = 0;
pub const K_MAX_CADENCE_LAYERS: usize = 16;
pub const K_MAX_CADENCE_PARAMETERS: usize = 32;
pub const K_MAX_CADENCE_BINDINGS: usize = 8;
pub const K_INVALID_VARIATION: usize = usize::MAX;

pub fn sound_parameter_id(name: &str) -> SoundParamId {
    if name.is_empty() {
        return K_INVALID_SOUND_PARAM;
    }
    let mut hash: u32 = 2166136261;
    for b in name.bytes() {
        hash ^= u32::from(b);
        hash = hash.wrapping_mul(16777619);
    }
    if hash == 0 { 1 } else { hash }
}

#[derive(Clone, Debug)]
pub struct SoundParameter {
    pub id: SoundParamId,
    pub name: String,
    pub default_value: f32,
    pub min_value: f32,
    pub max_value: f32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SoundParameterTarget {
    GainDb = 0,
    Pitch,
    StartOffset,
    LowPassHz,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SoundParameterBinding {
    pub parameter: SoundParamId,
    pub target: SoundParameterTarget,
    pub input_min: f32,
    pub input_max: f32,
    pub output_min: f32,
    pub output_max: f32,
    pub attack_seconds: f32,
    pub release_seconds: f32,
}
impl Default for SoundParameterBinding {
    fn default() -> Self {
        Self {
            parameter: K_INVALID_SOUND_PARAM,
            target: SoundParameterTarget::GainDb,
            input_min: 0.0,
            input_max: 1.0,
            output_min: 0.0,
            output_max: 1.0,
            attack_seconds: 0.05,
            release_seconds: 0.10,
        }
    }
}
fn finite_or(v: f32, fallback: f32) -> f32 {
    if v.is_finite() { v } else { fallback }
}
impl SoundParameterBinding {
    pub fn map(&self, value: f32) -> f32 {
        let safe_min = finite_or(self.input_min, 0.0);
        let safe_max = finite_or(self.input_max, 1.0);
        let safe_out_min = finite_or(self.output_min, 0.0);
        let safe_out_max = finite_or(self.output_max, safe_out_min);
        let value = if value.is_finite() { value } else { safe_min };
        let normalized = if safe_max > safe_min {
            ((value - safe_min) / (safe_max - safe_min)).clamp(0.0, 1.0)
        } else if value >= safe_max {
            1.0
        } else {
            0.0
        };
        safe_out_min + (safe_out_max - safe_out_min) * normalized
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum SoundContainerMode {
    #[default]
    Single = 0,
    Random,
    RandomNoRepeat,
    Sequence,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SoundVariation {
    pub clip_id: u64,
    pub weight: f32,
    pub gain_db: f32,
    pub pitch: f32,
    pub start_offset: f32,
}
impl Default for SoundVariation {
    fn default() -> Self {
        Self {
            clip_id: 0,
            weight: 1.0,
            gain_db: 0.0,
            pitch: 1.0,
            start_offset: 0.0,
        }
    }
}
impl SoundVariation {
    pub fn valid(&self) -> bool {
        self.clip_id != 0 && self.weight.is_finite() && self.weight > 0.0
    }
}

#[derive(Clone, Debug)]
pub struct SoundLayer {
    pub name: String,
    pub mode: SoundContainerMode,
    pub variations: Vec<SoundVariation>,
    pub bindings: Vec<SoundParameterBinding>,
    pub gain_db: f32,
    pub pitch: f32,
    pub low_pass_hz: f32,
    pub loop_: bool,
    pub spatial: bool,
}
impl Default for SoundLayer {
    fn default() -> Self {
        Self {
            name: String::new(),
            mode: SoundContainerMode::Single,
            variations: Vec::new(),
            bindings: Vec::new(),
            gain_db: 0.0,
            pitch: 1.0,
            low_pass_hz: 20000.0,
            loop_: false,
            spatial: true,
        }
    }
}

#[derive(Clone, Debug)]
pub struct Cadence {
    pub name: String,
    pub parameters: Vec<SoundParameter>,
    pub layers: Vec<SoundLayer>,
    pub gain_db: f32,
    pub pitch: f32,
    pub low_pass_hz: f32,
    pub ref_distance: f32,
    pub max_distance: f32,
    pub rolloff: f32,
    pub priority: u32,
    pub bus: AudioBus,
    pub curve: AudioAttenuationCurve,
    pub attenuation: AudioAttenuationCurveData,
    pub sound_class: String,
    pub spatial: bool,
    pub loop_: bool,
}
impl Default for Cadence {
    fn default() -> Self {
        Self {
            name: String::new(),
            parameters: Vec::new(),
            layers: Vec::new(),
            gain_db: 0.0,
            pitch: 1.0,
            low_pass_hz: 20000.0,
            ref_distance: 1.0,
            max_distance: 30.0,
            rolloff: 1.0,
            priority: 0,
            bus: AudioBus::Sfx,
            curve: AudioAttenuationCurve::Inverse,
            attenuation: AudioAttenuationCurveData::default(),
            sound_class: String::new(),
            spatial: true,
            loop_: false,
        }
    }
}
impl Cadence {
    pub fn new(name: &str) -> Self {
        Self {
            name: name.to_string(),
            ..Default::default()
        }
    }
    pub fn add_parameter(
        &mut self,
        id: SoundParamId,
        name: &str,
        default_value: f32,
        min_value: f32,
        max_value: f32,
    ) -> bool {
        if id == K_INVALID_SOUND_PARAM
            || name.is_empty()
            || self.parameters.len() >= K_MAX_CADENCE_PARAMETERS
        {
            return false;
        }
        if !min_value.is_finite() || !max_value.is_finite() || min_value > max_value {
            return false;
        }
        if !default_value.is_finite() {
            return false;
        }
        if self.parameters.iter().any(|p| p.id == id || p.name == name) {
            return false;
        }
        self.parameters.push(SoundParameter {
            id,
            name: name.to_string(),
            default_value: default_value.clamp(min_value, max_value),
            min_value,
            max_value,
        });
        true
    }
    pub fn add_parameter_named(
        &mut self,
        name: &str,
        default_value: f32,
        min_value: f32,
        max_value: f32,
    ) -> bool {
        self.add_parameter(
            sound_parameter_id(name),
            name,
            default_value,
            min_value,
            max_value,
        )
    }
    pub fn find_parameter(&self, id: SoundParamId) -> Option<&SoundParameter> {
        self.parameters.iter().find(|p| p.id == id)
    }
    pub fn find_parameter_by_name(&self, name: &str) -> Option<&SoundParameter> {
        let id = sound_parameter_id(name);
        if id == K_INVALID_SOUND_PARAM {
            None
        } else {
            self.find_parameter(id)
        }
    }
    pub fn parameter_index(&self, id: SoundParamId) -> Option<usize> {
        self.parameters.iter().position(|p| p.id == id)
    }
    pub fn add_layer(&mut self, layer: SoundLayer) -> usize {
        if self.layers.len() >= K_MAX_CADENCE_LAYERS {
            return K_INVALID_VARIATION;
        }
        self.layers.push(layer);
        self.layers.len() - 1
    }
    pub fn validate(&self) -> Result<(), String> {
        if self.name.is_empty() {
            return Err("meta sound name is empty".to_string());
        }
        if self.parameters.len() > K_MAX_CADENCE_PARAMETERS {
            return Err("too many parameters".to_string());
        }
        if self.layers.is_empty() {
            return Err("meta sound has no layers".to_string());
        }
        if self.layers.len() > K_MAX_CADENCE_LAYERS {
            return Err("too many layers".to_string());
        }
        for layer in &self.layers {
            if layer.variations.is_empty() {
                return Err("layer has no variations".to_string());
            }
            if layer.bindings.len() > K_MAX_CADENCE_BINDINGS {
                return Err("layer has too many parameter bindings".to_string());
            }
            for binding in &layer.bindings {
                if self.find_parameter(binding.parameter).is_none() {
                    return Err("binding references an unknown parameter".to_string());
                }
                if !binding.attack_seconds.is_finite()
                    || !binding.release_seconds.is_finite()
                    || binding.attack_seconds < 0.0
                    || binding.release_seconds < 0.0
                {
                    return Err("binding attack/release is invalid".to_string());
                }
            }
            let mut any_valid = false;
            for variation in &layer.variations {
                if !variation.weight.is_finite() || variation.weight < 0.0 {
                    return Err("variation weight is invalid".to_string());
                }
                if variation.weight > 0.0 {
                    if variation.clip_id == 0 {
                        return Err("variation clip is invalid".to_string());
                    }
                    any_valid = true;
                }
            }
            if !any_valid {
                return Err("layer has no playable variation".to_string());
            }
        }
        Ok(())
    }
}

#[derive(Clone, Debug)]
pub struct SoundVariationPicker {
    state: u64,
    cursor: [usize; K_MAX_CADENCE_LAYERS],
    last: [usize; K_MAX_CADENCE_LAYERS],
    has_last: [bool; K_MAX_CADENCE_LAYERS],
}
impl Default for SoundVariationPicker {
    fn default() -> Self {
        Self::new(0x9E3779B97F4A7C15)
    }
}
impl SoundVariationPicker {
    pub fn new(seed: u64) -> Self {
        let mut p = Self {
            state: 0x9E3779B97F4A7C15,
            cursor: [0; K_MAX_CADENCE_LAYERS],
            last: [0; K_MAX_CADENCE_LAYERS],
            has_last: [false; K_MAX_CADENCE_LAYERS],
        };
        p.reset(seed);
        p
    }
    pub fn reset(&mut self, seed: u64) {
        self.state = if seed == 0 { 0x9E3779B97F4A7C15 } else { seed };
        self.cursor = [0; K_MAX_CADENCE_LAYERS];
        self.last = [0; K_MAX_CADENCE_LAYERS];
        self.has_last = [false; K_MAX_CADENCE_LAYERS];
    }
    fn next_u64(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9E3779B97F4A7C15);
        let mut v = self.state;
        v = (v ^ (v >> 30)).wrapping_mul(0xBF58476D1CE4E5B9);
        v = (v ^ (v >> 27)).wrapping_mul(0x94D049BB133111EB);
        v ^ (v >> 31)
    }
    fn next_unit(&mut self) -> f32 {
        (self.next_u64() >> 40) as f32 * (1.0 / 16777216.0)
    }
    fn weighted_pick(&mut self, layer: &SoundLayer, exclude: usize, has_exclude: bool) -> usize {
        let mut total = 0.0f32;
        for (index, variation) in layer.variations.iter().enumerate() {
            if has_exclude && index == exclude {
                continue;
            }
            if variation.valid() {
                total += variation.weight;
            }
        }
        if total <= 0.0 {
            return K_INVALID_VARIATION;
        }
        let roll = self.next_unit() * total;
        let mut cumulative = 0.0f32;
        let mut fallback = K_INVALID_VARIATION;
        for (index, variation) in layer.variations.iter().enumerate() {
            if has_exclude && index == exclude {
                continue;
            }
            if !variation.valid() {
                continue;
            }
            fallback = index;
            cumulative += variation.weight;
            if cumulative > roll {
                return index;
            }
        }
        fallback
    }
    pub fn pick(&mut self, layer_index: usize, layer: &SoundLayer) -> usize {
        let scope = if layer_index < K_MAX_CADENCE_LAYERS {
            layer_index
        } else {
            0
        };
        let count = layer.variations.len();
        if count == 0 {
            return K_INVALID_VARIATION;
        }
        let mut first_valid = K_INVALID_VARIATION;
        let mut valid_count = 0usize;
        for (index, variation) in layer.variations.iter().enumerate() {
            if variation.valid() {
                if first_valid == K_INVALID_VARIATION {
                    first_valid = index;
                }
                valid_count += 1;
            }
        }
        if first_valid == K_INVALID_VARIATION {
            return K_INVALID_VARIATION;
        }
        let mut selected = K_INVALID_VARIATION;
        match layer.mode {
            SoundContainerMode::Single => selected = first_valid,
            SoundContainerMode::Sequence => {
                let mut cursor = self.cursor[scope] % count;
                for _ in 0..count {
                    if layer.variations[cursor].valid() {
                        selected = cursor;
                        self.cursor[scope] = (cursor + 1) % count;
                        break;
                    }
                    cursor = (cursor + 1) % count;
                }
            }
            SoundContainerMode::RandomNoRepeat => {
                if valid_count <= 1 {
                    selected = first_valid;
                } else {
                    let exclude = self.has_last[scope] && self.last[scope] < count;
                    selected = self.weighted_pick(
                        layer,
                        if exclude { self.last[scope] } else { 0 },
                        exclude,
                    );
                    if selected == K_INVALID_VARIATION {
                        selected = self.weighted_pick(layer, 0, false);
                    }
                }
            }
            SoundContainerMode::Random => {
                selected = self.weighted_pick(layer, 0, false);
            }
        }
        if selected == K_INVALID_VARIATION {
            selected = first_valid;
        }
        self.last[scope] = selected;
        self.has_last[scope] = true;
        selected
    }
    pub fn state(&self) -> u64 {
        self.state
    }
}
