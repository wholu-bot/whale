//! CadencePlayer, ported (core) from `CadencePlayer.h/.cpp`: one mixer
//! voice per layer, per-instance parameters with attack/release binding
//! ramps, live sound-class resolution (volume/pitch/low-pass/bus),
//! cue-level picker state kept across plays, one-shot release at the
//! authored duration. Binding composition: GainDb adds, Pitch multiplies,
//! StartOffset adds, LowPassHz sets (when a binding targets it).

use crate::cadence::{
    Cadence, K_INVALID_VARIATION, K_MAX_CADENCE_PARAMETERS, SoundLayer, SoundParameterTarget,
    SoundVariationPicker,
};
use crate::mixer::AudioMixer;
use crate::soundclass::{K_INVALID_SOUND_CLASS, ResolvedSoundClass, SoundClassRegistry};
use crate::types::{AudioBus, AudioPlayParams, Vec3};
use std::collections::HashMap;

pub const K_CADENCE_VOICE_TAG: u64 = 0x4D50u64 << 48;

#[derive(Clone, Debug, Default)]
pub struct CadencePlayOptions {
    pub params: AudioPlayParams,
    pub override_bus: bool,
    pub override_distance: bool,
    pub seed: u64,
}

#[derive(Clone, Debug)]
pub struct CadenceInstanceInfo {
    pub source: u64,
    pub seed: u64,
    pub layer_count: usize,
    pub elapsed_seconds: f32,
    pub duration_seconds: f32,
    pub bus: AudioBus,
    pub paused: bool,
    pub looping: bool,
}
#[derive(Clone, Debug)]
pub struct CadenceLayerInfo {
    pub voice: u64,
    pub variation: usize,
    pub gain_db: f32,
    pub pitch: f32,
    pub low_pass_hz: f32,
    pub spatial: bool,
    pub loop_: bool,
}

#[derive(Clone, Copy, Debug)]
struct BindingRuntime {
    current: f32,
    start: f32,
    target: f32,
    elapsed: f32,
    duration: f32,
}
impl Default for BindingRuntime {
    fn default() -> Self {
        Self {
            current: 0.0,
            start: 0.0,
            target: 0.0,
            elapsed: 0.0,
            duration: 0.0,
        }
    }
}

#[derive(Clone, Debug)]
struct LayerRuntime {
    voice: u64,
    variation: usize,
    variation_gain_db: f32,
    variation_pitch: f32,
    variation_offset: f32,
    applied_gain_db: f32,
    applied_pitch: f32,
    applied_low_pass: f32,
    smoothed_gain_db: f32,
    smoothed_pitch: f32,
    smoothed_offset: f32,
    smoothed_low_pass: f32,
    spatial: bool,
    loop_: bool,
    bindings: Vec<BindingRuntime>,
}

#[derive(Clone, Debug)]
struct Instance {
    sound: Cadence,
    options: CadencePlayOptions,
    values: [f32; K_MAX_CADENCE_PARAMETERS],
    layers: Vec<LayerRuntime>,
    resolved: ResolvedSoundClass,
    effective_bus: AudioBus,
    seed: u64,
    elapsed: f32,
    duration: f32,
    paused: bool,
    looping: bool,
}

#[derive(Clone, Debug, Default)]
struct CueState {
    picker: SoundVariationPicker,
    seed: u64,
    seeded: bool,
}

pub struct CadencePlayer {
    mixer: AudioMixer,
    classes: SoundClassRegistry,
    instances: HashMap<u64, Instance>,
    cue_states: HashMap<String, CueState>,
    globals: HashMap<u32, f32>,
    play_serial: u64,
}
impl CadencePlayer {
    pub fn new(mixer: AudioMixer, classes: SoundClassRegistry) -> Self {
        Self {
            mixer,
            classes,
            instances: HashMap::new(),
            cue_states: HashMap::new(),
            globals: HashMap::new(),
            play_serial: 0,
        }
    }
    pub fn mixer(&mut self) -> &mut AudioMixer {
        &mut self.mixer
    }
    pub fn mixer_ref(&self) -> &AudioMixer {
        &self.mixer
    }
    pub fn classes(&self) -> &SoundClassRegistry {
        &self.classes
    }
    pub fn classes_mut(&mut self) -> &mut SoundClassRegistry {
        &mut self.classes
    }
    pub fn active_instances(&self) -> usize {
        self.instances.len()
    }

    fn resolve_class(sound: &Cadence, classes: &SoundClassRegistry) -> Option<ResolvedSoundClass> {
        if sound.sound_class.is_empty() {
            return Some(ResolvedSoundClass::default());
        }
        let idx = classes.find(&sound.sound_class);
        if idx == K_INVALID_SOUND_CLASS {
            None
        } else {
            Some(classes.resolve(idx))
        }
    }
    fn resolve_bus(
        sound: &Cadence,
        resolved: &ResolvedSoundClass,
        options: &CadencePlayOptions,
    ) -> AudioBus {
        if options.override_bus {
            options.params.bus
        } else if resolved.bus_overridden {
            resolved.bus
        } else {
            sound.bus
        }
    }
    fn voice_id(source: u64, layer: usize) -> u64 {
        K_CADENCE_VOICE_TAG | ((source & 0x0000_FFFF_FFFF_FFFF) << 4) | (layer as u64 & 0xF)
    }

    fn compute_layer(
        instance: &Instance,
        _layer_index: usize,
        layer: &SoundLayer,
        runtime: &LayerRuntime,
    ) -> (f32, f32, f32, f32) {
        // (gain_db, pitch, start_offset, low_pass_hz)
        let mut gain = instance.sound.gain_db
            + instance.resolved.volume_db
            + layer.gain_db
            + runtime.variation_gain_db;
        let mut pitch =
            instance.sound.pitch * instance.resolved.pitch * layer.pitch * runtime.variation_pitch;
        let mut offset = runtime.variation_offset;
        let mut low_pass: Option<f32> = None;
        for (bi, binding) in layer.bindings.iter().enumerate() {
            let Some(rt) = runtime.bindings.get(bi) else {
                continue;
            };
            match binding.target {
                SoundParameterTarget::GainDb => gain += rt.current,
                SoundParameterTarget::Pitch => pitch *= rt.current,
                SoundParameterTarget::StartOffset => offset += rt.current,
                SoundParameterTarget::LowPassHz => low_pass = Some(rt.current),
            }
        }
        let low_pass = low_pass.unwrap_or_else(|| {
            layer
                .low_pass_hz
                .min(instance.sound.low_pass_hz)
                .min(instance.resolved.low_pass_hz)
        });
        (gain, pitch, offset, low_pass)
    }

    pub fn play(&mut self, source: u64, sound: Cadence, options: CadencePlayOptions) -> bool {
        if sound.validate().is_err() {
            return false;
        }
        let resolved = match Self::resolve_class(&sound, &self.classes) {
            Some(r) => r,
            None => return false,
        };
        // Restart semantics: stop any existing instance first.
        if self.instances.contains_key(&source) {
            self.release_instance(source, true);
        }
        self.play_serial += 1;
        let seed = if options.seed != 0 {
            options.seed
        } else {
            source ^ self.play_serial.wrapping_mul(0x9E3779B97F4A7C15)
        };
        let cue_state = self.cue_states.entry(sound.name.clone()).or_default();
        if !cue_state.seeded || cue_state.seed != seed {
            cue_state.picker.reset(seed);
            cue_state.seed = seed;
            cue_state.seeded = true;
        }
        let effective_bus = Self::resolve_bus(&sound, &resolved, &options);
        let mut values = [0.0f32; K_MAX_CADENCE_PARAMETERS];
        for (i, p) in sound.parameters.iter().enumerate() {
            values[i] = self
                .globals
                .get(&p.id)
                .copied()
                .unwrap_or(p.default_value)
                .clamp(p.min_value, p.max_value);
        }
        let mut layers: Vec<LayerRuntime> = Vec::new();
        let mut duration = 0.0f32;
        let mut looping = sound.loop_;
        // Muted-command-ring failure path: mixer commands are infallible
        // enqueues here, so play only fails on validation above.
        let mut instance = Instance {
            sound: sound.clone(),
            options: options.clone(),
            values,
            layers: Vec::new(),
            resolved,
            effective_bus,
            seed,
            elapsed: 0.0,
            duration: 0.0,
            paused: false,
            looping,
        };
        let picker = &mut self.cue_states.get_mut(&sound.name).unwrap().picker;
        for (layer_index, layer) in sound.layers.iter().enumerate() {
            let variation_idx = picker.pick(layer_index, layer);
            if variation_idx == K_INVALID_VARIATION {
                continue;
            }
            let variation = layer.variations[variation_idx];
            let voice = Self::voice_id(source, layer_index);
            let mut runtime = LayerRuntime {
                voice,
                variation: variation_idx,
                variation_gain_db: variation.gain_db,
                variation_pitch: variation.pitch,
                variation_offset: variation.start_offset,
                applied_gain_db: 0.0,
                applied_pitch: 1.0,
                applied_low_pass: 20000.0,
                smoothed_gain_db: 0.0,
                smoothed_pitch: 1.0,
                smoothed_offset: 0.0,
                smoothed_low_pass: 20000.0,
                spatial: layer.spatial,
                loop_: layer.loop_,
                bindings: Vec::new(),
            };
            for binding in &layer.bindings {
                let value = match sound.parameter_index(binding.parameter) {
                    Some(pi) => values[pi],
                    None => binding.input_min,
                };
                let mapped = binding.map(value);
                runtime.bindings.push(BindingRuntime {
                    current: mapped,
                    start: mapped,
                    target: mapped,
                    elapsed: 0.0,
                    duration: 0.0,
                });
            }
            let (gain, pitch, offset, low_pass) =
                Self::compute_layer(&instance, layer_index, layer, &runtime);
            runtime.applied_gain_db = gain;
            runtime.applied_pitch = pitch;
            runtime.applied_low_pass = low_pass;
            runtime.smoothed_gain_db = gain;
            runtime.smoothed_pitch = pitch;
            runtime.smoothed_offset = offset;
            runtime.smoothed_low_pass = low_pass;
            layers.push(runtime);
            looping = looping || layer.loop_;
            // Duration from clip frames when the mixer knows the clip.
            if let Some(clip) = self.mixer.clip(variation.clip_id) {
                let d = clip.frames() as f32 / clip.sample_rate().max(1) as f32 / pitch.max(0.01);
                duration = duration.max(d);
            }
        }
        instance.layers = layers;
        instance.duration = duration;
        instance.looping = looping;
        // Issue voice starts.
        let mut ok = true;
        for (layer_index, runtime) in instance.layers.clone().iter().enumerate() {
            let layer = &sound.layers[layer_index];
            let variation = layer.variations[runtime.variation];
            let mut params = options.params;
            params.bus = effective_bus;
            params.gain_db = runtime.applied_gain_db;
            params.pitch = runtime.applied_pitch;
            params.low_pass_hz = runtime.applied_low_pass;
            params.start_offset = runtime.smoothed_offset;
            params.loop_ = layer.loop_ || sound.loop_;
            params.spatial = layer.spatial && sound.spatial;
            if !options.override_distance {
                params.ref_distance = sound.ref_distance;
                params.max_distance = sound.max_distance;
                params.rolloff = sound.rolloff;
                params.curve = sound.curve;
                params.attenuation_curve = Some(sound.attenuation);
            }
            params.ref_distance *= instance.resolved.attenuation_distance_scale;
            params.max_distance *= instance.resolved.attenuation_distance_scale;
            params.priority = sound.priority.max(params.priority);
            ok = self.mixer.play(runtime.voice, variation.clip_id, params) && ok;
        }
        if !ok && instance.layers.is_empty() {
            return false;
        }
        self.instances.insert(source, instance);
        true
    }

    fn release_instance(&mut self, source: u64, stop_voices: bool) {
        if let Some(instance) = self.instances.remove(&source) {
            if stop_voices {
                for layer in &instance.layers {
                    self.mixer.stop(layer.voice);
                }
            }
        }
    }
    pub fn stop(&mut self, source: u64) -> bool {
        if !self.instances.contains_key(&source) {
            return false;
        }
        self.release_instance(source, true);
        true
    }
    pub fn pause(&mut self, source: u64, paused: bool) -> bool {
        let Some(instance) = self.instances.get_mut(&source) else {
            return false;
        };
        instance.paused = paused;
        let voices: Vec<u64> = instance.layers.iter().map(|l| l.voice).collect();
        for v in voices {
            self.mixer.pause(v, paused);
        }
        true
    }
    pub fn seek(&mut self, source: u64, frame: u32) -> bool {
        let Some(instance) = self.instances.get(&source) else {
            return false;
        };
        let voices: Vec<u64> = instance.layers.iter().map(|l| l.voice).collect();
        for v in voices {
            self.mixer.seek(v, frame);
        }
        true
    }
    pub fn set_transform(&mut self, source: u64, position: Vec3, velocity: Vec3) -> bool {
        let Some(instance) = self.instances.get(&source) else {
            return false;
        };
        let voices: Vec<u64> = instance.layers.iter().map(|l| l.voice).collect();
        for v in voices {
            self.mixer.set_transform(v, position, velocity);
        }
        true
    }
    fn set_parameter_inner(&mut self, source: u64, id: u32, value: f32) -> bool {
        let Some(instance) = self.instances.get_mut(&source) else {
            return false;
        };
        let Some(param_index) = instance.sound.parameter_index(id) else {
            return false;
        };
        let param = instance.sound.parameters[param_index].clone();
        instance.values[param_index] = value.clamp(param.min_value, param.max_value);
        // Retarget bindings for this parameter on every layer.
        let new_value = instance.values[param_index];
        for (li, layer) in instance.sound.layers.clone().iter().enumerate() {
            for (bi, binding) in layer.bindings.iter().enumerate() {
                if binding.parameter != id {
                    continue;
                }
                if let Some(rt) = instance.layers[li].bindings.get_mut(bi) {
                    rt.start = rt.current;
                    rt.target = binding.map(new_value);
                    rt.elapsed = 0.0;
                    let rising = rt.target >= rt.start;
                    rt.duration = if rising {
                        binding.attack_seconds
                    } else {
                        binding.release_seconds
                    };
                }
            }
        }
        true
    }
    pub fn set_parameter(&mut self, source: u64, id: u32, value: f32) -> bool {
        self.set_parameter_inner(source, id, value)
    }
    pub fn set_parameter_by_name(&mut self, source: u64, name: &str, value: f32) -> bool {
        let id = crate::cadence::sound_parameter_id(name);
        self.set_parameter_inner(source, id, value)
    }
    pub fn set_global_parameter(&mut self, id: u32, value: f32) {
        self.globals.insert(id, value);
        let sources: Vec<u64> = self.instances.keys().copied().collect();
        for s in sources {
            let _ = self.set_parameter_inner(s, id, value);
        }
    }
    pub fn clear_global_parameter(&mut self, id: u32) {
        self.globals.remove(&id);
    }
    pub fn parameter_value(&self, source: u64, id: u32) -> Option<f32> {
        let instance = self.instances.get(&source)?;
        let pi = instance.sound.parameter_index(id)?;
        Some(instance.values[pi])
    }
    pub fn instance_info(&self, source: u64) -> Option<CadenceInstanceInfo> {
        let instance = self.instances.get(&source)?;
        Some(CadenceInstanceInfo {
            source,
            seed: instance.seed,
            layer_count: instance.layers.len(),
            elapsed_seconds: instance.elapsed,
            duration_seconds: instance.duration,
            bus: instance.effective_bus,
            paused: instance.paused,
            looping: instance.looping,
        })
    }
    pub fn layer_info(&self, source: u64, layer: usize) -> Option<CadenceLayerInfo> {
        let instance = self.instances.get(&source)?;
        let rt = instance.layers.get(layer)?;
        Some(CadenceLayerInfo {
            voice: rt.voice,
            variation: rt.variation,
            gain_db: rt.applied_gain_db,
            pitch: rt.applied_pitch,
            low_pass_hz: rt.applied_low_pass,
            spatial: rt.spatial,
            loop_: rt.loop_,
        })
    }

    pub fn update(&mut self, dt: f32) {
        let dt = if dt.is_finite() && dt > 0.0 { dt } else { 0.0 };
        let sources: Vec<u64> = self.instances.keys().copied().collect();
        let mut finished: Vec<u64> = Vec::new();
        for source in sources {
            // Re-resolve the sound class every update (live edits apply).
            let resolved_now = {
                let instance = self.instances.get(&source).unwrap().clone();
                Self::resolve_class(&instance.sound, &self.classes).unwrap_or(instance.resolved)
            };
            let Some(instance) = self.instances.get_mut(&source) else {
                continue;
            };
            instance.resolved = resolved_now;
            instance.effective_bus = Self::resolve_bus(
                &instance.sound.clone(),
                &instance.resolved,
                &instance.options.clone(),
            );
            if instance.paused {
                continue;
            }
            instance.elapsed += dt;
            // Binding ramps + layer recompute.
            for li in 0..instance.layers.len() {
                for bi in 0..instance.layers[li].bindings.len() {
                    let rt = &mut instance.layers[li].bindings[bi];
                    if rt.duration > 0.0 && rt.elapsed < rt.duration {
                        rt.elapsed = (rt.elapsed + dt).min(rt.duration);
                        let t = rt.elapsed / rt.duration;
                        rt.current = rt.start + (rt.target - rt.start) * t;
                    } else {
                        rt.current = rt.target;
                    }
                }
            }
            let sound = instance.sound.clone();
            for li in 0..instance.layers.len() {
                let (gain, pitch, _offset, low_pass) = {
                    let rt = &instance.layers[li];
                    Self::compute_layer(instance, li, &sound.layers[li], rt)
                };
                let runtime = &mut instance.layers[li];
                runtime.applied_gain_db = gain;
                runtime.applied_pitch = pitch;
                runtime.applied_low_pass = low_pass;
            }
            let voices: Vec<(u64, f32, f32, f32)> = instance
                .layers
                .iter()
                .map(|l| {
                    (
                        l.voice,
                        l.applied_gain_db,
                        l.applied_pitch,
                        l.applied_low_pass,
                    )
                })
                .collect();
            for (voice, gain, pitch, low_pass) in voices {
                self.mixer.set_gain(voice, gain);
                self.mixer.set_pitch(voice, pitch);
                self.mixer.set_low_pass(voice, low_pass);
            }
            if !instance.looping && instance.duration > 0.0 && instance.elapsed >= instance.duration
            {
                finished.push(source);
            }
        }
        for s in finished {
            self.release_instance(s, true);
        }
    }
}
