//! Deterministic voice mixer over the bus graph. Ported from
//! `AudioMixer.h/.cpp` (core path: command queue, logical→real voice
//! promotion by priority/gain/distance, spatial targets with doppler and
//! low-pass, fade ramps, loop/end handling, master soft-clip, stats and
//! events). Stream sources and the pinning/release-slot guard are not
//! carried over: clips are resident and referenced by id.

use std::collections::HashMap;
use std::rc::Rc;
use std::sync::atomic::AtomicU32;

use crate::busgraph::{AudioBusGraph, audio_bus_graph_index, kAudioBusGraphCount};
use crate::clip::AudioClip;
use crate::dsp::AudioDspParams;
use crate::loudness::{LoudnessBlockEvent, LoudnessBlockMeter, LoudnessConfig};
use crate::spsc::SpscRing;
use crate::types::{
    AudioAttenuationCurve, AudioAttenuationCurveData, AudioBus, AudioListener, AudioPlayParams,
    AudioStats, AudioStatsSnapshot, AudioTransform, Vec3, attenuation_gain_curve_data,
    clamp_finite, db_to_linear, doppler_rate, equal_power_pan, flush_denormal, kAudioBusCount,
    kAudioFadeFrames, kAudioMaxLogicalVoices, kAudioSampleRate, kInvalidAudioSourceId,
    linear_to_db, occlusion_cutoff_hz, soft_clip, source_azimuth,
};

const SILENCE: f32 = 1e-5;

#[derive(Clone, Copy, Debug)]
pub struct AudioMixerConfig {
    pub sample_rate: u32,
    pub max_real_voices: u32,
    pub max_logical_voices: u32,
    pub max_block_frames: u32,
    pub rear_lpf: bool,
    pub occlusion_per_band: bool,
    pub master_send_ramp_seconds: f32,
}

impl Default for AudioMixerConfig {
    fn default() -> Self {
        Self {
            sample_rate: kAudioSampleRate,
            max_real_voices: 64,
            max_logical_voices: 128,
            max_block_frames: 2048,
            rear_lpf: false,
            occlusion_per_band: false,
            master_send_ramp_seconds: 0.0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AudioCommandType {
    Play,
    Stop,
    Pause,
    Resume,
    Seek,
    SetGain,
    SetPitch,
    SetLoop,
    SetBusGain,
    SetBusMute,
    SetMasterGain,
    SetMasterSend,
    SetBus,
    SetSpatial,
    SetListener,
    SetSourceTransform,
    RetireClip,
    SetBusSolo,
    SetBusSend,
    SetVoiceSend,
    SetOcclusion,
    SetLowPass,
    SetAttenuation,
    SetHrtf,
    SetReverbParams,
}

#[derive(Clone, Copy, Debug)]
pub enum AudioCommand {
    Play {
        source: u64,
        clip_id: u64,
        params: AudioPlayParams,
    },
    Stop {
        source: u64,
    },
    Pause {
        source: u64,
        paused: bool,
    },
    Seek {
        source: u64,
        frame: u32,
    },
    SetGain {
        source: u64,
        gain_db: f32,
    },
    SetPitch {
        source: u64,
        pitch: f32,
    },
    SetLoop {
        source: u64,
        loop_: bool,
    },
    SetBusGain {
        bus: AudioBus,
        gain: f32,
    },
    SetBusMute {
        bus: AudioBus,
        mute: bool,
    },
    SetMasterGain {
        gain: f32,
    },
    SetMasterSend {
        level: f32,
    },
    SetBus {
        source: u64,
        bus: AudioBus,
    },
    SetSpatial {
        source: u64,
        spatial: bool,
    },
    SetListener {
        listener: AudioListener,
    },
    SetSourceTransform {
        source: u64,
        transform: AudioTransform,
    },
    RetireClip {
        clip_id: u64,
    },
    SetBusSolo {
        bus: AudioBus,
        solo: bool,
    },
    SetBusSend {
        bus: u32,
        target: u32,
        level: f32,
    },
    SetVoiceSend {
        source: u64,
        level: f32,
    },
    SetOcclusion {
        source: u64,
        occlusion: f32,
    },
    SetLowPass {
        source: u64,
        hz: f32,
    },
    SetAttenuation {
        source: u64,
        ref_distance: f32,
        max_distance: f32,
        rolloff: f32,
        curve: AudioAttenuationCurve,
        curve_data: Option<AudioAttenuationCurveData>,
    },
    SetHrtf {
        source: u64,
        hrtf: bool,
    },
    SetReverbParams {
        params: AudioDspParams,
    },
}

impl Default for AudioCommand {
    fn default() -> Self {
        Self::Stop {
            source: kInvalidAudioSourceId,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum AudioEventKind {
    #[default]
    VoiceEnded,
    Underrun,
    ClipRetired,
    Stats,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct AudioEvent {
    pub kind: AudioEventKind,
    pub slot: u32,
    pub source: u64,
    pub clip_id: u64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum VoiceState {
    Free,
    Playing,
    Pausing,
    Paused,
    Stopping,
}

struct Voice {
    state: VoiceState,
    real: bool,
    loop_: bool,
    spatial: bool,
    bus: u8,
    slot: u32,
    priority: u32,
    source: u64,
    clip_id: u64,
    transform: AudioTransform,
    cursor: f64,
    step: f64,
    gain_db: f32,
    pitch: f32,
    ref_distance: f32,
    max_distance: f32,
    rolloff: f32,
    distance: f32,
    send_level: f32,
    occlusion: f32,
    low_pass_hz: f32,
    hrtf: bool,
    curve: AudioAttenuationCurve,
    attenuation_curve: Option<AudioAttenuationCurveData>,
    current_left: f32,
    current_right: f32,
    target_left: f32,
    target_right: f32,
    step_left: f32,
    step_right: f32,
    fade_remaining: f32,
    lpf_coeff: f32,
    lpf_left: f32,
    lpf_right: f32,
    band1_coeff: f32,
    band2_coeff: f32,
    band1_left: f32,
    band1_right: f32,
    band2_left: f32,
    band2_right: f32,
    band_low_gain: f32,
    band_mid_gain: f32,
    band_high_gain: f32,
    last_left: f32,
    last_right: f32,
}

impl Default for Voice {
    fn default() -> Self {
        Self {
            state: VoiceState::Free,
            real: false,
            loop_: false,
            spatial: true,
            bus: 1,
            slot: 0,
            priority: 0,
            source: kInvalidAudioSourceId,
            clip_id: 0,
            transform: AudioTransform::default(),
            cursor: 0.0,
            step: 1.0,
            gain_db: 0.0,
            pitch: 1.0,
            ref_distance: 1.0,
            max_distance: 30.0,
            rolloff: 1.0,
            distance: 0.0,
            send_level: 0.0,
            occlusion: 0.0,
            low_pass_hz: 20000.0,
            hrtf: false,
            curve: AudioAttenuationCurve::Inverse,
            attenuation_curve: None,
            current_left: 0.0,
            current_right: 0.0,
            target_left: 0.0,
            target_right: 0.0,
            step_left: 0.0,
            step_right: 0.0,
            fade_remaining: 0.0,
            lpf_coeff: 1.0,
            lpf_left: 0.0,
            lpf_right: 0.0,
            band1_coeff: 0.0,
            band2_coeff: 0.0,
            band1_left: 0.0,
            band1_right: 0.0,
            band2_left: 0.0,
            band2_right: 0.0,
            band_low_gain: 1.0,
            band_mid_gain: 1.0,
            band_high_gain: 1.0,
            last_left: 0.0,
            last_right: 0.0,
        }
    }
}

fn voice_amplitude(voice: &Voice) -> f32 {
    voice.current_left.max(voice.current_right)
}

pub struct AudioMixer {
    config: AudioMixerConfig,
    voices: Vec<Voice>,
    clips: HashMap<u64, Rc<AudioClip>>,
    next_clip_id: u64,
    bus_graph: AudioBusGraph,
    listener: AudioListener,
    master_gain: AtomicU32,
    zone_send: f32,
    master_send: f32,
    master_send_smoothed: f32,
    commands: SpscRing<AudioCommand, 512>,
    events: SpscRing<AudioEvent, 256>,
    stats: AudioStats,
    dropped_commands: u32,
    frames_rendered: u64,
    processed_blocks: u64,
    retire_pending: Vec<u64>,
    loudness: LoudnessBlockMeter,
    loudness_enabled: bool,
    loudness_instance: u64,
    scratch: Vec<Vec<f32>>,
}

impl AudioMixer {
    #[must_use]
    pub fn new(config: AudioMixerConfig) -> Self {
        let mut config = config;
        if config.sample_rate == 0 {
            config.sample_rate = kAudioSampleRate;
        }
        config.max_logical_voices = config
            .max_logical_voices
            .clamp(1, kAudioMaxLogicalVoices as u32);
        config.max_real_voices = config.max_real_voices.clamp(1, config.max_logical_voices);
        config.max_block_frames = config.max_block_frames.clamp(16, 8192);
        config.master_send_ramp_seconds = clamp_finite(config.master_send_ramp_seconds, 0.0, 10.0);
        let mut voices: Vec<Voice> = (0..kAudioMaxLogicalVoices)
            .map(|_| Voice::default())
            .collect();
        for (index, voice) in voices.iter_mut().enumerate() {
            voice.slot = index as u32;
        }
        let bus_graph = AudioBusGraph::new(config.sample_rate, config.max_block_frames);
        let scratch = vec![vec![0.0f32; config.max_block_frames as usize * 2]; kAudioBusGraphCount];
        let mixer = Self {
            config,
            voices,
            clips: HashMap::new(),
            next_clip_id: 1,
            bus_graph,
            listener: AudioListener::default(),
            master_gain: AtomicU32::new(1.0f32.to_bits()),
            zone_send: 0.0,
            master_send: 1.0,
            master_send_smoothed: 1.0,
            commands: SpscRing::new(),
            events: SpscRing::new(),
            stats: AudioStats::new(),
            dropped_commands: 0,
            frames_rendered: 0,
            processed_blocks: 0,
            retire_pending: Vec::new(),
            loudness: LoudnessBlockMeter::default(),
            loudness_enabled: false,
            loudness_instance: 0,
            scratch,
        };
        mixer.stats.publish(&AudioStatsSnapshot::default());
        mixer
    }

    pub fn add_clip(&mut self, clip: AudioClip) -> u64 {
        let id = self.next_clip_id;
        self.next_clip_id += 1;
        self.clips.insert(id, Rc::new(clip));
        id
    }

    pub fn remove_clip(&mut self, clip_id: u64) -> bool {
        self.retire_pending.push(clip_id);
        true
    }

    #[must_use]
    pub fn clip(&self, clip_id: u64) -> Option<&Rc<AudioClip>> {
        self.clips.get(&clip_id)
    }

    pub fn submit(&mut self, command: AudioCommand) -> bool {
        if self.commands.push(command) {
            true
        } else {
            self.dropped_commands += 1;
            false
        }
    }

    pub fn play(&mut self, source: u64, clip_id: u64, params: AudioPlayParams) -> bool {
        self.submit(AudioCommand::Play {
            source,
            clip_id,
            params,
        })
    }

    pub fn stop(&mut self, source: u64) -> bool {
        self.submit(AudioCommand::Stop { source })
    }

    pub fn pause(&mut self, source: u64, paused: bool) -> bool {
        self.submit(AudioCommand::Pause { source, paused })
    }

    pub fn seek(&mut self, source: u64, frame: u32) -> bool {
        self.submit(AudioCommand::Seek { source, frame })
    }

    pub fn set_gain(&mut self, source: u64, gain_db: f32) -> bool {
        self.submit(AudioCommand::SetGain { source, gain_db })
    }

    pub fn set_pitch(&mut self, source: u64, pitch: f32) -> bool {
        self.submit(AudioCommand::SetPitch { source, pitch })
    }

    pub fn set_loop(&mut self, source: u64, loop_: bool) -> bool {
        self.submit(AudioCommand::SetLoop { source, loop_ })
    }

    pub fn set_transform(&mut self, source: u64, position: Vec3, velocity: Vec3) -> bool {
        self.submit(AudioCommand::SetSourceTransform {
            source,
            transform: AudioTransform { position, velocity },
        })
    }

    pub fn set_bus(&mut self, source: u64, bus: AudioBus) -> bool {
        self.submit(AudioCommand::SetBus { source, bus })
    }

    pub fn set_spatial(&mut self, source: u64, spatial: bool) -> bool {
        self.submit(AudioCommand::SetSpatial { source, spatial })
    }

    pub fn set_listener(&mut self, listener: AudioListener) -> bool {
        self.submit(AudioCommand::SetListener { listener })
    }

    pub fn set_bus_gain(&mut self, bus: AudioBus, gain: f32) -> bool {
        self.submit(AudioCommand::SetBusGain { bus, gain })
    }

    pub fn set_bus_mute(&mut self, bus: AudioBus, mute: bool) -> bool {
        self.submit(AudioCommand::SetBusMute { bus, mute })
    }

    pub fn set_bus_solo(&mut self, bus: AudioBus, solo: bool) -> bool {
        self.submit(AudioCommand::SetBusSolo { bus, solo })
    }

    pub fn set_master_gain(&mut self, gain: f32) -> bool {
        self.submit(AudioCommand::SetMasterGain { gain })
    }

    pub fn set_master_send(&mut self, level: f32) -> bool {
        self.submit(AudioCommand::SetMasterSend { level })
    }

    pub fn set_reverb_zone_send(&mut self, level: f32) -> bool {
        self.zone_send = level;
        true
    }

    pub fn set_reverb_params(&mut self, params: AudioDspParams) -> bool {
        self.submit(AudioCommand::SetReverbParams { params })
    }

    pub fn set_bus_send(&mut self, bus: u32, target: u32, level: f32) -> bool {
        self.submit(AudioCommand::SetBusSend { bus, target, level })
    }

    pub fn set_voice_send(&mut self, source: u64, level: f32) -> bool {
        self.submit(AudioCommand::SetVoiceSend { source, level })
    }

    pub fn set_occlusion(&mut self, source: u64, occlusion: f32) -> bool {
        self.submit(AudioCommand::SetOcclusion { source, occlusion })
    }

    pub fn set_low_pass(&mut self, source: u64, hz: f32) -> bool {
        self.submit(AudioCommand::SetLowPass { source, hz })
    }

    pub fn set_hrtf(&mut self, source: u64, enabled: bool) -> bool {
        self.submit(AudioCommand::SetHrtf {
            source,
            hrtf: enabled,
        })
    }

    pub fn set_attenuation(&mut self, source: u64, params: &AudioPlayParams) -> bool {
        self.submit(AudioCommand::SetAttenuation {
            source,
            ref_distance: params.ref_distance,
            max_distance: params.max_distance,
            rolloff: params.rolloff,
            curve: params.curve,
            curve_data: params.attenuation_curve,
        })
    }

    pub fn retire_clip(&mut self, clip_id: u64) -> bool {
        self.submit(AudioCommand::RetireClip { clip_id })
    }

    pub fn configure_bus_effect(
        &mut self,
        bus: u32,
        slot: usize,
        node: crate::dsp::AudioDspNode,
    ) -> bool {
        self.bus_graph.configure_effect(bus, slot, node)
    }

    pub fn bus_graph(&mut self) -> &mut AudioBusGraph {
        &mut self.bus_graph
    }

    #[must_use]
    pub fn frames_rendered(&self) -> u64 {
        self.frames_rendered
    }

    #[must_use]
    pub fn dropped_commands(&self) -> u32 {
        self.dropped_commands
    }

    #[must_use]
    pub fn master_gain(&self) -> f32 {
        f32::from_bits(self.master_gain.load(std::sync::atomic::Ordering::Relaxed))
    }

    #[must_use]
    pub fn master_send(&self) -> f32 {
        self.master_send
    }

    #[must_use]
    pub fn stats(&self) -> AudioStatsSnapshot {
        self.stats.snapshot()
    }

    /// Live atomic stats block (device-loss flag lives here).
    pub fn audio_stats(&self) -> &AudioStats {
        &self.stats
    }

    pub fn set_device_info(&mut self, sample_rate: u32, period_frames: u32) {
        self.stats.set_device_info(sample_rate, period_frames);
    }

    pub fn poll_event(&mut self) -> Option<AudioEvent> {
        self.events.pop()
    }

    pub fn enable_loudness_monitor(&mut self, config: Option<LoudnessConfig>) {
        self.loudness_enabled = true;
        self.loudness_instance += 1;
        let cfg = config.unwrap_or_default();
        self.loudness
            .configure(cfg, self.config.sample_rate, self.loudness_instance);
    }

    pub fn disable_loudness_monitor(&mut self) {
        self.loudness_enabled = false;
    }

    #[must_use]
    pub fn loudness_monitor_enabled(&self) -> bool {
        self.loudness_enabled
    }

    #[must_use]
    pub fn loudness_instance_id(&self) -> u64 {
        self.loudness_instance
    }

    pub fn drain_loudness_blocks(&mut self, out: &mut [LoudnessBlockEvent]) -> usize {
        if !self.loudness_enabled {
            return 0;
        }
        self.loudness.drain(out)
    }

    fn emit(&self, event: AudioEvent) {
        let _ = self.events.push(event);
    }

    fn find_voice(&mut self, source: u64) -> Option<usize> {
        self.voices
            .iter()
            .position(|voice| voice.source == source && voice.state != VoiceState::Free)
    }

    fn free_voice(&mut self, slot: usize, post_event: bool) {
        let voice = &mut self.voices[slot];
        let source = voice.source;
        let voice_slot = voice.slot;
        *voice = Voice::default();
        voice.slot = voice_slot;
        if post_event {
            self.emit(AudioEvent {
                kind: AudioEventKind::VoiceEnded,
                slot: voice_slot,
                source,
                clip_id: 0,
            });
        }
    }

    fn allocate_voice(&mut self, source: u64) -> Option<usize> {
        // Reuse the source's existing slot if it is still live.
        if let Some(index) = self.find_voice(source) {
            return Some(index);
        }
        for slot in 0..self.config.max_logical_voices as usize {
            if self.voices[slot].state == VoiceState::Free {
                let slot_id = self.voices[slot].slot;
                self.voices[slot] = Voice::default();
                self.voices[slot].slot = slot_id;
                self.voices[slot].source = source;
                return Some(slot);
            }
        }
        // Steal: prefer stopping/paused, then lowest priority, quietest, farthest.
        let mut victim = 0usize;
        for slot in 1..self.config.max_logical_voices as usize {
            let candidate = &self.voices[slot];
            let current = &self.voices[victim];
            let candidate_stopping =
                matches!(candidate.state, VoiceState::Stopping | VoiceState::Paused);
            let current_stopping =
                matches!(current.state, VoiceState::Stopping | VoiceState::Paused);
            let steal = if candidate_stopping != current_stopping {
                candidate_stopping
            } else if candidate.priority != current.priority {
                candidate.priority < current.priority
            } else {
                let candidate_gain = voice_amplitude(candidate);
                let current_gain = voice_amplitude(current);
                if (candidate_gain - current_gain).abs() > 1e-7 {
                    candidate_gain < current_gain
                } else {
                    candidate.distance > current.distance
                }
            };
            if steal {
                victim = slot;
            }
        }
        let slot_id = self.voices[victim].slot;
        self.voices[victim] = Voice::default();
        self.voices[victim].slot = slot_id;
        self.voices[victim].source = source;
        Some(victim)
    }

    fn start_voice(&mut self, source: u64, clip_id: u64, params: &AudioPlayParams) {
        let Some(clip) = self.clips.get(&clip_id).cloned() else {
            return;
        };
        if !clip.valid() {
            return;
        }
        let Some(slot) = self.allocate_voice(source) else {
            return;
        };
        let voice = &mut self.voices[slot];
        voice.state = VoiceState::Playing;
        voice.clip_id = clip_id;
        voice.bus = params.bus as u8;
        voice.loop_ = params.loop_;
        voice.spatial = params.spatial;
        voice.priority = params.priority;
        voice.gain_db = params.gain_db;
        voice.pitch = params.pitch;
        voice.ref_distance = params.ref_distance;
        voice.max_distance = params.max_distance;
        voice.rolloff = params.rolloff;
        voice.send_level = params.send_level;
        voice.occlusion = params.occlusion;
        voice.low_pass_hz = params.low_pass_hz;
        voice.hrtf = params.hrtf;
        voice.curve = params.curve;
        voice.attenuation_curve = params.attenuation_curve;
        voice.cursor = f64::from(params.start_offset.max(0.0)) * f64::from(clip.sample_rate());
        voice.step = f64::from(params.pitch);
    }

    fn apply_command(&mut self, command: AudioCommand) {
        match command {
            AudioCommand::Play {
                source,
                clip_id,
                params,
            } => self.start_voice(source, clip_id, &params),
            AudioCommand::Stop { source } => {
                if let Some(index) = self.find_voice(source) {
                    self.voices[index].state = VoiceState::Stopping;
                }
            }
            AudioCommand::Pause { source, paused } => {
                if let Some(index) = self.find_voice(source) {
                    self.voices[index].state = if paused {
                        VoiceState::Pausing
                    } else {
                        VoiceState::Playing
                    };
                }
            }
            AudioCommand::Seek { source, frame } => {
                if let Some(index) = self.find_voice(source) {
                    self.voices[index].cursor = f64::from(frame);
                }
            }
            AudioCommand::SetGain { source, gain_db } => {
                if let Some(index) = self.find_voice(source) {
                    self.voices[index].gain_db = gain_db;
                }
            }
            AudioCommand::SetPitch { source, pitch } => {
                if let Some(index) = self.find_voice(source) {
                    self.voices[index].pitch = pitch;
                }
            }
            AudioCommand::SetLoop { source, loop_ } => {
                if let Some(index) = self.find_voice(source) {
                    self.voices[index].loop_ = loop_;
                }
            }
            AudioCommand::SetBusGain { bus, gain } => {
                self.bus_graph
                    .set_bus_gain(audio_bus_graph_index(bus), gain);
            }
            AudioCommand::SetBusMute { bus, mute } => {
                self.bus_graph
                    .set_bus_mute(audio_bus_graph_index(bus), mute);
            }
            AudioCommand::SetBusSolo { bus, solo } => {
                self.bus_graph
                    .set_bus_solo(audio_bus_graph_index(bus), solo);
            }
            AudioCommand::SetBusSend { bus, target, level } => {
                self.bus_graph.set_bus_send(bus, target, level);
            }
            AudioCommand::SetMasterGain { gain } => {
                self.master_gain
                    .store(gain.to_bits(), std::sync::atomic::Ordering::Relaxed);
            }
            AudioCommand::SetMasterSend { level } => {
                self.master_send = level;
            }
            AudioCommand::SetBus { source, bus } => {
                if let Some(index) = self.find_voice(source) {
                    self.voices[index].bus = bus as u8;
                }
            }
            AudioCommand::SetSpatial { source, spatial } => {
                if let Some(index) = self.find_voice(source) {
                    self.voices[index].spatial = spatial;
                }
            }
            AudioCommand::SetListener { listener } => {
                self.listener = listener;
            }
            AudioCommand::SetSourceTransform { source, transform } => {
                if let Some(index) = self.find_voice(source) {
                    self.voices[index].transform = transform;
                }
            }
            AudioCommand::RetireClip { clip_id } => {
                self.retire_pending.push(clip_id);
            }
            AudioCommand::SetVoiceSend { source, level } => {
                if let Some(index) = self.find_voice(source) {
                    self.voices[index].send_level = level;
                }
            }
            AudioCommand::SetOcclusion { source, occlusion } => {
                if let Some(index) = self.find_voice(source) {
                    self.voices[index].occlusion = occlusion;
                }
            }
            AudioCommand::SetLowPass { source, hz } => {
                if let Some(index) = self.find_voice(source) {
                    self.voices[index].low_pass_hz = hz;
                }
            }
            AudioCommand::SetAttenuation {
                source,
                ref_distance,
                max_distance,
                rolloff,
                curve,
                curve_data,
            } => {
                if let Some(index) = self.find_voice(source) {
                    let voice = &mut self.voices[index];
                    voice.ref_distance = ref_distance;
                    voice.max_distance = max_distance;
                    voice.rolloff = rolloff;
                    voice.curve = curve;
                    voice.attenuation_curve = curve_data;
                }
            }
            AudioCommand::SetHrtf { source, hrtf } => {
                if let Some(index) = self.find_voice(source) {
                    self.voices[index].hrtf = hrtf;
                }
            }
            AudioCommand::SetReverbParams { params } => {
                self.bus_graph.set_effect_params(
                    crate::busgraph::kAudioBusGraphReverbReturn,
                    0,
                    params,
                );
            }
        }
    }

    fn drain_commands(&mut self) {
        while let Some(command) = self.commands.pop() {
            self.apply_command(command);
        }
    }

    fn update_targets(&mut self) {
        let forward = self.listener.forward.normalized();
        let mut right = forward.cross(self.listener.up);
        if right.length_squared() < 1e-8 {
            right = Vec3 {
                x: 1.0,
                y: 0.0,
                z: 0.0,
            };
        } else {
            right = right.normalized();
        }
        let listener_gain = db_to_linear(self.listener.gain_db);
        let device_rate = self.config.sample_rate as f32;
        let max_logical = self.config.max_logical_voices as usize;

        for slot in 0..max_logical {
            let clip = match self.clips.get(&self.voices[slot].clip_id).cloned() {
                Some(clip) => clip,
                None => {
                    let voice = &mut self.voices[slot];
                    if voice.state != VoiceState::Free {
                        voice.state = VoiceState::Stopping;
                        if voice.target_left != 0.0 || voice.target_right != 0.0 {
                            voice.target_left = 0.0;
                            voice.target_right = 0.0;
                            voice.fade_remaining = kAudioFadeFrames as f32;
                            voice.step_left = -voice.current_left / kAudioFadeFrames as f32;
                            voice.step_right = -voice.current_right / kAudioFadeFrames as f32;
                        }
                    }
                    continue;
                }
            };
            let voice = &mut self.voices[slot];
            if voice.state == VoiceState::Free {
                continue;
            }
            let base_gain = db_to_linear(voice.gain_db) * listener_gain;
            let spatial_mono = voice.spatial && clip.channels() == 1;
            let mut attenuation = 1.0f32;
            let (mut pan_left, mut pan_right) = (
                std::f32::consts::FRAC_1_SQRT_2,
                std::f32::consts::FRAC_1_SQRT_2,
            );
            let mut ratio = if device_rate > 0.0 {
                clip.sample_rate() as f32 / device_rate
            } else {
                1.0
            };
            if spatial_mono {
                let delta = Vec3 {
                    x: voice.transform.position.x - self.listener.position.x,
                    y: voice.transform.position.y - self.listener.position.y,
                    z: voice.transform.position.z - self.listener.position.z,
                };
                voice.distance = delta.length();
                let mut direction = if voice.distance > 1e-5 {
                    Vec3 {
                        x: delta.x / voice.distance,
                        y: delta.y / voice.distance,
                        z: delta.z / voice.distance,
                    }
                } else {
                    forward
                };
                if direction.length_squared() < 1e-8 {
                    direction = forward;
                }
                attenuation = attenuation_gain_curve_data(
                    voice.distance,
                    voice.ref_distance,
                    voice.max_distance,
                    voice.rolloff,
                    voice.curve,
                    voice.attenuation_curve.as_ref(),
                );
                if voice.curve != AudioAttenuationCurve::Custom
                    && voice.distance >= voice.max_distance
                    && voice.max_distance > voice.ref_distance
                {
                    attenuation = 0.0;
                }
                if voice.hrtf {
                    pan_left = 1.0;
                    pan_right = 1.0;
                } else {
                    let azimuth = source_azimuth(forward, right, direction);
                    let (l, r) = equal_power_pan(azimuth);
                    pan_left = l;
                    pan_right = r;
                }
                let radial =
                    voice.transform.velocity.dot(direction) - self.listener.velocity.dot(direction);
                ratio *= doppler_rate(radial, voice.pitch);
                let rear = (-direction.dot(forward)).clamp(0.0, 1.0);
                let mut cutoff = voice.low_pass_hz.clamp(20.0, 20000.0);
                if self.config.rear_lpf {
                    cutoff = cutoff.min(20000.0 - 17000.0 * rear);
                }
                if voice.occlusion > 0.0 {
                    cutoff = cutoff.min(occlusion_cutoff_hz(voice.occlusion));
                }
                voice.band1_coeff = 0.0;
                voice.band2_coeff = 0.0;
                voice.band_low_gain = 1.0;
                voice.band_mid_gain = 1.0;
                voice.band_high_gain = 1.0;
                if self.config.occlusion_per_band && voice.occlusion > 0.0 {
                    let depth = voice.occlusion.clamp(0.0, 1.0);
                    voice.band1_coeff = (1.0
                        - (-2.0 * std::f32::consts::PI * 500.0 / device_rate).exp())
                    .clamp(0.0, 1.0);
                    voice.band2_coeff = (1.0
                        - (-2.0 * std::f32::consts::PI * 4000.0 / device_rate).exp())
                    .clamp(0.0, 1.0);
                    voice.band_mid_gain = 1.0 - 0.35 * depth;
                    voice.band_high_gain = 1.0 - 0.75 * depth;
                }
                voice.lpf_coeff = if cutoff < 19999.0 {
                    (1.0 - (-2.0 * std::f32::consts::PI * cutoff / device_rate).exp())
                        .clamp(0.0, 1.0)
                } else {
                    1.0
                };
            } else {
                voice.distance = 0.0;
                let cutoff = voice.low_pass_hz.clamp(20.0, 20000.0);
                voice.lpf_coeff = if cutoff < 19999.0 {
                    (1.0 - (-2.0 * std::f32::consts::PI * cutoff / device_rate).exp())
                        .clamp(0.0, 1.0)
                } else {
                    1.0
                };
                ratio *= voice.pitch;
            }
            voice.step = f64::from(ratio);
            let mut target_left = base_gain * attenuation * pan_left;
            let mut target_right = base_gain * attenuation * pan_right;
            if !spatial_mono {
                let scale = if clip.channels() == 1 {
                    std::f32::consts::FRAC_1_SQRT_2
                } else {
                    1.0
                };
                target_left = base_gain * scale;
                target_right = base_gain * scale;
            }
            if voice.state != VoiceState::Playing {
                target_left = 0.0;
                target_right = 0.0;
            } else if !voice.loop_ && clip.frames() > 0 {
                let remaining = clip.frames() as f64 - voice.cursor;
                if remaining <= f64::from(kAudioFadeFrames) {
                    target_left = 0.0;
                    target_right = 0.0;
                }
            }
            let new_left = clamp_finite(target_left, 0.0, 8.0);
            let new_right = clamp_finite(target_right, 0.0, 8.0);
            if new_left != voice.target_left || new_right != voice.target_right {
                voice.target_left = new_left;
                voice.target_right = new_right;
                voice.fade_remaining = kAudioFadeFrames as f32;
                voice.step_left =
                    (voice.target_left - voice.current_left) / kAudioFadeFrames as f32;
                voice.step_right =
                    (voice.target_right - voice.current_right) / kAudioFadeFrames as f32;
            } else if voice.fade_remaining <= 0.0 {
                voice.current_left = voice.target_left;
                voice.current_right = voice.target_right;
            }
        }

        for slot in 0..max_logical {
            let voice = &mut self.voices[slot];
            if !voice.real {
                continue;
            }
            if voice.state == VoiceState::Paused {
                voice.real = false;
                voice.current_left = 0.0;
                voice.current_right = 0.0;
                continue;
            }
            if voice.state == VoiceState::Playing
                && voice.target_left <= 0.0
                && voice.target_right <= 0.0
                && voice_amplitude(voice) <= SILENCE
            {
                voice.real = false;
                voice.current_left = 0.0;
                voice.current_right = 0.0;
            }
        }
        self.rebalance_real_voices();
    }

    fn rebalance_real_voices(&mut self) {
        let max_logical = self.config.max_logical_voices as usize;
        let real_count = self.voices[..max_logical]
            .iter()
            .filter(|voice| voice.real)
            .count() as u32;
        if real_count >= self.config.max_real_voices {
            return;
        }
        let mut candidates: Vec<usize> = (0..max_logical)
            .filter(|&slot| {
                let voice = &self.voices[slot];
                !voice.real
                    && voice.state == VoiceState::Playing
                    && (voice.target_left > 0.0 || voice.target_right > 0.0)
            })
            .collect();
        candidates.sort_by(|&a, &b| {
            let (va, vb) = (&self.voices[a], &self.voices[b]);
            vb.priority
                .cmp(&va.priority)
                .then_with(|| {
                    let ga = va.target_left.max(va.target_right);
                    let gb = vb.target_left.max(vb.target_right);
                    gb.partial_cmp(&ga).unwrap_or(std::cmp::Ordering::Equal)
                })
                .then_with(|| {
                    va.distance
                        .partial_cmp(&vb.distance)
                        .unwrap_or(std::cmp::Ordering::Equal)
                })
                .then_with(|| va.slot.cmp(&vb.slot))
        });
        for (promoted, &slot) in candidates.iter().enumerate() {
            if real_count + promoted as u32 >= self.config.max_real_voices {
                break;
            }
            let voice = &mut self.voices[slot];
            voice.real = true;
            voice.current_left = 0.0;
            voice.current_right = 0.0;
            voice.fade_remaining = kAudioFadeFrames as f32;
        }
    }

    fn render_block(&mut self, frames: u32) {
        let frames_usize = frames as usize;
        self.bus_graph.begin_block(frames);
        for buffer in self.scratch.iter_mut() {
            buffer[..frames_usize * 2].fill(0.0);
        }
        let zone_send = self.zone_send;
        let target_master_send = self.master_send;
        let ramp_seconds = self.config.master_send_ramp_seconds;
        let ramp_coefficient = if ramp_seconds > 0.0 {
            1.0 - (-1.0f32 / (ramp_seconds * self.config.sample_rate as f32)).exp()
        } else {
            1.0
        };
        let mut smoothed_send = if ramp_seconds > 0.0 {
            self.master_send_smoothed
        } else {
            target_master_send
        };

        let max_logical = self.config.max_logical_voices as usize;
        for slot in 0..max_logical {
            let clip = match self.clips.get(&self.voices[slot].clip_id).cloned() {
                Some(clip) => clip,
                None => continue,
            };
            if !self.voices[slot].real
                || matches!(
                    self.voices[slot].state,
                    VoiceState::Free | VoiceState::Paused
                )
            {
                continue;
            }
            let total_frames = clip.frames();
            let loop_begin = u64::from(clip.loop_begin_frame());
            let loop_end_raw = u64::from(clip.loop_end_frame());
            let loop_end = if loop_end_raw == 0 {
                total_frames
            } else {
                loop_end_raw
            };
            let voice_bus = self.voices[slot].bus as usize;
            let graph_bus = audio_bus_graph_index(if voice_bus < kAudioBusCount {
                bus_from_index(voice_bus)
            } else {
                AudioBus::Music
            }) as usize;
            let send_bus = self.bus_graph.bus_send_target(graph_bus as u32) as usize;
            let send_scale = self.voices[slot].send_level.max(zone_send);
            let mut voice_smoothed_send = smoothed_send;
            let mut ended = false;

            for frame in 0..frames_usize {
                if ramp_seconds > 0.0 {
                    voice_smoothed_send +=
                        (target_master_send - voice_smoothed_send) * ramp_coefficient;
                }
                let send_level = send_scale * voice_smoothed_send;
                let voice = &mut self.voices[slot];
                if voice.cursor >= (if voice.loop_ { loop_end } else { total_frames }) as f64 {
                    if voice.loop_ && loop_end > loop_begin + 1 {
                        let span = (loop_end - loop_begin) as f64;
                        voice.cursor =
                            loop_begin as f64 + (voice.cursor - loop_end as f64).rem_euclid(span);
                    } else {
                        ended = true;
                    }
                }
                let (mut sample_left, mut sample_right) = if ended {
                    (voice.last_left, voice.last_right)
                } else {
                    let position = voice.cursor.max(0.0);
                    let first = position as u64;
                    let fraction = (position - first as f64) as f32;
                    let mut second = first + 1;
                    if second >= total_frames {
                        second = if voice.loop_ { loop_begin } else { first };
                    } else if voice.loop_ && second >= loop_end {
                        second = loop_begin;
                    }
                    match (clip.read_frame(first), clip.read_frame(second)) {
                        (Some((l0, r0)), Some((l1, r1))) => {
                            (l0 + (l1 - l0) * fraction, r0 + (r1 - r0) * fraction)
                        }
                        (Some((l0, r0)), None) => (l0, r0),
                        _ => {
                            ended = true;
                            (voice.last_left, voice.last_right)
                        }
                    }
                };
                if voice.lpf_coeff < 0.99999 {
                    voice.lpf_left += voice.lpf_coeff * (sample_left - voice.lpf_left);
                    voice.lpf_right += voice.lpf_coeff * (sample_right - voice.lpf_right);
                    sample_left = voice.lpf_left;
                    sample_right = voice.lpf_right;
                }
                if voice.band1_coeff > 0.0 {
                    voice.band1_left += voice.band1_coeff * (sample_left - voice.band1_left);
                    voice.band1_right += voice.band1_coeff * (sample_right - voice.band1_right);
                    voice.band2_left += voice.band2_coeff * (sample_left - voice.band2_left);
                    voice.band2_right += voice.band2_coeff * (sample_right - voice.band2_right);
                    let low_left = voice.band1_left;
                    let low_right = voice.band1_right;
                    let mid_left = voice.band2_left - low_left;
                    let mid_right = voice.band2_right - low_right;
                    let high_left = sample_left - voice.band2_left;
                    let high_right = sample_right - voice.band2_right;
                    sample_left = low_left * voice.band_low_gain
                        + mid_left * voice.band_mid_gain
                        + high_left * voice.band_high_gain;
                    sample_right = low_right * voice.band_low_gain
                        + mid_right * voice.band_mid_gain
                        + high_right * voice.band_high_gain;
                }
                if !ended {
                    voice.last_left = sample_left;
                    voice.last_right = sample_right;
                }
                let out_index = frame * 2;
                let out_left = sample_left * voice.current_left;
                let out_right = sample_right * voice.current_right;
                self.scratch[graph_bus][out_index] += out_left;
                self.scratch[graph_bus][out_index + 1] += out_right;
                if send_bus < kAudioBusGraphCount && send_level > 0.0 {
                    self.scratch[send_bus][out_index] += out_left * send_level;
                    self.scratch[send_bus][out_index + 1] += out_right * send_level;
                }
                voice.current_left += voice.step_left;
                voice.current_right += voice.step_right;
                if voice.fade_remaining > 1.0 {
                    voice.fade_remaining -= 1.0;
                } else {
                    voice.fade_remaining = 0.0;
                    voice.current_left = voice.target_left;
                    voice.current_right = voice.target_right;
                }
                voice.cursor += voice.step;
                if ended && voice.current_left <= SILENCE && voice.current_right <= SILENCE {
                    break;
                }
            }

            let voice = &mut self.voices[slot];
            let amplitude = voice_amplitude(voice);
            if voice.state == VoiceState::Pausing && amplitude <= SILENCE {
                voice.state = VoiceState::Paused;
                voice.real = false;
            } else if (voice.state == VoiceState::Stopping
                || (voice.state == VoiceState::Playing && ended))
                && amplitude <= SILENCE
            {
                self.free_voice(slot, true);
            }
        }

        if ramp_seconds > 0.0 {
            for _ in 0..frames {
                smoothed_send += (target_master_send - smoothed_send) * ramp_coefficient;
            }
        } else {
            smoothed_send = target_master_send;
        }
        self.master_send_smoothed = smoothed_send;
        if ramp_seconds > 0.0 {
            self.bus_graph.set_send_scale(smoothed_send);
        }

        // Accumulate voice scratch into the graph inputs, then process the graph.
        for bus in 0..kAudioBusGraphCount {
            if let Some(input) = self.bus_graph.input_mut(bus as u32) {
                for (dst, src) in input[..frames_usize * 2]
                    .iter_mut()
                    .zip(self.scratch[bus][..frames_usize * 2].iter())
                {
                    *dst += *src;
                }
            }
        }
        self.bus_graph.process(frames);
    }

    fn publish_stats(&self, frames_rendered: u64, callback_ms: f32, dsp_ms: f32) {
        let mut logical = 0u32;
        let mut real = 0u32;
        let mut active = 0u32;
        let mut hrtf = 0u32;
        for voice in self
            .voices
            .iter()
            .take(self.config.max_logical_voices as usize)
        {
            if voice.state == VoiceState::Free {
                continue;
            }
            logical += 1;
            if voice.real {
                real += 1;
                if voice.state == VoiceState::Playing {
                    active += 1;
                }
                if voice.hrtf {
                    hrtf += 1;
                }
            }
        }
        let mut bus_peak_db = [0.0f32; kAudioBusCount];
        let mut bus_gain = [0.0f32; kAudioBusCount];
        for bus in 0..kAudioBusCount {
            let graph_bus = audio_bus_graph_index(bus_from_index(bus));
            bus_peak_db[bus] = linear_to_db(self.bus_graph.last_peak(graph_bus));
            bus_gain[bus] = self.bus_graph.effective_gain(graph_bus);
        }
        self.stats.publish(&AudioStatsSnapshot {
            logical_voices: logical,
            real_voices: real,
            virtual_voices: logical.saturating_sub(real),
            active_voices: active,
            underruns: 0,
            frames_rendered,
            callback_ms_last: callback_ms,
            callback_ms_p50: callback_ms,
            callback_ms_p99: callback_ms,
            callback_ms_peak: callback_ms,
            bus_peak_db,
            bus_gain,
            dsp_ms_last: dsp_ms,
            dsp_ms_peak: dsp_ms,
            effect_nodes: self.bus_graph.effect_nodes_active(),
            hrtf_voices: hrtf,
            resident_bytes: self
                .clips
                .values()
                .map(|clip| clip.resident_bytes() as u32)
                .sum(),
            stream_bytes: 0,
            device_sample_rate: self.config.sample_rate,
            period_frames: 480,
            device_lost: self.stats.device_lost(),
        });
    }

    pub fn process(&mut self, interleaved: &mut [f32]) -> bool {
        let frames_total = interleaved.len() / 2;
        self.drain_commands();
        self.processed_blocks += 1;
        self.update_targets();

        let mut offset = 0usize;
        while offset < frames_total {
            let block = (frames_total - offset).min(self.config.max_block_frames as usize);
            self.render_block(block as u32);
            let master = self.bus_graph.output()[..block * 2].to_vec();
            let master_gain = self.master_gain();
            for index in 0..block * 2 {
                interleaved[(offset * 2) + index] =
                    flush_denormal(soft_clip(master[index] * master_gain));
            }
            if self.loudness_enabled {
                let chunk = interleaved[offset * 2..(offset + block) * 2].to_vec();
                self.loudness.tap(&chunk);
            }
            offset += block;
            self.frames_rendered += block as u64;
        }

        // Retired clips leave once no voice references them.
        let mut still_referenced = Vec::new();
        for clip_id in std::mem::take(&mut self.retire_pending) {
            let referenced = self
                .voices
                .iter()
                .any(|voice| voice.state != VoiceState::Free && voice.clip_id == clip_id);
            if referenced {
                still_referenced.push(clip_id);
            } else if self.clips.remove(&clip_id).is_some() {
                self.emit(AudioEvent {
                    kind: AudioEventKind::ClipRetired,
                    slot: 0,
                    source: 0,
                    clip_id,
                });
            }
        }
        self.retire_pending = still_referenced;
        self.publish_stats(self.frames_rendered, 0.0, 0.0);
        true
    }
}

fn bus_from_index(index: usize) -> AudioBus {
    match index {
        0 => AudioBus::Music,
        1 => AudioBus::Sfx,
        2 => AudioBus::Ui,
        3 => AudioBus::Ambient,
        _ => AudioBus::Voice,
    }
}
