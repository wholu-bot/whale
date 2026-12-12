//! AudioSystem core, ported (structure) from `AudioSystem.h/.cpp`: the
//! bridge between authored sources and the realtime mixer. The C++
//! system reads ECS components from a `Scene` each PostPhysics update;
//! this port takes per-frame snapshots of the same authored data, keeps
//! the same runtime tracking (load attempt latch, started/playing state,
//! orphan cleanup, completion delegates fed by mixer VoiceEnded events,
//! listener priority selection, reverb-zone selection, occlusion trace
//! counters and loudness polling) and drives the same mixer commands.

use crate::loudness::{LoudnessAccumulator, LoudnessBlockEvent, LoudnessConfig, LoudnessStats};
use crate::mixer::{AudioEventKind, AudioMixer};
use crate::types::{AudioBus, AudioListener, AudioPlayParams, AudioStatsSnapshot, Vec3};
use std::collections::HashMap;
use std::sync::atomic::{AtomicU64, Ordering};

pub type AudioSourceId = u64;
pub const K_INVALID_AUDIO_SOURCE_ID: AudioSourceId = 0;
pub const K_COMPONENTLESS_AUDIO_ID_BASE: AudioSourceId = 0x8000_0000_0000_0000;

static COMPONENTLESS_COUNTER: AtomicU64 = AtomicU64::new(K_COMPONENTLESS_AUDIO_ID_BASE);

pub fn create_componentless_audio_id() -> AudioSourceId {
    loop {
        let next = COMPONENTLESS_COUNTER.fetch_add(1, Ordering::Relaxed);
        if next >= K_COMPONENTLESS_AUDIO_ID_BASE {
            return next;
        }
    }
}
pub fn is_componentless_audio_id(id: AudioSourceId) -> bool {
    id >= K_COMPONENTLESS_AUDIO_ID_BASE
}

#[derive(Clone, Debug)]
pub struct AuthoredSource {
    pub clip_uri: String,
    pub bus: AudioBus,
    pub gain_db: f32,
    pub pitch: f32,
    pub loop_: bool,
    pub play_on_awake: bool,
    pub spatial: bool,
    pub ref_distance: f32,
    pub max_distance: f32,
    pub rolloff: f32,
    pub start_offset: f32,
    pub hrtf: bool,
}
impl Default for AuthoredSource {
    fn default() -> Self {
        Self {
            clip_uri: String::new(),
            bus: AudioBus::Sfx,
            gain_db: 0.0,
            pitch: 1.0,
            loop_: false,
            play_on_awake: false,
            spatial: true,
            ref_distance: 1.0,
            max_distance: 30.0,
            rolloff: 1.0,
            start_offset: 0.0,
            hrtf: false,
        }
    }
}
impl AuthoredSource {
    pub fn to_params(&self) -> AudioPlayParams {
        AudioPlayParams {
            bus: self.bus,
            gain_db: self.gain_db,
            pitch: self.pitch,
            ref_distance: self.ref_distance,
            max_distance: self.max_distance,
            rolloff: self.rolloff,
            start_offset: self.start_offset,
            loop_: self.loop_,
            spatial: self.spatial,
            hrtf: self.hrtf,
            ..AudioPlayParams::default()
        }
    }
}

#[derive(Clone, Debug)]
pub struct SourceSnapshot {
    pub entity: u32,
    pub source: AuthoredSource,
    pub position: Vec3,
    pub velocity: Vec3,
}

#[derive(Clone, Debug)]
pub struct ListenerCandidate {
    pub entity: u32,
    pub position: Vec3,
    pub forward: Vec3,
    pub up: Vec3,
    pub velocity: Vec3,
    pub gain_db: f32,
    pub priority: i32,
    pub active: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ReverbZoneShape {
    Sphere = 0,
    Box = 1,
}
#[derive(Clone, Copy, Debug)]
pub struct ReverbZoneAuthored {
    pub shape: ReverbZoneShape,
    pub center: Vec3,
    pub half_extents: Vec3,
    pub radius: f32,
    pub inner_fade: f32,
    pub send_level: f32,
    pub room_size: f32,
    pub damping: f32,
    pub width: f32,
    pub priority: i32,
    pub enabled: bool,
}
impl Default for ReverbZoneAuthored {
    fn default() -> Self {
        Self {
            shape: ReverbZoneShape::Sphere,
            center: Vec3::zero(),
            half_extents: Vec3::new(10.0, 4.0, 10.0),
            radius: 10.0,
            inner_fade: 0.25,
            send_level: 0.35,
            room_size: 0.6,
            damping: 0.45,
            width: 0.8,
            priority: 0,
            enabled: true,
        }
    }
}
impl ReverbZoneAuthored {
    pub fn containment(&self, point: Vec3) -> f32 {
        let rel = Vec3::new(
            point.x - self.center.x,
            point.y - self.center.y,
            point.z - self.center.z,
        );
        match self.shape {
            ReverbZoneShape::Sphere => {
                if self.radius <= 0.0 {
                    return 0.0;
                }
                let d = rel.length();
                let fade_start = self.radius * (1.0 - self.inner_fade.clamp(0.0, 1.0));
                if d <= fade_start {
                    1.0
                } else if d >= self.radius {
                    0.0
                } else {
                    (self.radius - d) / (self.radius - fade_start).max(1e-6)
                }
            }
            ReverbZoneShape::Box => {
                let he = self.half_extents;
                let fade = self.inner_fade.clamp(0.0, 1.0);
                let inner = Vec3::new(
                    he.x * (1.0 - fade),
                    he.y * (1.0 - fade),
                    he.z * (1.0 - fade),
                );
                if rel.x.abs() > he.x || rel.y.abs() > he.y || rel.z.abs() > he.z {
                    return 0.0;
                }
                let over = [
                    (rel.x.abs() - inner.x).max(0.0) / (he.x * fade).max(1e-6),
                    (rel.y.abs() - inner.y).max(0.0) / (he.y * fade).max(1e-6),
                    (rel.z.abs() - inner.z).max(0.0) / (he.z * fade).max(1e-6),
                ];
                (1.0 - over.iter().cloned().fold(0.0f32, f32::max)).clamp(0.0, 1.0)
            }
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct OcclusionTraceSettings {
    pub enabled: bool,
    pub max_distance: f32,
}

pub type OcclusionFn = Box<dyn Fn(Vec3, Vec3) -> f32>;
pub type CompletionDelegate = Box<dyn Fn(AudioSourceId, bool)>;

#[derive(Clone, Debug)]
struct SourceRuntime {
    uri: String,
    clip_id: u64,
    load_attempted: bool,
    started: bool,
    playing: bool,
    ended: bool,
    last_gain_db: f32,
    last_pitch: f32,
    last_bus: AudioBus,
    occlusion: f32,
}

pub struct AudioSystemCore {
    mixer: AudioMixer,
    clips: HashMap<String, u64>,
    runtimes: HashMap<u64, SourceRuntime>,
    external_listener: AudioListener,
    has_external_listener: bool,
    completion_registry: HashMap<AudioSourceId, (u64, CompletionDelegate)>,
    next_completion_token: u64,
    loudness_accumulator: LoudnessAccumulator,
    occlusion_settings: OcclusionTraceSettings,
    traces_last_update: u32,
    occluded_last_update: u32,
    active_reverb_zone: u32,
    zone_send: f32,
    deferred_seek_streams_installed: u64,
}
impl AudioSystemCore {
    pub fn new(mixer: AudioMixer) -> Self {
        Self {
            mixer,
            clips: HashMap::new(),
            runtimes: HashMap::new(),
            external_listener: AudioListener::default(),
            has_external_listener: false,
            completion_registry: HashMap::new(),
            next_completion_token: 1,
            loudness_accumulator: LoudnessAccumulator::new(),
            occlusion_settings: OcclusionTraceSettings {
                enabled: false,
                max_distance: 100.0,
            },
            traces_last_update: 0,
            occluded_last_update: 0,
            active_reverb_zone: 0,
            zone_send: 0.0,
            deferred_seek_streams_installed: 0,
        }
    }
    pub fn mixer(&mut self) -> &mut AudioMixer {
        &mut self.mixer
    }
    pub fn mixer_ref(&self) -> &AudioMixer {
        &self.mixer
    }
    pub fn register_clip(&mut self, uri: &str, clip: crate::clip::AudioClip) -> u64 {
        let id = self.mixer.add_clip(clip);
        self.clips.insert(uri.to_string(), id);
        id
    }
    pub fn set_listener(&mut self, listener: AudioListener) {
        self.external_listener = listener;
        self.has_external_listener = true;
    }
    pub fn set_occlusion_trace_settings(&mut self, settings: OcclusionTraceSettings) {
        self.occlusion_settings = settings;
    }
    pub fn occlusion_trace_settings(&self) -> OcclusionTraceSettings {
        self.occlusion_settings
    }
    pub fn occlusion_traces_last_update(&self) -> u32 {
        self.traces_last_update
    }
    pub fn occluded_sources_last_update(&self) -> u32 {
        self.occluded_last_update
    }
    pub fn source_occlusion(&self, entity: u32) -> f32 {
        self.runtimes
            .get(&(entity as u64))
            .map(|r| r.occlusion)
            .unwrap_or(0.0)
    }
    pub fn active_reverb_zone(&self) -> u32 {
        self.active_reverb_zone
    }
    pub fn reverb_zone_send(&self) -> f32 {
        self.zone_send
    }
    pub fn tracked_sources(&self) -> usize {
        self.runtimes.len()
    }
    pub fn stats(&self) -> AudioStatsSnapshot {
        self.mixer.stats()
    }
    pub fn deferred_seek_streams_installed(&self) -> u64 {
        self.deferred_seek_streams_installed
    }
    pub fn deferred_seek_policy_installed(&self) -> bool {
        self.deferred_seek_streams_installed > 0
    }

    pub fn enable_loudness_monitor(&mut self, config: Option<LoudnessConfig>) {
        self.mixer.enable_loudness_monitor(config);
    }
    pub fn disable_loudness_monitor(&mut self) {
        self.mixer.disable_loudness_monitor();
    }
    pub fn loudness_monitor_enabled(&self) -> bool {
        self.mixer.loudness_monitor_enabled()
    }
    pub fn poll_loudness_stats(&mut self) -> LoudnessStats {
        if self.mixer.loudness_monitor_enabled() {
            let mut blocks = [LoudnessBlockEvent::default(); 8];
            loop {
                let n = self.mixer.drain_loudness_blocks(&mut blocks);
                if n == 0 {
                    break;
                }
                for b in &blocks[..n] {
                    self.loudness_accumulator.push(b);
                }
                if n < blocks.len() {
                    break;
                }
            }
        }
        *self.loudness_accumulator.stats()
    }

    pub fn register_on_sound_complete(
        &mut self,
        id: AudioSourceId,
        delegate: impl Fn(AudioSourceId, bool) + 'static,
    ) -> u64 {
        if id == K_INVALID_AUDIO_SOURCE_ID || self.completion_registry.contains_key(&id) {
            return 0;
        }
        let token = self.next_completion_token;
        self.next_completion_token += 1;
        self.completion_registry
            .insert(id, (token, Box::new(delegate)));
        token
    }
    pub fn unregister_on_sound_complete(&mut self, id: AudioSourceId) -> bool {
        self.completion_registry.remove(&id).is_some()
    }
    pub fn completion_registrations(&self) -> usize {
        self.completion_registry.len()
    }
    fn deliver_completion(&mut self, id: AudioSourceId) {
        if let Some((_, delegate)) = self.completion_registry.get(&id) {
            delegate(id, false);
        }
    }

    pub fn play_componentless(&mut self, uri: &str, params: AudioPlayParams) -> AudioSourceId {
        let Some(&clip_id) = self.clips.get(uri) else {
            return K_INVALID_AUDIO_SOURCE_ID;
        };
        let id = create_componentless_audio_id();
        if self.mixer.play(id, clip_id, params) {
            self.runtimes.insert(
                id,
                SourceRuntime {
                    uri: uri.to_string(),
                    clip_id,
                    load_attempted: true,
                    started: true,
                    playing: true,
                    ended: false,
                    last_gain_db: 0.0,
                    last_pitch: 1.0,
                    last_bus: params.bus,
                    occlusion: 0.0,
                },
            );
            id
        } else {
            K_INVALID_AUDIO_SOURCE_ID
        }
    }
    pub fn stop_componentless(&mut self, id: AudioSourceId) -> bool {
        if self.runtimes.remove(&id).is_some() {
            self.mixer.stop(id);
            true
        } else {
            false
        }
    }

    fn pick_listener(&self, candidates: &[ListenerCandidate]) -> Option<AudioListener> {
        // Highest priority wins; ties go to the lowest entity index.
        candidates
            .iter()
            .filter(|c| c.active)
            .min_by(|a, b| {
                b.priority
                    .cmp(&a.priority)
                    .then_with(|| a.entity.cmp(&b.entity))
            })
            .map(|c| AudioListener {
                position: c.position,
                forward: c.forward,
                up: c.up,
                velocity: c.velocity,
                gain_db: c.gain_db,
            })
    }

    pub fn update(
        &mut self,
        listener_candidates: &[ListenerCandidate],
        sources: &[SourceSnapshot],
        zones: &[(u32, ReverbZoneAuthored)],
        occlusion: Option<&OcclusionFn>,
    ) {
        // Listener: ECS candidate wins over the external one.
        let listener = self
            .pick_listener(listener_candidates)
            .or(if self.has_external_listener {
                Some(self.external_listener)
            } else {
                None
            });
        if let Some(listener) = &listener {
            self.mixer.set_listener(*listener);
        }
        let listener_position = listener
            .as_ref()
            .map(|l| l.position)
            .unwrap_or_else(Vec3::zero);

        // Reverb zone: highest priority enabled zone containing the listener.
        let mut best_zone: Option<(u32, f32, &ReverbZoneAuthored)> = None;
        for (entity, zone) in zones {
            if !zone.enabled {
                continue;
            }
            let factor = zone.containment(listener_position);
            if factor <= 0.0 {
                continue;
            }
            let better = match best_zone {
                None => true,
                Some((best_entity, _, best_zone_ref)) => {
                    zone.priority > best_zone_ref.priority
                        || (zone.priority == best_zone_ref.priority && *entity < best_entity)
                }
            };
            if better {
                best_zone = Some((*entity, factor, zone));
            }
        }
        match best_zone {
            Some((entity, factor, zone)) => {
                self.active_reverb_zone = entity;
                self.zone_send = zone.send_level * factor;
            }
            None => {
                self.active_reverb_zone = 0;
                self.zone_send = 0.0;
            }
        }
        self.mixer.set_reverb_zone_send(self.zone_send);

        self.drain_events();

        let mut traces = 0u32;
        let mut occluded = 0u32;
        let present: std::collections::HashSet<u64> =
            sources.iter().map(|s| s.entity as u64).collect();

        for snapshot in sources {
            let id = snapshot.entity as u64;
            let rt = self.runtimes.entry(id).or_insert_with(|| SourceRuntime {
                uri: snapshot.source.clip_uri.clone(),
                clip_id: 0,
                load_attempted: false,
                started: false,
                playing: false,
                ended: false,
                last_gain_db: 0.0,
                last_pitch: 1.0,
                last_bus: snapshot.source.bus,
                occlusion: 0.0,
            });
            if rt.uri != snapshot.source.clip_uri {
                // Uri changed: stop the old voice and reload on next pass.
                if rt.started {
                    self.mixer.stop(id);
                    rt.started = false;
                    rt.playing = false;
                }
                rt.uri = snapshot.source.clip_uri.clone();
                rt.load_attempted = false;
                rt.clip_id = 0;
                rt.ended = false;
            }
            if !rt.load_attempted {
                rt.load_attempted = true;
                rt.clip_id = self.clips.get(&rt.uri).copied().unwrap_or(0);
            }
            if rt.clip_id != 0 && snapshot.source.play_on_awake && !rt.started && !rt.ended {
                let mut params = snapshot.source.to_params();
                params.start_offset = snapshot.source.start_offset;
                if self.mixer.play(id, rt.clip_id, params) {
                    rt.started = true;
                    rt.playing = true;
                    rt.last_gain_db = snapshot.source.gain_db;
                    rt.last_pitch = snapshot.source.pitch;
                    rt.last_bus = snapshot.source.bus;
                    self.mixer
                        .set_transform(id, snapshot.position, snapshot.velocity);
                }
            }
            if rt.started && rt.playing {
                self.mixer
                    .set_transform(id, snapshot.position, snapshot.velocity);
                if (rt.last_gain_db - snapshot.source.gain_db).abs() > 1e-6 {
                    self.mixer.set_gain(id, snapshot.source.gain_db);
                    rt.last_gain_db = snapshot.source.gain_db;
                }
                if (rt.last_pitch - snapshot.source.pitch).abs() > 1e-6 {
                    self.mixer.set_pitch(id, snapshot.source.pitch);
                    rt.last_pitch = snapshot.source.pitch;
                }
                if rt.last_bus != snapshot.source.bus {
                    self.mixer.set_bus(id, snapshot.source.bus);
                    rt.last_bus = snapshot.source.bus;
                }
                if self.occlusion_settings.enabled {
                    if let Some(trace) = occlusion {
                        if snapshot.position.distance(listener_position)
                            <= self.occlusion_settings.max_distance
                        {
                            traces += 1;
                            let occ = trace(listener_position, snapshot.position).clamp(0.0, 1.0);
                            if occ > 0.01 {
                                occluded += 1;
                            }
                            if (rt.occlusion - occ).abs() > 1e-4 {
                                self.mixer.set_occlusion(id, occ);
                                rt.occlusion = occ;
                            }
                        }
                    }
                }
            }
        }

        // Orphan cleanup: sources that vanished stop and complete.
        let orphans: Vec<u64> = self
            .runtimes
            .keys()
            .copied()
            .filter(|id| !is_componentless_audio_id(*id) && !present.contains(id))
            .collect();
        for id in orphans {
            if let Some(rt) = self.runtimes.remove(&id) {
                if rt.started {
                    self.mixer.stop(id);
                }
            }
            self.deliver_completion(id);
        }
        self.traces_last_update = traces;
        self.occluded_last_update = occluded;
        self.drain_events();
    }

    fn drain_events(&mut self) {
        while let Some(event) = self.mixer.poll_event() {
            if event.kind == AudioEventKind::VoiceEnded {
                let id = event.source;
                if let Some(rt) = self.runtimes.get_mut(&id) {
                    rt.playing = false;
                    rt.started = false;
                    rt.ended = true;
                }
                self.deliver_completion(id);
            }
        }
    }

    pub fn shutdown(&mut self) {
        let ids: Vec<u64> = self.runtimes.keys().copied().collect();
        for id in ids {
            self.mixer.stop(id);
        }
        self.runtimes.clear();
    }
}
