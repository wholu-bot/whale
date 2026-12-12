//! Audio device boundary, ported from `AudioDevice.h/.cpp`:
//! the `IAudioDevice` contract, the deterministic null device, the
//! render-thread generation guard, and the device health watchdog.
//!
//! The C++ miniaudio backend stays behind the trait: this port
//! implements the null device and the backend-selection/fallback
//! policy. A hardware backend plugs in from outside this crate
//! (e.g. via cpal/miniaudio FFI) without changing callers.

use crate::mixer::AudioMixer;
use crate::types::{kAudioChannels, kAudioSampleRate};
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};

pub const K_AUDIO_BACKENDS: &[&str] = &[
    "wasapi",
    "dsound",
    "winmm",
    "coreaudio",
    "sndio",
    "audio4",
    "oss",
    "pulseaudio",
    "alsa",
    "jack",
    "aaudio",
    "opensl",
    "webaudio",
    "null",
];

#[must_use]
pub fn parse_audio_backend(name: &str) -> Option<&'static str> {
    K_AUDIO_BACKENDS
        .iter()
        .find(|&&candidate| candidate == name)
        .copied()
}

fn requested_audio_backend(config: &AudioDeviceConfig) -> String {
    if let Some(backend) = &config.backend {
        if !backend.is_empty() {
            return backend.clone();
        }
    }
    std::env::var("WHALE_AUDIO_BACKEND").unwrap_or_default()
}

// ---- Render generation guard ----

static GUARD_ENABLED: AtomicBool = AtomicBool::new(false);
static GENERATION: AtomicU64 = AtomicU64::new(0);
static BUMPS: AtomicU64 = AtomicU64::new(0);
static STALE_CALLBACKS: AtomicU64 = AtomicU64::new(0);
static ACCEPTED_CALLBACKS: AtomicU64 = AtomicU64::new(0);
static LAST_CAPTURED: AtomicU64 = AtomicU64::new(0);

pub fn set_audio_render_generation_guard(enabled: bool) {
    GUARD_ENABLED.store(enabled, Ordering::Release);
}
#[must_use]
pub fn audio_render_generation_guard_enabled() -> bool {
    GUARD_ENABLED.load(Ordering::Acquire)
}
#[must_use]
pub fn audio_render_generation() -> u64 {
    GENERATION.load(Ordering::Acquire)
}
pub fn bump_render_generation() -> u64 {
    let generation = GENERATION.fetch_add(1, Ordering::AcqRel) + 1;
    BUMPS.fetch_add(1, Ordering::Relaxed);
    generation
}
fn capture_render_generation(generation: u64) {
    LAST_CAPTURED.store(generation, Ordering::Release);
}
fn generation_is_current(captured: u64) -> bool {
    captured == GENERATION.load(Ordering::Acquire)
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct AudioRenderGenerationStats {
    pub bumps: u64,
    pub stale_callbacks: u64,
    pub accepted_callbacks: u64,
    pub last_captured_generation: u64,
}

#[must_use]
pub fn audio_render_generation_stats() -> AudioRenderGenerationStats {
    AudioRenderGenerationStats {
        bumps: BUMPS.load(Ordering::Relaxed),
        stale_callbacks: STALE_CALLBACKS.load(Ordering::Relaxed),
        accepted_callbacks: ACCEPTED_CALLBACKS.load(Ordering::Relaxed),
        last_captured_generation: LAST_CAPTURED.load(Ordering::Relaxed),
    }
}
pub fn reset_audio_render_generation_stats() {
    BUMPS.store(0, Ordering::Relaxed);
    STALE_CALLBACKS.store(0, Ordering::Relaxed);
    ACCEPTED_CALLBACKS.store(0, Ordering::Relaxed);
    LAST_CAPTURED.store(0, Ordering::Relaxed);
}

// ---- Device health watchdog ----

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum AudioDeviceHealthReason {
    #[default]
    Healthy = 0,
    Stall = 1,
    SilentOutput = 2,
    DeviceLost = 3,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct AudioDeviceHealthStats {
    pub reason: AudioDeviceHealthReason,
    pub render_heartbeats: u64,
    pub polls: u64,
    pub stalls: u64,
    pub silent_blocks: u64,
    pub device_losses: u64,
    pub silent_frames: u64,
    pub nonzero_frames: u64,
}

static WATCHDOG_ENABLED: AtomicBool = AtomicBool::new(false);
static HEALTH_HEARTBEAT: AtomicU64 = AtomicU64::new(0);
static HEALTH_POLLS: AtomicU64 = AtomicU64::new(0);
static HEALTH_STALLS: AtomicU64 = AtomicU64::new(0);
static HEALTH_SILENT_BLOCKS: AtomicU64 = AtomicU64::new(0);
static HEALTH_DEVICE_LOSSES: AtomicU64 = AtomicU64::new(0);
static HEALTH_SILENT_FRAMES: AtomicU64 = AtomicU64::new(0);
static HEALTH_NONZERO_FRAMES: AtomicU64 = AtomicU64::new(0);
static HEALTH_REASON: AtomicU32 = AtomicU32::new(0);
static HEALTH_LAST_SEEN: AtomicU64 = AtomicU64::new(0);

fn latch_health_reason(reason: AudioDeviceHealthReason) {
    // First failure wins: only transition Healthy -> reason.
    #[allow(deprecated)]
    let _ = HEALTH_REASON.fetch_update(Ordering::AcqRel, Ordering::Relaxed, |current| {
        if current == AudioDeviceHealthReason::Healthy as u32 {
            Some(reason as u32)
        } else {
            None
        }
    });
}

pub fn set_audio_device_health_watchdog(enabled: bool) {
    WATCHDOG_ENABLED.store(enabled, Ordering::Release);
}
#[must_use]
pub fn audio_device_health_watchdog_enabled() -> bool {
    WATCHDOG_ENABLED.load(Ordering::Acquire)
}

pub fn report_audio_device_health(accepted: bool, rendered_silence: bool, frames: u32) {
    if !accepted {
        return;
    }
    HEALTH_HEARTBEAT.fetch_add(1, Ordering::Relaxed);
    if rendered_silence {
        HEALTH_SILENT_BLOCKS.fetch_add(1, Ordering::Relaxed);
        HEALTH_SILENT_FRAMES.fetch_add(u64::from(frames), Ordering::Relaxed);
        if WATCHDOG_ENABLED.load(Ordering::Relaxed) {
            latch_health_reason(AudioDeviceHealthReason::SilentOutput);
        }
    } else if frames > 0 {
        HEALTH_NONZERO_FRAMES.fetch_add(u64::from(frames), Ordering::Relaxed);
    }
}

pub fn report_audio_device_loss() {
    HEALTH_DEVICE_LOSSES.fetch_add(1, Ordering::Relaxed);
    if WATCHDOG_ENABLED.load(Ordering::Relaxed) {
        latch_health_reason(AudioDeviceHealthReason::DeviceLost);
    }
}

#[must_use]
pub fn poll_audio_device_health() -> AudioDeviceHealthReason {
    if !WATCHDOG_ENABLED.load(Ordering::Acquire) {
        return AudioDeviceHealthReason::Healthy;
    }
    HEALTH_POLLS.fetch_add(1, Ordering::Relaxed);
    let seen = HEALTH_HEARTBEAT.load(Ordering::Acquire);
    if seen == HEALTH_LAST_SEEN.load(Ordering::Relaxed) {
        HEALTH_STALLS.fetch_add(1, Ordering::Relaxed);
        latch_health_reason(AudioDeviceHealthReason::Stall);
    }
    HEALTH_LAST_SEEN.store(seen, Ordering::Relaxed);
    match HEALTH_REASON.load(Ordering::Acquire) {
        1 => AudioDeviceHealthReason::Stall,
        2 => AudioDeviceHealthReason::SilentOutput,
        3 => AudioDeviceHealthReason::DeviceLost,
        _ => AudioDeviceHealthReason::Healthy,
    }
}

#[must_use]
pub fn audio_device_health_stats() -> AudioDeviceHealthStats {
    AudioDeviceHealthStats {
        reason: match HEALTH_REASON.load(Ordering::Acquire) {
            1 => AudioDeviceHealthReason::Stall,
            2 => AudioDeviceHealthReason::SilentOutput,
            3 => AudioDeviceHealthReason::DeviceLost,
            _ => AudioDeviceHealthReason::Healthy,
        },
        render_heartbeats: HEALTH_HEARTBEAT.load(Ordering::Relaxed),
        polls: HEALTH_POLLS.load(Ordering::Relaxed),
        stalls: HEALTH_STALLS.load(Ordering::Relaxed),
        silent_blocks: HEALTH_SILENT_BLOCKS.load(Ordering::Relaxed),
        device_losses: HEALTH_DEVICE_LOSSES.load(Ordering::Relaxed),
        silent_frames: HEALTH_SILENT_FRAMES.load(Ordering::Relaxed),
        nonzero_frames: HEALTH_NONZERO_FRAMES.load(Ordering::Relaxed),
    }
}

pub fn reset_audio_device_health_stats() {
    HEALTH_HEARTBEAT.store(0, Ordering::Relaxed);
    HEALTH_POLLS.store(0, Ordering::Relaxed);
    HEALTH_STALLS.store(0, Ordering::Relaxed);
    HEALTH_SILENT_BLOCKS.store(0, Ordering::Relaxed);
    HEALTH_DEVICE_LOSSES.store(0, Ordering::Relaxed);
    HEALTH_SILENT_FRAMES.store(0, Ordering::Relaxed);
    HEALTH_NONZERO_FRAMES.store(0, Ordering::Relaxed);
    HEALTH_LAST_SEEN.store(0, Ordering::Relaxed);
    HEALTH_REASON.store(0, Ordering::Release);
}

fn block_is_silent(interleaved: &[f32]) -> bool {
    interleaved.iter().all(|&sample| sample == 0.0)
}

const K_GUARD_CHUNK_FRAMES: usize = 2048;

/// Shared guarded render body (real callback and test drive).
pub fn guarded_render(mixer: &mut AudioMixer, interleaved: &mut [f32], captured: u64) -> bool {
    let frames = interleaved.len() / kAudioChannels as usize;
    if !GUARD_ENABLED.load(Ordering::Acquire) {
        let rendered = mixer.process(interleaved);
        ACCEPTED_CALLBACKS.fetch_add(1, Ordering::Relaxed);
        report_audio_device_health(
            true,
            frames > 0 && block_is_silent(interleaved),
            frames as u32,
        );
        return rendered;
    }
    if !generation_is_current(captured) {
        STALE_CALLBACKS.fetch_add(1, Ordering::Relaxed);
        return false;
    }
    let mut offset = 0usize;
    while offset < frames {
        if !generation_is_current(captured) {
            STALE_CALLBACKS.fetch_add(1, Ordering::Relaxed);
            return false;
        }
        let chunk = (frames - offset).min(K_GUARD_CHUNK_FRAMES);
        let channels = kAudioChannels as usize;
        mixer.process(&mut interleaved[offset * channels..(offset + chunk) * channels]);
        offset += chunk;
    }
    ACCEPTED_CALLBACKS.fetch_add(1, Ordering::Relaxed);
    report_audio_device_health(
        true,
        frames > 0 && block_is_silent(interleaved),
        frames as u32,
    );
    true
}

/// Test-only deterministic drive of the guarded render path.
pub fn audio_render_generation_test_drive(
    mixer: &mut AudioMixer,
    interleaved: &mut [f32],
    captured_generation: u64,
) -> bool {
    guarded_render(mixer, interleaved, captured_generation)
}

// ---- Device contract ----

#[derive(Clone, Debug)]
pub struct AudioDeviceConfig {
    pub sample_rate: u32,
    pub channels: u32,
    pub period_frames: u32,
    pub periods: u32,
    pub null_backend: bool,
    pub allow_null_fallback: bool,
    pub backend: Option<String>,
}

impl Default for AudioDeviceConfig {
    fn default() -> Self {
        Self {
            sample_rate: kAudioSampleRate,
            channels: kAudioChannels,
            period_frames: 480,
            periods: 3,
            null_backend: false,
            allow_null_fallback: true,
            backend: None,
        }
    }
}

/// Device boundary. The mixer renders interleaved float32 stereo at
/// the canonical rate; a hardware backend converts when needed.
pub trait IAudioDevice {
    fn start(&mut self) -> bool;
    fn stop(&mut self);
    fn running(&self) -> bool;
    /// Deterministic render path used by CI and tests.
    fn render_offline(&mut self, interleaved: &mut [f32]) -> bool;
    fn sample_rate(&self) -> u32;
    fn period_frames(&self) -> u32;
    fn latency_seconds(&self) -> f32;
    fn backend_name(&self) -> &str;
    fn consume_device_lost(&mut self) -> bool;
    fn restart(&mut self) -> bool;
}

/// No thread, no hardware. `render_offline` advances a simulated
/// clock and produces bit-identical output for identical commands.
pub struct NullAudioDevice {
    mixer: AudioMixer,
    config: AudioDeviceConfig,
    running: bool,
    rendered_frames: u64,
    device_lost: bool,
    captured_generation: u64,
}

impl NullAudioDevice {
    #[must_use]
    pub fn new(mut mixer: AudioMixer, config: AudioDeviceConfig) -> Self {
        let mut config = config;
        if config.sample_rate == 0 {
            config.sample_rate = kAudioSampleRate;
        }
        if config.period_frames == 0 {
            config.period_frames = 480;
        }
        config.periods = config.periods.max(1);
        let _ = &mut mixer;
        Self {
            mixer,
            config,
            running: false,
            rendered_frames: 0,
            device_lost: false,
            captured_generation: 0,
        }
    }
    #[must_use]
    pub fn mixer(&mut self) -> &mut AudioMixer {
        &mut self.mixer
    }
    #[must_use]
    pub const fn rendered_frames(&self) -> u64 {
        self.rendered_frames
    }
    pub fn simulate_device_loss(&mut self) {
        self.running = false;
        self.device_lost = true;
        self.mixer.audio_stats().set_device_lost(true);
        report_audio_device_loss();
    }
}

impl IAudioDevice for NullAudioDevice {
    fn start(&mut self) -> bool {
        if GUARD_ENABLED.load(Ordering::Acquire) {
            let generation = bump_render_generation();
            self.captured_generation = generation;
            capture_render_generation(generation);
        }
        self.running = true;
        self.device_lost = false;
        self.mixer
            .set_device_info(self.config.sample_rate, self.config.period_frames);
        self.mixer.audio_stats().set_device_lost(false);
        true
    }
    fn stop(&mut self) {
        self.running = false;
    }
    fn running(&self) -> bool {
        self.running
    }
    fn render_offline(&mut self, interleaved: &mut [f32]) -> bool {
        if !self.running {
            return false;
        }
        let frames = interleaved.len() / kAudioChannels as usize;
        let rendered = self.mixer.process(interleaved);
        if rendered {
            self.rendered_frames += frames as u64;
            report_audio_device_health(
                true,
                frames > 0 && block_is_silent(interleaved),
                frames as u32,
            );
        }
        rendered
    }
    fn sample_rate(&self) -> u32 {
        self.config.sample_rate
    }
    fn period_frames(&self) -> u32 {
        self.config.period_frames
    }
    fn latency_seconds(&self) -> f32 {
        const MIN_LATENCY: f32 = 0.001;
        if self.config.sample_rate == 0 {
            return 0.0;
        }
        let period = self.config.period_frames as f32 / self.config.sample_rate as f32;
        (period * self.config.periods as f32).max(MIN_LATENCY)
    }
    fn backend_name(&self) -> &str {
        "null"
    }
    fn consume_device_lost(&mut self) -> bool {
        let lost = self.device_lost;
        self.device_lost = false;
        lost
    }
    fn restart(&mut self) -> bool {
        // The mixer and its voices deliberately survive a rebuild.
        self.start()
    }
}

#[must_use]
pub fn create_null_audio_device(mixer: AudioMixer, config: AudioDeviceConfig) -> NullAudioDevice {
    NullAudioDevice::new(mixer, config)
}

/// Chooses a hardware backend when one is registered by the host;
/// this port ships only the null backend, so it falls back to null
/// when allowed (mirroring `create_audio_device` on hardware failure).
#[must_use]
pub fn create_audio_device(
    mixer: AudioMixer,
    config: AudioDeviceConfig,
) -> Option<Box<dyn IAudioDevice>> {
    if config.null_backend {
        return Some(Box::new(create_null_audio_device(mixer, config)));
    }
    let requested = requested_audio_backend(&config);
    if !requested.is_empty() && parse_audio_backend(&requested).is_none() {
        // Unknown names fall back to automatic selection in C++; with
        // no hardware backend compiled in, automatic means null here.
    }
    if config.allow_null_fallback {
        Some(Box::new(create_null_audio_device(mixer, config)))
    } else {
        None
    }
}
