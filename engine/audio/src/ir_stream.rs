//! Background IR loader core, ported from `AudioIrStream.h/.cpp`.
//! The C++ decodes WAVs on a worker thread; this port is synchronous
//! and deterministic (like `StreamSource::pump`): `request_*` records
//! the path/PCM, `update()` decodes and publishes through the blend's
//! equal-power crossfade. The generation guard semantics are kept:
//! a replacement request/cancel invalidates an in-flight result, and
//! empty decodes are discarded without reaching the blend.

use crate::clip::AudioClip;
use crate::convolution::kAudioConvolutionMaxIrFrames;
use crate::convolution_blend::{AudioConvolutionBlend, ConvolutionBlendSettings};
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};

static GUARD: AtomicBool = AtomicBool::new(false);
static STALE_ABANDONED: AtomicU64 = AtomicU64::new(0);
static EMPTY_DISCARDED: AtomicU64 = AtomicU64::new(0);
static PUBLISHED: AtomicU64 = AtomicU64::new(0);
static DECODE_SEEN_GLOBAL: AtomicU64 = AtomicU64::new(0);
static DECODE_HOLD: AtomicBool = AtomicBool::new(false);
static DECODE_ENTERED: AtomicU32 = AtomicU32::new(0);

pub fn set_audio_ir_stream_generation_guard(enabled: bool) {
    GUARD.store(enabled, Ordering::Release);
}
#[must_use]
pub fn audio_ir_stream_generation_guard_enabled() -> bool {
    GUARD.load(Ordering::Acquire)
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct AudioIrStreamGenerationStats {
    pub stale_abandoned: u64,
    pub empty_discarded: u64,
    pub published: u64,
    pub decode_seen: u64,
}

#[must_use]
pub fn audio_ir_stream_generation_stats() -> AudioIrStreamGenerationStats {
    AudioIrStreamGenerationStats {
        stale_abandoned: STALE_ABANDONED.load(Ordering::Relaxed),
        empty_discarded: EMPTY_DISCARDED.load(Ordering::Relaxed),
        published: PUBLISHED.load(Ordering::Relaxed),
        decode_seen: DECODE_SEEN_GLOBAL.load(Ordering::Relaxed),
    }
}
pub fn reset_audio_ir_stream_generation_stats() {
    STALE_ABANDONED.store(0, Ordering::Relaxed);
    EMPTY_DISCARDED.store(0, Ordering::Relaxed);
    PUBLISHED.store(0, Ordering::Relaxed);
    DECODE_SEEN_GLOBAL.store(0, Ordering::Relaxed);
}

/// Test seam: when held, the next decode is parked (reported via
/// `decode_pending` without producing a result) until released.
pub fn audio_ir_stream_test_hold_decode(hold: bool) {
    if hold {
        DECODE_ENTERED.store(0, Ordering::Relaxed);
    }
    DECODE_HOLD.store(hold, Ordering::Release);
}
#[must_use]
pub fn audio_ir_stream_test_decode_entered() -> u32 {
    DECODE_ENTERED.load(Ordering::Relaxed)
}

enum PendingDecode {
    File(String),
    Pcm {
        pcm: Vec<f32>,
        frames: u32,
        channels: u32,
    },
}

pub struct AudioIrStream {
    blend: AudioConvolutionBlend,
    sample_rate: u32,
    pending: Option<PendingDecode>,
    decoded_pcm: Vec<f32>,
    decoded_frames: u32,
    decoded_channels: u32,
    decoded: bool,
    publish_failures: u32,
    update_calls: u32,
    decoded_seen: u32,
    generation: u64,
    requested_generation: u64,
    result_generation: u64,
}

impl Default for AudioIrStream {
    fn default() -> Self {
        Self {
            blend: AudioConvolutionBlend::new(),
            sample_rate: 0,
            pending: None,
            decoded_pcm: Vec::new(),
            decoded_frames: 0,
            decoded_channels: 0,
            decoded: false,
            publish_failures: 0,
            update_calls: 0,
            decoded_seen: 0,
            generation: 0,
            requested_generation: 0,
            result_generation: 0,
        }
    }
}

impl AudioIrStream {
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    pub fn prepare(&mut self, sample_rate: u32, settings: ConvolutionBlendSettings) -> bool {
        self.cancel();
        if !self.blend.prepare_with(sample_rate, settings) {
            return false;
        }
        self.sample_rate = sample_rate;
        true
    }
    #[must_use]
    pub fn prepared(&self) -> bool {
        self.blend.prepared()
    }
    #[must_use]
    pub fn blend(&mut self) -> &mut AudioConvolutionBlend {
        &mut self.blend
    }

    pub fn request_file(&mut self, path: impl Into<String>) -> bool {
        let path = path.into();
        if !self.prepared() || path.is_empty() {
            return false;
        }
        if audio_ir_stream_generation_guard_enabled() {
            self.generation = self.generation.wrapping_add(1);
            self.requested_generation = self.generation;
        }
        self.pending = Some(PendingDecode::File(path));
        self.decoded = false;
        true
    }

    pub fn request_pcm(&mut self, pcm: Vec<f32>, frames: u32, channels: u32) -> bool {
        if !self.prepared() || frames == 0 || channels == 0 {
            return false;
        }
        if audio_ir_stream_generation_guard_enabled() {
            self.generation = self.generation.wrapping_add(1);
            self.requested_generation = self.generation;
        }
        self.pending = Some(PendingDecode::Pcm {
            pcm,
            frames,
            channels,
        });
        self.decoded = false;
        true
    }

    /// Runs the "worker" decode synchronously. Returns true when a
    /// result was produced (or, with the gate on and a stale
    /// generation, was correctly abandoned).
    pub fn pump_decode(&mut self) -> bool {
        let Some(pending) = self.pending.take() else {
            return false;
        };
        let gated = audio_ir_stream_generation_guard_enabled();
        let captured = if gated { self.requested_generation } else { 0 };
        if gated && DECODE_HOLD.load(Ordering::Acquire) {
            DECODE_ENTERED.fetch_add(1, Ordering::Relaxed);
            // Parked: put the work back so a replacement/cancel can
            // invalidate it, mirroring the C++ hold seam.
            self.pending = Some(pending);
            return false;
        }
        let (pcm, frames, channels) = match pending {
            PendingDecode::Pcm {
                pcm,
                frames,
                channels,
            } => (pcm, frames, channels),
            PendingDecode::File(path) => match AudioClip::load_resident(&path) {
                Ok(clip) if clip.valid() && clip.sample_rate() == self.sample_rate => {
                    let frames = (clip.frames() as u32).min(kAudioConvolutionMaxIrFrames);
                    let channels = clip.channels();
                    let count = frames as usize * channels as usize;
                    let pcm = clip.pcm().get(..count).unwrap_or(&[]).to_vec();
                    (pcm, frames, channels)
                }
                _ => (Vec::new(), 0, 0),
            },
        };
        let mut publish = true;
        if gated {
            if captured != self.generation {
                STALE_ABANDONED.fetch_add(1, Ordering::Relaxed);
                publish = false;
            } else if pcm.is_empty() || frames == 0 || channels == 0 {
                EMPTY_DISCARDED.fetch_add(1, Ordering::Relaxed);
                self.publish_failures += 1;
                publish = false;
            }
        }
        if publish {
            self.decoded_pcm = pcm;
            self.decoded_frames = frames;
            self.decoded_channels = channels;
            if gated {
                self.result_generation = captured;
                self.decoded = true;
            } else {
                self.decoded = true;
            }
        } else if gated {
            self.decoded = false;
        }
        true
    }

    /// Publishes a finished decode when no crossfade is running.
    pub fn update(&mut self) -> bool {
        self.update_calls += 1;
        if !self.decoded || self.blend.busy() {
            return false;
        }
        let gated = audio_ir_stream_generation_guard_enabled();
        if !gated {
            self.decoded_seen += 1;
        }
        if gated {
            if self.result_generation != self.generation {
                STALE_ABANDONED.fetch_add(1, Ordering::Relaxed);
                self.decoded = false;
                self.decoded_pcm.clear();
                self.decoded_frames = 0;
                self.decoded_channels = 0;
                return false;
            }
            if self.decoded_frames == 0 || self.decoded_channels == 0 || self.decoded_pcm.is_empty()
            {
                EMPTY_DISCARDED.fetch_add(1, Ordering::Relaxed);
                self.publish_failures += 1;
                self.decoded = false;
                return false;
            }
        }
        let pcm = std::mem::take(&mut self.decoded_pcm);
        let frames = self.decoded_frames;
        let channels = self.decoded_channels;
        self.decoded_frames = 0;
        self.decoded_channels = 0;
        self.decoded = false;
        if gated {
            self.decoded_seen += 1;
            DECODE_SEEN_GLOBAL.fetch_add(1, Ordering::Relaxed);
        }
        if pcm.is_empty() || frames == 0 || channels == 0 {
            self.publish_failures += 1;
            return false;
        }
        if !self.blend.publish_impulse_response(&pcm, frames, channels) {
            self.publish_failures += 1;
            return false;
        }
        if gated {
            PUBLISHED.fetch_add(1, Ordering::Relaxed);
        }
        true
    }

    pub fn cancel(&mut self) {
        if audio_ir_stream_generation_guard_enabled() {
            self.generation = self.generation.wrapping_add(1);
        }
        self.pending = None;
        self.decoded = false;
        self.decoded_pcm.clear();
        self.decoded_frames = 0;
        self.decoded_channels = 0;
    }

    pub fn process(&mut self, input: &[f32], output: &mut [f32], channel: u32) {
        self.blend.process(input, output, channel);
    }

    #[must_use]
    pub fn busy(&self) -> bool {
        self.blend.busy()
    }
    #[must_use]
    pub fn wet(&self) -> bool {
        self.blend.wet()
    }
    #[must_use]
    pub fn crossfade_count(&self) -> u32 {
        self.blend.crossfade_count()
    }
    #[must_use]
    pub fn decode_pending(&self) -> bool {
        self.pending.is_some() || self.decoded
    }
    #[must_use]
    pub const fn last_decode_frames(&self) -> u32 {
        self.decoded_frames
    }
    #[must_use]
    pub const fn publish_failures(&self) -> u32 {
        self.publish_failures
    }
    #[must_use]
    pub const fn update_calls(&self) -> u32 {
        self.update_calls
    }
    #[must_use]
    pub const fn decoded_seen(&self) -> u32 {
        self.decoded_seen
    }
    /// Test-only: seeds the generation counter near the u64 wrap point.
    pub fn seed_generation_for_test(&mut self, value: u64) {
        self.generation = value;
    }
}
