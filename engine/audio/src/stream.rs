//! Synchronous stream source, ported (core) from `StreamSource.h/.cpp`:
//! absolute-frame ring over a resident `AudioClip`, chunk-granular
//! decode with boundary crossfade on the producer side, coarse seek with
//! generation guard, and the opt-in deferred-seek policy (bounded retries
//! then a published silence gap) with lock-free-style stats counters.
//! The C++ decoder runs on its own thread; here `pump()` is called
//! explicitly by the host, which keeps tests deterministic.

use crate::clip::AudioClip;
use crate::types::{kAudioStreamChunkCount, kAudioStreamChunkFrames, kAudioStreamCrossfadeFrames};
use std::sync::OnceLock;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};

pub const K_STREAM_CAPACITY_FRAMES: u64 = (kAudioStreamChunkFrames * kAudioStreamChunkCount) as u64;

static DEFERRED_SEEK_ENABLED: AtomicBool = AtomicBool::new(false);

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct StreamSeekDeferStats {
    pub deferred_retries: u64,
    pub fallback_publishes: u64,
    pub stale_generation_rejections: u64,
    pub seek_failures: u64,
    pub diagnostics_emitted: u64,
}

struct DeferStats {
    retries: AtomicU64,
    fallbacks: AtomicU64,
    stale: AtomicU64,
    failures: AtomicU64,
    diagnostics: AtomicU64,
}
fn defer_stats() -> &'static DeferStats {
    static S: OnceLock<DeferStats> = OnceLock::new();
    S.get_or_init(|| DeferStats {
        retries: AtomicU64::new(0),
        fallbacks: AtomicU64::new(0),
        stale: AtomicU64::new(0),
        failures: AtomicU64::new(0),
        diagnostics: AtomicU64::new(0),
    })
}
pub fn set_stream_deferred_seek_policy(enabled: bool) {
    DEFERRED_SEEK_ENABLED.store(enabled, Ordering::Release);
}
pub fn stream_deferred_seek_policy_enabled() -> bool {
    DEFERRED_SEEK_ENABLED.load(Ordering::Acquire)
}
pub fn stream_seek_defer_stats() -> StreamSeekDeferStats {
    let s = defer_stats();
    StreamSeekDeferStats {
        deferred_retries: s.retries.load(Ordering::Relaxed),
        fallback_publishes: s.fallbacks.load(Ordering::Relaxed),
        stale_generation_rejections: s.stale.load(Ordering::Relaxed),
        seek_failures: s.failures.load(Ordering::Relaxed),
        diagnostics_emitted: s.diagnostics.load(Ordering::Relaxed),
    }
}
pub fn reset_stream_seek_defer_stats() {
    let s = defer_stats();
    s.retries.store(0, Ordering::Relaxed);
    s.fallbacks.store(0, Ordering::Relaxed);
    s.stale.store(0, Ordering::Relaxed);
    s.failures.store(0, Ordering::Relaxed);
    s.diagnostics.store(0, Ordering::Relaxed);
}

pub type SeekFailureHook = Box<dyn FnMut(u64) -> bool>;

pub struct StreamSource {
    clip: Option<std::rc::Rc<AudioClip>>,
    ring: Vec<(f32, f32)>,
    write_frame: u64,
    read_frame: u64,
    decode_frame: u64,
    finished: bool,
    running: bool,
    loop_: bool,
    underruns: u64,
    seek_requested: u64,
    seek_applied: u64,
    seek_generation: u64,
    applied_generation: u64,
    deferred_seek_policy: bool,
    seek_failure_hook: Option<SeekFailureHook>,
    history: Vec<(f32, f32)>,
    fallback_diagnostic_emitted: bool,
    pending_silence: u64,
}
impl Default for StreamSource {
    fn default() -> Self {
        Self::new()
    }
}
impl StreamSource {
    pub fn new() -> Self {
        Self {
            clip: None,
            ring: vec![(0.0, 0.0); K_STREAM_CAPACITY_FRAMES as usize],
            write_frame: 0,
            read_frame: 0,
            decode_frame: 0,
            finished: false,
            running: false,
            loop_: false,
            underruns: 0,
            seek_requested: 0,
            seek_applied: 0,
            seek_generation: 0,
            applied_generation: 0,
            deferred_seek_policy: stream_deferred_seek_policy_enabled(),
            seek_failure_hook: None,
            history: Vec::new(),
            fallback_diagnostic_emitted: false,
            pending_silence: 0,
        }
    }
    pub fn capacity_frames() -> u64 {
        K_STREAM_CAPACITY_FRAMES
    }
    pub fn open(&mut self, clip: std::rc::Rc<AudioClip>) -> bool {
        if !clip.valid() {
            return false;
        }
        self.clip = Some(clip);
        self.write_frame = 0;
        self.read_frame = 0;
        self.decode_frame = 0;
        self.finished = false;
        self.seek_requested = 0;
        self.seek_applied = 0;
        self.seek_generation = 0;
        self.applied_generation = 0;
        self.history.clear();
        self.pending_silence = 0;
        self.prefill();
        true
    }
    pub fn clip(&self) -> Option<&AudioClip> {
        self.clip.as_deref()
    }
    pub fn opened(&self) -> bool {
        self.clip.is_some()
    }
    pub fn start(&mut self) {
        self.running = true;
    }
    pub fn stop(&mut self) {
        self.running = false;
    }
    pub fn join(&mut self) {}
    pub fn running(&self) -> bool {
        self.running
    }
    pub fn finished(&self) -> bool {
        self.finished
    }
    pub fn write_frame(&self) -> u64 {
        self.write_frame
    }
    pub fn read_frame(&self) -> u64 {
        self.read_frame
    }
    pub fn available_frames(&self) -> u64 {
        self.write_frame.saturating_sub(self.read_frame)
    }
    pub fn set_loop(&mut self, loop_: bool) {
        self.loop_ = loop_;
    }
    pub fn loop_enabled(&self) -> bool {
        self.loop_
    }
    pub fn peek(&self, frame: u64) -> Option<(f32, f32)> {
        if frame < self.read_frame || frame >= self.write_frame {
            return None;
        }
        Some(self.ring[(frame % K_STREAM_CAPACITY_FRAMES) as usize])
    }
    pub fn set_read_frame(&mut self, frame: u64) {
        self.read_frame = frame;
    }
    pub fn request_seek(&mut self, frame: u64) {
        self.seek_requested = frame;
        self.seek_generation += 1;
    }
    pub fn seek_complete(&self) -> bool {
        self.seek_requested == self.seek_applied && self.seek_generation == self.applied_generation
    }
    pub fn underruns(&self) -> u64 {
        self.underruns
    }
    pub fn note_underrun(&mut self) {
        self.underruns += 1;
    }
    pub fn set_deferred_seek_policy(&mut self, enabled: bool) {
        self.deferred_seek_policy = enabled;
    }
    pub fn deferred_seek_policy(&self) -> bool {
        self.deferred_seek_policy
    }
    pub fn set_seek_failure_hook(&mut self, hook: Option<SeekFailureHook>) {
        self.seek_failure_hook = hook;
    }
    pub fn deferred_retries(&self) -> u64 {
        defer_stats().retries.load(Ordering::Relaxed)
    }
    pub fn fallback_publishes(&self) -> u64 {
        defer_stats().fallbacks.load(Ordering::Relaxed)
    }
    pub fn stale_generation_rejections(&self) -> u64 {
        defer_stats().stale.load(Ordering::Relaxed)
    }
    pub fn seek_failures(&self) -> u64 {
        defer_stats().failures.load(Ordering::Relaxed)
    }
    pub fn reset_seek_defer_counters(&mut self) {
        reset_stream_seek_defer_stats();
    }

    fn source_frame(&self, frame: u64) -> Option<(f32, f32)> {
        let clip = self.clip.as_ref()?;
        let total = clip.frames();
        if total == 0 {
            return None;
        }
        let index = if self.loop_ { frame % total } else { frame };
        if index >= total {
            return None;
        }
        clip.read_frame(index)
    }
    fn prefill(&mut self) {
        while self.write_frame - self.read_frame < K_STREAM_CAPACITY_FRAMES {
            if !self.pump_chunk() {
                break;
            }
        }
    }
    /// Producer step: applies a pending seek, then decodes one chunk into
    /// the ring with boundary crossfade. Returns false at EOF (non-loop).
    pub fn pump(&mut self) -> bool {
        self.pump_chunk()
    }
    fn pump_chunk(&mut self) -> bool {
        if self.clip.is_none() {
            return false;
        }
        if self.seek_generation != self.applied_generation && !self.apply_seek() {
            return false;
        }
        if self.pending_silence > 0 {
            let count = (self.pending_silence.min(kAudioStreamChunkFrames as u64)) as usize;
            self.publish_silence(count);
            return count > 0 || self.pending_silence > 0;
        }
        let total = self.clip.as_ref().unwrap().frames();
        if total == 0 {
            self.finished = true;
            return false;
        }
        if !self.loop_ && self.decode_frame >= total {
            self.finished = true;
            return false;
        }
        let frames_avail = K_STREAM_CAPACITY_FRAMES - (self.write_frame - self.read_frame);
        if frames_avail == 0 {
            return false;
        }
        let count = (kAudioStreamChunkFrames as u64).min(frames_avail) as usize;
        let mut samples: Vec<(f32, f32)> = Vec::with_capacity(count);
        for i in 0..count {
            let frame = self.decode_frame + i as u64;
            match self.source_frame(frame) {
                Some(s) => samples.push(s),
                None => break,
            }
        }
        if samples.is_empty() {
            self.finished = !self.loop_;
            return false;
        }
        self.publish_frames(&samples);
        self.decode_frame += samples.len() as u64;
        if !self.loop_ && self.decode_frame >= total {
            self.finished = true;
        }
        true
    }
    fn publish_silence(&mut self, count: usize) {
        let silence = vec![(0.0, 0.0); count];
        self.publish_frames(&silence);
        self.pending_silence -= count as u64;
        self.history =
            silence[(count.saturating_sub(kAudioStreamCrossfadeFrames as usize))..].to_vec();
    }
    fn publish_frames(&mut self, samples: &[(f32, f32)]) {
        // Boundary crossfade: blend the head of this chunk with the tail of
        // the producer-private history (previous chunk), like the C++.
        let fade = (kAudioStreamCrossfadeFrames as usize)
            .min(samples.len())
            .min(self.history.len());
        for (i, s) in samples.iter().enumerate() {
            let mut sample = *s;
            if i < fade && !self.history.is_empty() {
                let t = (i + 1) as f32 / (fade + 1) as f32;
                let prev = self.history[self.history.len() - fade + i];
                sample = (prev.0 * (1.0 - t) + s.0 * t, prev.1 * (1.0 - t) + s.1 * t);
            }
            let idx = ((self.write_frame + i as u64) % K_STREAM_CAPACITY_FRAMES) as usize;
            self.ring[idx] = sample;
        }
        self.write_frame += samples.len() as u64;
        let keep = kAudioStreamCrossfadeFrames as usize;
        let start = samples.len().saturating_sub(keep);
        self.history = samples[start..].to_vec();
    }
    fn apply_seek(&mut self) -> bool {
        let target = self.seek_requested;
        let generation = self.seek_generation;
        // Failure injection (test seam): hook returns true = simulated failure.
        let failed = match &mut self.seek_failure_hook {
            Some(hook) => hook(target),
            None => false,
        };
        if failed {
            defer_stats().failures.fetch_add(1, Ordering::Relaxed);
            if self.deferred_seek_policy {
                // Bounded retries, then publish a bounded silence gap so the
                // consumer cursor is never stranded.
                let mut recovered = false;
                for _ in 0..3 {
                    defer_stats().retries.fetch_add(1, Ordering::Relaxed);
                    let again = match &mut self.seek_failure_hook {
                        Some(hook) => hook(target),
                        None => false,
                    };
                    if !again {
                        recovered = true;
                        break;
                    }
                    defer_stats().failures.fetch_add(1, Ordering::Relaxed);
                }
                if !recovered {
                    if generation != self.seek_generation {
                        defer_stats().stale.fetch_add(1, Ordering::Relaxed);
                        return false;
                    }
                    self.pending_silence = kAudioStreamChunkFrames as u64;
                    defer_stats().fallbacks.fetch_add(1, Ordering::Relaxed);
                    if !self.fallback_diagnostic_emitted {
                        defer_stats().diagnostics.fetch_add(1, Ordering::Relaxed);
                        self.fallback_diagnostic_emitted = true;
                    }
                    // Treat the gap as the seek landing at the requested frame.
                    self.seek_applied = target;
                    self.applied_generation = generation;
                    self.decode_frame = target;
                    self.read_frame = self.read_frame.max(self.write_frame);
                    self.write_frame = self.read_frame;
                    self.history.clear();
                    self.finished = false;
                    return true;
                }
            } else {
                return false;
            }
        }
        if generation != self.seek_generation {
            defer_stats().stale.fetch_add(1, Ordering::Relaxed);
            return false;
        }
        self.seek_applied = target;
        self.applied_generation = generation;
        self.decode_frame = target;
        self.read_frame = self.read_frame.max(self.write_frame);
        self.write_frame = self.read_frame;
        self.history.clear();
        self.finished = false;
        true
    }
}
