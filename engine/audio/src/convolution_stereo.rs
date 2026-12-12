//! True-stereo convolution matrix, ported from
//! `AudioConvolutionStereo.h/.cpp`: four mono engines form a 2x2
//! matrix (out_L = in_L*LL + in_R*LR, out_R = in_L*RL + in_R*RR).
//! The opt-in poison guard recycles replaced file-backed rows through
//! [`AudioBufferLifetimeGuard`]; under the v3 absence gate a rejected
//! install leaves the slot absent instead of publishing a bogus IR.

use crate::buffer_lifetime::{
    AudioBufferLifetimeGuard, audio_buffer_absence_guard_enabled, note_rejected_install,
    note_retired_row,
};
use crate::clip::AudioClip;
use crate::convolution::{
    AudioConvolution, kAudioConvolutionMaxChannels, kAudioConvolutionMaxIrFrames,
};
use std::sync::atomic::{AtomicBool, Ordering};

static TEST_REJECT_NEXT_INSTALL: AtomicBool = AtomicBool::new(false);

/// Test-only fault injection: forces the next guard-owned row install
/// to be treated as rejected. Inert unless a test sets it.
pub fn set_audio_convolution_stereo_test_reject_next_install(reject: bool) {
    TEST_REJECT_NEXT_INSTALL.store(reject, Ordering::Release);
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StereoSlot {
    LL = 0,
    LR = 1,
    RL = 2,
    RR = 3,
}

impl StereoSlot {
    #[must_use]
    pub const fn index(self) -> usize {
        self as usize
    }
}

#[derive(Default)]
pub struct AudioConvolutionStereo {
    sample_rate: u32,
    max_frames: u32,
    engines: [AudioConvolution; 4],
    poison_enabled: bool,
    lifetime_guard: AudioBufferLifetimeGuard,
    response_rows: [Vec<f32>; 4],
    response_row_frames: [u32; 4],
    response_row_unwritten: [bool; 4],
    scratch_l: Vec<f32>,
    scratch_r: Vec<f32>,
    scratch_a: Vec<f32>,
    scratch_b: Vec<f32>,
}

impl AudioConvolutionStereo {
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    pub fn prepare(&mut self, sample_rate: u32, frames: u32) -> bool {
        if sample_rate == 0 || frames == 0 {
            return false;
        }
        self.release_lifetime_rows();
        self.sample_rate = sample_rate;
        self.max_frames = frames;
        for engine in &mut self.engines {
            if !engine.prepare(sample_rate, kAudioConvolutionMaxIrFrames) {
                return false;
            }
        }
        self.scratch_l = vec![0.0; frames as usize];
        self.scratch_r = vec![0.0; frames as usize];
        self.scratch_a = vec![0.0; frames as usize];
        self.scratch_b = vec![0.0; frames as usize];
        true
    }

    #[must_use]
    pub fn sample_rate(&self) -> u32 {
        self.sample_rate
    }
    #[must_use]
    pub fn max_frames(&self) -> u32 {
        self.max_frames
    }

    pub fn set_response(
        &mut self,
        slot: StereoSlot,
        interleaved: Option<&[f32]>,
        frames: u32,
    ) -> bool {
        let index = slot.index();
        if self.poison_enabled || audio_buffer_absence_guard_enabled() {
            self.retire_response_row(index);
        }
        match interleaved {
            None => {
                self.engines[index].clear_impulse_response();
                false
            }
            Some(data) if frames == 0 || data.is_empty() => {
                self.engines[index].clear_impulse_response();
                false
            }
            Some(data) => self.engines[index].set_impulse_response(data, frames, 1),
        }
    }

    pub fn set_response_file(&mut self, slot: StereoSlot, path: &str) -> bool {
        if self.poison_enabled {
            return self.load_response_row(slot, path);
        }
        // Default path mirrors AudioConvolution::set_impulse_response_file:
        // decode the WAV and install with the same resampling rules.
        match self.decode_file_resampled(path) {
            Some((samples, frames, channels)) => {
                self.engines[slot.index()].set_impulse_response(&samples, frames, channels)
            }
            None => {
                self.engines[slot.index()].clear_impulse_response();
                false
            }
        }
    }

    fn decode_file_resampled(&self, path: &str) -> Option<(Vec<f32>, u32, u32)> {
        let clip = AudioClip::load_resident(path).ok()?;
        if !clip.valid() {
            return None;
        }
        let channels = clip.channels();
        if channels == 0 || channels > kAudioConvolutionMaxChannels || clip.frames() == 0 {
            return None;
        }
        let capped = clip.frames().min(u64::from(kAudioConvolutionMaxIrFrames));
        let pcm = clip.pcm();
        if clip.sample_rate() == self.sample_rate {
            let count = (capped * channels as u64) as usize;
            if pcm.len() < count {
                return None;
            }
            return Some((pcm[..count].to_vec(), capped as u32, channels));
        }
        if clip.sample_rate() == 0 {
            return None;
        }
        let ratio = self.sample_rate as f64 / clip.sample_rate() as f64;
        let source_frames = ((capped as f64 / ratio) as u64 + 2).min(clip.frames());
        let mut samples = vec![0.0f32; (capped * channels as u64) as usize];
        for frame in 0..capped {
            let source = frame as f64 / ratio;
            let sample_index = (source as u64).min(source_frames - 1);
            let next = (sample_index + 1).min(source_frames - 1);
            let weight = (source - sample_index as f64) as f32;
            for channel in 0..channels as u64 {
                let a = (sample_index * channels as u64 + channel) as usize;
                let b = (next * channels as u64 + channel) as usize;
                samples[(frame * channels as u64 + channel) as usize] =
                    pcm[a] * (1.0 - weight) + pcm[b] * weight;
            }
        }
        Some((samples, capped as u32, channels))
    }

    pub fn set_poison_recycled_rows(&mut self, enabled: bool) {
        if self.poison_enabled == enabled {
            return;
        }
        if !enabled {
            self.release_lifetime_rows();
            self.lifetime_guard.set_enabled(false);
        } else {
            self.lifetime_guard.set_enabled(true);
        }
        self.poison_enabled = enabled;
    }
    #[must_use]
    pub fn poison_recycled_rows(&self) -> bool {
        self.poison_enabled
    }

    fn retire_response_row(&mut self, index: usize) {
        self.response_row_unwritten[index] = false;
        if self.response_rows[index].is_empty() {
            return;
        }
        if audio_buffer_absence_guard_enabled() {
            note_retired_row();
        }
        let row = std::mem::take(&mut self.response_rows[index]);
        self.lifetime_guard.recycle(row);
        self.response_row_frames[index] = 0;
    }

    fn load_response_row(&mut self, slot: StereoSlot, path: &str) -> bool {
        let index = slot.index();
        if self.sample_rate == 0 {
            self.retire_response_row(index);
            return false;
        }
        let Some((samples, capped_frames, channels)) = self.decode_file_resampled(path) else {
            self.engines[index].clear_impulse_response();
            self.retire_response_row(index);
            return false;
        };
        self.retire_response_row(index);
        let (mut row, unwritten) = self.lifetime_guard.acquire_unwritten(samples.len());
        if unwritten {
            row = samples.clone();
        } else {
            row[..samples.len()].copy_from_slice(&samples);
        }
        self.response_row_unwritten[index] = false;

        let forced_reject = TEST_REJECT_NEXT_INSTALL.swap(false, Ordering::AcqRel);
        let installed = if forced_reject {
            self.engines[index].clear_impulse_response();
            false
        } else {
            self.engines[index].set_impulse_response(&row, capped_frames, channels)
        };

        if !installed && audio_buffer_absence_guard_enabled() {
            note_rejected_install();
            self.response_row_frames[index] = 0;
            self.response_row_unwritten[index] = false;
            self.lifetime_guard.recycle(row);
            return false;
        }
        self.response_row_frames[index] = capped_frames;
        self.response_rows[index] = row;
        installed
    }

    /// Live raw IR row for a slot (stale-pointer audit probe). `None`
    /// when the guard is off, the slot has no row, or it is unwritten.
    #[must_use]
    pub fn response_row(&self, slot: StereoSlot) -> Option<&[f32]> {
        let index = slot.index();
        if self.response_row_unwritten[index] || self.response_rows[index].is_empty() {
            return None;
        }
        Some(&self.response_rows[index])
    }
    #[must_use]
    pub fn response_row_frames(&self, slot: StereoSlot) -> u32 {
        self.response_row(slot)
            .map_or(0, |_| self.response_row_frames[slot.index()])
    }

    /// v3 view read: an unwritten row routes to the shared silence
    /// block; a written row returns its samples.
    #[must_use]
    pub fn response_row_view(&self, slot: StereoSlot) -> Option<&[f32]> {
        let index = slot.index();
        if self.response_row_unwritten[index] {
            return Some(AudioBufferLifetimeGuard::view_samples(
                &[],
                true,
                self.max_frames as usize,
            ));
        }
        if self.response_rows[index].is_empty() {
            return None;
        }
        Some(&self.response_rows[index])
    }

    /// Legacy materialization: bounded zeros for an unwritten/absent
    /// slot, or a copy of a written row.
    #[must_use]
    pub fn materialize_response_row(&self, slot: StereoSlot) -> Vec<f32> {
        let index = slot.index();
        if self.response_row_unwritten[index] {
            return AudioBufferLifetimeGuard::materialize_silence(self.max_frames as usize);
        }
        self.response_rows[index].clone()
    }

    #[must_use]
    pub fn poisoned_row_count(&self) -> usize {
        self.lifetime_guard.poisoned_count()
    }
    #[must_use]
    pub fn held_row_bytes(&self) -> usize {
        self.lifetime_guard.held_bytes()
    }

    pub fn release_lifetime_rows(&mut self) {
        for row in &mut self.response_rows {
            row.clear();
            row.shrink_to_fit();
        }
        self.response_row_frames = [0; 4];
        self.response_row_unwritten = [false; 4];
        self.lifetime_guard.release_all();
    }

    fn process_channels(&mut self, left: &[f32], right: &[f32], out: &mut [f32], frames: usize) {
        self.lifetime_guard.sweep();
        for frame in 0..frames {
            out[frame * 2] = 0.0;
            out[frame * 2 + 1] = 0.0;
        }
        let mut a = vec![0.0f32; frames];
        let mut b = vec![0.0f32; frames];
        self.engines[StereoSlot::LL.index()].process(left, &mut a, 0);
        self.engines[StereoSlot::LR.index()].process(right, &mut b, 0);
        for frame in 0..frames {
            out[frame * 2] = a[frame] + b[frame];
        }
        self.engines[StereoSlot::RL.index()].process(left, &mut a, 0);
        self.engines[StereoSlot::RR.index()].process(right, &mut b, 0);
        for frame in 0..frames {
            out[frame * 2 + 1] = a[frame] + b[frame];
        }
    }

    pub fn process(&mut self, input: &[f32], output: &mut [f32]) {
        let frames = (input.len() / 2)
            .min(output.len() / 2)
            .min(self.max_frames as usize);
        if frames == 0 {
            return;
        }
        let mut left = vec![0.0f32; frames];
        let mut right = vec![0.0f32; frames];
        for frame in 0..frames {
            left[frame] = input[frame * 2];
            right[frame] = input[frame * 2 + 1];
        }
        let out: Vec<f32> = output[..frames * 2].to_vec();
        let _ = out;
        self.process_channels(&left, &right, &mut output[..frames * 2], frames);
    }

    pub fn process_mono(&mut self, input: &[f32], output: &mut [f32]) {
        let frames = input
            .len()
            .min(output.len() / 2)
            .min(self.max_frames as usize);
        if frames == 0 {
            return;
        }
        let mono = input[..frames].to_vec();
        self.process_channels(&mono.clone(), &mono, &mut output[..frames * 2], frames);
    }

    #[must_use]
    pub fn ready(&self) -> bool {
        self.engines.iter().any(|e| e.ready())
    }

    #[must_use]
    pub fn engine(&self, slot: StereoSlot) -> &AudioConvolution {
        &self.engines[slot.index()]
    }
}
