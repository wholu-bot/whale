//! Two convolution engines behind one equal-power fade, ported from
//! `AudioConvolutionBlend.h/.cpp`. Loads the next impulse response
//! into the idle engine, fades wet output old->new, and delay-aligns
//! the earlier engine to the later one's latency during the fade so
//! direct/partitioned swaps do not comb.

use crate::convolution::{
    AudioConvolution, kAudioConvolutionBlockFrames, kAudioConvolutionMaxChannels,
    kAudioConvolutionMaxIrFrames,
};

const K_MAX_ALIGN_FRAMES: usize = kAudioConvolutionBlockFrames as usize;
const K_HALF_PI: f32 = std::f32::consts::FRAC_PI_2;

fn sanitize(value: f32) -> f32 {
    if value.is_finite() { value } else { 0.0 }
}

#[derive(Clone, Copy, Debug)]
pub struct ConvolutionBlendSettings {
    pub crossfade_seconds: f32,
    pub normalize_energy: bool,
    pub energy_target: f32,
    pub max_ir_frames: u32,
    pub max_block_frames: u32,
}

impl Default for ConvolutionBlendSettings {
    fn default() -> Self {
        Self {
            crossfade_seconds: 0.08,
            normalize_energy: true,
            energy_target: 1.0,
            max_ir_frames: kAudioConvolutionMaxIrFrames,
            max_block_frames: 1024,
        }
    }
}

pub struct AudioConvolutionBlend {
    engines: [AudioConvolution; 2],
    settings: ConvolutionBlendSettings,
    prepared: bool,
    fade_active: bool,
    active_slot: usize,
    fade_total: u32,
    fade_remaining: u32,
    normalization_gain: f32,
    crossfade_count: u32,
    // Audio-thread-local fade state.
    fade_slot: usize,
    fade_remaining_local: u32,
    fade_total_local: u32,
    fade_started_local: bool,
    scratch: [Vec<f32>; 2],
    aligned: [Vec<f32>; 2],
    delay_line: [[Vec<f32>; 2]; 2],
    delay_pos: [[usize; 2]; 2],
    delay_primed: [[bool; 2]; 2],
    history: [[Vec<f32>; 2]; 2],
    history_pos: [[usize; 2]; 2],
    history_count: [[usize; 2]; 2],
}

impl Default for AudioConvolutionBlend {
    fn default() -> Self {
        Self {
            engines: [AudioConvolution::new(), AudioConvolution::new()],
            settings: ConvolutionBlendSettings::default(),
            prepared: false,
            fade_active: false,
            active_slot: 0,
            fade_total: 0,
            fade_remaining: 0,
            normalization_gain: 1.0,
            crossfade_count: 0,
            fade_slot: 1,
            fade_remaining_local: 0,
            fade_total_local: 0,
            fade_started_local: false,
            scratch: [Vec::new(), Vec::new()],
            aligned: [Vec::new(), Vec::new()],
            delay_line: [array_vec(), array_vec()],
            delay_pos: [[0; 2]; 2],
            delay_primed: [[false; 2]; 2],
            history: [array_vec(), array_vec()],
            history_pos: [[0; 2]; 2],
            history_count: [[0; 2]; 2],
        }
    }
}

fn array_vec() -> [Vec<f32>; 2] {
    [Vec::new(), Vec::new()]
}

impl AudioConvolutionBlend {
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    pub fn prepare(&mut self, sample_rate: u32) -> bool {
        self.prepare_with(sample_rate, ConvolutionBlendSettings::default())
    }

    pub fn prepare_with(&mut self, sample_rate: u32, settings: ConvolutionBlendSettings) -> bool {
        if sample_rate < 8000 {
            return false;
        }
        self.settings = settings;
        if self.settings.crossfade_seconds.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater)
            || !self.settings.crossfade_seconds.is_finite()
        {
            self.settings.crossfade_seconds = 0.08;
        }
        self.settings.crossfade_seconds = self.settings.crossfade_seconds.min(1.0);
        self.settings.max_block_frames = self.settings.max_block_frames.clamp(16, 8192);
        if self.settings.energy_target.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater)
            || !self.settings.energy_target.is_finite()
        {
            self.settings.energy_target = 1.0;
        }
        for engine in &mut self.engines {
            if !engine.prepare(sample_rate, self.settings.max_ir_frames) {
                self.prepared = false;
                return false;
            }
        }
        for slot in 0..2 {
            self.scratch[slot] = vec![0.0; self.settings.max_block_frames as usize];
            self.aligned[slot] = vec![0.0; self.settings.max_block_frames as usize];
            for channel in 0..2 {
                self.delay_line[slot][channel] = vec![0.0; K_MAX_ALIGN_FRAMES];
                self.delay_pos[slot][channel] = 0;
                self.delay_primed[slot][channel] = false;
                self.history[slot][channel] = vec![0.0; K_MAX_ALIGN_FRAMES];
                self.history_pos[slot][channel] = 0;
                self.history_count[slot][channel] = 0;
            }
        }
        self.fade_active = false;
        self.active_slot = 0;
        self.fade_total = 0;
        self.fade_remaining = 0;
        self.normalization_gain = 1.0;
        self.crossfade_count = 0;
        self.fade_slot = 1;
        self.fade_started_local = false;
        self.fade_remaining_local = 0;
        self.fade_total_local = 0;
        self.prepared = true;
        true
    }

    #[must_use]
    pub fn prepared(&self) -> bool {
        self.prepared
    }
    #[must_use]
    pub const fn settings(&self) -> &ConvolutionBlendSettings {
        &self.settings
    }
    #[must_use]
    pub fn busy(&self) -> bool {
        self.fade_active
    }
    #[must_use]
    pub fn wet(&self) -> bool {
        !self.busy() && self.engines[self.active_slot].ready()
    }
    #[must_use]
    pub fn fade_progress(&self) -> f32 {
        if !self.busy() || self.fade_total == 0 {
            return 1.0;
        }
        (1.0 - self.fade_remaining as f32 / self.fade_total as f32).clamp(0.0, 1.0)
    }
    #[must_use]
    pub fn active_slot(&self) -> usize {
        self.active_slot
    }
    #[must_use]
    pub fn latency_frames(&self) -> u32 {
        if !self.prepared {
            return 0;
        }
        let self_latency = self.engines[self.active_slot].latency_frames();
        let other = self.engines[1 - self.active_slot].latency_frames();
        let both = self.engines[0].ready() && self.engines[1].ready();
        if both {
            self_latency.max(other).min(K_MAX_ALIGN_FRAMES as u32)
        } else {
            self_latency
        }
    }
    #[must_use]
    pub fn impulse_frames(&self) -> u32 {
        if self.prepared {
            self.engines[self.active_slot].impulse_frames()
        } else {
            0
        }
    }
    #[must_use]
    pub fn impulse_channels(&self) -> u32 {
        if self.prepared {
            self.engines[self.active_slot].impulse_channels()
        } else {
            0
        }
    }
    #[must_use]
    pub fn normalization_gain(&self) -> f32 {
        self.normalization_gain
    }
    #[must_use]
    pub fn crossfade_count(&self) -> u32 {
        self.crossfade_count
    }
    #[must_use]
    pub fn allocated_bytes(&self) -> usize {
        let engines: usize = self.engines.iter().map(|e| e.allocated_bytes()).sum();
        let scratch: usize = self.scratch.iter().map(|v| v.len() * 4).sum();
        let delay: usize = self.delay_line.iter().flatten().map(|v| v.len() * 4).sum();
        engines + scratch + delay
    }

    fn arm_fade(&mut self, incoming_slot: usize, frames: u32) {
        let sample_rate = self.engines[incoming_slot].sample_rate();
        let seconds = self.settings.crossfade_seconds;
        let mut fade = (sample_rate as f64 * seconds as f64).round() as u32;
        fade = fade.max(1);
        fade = fade.max(frames.min(K_MAX_ALIGN_FRAMES as u32));
        self.fade_slot = incoming_slot;
        self.fade_total = fade;
        self.fade_remaining = fade;
        self.fade_active = true;
    }

    pub fn publish_impulse_response(
        &mut self,
        interleaved: &[f32],
        frames: u32,
        channels: u32,
    ) -> bool {
        if !self.prepared
            || interleaved.is_empty()
            || frames == 0
            || frames > self.settings.max_ir_frames
            || channels == 0
            || channels > kAudioConvolutionMaxChannels
            || interleaved.len() < frames as usize * channels as usize
        {
            return false;
        }
        if self.busy() {
            return false;
        }
        let slot = 1 - self.active_slot;
        let count = frames as usize * channels as usize;
        let mut ir: Vec<f32> = interleaved[..count].iter().map(|&v| sanitize(v)).collect();
        let energy: f32 = ir.iter().map(|v| v * v).sum();
        let mut gain = 1.0f32;
        if self.settings.normalize_energy {
            if energy.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater) || !energy.is_finite()
            {
                return false;
            }
            gain = (self.settings.energy_target / energy).sqrt();
            if !gain.is_finite() {
                return false;
            }
            for sample in &mut ir {
                *sample *= gain;
            }
        }
        if !self.engines[slot].set_impulse_response(&ir, frames, channels) {
            return false;
        }
        let latency = self.engines[slot].latency_frames();
        self.normalization_gain = gain;
        self.arm_fade(slot, latency);
        true
    }

    pub fn publish_dry(&mut self) -> bool {
        if !self.prepared || self.busy() {
            return false;
        }
        let slot = 1 - self.active_slot;
        self.engines[slot].clear_impulse_response();
        if !self.engines[self.active_slot].ready() {
            self.normalization_gain = 1.0;
            return true;
        }
        self.arm_fade(slot, kAudioConvolutionBlockFrames);
        self.normalization_gain = 1.0;
        true
    }

    fn apply_delay(
        &mut self,
        slot: usize,
        channel: usize,
        input: &[f32],
        output: &mut [f32],
        frames: usize,
    ) {
        let latency_self = self.engines[slot].latency_frames() as usize;
        let latency_other = self.engines[1 - slot].latency_frames() as usize;
        if !self.engines[slot].ready()
            || !self.engines[1 - slot].ready()
            || latency_self >= latency_other
        {
            output[..frames].copy_from_slice(&input[..frames]);
            return;
        }
        let delay = (latency_other - latency_self).min(K_MAX_ALIGN_FRAMES);
        if delay == 0 {
            output[..frames].copy_from_slice(&input[..frames]);
            return;
        }
        if !self.delay_primed[slot][channel] {
            let count = self.history_count[slot][channel];
            let from = delay.saturating_sub(count);
            let pos = self.delay_pos[slot][channel];
            let hpos = self.history_pos[slot][channel];
            for offset in 0..delay {
                let mut value = 0.0f32;
                if offset >= from {
                    let history_offset = delay - offset;
                    let history_index =
                        (hpos + K_MAX_ALIGN_FRAMES - history_offset) % K_MAX_ALIGN_FRAMES;
                    value = self.history[slot][channel][history_index];
                }
                self.delay_line[slot][channel]
                    [(pos + K_MAX_ALIGN_FRAMES - delay + offset) % K_MAX_ALIGN_FRAMES] = value;
            }
            self.delay_primed[slot][channel] = true;
        }
        let mut pos = self.delay_pos[slot][channel];
        for index in 0..frames {
            output[index] = self.delay_line[slot][channel]
                [(pos + K_MAX_ALIGN_FRAMES - delay) % K_MAX_ALIGN_FRAMES];
            self.delay_line[slot][channel][pos] = input[index];
            pos = (pos + 1) % K_MAX_ALIGN_FRAMES;
        }
        self.delay_pos[slot][channel] = pos;
    }

    fn record_history(&mut self, slot: usize, channel: usize, samples: &[f32]) {
        let mut pos = self.history_pos[slot][channel];
        for &sample in samples {
            self.history[slot][channel][pos] = sample;
            pos = (pos + 1) % K_MAX_ALIGN_FRAMES;
            if self.history_count[slot][channel] < K_MAX_ALIGN_FRAMES {
                self.history_count[slot][channel] += 1;
            }
        }
        self.history_pos[slot][channel] = pos;
    }

    fn clear_history(&mut self, slot: usize) {
        for channel in 0..2 {
            self.history_pos[slot][channel] = 0;
            self.history_count[slot][channel] = 0;
            self.delay_primed[slot][channel] = false;
        }
    }

    pub fn process(&mut self, input: &[f32], output: &mut [f32], channel: u32) {
        let frames_total = input.len().min(output.len());
        if !self.prepared || channel >= kAudioConvolutionMaxChannels {
            output[..frames_total].fill(0.0);
            return;
        }
        let channel = channel as usize;
        let chunk_limit = self.settings.max_block_frames as usize;
        let mut offset = 0usize;
        while offset < frames_total {
            let count = chunk_limit.min(frames_total - offset);
            if !self.fade_active {
                let active = self.active_slot;
                let mut raw = [0.0f32; 0];
                let _ = &mut raw;
                self.engines[active].process(
                    &input[offset..offset + count],
                    &mut self.scratch[0][..count],
                    channel as u32,
                );
                let raw_copy: Vec<f32> = self.scratch[0][..count].to_vec();
                self.record_history(active, channel, &raw_copy);
                let raw_copy2 = raw_copy.clone();
                self.apply_delay(
                    active,
                    channel,
                    &raw_copy2,
                    &mut output[offset..offset + count],
                    count,
                );
                offset += count;
                continue;
            }

            let active = self.active_slot;
            let incoming = 1 - active;
            if !self.fade_started_local {
                self.engines[incoming].reset();
                for side in 0..2 {
                    for side_channel in 0..2 {
                        self.delay_line[side][side_channel].fill(0.0);
                        self.delay_pos[side][side_channel] = 0;
                        self.delay_primed[side][side_channel] = false;
                    }
                }
                self.clear_history(incoming);
                self.fade_total_local = self.fade_total;
                self.fade_remaining_local = self.fade_total_local;
                self.fade_slot = incoming;
                self.fade_started_local = true;
            }
            self.engines[active].process(
                &input[offset..offset + count],
                &mut self.scratch[0][..count],
                channel as u32,
            );
            self.engines[incoming].process(
                &input[offset..offset + count],
                &mut self.scratch[1][..count],
                channel as u32,
            );
            let old_raw: Vec<f32> = self.scratch[0][..count].to_vec();
            let new_raw: Vec<f32> = self.scratch[1][..count].to_vec();
            let mut aligned_old = vec![0.0f32; count];
            let mut aligned_new = vec![0.0f32; count];
            self.apply_delay(active, channel, &old_raw, &mut aligned_old, count);
            self.apply_delay(incoming, channel, &new_raw, &mut aligned_new, count);
            self.aligned[0][..count].copy_from_slice(&aligned_old);
            self.aligned[1][..count].copy_from_slice(&aligned_new);

            let total = self.fade_total_local as f32;
            let mut remaining = self.fade_remaining_local as f32;
            for index in 0..count {
                let progress = if total > 0.0 {
                    (1.0 - remaining / total).clamp(0.0, 1.0)
                } else {
                    1.0
                };
                let angle = progress * K_HALF_PI;
                output[offset + index] =
                    self.aligned[0][index] * angle.cos() + self.aligned[1][index] * angle.sin();
                if remaining > 0.0 {
                    remaining -= 1.0;
                }
            }
            self.record_history(active, channel, &old_raw);
            self.record_history(incoming, channel, &new_raw);
            if self.fade_remaining_local > count as u32 {
                self.fade_remaining_local -= count as u32;
            } else {
                self.fade_remaining_local = 0;
            }
            self.fade_remaining = self.fade_remaining_local;
            if self.fade_remaining_local == 0 {
                let previous = active;
                self.active_slot = incoming;
                self.fade_active = false;
                self.engines[previous].reset();
                self.clear_history(previous);
                self.fade_started_local = false;
                self.crossfade_count += 1;
            }
            offset += count;
        }
    }
}
