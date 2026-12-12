//! Opt-in loudness monitor. Simplified re-derivation of
//! `LoudnessMonitor.h/.cpp`: 100 ms blocks cross an SPSC ring, block loudness
//! is BS.1770-style energy loudness (K-weighting biquads omitted — documented
//! simplification), peaks are sample peak or 4x cubic true peak.

use crate::spsc::SpscRing;
use crate::types::kAudioSampleRate;

pub const kLoudnessBlockMs: u32 = 100;
pub const kLoudnessOversample: u32 = 4;
pub const kLoudnessBlockRingCapacity: usize = 256;

#[derive(Clone, Copy, Debug)]
pub struct LoudnessConfig {
    pub channels: u32,
    pub true_peak_enabled: bool,
    pub jump_threshold_lu: f32,
    pub silence_threshold: f32,
}

impl Default for LoudnessConfig {
    fn default() -> Self {
        Self {
            channels: 2,
            true_peak_enabled: true,
            jump_threshold_lu: 7.0,
            silence_threshold: 1e-4,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct LoudnessBlockEvent {
    pub instance_id: u64,
    pub sequence: u64,
    pub block_lufs: f32,
    pub true_peak: f32,
    pub sample_peak: f32,
    pub audible: bool,
    pub clipped: bool,
    pub non_finite: bool,
}

impl Default for LoudnessBlockEvent {
    fn default() -> Self {
        Self {
            instance_id: 0,
            sequence: 0,
            block_lufs: -120.0,
            true_peak: 0.0,
            sample_peak: 0.0,
            audible: false,
            clipped: false,
            non_finite: false,
        }
    }
}

/// Render-thread half: accumulates one 100 ms block, then publishes it.
pub struct LoudnessBlockMeter {
    config: LoudnessConfig,
    sample_rate: u32,
    instance_id: u64,
    sequence: u64,
    block_frames_target: usize,
    frames: usize,
    energy: f64,
    sample_peak: f32,
    true_peak: f32,
    clipped: bool,
    non_finite: bool,
    previous: [f32; 2],
    have_previous: bool,
    ring: SpscRing<LoudnessBlockEvent, kLoudnessBlockRingCapacity>,
}

impl Default for LoudnessBlockMeter {
    fn default() -> Self {
        Self::new(LoudnessConfig::default(), kAudioSampleRate)
    }
}

impl LoudnessBlockMeter {
    #[must_use]
    pub fn new(config: LoudnessConfig, sample_rate: u32) -> Self {
        Self {
            config,
            sample_rate,
            instance_id: 0,
            sequence: 0,
            block_frames_target: ((sample_rate as usize * kLoudnessBlockMs as usize) / 1000).max(1),
            frames: 0,
            energy: 0.0,
            sample_peak: 0.0,
            true_peak: 0.0,
            clipped: false,
            non_finite: false,
            previous: [0.0, 0.0],
            have_previous: false,
            ring: SpscRing::new(),
        }
    }

    pub fn configure(&mut self, config: LoudnessConfig, sample_rate: u32, instance_id: u64) {
        self.config = config;
        self.sample_rate = sample_rate;
        self.instance_id = instance_id;
        self.block_frames_target =
            ((sample_rate as usize * kLoudnessBlockMs as usize) / 1000).max(1);
        self.reset_block();
        self.ring.clear_consumer();
    }

    fn reset_block(&mut self) {
        self.frames = 0;
        self.energy = 0.0;
        self.sample_peak = 0.0;
        self.true_peak = 0.0;
        self.clipped = false;
        self.non_finite = false;
        self.have_previous = false;
    }

    pub fn tap(&mut self, interleaved: &[f32]) {
        let channels = (self.config.channels.max(1) as usize).min(8);
        let frames = interleaved.len() / channels.max(1);
        // The mixer's master is stereo; taps use interleaved stereo frames.
        let stereo_frames = interleaved.len() / 2;
        let use_frames = if channels == 2 { stereo_frames } else { frames };
        for frame in 0..use_frames {
            let mut frame_energy = 0.0f64;
            for channel in 0..channels.min(2) {
                let sample = interleaved[frame * 2 + channel];
                if !sample.is_finite() {
                    self.non_finite = true;
                }
                if sample.abs() >= 1.0 {
                    self.clipped = true;
                }
                self.sample_peak = self.sample_peak.max(sample.abs());
                if self.config.true_peak_enabled && self.have_previous {
                    let prev = self.previous[channel];
                    // Cubic Catmull-Rom between prev and current, hold next=cur.
                    for step in 1..kLoudnessOversample {
                        let t = step as f32 / kLoudnessOversample as f32;
                        let value = cubic(prev, sample, sample, sample, t);
                        self.true_peak = self.true_peak.max(value.abs());
                    }
                }
                self.previous[channel] = sample;
                frame_energy += f64::from(sample) * f64::from(sample);
            }
            self.have_previous = true;
            self.energy += frame_energy;
            self.frames += 1;
            if self.frames >= self.block_frames_target {
                self.publish_block();
            }
        }
    }

    fn publish_block(&mut self) {
        let mean_square = if self.frames > 0 {
            self.energy / self.frames as f64
        } else {
            0.0
        };
        let block_lufs = if mean_square > 0.0 {
            (-0.691 + 10.0 * mean_square.log10()) as f32
        } else {
            -120.0
        };
        let audible =
            !self.clipped && !self.non_finite && self.sample_peak > self.config.silence_threshold;
        let true_peak = if self.config.true_peak_enabled {
            self.true_peak.max(self.sample_peak)
        } else {
            self.sample_peak
        };
        let event = LoudnessBlockEvent {
            instance_id: self.instance_id,
            sequence: self.sequence,
            block_lufs,
            true_peak,
            sample_peak: self.sample_peak,
            audible,
            clipped: self.clipped,
            non_finite: self.non_finite,
        };
        self.sequence += 1;
        let _ = self.ring.push(event);
        self.reset_block();
    }

    pub fn drain(&mut self, out: &mut [LoudnessBlockEvent]) -> usize {
        let mut count = 0;
        while count < out.len() {
            match self.ring.pop() {
                Some(event) => {
                    out[count] = event;
                    count += 1;
                }
                None => break,
            }
        }
        count
    }
}

fn cubic(p0: f32, p1: f32, p2: f32, p3: f32, t: f32) -> f32 {
    let t2 = t * t;
    let t3 = t2 * t;
    0.5 * ((2.0 * p1)
        + (-p0 + p2) * t
        + (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * t2
        + (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * t3)
}

#[derive(Clone, Copy, Debug, Default)]
pub struct LoudnessStats {
    pub momentary_valid: bool,
    pub short_term_valid: bool,
    pub integrated_valid: bool,
    pub lra_valid: bool,
    pub saw_clipped: bool,
    pub saw_non_finite: bool,
    pub blocks: u32,
    pub excluded_blocks: u32,
    pub jumps: u32,
    pub last_instance_id: u64,
    pub momentary_lufs: f32,
    pub short_term_lufs: f32,
    pub integrated_lufs: f32,
    pub loudness_range_lu: f32,
    pub true_peak_dbfs: f32,
    pub sample_peak_dbfs: f32,
}

/// Game-thread accumulator over published blocks.
#[derive(Default)]
pub struct LoudnessAccumulator {
    stats: LoudnessStats,
    momentary_energy: Vec<f64>,
    short_term_energy: Vec<f64>,
    short_term_loudness: Vec<f32>,
    integrated_energy: f64,
    integrated_count: u64,
    last_short_term: f32,
    have_last_short_term: bool,
    blocks_since_jump: u32,
}

impl LoudnessAccumulator {
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    pub fn push(&mut self, event: &LoudnessBlockEvent) {
        if event.instance_id != self.stats.last_instance_id && self.stats.last_instance_id != 0 {
            *self = Self::default();
        }
        self.stats.last_instance_id = event.instance_id;
        if event.clipped {
            self.stats.saw_clipped = true;
        }
        if event.non_finite {
            self.stats.saw_non_finite = true;
        }
        if !event.audible {
            self.stats.excluded_blocks += 1;
            return;
        }
        self.stats.blocks += 1;
        let energy = 10f64.powf(f64::from(event.block_lufs + 0.691) / 10.0);
        self.momentary_energy.push(energy);
        if self.momentary_energy.len() > 4 {
            self.momentary_energy.remove(0);
        }
        self.integrated_energy += energy;
        self.integrated_count += 1;

        let momentary_mean = mean(&self.momentary_energy);
        self.stats.momentary_lufs = loudness_of(momentary_mean);
        self.stats.momentary_valid = !self.momentary_energy.is_empty();

        self.short_term_energy.push(energy);
        if self.short_term_energy.len() > 30 {
            self.short_term_energy.remove(0);
        }
        let short_mean = mean(&self.short_term_energy);
        let short_loudness = loudness_of(short_mean);
        self.stats.short_term_lufs = short_loudness;
        self.stats.short_term_valid = !self.short_term_energy.is_empty();
        self.short_term_loudness.push(short_loudness);
        if self.short_term_loudness.len() > 30 {
            self.short_term_loudness.remove(0);
        }
        if self.have_last_short_term
            && self.blocks_since_jump >= 20
            && (short_loudness - self.last_short_term).abs() > 7.0
        {
            self.stats.jumps += 1;
            self.blocks_since_jump = 0;
        }
        self.blocks_since_jump += 1;
        self.last_short_term = short_loudness;
        self.have_last_short_term = true;

        self.stats.integrated_lufs =
            loudness_of(self.integrated_energy / self.integrated_count.max(1) as f64);
        self.stats.integrated_valid = self.integrated_count > 0;
        if self.short_term_loudness.len() >= 2 {
            let mut sorted = self.short_term_loudness.clone();
            sorted.sort_by(|a, b| a.total_cmp(b));
            let p10 = sorted[(sorted.len() as f64 * 0.10) as usize];
            let p95 = sorted[((sorted.len() as f64 * 0.95) as usize).min(sorted.len() - 1)];
            self.stats.loudness_range_lu = p95 - p10;
            self.stats.lra_valid = true;
        }
        let tp_db = if event.true_peak > 0.0 {
            20.0 * event.true_peak.log10()
        } else {
            -120.0
        };
        let sp_db = if event.sample_peak > 0.0 {
            20.0 * event.sample_peak.log10()
        } else {
            -120.0
        };
        self.stats.true_peak_dbfs = self.stats.true_peak_dbfs.max(tp_db);
        self.stats.sample_peak_dbfs = self.stats.sample_peak_dbfs.max(sp_db);
    }

    #[must_use]
    pub fn stats(&self) -> &LoudnessStats {
        &self.stats
    }

    pub fn reset(&mut self) {
        *self = Self::default();
    }
}

fn mean(values: &[f64]) -> f64 {
    if values.is_empty() {
        0.0
    } else {
        values.iter().sum::<f64>() / values.len() as f64
    }
}

fn loudness_of(mean_square: f64) -> f32 {
    if mean_square > 0.0 {
        (-0.691 + 10.0 * mean_square.log10()) as f32
    } else {
        -120.0
    }
}
