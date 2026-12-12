//! Fixed DSP node set for the bus graph. Ported from `AudioDsp.h/.cpp`:
//! gain, 3-band EQ (biquads), compressor, limiter, Freeverb-style reverb
//! and feedback delay. Every node is allocation-free after `prepare()` and
//! flushes non-finite/denormal samples so a bad parameter cannot poison
//! the mix. The convolution node delegates to `convolution.rs`.

use crate::convolution::{
    AudioConvolution, kAudioConvolutionMaxChannels, kAudioConvolutionMaxIrFrames,
};
use crate::types::{clamp_finite, db_to_linear, linear_to_db};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AudioDspType {
    Gain = 0,
    Eq3 = 1,
    Compressor = 2,
    Limiter = 3,
    Reverb = 4,
    Delay = 5,
    Convolution = 6,
}

impl AudioDspType {
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::Gain => "gain",
            Self::Eq3 => "eq3",
            Self::Compressor => "compressor",
            Self::Limiter => "limiter",
            Self::Reverb => "reverb",
            Self::Delay => "delay",
            Self::Convolution => "convolution",
        }
    }
}

pub const kAudioDspReverbCombs: usize = 8;
pub const kAudioDspReverbAllpasses: usize = 4;
pub const kAudioDspMaxDelaySeconds: f32 = 2.0;
pub const kAudioDspMaxPreDelaySeconds: f32 = 0.25;
pub const kAudioDspMinCutoffHz: f32 = 20.0;
pub const kAudioDspMaxFrequencyHz: f32 = 20000.0;

const REVERB_INPUT_GAIN: f32 = 0.015;
const REVERB_ALLPASS_FEEDBACK: f32 = 0.5;
const COMB_TUNING: [u32; kAudioDspReverbCombs] = [1116, 1188, 1277, 1356, 1422, 1491, 1557, 1617];
const ALLPASS_TUNING: [u32; kAudioDspReverbAllpasses] = [556, 441, 341, 225];
const STEREO_SPREAD: u32 = 23;

#[derive(Clone, Copy, Debug)]
pub struct AudioDspParams {
    pub gain_db: f32,
    pub eq_low_gain_db: f32,
    pub eq_mid_gain_db: f32,
    pub eq_high_gain_db: f32,
    pub eq_low_hz: f32,
    pub eq_mid_hz: f32,
    pub eq_high_hz: f32,
    pub eq_q: f32,
    pub threshold_db: f32,
    pub ratio: f32,
    pub attack_ms: f32,
    pub release_ms: f32,
    pub makeup_db: f32,
    pub mix: f32,
    pub ceiling_db: f32,
    pub limiter_release_ms: f32,
    pub room_size: f32,
    pub damping: f32,
    pub width: f32,
    pub wet: f32,
    pub dry: f32,
    pub delay_ms: f32,
    pub feedback: f32,
    pub pre_delay_ms: f32,
}

impl Default for AudioDspParams {
    fn default() -> Self {
        Self {
            gain_db: 0.0,
            eq_low_gain_db: 0.0,
            eq_mid_gain_db: 0.0,
            eq_high_gain_db: 0.0,
            eq_low_hz: 200.0,
            eq_mid_hz: 1000.0,
            eq_high_hz: 4000.0,
            eq_q: std::f32::consts::FRAC_1_SQRT_2,
            threshold_db: -18.0,
            ratio: 4.0,
            attack_ms: 10.0,
            release_ms: 100.0,
            makeup_db: 0.0,
            mix: 1.0,
            ceiling_db: -0.3,
            limiter_release_ms: 50.0,
            room_size: 0.5,
            damping: 0.5,
            width: 1.0,
            wet: 0.33,
            dry: 0.67,
            delay_ms: 250.0,
            feedback: 0.35,
            pre_delay_ms: 0.0,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct AudioBiquad {
    pub b0: f32,
    pub b1: f32,
    pub b2: f32,
    pub a1: f32,
    pub a2: f32,
    pub z1: [f32; 2],
    pub z2: [f32; 2],
}

impl Default for AudioBiquad {
    fn default() -> Self {
        Self {
            b0: 1.0,
            b1: 0.0,
            b2: 0.0,
            a1: 0.0,
            a2: 0.0,
            z1: [0.0; 2],
            z2: [0.0; 2],
        }
    }
}

fn sanitize(sample: f32) -> f32 {
    if !sample.is_finite() || sample.abs() < 1e-20 {
        0.0
    } else {
        sample
    }
}

fn scaled_delay(tuning: u32, scale: f32, extra: u32) -> usize {
    let scaled = tuning as f32 * scale;
    let base = if scaled < 1.0 {
        1usize
    } else {
        scaled as usize
    };
    (base + extra as usize).max(1)
}

fn set_peaking(filter: &mut AudioBiquad, frequency: f32, gain_db: f32, q: f32, sample_rate: f32) {
    let nyquist = sample_rate * 0.49;
    let frequency = clamp_finite(frequency, kAudioDspMinCutoffHz, nyquist);
    let gain_db = clamp_finite(gain_db, -24.0, 24.0);
    let q = clamp_finite(q, 0.1, 10.0);
    let a = 10f32.powf(gain_db / 40.0);
    let omega = 2.0 * std::f32::consts::PI * frequency / sample_rate;
    let sin_v = omega.sin();
    let cos_v = omega.cos();
    let alpha = sin_v / (2.0 * q);
    let a0 = 1.0 + alpha / a;
    filter.b0 = (1.0 + alpha * a) / a0;
    filter.b1 = (-2.0 * cos_v) / a0;
    filter.b2 = (1.0 - alpha * a) / a0;
    filter.a1 = (-2.0 * cos_v) / a0;
    filter.a2 = (1.0 - alpha / a) / a0;
}

fn set_low_shelf(filter: &mut AudioBiquad, frequency: f32, gain_db: f32, sample_rate: f32) {
    let nyquist = sample_rate * 0.49;
    let frequency = clamp_finite(frequency, kAudioDspMinCutoffHz, nyquist);
    let gain_db = clamp_finite(gain_db, -24.0, 24.0);
    let a = 10f32.powf(gain_db / 40.0);
    let omega = 2.0 * std::f32::consts::PI * frequency / sample_rate;
    let sin_v = omega.sin();
    let cos_v = omega.cos();
    let beta = 2.0 * a.sqrt() * (sin_v * std::f32::consts::FRAC_1_SQRT_2);
    let a0 = (a + 1.0) + (a - 1.0) * cos_v + beta;
    filter.b0 = (a * ((a + 1.0) - (a - 1.0) * cos_v + beta)) / a0;
    filter.b1 = (2.0 * a * ((a - 1.0) - (a + 1.0) * cos_v)) / a0;
    filter.b2 = (a * ((a + 1.0) - (a - 1.0) * cos_v - beta)) / a0;
    filter.a1 = (-2.0 * ((a - 1.0) + (a + 1.0) * cos_v)) / a0;
    filter.a2 = ((a + 1.0) + (a - 1.0) * cos_v - beta) / a0;
}

fn set_high_shelf(filter: &mut AudioBiquad, frequency: f32, gain_db: f32, sample_rate: f32) {
    let nyquist = sample_rate * 0.49;
    let frequency = clamp_finite(frequency, kAudioDspMinCutoffHz, nyquist);
    let gain_db = clamp_finite(gain_db, -24.0, 24.0);
    let a = 10f32.powf(gain_db / 40.0);
    let omega = 2.0 * std::f32::consts::PI * frequency / sample_rate;
    let sin_v = omega.sin();
    let cos_v = omega.cos();
    let beta = 2.0 * a.sqrt() * (sin_v * std::f32::consts::FRAC_1_SQRT_2);
    let a0 = (a + 1.0) - (a - 1.0) * cos_v + beta;
    filter.b0 = (a * ((a + 1.0) + (a - 1.0) * cos_v + beta)) / a0;
    filter.b1 = (-2.0 * a * ((a - 1.0) + (a + 1.0) * cos_v)) / a0;
    filter.b2 = (a * ((a + 1.0) + (a - 1.0) * cos_v - beta)) / a0;
    filter.a1 = (2.0 * ((a - 1.0) - (a + 1.0) * cos_v)) / a0;
    filter.a2 = ((a + 1.0) - (a - 1.0) * cos_v - beta) / a0;
}

fn biquad_process(filter: &mut AudioBiquad, input: f32, channel: usize) -> f32 {
    let channel = channel & 1;
    let output = filter.b0 * input + filter.z1[channel];
    filter.z1[channel] = filter.b1 * input - filter.a1 * output + filter.z2[channel];
    filter.z2[channel] = filter.b2 * input - filter.a2 * output;
    if !filter.z1[channel].is_finite() || !filter.z2[channel].is_finite() {
        filter.z1[channel] = 0.0;
        filter.z2[channel] = 0.0;
        return 0.0;
    }
    filter.z1[channel] = sanitize(filter.z1[channel]);
    filter.z2[channel] = sanitize(filter.z2[channel]);
    output
}

fn time_coefficient(milliseconds: f32, sample_rate: f32) -> f32 {
    let seconds = clamp_finite(milliseconds, 0.01, 2000.0) * 0.001;
    (-1.0f32 / (seconds * sample_rate)).exp()
}

#[derive(Default)]
struct ReverbState {
    comb: [Vec<f32>; kAudioDspReverbCombs * 2],
    comb_pos: [usize; kAudioDspReverbCombs * 2],
    comb_store: [f32; kAudioDspReverbCombs * 2],
    allpass: [Vec<f32>; kAudioDspReverbAllpasses * 2],
    allpass_pos: [usize; kAudioDspReverbAllpasses * 2],
}

pub struct AudioDspNode {
    ty: AudioDspType,
    params: AudioDspParams,
    sample_rate: u32,
    prepared: bool,
    enabled: bool,
    dirty: bool,
    eq_low: AudioBiquad,
    eq_mid: AudioBiquad,
    eq_high: AudioBiquad,
    comp_gr_db: f32,
    comp_attack_coeff: f32,
    comp_release_coeff: f32,
    comp_makeup: f32,
    comp_mix: f32,
    limiter_gain: f32,
    limiter_ceiling: f32,
    limiter_release_coeff: f32,
    reverb: ReverbState,
    delay_buffer: Vec<f32>,
    delay_pos: usize,
    delay_frames: usize,
    convolution: AudioConvolution,
    ir_interleaved: Vec<f32>,
    ir_frames: u32,
    ir_channels: u32,
    ir_sample_rate: u32,
    pre_delay_buffer: Vec<f32>,
    pre_delay_frames: usize,
    pre_delay_pos: usize,
    conv_pre_delay_frames: f32,
    conv_pre_delay_coeff: f32,
    conv_control_coeff: f32,
    conv_gain: f32,
    conv_wet: f32,
    conv_dry: f32,
}

impl Default for AudioDspNode {
    fn default() -> Self {
        Self::new(AudioDspType::Gain, AudioDspParams::default())
    }
}

impl AudioDspNode {
    #[must_use]
    pub fn new(ty: AudioDspType, params: AudioDspParams) -> Self {
        Self {
            ty,
            params,
            sample_rate: 48000,
            prepared: false,
            enabled: true,
            dirty: true,
            eq_low: AudioBiquad::default(),
            eq_mid: AudioBiquad::default(),
            eq_high: AudioBiquad::default(),
            comp_gr_db: 0.0,
            comp_attack_coeff: 0.0,
            comp_release_coeff: 0.0,
            comp_makeup: 1.0,
            comp_mix: 1.0,
            limiter_gain: 1.0,
            limiter_ceiling: 1.0,
            limiter_release_coeff: 0.0,
            reverb: ReverbState::default(),
            delay_buffer: Vec::new(),
            delay_pos: 0,
            delay_frames: 1,
            convolution: AudioConvolution::new(),
            ir_interleaved: Vec::new(),
            ir_frames: 0,
            ir_channels: 0,
            ir_sample_rate: 48000,
            pre_delay_buffer: Vec::new(),
            pre_delay_frames: 1,
            pre_delay_pos: 0,
            conv_pre_delay_frames: 0.0,
            conv_pre_delay_coeff: 0.0,
            conv_control_coeff: 0.0,
            conv_gain: 1.0,
            conv_wet: 1.0,
            conv_dry: 0.0,
        }
    }

    pub fn prepare(&mut self, sample_rate: u32) {
        self.sample_rate = sample_rate.max(8000);
        self.prepared = true;
        self.dirty = true;
        match self.ty {
            AudioDspType::Reverb => {
                let scale = self.sample_rate as f32 / 44100.0;
                for (index, &tuning) in COMB_TUNING.iter().enumerate() {
                    let left = scaled_delay(tuning, scale, 0);
                    let right = scaled_delay(tuning, scale, STEREO_SPREAD);
                    self.reverb.comb[index * 2].assign_len(left);
                    self.reverb.comb[index * 2 + 1].assign_len(right);
                }
                for (index, &tuning) in ALLPASS_TUNING.iter().enumerate() {
                    let left = scaled_delay(tuning, scale, 0);
                    let right = scaled_delay(tuning, scale, STEREO_SPREAD);
                    self.reverb.allpass[index * 2].assign_len(left);
                    self.reverb.allpass[index * 2 + 1].assign_len(right);
                }
            }
            AudioDspType::Delay => {
                let max_frames = (kAudioDspMaxDelaySeconds * self.sample_rate as f32) as usize + 1;
                self.delay_buffer.assign_len(max_frames * 2);
                self.delay_frames = max_frames;
                self.delay_pos = 0;
            }
            AudioDspType::Convolution => {
                self.pre_delay_frames =
                    (self.sample_rate as f32 * kAudioDspMaxPreDelaySeconds) as usize + 2;
                self.pre_delay_buffer.assign_len(self.pre_delay_frames * 2);
                self.pre_delay_pos = 0;
                self.conv_pre_delay_coeff = (-1.0f32 / (0.02 * self.sample_rate as f32)).exp();
                self.conv_control_coeff = (-1.0f32 / (0.005 * self.sample_rate as f32)).exp();
                self.convolution.clear_impulse_response();
                let _ = self
                    .convolution
                    .prepare(self.sample_rate, kAudioConvolutionMaxIrFrames);
                if self.ir_frames > 0
                    && !self.ir_interleaved.is_empty()
                    && self.ir_sample_rate != self.sample_rate
                {
                    self.resample_ir();
                }
                if self.ir_frames > 0 && !self.ir_interleaved.is_empty() {
                    let ir = self.ir_interleaved.clone();
                    let _ = self.convolution.set_impulse_response(
                        &ir,
                        self.ir_frames,
                        self.ir_channels,
                    );
                }
            }
            _ => {}
        }
        self.reset();
    }

    fn resample_ir(&mut self) {
        let source_frames = self.ir_frames as usize;
        let target = ((source_frames as u64 * u64::from(self.sample_rate)
            + u64::from(self.ir_sample_rate / 2))
            / u64::from(self.ir_sample_rate.max(1))) as usize;
        if target == 0 || target as u32 > kAudioConvolutionMaxIrFrames {
            self.ir_interleaved.clear();
            self.ir_frames = 0;
            self.ir_channels = 0;
            self.ir_sample_rate = self.sample_rate;
            return;
        }
        let ratio = self.ir_sample_rate as f64 / self.sample_rate as f64;
        let channels = self.ir_channels as usize;
        let mut resampled = vec![0.0f32; target * channels];
        for frame in 0..target {
            let position = frame as f64 * ratio;
            let index0 = (position as usize).min(source_frames - 1);
            let index1 = (index0 + 1).min(source_frames - 1);
            let fraction = (position - index0 as f64) as f32;
            for channel in 0..channels {
                let a = self.ir_interleaved[index0 * channels + channel];
                let b = self.ir_interleaved[index1 * channels + channel];
                resampled[frame * channels + channel] = a + (b - a) * fraction;
            }
        }
        self.ir_interleaved = resampled;
        self.ir_frames = target as u32;
        self.ir_sample_rate = self.sample_rate;
    }

    pub fn reset(&mut self) {
        for filter in [&mut self.eq_low, &mut self.eq_mid, &mut self.eq_high] {
            filter.z1 = [0.0; 2];
            filter.z2 = [0.0; 2];
        }
        self.comp_gr_db = 0.0;
        self.limiter_gain = 1.0;
        for buffer in self.reverb.comb.iter_mut() {
            buffer.fill(0.0);
        }
        for buffer in self.reverb.allpass.iter_mut() {
            buffer.fill(0.0);
        }
        self.reverb.comb_pos = [0; kAudioDspReverbCombs * 2];
        self.reverb.comb_store = [0.0; kAudioDspReverbCombs * 2];
        self.reverb.allpass_pos = [0; kAudioDspReverbAllpasses * 2];
        self.delay_buffer.fill(0.0);
        self.delay_pos = 0;
        self.convolution.reset();
        self.pre_delay_buffer.fill(0.0);
        self.pre_delay_pos = 0;
        let pre_delay_samples = clamp_finite(
            self.params.pre_delay_ms,
            0.0,
            kAudioDspMaxPreDelaySeconds * 1000.0,
        ) * 0.001
            * self.sample_rate as f32;
        self.conv_pre_delay_frames = pre_delay_samples.floor() + 0.5;
        self.conv_gain = db_to_linear(clamp_finite(self.params.gain_db, -96.0, 24.0));
        self.conv_wet = clamp_finite(self.params.wet, 0.0, 2.0);
        self.conv_dry = clamp_finite(self.params.dry, 0.0, 2.0);
        self.dirty = true;
    }

    pub fn set_type(&mut self, ty: AudioDspType) {
        self.ty = ty;
    }

    pub fn set_params(&mut self, params: AudioDspParams) {
        self.params = params;
        self.dirty = true;
    }

    #[must_use]
    pub fn params(&self) -> &AudioDspParams {
        &self.params
    }

    pub fn set_impulse_response(
        &mut self,
        interleaved: &[f32],
        frames: u32,
        channels: u32,
    ) -> bool {
        if self.ty != AudioDspType::Convolution
            || frames == 0
            || frames > kAudioConvolutionMaxIrFrames
            || channels == 0
            || channels > kAudioConvolutionMaxChannels
            || interleaved.len() < frames as usize * channels as usize
        {
            self.ir_interleaved.clear();
            self.ir_frames = 0;
            self.ir_channels = 0;
            self.convolution.clear_impulse_response();
            return false;
        }
        self.ir_frames = frames;
        self.ir_channels = channels;
        self.ir_sample_rate = self.sample_rate;
        self.ir_interleaved = interleaved[..frames as usize * channels as usize].to_vec();
        if self.prepared {
            self.pre_delay_buffer.fill(0.0);
            self.pre_delay_pos = 0;
            let ir = self.ir_interleaved.clone();
            return self.convolution.set_impulse_response(&ir, frames, channels);
        }
        true
    }

    #[must_use]
    pub fn impulse_response_frames(&self) -> u32 {
        self.ir_frames
    }

    #[must_use]
    pub fn convolution_latency_frames(&self) -> u32 {
        self.convolution.latency_frames()
    }

    #[must_use]
    pub fn convolution_ready(&self) -> bool {
        self.convolution.ready()
    }

    #[must_use]
    pub fn convolution_direct(&self) -> bool {
        self.convolution.direct_mode()
    }

    #[must_use]
    pub fn convolution_allocated_bytes(&self) -> usize {
        self.convolution.allocated_bytes() + self.pre_delay_buffer.len() * 4
    }

    pub fn set_enabled(&mut self, enabled: bool) {
        self.enabled = enabled;
    }

    #[must_use]
    pub fn enabled(&self) -> bool {
        self.enabled
    }

    #[must_use]
    pub fn prepared(&self) -> bool {
        self.prepared
    }

    #[must_use]
    pub fn ty(&self) -> AudioDspType {
        self.ty
    }

    #[must_use]
    pub fn sample_rate(&self) -> u32 {
        self.sample_rate
    }

    fn rebuild_coefficients(&mut self) {
        let rate = self.sample_rate as f32;
        match self.ty {
            AudioDspType::Eq3 => {
                set_low_shelf(
                    &mut self.eq_low,
                    self.params.eq_low_hz,
                    self.params.eq_low_gain_db,
                    rate,
                );
                set_peaking(
                    &mut self.eq_mid,
                    self.params.eq_mid_hz,
                    self.params.eq_mid_gain_db,
                    self.params.eq_q,
                    rate,
                );
                set_high_shelf(
                    &mut self.eq_high,
                    self.params.eq_high_hz,
                    self.params.eq_high_gain_db,
                    rate,
                );
            }
            AudioDspType::Compressor => {
                self.comp_attack_coeff = time_coefficient(self.params.attack_ms, rate);
                self.comp_release_coeff = time_coefficient(self.params.release_ms, rate);
                self.comp_makeup = db_to_linear(clamp_finite(self.params.makeup_db, -24.0, 24.0));
                self.comp_mix = clamp_finite(self.params.mix, 0.0, 1.0);
            }
            AudioDspType::Limiter => {
                self.limiter_ceiling =
                    db_to_linear(clamp_finite(self.params.ceiling_db, -60.0, 0.0));
                self.limiter_release_coeff = time_coefficient(self.params.limiter_release_ms, rate);
            }
            _ => {}
        }
        self.dirty = false;
    }

    pub fn process(&mut self, interleaved: &mut [f32]) {
        let frames = interleaved.len() / 2;
        if !self.prepared || frames == 0 || !self.enabled {
            return;
        }
        if self.dirty {
            self.rebuild_coefficients();
        }
        match self.ty {
            AudioDspType::Gain => self.process_gain(interleaved),
            AudioDspType::Eq3 => self.process_eq(interleaved),
            AudioDspType::Compressor => self.process_compressor(interleaved),
            AudioDspType::Limiter => self.process_limiter(interleaved),
            AudioDspType::Reverb => self.process_reverb(interleaved),
            AudioDspType::Delay => self.process_delay(interleaved),
            AudioDspType::Convolution => self.process_convolution(interleaved),
        }
    }

    #[must_use]
    pub fn gain_reduction_db(&self) -> f32 {
        match self.ty {
            AudioDspType::Compressor => self.comp_gr_db,
            AudioDspType::Limiter if self.limiter_gain < 1.0 => -linear_to_db(self.limiter_gain),
            _ => 0.0,
        }
    }

    fn process_gain(&mut self, interleaved: &mut [f32]) {
        let gain = db_to_linear(clamp_finite(self.params.gain_db, -96.0, 24.0));
        for sample in interleaved {
            *sample = sanitize(*sample * gain);
        }
    }

    fn process_eq(&mut self, interleaved: &mut [f32]) {
        for frame in 0..interleaved.len() / 2 {
            for channel in 0..2 {
                let index = frame * 2 + channel;
                let mut sample = sanitize(interleaved[index]);
                sample = biquad_process(&mut self.eq_low, sample, channel);
                sample = biquad_process(&mut self.eq_mid, sample, channel);
                sample = biquad_process(&mut self.eq_high, sample, channel);
                interleaved[index] = sanitize(sample);
            }
        }
    }

    fn process_compressor(&mut self, interleaved: &mut [f32]) {
        let threshold = clamp_finite(self.params.threshold_db, -96.0, 24.0);
        let ratio = clamp_finite(self.params.ratio, 1.0, 40.0);
        let slope = 1.0 - 1.0 / ratio;
        for frame in 0..interleaved.len() / 2 {
            let index = frame * 2;
            let left = sanitize(interleaved[index]);
            let right = sanitize(interleaved[index + 1]);
            let detector = left.abs().max(right.abs());
            let level_db = linear_to_db(detector);
            let over_db = if level_db > threshold {
                level_db - threshold
            } else {
                0.0
            };
            let target_gr = over_db * slope;
            let coeff = if target_gr > self.comp_gr_db {
                self.comp_attack_coeff
            } else {
                self.comp_release_coeff
            };
            self.comp_gr_db = coeff * self.comp_gr_db + (1.0 - coeff) * target_gr;
            self.comp_gr_db = clamp_finite(self.comp_gr_db, 0.0, 96.0);
            let gain = db_to_linear(-self.comp_gr_db) * self.comp_makeup;
            interleaved[index] = sanitize(left + (left * gain - left) * self.comp_mix);
            interleaved[index + 1] = sanitize(right + (right * gain - right) * self.comp_mix);
        }
    }

    fn process_limiter(&mut self, interleaved: &mut [f32]) {
        let ceiling = if self.limiter_ceiling > 0.0 {
            self.limiter_ceiling
        } else {
            1.0
        };
        for frame in 0..interleaved.len() / 2 {
            let index = frame * 2;
            let mut left = sanitize(interleaved[index]);
            let mut right = sanitize(interleaved[index + 1]);
            let peak = left.abs().max(right.abs());
            let target = if peak > ceiling { ceiling / peak } else { 1.0 };
            if target < self.limiter_gain {
                self.limiter_gain = target;
            } else {
                self.limiter_gain += (1.0 - self.limiter_gain) * (1.0 - self.limiter_release_coeff);
            }
            self.limiter_gain = clamp_finite(self.limiter_gain, 0.0, 1.0);
            left *= self.limiter_gain;
            right *= self.limiter_gain;
            interleaved[index] = left.clamp(-ceiling, ceiling);
            interleaved[index + 1] = right.clamp(-ceiling, ceiling);
        }
    }

    fn process_reverb(&mut self, interleaved: &mut [f32]) {
        let room_size = clamp_finite(self.params.room_size, 0.0, 1.0);
        let damping = clamp_finite(self.params.damping, 0.0, 1.0);
        let width = clamp_finite(self.params.width, 0.0, 1.0);
        let wet = clamp_finite(self.params.wet, 0.0, 2.0);
        let dry = clamp_finite(self.params.dry, 0.0, 2.0);
        let feedback = 0.7 + room_size * 0.28;
        let damp1 = damping * 0.4;
        let damp2 = 1.0 - damp1;
        let wet1 = wet * (width * 0.5 + 0.5);
        let wet2 = wet * ((1.0 - width) * 0.5);
        for frame in 0..interleaved.len() / 2 {
            let index = frame * 2;
            let input_left = sanitize(interleaved[index]);
            let input_right = sanitize(interleaved[index + 1]);
            let mono_input = (input_left + input_right) * REVERB_INPUT_GAIN;
            let mut reverb_out = [0.0f32; 2];
            for (channel, out_slot) in reverb_out.iter_mut().enumerate() {
                let mut sum = 0.0f32;
                for comb in 0..kAudioDspReverbCombs {
                    let slot = comb * 2 + channel;
                    let buffer = &mut self.reverb.comb[slot];
                    if buffer.is_empty() {
                        continue;
                    }
                    let position = self.reverb.comb_pos[slot];
                    let delayed = buffer[position];
                    let store = &mut self.reverb.comb_store[slot];
                    *store = sanitize(delayed * damp2 + *store * damp1);
                    buffer[position] = sanitize(mono_input + *store * feedback);
                    let next = position + 1;
                    self.reverb.comb_pos[slot] = if next >= buffer.len() { 0 } else { next };
                    sum += delayed;
                }
                for pass in 0..kAudioDspReverbAllpasses {
                    let slot = pass * 2 + channel;
                    let buffer = &mut self.reverb.allpass[slot];
                    if buffer.is_empty() {
                        continue;
                    }
                    let position = self.reverb.allpass_pos[slot];
                    let delayed = buffer[position];
                    let output = -sum + delayed;
                    buffer[position] = sanitize(sum + delayed * REVERB_ALLPASS_FEEDBACK);
                    let next = position + 1;
                    self.reverb.allpass_pos[slot] = if next >= buffer.len() { 0 } else { next };
                    sum = output;
                }
                *out_slot = sanitize(sum);
            }
            interleaved[index] =
                sanitize(dry * input_left + wet1 * reverb_out[0] + wet2 * reverb_out[1]);
            interleaved[index + 1] =
                sanitize(dry * input_right + wet1 * reverb_out[1] + wet2 * reverb_out[0]);
        }
    }

    fn process_delay(&mut self, interleaved: &mut [f32]) {
        if self.delay_buffer.is_empty() {
            return;
        }
        let total_frames = self.delay_buffer.len() / 2;
        let delay_ms = clamp_finite(self.params.delay_ms, 1.0, kAudioDspMaxDelaySeconds * 1000.0);
        let requested = ((delay_ms * 0.001) * self.sample_rate as f32) as usize;
        let requested = requested.clamp(
            1,
            if total_frames > 1 {
                total_frames - 1
            } else {
                1
            },
        );
        let wet = clamp_finite(self.params.wet, 0.0, 2.0);
        let dry = clamp_finite(self.params.dry, 0.0, 2.0);
        let feedback = clamp_finite(self.params.feedback, 0.0, 0.95);
        for frame in 0..interleaved.len() / 2 {
            let index = frame * 2;
            let input_left = sanitize(interleaved[index]);
            let input_right = sanitize(interleaved[index + 1]);
            let write = self.delay_pos;
            let read = (self.delay_pos + total_frames - requested) % total_frames;
            let (delayed_left, delayed_right) =
                (self.delay_buffer[read * 2], self.delay_buffer[read * 2 + 1]);
            self.delay_buffer[write * 2] = sanitize(input_left + delayed_left * feedback);
            self.delay_buffer[write * 2 + 1] = sanitize(input_right + delayed_right * feedback);
            interleaved[index] = sanitize(dry * input_left + wet * delayed_left);
            interleaved[index + 1] = sanitize(dry * input_right + wet * delayed_right);
            self.delay_pos = (self.delay_pos + 1) % total_frames;
        }
    }

    fn process_convolution(&mut self, interleaved: &mut [f32]) {
        if !self.convolution.ready() || self.pre_delay_buffer.is_empty() {
            return;
        }
        let wet_target = clamp_finite(self.params.wet, 0.0, 2.0);
        let dry_target = clamp_finite(self.params.dry, 0.0, 2.0);
        let gain_target = db_to_linear(clamp_finite(self.params.gain_db, -96.0, 24.0));
        let pre_delay_samples = clamp_finite(
            self.params.pre_delay_ms,
            0.0,
            kAudioDspMaxPreDelaySeconds * 1000.0,
        ) * 0.001
            * self.sample_rate as f32;
        let pre_delay_target = pre_delay_samples.floor() + 0.5;
        let frames_total = interleaved.len() / 2;
        const CHUNK: usize = 512;
        let mut input_chunk = [[0.0f32; 512]; 2];
        let mut output_chunk = [0.0f32; 512];
        let mut wet_chunk = [0.0f32; 512];
        let mut dry_chunk = [0.0f32; 512];
        let mut gain_chunk = [0.0f32; 512];
        let mut offset = 0usize;
        while offset < frames_total {
            let count = CHUNK.min(frames_total - offset);
            for frame in 0..count {
                let index = (offset + frame) * 2;
                self.conv_wet += (wet_target - self.conv_wet) * self.conv_control_coeff;
                self.conv_dry += (dry_target - self.conv_dry) * self.conv_control_coeff;
                self.conv_gain += (gain_target - self.conv_gain) * self.conv_control_coeff;
                wet_chunk[frame] = self.conv_wet;
                dry_chunk[frame] = self.conv_dry;
                gain_chunk[frame] = self.conv_gain;
                self.conv_pre_delay_frames +=
                    (pre_delay_target - self.conv_pre_delay_frames) * self.conv_pre_delay_coeff;
                if self.conv_pre_delay_frames.is_nan() || self.conv_pre_delay_frames < 0.0 {
                    self.conv_pre_delay_frames = 0.0;
                }
                let maximum_delay = (self.pre_delay_frames - 2) as f32;
                self.conv_pre_delay_frames = self.conv_pre_delay_frames.min(maximum_delay);
                let left = sanitize(interleaved[index]);
                let right = sanitize(interleaved[index + 1]);
                self.pre_delay_buffer[self.pre_delay_pos * 2] = left;
                self.pre_delay_buffer[self.pre_delay_pos * 2 + 1] = right;
                let read_position =
                    self.pre_delay_pos as f64 - f64::from(self.conv_pre_delay_frames);
                let mut wrapped = read_position.rem_euclid(self.pre_delay_frames as f64);
                if wrapped.is_nan() || wrapped < 0.0 || wrapped >= self.pre_delay_frames as f64 {
                    wrapped = 0.0;
                }
                let read0 = wrapped as usize;
                let read1 = (read0 + 1) % self.pre_delay_frames;
                let fraction = (wrapped - read0 as f64) as f32;
                input_chunk[0][frame] = sanitize(
                    self.pre_delay_buffer[read0 * 2] * (1.0 - fraction)
                        + self.pre_delay_buffer[read1 * 2] * fraction,
                );
                input_chunk[1][frame] = sanitize(
                    self.pre_delay_buffer[read0 * 2 + 1] * (1.0 - fraction)
                        + self.pre_delay_buffer[read1 * 2 + 1] * fraction,
                );
                self.pre_delay_pos = (self.pre_delay_pos + 1) % self.pre_delay_frames;
            }
            for (channel, chunk) in input_chunk.iter().enumerate() {
                self.convolution.process(
                    &chunk[..count],
                    &mut output_chunk[..count],
                    channel as u32,
                );
                for frame in 0..count {
                    let index = (offset + frame) * 2 + channel;
                    let input = sanitize(interleaved[index]);
                    interleaved[index] = sanitize(
                        dry_chunk[frame] * input
                            + wet_chunk[frame] * gain_chunk[frame] * output_chunk[frame],
                    );
                }
            }
            offset += count;
        }
    }
}

trait AssignLen {
    fn assign_len(&mut self, len: usize);
}

impl AssignLen for Vec<f32> {
    fn assign_len(&mut self, len: usize) {
        self.clear();
        self.resize(len, 0.0);
    }
}
