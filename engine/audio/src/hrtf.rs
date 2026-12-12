//! HRTF-lite binaural renderer, ported exactly from `AudioHrtf.cpp`:
//! Woodworth ITD fractional delay line, contralateral head-shadow gains
//! and low-pass, elevation pinna peaking biquads. Centred source is
//! −3 dB per ear.

pub const K_AUDIO_HRTF_MAX_DELAY_FRAMES: usize = 64;
pub const K_AUDIO_HRTF_MAX_ITD_SECONDS: f32 = 0.00065;

const PI: f32 = std::f32::consts::PI;
const TWO_PI: f32 = 2.0 * PI;
const CENTER_GAIN: f32 = std::f32::consts::FRAC_1_SQRT_2;

fn sanitize(sample: f32) -> f32 {
    if !sample.is_finite() || sample.abs() < 1e-20 {
        0.0
    } else {
        sample
    }
}
fn clamp_finite(value: f32, low: f32, high: f32) -> f32 {
    if !value.is_finite() {
        if value < 0.0 { low } else { high }
    } else {
        value.clamp(low, high)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HrtfBiquad {
    pub b0: f32,
    pub b1: f32,
    pub b2: f32,
    pub a1: f32,
    pub a2: f32,
    pub z1: f32,
    pub z2: f32,
}
impl Default for HrtfBiquad {
    fn default() -> Self {
        Self {
            b0: 1.0,
            b1: 0.0,
            b2: 0.0,
            a1: 0.0,
            a2: 0.0,
            z1: 0.0,
            z2: 0.0,
        }
    }
}
impl HrtfBiquad {
    fn set_peaking(&mut self, frequency: f32, gain_db: f32, q: f32, sample_rate: f32) {
        let rate = if sample_rate < 8000.0 {
            8000.0
        } else {
            sample_rate
        };
        let freq = clamp_finite(frequency, 20.0, rate * 0.49);
        let a = 10f32.powf(clamp_finite(gain_db, -12.0, 12.0) / 40.0);
        let omega = TWO_PI * freq / rate;
        let sin_v = omega.sin();
        let cos_v = omega.cos();
        let alpha = sin_v / (2.0 * clamp_finite(q, 0.1, 8.0));
        let a0 = 1.0 + alpha / a;
        self.b0 = (1.0 + alpha * a) / a0;
        self.b1 = (-2.0 * cos_v) / a0;
        self.b2 = (1.0 - alpha * a) / a0;
        self.a1 = (-2.0 * cos_v) / a0;
        self.a2 = (1.0 - alpha / a) / a0;
    }
    fn process(&mut self, input: f32) -> f32 {
        let output = self.b0 * input + self.z1;
        self.z1 = self.b1 * input - self.a1 * output + self.z2;
        self.z2 = self.b2 * input - self.a2 * output;
        if !self.z1.is_finite() || !self.z2.is_finite() {
            self.z1 = 0.0;
            self.z2 = 0.0;
            return 0.0;
        }
        self.z1 = sanitize(self.z1);
        self.z2 = sanitize(self.z2);
        sanitize(output)
    }
    fn reset_state(&mut self) {
        self.z1 = 0.0;
        self.z2 = 0.0;
    }
}

#[derive(Clone, Debug)]
pub struct AudioHrtfLite {
    sample_rate: u32,
    azimuth: f32,
    elevation: f32,
    delay_left: f32,
    delay_right: f32,
    gain_left: f32,
    gain_right: f32,
    lpf_coeff_left: f32,
    lpf_coeff_right: f32,
    lpf_left: f32,
    lpf_right: f32,
    pinna_left: HrtfBiquad,
    pinna_right: HrtfBiquad,
    delay_line: [f32; K_AUDIO_HRTF_MAX_DELAY_FRAMES],
    write: usize,
}
impl Default for AudioHrtfLite {
    fn default() -> Self {
        Self::new()
    }
}
impl AudioHrtfLite {
    pub fn new() -> Self {
        Self {
            sample_rate: 48000,
            azimuth: 0.0,
            elevation: 0.0,
            delay_left: 0.0,
            delay_right: 0.0,
            gain_left: CENTER_GAIN,
            gain_right: CENTER_GAIN,
            lpf_coeff_left: 1.0,
            lpf_coeff_right: 1.0,
            lpf_left: 0.0,
            lpf_right: 0.0,
            pinna_left: HrtfBiquad::default(),
            pinna_right: HrtfBiquad::default(),
            delay_line: [0.0; K_AUDIO_HRTF_MAX_DELAY_FRAMES],
            write: 0,
        }
    }
    pub fn prepare(&mut self, sample_rate: u32) {
        self.sample_rate = if sample_rate < 8000 {
            8000
        } else {
            sample_rate
        };
        self.update_coefficients();
        self.reset();
    }
    pub fn reset(&mut self) {
        self.delay_line = [0.0; K_AUDIO_HRTF_MAX_DELAY_FRAMES];
        self.write = 0;
        self.lpf_left = 0.0;
        self.lpf_right = 0.0;
        self.pinna_left.reset_state();
        self.pinna_right.reset_state();
    }
    pub fn set_direction(&mut self, azimuth: f32, elevation: f32) {
        self.azimuth = clamp_finite(azimuth, -PI, PI);
        self.elevation = clamp_finite(elevation, -PI * 0.5, PI * 0.5);
        let side = self.azimuth.sin();
        let rate = self.sample_rate as f32;
        let itd_frames = K_AUDIO_HRTF_MAX_ITD_SECONDS * side * rate;
        let max_delay = (K_AUDIO_HRTF_MAX_DELAY_FRAMES - 2) as f32;
        self.delay_left = itd_frames.clamp(0.0, max_delay);
        self.delay_right = (-itd_frames).clamp(0.0, max_delay);
        let shadow_left = side.clamp(0.0, 1.0);
        let shadow_right = (-side).clamp(0.0, 1.0);
        self.gain_left = CENTER_GAIN * (1.0 - 0.55 * shadow_left);
        self.gain_right = CENTER_GAIN * (1.0 - 0.55 * shadow_right);
        let cutoff_left = 20000.0 * 0.08f32.powf(shadow_left);
        let cutoff_right = 20000.0 * 0.08f32.powf(shadow_right);
        self.lpf_coeff_left = (1.0 - (-TWO_PI * cutoff_left / rate).exp()).clamp(0.0, 1.0);
        self.lpf_coeff_right = (1.0 - (-TWO_PI * cutoff_right / rate).exp()).clamp(0.0, 1.0);
        self.update_coefficients();
    }
    fn update_coefficients(&mut self) {
        let elevation_normalized = self.elevation / (PI * 0.5);
        let pinna_gain_db = elevation_normalized * 6.0;
        let pinna_hz = 6500.0 + 1500.0 * elevation_normalized;
        let rate = self.sample_rate as f32;
        self.pinna_left
            .set_peaking(pinna_hz, pinna_gain_db, 1.2, rate);
        self.pinna_right
            .set_peaking(pinna_hz, pinna_gain_db, 1.2, rate);
    }
    fn read_delay(&self, delay_frames: f32) -> f32 {
        let max_delay = K_AUDIO_HRTF_MAX_DELAY_FRAMES as f32;
        let mut position = self.write as f32 - delay_frames;
        while position < 0.0 {
            position += max_delay;
        }
        while position >= max_delay {
            position -= max_delay;
        }
        let first = position as usize;
        let second = (first + 1) % K_AUDIO_HRTF_MAX_DELAY_FRAMES;
        let fraction = position - first as f32;
        self.delay_line[first] + (self.delay_line[second] - self.delay_line[first]) * fraction
    }
    pub fn process_sample(&mut self, input: f32) -> (f32, f32) {
        let sample = sanitize(input);
        self.delay_line[self.write] = sample;
        let mut left_sample = self.read_delay(self.delay_left);
        let mut right_sample = self.read_delay(self.delay_right);
        self.lpf_left += self.lpf_coeff_left * (left_sample - self.lpf_left);
        self.lpf_right += self.lpf_coeff_right * (right_sample - self.lpf_right);
        left_sample = self.pinna_left.process(sanitize(self.lpf_left));
        right_sample = self.pinna_right.process(sanitize(self.lpf_right));
        let left = sanitize(left_sample * self.gain_left);
        let right = sanitize(right_sample * self.gain_right);
        self.write = (self.write + 1) % K_AUDIO_HRTF_MAX_DELAY_FRAMES;
        (left, right)
    }
    pub fn process(&mut self, input: &[f32], interleaved: &mut [f32]) {
        let frames = input.len().min(interleaved.len() / 2);
        for i in 0..frames {
            let (l, r) = self.process_sample(input[i]);
            interleaved[i * 2] = l;
            interleaved[i * 2 + 1] = r;
        }
    }
    pub fn azimuth(&self) -> f32 {
        self.azimuth
    }
    pub fn elevation(&self) -> f32 {
        self.elevation
    }
    pub fn left_itd_frames(&self) -> f32 {
        self.delay_left
    }
    pub fn right_itd_frames(&self) -> f32 {
        self.delay_right
    }
    pub fn left_shadow_gain(&self) -> f32 {
        self.gain_left
    }
    pub fn right_shadow_gain(&self) -> f32 {
        self.gain_right
    }
}
