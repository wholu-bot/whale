//! Modeled HRIR impulse synthesis, ported from `AudioHrtfIr.h/.cpp`
//! and the synthesis half of `AudioHrirBake.cpp`. This is a model
//! (Woodworth ITD, ILD, elevation reflection), not measured data.

use crate::convolution_stereo::{AudioConvolutionStereo, StereoSlot};
use std::f32::consts::PI;

pub const K_HRTF_IR_FRAMES: usize = 256;
pub const K_MAX_ITD_SECONDS: f32 = 0.00065;

fn set_impulse(ir: &mut [f32], delay: usize, gain: f32) {
    if delay < ir.len() {
        ir[delay] += gain;
    }
}

fn install(ir: &mut [f32], target_delay: usize, gain: f32, reflection: f32) {
    ir.fill(0.0);
    set_impulse(ir, target_delay, gain);
    set_impulse(ir, target_delay + 9, -gain * reflection);
}

/// One synthesized 2x2 HRIR set for a direction.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct HrirIrSet {
    pub ll: Vec<f32>,
    pub lr: Vec<f32>,
    pub rl: Vec<f32>,
    pub rr: Vec<f32>,
}

/// Synthesizes one 2x2 HRIR for `(azimuth_rad, elevation_rad)`.
/// All four arrays have length [`K_HRTF_IR_FRAMES`]; a null slot is
/// all-zero so a WAV can still be written for it.
#[must_use]
pub fn synthesize_hrir_irs(azimuth_rad: f32, elevation_rad: f32, sample_rate: u32) -> HrirIrSet {
    let mut azimuth = azimuth_rad;
    let mut elevation = elevation_rad;
    if !azimuth.is_finite() || !elevation.is_finite() {
        azimuth = 0.0;
        elevation = 0.0;
    }
    azimuth = azimuth.clamp(-PI, PI);
    elevation = elevation.clamp(-0.5 * PI, 0.5 * PI);
    let sample_rate = if sample_rate == 0 { 48000 } else { sample_rate };

    let sin_a = azimuth.sin();
    let itd_frames = K_MAX_ITD_SECONDS * sample_rate as f32 * sin_a;
    let delay = itd_frames.abs() as usize;
    let left_gain = 1.0 - 0.35 * sin_a.max(0.0);
    let right_gain = 1.0 - 0.35 * (-sin_a).max(0.0);
    let reflection = 0.18 * elevation.sin().abs();

    let mut out = HrirIrSet {
        ll: vec![0.0; K_HRTF_IR_FRAMES],
        lr: vec![0.0; K_HRTF_IR_FRAMES],
        rl: vec![0.0; K_HRTF_IR_FRAMES],
        rr: vec![0.0; K_HRTF_IR_FRAMES],
    };
    if sin_a.abs() < 0.02 {
        install(&mut out.ll, 0, std::f32::consts::FRAC_1_SQRT_2, reflection);
        install(&mut out.rr, 0, std::f32::consts::FRAC_1_SQRT_2, reflection);
    } else if sin_a > 0.0 {
        install(&mut out.lr, delay, left_gain, reflection);
        install(&mut out.rr, 0, right_gain, reflection);
    } else {
        install(&mut out.ll, 0, left_gain, reflection);
        install(&mut out.rl, delay, right_gain, reflection);
    }
    out
}

/// Synthesized-IR installer over a stereo convolver.
pub struct AudioHrtfIr {
    sample_rate: u32,
    ir: Vec<f32>,
}

impl Default for AudioHrtfIr {
    fn default() -> Self {
        Self {
            sample_rate: 48000,
            ir: vec![0.0; K_HRTF_IR_FRAMES],
        }
    }
}

impl AudioHrtfIr {
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }
    pub fn prepare(&mut self, sample_rate: u32) {
        self.sample_rate = if sample_rate == 0 { 48000 } else { sample_rate };
        self.ir = vec![0.0; K_HRTF_IR_FRAMES];
    }
    #[must_use]
    pub const fn sample_rate(&self) -> u32 {
        self.sample_rate
    }

    /// Rewrites all four matrix slots for the direction. A null slot
    /// renders silence for that cross-path.
    pub fn set_direction(
        &mut self,
        convolver: &mut AudioConvolutionStereo,
        azimuth_rad: f32,
        elevation_rad: f32,
    ) {
        let set = synthesize_hrir_irs(azimuth_rad, elevation_rad, self.sample_rate);
        let install_slot =
            |convolver: &mut AudioConvolutionStereo, slot: StereoSlot, ir: &[f32]| {
                if ir.iter().all(|v| *v == 0.0) {
                    convolver.set_response(slot, None, 0);
                } else {
                    convolver.set_response(slot, Some(ir), K_HRTF_IR_FRAMES as u32);
                }
            };
        install_slot(convolver, StereoSlot::LL, &set.ll);
        install_slot(convolver, StereoSlot::LR, &set.lr);
        install_slot(convolver, StereoSlot::RL, &set.rl);
        install_slot(convolver, StereoSlot::RR, &set.rr);
    }
}
