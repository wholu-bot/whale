//! Forced-resimulation frame scheduler. Ported from
//! `ForcedResimScheduler.h/.cpp` (core poll path; the process-wide folded
//! restart guard diagnostics are not carried over).

#[derive(Clone, Copy, Debug)]
pub struct ForcedResimConfig {
    pub simulate_corrections: bool,
    pub latency_ms: f32,
    pub latency_gt_frames: f32,
    pub interval_ms: f32,
}

impl Default for ForcedResimConfig {
    fn default() -> Self {
        Self {
            simulate_corrections: false,
            latency_ms: 60.0,
            latency_gt_frames: 2.4,
            interval_ms: 1000.0 / 30.0,
        }
    }
}

pub const kInvalidFrame: u32 = u32::MAX;
const EMA_ALPHA: f32 = 1.0 / 30.0;
const WRAP_HALF_SPAN: i64 = 1 << 31;

fn clamp_to_u32(value: f32) -> u32 {
    if !value.is_finite() || value <= 0.0 {
        0
    } else if value >= u32::MAX as f32 {
        u32::MAX
    } else {
        value as u32
    }
}

#[derive(Clone, Debug)]
pub struct ForcedResimScheduler {
    config: ForcedResimConfig,
    enabled: bool,
    seeded: bool,
    have_last: bool,
    restart_pending: bool,
    smoothed_dispatch_steps: f32,
    last_frame: u32,
    generation: u32,
    interval_steps: u32,
}

impl Default for ForcedResimScheduler {
    fn default() -> Self {
        Self::new()
    }
}

impl ForcedResimScheduler {
    #[must_use]
    pub fn new() -> Self {
        Self {
            config: ForcedResimConfig::default(),
            enabled: false,
            seeded: false,
            have_last: false,
            restart_pending: false,
            smoothed_dispatch_steps: 0.0,
            last_frame: 0,
            generation: 0,
            interval_steps: 0,
        }
    }

    pub fn enable(&mut self, config: ForcedResimConfig) {
        self.config = config;
        // The enable switch is independent of latency: a non-zero latency
        // alone leaves the scheduler disabled.
        self.enabled = config.simulate_corrections;
        self.reset_runtime_state();
    }

    pub fn disable(&mut self) {
        self.enabled = false;
        self.reset_runtime_state();
    }

    #[must_use]
    pub fn enabled(&self) -> bool {
        self.enabled
    }

    pub fn note_rewind_restart(&mut self) {
        self.generation = self.generation.wrapping_add(1);
        self.restart_pending = true;
    }

    pub fn reset_runtime_state(&mut self) {
        self.seeded = false;
        self.have_last = false;
        self.restart_pending = false;
        self.smoothed_dispatch_steps = 0.0;
        self.last_frame = 0;
        self.interval_steps = 0;
    }

    /// Returns the rewind target frame on a scheduled frame, else `kInvalidFrame`.
    pub fn poll(&mut self, current_frame: u32, step_seconds: f32, dispatch_gap_steps: u32) -> u32 {
        if !self.enabled || !step_seconds.is_finite() || step_seconds <= 0.0 {
            self.reset_runtime_state();
            return kInvalidFrame;
        }
        let step_ms = step_seconds * 1000.0;
        if !step_ms.is_finite() || step_ms <= 0.0 {
            self.reset_runtime_state();
            return kInvalidFrame;
        }
        let interval_ratio = self.config.interval_ms / step_ms;
        self.interval_steps = clamp_to_u32(interval_ratio.round()).max(1);

        let sample = dispatch_gap_steps as f32;
        if !self.seeded {
            self.smoothed_dispatch_steps = sample;
            self.seeded = true;
        } else {
            self.smoothed_dispatch_steps += (sample - self.smoothed_dispatch_steps) * EMA_ALPHA;
        }

        if self.restart_pending {
            self.restart_pending = false;
            self.last_frame = current_frame;
            self.have_last = true;
            return self.compute_target(current_frame, step_ms);
        }
        if !self.have_last {
            self.last_frame = current_frame;
            self.have_last = true;
            return kInvalidFrame;
        }
        let delta = i64::from(current_frame) - i64::from(self.last_frame);
        if delta < 0 && delta > -WRAP_HALF_SPAN {
            self.generation = self.generation.wrapping_add(1);
            self.last_frame = current_frame;
            return self.compute_target(current_frame, step_ms);
        }
        let elapsed = current_frame.wrapping_sub(self.last_frame);
        if elapsed < self.interval_steps {
            return kInvalidFrame;
        }
        // Keep the periodic cadence, but re-base after a long gap so at most
        // one catch-up resim fires instead of a burst.
        let stepped = self.last_frame.wrapping_add(self.interval_steps);
        let rebased = current_frame.wrapping_sub(self.interval_steps);
        self.last_frame = stepped.max(rebased);
        self.compute_target(current_frame, step_ms)
    }

    fn compute_target(&self, current_frame: u32, step_ms: f32) -> u32 {
        let latency_steps = self.config.latency_ms / step_ms;
        let mut depth =
            (latency_steps + self.config.latency_gt_frames * self.smoothed_dispatch_steps).ceil();
        if !depth.is_finite() || depth < 1.0 {
            depth = 1.0;
        }
        let depth_steps = clamp_to_u32(depth);
        current_frame.saturating_sub(depth_steps)
    }

    #[must_use]
    pub fn generation(&self) -> u32 {
        self.generation
    }

    #[must_use]
    pub fn interval_steps(&self) -> u32 {
        self.interval_steps
    }

    #[must_use]
    pub fn smoothed_dispatch_steps(&self) -> f32 {
        self.smoothed_dispatch_steps
    }

    #[must_use]
    pub fn last_frame(&self) -> u32 {
        self.last_frame
    }

    #[must_use]
    pub fn seeded(&self) -> bool {
        self.seeded
    }

    #[must_use]
    pub fn config(&self) -> &ForcedResimConfig {
        &self.config
    }
}
