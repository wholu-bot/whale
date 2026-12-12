//! Fixed-timestep simulation loop core, ported from `SimulationLoop.h/.cpp`.
//! The C++ loop binds a Jolt `PhysicsWorld` + `PhysicsSyncSystem`; this port
//! takes the ordered phase callbacks a host supplies per tick, preserving
//! the exact order (navigation → animation → sync_in → flush → hooks →
//! characters → physics → sync_out → flush → destruction → behavior),
//! the accumulator clamping (0.25 s frame cap, max substeps, dropped-frame
//! accounting with warn-once) and pause/single-step semantics.

use crate::registry::Scene;

#[derive(Clone, Copy, Debug)]
pub struct SimulationConfig {
    pub fixed_dt: f32,
    pub max_substeps: u32,
}
impl Default for SimulationConfig {
    fn default() -> Self {
        Self {
            fixed_dt: 1.0 / 60.0,
            max_substeps: 4,
        }
    }
}

pub type PhaseFn = Box<dyn Fn(&mut Scene, f32)>;

/// Optional per-substep phase callbacks, run in declaration order inside
/// each fixed step. `physics` is the world step itself; `characters` is
/// the character update between the two net hooks.
#[derive(Default)]
pub struct StepPhases {
    pub navigation: Option<PhaseFn>,
    pub animation: Option<PhaseFn>,
    pub sync_in: Option<PhaseFn>,
    pub flush_before_step: Option<PhaseFn>,
    pub before_characters: Option<PhaseFn>,
    pub characters: Option<PhaseFn>,
    pub after_characters: Option<PhaseFn>,
    pub physics: Option<PhaseFn>,
    pub sync_out: Option<PhaseFn>,
    pub flush_after_step: Option<PhaseFn>,
    pub destruction: Option<PhaseFn>,
    pub behavior_tree: Option<PhaseFn>,
}

const MAX_FRAME_DELTA: f32 = 0.25;

#[derive(Clone, Debug)]
pub struct SimulationLoop {
    fixed_dt: f32,
    accumulator: f32,
    max_substeps: u32,
    paused: bool,
    step_once: bool,
    dropped_logged: bool,
    substep_count: u64,
    dropped_frames: u64,
}
impl Default for SimulationLoop {
    fn default() -> Self {
        Self::new(SimulationConfig::default())
    }
}
impl SimulationLoop {
    pub fn new(config: SimulationConfig) -> Self {
        Self {
            fixed_dt: if config.fixed_dt > 0.0 {
                config.fixed_dt
            } else {
                1.0 / 60.0
            },
            accumulator: 0.0,
            max_substeps: if config.max_substeps == 0 {
                1
            } else {
                config.max_substeps
            },
            paused: false,
            step_once: false,
            dropped_logged: false,
            substep_count: 0,
            dropped_frames: 0,
        }
    }
    fn simulate(&mut self, scene: &mut Scene, phases: &StepPhases) {
        let dt = self.fixed_dt;
        if let Some(f) = &phases.navigation {
            f(scene, dt);
        }
        if let Some(f) = &phases.animation {
            f(scene, dt);
        }
        if let Some(f) = &phases.sync_in {
            f(scene, dt);
        }
        if let Some(f) = &phases.flush_before_step {
            f(scene, dt);
        }
        if let Some(f) = &phases.before_characters {
            f(scene, dt);
        }
        if let Some(f) = &phases.characters {
            f(scene, dt);
        }
        if let Some(f) = &phases.after_characters {
            f(scene, dt);
        }
        if let Some(f) = &phases.physics {
            f(scene, dt);
        }
        if let Some(f) = &phases.sync_out {
            f(scene, dt);
        }
        if let Some(f) = &phases.flush_after_step {
            f(scene, dt);
        }
        if let Some(f) = &phases.destruction {
            f(scene, dt);
        }
        if let Some(f) = &phases.behavior_tree {
            f(scene, dt);
        }
        self.substep_count += 1;
    }
    pub fn tick(&mut self, frame_dt: f32, scene: &mut Scene, phases: &StepPhases) {
        let mut delta = frame_dt;
        if !delta.is_finite() || delta < 0.0 {
            delta = 0.0;
        }
        if delta > MAX_FRAME_DELTA {
            delta = MAX_FRAME_DELTA;
        }
        if self.paused {
            if self.step_once {
                self.step_once = false;
                self.simulate(scene, phases);
            }
            return;
        }
        self.accumulator += delta;
        let mut substeps = 0u32;
        while self.accumulator >= self.fixed_dt && substeps < self.max_substeps {
            self.simulate(scene, phases);
            self.accumulator -= self.fixed_dt;
            substeps += 1;
        }
        if self.accumulator >= self.fixed_dt {
            self.dropped_logged = true;
            self.accumulator = 0.0;
            self.dropped_frames += 1;
        } else {
            self.dropped_logged = false;
        }
        if self.accumulator < 0.0 {
            self.accumulator = 0.0;
        }
    }
    pub fn pause(&mut self) {
        self.paused = true;
    }
    pub fn resume(&mut self) {
        self.paused = false;
    }
    pub fn request_single_step(&mut self) {
        self.step_once = true;
    }
    pub fn paused(&self) -> bool {
        self.paused
    }
    pub fn alpha(&self) -> f32 {
        if self.fixed_dt > 0.0 {
            self.accumulator / self.fixed_dt
        } else {
            0.0
        }
    }
    pub fn accumulator(&self) -> f32 {
        self.accumulator
    }
    pub fn fixed_dt(&self) -> f32 {
        self.fixed_dt
    }
    pub fn max_substeps(&self) -> u32 {
        self.max_substeps
    }
    pub fn substep_count(&self) -> u64 {
        self.substep_count
    }
    pub fn dropped_frame_count(&self) -> u64 {
        self.dropped_frames
    }
    pub fn set_fixed_dt(&mut self, fixed_dt: f32) {
        if fixed_dt <= 0.0 {
            return;
        }
        self.fixed_dt = fixed_dt;
        self.accumulator = 0.0;
    }
    pub fn set_max_substeps(&mut self, max_substeps: u32) {
        self.max_substeps = if max_substeps == 0 { 1 } else { max_substeps };
    }
    pub fn reset_accumulator(&mut self) {
        self.accumulator = 0.0;
    }
}
