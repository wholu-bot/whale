//! Ordered system collection, ported from `Systems.h/.cpp`:
//! named systems with a phase, duplicate-name rejection, and a
//! per-phase run report. A failure never stops the phase.

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SystemPhase {
    PrePhysics = 0,
    Tick = 1,
    PostTick = 2,
    Render = 3,
}

pub const K_SYSTEM_PHASE_COUNT: usize = 4;

pub fn system_phase_name(phase: SystemPhase) -> &'static str {
    match phase {
        SystemPhase::PrePhysics => "pre-physics",
        SystemPhase::Tick => "tick",
        SystemPhase::PostTick => "post-tick",
        SystemPhase::Render => "render",
    }
}

pub trait SceneSystem {
    fn name(&self) -> &str;
    fn phase(&self) -> SystemPhase;
    fn should_run(&self) -> bool {
        true
    }
    fn run(&mut self) -> bool;
}

#[derive(Clone, Debug, Default)]
pub struct SystemRunReport {
    pub ran: u32,
    pub skipped: u32,
    pub failed: u32,
    pub failures: Vec<String>,
}

#[derive(Default)]
pub struct SystemCollection {
    systems: Vec<Box<dyn SceneSystem>>,
}

impl SystemCollection {
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    pub fn add(&mut self, system: Box<dyn SceneSystem>) -> bool {
        if system.name().is_empty() || self.find(system.name()).is_some() {
            return false;
        }
        self.systems.push(system);
        true
    }
    #[must_use]
    pub fn size(&self, phase: SystemPhase) -> usize {
        self.systems.iter().filter(|s| s.phase() == phase).count()
    }
    #[must_use]
    pub fn total(&self) -> usize {
        self.systems.len()
    }
    #[must_use]
    pub fn find(&self, name: &str) -> Option<&dyn SceneSystem> {
        self.systems
            .iter()
            .find(|s| s.name() == name)
            .map(|s| s.as_ref())
    }
    #[must_use]
    pub fn order(&self) -> Vec<String> {
        self.systems.iter().map(|s| s.name().to_string()).collect()
    }

    pub fn run_phase(&mut self, phase: SystemPhase, report: &mut SystemRunReport) {
        for system in &mut self.systems {
            if system.phase() != phase {
                continue;
            }
            if !system.should_run() {
                report.skipped += 1;
                continue;
            }
            report.ran += 1;
            if !system.run() {
                report.failed += 1;
                // The name, not an index: a failure has to be attributable
                // from a log line alone.
                report.failures.push(system.name().to_string());
            }
            // A failure never stops the phase.
        }
    }

    #[must_use]
    pub fn run_frame(&mut self) -> SystemRunReport {
        let mut report = SystemRunReport::default();
        for index in 0..K_SYSTEM_PHASE_COUNT {
            let phase = match index {
                0 => SystemPhase::PrePhysics,
                1 => SystemPhase::Tick,
                2 => SystemPhase::PostTick,
                _ => SystemPhase::Render,
            };
            self.run_phase(phase, &mut report);
        }
        report
    }
}
