//! Network profiler snapshot + recorder, ported from
//! `NetProfileState.h` (snapshot-by-value semantics, autostop consumed
//! exactly once per session).

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct NetProfileState {
    pub available: bool,
    pub tracking_enabled: bool,
    pub session_file: String,
}

#[derive(Clone, Debug, Default)]
pub struct NetProfileRecorder {
    available: bool,
    tracking_enabled: bool,
    autostop_pending: bool,
    generation: u32,
    session_file: String,
}
impl NetProfileRecorder {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn begin(&mut self, session_file: &str) {
        self.available = true;
        self.tracking_enabled = true;
        self.session_file = session_file.to_string();
        self.generation += 1;
    }
    pub fn end(&mut self) {
        if self.tracking_enabled {
            self.autostop_pending = true;
        }
        self.available = true;
        self.tracking_enabled = false;
        self.generation += 1;
    }
    pub fn reset(&mut self) {
        self.available = false;
        self.tracking_enabled = false;
        self.autostop_pending = false;
        self.session_file.clear();
        self.generation += 1;
    }
    pub fn consume_autostop(&mut self) -> bool {
        if self.autostop_pending && !self.tracking_enabled {
            self.autostop_pending = false;
            return true;
        }
        false
    }
    pub fn state(&self) -> NetProfileState {
        NetProfileState {
            available: self.available,
            tracking_enabled: self.tracking_enabled,
            session_file: self.session_file.clone(),
        }
    }
    pub fn tracking(&self) -> bool {
        self.tracking_enabled
    }
    pub fn generation(&self) -> u32 {
        self.generation
    }
}
