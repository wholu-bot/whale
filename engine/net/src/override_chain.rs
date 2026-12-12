//! Override write chain + predict-access policy guard, ported from
//! `OverrideWriteChain.h`: ordered handlers consulted before a physics
//! transform write is enqueued (first true wins), and a per-instance
//! read/write policy pair frozen at `begin_simulation` with a saved-state
//! stack for nesting. No process-wide globals.

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct OverrideWrite {
    pub entity: u64,
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub yaw: f32,
}

pub type OverrideHandler = Box<dyn Fn(&OverrideWrite) -> bool>;

#[derive(Default)]
pub struct OverrideWriteChain {
    handlers: Vec<OverrideHandler>,
}
impl OverrideWriteChain {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn add(&mut self, handler: impl Fn(&OverrideWrite) -> bool + 'static) {
        self.handlers.push(Box::new(handler));
    }
    pub fn try_consume(&self, write: &OverrideWrite) -> bool {
        for handler in &self.handlers {
            if handler(write) {
                return true;
            }
        }
        false
    }
    pub fn len(&self) -> usize {
        self.handlers.len()
    }
    pub fn is_empty(&self) -> bool {
        self.handlers.is_empty()
    }
    pub fn clear(&mut self) {
        self.handlers.clear();
    }
}

pub const K_DEFAULT_PREDICT_ACCESS_CVAR: i32 = 4;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u8)]
pub enum PredictAccessPolicy {
    #[default]
    Proceed = 0,
    Warn = 1,
    Skip = 2,
    Abort = 3,
    RuntimeError = 4,
}
impl PredictAccessPolicy {
    pub fn from_cvar(cvar: i32) -> Self {
        // policy = Proceed + clamp(cvar, 0, 4)
        match cvar.clamp(0, 4) {
            0 => Self::Proceed,
            1 => Self::Warn,
            2 => Self::Skip,
            3 => Self::Abort,
            _ => Self::RuntimeError,
        }
    }
    pub fn is_denial(&self) -> bool {
        *self != Self::Proceed
    }
}

#[derive(Default)]
pub struct PredictAccessPolicyGuard {
    read_policy: PredictAccessPolicy,
    write_policy: PredictAccessPolicy,
    stack: Vec<(PredictAccessPolicy, PredictAccessPolicy)>,
}
impl PredictAccessPolicyGuard {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn begin_simulation(&mut self, read_cvar: i32, write_cvar: i32) {
        self.stack.push((self.read_policy, self.write_policy));
        self.read_policy = PredictAccessPolicy::from_cvar(read_cvar);
        self.write_policy = PredictAccessPolicy::from_cvar(write_cvar);
    }
    pub fn end_simulation(&mut self) {
        if let Some((read, write)) = self.stack.pop() {
            self.read_policy = read;
            self.write_policy = write;
        }
    }
    pub fn read_policy(&self) -> PredictAccessPolicy {
        self.read_policy
    }
    pub fn write_policy(&self) -> PredictAccessPolicy {
        self.write_policy
    }
    pub fn check_access(&self, write: bool) -> PredictAccessPolicy {
        if write {
            self.write_policy
        } else {
            self.read_policy
        }
    }
    pub fn depth(&self) -> usize {
        self.stack.len()
    }
}
