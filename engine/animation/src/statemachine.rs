//! State machine, ported from `StateMachine.cpp`.

use crate::player::Player;
use crate::skeleton::hash_name;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ParameterType {
    Float,
    Bool,
    Trigger,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CompareOp {
    Greater,
    GreaterEqual,
    Less,
    LessEqual,
    Equal,
    NotEqual,
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Parameter {
    pub name_hash: u32,
    pub ty: ParameterType,
    pub value: f32,
    pub bool_value: bool,
    pub trigger: bool,
}
#[derive(Clone, Debug, Default)]
pub struct ParameterSet {
    pub parameters: Vec<Parameter>,
}
impl ParameterSet {
    fn find_mut(&mut self, h: u32) -> Option<&mut Parameter> {
        self.parameters.iter_mut().find(|p| p.name_hash == h)
    }
    fn find(&self, h: u32) -> Option<&Parameter> {
        self.parameters.iter().find(|p| p.name_hash == h)
    }
    pub fn set_float(&mut self, name_hash: u32, value: f32) {
        if let Some(p) = self.find_mut(name_hash) {
            p.ty = ParameterType::Float;
            p.value = value;
            return;
        }
        self.parameters.push(Parameter {
            name_hash,
            ty: ParameterType::Float,
            value,
            bool_value: false,
            trigger: false,
        });
    }
    pub fn set_float_named(&mut self, name: &str, value: f32) {
        self.set_float(hash_name(name), value);
    }
    pub fn set_bool(&mut self, name_hash: u32, value: bool) {
        if let Some(p) = self.find_mut(name_hash) {
            p.ty = ParameterType::Bool;
            p.bool_value = value;
            return;
        }
        self.parameters.push(Parameter {
            name_hash,
            ty: ParameterType::Bool,
            value: 0.0,
            bool_value: value,
            trigger: false,
        });
    }
    pub fn set_trigger(&mut self, name_hash: u32) {
        if let Some(p) = self.find_mut(name_hash) {
            p.ty = ParameterType::Trigger;
            p.trigger = true;
            return;
        }
        self.parameters.push(Parameter {
            name_hash,
            ty: ParameterType::Trigger,
            value: 0.0,
            bool_value: false,
            trigger: true,
        });
    }
    pub fn has(&self, name_hash: u32) -> bool {
        self.find(name_hash).is_some()
    }
    pub fn get_float(&self, name_hash: u32) -> f32 {
        self.find(name_hash).map(|p| p.value).unwrap_or(0.0)
    }
    pub fn get_bool(&self, name_hash: u32) -> bool {
        self.find(name_hash).map(|p| p.bool_value).unwrap_or(false)
    }
    pub fn get_trigger(&self, name_hash: u32) -> bool {
        self.find(name_hash).map(|p| p.trigger).unwrap_or(false)
    }
    pub fn consume_trigger(&mut self, name_hash: u32) {
        if let Some(p) = self.find_mut(name_hash) {
            p.trigger = false;
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Condition {
    pub parameter: u32,
    pub compare: CompareOp,
    pub value: f32,
}
impl Default for Condition {
    fn default() -> Self {
        Self {
            parameter: 0,
            compare: CompareOp::Equal,
            value: 0.0,
        }
    }
}
#[derive(Clone, Debug, Default)]
pub struct Transition {
    pub from: u16,
    pub to: u16,
    pub conditions: Vec<Condition>,
    pub duration: f32,
    pub priority: u8,
    pub has_exit_time: bool,
    pub exit_time: f32,
    pub reset_target: bool,
    pub consume_trigger: bool,
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct State {
    pub name_hash: u32,
    pub clip: u16,
    pub speed: f32,
    pub loop_: bool,
}
impl Default for State {
    fn default() -> Self {
        Self {
            name_hash: 0,
            clip: 0,
            speed: 1.0,
            loop_: true,
        }
    }
}
#[derive(Clone, Debug, Default)]
pub struct StateMachine {
    pub states: Vec<State>,
    pub transitions: Vec<Transition>,
    pub default_state: u16,
}
#[derive(Clone, Copy, Debug, Default)]
pub struct StateMachineRuntime {
    pub current: u16,
    pub elapsed: f32,
    pub initialized: bool,
}

pub fn evaluate_condition(condition: &Condition, parameters: &ParameterSet) -> bool {
    let Some(p) = parameters.find(condition.parameter) else {
        return false;
    };
    if p.ty == ParameterType::Trigger {
        return p.trigger;
    }
    let value = if p.ty == ParameterType::Bool {
        if p.bool_value { 1.0 } else { 0.0 }
    } else {
        p.value
    };
    match condition.compare {
        CompareOp::Greater => value > condition.value,
        CompareOp::GreaterEqual => value >= condition.value,
        CompareOp::Less => value < condition.value,
        CompareOp::LessEqual => value <= condition.value,
        CompareOp::Equal => (value - condition.value).abs() <= 1e-6,
        CompareOp::NotEqual => (value - condition.value).abs() > 1e-6,
    }
}

pub fn update_state_machine(
    machine: &StateMachine,
    runtime: &mut StateMachineRuntime,
    parameters: &mut ParameterSet,
    player: &mut Player,
    dt: f32,
) -> bool {
    if machine.states.is_empty() {
        return false;
    }
    if !runtime.initialized || (runtime.current as usize) >= machine.states.len() {
        runtime.current = if (machine.default_state as usize) < machine.states.len() {
            machine.default_state
        } else {
            0
        };
        runtime.elapsed = 0.0;
        runtime.initialized = true;
        let state = machine.states[runtime.current as usize];
        player.set_speed(state.speed);
        player.play(state.clip, 0.0, true);
    } else {
        runtime.elapsed += dt.max(0.0);
    }
    let mut best: Option<usize> = None;
    for (index, t) in machine.transitions.iter().enumerate() {
        if t.from != runtime.current || (t.to as usize) >= machine.states.len() {
            continue;
        }
        if t.has_exit_time && runtime.elapsed < t.exit_time {
            continue;
        }
        if !t
            .conditions
            .iter()
            .all(|c| evaluate_condition(c, parameters))
        {
            continue;
        }
        let better = match best {
            None => true,
            Some(bi) => t.priority > machine.transitions[bi].priority,
        };
        if better {
            best = Some(index);
        }
    }
    let Some(bi) = best else { return false };
    let transition = machine.transitions[bi].clone();
    if transition.consume_trigger {
        for c in &transition.conditions {
            parameters.consume_trigger(c.parameter);
        }
    }
    runtime.current = transition.to;
    runtime.elapsed = 0.0;
    let state = machine.states[runtime.current as usize];
    player.set_speed(state.speed);
    player.play(state.clip, transition.duration, transition.reset_target);
    true
}
