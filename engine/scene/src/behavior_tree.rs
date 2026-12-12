//! Behavior-tree asset/runtime types, mirroring the
//! `whale/ai` surface the scene BehaviorTreeSystem uses:
//! shared immutable tree, per-agent blackboard, tick runtime with
//! per-node wait state, and effect collection (the system applies
//! movement/animation effects to ECS components after the tick —
//! one fixed-step latency, same as the C++ ordering).

use crate::math::Vec3;
use std::collections::HashMap;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum BtStatus {
    #[default]
    Idle = 0,
    Running = 1,
    Success = 2,
    Failure = 3,
}

#[derive(Clone, Debug, PartialEq)]
pub enum BtValue {
    Bool(bool),
    Int(i64),
    Float(f64),
    Str(String),
}

impl BtValue {
    #[must_use]
    pub fn as_bool(&self) -> Option<bool> {
        match self {
            BtValue::Bool(v) => Some(*v),
            _ => None,
        }
    }
    #[must_use]
    pub fn as_float(&self) -> Option<f64> {
        match self {
            BtValue::Float(v) => Some(*v),
            BtValue::Int(v) => Some(*v as f64),
            _ => None,
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Blackboard {
    values: HashMap<String, BtValue>,
}

impl Blackboard {
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }
    pub fn set(&mut self, key: impl Into<String>, value: BtValue) {
        self.values.insert(key.into(), value);
    }
    pub fn set_bool(&mut self, key: impl Into<String>, value: bool) {
        self.set(key, BtValue::Bool(value));
    }
    pub fn set_float(&mut self, key: impl Into<String>, value: f64) {
        self.set(key, BtValue::Float(value));
    }
    pub fn set_str(&mut self, key: impl Into<String>, value: impl Into<String>) {
        self.set(key, BtValue::Str(value.into()));
    }
    #[must_use]
    pub fn get(&self, key: &str) -> Option<&BtValue> {
        self.values.get(key)
    }
    #[must_use]
    pub fn get_bool(&self, key: &str) -> Option<bool> {
        self.values.get(key).and_then(BtValue::as_bool)
    }
    #[must_use]
    pub fn has(&self, key: &str) -> bool {
        self.values.contains_key(key)
    }
    #[must_use]
    pub fn len(&self) -> usize {
        self.values.len()
    }
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.values.is_empty()
    }
    pub fn clear(&mut self) {
        self.values.clear();
    }
}

#[derive(Clone, Debug, PartialEq)]
pub enum BtAction {
    MoveTo(Vec3),
    CancelMove,
    PlayAnimation(String),
    SetBlackboard(String, BtValue),
    Wait(f32),
    Succeed,
    Fail,
    /// Succeeds when the blackboard key is truthy / present.
    CheckBlackboard(String),
    /// Fails when a physics raycast from `from` toward the target is blocked.
    CheckVisible(Vec3),
}

#[derive(Clone, Debug, PartialEq)]
pub enum BtNode {
    Sequence(Vec<BtNode>),
    Selector(Vec<BtNode>),
    Action(BtAction),
}

/// Shared, immutable behavior-tree asset.
#[derive(Clone, Debug, PartialEq)]
pub struct BehaviorTree {
    pub root: BtNode,
    pub blackboard_defaults: Blackboard,
}

impl BehaviorTree {
    #[must_use]
    pub fn new(root: BtNode) -> Self {
        Self {
            root,
            blackboard_defaults: Blackboard::default(),
        }
    }
    #[must_use]
    pub fn with_blackboard(root: BtNode, blackboard_defaults: Blackboard) -> Self {
        Self {
            root,
            blackboard_defaults,
        }
    }
}

/// Effects produced by a tick; the system applies them to components.
#[derive(Clone, Debug, PartialEq)]
pub enum BtEffect {
    RequestMove(Vec3),
    CancelMove,
    PlayAnimation(String),
}

/// Everything a tick needs from the world (read-only snapshot).
pub struct BtContext<'a> {
    pub entity: u64,
    pub position: Vec3,
    pub forward: Vec3,
    pub has_nav_agent: bool,
    pub nav_arrived: bool,
    /// Visibility probe: `Some(probe)` returns true when the target is
    /// visible (unblocked). `None` mirrors "no physics world bound".
    pub visible: Option<&'a dyn Fn(Vec3, Vec3) -> bool>,
}

#[derive(Clone, Debug, Default)]
pub struct BehaviorTreeRuntime {
    tick_count: u64,
    waits: HashMap<String, f32>,
}

impl BehaviorTreeRuntime {
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }
    #[must_use]
    pub const fn tick_count(&self) -> u64 {
        self.tick_count
    }
    pub fn reset(&mut self) {
        self.tick_count = 0;
        self.waits.clear();
    }

    pub fn tick(
        &mut self,
        tree: &BehaviorTree,
        blackboard: &mut Blackboard,
        context: &BtContext<'_>,
        dt: f32,
        effects: &mut Vec<BtEffect>,
    ) -> BtStatus {
        self.tick_count += 1;
        self.tick_node(
            &tree.root,
            "0".to_string(),
            blackboard,
            context,
            dt,
            effects,
        )
    }

    fn tick_node(
        &mut self,
        node: &BtNode,
        path: String,
        blackboard: &mut Blackboard,
        context: &BtContext<'_>,
        dt: f32,
        effects: &mut Vec<BtEffect>,
    ) -> BtStatus {
        match node {
            BtNode::Sequence(children) => {
                for (index, child) in children.iter().enumerate() {
                    let status = self.tick_node(
                        child,
                        format!("{path}.{index}"),
                        blackboard,
                        context,
                        dt,
                        effects,
                    );
                    if status != BtStatus::Success {
                        return status;
                    }
                }
                BtStatus::Success
            }
            BtNode::Selector(children) => {
                for (index, child) in children.iter().enumerate() {
                    let status = self.tick_node(
                        child,
                        format!("{path}.{index}"),
                        blackboard,
                        context,
                        dt,
                        effects,
                    );
                    if status != BtStatus::Failure {
                        return status;
                    }
                }
                BtStatus::Failure
            }
            BtNode::Action(action) => {
                self.tick_action(action, &path, blackboard, context, dt, effects)
            }
        }
    }

    fn tick_action(
        &mut self,
        action: &BtAction,
        path: &str,
        blackboard: &mut Blackboard,
        context: &BtContext<'_>,
        dt: f32,
        effects: &mut Vec<BtEffect>,
    ) -> BtStatus {
        match action {
            BtAction::MoveTo(target) => {
                // Only entities that can navigate get the movement bridge;
                // without one MoveTo fails on its activation tick.
                if !context.has_nav_agent {
                    return BtStatus::Failure;
                }
                effects.push(BtEffect::RequestMove(*target));
                if context.nav_arrived {
                    BtStatus::Success
                } else {
                    BtStatus::Running
                }
            }
            BtAction::CancelMove => {
                if context.has_nav_agent {
                    effects.push(BtEffect::CancelMove);
                }
                BtStatus::Success
            }
            BtAction::PlayAnimation(name) => {
                effects.push(BtEffect::PlayAnimation(name.clone()));
                BtStatus::Success
            }
            BtAction::SetBlackboard(key, value) => {
                blackboard.set(key.clone(), value.clone());
                BtStatus::Success
            }
            BtAction::CheckBlackboard(key) => {
                let ok = match blackboard.get(key) {
                    Some(BtValue::Bool(v)) => *v,
                    Some(_) => true,
                    None => false,
                };
                if ok {
                    BtStatus::Success
                } else {
                    BtStatus::Failure
                }
            }
            BtAction::CheckVisible(target) => {
                let visible_now = match context.visible {
                    Some(probe) => probe(context.position, *target),
                    None => false,
                };
                if visible_now {
                    BtStatus::Success
                } else {
                    BtStatus::Failure
                }
            }
            BtAction::Wait(seconds) => {
                let elapsed = self.waits.entry(path.to_string()).or_insert(0.0);
                *elapsed += dt;
                if *elapsed >= *seconds {
                    self.waits.remove(path);
                    BtStatus::Success
                } else {
                    BtStatus::Running
                }
            }
            BtAction::Succeed => BtStatus::Success,
            BtAction::Fail => BtStatus::Failure,
        }
    }
}
