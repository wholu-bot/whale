//! Behavior-tree system, ported from `BehaviorTreeSystem.cpp`:
//! runs every fixed step after navigation and physics, reads the
//! post-step transform, ticks each enabled bound tree, and applies
//! the produced effects (nav target / cancel / requested animation)
//! to components. Visibility uses the bound physics backend's
//! raycast when one is present.

use crate::behavior_tree::{
    BehaviorTree, BehaviorTreeRuntime as BtRuntime, BtContext, BtEffect, BtStatus,
};
use crate::components::TransformComponent;
use crate::entity::entity_index;
use crate::extra_components::{AgentStatus, NavAgentComponent};
use crate::math::Vec3;
use crate::physics_components::PhysicsBackend;
use crate::registry::Scene;
use std::sync::Arc;

pub struct BehaviorTreeSystem<B: PhysicsBackend> {
    backend: Option<B>,
    has_navigation: bool,
    last_agent_count: u32,
}

impl<B: PhysicsBackend> Default for BehaviorTreeSystem<B> {
    fn default() -> Self {
        Self {
            backend: None,
            has_navigation: false,
            last_agent_count: 0,
        }
    }
}

impl<B: PhysicsBackend> BehaviorTreeSystem<B> {
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }
    pub fn set_physics_backend(&mut self, backend: B) {
        self.backend = Some(backend);
    }
    pub fn backend_mut(&mut self) -> Option<&mut B> {
        self.backend.as_mut()
    }
    pub fn set_navigation_bound(&mut self, bound: bool) {
        self.has_navigation = bound;
    }
    #[must_use]
    pub const fn navigation_bound(&self) -> bool {
        self.has_navigation
    }
    #[must_use]
    pub const fn last_agent_count(&self) -> u32 {
        self.last_agent_count
    }

    pub fn update(&mut self, scene: &mut Scene, fixed_dt: f32) {
        self.last_agent_count = 0;
        if fixed_dt <= 0.0 {
            return;
        }
        let mut entities = scene.entities();
        entities.sort_by_key(|&e| entity_index(e));
        for entity in entities {
            let Some(mut component) = scene
                .get::<crate::components::BehaviorTreeComponent>(entity)
                .cloned()
            else {
                continue;
            };
            if !component.enabled {
                continue;
            }
            let Some(tree) = component.tree.clone() else {
                continue;
            };
            let Some(transform) = scene.get::<TransformComponent>(entity).copied() else {
                continue;
            };
            let nav_agent = scene.get::<NavAgentComponent>(entity).cloned();
            let has_nav = nav_agent.is_some();
            let nav_arrived = nav_agent
                .as_ref()
                .map(|agent| agent.status == AgentStatus::Arrived)
                .unwrap_or(false);

            // Visibility probe mirroring the C++: no world -> not visible;
            // point-blank targets are visible when a world is bound.
            let backend_ref = self.backend.as_ref();
            let visible_probe = |from: Vec3, to: Vec3| -> bool {
                let delta = to - from;
                let distance = delta.length();
                if distance <= 1.0e-4 {
                    return true;
                }
                match backend_ref {
                    Some(backend) => !backend.raycast_blocked(from, to),
                    None => false,
                }
            };

            let context = BtContext {
                entity: u64::from(entity_index(entity)),
                position: transform.local.position,
                forward: transform.local.rotation.rotate(Vec3::new(0.0, 0.0, -1.0)),
                has_nav_agent: has_nav,
                nav_arrived,
                visible: Some(&visible_probe),
            };
            let mut effects: Vec<BtEffect> = Vec::new();
            let status = component.runtime.tick(
                &tree,
                &mut component.blackboard,
                &context,
                fixed_dt,
                &mut effects,
            );
            component.last_status = status;
            component.tick_count = component.runtime.tick_count();

            // Apply effects (movement bridge only exists with a NavAgent).
            for effect in &effects {
                match effect {
                    BtEffect::RequestMove(target) => {
                        if let Some(agent) = scene.get_mut::<NavAgentComponent>(entity) {
                            agent.target = *target;
                            agent.has_target = true;
                            agent.path_generation = 0;
                        }
                    }
                    BtEffect::CancelMove => {
                        if let Some(agent) = scene.get_mut::<NavAgentComponent>(entity) {
                            agent.has_target = false;
                            agent.desired_velocity = Vec3::zero();
                            agent.path_generation = 0;
                        }
                    }
                    BtEffect::PlayAnimation(name) => {
                        component.requested_animation = name.clone();
                    }
                }
            }
            if let Some(c) = scene.get_mut::<crate::components::BehaviorTreeComponent>(entity) {
                *c = component;
            }
            self.last_agent_count += 1;
        }
    }
}

/// Convenience alias noting the runtime type embedded in the component.
pub type BehaviorTreeRuntime = BtRuntime;
pub type SharedBehaviorTree = Arc<BehaviorTree>;
pub type BtStatusAlias = BtStatus;
