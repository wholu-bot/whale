//! Navigation system, ported from `NavigationSystem.cpp` over a
//! graph navmesh. The system owns one navmesh; agents are created
//! implicitly by adding a NavAgentComponent and their path is
//! rebuilt when the target changes or a new navmesh is installed.
//! Movement delivery mirrors the C++: character desired velocity,
//! dynamic-body XZ velocity through the physics backend trait, or
//! direct local-transform integration.

use crate::components::TransformComponent;
use crate::entity::entity_index;
use crate::extra_components::{AgentStatus, NavAgentComponent};
use crate::math::Vec3;
use crate::physics_components::{
    CharacterComponent, MotionType, PhysicsBackend, RigidBodyComponent,
};
use crate::registry::Scene;
use std::collections::BinaryHeap;
use std::collections::HashMap;

#[derive(Clone, Debug, Default)]
pub struct NavPath {
    pub points: Vec<Vec3>,
    pub complete: bool,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct NavEdge {
    pub from: usize,
    pub to: usize,
    pub flags: u16,
}

#[derive(Clone, Debug, Default)]
pub struct NavMeshGraph {
    pub nodes: Vec<Vec3>,
    pub edges: Vec<NavEdge>,
}

impl NavMeshGraph {
    #[must_use]
    pub fn valid(&self) -> bool {
        !self.nodes.is_empty()
    }
    #[must_use]
    pub fn node_count(&self) -> usize {
        self.nodes.len()
    }

    fn nearest_node(&self, point: Vec3) -> Option<usize> {
        self.nodes
            .iter()
            .enumerate()
            .min_by(|a, b| {
                a.1.distance(point)
                    .partial_cmp(&b.1.distance(point))
                    .unwrap_or(std::cmp::Ordering::Equal)
            })
            .map(|(index, _)| index)
    }

    /// Dijkstra over the node graph with flag filtering and node /
    /// length budgets. Returns the node polyline (start..end).
    #[must_use]
    pub fn find_path(
        &self,
        start: Vec3,
        goal: Vec3,
        max_nodes: u32,
        max_path_length: f32,
        include_flags: u16,
        exclude_flags: u16,
    ) -> NavPath {
        let (Some(start_node), Some(goal_node)) =
            (self.nearest_node(start), self.nearest_node(goal))
        else {
            return NavPath::default();
        };
        let mut adjacency: HashMap<usize, Vec<usize>> = HashMap::new();
        for edge in &self.edges {
            if edge.flags & include_flags == 0 || edge.flags & exclude_flags != 0 {
                continue;
            }
            adjacency.entry(edge.from).or_default().push(edge.to);
            adjacency.entry(edge.to).or_default().push(edge.from);
        }
        let mut dist: HashMap<usize, f32> = HashMap::new();
        let mut prev: HashMap<usize, usize> = HashMap::new();
        let mut heap: BinaryHeap<(std::cmp::Reverse<i64>, usize)> = BinaryHeap::new();
        let key = |value: f32| std::cmp::Reverse((value * 1000.0) as i64);
        dist.insert(start_node, 0.0);
        heap.push((key(0.0), start_node));
        let mut visited_nodes = 0u32;
        while let Some((_, node)) = heap.pop() {
            visited_nodes += 1;
            if visited_nodes > max_nodes.max(1) {
                break;
            }
            if node == goal_node {
                break;
            }
            let base = dist[&node];
            if let Some(neighbors) = adjacency.get(&node) {
                for &next in neighbors {
                    let step = self.nodes[node].distance(self.nodes[next]);
                    let candidate = base + step;
                    if max_path_length > 0.0 && candidate > max_path_length {
                        continue;
                    }
                    if candidate < *dist.get(&next).unwrap_or(&f32::INFINITY) {
                        dist.insert(next, candidate);
                        prev.insert(next, node);
                        heap.push((key(candidate), next));
                    }
                }
            }
        }
        if !dist.contains_key(&goal_node) {
            return NavPath::default();
        }
        let mut chain = vec![goal_node];
        let mut current = goal_node;
        while current != start_node {
            let Some(&parent) = prev.get(&current) else {
                return NavPath::default();
            };
            chain.push(parent);
            current = parent;
        }
        chain.reverse();
        let mut points = Vec::with_capacity(chain.len() + 2);
        points.push(start);
        for node in chain {
            points.push(self.nodes[node]);
        }
        points.push(goal);
        NavPath {
            points,
            complete: true,
        }
    }

    #[must_use]
    pub fn collect_edges(&self) -> Vec<NavEdge> {
        self.edges.clone()
    }
}

/// Per-agent path-following controller (steering toward waypoints).
#[derive(Clone, Debug, Default)]
pub struct NavAgentController {
    path: NavPath,
    waypoint: usize,
    status: AgentStatus,
    velocity: Vec3,
}

impl NavAgentController {
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }
    pub fn reset(&mut self) {
        self.path = NavPath::default();
        self.waypoint = 0;
        self.status = AgentStatus::Idle;
        self.velocity = Vec3::zero();
    }
    pub fn set_path(&mut self, path: NavPath) {
        self.path = path;
        self.waypoint = 1.min(self.path.points.len().saturating_sub(1));
        self.status = if self.path.points.len() >= 2 {
            AgentStatus::HasPath
        } else {
            AgentStatus::Failed
        };
    }
    #[must_use]
    pub const fn status(&self) -> AgentStatus {
        self.status
    }
    #[must_use]
    pub fn path(&self) -> &NavPath {
        &self.path
    }

    pub fn update(
        &mut self,
        position: Vec3,
        speed: f32,
        acceleration: f32,
        tolerance: f32,
        dt: f32,
    ) -> Vec3 {
        if self.status == AgentStatus::Idle || self.status == AgentStatus::Failed {
            return Vec3::zero();
        }
        if self.path.points.is_empty() {
            self.status = AgentStatus::Failed;
            return Vec3::zero();
        }
        let target = *self.path.points.last().expect("target");
        if position.distance(target) <= tolerance.max(0.0) {
            self.status = AgentStatus::Arrived;
            self.velocity = Vec3::zero();
            return Vec3::zero();
        }
        while self.waypoint < self.path.points.len()
            && position.distance(self.path.points[self.waypoint]) <= tolerance.max(0.05)
        {
            self.waypoint += 1;
        }
        let goal = self.path.points[self.waypoint.min(self.path.points.len() - 1)];
        let to_goal = goal - position;
        let distance = to_goal.length();
        let desired = if distance > 1e-6 {
            to_goal / distance * speed.max(0.0)
        } else {
            Vec3::zero()
        };
        let max_delta = (acceleration.max(0.0) * dt).max(0.0);
        let delta = desired - self.velocity;
        let delta_len = delta.length();
        self.velocity = if delta_len > max_delta && delta_len > 1e-6 {
            self.velocity + delta / delta_len * max_delta
        } else {
            desired
        };
        self.status = AgentStatus::Moving;
        self.velocity
    }
}

#[derive(Clone, Copy, Debug)]
pub struct NavDebugDrawOptions {
    pub paths: bool,
    pub targets: bool,
    pub navmesh_edges: bool,
}
impl Default for NavDebugDrawOptions {
    fn default() -> Self {
        Self {
            paths: true,
            targets: true,
            navmesh_edges: false,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DebugLine {
    pub from: Vec3,
    pub to: Vec3,
    pub rgba: u32,
}

const K_PATH_COLOR: u32 = 0x40C0_FFFF;
const K_TARGET_COLOR: u32 = 0xFFC0_40FF;
const K_NAVMESH_COLOR: u32 = 0x3060_80FF;
const K_MAX_DEBUG_EDGES: usize = 20_000;

fn target_differs(a: Vec3, b: Vec3) -> bool {
    (a - b).length_squared() > 1.0e-6
}

pub struct NavigationSystem<B: PhysicsBackend> {
    navmesh: NavMeshGraph,
    has_navmesh: bool,
    generation: u32,
    backend: Option<B>,
    agent_controllers: HashMap<crate::entity::Entity, NavAgentController>,
}

impl<B: PhysicsBackend> Default for NavigationSystem<B> {
    fn default() -> Self {
        Self {
            navmesh: NavMeshGraph::default(),
            has_navmesh: false,
            generation: 1,
            backend: None,
            agent_controllers: HashMap::new(),
        }
    }
}

impl<B: PhysicsBackend> NavigationSystem<B> {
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
    pub fn set_navmesh(&mut self, mesh: NavMeshGraph) {
        self.navmesh = mesh;
        self.has_navmesh = self.navmesh.valid();
        self.generation = self.generation.wrapping_add(1);
        if self.generation == 0 {
            self.generation = 1;
        }
        self.agent_controllers.clear();
    }
    pub fn clear_navmesh(&mut self) {
        self.navmesh = NavMeshGraph::default();
        self.has_navmesh = false;
        self.generation = self.generation.wrapping_add(1);
        if self.generation == 0 {
            self.generation = 1;
        }
        self.agent_controllers.clear();
    }
    #[must_use]
    pub const fn has_navmesh(&self) -> bool {
        self.has_navmesh
    }
    #[must_use]
    pub fn navmesh(&self) -> Option<&NavMeshGraph> {
        if self.has_navmesh {
            Some(&self.navmesh)
        } else {
            None
        }
    }
    #[must_use]
    pub const fn generation(&self) -> u32 {
        self.generation
    }

    pub fn update(&mut self, scene: &mut Scene, fixed_dt: f32) {
        if !self.has_navmesh || fixed_dt <= 0.0 {
            return;
        }
        let generation = self.generation;
        let mut entities = scene.entities();
        entities.sort_by_key(|&e| entity_index(e));
        for entity in entities {
            let Some(mut agent) = scene.get::<NavAgentComponent>(entity).cloned() else {
                continue;
            };
            let Some(transform) = scene.get::<TransformComponent>(entity).copied() else {
                continue;
            };
            if !agent.enabled || !agent.has_target {
                self.agent_controllers.remove(&entity);
                agent.status = AgentStatus::Idle;
                agent.desired_velocity = Vec3::zero();
                agent.path_generation = 0;
                agent.path_target = Vec3::zero();
                if let Some(a) = scene.get_mut::<NavAgentComponent>(entity) {
                    *a = agent;
                }
                continue;
            }
            let position = transform.local.position;
            let controller = self.agent_controllers.entry(entity).or_default();
            if target_differs(agent.target, agent.path_target)
                || agent.path_generation != generation
                || controller.status() == AgentStatus::Idle
            {
                let path = self.navmesh.find_path(
                    position,
                    agent.target,
                    agent.max_path_nodes.clamp(1, 8192),
                    agent.max_path_length,
                    agent.path_include_flags,
                    agent.path_exclude_flags,
                );
                controller.set_path(path);
                agent.path_target = agent.target;
                agent.path_generation = generation;
            }
            let desired = controller.update(
                position,
                agent.speed,
                agent.acceleration,
                agent.target_tolerance,
                fixed_dt,
            );
            agent.desired_velocity = desired;
            agent.status = controller.status();
            if let Some(a) = scene.get_mut::<NavAgentComponent>(entity) {
                a.desired_velocity = agent.desired_velocity;
                a.status = agent.status;
                a.path_target = agent.path_target;
                a.path_generation = agent.path_generation;
            }

            if scene.has::<CharacterComponent>(entity) {
                if let Some(character) = scene.get_mut::<CharacterComponent>(entity) {
                    character.desired_velocity = desired;
                }
                continue;
            }
            if let Some(body) = scene.get::<RigidBodyComponent>(entity).cloned() {
                if body.motion != MotionType::Dynamic {
                    let next = position + desired * fixed_dt;
                    let _ = scene.set_local_transform(
                        entity,
                        crate::math::Transform {
                            position: next,
                            rotation: transform.local.rotation,
                            scale: transform.local.scale,
                        },
                    );
                    continue;
                }
                if let Some(backend) = &mut self.backend {
                    if body.body.valid() {
                        let state = backend.get_body_state(body.body);
                        backend.set_body_linear_velocity(
                            body.body,
                            Vec3::new(desired.x, state.linear_velocity.y, desired.z),
                        );
                    }
                }
                continue;
            }
            let next = position + desired * fixed_dt;
            let _ = scene.set_local_transform(
                entity,
                crate::math::Transform {
                    position: next,
                    rotation: transform.local.rotation,
                    scale: transform.local.scale,
                },
            );
        }
    }

    #[must_use]
    pub fn debug_draw(&self, scene: &Scene, options: NavDebugDrawOptions) -> Vec<DebugLine> {
        let mut lines = Vec::new();
        let mut entities = scene.entities();
        entities.sort_by_key(|&e| entity_index(e));
        for entity in entities {
            let Some(agent) = scene.get::<NavAgentComponent>(entity) else {
                continue;
            };
            if scene.get::<TransformComponent>(entity).is_none() {
                continue;
            }
            if options.paths {
                if let Some(controller) = self.agent_controllers.get(&entity) {
                    let points = &controller.path().points;
                    for window in points.windows(2) {
                        lines.push(DebugLine {
                            from: window[0],
                            to: window[1],
                            rgba: K_PATH_COLOR,
                        });
                    }
                }
            }
            if options.targets && agent.has_target {
                let target = agent.target;
                let arm = 0.25;
                lines.push(DebugLine {
                    from: target - Vec3::new(arm, 0.0, 0.0),
                    to: target + Vec3::new(arm, 0.0, 0.0),
                    rgba: K_TARGET_COLOR,
                });
                lines.push(DebugLine {
                    from: target - Vec3::new(0.0, 0.0, arm),
                    to: target + Vec3::new(0.0, 0.0, arm),
                    rgba: K_TARGET_COLOR,
                });
                lines.push(DebugLine {
                    from: target,
                    to: target + Vec3::new(0.0, 0.5, 0.0),
                    rgba: K_TARGET_COLOR,
                });
            }
        }
        if options.navmesh_edges && self.has_navmesh {
            for edge in self.navmesh.collect_edges().iter().take(K_MAX_DEBUG_EDGES) {
                lines.push(DebugLine {
                    from: self.navmesh.nodes[edge.from],
                    to: self.navmesh.nodes[edge.to],
                    rgba: K_NAVMESH_COLOR,
                });
            }
        }
        lines
    }
}
