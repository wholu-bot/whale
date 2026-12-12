//! Scene-owned component types, ported from `Components.h` and
//! `RenderPacket.h` (RenderableComponent only).

use crate::math::{Aabb, Mat4, Transform, Vec2, Vec3, Vec4};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TransformComponent {
    pub local: Transform,
    pub local_matrix: Mat4,
    pub world_matrix: Mat4,
    pub local_dirty: bool,
    pub world_dirty: bool,
}
impl Default for TransformComponent {
    fn default() -> Self {
        Self {
            local: Transform::default(),
            local_matrix: Mat4::identity(),
            world_matrix: Mat4::identity(),
            local_dirty: true,
            world_dirty: true,
        }
    }
}
impl TransformComponent {
    pub fn new(local: Transform) -> Self {
        Self {
            local_matrix: local.matrix(),
            local,
            ..Default::default()
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct NameComponent {
    pub name: String,
}
impl NameComponent {
    pub fn new(name: impl Into<String>) -> Self {
        Self { name: name.into() }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct VisibleTag;
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct HiddenTag;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RenderableComponent {
    pub mesh: u32,
    pub material: u32,
    pub bounds: Aabb,
    pub flags: u32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DecalComponent {
    pub size: Vec3,
    pub volume: u32,
    pub tint: Vec4,
    pub atlas_offset: Vec2,
    pub atlas_scale: Vec2,
    pub roughness: f32,
    pub metallic: f32,
    pub normal_strength: f32,
    pub max_distance: f32,
    pub fade_distance: f32,
    pub sort_order: u32,
    pub visible: bool,
}
impl Default for DecalComponent {
    fn default() -> Self {
        Self {
            size: Vec3::one(),
            volume: 0,
            tint: Vec4::white(),
            atlas_offset: Vec2::new(0.0, 0.0),
            atlas_scale: Vec2::one(),
            roughness: 0.55,
            metallic: 0.0,
            normal_strength: 1.0,
            max_distance: 60.0,
            fade_distance: 12.0,
            sort_order: 0,
            visible: true,
        }
    }
}

#[derive(Clone, Debug)]
pub struct BehaviorTreeComponent {
    pub tree_asset_id: u64,
    pub enabled: bool,
    // Runtime state (rebuilt when a tree is bound after loading).
    pub tree: Option<std::sync::Arc<crate::behavior_tree::BehaviorTree>>,
    pub blackboard: crate::behavior_tree::Blackboard,
    pub runtime: crate::behavior_tree::BehaviorTreeRuntime,
    pub last_status: crate::behavior_tree::BtStatus,
    pub requested_animation: String,
    pub tick_count: u64,
}

impl Default for BehaviorTreeComponent {
    fn default() -> Self {
        Self {
            tree_asset_id: 0,
            enabled: true,
            tree: None,
            blackboard: crate::behavior_tree::Blackboard::default(),
            runtime: crate::behavior_tree::BehaviorTreeRuntime::default(),
            last_status: crate::behavior_tree::BtStatus::Idle,
            requested_animation: String::new(),
            tick_count: 0,
        }
    }
}

impl BehaviorTreeComponent {
    #[must_use]
    pub fn has_tree(&self) -> bool {
        self.tree.is_some()
    }
    pub fn set_tree(&mut self, tree: Option<std::sync::Arc<crate::behavior_tree::BehaviorTree>>) {
        if let Some(tree) = &tree {
            self.blackboard = tree.blackboard_defaults.clone();
        } else {
            self.blackboard.clear();
        }
        self.tree = tree;
        self.runtime.reset();
        self.last_status = crate::behavior_tree::BtStatus::Idle;
        self.requested_animation.clear();
        self.tick_count = 0;
    }
}
