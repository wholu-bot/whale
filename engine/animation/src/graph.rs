//! Animation graph, ported (core) from `Graph.cpp`: topological nodes
//! (clip/sequence/blend1d/blend2d/layered/additive/external), sync-group
//! leader mapping for clip sources, reachable-only clip-node events.

use crate::blend::{BlendSpace1D, BlendSpace2D};
use crate::events::collect_events;
use crate::math::clamp;
use crate::pose::{Pose, apply_additive, blend_pose_masked, make_additive_bind};
use crate::sampler::{sample_clip, wrap_clip_time};
use crate::skeleton::{AnimEvent, Clip, Skeleton, SyncMethod};
use crate::sync::sync_clip_time;

pub const K_INVALID_GRAPH_NODE: u16 = 0xFFFF;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GraphNodeType {
    Clip,
    Sequence,
    Blend1D,
    Blend2D,
    Layered,
    Additive,
    ExternalPose,
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GraphBlendSample {
    pub position: f32,
    pub clip: u16,
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GraphBlendSample2D {
    pub x: f32,
    pub y: f32,
    pub clip: u16,
}

#[derive(Clone, Debug)]
pub struct GraphNode {
    pub ty: GraphNodeType,
    pub clip: u16,
    pub clips: Vec<u16>,
    pub samples: Vec<GraphBlendSample>,
    pub samples2d: Vec<GraphBlendSample2D>,
    pub base: u16,
    pub layer: u16,
    pub mask: Vec<f32>,
    pub alpha: f32,
    pub mask_bones: u32,
    pub position: f32,
    pub position_x: f32,
    pub position_y: f32,
    pub play_rate: f32,
    pub loop_: bool,
    pub external: Pose,
    pub sync_group: u32,
    pub sync_method: SyncMethod,
}
impl Default for GraphNode {
    fn default() -> Self {
        Self {
            ty: GraphNodeType::Clip,
            clip: crate::skeleton::K_INVALID_CLIP,
            clips: Vec::new(),
            samples: Vec::new(),
            samples2d: Vec::new(),
            base: K_INVALID_GRAPH_NODE,
            layer: K_INVALID_GRAPH_NODE,
            mask: Vec::new(),
            alpha: 1.0,
            mask_bones: 0,
            position: 0.0,
            position_x: 0.0,
            position_y: 0.0,
            play_rate: 1.0,
            loop_: true,
            external: Pose::default(),
            sync_group: 0,
            sync_method: SyncMethod::Marker,
        }
    }
}

pub struct AnimationGraph<'a> {
    skeleton: Option<&'a Skeleton>,
    clips: Option<&'a [Clip]>,
    nodes: Vec<GraphNode>,
    poses: Vec<Pose>,
    events: Vec<AnimEvent>,
    previous_time: f32,
    evaluated: bool,
}
impl<'a> AnimationGraph<'a> {
    pub fn new() -> Self {
        Self {
            skeleton: None,
            clips: None,
            nodes: Vec::new(),
            poses: Vec::new(),
            events: Vec::new(),
            previous_time: 0.0,
            evaluated: false,
        }
    }
    pub fn bind(&mut self, skeleton: Option<&'a Skeleton>, clips: Option<&'a [Clip]>) {
        self.skeleton = skeleton;
        self.clips = clips;
    }
    fn clip_at(&self, i: u16) -> Option<&'a Clip> {
        self.clips.and_then(|c| c.get(i as usize))
    }
    fn push_node(&mut self, node: GraphNode) -> u16 {
        let idx = self.nodes.len() as u16;
        self.nodes.push(node);
        self.poses.push(Pose::default());
        idx
    }
    pub fn add_clip(&mut self, clip: u16, play_rate: f32, loop_: bool) -> u16 {
        self.push_node(GraphNode {
            ty: GraphNodeType::Clip,
            clip,
            play_rate,
            loop_,
            ..Default::default()
        })
    }
    pub fn add_sequence(&mut self, clips: &[u16], play_rate: f32, loop_: bool) -> u16 {
        self.push_node(GraphNode {
            ty: GraphNodeType::Sequence,
            clips: clips.to_vec(),
            play_rate,
            loop_,
            ..Default::default()
        })
    }
    pub fn add_blend1d(
        &mut self,
        samples: &[GraphBlendSample],
        position: f32,
        play_rate: f32,
        loop_: bool,
    ) -> u16 {
        let mut sorted = samples.to_vec();
        sorted.sort_by(|a, b| {
            a.position
                .partial_cmp(&b.position)
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        self.push_node(GraphNode {
            ty: GraphNodeType::Blend1D,
            samples: sorted,
            position,
            play_rate,
            loop_,
            ..Default::default()
        })
    }
    pub fn add_blend2d(
        &mut self,
        samples: &[GraphBlendSample2D],
        x: f32,
        y: f32,
        play_rate: f32,
        loop_: bool,
    ) -> u16 {
        self.push_node(GraphNode {
            ty: GraphNodeType::Blend2D,
            samples2d: samples.to_vec(),
            position_x: x,
            position_y: y,
            play_rate,
            loop_,
            ..Default::default()
        })
    }
    pub fn add_external_pose(&mut self) -> u16 {
        self.push_node(GraphNode {
            ty: GraphNodeType::ExternalPose,
            ..Default::default()
        })
    }
    pub fn set_external_pose(&mut self, node: u16, pose: Pose) -> bool {
        let Some(n) = self.nodes.get_mut(node as usize) else {
            return false;
        };
        if n.ty != GraphNodeType::ExternalPose {
            return false;
        }
        n.external = pose;
        true
    }
    pub fn add_layered(&mut self, base: u16, layer: u16, alpha: f32, mask: &[f32]) -> u16 {
        self.push_node(GraphNode {
            ty: GraphNodeType::Layered,
            base,
            layer,
            alpha,
            mask: mask.to_vec(),
            ..Default::default()
        })
    }
    pub fn add_additive(&mut self, base: u16, additive: u16, alpha: f32) -> u16 {
        self.push_node(GraphNode {
            ty: GraphNodeType::Additive,
            base,
            layer: additive,
            alpha,
            ..Default::default()
        })
    }
    pub fn set_alpha(&mut self, node: u16, alpha: f32) -> bool {
        match self.nodes.get_mut(node as usize) {
            Some(n) => {
                n.alpha = alpha;
                true
            }
            None => false,
        }
    }
    pub fn set_position(&mut self, node: u16, position: f32) -> bool {
        match self.nodes.get_mut(node as usize) {
            Some(n) => {
                n.position = position;
                true
            }
            None => false,
        }
    }
    pub fn set_position2d(&mut self, node: u16, x: f32, y: f32) -> bool {
        match self.nodes.get_mut(node as usize) {
            Some(n) => {
                n.position_x = x;
                n.position_y = y;
                true
            }
            None => false,
        }
    }
    pub fn set_mask(&mut self, node: u16, mask: &[f32]) -> bool {
        match self.nodes.get_mut(node as usize) {
            Some(n) => {
                n.mask = mask.to_vec();
                true
            }
            None => false,
        }
    }
    pub fn set_mask_bones(&mut self, node: u16, bone_count: u32) -> bool {
        match self.nodes.get_mut(node as usize) {
            Some(n) => {
                n.mask_bones = bone_count;
                true
            }
            None => false,
        }
    }
    pub fn set_sync_group(&mut self, node: u16, group: u32, method: SyncMethod) -> bool {
        let Some(n) = self.nodes.get_mut(node as usize) else {
            return false;
        };
        if !matches!(
            n.ty,
            GraphNodeType::Clip
                | GraphNodeType::Sequence
                | GraphNodeType::Blend1D
                | GraphNodeType::Blend2D
                | GraphNodeType::ExternalPose
        ) {
            return false;
        }
        n.sync_group = group;
        n.sync_method = method;
        true
    }
    pub fn ready(&self) -> bool {
        self.skeleton.is_some() && self.clips.is_some()
    }
    pub fn node_count(&self) -> usize {
        self.nodes.len()
    }
    pub fn node(&self, i: u16) -> &GraphNode {
        &self.nodes[i as usize]
    }
    pub fn node_pose(&self, i: u16) -> Option<&Pose> {
        if !self.evaluated {
            return None;
        }
        self.poses.get(i as usize)
    }
    pub fn events(&self) -> &[AnimEvent] {
        &self.events
    }
    pub fn take_events(&mut self) -> Vec<AnimEvent> {
        std::mem::take(&mut self.events)
    }
    pub fn clear_events(&mut self) {
        self.events.clear();
    }

    fn sequence_cursor(&self, node: &GraphNode, time: f32) -> Option<(u16, f32)> {
        let mut t = time;
        let mut total = 0.0f32;
        for &ci in &node.clips {
            let Some(clip) = self.clip_at(ci) else {
                continue;
            };
            total += clip.duration.max(0.0);
        }
        if total <= 0.0 {
            return None;
        }
        if node.loop_ {
            t = wrap_clip_time(t, total, true);
        } else {
            t = t.clamp(0.0, total);
        }
        let mut acc = 0.0f32;
        for &ci in &node.clips {
            let Some(clip) = self.clip_at(ci) else {
                continue;
            };
            if t < acc + clip.duration || ci == *node.clips.last().unwrap() {
                return Some((ci, (t - acc).max(0.0)));
            }
            acc += clip.duration;
        }
        None
    }

    fn local_time_for(node: &GraphNode, clip: &Clip, time: f32) -> f32 {
        wrap_clip_time(time * node.play_rate, clip.duration, node.loop_)
    }

    pub fn evaluate(&mut self, time: f32, out: &mut Pose) {
        let Some(skeleton) = self.skeleton else {
            return;
        };
        self.events.clear();
        // Sync leaders: first source node per group (clip nodes only for timing).
        let mut leaders: Vec<(u32, u16, f32)> = Vec::new(); // group, clip, local_time
        for (i, node) in self.nodes.iter().enumerate() {
            if node.sync_group != 0 && node.ty == GraphNodeType::Clip {
                if let Some(clip) = self.clip_at(node.clip) {
                    if !leaders.iter().any(|(g, _, _)| *g == node.sync_group) {
                        leaders.push((
                            node.sync_group,
                            node.clip,
                            Self::local_time_for(node, clip, time),
                        ));
                    }
                }
            }
            let _ = i;
        }
        let node_count = self.nodes.len();
        for idx in 0..node_count {
            let node = self.nodes[idx].clone();
            let mut pose = Pose::from_bind(skeleton);
            match node.ty {
                GraphNodeType::Clip => {
                    if let Some(clip) = self.clip_at(node.clip).cloned() {
                        let mut lt = Self::local_time_for(&node, &clip, time);
                        if node.sync_group != 0 {
                            if let Some(&(_, leader_clip, leader_time)) =
                                leaders.iter().find(|(g, _, _)| *g == node.sync_group)
                            {
                                if leader_clip != node.clip {
                                    if let Some(leader) = self.clip_at(leader_clip).cloned() {
                                        lt = sync_clip_time(
                                            &leader,
                                            leader_time,
                                            &clip,
                                            node.sync_method,
                                        );
                                    }
                                }
                            }
                        }
                        sample_clip(&clip, lt, &mut pose);
                    }
                }
                GraphNodeType::Sequence => {
                    if let Some((ci, lt)) = self.sequence_cursor(&node, time * node.play_rate) {
                        if let Some(clip) = self.clip_at(ci).cloned() {
                            sample_clip(&clip, lt, &mut pose);
                        }
                    }
                }
                GraphNodeType::Blend1D => {
                    let mut space = BlendSpace1D::default();
                    for s in &node.samples {
                        space.samples.push(crate::blend::BlendSample {
                            position: s.position,
                            clip: s.clip,
                        });
                    }
                    let (lower, upper, alpha) = space.evaluate(node.position);
                    let clips_ref: Vec<Clip> = self.clips.map(|c| c.to_vec()).unwrap_or_default();
                    let mut scratch = Pose::default();
                    space.sample(
                        &clips_ref,
                        skeleton,
                        node.position,
                        0.0,
                        &mut pose,
                        &mut scratch,
                    );
                    let _ = (lower, upper, alpha);
                    // space.sample used phase 0; re-sample at graph time:
                    pose.reset_to_bind(skeleton);
                    if let Some(clip) = clips_ref.get(lower as usize).cloned() {
                        sample_clip(&clip, Self::local_time_for(&node, &clip, time), &mut pose);
                    }
                    if alpha > 0.0 && lower != upper {
                        if let Some(clip) = clips_ref.get(upper as usize).cloned() {
                            let mut up = Pose::from_bind(skeleton);
                            sample_clip(&clip, Self::local_time_for(&node, &clip, time), &mut up);
                            pose = crate::pose::blend_pose(&pose, &up, alpha);
                        }
                    }
                }
                GraphNodeType::Blend2D => {
                    let mut space = BlendSpace2D::default();
                    for s in &node.samples2d {
                        space.add(s.x, s.y, s.clip);
                    }
                    space.triangulate();
                    let clips_ref: Vec<Clip> = self.clips.map(|c| c.to_vec()).unwrap_or_default();
                    let weights = space.evaluate(node.position_x, node.position_y);
                    let mut acc: Option<Pose> = None;
                    let mut total_w = 0.0f32;
                    for w in &weights {
                        let Some(clip) = clips_ref.get(w.clip as usize) else {
                            continue;
                        };
                        let mut p = Pose::from_bind(skeleton);
                        sample_clip(clip, Self::local_time_for(&node, clip, time), &mut p);
                        match &mut acc {
                            None => {
                                acc = Some(p);
                                total_w = w.weight;
                            }
                            Some(a) => {
                                let alpha = w.weight / (total_w + w.weight);
                                *a = crate::pose::blend_pose(a, &p, alpha);
                                total_w += w.weight;
                            }
                        }
                    }
                    if let Some(a) = acc {
                        pose = a;
                    }
                }
                GraphNodeType::Layered => {
                    let base = self
                        .poses
                        .get(node.base as usize)
                        .cloned()
                        .unwrap_or_else(|| Pose::from_bind(skeleton));
                    let layer = self
                        .poses
                        .get(node.layer as usize)
                        .cloned()
                        .unwrap_or(base.clone());
                    pose = if node.mask_bones != 0
                        && node.mask_bones as usize != skeleton.bone_count()
                    {
                        // Stale guard path in C++ zeroes the layer; keep base.
                        base
                    } else if node.mask.is_empty() {
                        crate::pose::blend_pose(&base, &layer, clamp(node.alpha, 0.0, 1.0))
                    } else {
                        blend_pose_masked(&base, &layer, node.alpha, &node.mask)
                    };
                }
                GraphNodeType::Additive => {
                    let base = self
                        .poses
                        .get(node.base as usize)
                        .cloned()
                        .unwrap_or_else(|| Pose::from_bind(skeleton));
                    let additive_pose = self
                        .poses
                        .get(node.layer as usize)
                        .cloned()
                        .unwrap_or_else(|| Pose::from_bind(skeleton));
                    let delta = make_additive_bind(&additive_pose, skeleton);
                    pose = apply_additive(&base, &delta, node.alpha);
                }
                GraphNodeType::ExternalPose => {
                    if node.external.len() == skeleton.bone_count() {
                        pose = node.external.clone();
                    }
                }
            }
            self.poses[idx] = pose;
        }
        if node_count > 0 {
            *out = self.poses[node_count - 1].clone();
        }
        // Events: clip nodes reachable from the last node.
        let reachable = self.reachable_flags();
        let prev = self.previous_time;
        for (i, node) in self.nodes.iter().enumerate() {
            if !reachable[i] || node.ty != GraphNodeType::Clip {
                continue;
            }
            if let Some(clip) = self.clip_at(node.clip).cloned() {
                let cur = Self::local_time_for(node, &clip, time);
                let prv = Self::local_time_for(node, &clip, prev);
                collect_events(&clip, prv, cur, &mut self.events);
            }
        }
        self.previous_time = time;
        self.evaluated = true;
    }
    fn reachable_flags(&self) -> Vec<bool> {
        let n = self.nodes.len();
        let mut reach = vec![false; n];
        if n == 0 {
            return reach;
        }
        let mut stack = vec![n - 1];
        while let Some(i) = stack.pop() {
            if reach[i] {
                continue;
            }
            reach[i] = true;
            let node = &self.nodes[i];
            for dep in [node.base, node.layer] {
                if dep != K_INVALID_GRAPH_NODE && (dep as usize) < n {
                    stack.push(dep as usize);
                }
            }
        }
        reach
    }
}
impl<'a> Default for AnimationGraph<'a> {
    fn default() -> Self {
        Self::new()
    }
}
