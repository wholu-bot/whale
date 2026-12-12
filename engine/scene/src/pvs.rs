//! Visibility solves, ported from `PvsSolver.cpp`: conservative occluder
//! segment test, portal-graph BFS (with directional backface culling),
//! and axis/oriented-plane BSP flood fill.

use crate::math::{Aabb, Vec3};

fn segment_blocked_by_box(from: Vec3, to: Vec3, b: &Aabb) -> bool {
    let displacement = to - from;
    let origin = [from.x, from.y, from.z];
    let delta = [displacement.x, displacement.y, displacement.z];
    let lower = [b.min.x, b.min.y, b.min.z];
    let upper = [b.max.x, b.max.y, b.max.z];
    let mut enter = 0.0f32;
    let mut exit = 1.0f32;
    for axis in 0..3 {
        if delta[axis].abs() < 1e-12 {
            if origin[axis] < lower[axis] || origin[axis] > upper[axis] {
                return false;
            }
            continue;
        }
        let inverse = 1.0 / delta[axis];
        let mut near = (lower[axis] - origin[axis]) * inverse;
        let mut far = (upper[axis] - origin[axis]) * inverse;
        if near > far {
            std::mem::swap(&mut near, &mut far);
        }
        enter = enter.max(near);
        exit = exit.min(far);
        if enter > exit {
            return false;
        }
    }
    enter <= exit && exit > 0.0 && enter < 1.0
}

#[derive(Clone, Debug, Default)]
pub struct PvsSolver {
    occluders: Vec<Aabb>,
}
impl PvsSolver {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn clear(&mut self) {
        self.occluders.clear();
    }
    pub fn add_occluder(&mut self, bounds: Aabb) {
        if bounds.is_valid() {
            self.occluders.push(bounds);
        }
    }
    pub fn segment_visible(&self, from: Vec3, to: Vec3) -> bool {
        !self
            .occluders
            .iter()
            .any(|b| segment_blocked_by_box(from, to, b))
    }
    pub fn occluder_count(&self) -> usize {
        self.occluders.len()
    }
}

#[derive(Clone, Debug)]
pub struct Portal {
    pub from: u32,
    pub to: u32,
    pub bounds: Aabb,
    pub normal: Vec3,
}
impl Default for Portal {
    fn default() -> Self {
        Self {
            from: 0,
            to: 0,
            bounds: Aabb::default(),
            normal: Vec3::new(0.0, 0.0, 1.0),
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct PortalEdge {
    to: u32,
    portal: u32,
}

#[derive(Clone, Debug, Default)]
pub struct PortalPvs {
    cell_count: u32,
    finalized: bool,
    portals: Vec<Portal>,
    adjacency: Vec<Vec<PortalEdge>>,
}
impl PortalPvs {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn reset(&mut self, cell_count: u32) {
        self.cell_count = cell_count;
        self.finalized = false;
        self.portals.clear();
        self.adjacency.clear();
    }
    pub fn add_portal(&mut self, portal: Portal) {
        if self.finalized
            || portal.from >= self.cell_count
            || portal.to >= self.cell_count
            || portal.from == portal.to
            || !portal.bounds.is_valid()
        {
            return;
        }
        self.portals.push(portal);
    }
    pub fn finalize(&mut self) {
        self.adjacency = vec![Vec::new(); self.cell_count as usize];
        for (index, portal) in self.portals.iter().enumerate() {
            let idx = index as u32;
            self.adjacency[portal.from as usize].push(PortalEdge {
                to: portal.to,
                portal: idx,
            });
            self.adjacency[portal.to as usize].push(PortalEdge {
                to: portal.from,
                portal: idx,
            });
        }
        self.finalized = true;
    }
    pub fn finalize_from_geometry(&mut self, cell_centers: &[Vec3]) {
        for portal in &mut self.portals {
            if (portal.from as usize) < cell_centers.len() {
                let toward = cell_centers[portal.from as usize] - aabb_center(&portal.bounds);
                portal.normal = if toward.length_squared() > 1e-12 {
                    toward.normalized()
                } else {
                    Vec3::zero()
                };
            }
        }
        self.finalize();
    }
    pub fn visible_set(&self, start: u32, max_depth: u32) -> Vec<u8> {
        self.walk(start, max_depth, None)
    }
    pub fn visible_set_directional(&self, viewer: Vec3, start: u32, max_depth: u32) -> Vec<u8> {
        self.walk(start, max_depth, Some(viewer))
    }
    fn walk(&self, start: u32, max_depth: u32, viewer: Option<Vec3>) -> Vec<u8> {
        let mut visible = vec![0u8; self.cell_count as usize];
        if !self.finalized || start >= self.cell_count {
            return visible;
        }
        let mut frontier = vec![start];
        visible[start as usize] = 1;
        for _depth in 0..max_depth {
            if frontier.is_empty() {
                break;
            }
            let mut next: Vec<u32> = Vec::new();
            for &cell in &frontier {
                for edge in &self.adjacency[cell as usize] {
                    if let Some(viewer_pos) = viewer {
                        let portal = &self.portals[edge.portal as usize];
                        if portal.normal.length_squared() > 1e-12 {
                            let to_viewer = viewer_pos - aabb_center(&portal.bounds);
                            let viewer_on_from = to_viewer.dot(portal.normal) > 0.0;
                            let crossing_from = cell == portal.from;
                            if viewer_on_from != crossing_from {
                                continue;
                            }
                        }
                    }
                    if visible[edge.to as usize] == 0 {
                        visible[edge.to as usize] = 1;
                        next.push(edge.to);
                    }
                }
            }
            frontier = next;
        }
        visible
    }
    pub fn cell_count(&self) -> u32 {
        self.cell_count
    }
    pub fn portal_count(&self) -> usize {
        self.portals.len()
    }
}

pub fn aabb_center(b: &Aabb) -> Vec3 {
    Vec3::new(
        (b.min.x + b.max.x) * 0.5,
        (b.min.y + b.max.y) * 0.5,
        (b.min.z + b.max.z) * 0.5,
    )
}

#[derive(Clone, Copy, Debug)]
pub struct BspPlane {
    pub axis: u32,
    pub position: f32,
}
#[derive(Clone, Copy, Debug)]
pub struct OrientedPlane {
    pub normal: Vec3,
    pub offset: f32,
}
impl Default for OrientedPlane {
    fn default() -> Self {
        Self {
            normal: Vec3::new(0.0, 0.0, 1.0),
            offset: 0.0,
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct BspPvs {
    leaves: Vec<Vec<u32>>,
    adjacency: Vec<Vec<u32>>,
    adjacency_normals: Vec<Vec<Vec3>>,
    leaf_center: Vec<Vec3>,
    cell_leaf: Vec<u32>,
}
impl BspPvs {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn build(&mut self, cell_centers: &[Vec3], planes: &[BspPlane]) {
        let oriented: Vec<OrientedPlane> = planes
            .iter()
            .map(|p| OrientedPlane {
                normal: match p.axis {
                    0 => Vec3::unit_x(),
                    1 => Vec3::unit_y(),
                    2 => Vec3::unit_z(),
                    _ => Vec3::zero(),
                },
                offset: p.position,
            })
            .collect();
        self.build_oriented(cell_centers, &oriented);
    }
    pub fn build_oriented(&mut self, cell_centers: &[Vec3], planes: &[OrientedPlane]) {
        self.leaves.clear();
        self.adjacency.clear();
        self.adjacency_normals.clear();
        self.leaf_center.clear();
        self.cell_leaf = vec![0; cell_centers.len()];
        let all: Vec<u32> = (0..cell_centers.len() as u32).collect();
        self.build_node(&all, 0, cell_centers, planes);
    }
    fn build_node(
        &mut self,
        cells: &[u32],
        depth: usize,
        centers: &[Vec3],
        planes: &[OrientedPlane],
    ) -> Vec<u32> {
        if cells.is_empty() {
            return Vec::new();
        }
        if depth >= planes.len()
            || cells.len() == 1
            || planes[depth].normal.length_squared() < 1e-12
        {
            let leaf = self.leaves.len() as u32;
            self.leaves.push(cells.to_vec());
            self.adjacency.push(Vec::new());
            self.adjacency_normals.push(Vec::new());
            let mut centre = Vec3::zero();
            for &cell in cells {
                self.cell_leaf[cell as usize] = leaf;
                centre += centers[cell as usize];
            }
            self.leaf_center.push(centre / cells.len() as f32);
            return vec![leaf];
        }
        let plane = planes[depth];
        let mut left: Vec<u32> = Vec::new();
        let mut right: Vec<u32> = Vec::new();
        for &cell in cells {
            if centers[cell as usize].dot(plane.normal) <= plane.offset {
                left.push(cell);
            } else {
                right.push(cell);
            }
        }
        if left.is_empty() || right.is_empty() {
            return self.build_node(cells, depth + 1, centers, planes);
        }
        let left_leaves = self.build_node(&left, depth + 1, centers, planes);
        let right_leaves = self.build_node(&right, depth + 1, centers, planes);
        for &a in &left_leaves {
            for &b in &right_leaves {
                self.adjacency[a as usize].push(b);
                self.adjacency[b as usize].push(a);
                self.adjacency_normals[a as usize].push(plane.normal);
                self.adjacency_normals[b as usize].push(plane.normal);
            }
        }
        let mut combined = left_leaves;
        combined.extend(right_leaves);
        combined
    }
    fn flood(&self, start_cell: u32, max_depth: u32, viewer: Option<Vec3>) -> Vec<u8> {
        let mut visible = vec![0u8; self.cell_count() as usize];
        if start_cell as usize >= self.cell_leaf.len() || self.leaves.is_empty() {
            return visible;
        }
        let start_leaf = self.cell_leaf[start_cell as usize];
        let mut reached = vec![0u8; self.leaves.len()];
        let mut frontier = vec![start_leaf];
        reached[start_leaf as usize] = 1;
        for _depth in 0..max_depth {
            if frontier.is_empty() {
                break;
            }
            let mut next: Vec<u32> = Vec::new();
            for &leaf in &frontier {
                let source_center = self.leaf_center[leaf as usize];
                for (edge_idx, &other) in self.adjacency[leaf as usize].iter().enumerate() {
                    if reached[other as usize] != 0 {
                        continue;
                    }
                    if let Some(viewer_pos) = viewer {
                        let normal = self.adjacency_normals[leaf as usize][edge_idx];
                        if normal.length_squared() > 1e-12 {
                            let toward = self.leaf_center[other as usize] - source_center;
                            let oriented = if toward.dot(normal) >= 0.0 {
                                normal
                            } else {
                                -normal
                            };
                            if (viewer_pos - source_center).dot(oriented) > 0.0 {
                                continue;
                            }
                        }
                    }
                    reached[other as usize] = 1;
                    next.push(other);
                }
            }
            frontier = next;
        }
        for (leaf, cells) in self.leaves.iter().enumerate() {
            if reached[leaf] != 0 {
                for &cell in cells {
                    visible[cell as usize] = 1;
                }
            }
        }
        visible
    }
    pub fn visible_set(&self, start_cell: u32, max_depth: u32) -> Vec<u8> {
        self.flood(start_cell, max_depth, None)
    }
    pub fn visible_set_directional(
        &self,
        viewer: Vec3,
        start_cell: u32,
        max_depth: u32,
    ) -> Vec<u8> {
        self.flood(start_cell, max_depth, Some(viewer))
    }
    pub fn leaf_count(&self) -> usize {
        self.leaves.len()
    }
    pub fn cell_count(&self) -> u32 {
        self.cell_leaf.len() as u32
    }
}
