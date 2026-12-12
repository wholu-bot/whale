//! Blend spaces 1D and 2D, ported from `Blend.cpp` / `Blend2D.cpp`
//! (Bowyer-Watson Delaunay with the same deterministic ordering, barycentric
//! weights inside a triangle, closest-edge folding outside the hull).

use crate::math::clamp;
use crate::pose::{Pose, blend_pose};
use crate::sampler::sample_clip;
use crate::skeleton::{Clip, Skeleton};

// ---------- 1D ----------
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BlendSample {
    pub position: f32,
    pub clip: u16,
}
#[derive(Clone, Debug, Default)]
pub struct BlendSpace1D {
    pub samples: Vec<BlendSample>,
}
impl BlendSpace1D {
    pub fn add(&mut self, position: f32, clip: u16) {
        let idx = self.samples.partition_point(|s| s.position <= position);
        self.samples.insert(idx, BlendSample { position, clip });
    }
    pub fn sort(&mut self) {
        self.samples.sort_by(|a, b| {
            a.position
                .partial_cmp(&b.position)
                .unwrap_or(std::cmp::Ordering::Equal)
        });
    }
    pub fn is_empty(&self) -> bool {
        self.samples.is_empty()
    }
    pub fn len(&self) -> usize {
        self.samples.len()
    }
    pub fn evaluate(&self, position: f32) -> (u16, u16, f32) {
        if self.samples.is_empty() {
            return (0, 0, 0.0);
        }
        if self.samples.len() == 1 || position <= self.samples[0].position {
            let c = self.samples[0].clip;
            return (c, c, 0.0);
        }
        let last = self.samples.last().unwrap();
        if position >= last.position {
            return (last.clip, last.clip, 0.0);
        }
        let next = self.samples.partition_point(|s| s.position <= position);
        let lower = next.saturating_sub(1);
        let span = self.samples[next].position - self.samples[lower].position;
        let alpha = if span > 1e-8 {
            clamp((position - self.samples[lower].position) / span, 0.0, 1.0)
        } else {
            0.0
        };
        (self.samples[lower].clip, self.samples[next].clip, alpha)
    }
    pub fn sample(
        &self,
        clips: &[Clip],
        skeleton: &Skeleton,
        position: f32,
        phase: f32,
        out: &mut Pose,
        scratch: &mut Pose,
    ) {
        let (lower, upper, alpha) = self.evaluate(position);
        out.reset_to_bind(skeleton);
        if let Some(clip) = clips.get(lower as usize) {
            sample_clip(clip, clamp(phase, 0.0, 1.0) * clip.duration, out);
        }
        if alpha <= 0.0 || lower == upper {
            return;
        }
        let Some(upper_clip) = clips.get(upper as usize) else {
            return;
        };
        scratch.reset_to_bind(skeleton);
        sample_clip(
            upper_clip,
            clamp(phase, 0.0, 1.0) * upper_clip.duration,
            scratch,
        );
        *out = blend_pose(out, &scratch.clone(), alpha);
    }
}

// ---------- 2D ----------
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BlendSample2D {
    pub x: f32,
    pub y: f32,
    pub clip: u16,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BlendTriangle {
    pub a: u16,
    pub b: u16,
    pub c: u16,
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WeightedBlendSample {
    pub sample: u16,
    pub clip: u16,
    pub weight: f32,
}

const POS_EPS: f32 = 1e-6;
const AREA_EPS: f32 = 1e-9;

#[derive(Clone, Copy)]
struct Pt {
    x: f32,
    y: f32,
}
fn cross2(ax: f32, ay: f32, bx: f32, by: f32) -> f32 {
    ax * by - ay * bx
}
fn area2(a: Pt, b: Pt, c: Pt) -> f32 {
    cross2(b.x - a.x, b.y - a.y, c.x - a.x, c.y - a.y)
}
fn dist_sq(a: Pt, b: Pt) -> f32 {
    let dx = a.x - b.x;
    let dy = a.y - b.y;
    dx * dx + dy * dy
}
fn circum_contains(a: Pt, b: Pt, c: Pt, p: Pt) -> bool {
    let d = 2.0 * area2(a, b, c);
    if d.abs() < 1e-12 {
        return false;
    }
    let (bx, by) = (b.x - a.x, b.y - a.y);
    let (cx, cy) = (c.x - a.x, c.y - a.y);
    let (px, py) = (p.x - a.x, p.y - a.y);
    let b2 = bx * bx + by * by;
    let c2 = cx * cx + cy * cy;
    let ux = (cy * b2 - by * c2) / d;
    let uy = (bx * c2 - cx * b2) / d;
    let r2 = ux * ux + uy * uy;
    let dx = px - ux;
    let dy = py - uy;
    let p2 = dx * dx + dy * dy;
    p2 <= r2 + 1e-5 * (1.0 + r2)
}

fn build_triangulation(samples: &[BlendSample2D]) -> Vec<BlendTriangle> {
    if samples.len() < 3 {
        return Vec::new();
    }
    let mut points: Vec<Pt> = Vec::new();
    let mut source: Vec<usize> = Vec::new();
    for (i, s) in samples.iter().enumerate() {
        let cand = Pt { x: s.x, y: s.y };
        if !points
            .iter()
            .any(|p| dist_sq(*p, cand) <= POS_EPS * POS_EPS)
        {
            points.push(cand);
            source.push(i);
        }
    }
    if points.len() < 3 {
        return Vec::new();
    }
    let collinear = points[2..]
        .iter()
        .all(|p| area2(points[0], points[1], *p).abs() <= AREA_EPS);
    if collinear {
        return Vec::new();
    }
    let (mut min_x, mut max_x) = (points[0].x, points[0].x);
    let (mut min_y, mut max_y) = (points[0].y, points[0].y);
    for p in &points {
        min_x = min_x.min(p.x);
        max_x = max_x.max(p.x);
        min_y = min_y.min(p.y);
        max_y = max_y.max(p.y);
    }
    let span = (max_x - min_x).max(max_y - min_y);
    let (cx, cy) = (0.5 * (min_x + max_x), 0.5 * (min_y + max_y));
    let radius = span * 10.0 + 1.0;
    let n = points.len();
    let mut all = points.clone();
    all.push(Pt {
        x: cx - 2.0 * radius,
        y: cy - radius,
    });
    all.push(Pt {
        x: cx + 2.0 * radius,
        y: cy - radius,
    });
    all.push(Pt {
        x: cx,
        y: cy + 2.0 * radius,
    });
    let mut work: Vec<[usize; 3]> = vec![[n, n + 1, n + 2]];
    for pi in 0..n {
        let point = all[pi];
        let bad: Vec<usize> = work
            .iter()
            .enumerate()
            .filter(|(_, t)| circum_contains(all[t[0]], all[t[1]], all[t[2]], point))
            .map(|(i, _)| i)
            .collect();
        if bad.is_empty() {
            continue;
        }
        let mut boundary: Vec<(usize, usize)> = Vec::new();
        for &bi in &bad {
            let t = work[bi];
            for e in 0..3 {
                let (a, b) = (t[e], t[(e + 1) % 3]);
                if let Some(pos) = boundary
                    .iter()
                    .position(|&(x, y)| (x == a && y == b) || (x == b && y == a))
                {
                    boundary.remove(pos);
                } else {
                    boundary.push((a, b));
                }
            }
        }
        let mut kept = Vec::new();
        for (i, t) in work.iter().enumerate() {
            if !bad.contains(&i) {
                kept.push(*t);
            }
        }
        work = kept;
        for &(a, b) in &boundary {
            if area2(all[a], all[b], point).abs() > AREA_EPS {
                work.push([a, b, pi]);
            }
        }
    }
    let mut result: Vec<BlendTriangle> = Vec::new();
    for t in work {
        if t.iter().any(|&v| v >= n) {
            continue;
        }
        let mut idx = [
            source[t[0]] as u16,
            source[t[1]] as u16,
            source[t[2]] as u16,
        ];
        idx.sort();
        // Keep sorted-by-index triangles (matching the C++ sorted output).
        result.push(BlendTriangle {
            a: idx[0],
            b: idx[1],
            c: idx[2],
        });
    }
    result.sort_by_key(|t| (t.a, t.b, t.c));
    result.dedup();
    result
}

fn barycentric(p: Pt, a: Pt, b: Pt, c: Pt) -> Option<(f32, f32, f32)> {
    let d = area2(a, b, c);
    if d.abs() < 1e-12 {
        return None;
    }
    let wa = area2(p, b, c) / d;
    let wb = area2(a, p, c) / d;
    let wc = 1.0 - wa - wb;
    if wa >= -1e-6 && wb >= -1e-6 && wc >= -1e-6 {
        Some((wa.max(0.0), wb.max(0.0), wc.max(0.0)))
    } else {
        None
    }
}

fn closest_on_segment(p: Pt, a: Pt, b: Pt) -> (Pt, f32) {
    let abx = b.x - a.x;
    let aby = b.y - a.y;
    let len2 = abx * abx + aby * aby;
    let t = if len2 > 0.0 {
        clamp(((p.x - a.x) * abx + (p.y - a.y) * aby) / len2, 0.0, 1.0)
    } else {
        0.0
    };
    (
        Pt {
            x: a.x + abx * t,
            y: a.y + aby * t,
        },
        t,
    )
}

#[derive(Clone, Debug, Default)]
pub struct BlendSpace2D {
    pub samples: Vec<BlendSample2D>,
    explicit_triangles: Vec<BlendTriangle>,
    auto_triangles: Vec<BlendTriangle>,
    auto_valid: bool,
}
impl BlendSpace2D {
    pub fn add(&mut self, x: f32, y: f32, clip: u16) {
        self.samples.push(BlendSample2D { x, y, clip });
        self.auto_valid = false;
    }
    pub fn add_triangle(&mut self, a: u16, b: u16, c: u16) -> bool {
        let n = self.samples.len();
        if a as usize >= n || b as usize >= n || c as usize >= n || a == b || b == c || a == c {
            return false;
        }
        let (pa, pb, pc) = (
            Pt {
                x: self.samples[a as usize].x,
                y: self.samples[a as usize].y,
            },
            Pt {
                x: self.samples[b as usize].x,
                y: self.samples[b as usize].y,
            },
            Pt {
                x: self.samples[c as usize].x,
                y: self.samples[c as usize].y,
            },
        );
        if area2(pa, pb, pc).abs() <= AREA_EPS {
            return false;
        }
        self.explicit_triangles.push(BlendTriangle { a, b, c });
        true
    }
    pub fn clear_triangles(&mut self) {
        self.explicit_triangles.clear();
        self.auto_valid = false;
    }
    pub fn triangulate(&mut self) -> bool {
        self.auto_triangles = build_triangulation(&self.samples);
        self.auto_valid = true;
        !self.auto_triangles.is_empty()
    }
    pub fn is_empty(&self) -> bool {
        self.samples.is_empty()
    }
    pub fn len(&self) -> usize {
        self.samples.len()
    }
    pub fn has_explicit_triangles(&self) -> bool {
        !self.explicit_triangles.is_empty()
    }
    pub fn triangles(&self) -> &[BlendTriangle] {
        if !self.explicit_triangles.is_empty() {
            &self.explicit_triangles
        } else {
            &self.auto_triangles
        }
    }
    pub fn triangle_count(&self) -> usize {
        self.triangles().len()
    }
    fn active_triangles(&self) -> Vec<BlendTriangle> {
        if !self.explicit_triangles.is_empty() {
            return self.explicit_triangles.clone();
        }
        if self.auto_valid {
            return self.auto_triangles.clone();
        }
        // Lazy build (C++ caches in mutable members; here evaluate takes &mut-free
        // fallback by building a local copy when needed via triangulate at call sites
        // that need it — but evaluate below builds locally if unbuilt).
        build_triangulation(&self.samples)
    }

    pub fn evaluate(&self, x: f32, y: f32) -> Vec<WeightedBlendSample> {
        let mut out: Vec<WeightedBlendSample> = Vec::new();
        if self.samples.is_empty() {
            return out;
        }
        let p = Pt { x, y };
        let tris = self.active_triangles();
        // Inside a triangle: barycentric.
        for t in &tris {
            let (pa, pb, pc) = (
                Pt {
                    x: self.samples[t.a as usize].x,
                    y: self.samples[t.a as usize].y,
                },
                Pt {
                    x: self.samples[t.b as usize].x,
                    y: self.samples[t.b as usize].y,
                },
                Pt {
                    x: self.samples[t.c as usize].x,
                    y: self.samples[t.c as usize].y,
                },
            );
            if let Some((wa, wb, wc)) = barycentric(p, pa, pb, pc) {
                for (idx, w) in [(t.a, wa), (t.b, wb), (t.c, wc)] {
                    if w > 0.0 {
                        out.push(WeightedBlendSample {
                            sample: idx,
                            clip: self.samples[idx as usize].clip,
                            weight: w,
                        });
                    }
                }
                sort_weighted(&mut out);
                return out;
            }
        }
        if !tris.is_empty() {
            // Outside hull: closest point on any triangle edge folds to edge/vertex.
            let mut best: Option<(f32, u16, u16, f32)> = None;
            for t in &tris {
                for &(i, j) in &[(t.a, t.b), (t.b, t.c), (t.c, t.a)] {
                    let (pa, pb) = (
                        Pt {
                            x: self.samples[i as usize].x,
                            y: self.samples[i as usize].y,
                        },
                        Pt {
                            x: self.samples[j as usize].x,
                            y: self.samples[j as usize].y,
                        },
                    );
                    let (closest, tt) = closest_on_segment(p, pa, pb);
                    let d = dist_sq(p, closest);
                    if best.is_none() || d < best.unwrap().0 {
                        best = Some((d, i, j, tt));
                    }
                }
            }
            if let Some((_, i, j, tt)) = best {
                if tt > 0.0 {
                    out.push(WeightedBlendSample {
                        sample: i,
                        clip: self.samples[i as usize].clip,
                        weight: 1.0 - tt,
                    });
                }
                if tt < 1.0 {
                    out.push(WeightedBlendSample {
                        sample: j,
                        clip: self.samples[j as usize].clip,
                        weight: tt,
                    });
                }
                sort_weighted(&mut out);
                return out;
            }
        }
        // Degenerate/collinear: dominant-axis bracket or single nearest.
        let (mut min_x, mut max_x, mut min_y, mut max_y) = (
            self.samples[0].x,
            self.samples[0].x,
            self.samples[0].y,
            self.samples[0].y,
        );
        for s in &self.samples {
            min_x = min_x.min(s.x);
            max_x = max_x.max(s.x);
            min_y = min_y.min(s.y);
            max_y = max_y.max(s.y);
        }
        let use_x = (max_x - min_x) >= (max_y - min_y);
        let coord = |s: &BlendSample2D| if use_x { s.x } else { s.y };
        let v = if use_x { x } else { y };
        let mut sorted: Vec<usize> = (0..self.samples.len()).collect();
        sorted.sort_by(|&a, &b| {
            coord(&self.samples[a])
                .partial_cmp(&coord(&self.samples[b]))
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        if sorted.len() == 1 || v <= coord(&self.samples[sorted[0]]) {
            let i = sorted[0];
            out.push(WeightedBlendSample {
                sample: i as u16,
                clip: self.samples[i].clip,
                weight: 1.0,
            });
        } else if v >= coord(&self.samples[*sorted.last().unwrap()]) {
            let i = *sorted.last().unwrap();
            out.push(WeightedBlendSample {
                sample: i as u16,
                clip: self.samples[i].clip,
                weight: 1.0,
            });
        } else {
            let next = sorted.partition_point(|&i| coord(&self.samples[i]) <= v);
            let (a, b) = (sorted[next - 1], sorted[next]);
            let span = coord(&self.samples[b]) - coord(&self.samples[a]);
            let t = if span > 1e-8 {
                clamp((v - coord(&self.samples[a])) / span, 0.0, 1.0)
            } else {
                0.0
            };
            if t < 1.0 {
                out.push(WeightedBlendSample {
                    sample: a as u16,
                    clip: self.samples[a].clip,
                    weight: 1.0 - t,
                });
            }
            if t > 0.0 {
                out.push(WeightedBlendSample {
                    sample: b as u16,
                    clip: self.samples[b].clip,
                    weight: t,
                });
            }
        }
        sort_weighted(&mut out);
        out
    }

    pub fn sample(
        &self,
        clips: &[Clip],
        skeleton: &Skeleton,
        x: f32,
        y: f32,
        phase: f32,
        out: &mut Pose,
        _scratch: &mut Pose,
    ) {
        let weights = self.evaluate(x, y);
        out.reset_to_bind(skeleton);
        // Running weighted blend renormalized across all weighted samples.
        let mut acc: Option<Pose> = None;
        let mut total_w = 0.0f32;
        let mut tmp = Pose::default();
        for w in &weights {
            let Some(clip) = clips.get(w.clip as usize) else {
                continue;
            };
            tmp.reset_to_bind(skeleton);
            sample_clip(clip, clamp(phase, 0.0, 1.0) * clip.duration, &mut tmp);
            match &mut acc {
                None => {
                    acc = Some(tmp.clone());
                    total_w = w.weight;
                }
                Some(a) => {
                    let alpha = w.weight / (total_w + w.weight);
                    *a = blend_pose(a, &tmp, alpha);
                    total_w += w.weight;
                }
            }
        }
        if let Some(a) = acc {
            *out = a;
        }
    }
}

fn sort_weighted(out: &mut [WeightedBlendSample]) {
    out.sort_by(|a, b| {
        b.weight
            .partial_cmp(&a.weight)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then_with(|| a.sample.cmp(&b.sample))
    });
}
