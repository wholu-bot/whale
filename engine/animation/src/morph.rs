//! Blend-shape / morph-target storage and evaluation, plus the CPU
//! morph-buffer first-update guard and the morph-affected material
//! fallback state machine.
//!
//! Graphics-independent: this module owns the delta arrays, the weight
//! combination rules, the LOD mask, and the CPU evaluation order. Morphs
//! are applied to local/model-space vertices before skinning, so the
//! usual order is:
//!
//! `apply_morphs -> compose palette -> GPU skinning`
//! (or
//! [`skin_morph_vertices`] as the CPU mirror used by tests).
//!
//! A target stores one delta per vertex in its range. `vertex_offset`
//! lets an importer concatenate per-primitive target arrays into one
//! buffer without re-indexing every delta.
//!
//! The process-wide opt-in states of the C++ lane (morph buffer guard,
//! material fallback) are explicit values here: pass a
//! [`MorphBufferState`] to [`apply_morphs_selected`], and own a
//! [`MorphMaterialFallback`] where the draw path needs one.

use crate::math::{Mat4, Vec3, Vec4};
use crate::skeleton::hash_name;
use std::collections::{HashMap, HashSet};

pub const K_MORPH_MAX_TARGETS: usize = 256;
pub const K_MORPH_LOD_COUNT: u32 = 8;
pub const K_MORPH_EPSILON: f32 = 1.0e-5;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MorphDelta {
    pub position: Vec3,
    pub normal: Vec3,
    /// xyz only; glTF tangent handedness is not morphed.
    pub tangent: Vec3,
}

pub fn morph_delta_finite(delta: &MorphDelta) -> bool {
    delta.position.is_finite() && delta.normal.is_finite() && delta.tangent.is_finite()
}

#[derive(Clone, Debug)]
pub struct MorphTarget {
    pub name: String,
    pub name_hash: u32,
    pub vertex_offset: u32,
    pub deltas: Vec<MorphDelta>,
    /// Bit N set: the target is evaluated at LOD N. LOD 0 is always
    /// retained for authored expression shapes; lower LODs drop
    /// eye/tongue detail first.
    pub lod_mask: u8,
}
impl Default for MorphTarget {
    fn default() -> Self {
        Self {
            name: String::new(),
            name_hash: 0,
            vertex_offset: 0,
            deltas: Vec::new(),
            lod_mask: 0x01,
        }
    }
}
impl MorphTarget {
    pub fn active_at_lod(&self, lod: u32) -> bool {
        lod < K_MORPH_LOD_COUNT && (self.lod_mask & (1u8 << lod)) != 0
    }
}

#[derive(Clone, Debug, Default)]
pub struct MorphSet {
    pub vertex_count: usize,
    pub targets: Vec<MorphTarget>,
}
impl MorphSet {
    pub fn empty(&self) -> bool {
        self.targets.is_empty()
    }
    pub fn find_hash(&self, name_hash: u32) -> i32 {
        for (index, target) in self.targets.iter().enumerate() {
            if target.name_hash == name_hash {
                return index as i32;
            }
        }
        -1
    }
    pub fn find_name(&self, name: &str) -> i32 {
        self.find_hash(hash_name(name))
    }
    pub fn active_count(&self, lod: u32) -> u32 {
        self.targets
            .iter()
            .filter(|target| target.active_at_lod(lod))
            .count() as u32
    }
}

/// Rejects out-of-range vertex ranges, duplicate names/hashes,
/// non-finite deltas, and more than [`K_MORPH_MAX_TARGETS`] targets.
pub fn validate_morph_set(morphs: &MorphSet) -> Result<(), String> {
    if morphs.targets.len() > K_MORPH_MAX_TARGETS {
        return Err("morph target count exceeds kMorphMaxTargets".to_string());
    }
    let mut hashes: HashSet<u32> = HashSet::with_capacity(morphs.targets.len());
    for target in &morphs.targets {
        if target.name.is_empty() {
            return Err("morph target has an empty name".to_string());
        }
        if target.name_hash != hash_name(&target.name) {
            return Err("morph target name hash does not match its name".to_string());
        }
        if !hashes.insert(target.name_hash) {
            return Err(format!("duplicate morph target name '{}'", target.name));
        }
        let range_end = target.vertex_offset as u64 + target.deltas.len() as u64;
        if range_end > morphs.vertex_count as u64 {
            return Err(format!(
                "morph target '{}' exceeds the vertex range",
                target.name
            ));
        }
        for delta in &target.deltas {
            if !morph_delta_finite(delta) {
                return Err(format!(
                    "morph target '{}' contains a non-finite delta",
                    target.name
                ));
            }
        }
    }
    Ok(())
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MorphCombine {
    /// The layer value replaces the base value for every target it names.
    Override,
    /// The layer value is added to the base value.
    Additive,
}

fn sanitized(value: f32) -> f32 {
    if value.is_finite() {
        value
    } else {
        0.0
    }
}

fn clamped(value: f32, min_weight: f32, max_weight: f32) -> f32 {
    let value = sanitized(value);
    value.max(min_weight).min(max_weight)
}

/// Combines two weight arrays. Missing trailing base entries read as
/// zero; missing trailing layer entries are a no-op (additive) or keep
/// the base (override). Non-finite inputs are treated as zero. Results
/// are clamped to `[min_weight, max_weight]`.
pub fn combine_morph_weights(
    base: &[f32],
    layer: &[f32],
    mode: MorphCombine,
    out: &mut [f32],
    min_weight: f32,
    max_weight: f32,
) {
    for (index, slot) in out.iter_mut().enumerate() {
        let base_value = if index < base.len() {
            sanitized(base[index])
        } else {
            0.0
        };
        let mut value = base_value;
        if index < layer.len() {
            let layer_value = sanitized(layer[index]);
            value = match mode {
                MorphCombine::Additive => base_value + layer_value,
                MorphCombine::Override => layer_value,
            };
        }
        *slot = clamped(value, min_weight, max_weight);
    }
}

/// Sanitizes a weight array in place: NaN/Inf -> 0, then clamp.
pub fn clamp_morph_weights(weights: &mut [f32], min_weight: f32, max_weight: f32) {
    for weight in weights.iter_mut() {
        *weight = clamped(*weight, min_weight, max_weight);
    }
}

/// A zeroed weight buffer sized to the set's target count.
pub fn reset_morph_weights(morphs: &MorphSet) -> Vec<f32> {
    vec![0.0; morphs.targets.len()]
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MorphVertex {
    pub position: Vec3,
    pub normal: Vec3,
    pub tangent: Vec3,
}
impl Default for MorphVertex {
    fn default() -> Self {
        Self {
            position: Vec3::zero(),
            normal: Vec3::new(0.0, 1.0, 0.0),
            tangent: Vec3::new(1.0, 0.0, 0.0),
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MorphApplyStats {
    pub applied_targets: u32,
    pub skipped_targets: u32,
    pub vertices_touched: u64,
    pub non_finite_vertices: u32,
    /// How many vertices the re-orthonormalization pass visited. Equal
    /// to the span size on the default path; equal to the touched set
    /// on the touched-only path (or the span size again when that path
    /// falls back). Zero when `renormalize` is false.
    pub vertices_renormalized: u64,
    // Trailing opt-in reporting for MorphBufferState. Trailing fields
    // only; all remain zero when the opt-in is off. Values are modeled
    // access state, not RHI handles: 0 = none, 1 = SrvLike (CPU),
    // 2 = UavLike (GPU).
    pub buffer_access: u32,
    pub buffer_zero_fills: u32,
    pub buffer_gpu_clears: u32,
}

// The re-orthonormalization pass, shared by apply_morphs and
// apply_morphs_selected so the two call sites cannot drift apart.
//
// `touched` is empty on the default path (visit every vertex) and
// non-empty on the touched-only path (visit the vertices an applied
// target wrote). A non-finite position anywhere in the span forces the
// whole span: the position repair is a safety net, and skipping it
// would let a NaN survive.
fn renormalize_morph_vertices(
    vertices: &mut [MorphVertex],
    touched: &[u8],
    stats: &mut MorphApplyStats,
) -> u64 {
    let fallback_whole = vertices.iter().any(|v| !v.position.is_finite());
    let selective = !touched.is_empty() && !fallback_whole;
    let mut visited = 0u64;
    for (index, vertex) in vertices.iter_mut().enumerate() {
        if selective && touched[index] == 0 {
            continue;
        }
        if !vertex.position.is_finite() {
            vertex.position = Vec3::zero();
            stats.non_finite_vertices += 1;
        }
        let normal_length_squared = vertex.normal.length_squared();
        if normal_length_squared > 1.0e-12 {
            vertex.normal = vertex.normal * (1.0 / normal_length_squared.sqrt());
        } else {
            vertex.normal = Vec3::new(0.0, 1.0, 0.0);
        }
        // Re-orthogonalize the tangent against the normal and keep it unit length.
        vertex.tangent = vertex.tangent - vertex.normal * vertex.normal.dot(vertex.tangent);
        let tangent_length_squared = vertex.tangent.length_squared();
        if tangent_length_squared > 1.0e-12 {
            vertex.tangent = vertex.tangent * (1.0 / tangent_length_squared.sqrt());
        } else {
            vertex.tangent = Vec3::new(1.0, 0.0, 0.0);
        }
        visited += 1;
    }
    visited
}

/// Applies weighted deltas to `vertices` in place. Only targets active
/// at `lod` with a finite weight above [`K_MORPH_EPSILON`] contribute.
/// A non-finite intermediate vertex is rejected and counted instead of
/// propagating NaN. Normals and tangents are re-orthonormalized after
/// accumulation when `renormalize` is true.
///
/// Returns `(applied_ok, stats)`. The early-out mirrors the C++ lane:
/// with no targets, no vertices, or an out-of-range LOD the stats are
/// zeroed and the result is `targets.is_empty() || lod < K_MORPH_LOD_COUNT`.
pub fn apply_morphs(
    morphs: &MorphSet,
    weights: &[f32],
    vertices: &mut [MorphVertex],
    lod: u32,
    renormalize: bool,
    renormalize_touched_only: bool,
) -> (bool, MorphApplyStats) {
    let mut stats = MorphApplyStats::default();

    if morphs.targets.is_empty() || vertices.is_empty() || lod >= K_MORPH_LOD_COUNT {
        return (morphs.targets.is_empty() || lod < K_MORPH_LOD_COUNT, stats);
    }

    let vertex_limit = morphs.vertex_count.min(vertices.len());
    // The touched set, built only on the opt-in path so the default
    // path allocates nothing.
    let mut touched: Vec<u8> = Vec::new();
    if renormalize && renormalize_touched_only {
        touched = vec![0u8; vertices.len()];
    }
    for (target_index, target) in morphs.targets.iter().enumerate() {
        if !target.active_at_lod(lod) || target_index >= weights.len() {
            stats.skipped_targets += 1;
            continue;
        }
        let weight = weights[target_index];
        if !weight.is_finite() || weight.abs() <= K_MORPH_EPSILON {
            stats.skipped_targets += 1;
            continue;
        }

        let remaining = if vertex_limit > target.vertex_offset as usize {
            vertex_limit - target.vertex_offset as usize
        } else {
            0
        };
        let count = target.deltas.len().min(remaining);
        if count == 0 {
            stats.skipped_targets += 1;
            continue;
        }

        let mut target_applied = false;
        for index in 0..count {
            let delta = &target.deltas[index];
            if !morph_delta_finite(delta) {
                continue; // validation rejects this; stay safe if it slips through
            }
            let at = target.vertex_offset as usize + index;
            let vertex = &mut vertices[at];
            let position = vertex.position + delta.position * weight;
            let normal = vertex.normal + delta.normal * weight;
            let tangent = vertex.tangent + delta.tangent * weight;
            if !position.is_finite() || !normal.is_finite() || !tangent.is_finite() {
                // `vertex` borrow above is still live; count via stats
                // after releasing it.
                drop(vertex);
                stats.non_finite_vertices += 1;
                continue;
            }
            vertex.position = position;
            vertex.normal = normal;
            vertex.tangent = tangent;
            stats.vertices_touched += 1;
            if !touched.is_empty() {
                touched[at] = 1;
            }
            target_applied = true;
        }
        if target_applied {
            stats.applied_targets += 1;
        }
    }

    if renormalize {
        stats.vertices_renormalized = renormalize_morph_vertices(vertices, &touched, &mut stats);
    }
    (true, stats)
}

/// CPU mirror of the GPU skinning path. The caller supplies the same
/// per-vertex joint indices and weights that the renderer's vertex
/// buffer holds. Used by tests to prove morphs are evaluated in the
/// space the palette expects (model space, before global * inverse_bind).
pub fn skin_morph_vertices(
    local: &[MorphVertex],
    joints: &[Vec4],
    weights: &[Vec4],
    palette: &[Mat4],
    out: &mut [MorphVertex],
) {
    let count = local
        .len()
        .min(joints.len())
        .min(weights.len())
        .min(out.len());
    for index in 0..count {
        let joint = joints[index];
        let weight = weights[index];
        // Accumulate S = sum(w_i * palette[j_i]); a zero sum keeps identity.
        let mut skin = Mat4::zero();
        let mut weight_sum = 0.0f32;
        let components = [weight.x, weight.y, weight.z, weight.w];
        let indices = [joint.x, joint.y, joint.z, joint.w];
        for component in 0..4 {
            let component_weight = components[component];
            if !component_weight.is_finite() || component_weight <= 0.0 {
                continue;
            }
            let bone = indices[component].round() as i32;
            if bone < 0 || (bone as usize) >= palette.len() {
                continue;
            }
            let matrix = &palette[bone as usize];
            for element in 0..16 {
                skin.m[element] += matrix.m[element] * component_weight;
            }
            weight_sum += component_weight;
        }
        if weight_sum <= 0.0 {
            skin = Mat4::identity();
        }

        out[index] = MorphVertex {
            position: skin.transform_point(local[index].position),
            normal: skin
                .transform_direction(local[index].normal)
                .normalized(),
            tangent: skin
                .transform_direction(local[index].tangent)
                .normalized(),
        };
    }
}

// ---------------------------------------------------------------------------
// Sparse weight sets
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MorphWeightKey {
    pub target: u32,
    pub weight: f32,
}

/// A named, sparse list of (target, weight) pairs. Presets, expression
/// layers, and per-frame gameplay layers all use the same type.
#[derive(Clone, Debug, Default)]
pub struct MorphWeightSet {
    pub name: String,
    pub keys: Vec<MorphWeightKey>,
}
impl MorphWeightSet {
    pub fn empty(&self) -> bool {
        self.keys.is_empty()
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MorphWeightSetStats {
    pub applied_keys: u32,
    pub dropped_keys: u32,
}

/// Applies one sparse set into a dense weight array. Keys are processed
/// in stored order, which makes duplicate keys deterministic (last
/// write wins for Override, adds for Additive). Non-finite keys are
/// dropped and the result is clamped to `[min_weight, max_weight]`.
/// Target indices outside `weights` are ignored and counted.
pub fn apply_morph_weight_set(
    set: &MorphWeightSet,
    weights: &mut [f32],
    mode: MorphCombine,
    min_weight: f32,
    max_weight: f32,
) -> MorphWeightSetStats {
    let mut stats = MorphWeightSetStats::default();
    for key in &set.keys {
        if (key.target as usize) >= weights.len() || !key.weight.is_finite() {
            stats.dropped_keys += 1;
            continue;
        }
        let destination = &mut weights[key.target as usize];
        let base_value = clamped(*destination, min_weight, max_weight);
        let value = match mode {
            MorphCombine::Additive => base_value + key.weight,
            MorphCombine::Override => key.weight,
        };
        *destination = clamped(value, min_weight, max_weight);
        stats.applied_keys += 1;
    }
    stats
}

/// Rejects duplicate target indices and target indices outside
/// `target_count`.
pub fn validate_morph_weight_set(set: &MorphWeightSet, target_count: usize) -> Result<(), String> {
    if set.name.is_empty() {
        return Err("morph weight set has an empty name".to_string());
    }
    let mut seen: HashSet<u32> = HashSet::with_capacity(set.keys.len());
    for key in &set.keys {
        if (key.target as usize) >= target_count {
            return Err(format!(
                "morph weight set '{}' names an out-of-range target",
                set.name
            ));
        }
        if !seen.insert(key.target) {
            return Err(format!(
                "morph weight set '{}' names a target twice",
                set.name
            ));
        }
        if !key.weight.is_finite() {
            return Err(format!(
                "morph weight set '{}' contains a non-finite weight",
                set.name
            ));
        }
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// Corrective / in-between shapes
// ---------------------------------------------------------------------------
//
// Correctives are driven by one or two source weights and write an
// additive delta into one output target weight. Evaluation is
// declaration-order deterministic and reads only the sanitized base
// weights, never the partially updated output, so reordering
// independent correctives cannot change a result.

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MorphCorrectiveMode {
    /// Activation from driver A only. The classic thresholded corrective.
    Single,
    /// Product of the A and B activations.
    Pair,
    /// Bell curve across driver A, peaking at weight 0.5.
    Between,
}

#[derive(Clone, Debug, PartialEq)]
pub struct MorphCorrective {
    pub name: String,
    pub output_target: u32,
    pub driver_a: u32,
    pub driver_b: u32,
    pub mode: MorphCorrectiveMode,
    /// Activation band for driver A: smoothstep from
    /// `threshold_a - band_a*0.5` to `threshold_a + band_a*0.5`.
    /// band_a <= 0 is a hard step at threshold_a.
    pub threshold_a: f32,
    pub band_a: f32,
    pub threshold_b: f32,
    pub band_b: f32,
    /// Output scale before the final clamp. Negative values clamp to zero.
    pub scale: f32,
    pub lod_mask: u8,
}
impl Default for MorphCorrective {
    fn default() -> Self {
        Self {
            name: String::new(),
            output_target: 0,
            driver_a: 0,
            driver_b: 0,
            mode: MorphCorrectiveMode::Single,
            threshold_a: 0.5,
            band_a: 0.2,
            threshold_b: 0.5,
            band_b: 0.2,
            scale: 1.0,
            lod_mask: 0xFF,
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct MorphCorrectiveSet {
    pub name: String,
    pub correctives: Vec<MorphCorrective>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MorphCorrectiveStats {
    pub evaluated: u32,
    pub activated: u32,
    pub lod_skipped: u32,
    pub clamped: u32,
}

fn corrective_step(weight: f32, threshold: f32, band: f32) -> f32 {
    if band <= 1.0e-6 {
        return if weight >= threshold { 1.0 } else { 0.0 };
    }
    let lower = threshold - band * 0.5;
    let t = ((weight - lower) / band).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Copies `base_weights` into `out_weights` (sanitized and clamped),
/// then adds every active corrective. Driver reads always come from a
/// sanitized snapshot of the base, never from the partially updated
/// output.
pub fn evaluate_morph_correctives(
    morphs: &MorphSet,
    correctives: &MorphCorrectiveSet,
    base_weights: &[f32],
    out_weights: &mut [f32],
    lod: u32,
    max_weight: f32,
) -> MorphCorrectiveStats {
    let mut stats = MorphCorrectiveStats::default();
    let safe_max = max_weight.max(0.0);
    let count = base_weights.len().min(out_weights.len());

    // Snapshot the sanitized base first so a corrective that writes a
    // target cannot feed a later corrective.
    let drivers: Vec<f32> = (0..count)
        .map(|index| clamped(base_weights[index], 0.0, safe_max))
        .collect();

    for (index, slot) in out_weights.iter_mut().enumerate() {
        *slot = if index < count { drivers[index] } else { 0.0 };
    }

    for corrective in &correctives.correctives {
        stats.evaluated += 1;
        let lod_bit = if lod < K_MORPH_LOD_COUNT {
            1u8 << lod
        } else {
            0
        };
        if morphs.targets.is_empty()
            || (corrective.output_target as usize) >= out_weights.len()
            || (corrective.output_target as usize) >= morphs.targets.len()
            || !morphs.targets[corrective.output_target as usize].active_at_lod(lod)
            || (corrective.lod_mask & lod_bit) == 0
        {
            stats.lod_skipped += 1;
            continue;
        }
        let driver_a = if (corrective.driver_a as usize) < count {
            drivers[corrective.driver_a as usize]
        } else {
            0.0
        };
        let driver_b = if (corrective.driver_b as usize) < count {
            drivers[corrective.driver_b as usize]
        } else {
            0.0
        };

        let mut activation = corrective_step(driver_a, corrective.threshold_a, corrective.band_a);
        match corrective.mode {
            MorphCorrectiveMode::Single => {}
            MorphCorrectiveMode::Pair => {
                activation *= corrective_step(driver_b, corrective.threshold_b, corrective.band_b);
            }
            MorphCorrectiveMode::Between => {
                // Bell across the A range: zero at both ends, one at the midpoint.
                let t = driver_a.clamp(0.0, 1.0);
                activation = 4.0 * t * (1.0 - t);
            }
        }

        let scale = if corrective.scale.is_finite() {
            corrective.scale.max(0.0)
        } else {
            0.0
        };
        let delta = activation * scale;
        if !(delta > K_MORPH_EPSILON) {
            continue;
        }
        let before = out_weights[corrective.output_target as usize];
        let after = clamped(before + delta, 0.0, safe_max);
        if after != before + delta {
            stats.clamped += 1;
        }
        out_weights[corrective.output_target as usize] = after;
        stats.activated += 1;
    }
    stats
}

/// Rejects empty names, out-of-range targets, duplicate corrective
/// names, and non-finite parameters.
pub fn validate_morph_corrective_set(
    morphs: &MorphSet,
    correctives: &MorphCorrectiveSet,
) -> Result<(), String> {
    if correctives.name.is_empty() {
        return Err("corrective set has an empty name".to_string());
    }
    let mut names: HashSet<String> = HashSet::new();
    for corrective in &correctives.correctives {
        if corrective.name.is_empty() {
            return Err("corrective has an empty name".to_string());
        }
        if !names.insert(corrective.name.clone()) {
            return Err(format!("duplicate corrective name '{}'", corrective.name));
        }
        if (corrective.output_target as usize) >= morphs.targets.len()
            || (corrective.driver_a as usize) >= morphs.targets.len()
            || (corrective.mode == MorphCorrectiveMode::Pair
                && (corrective.driver_b as usize) >= morphs.targets.len())
        {
            return Err(format!(
                "corrective '{}' names an out-of-range target",
                corrective.name
            ));
        }
        if !corrective.threshold_a.is_finite()
            || !corrective.band_a.is_finite()
            || !corrective.threshold_b.is_finite()
            || !corrective.band_b.is_finite()
            || !corrective.scale.is_finite()
        {
            return Err(format!(
                "corrective '{}' contains a non-finite parameter",
                corrective.name
            ));
        }
        if corrective.lod_mask == 0 {
            return Err(format!(
                "corrective '{}' is active at no LOD",
                corrective.name
            ));
        }
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// Bounded active-target selection
// ---------------------------------------------------------------------------
//
// Every frame the renderer needs a deterministic cap on morph work.
// Selection ranks candidates by descending |weight|, then ascending
// target index for ties. The selected indices are stored in ascending
// order so accumulation order is stable and matches a full apply for
// the selected subset.

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MorphActiveBudget {
    pub max_active_targets: u32,
    /// Hard cap on (position + normal + tangent) delta applications.
    pub max_delta_ops: u64,
}
impl Default for MorphActiveBudget {
    fn default() -> Self {
        Self {
            max_active_targets: 32,
            max_delta_ops: 2_000_000,
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct MorphActiveSet {
    pub targets: Vec<u32>,
    pub weights: Vec<f32>,
    pub dropped_targets: u32,
    pub delta_ops: u64,
}
impl MorphActiveSet {
    pub fn empty(&self) -> bool {
        self.targets.is_empty()
    }
}

pub fn select_active_morphs(
    morphs: &MorphSet,
    weights: &[f32],
    lod: u32,
    budget: &MorphActiveBudget,
) -> MorphActiveSet {
    let mut out = MorphActiveSet::default();
    if lod >= K_MORPH_LOD_COUNT {
        return out;
    }

    struct Candidate {
        target: u32,
        weight: f32,
        ops: u64,
    }
    let mut candidates: Vec<Candidate> = Vec::with_capacity(morphs.targets.len());
    for (index, target) in morphs.targets.iter().enumerate() {
        if !target.active_at_lod(lod) || index >= weights.len() {
            continue;
        }
        let weight = weights[index];
        if !weight.is_finite() || weight.abs() <= K_MORPH_EPSILON {
            continue;
        }
        candidates.push(Candidate {
            target: index as u32,
            weight,
            ops: target.deltas.len() as u64 * 3,
        });
    }

    candidates.sort_by(|a, b| {
        b.weight
            .abs()
            .partial_cmp(&a.weight.abs())
            .unwrap_or(std::cmp::Ordering::Equal)
            .then_with(|| a.target.cmp(&b.target))
    });

    let limit = budget.max_active_targets.min(K_MORPH_MAX_TARGETS as u32);
    for candidate in &candidates {
        let over_count = (out.targets.len() as u32) >= limit;
        let over_ops = candidate.ops > budget.max_delta_ops
            || out.delta_ops > budget.max_delta_ops.saturating_sub(candidate.ops);
        if over_count || over_ops {
            out.dropped_targets += 1;
            continue;
        }
        out.targets.push(candidate.target);
        out.weights.push(candidate.weight);
        out.delta_ops += candidate.ops;
    }

    // Restore ascending target order so accumulation is independent of
    // the ranking pass and matches a full apply for the selected subset.
    let mut order: Vec<usize> = (0..out.targets.len()).collect();
    order.sort_by_key(|&index| out.targets[index]);
    let targets: Vec<u32> = order.iter().map(|&index| out.targets[index]).collect();
    let weights: Vec<f32> = order.iter().map(|&index| out.weights[index]).collect();
    out.targets = targets;
    out.weights = weights;
    out
}

/// Applies a previously selected set. Vertices are touched in ascending
/// target order. Non-finite deltas are skipped exactly like
/// [`apply_morphs`].
///
/// When `buffer_state` is present, the opt-in first-update guard runs
/// first: with targets it lets the normal apply proceed (flipping the
/// lifecycle flags afterwards); on a no-target frame it may fully
/// handle the frame (zero-fill on CPU, modeled clear on GPU), in which
/// case the ordinary pass is skipped so the written state survives
/// verbatim.
pub fn apply_morphs_selected(
    morphs: &MorphSet,
    active: &MorphActiveSet,
    vertices: &mut [MorphVertex],
    renormalize: bool,
    renormalize_touched_only: bool,
    buffer_state: Option<&mut MorphBufferState>,
) -> (bool, MorphApplyStats) {
    let mut stats = MorphApplyStats::default();
    if vertices.is_empty() || active.targets.len() != active.weights.len() {
        return (false, stats);
    }

    let mut buffer_state = buffer_state;
    if let Some(state) = buffer_state.as_deref_mut() {
        if state.guard_update(active, vertices, &mut stats) {
            return (true, stats);
        }
    }

    let vertex_limit = morphs.vertex_count.min(vertices.len());
    let mut touched: Vec<u8> = Vec::new();
    if renormalize && renormalize_touched_only {
        touched = vec![0u8; vertices.len()];
    }
    for entry in 0..active.targets.len() {
        let target_index = active.targets[entry];
        if (target_index as usize) >= morphs.targets.len() {
            stats.skipped_targets += 1;
            continue;
        }
        let target = &morphs.targets[target_index as usize];
        let weight = active.weights[entry];
        if !weight.is_finite() || weight.abs() <= K_MORPH_EPSILON {
            stats.skipped_targets += 1;
            continue;
        }
        let remaining = if vertex_limit > target.vertex_offset as usize {
            vertex_limit - target.vertex_offset as usize
        } else {
            0
        };
        let count = target.deltas.len().min(remaining);
        if count == 0 {
            stats.skipped_targets += 1;
            continue;
        }
        let mut target_applied = false;
        for index in 0..count {
            let delta = &target.deltas[index];
            if !morph_delta_finite(delta) {
                continue;
            }
            let at = target.vertex_offset as usize + index;
            let vertex = &mut vertices[at];
            let position = vertex.position + delta.position * weight;
            let normal = vertex.normal + delta.normal * weight;
            let tangent = vertex.tangent + delta.tangent * weight;
            if !position.is_finite() || !normal.is_finite() || !tangent.is_finite() {
                drop(vertex);
                stats.non_finite_vertices += 1;
                continue;
            }
            vertex.position = position;
            vertex.normal = normal;
            vertex.tangent = tangent;
            stats.vertices_touched += 1;
            if !touched.is_empty() {
                touched[at] = 1;
            }
            target_applied = true;
        }
        if target_applied {
            stats.applied_targets += 1;
        }
    }

    if renormalize {
        stats.vertices_renormalized =
            renormalize_morph_vertices(vertices, &touched, &mut stats);
    }

    // A target-carrying update flips the lifecycle flags on the first frame.
    if let Some(state) = buffer_state.as_deref_mut() {
        state.finish_update(&mut stats);
    }
    (true, stats)
}

/// Convenience LOD mask helper: keeps `[first_lod, last_lod]` inclusive.
pub fn set_morph_lod_range(target: &mut MorphTarget, first_lod: u32, last_lod: u32) {
    let begin = first_lod.min(K_MORPH_LOD_COUNT - 1);
    let end = last_lod.min(K_MORPH_LOD_COUNT - 1);
    let mut mask = 0u8;
    for lod in begin..=end {
        mask |= 1u8 << lod;
    }
    target.lod_mask = mask;
}

// ---------------------------------------------------------------------------
// Morph-affected material fallback state machine
// ---------------------------------------------------------------------------
//
// A material whose submesh is reached by a morph must declare morph
// usage; a material that does not is drawn with a configured default
// material instead. A material is checked at most once: once checked
// it is cached, so a steady frame with active morphs does no re-check
// work, and a frame with no active morphs does no work at all.

/// Vertex range of one submesh, used only for morph-reach queries.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MorphSubmeshRange {
    pub vertex_offset: u32,
    pub vertex_count: u32,
}

/// True when `target`'s delta vertex range overlaps `submesh`'s vertex
/// range. Empty ranges never overlap.
pub fn morph_reaches_submesh(target: &MorphTarget, submesh: &MorphSubmeshRange) -> bool {
    if target.deltas.is_empty() || submesh.vertex_count == 0 {
        return false;
    }
    // Half-open ranges; u64 keeps a sum near u32::MAX from wrapping.
    let morph_begin = u64::from(target.vertex_offset);
    let morph_end = morph_begin + target.deltas.len() as u64;
    let submesh_begin = u64::from(submesh.vertex_offset);
    let submesh_end = submesh_begin + u64::from(submesh.vertex_count);
    morph_begin < submesh_end && submesh_begin < morph_end
}

/// One submesh as seen by the fallback state machine. `material` is the
/// authored material name; `material_slot` models the section ->
/// material slot indirection so a remapped section is resolved against
/// the material it actually draws.
#[derive(Clone, Debug, PartialEq)]
pub struct MorphMaterialSection {
    pub range: MorphSubmeshRange,
    pub material: String,
    pub material_slot: u32,
}

#[derive(Clone, Debug, Default)]
pub struct MorphMaterialFallbackConfig {
    /// Substituted for a material that lacks morph usage.
    pub default_material: String,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MorphMaterialFallbackStats {
    /// Sections queued by the last begin_update.
    pub pending_sections: u32,
    /// Probe invocations.
    pub checked_materials: u32,
    /// Substitutions to the default material.
    pub fallback_materials: u32,
}

#[derive(Clone, Debug)]
struct PendingSection {
    #[allow(dead_code)]
    section_index: u32,
    #[allow(dead_code)]
    material_slot: u32,
    /// Authored material name (dedup key).
    material: String,
}

/// The morph-affected material fallback state machine. The usage probe
/// is an optional closure returning true when a material declares morph
/// usage; it is called at most once per material and the decision is
/// cached for the lifetime of the current mesh configuration.
pub struct MorphMaterialFallback {
    sections: Vec<MorphMaterialSection>,
    pending: Vec<PendingSection>,
    /// Persistent across frames: a decided material is never probed
    /// again. Keys are authored material names, values the effective
    /// (possibly default) name.
    resolved: HashMap<String, String>,
    config: MorphMaterialFallbackConfig,
    probe: Option<Box<dyn FnMut(&str) -> bool>>,
    stats: MorphMaterialFallbackStats,
}
impl Default for MorphMaterialFallback {
    fn default() -> Self {
        Self {
            sections: Vec::new(),
            pending: Vec::new(),
            resolved: HashMap::new(),
            config: MorphMaterialFallbackConfig::default(),
            probe: None,
            stats: MorphMaterialFallbackStats::default(),
        }
    }
}

impl MorphMaterialFallback {
    pub fn configure(
        &mut self,
        config: MorphMaterialFallbackConfig,
        probe: Option<Box<dyn FnMut(&str) -> bool>>,
    ) {
        self.config = config;
        self.probe = probe;
        self.clear();
    }

    /// Forgets sections, pending and decided materials. Use when
    /// switching mesh.
    pub fn clear(&mut self) {
        self.sections.clear();
        self.pending.clear();
        self.resolved.clear();
        self.stats = MorphMaterialFallbackStats::default();
    }

    /// Prepares the pending set for this frame: every section reached
    /// by an active morph whose material has not already been checked.
    /// With no active targets this is a no-op with an empty pending set.
    pub fn begin_update(
        &mut self,
        active_targets: &[u32],
        morphs: &MorphSet,
        sections: &[MorphMaterialSection],
    ) {
        self.pending.clear();
        self.stats.pending_sections = 0;
        // No active morphs -> no work, no probe, no pending materials.
        if active_targets.is_empty() {
            return;
        }

        self.sections = sections.to_vec();
        for section_index in 0..self.sections.len() {
            let (material, range, material_slot) = {
                let section = &self.sections[section_index];
                (
                    section.material.clone(),
                    section.range,
                    section.material_slot,
                )
            };
            // A material decided in a previous frame is never re-checked.
            if self.resolved.contains_key(&material) {
                continue;
            }
            let reached = active_targets.iter().any(|&target_index| {
                (target_index as usize) < morphs.targets.len()
                    && morph_reaches_submesh(&morphs.targets[target_index as usize], &range)
            });
            if !reached {
                continue;
            }
            // A material may back several sections/draws; check it once.
            if self.pending.iter().any(|entry| entry.material == material) {
                continue;
            }
            self.pending.push(PendingSection {
                section_index: section_index as u32,
                material_slot,
                material,
            });
        }
        self.stats.pending_sections = self.pending.len() as u32;
        // When every reached material was already decided, pending stays
        // empty and update()/resolve() return immediately on later frames.
    }

    /// Checks every pending material. Returns immediately when nothing
    /// is pending, so later frames / repeat calls do no work.
    pub fn update(&mut self) {
        while let Some(front) = self.pending.first() {
            let material = front.material.clone();
            let _ = self.resolve(&material);
        }
    }

    /// First touch of a pending material checks its morph-usage flag
    /// and substitutes the default when absent; the decision is cached.
    /// Non-pending and already-decided materials return their effective
    /// name without a probe.
    pub fn resolve(&mut self, material: &str) -> String {
        if let Some(cached) = self.resolved.get(material) {
            return cached.clone();
        }
        if let Some(at) = self.pending.iter().position(|entry| entry.material == material) {
            let mut effective = material.to_string();
            let lacks_usage = self
                .probe
                .as_mut()
                .map(|probe| !probe(material))
                .unwrap_or(false);
            if lacks_usage {
                effective = self.config.default_material.clone();
                self.stats.fallback_materials += 1;
            }
            self.stats.checked_materials += 1;
            let key = self.pending.remove(at).material;
            self.resolved.insert(key, effective.clone());
            return effective;
        }
        material.to_string()
    }

    /// Convenience: resolves the authored material of one tracked
    /// section. Empty string when the index is out of range.
    pub fn resolve_section(&mut self, section_index: u32) -> String {
        match self.sections.get(section_index as usize) {
            Some(section) => {
                let material = section.material.clone();
                self.resolve(&material)
            }
            None => String::new(),
        }
    }

    pub fn complete(&self) -> bool {
        self.pending.is_empty()
    }
    pub fn stats(&self) -> &MorphMaterialFallbackStats {
        &self.stats
    }
}

// ---------------------------------------------------------------------------
// CPU morph-buffer first-update guard (opt-in, default OFF)
// ---------------------------------------------------------------------------
//
// The CPU morph path consumes the accumulated morph buffer through a
// shader-resource-style read every frame. A deformer therefore reads a
// buffer that nobody has authored on the very first frame of a mesh;
// when no morph target is active that buffer must be explicitly zeroed
// once. The GPU path takes a modeled clear instead. On later no-target
// frames the live buffer is left alone.
//
// This models that lifecycle only: CPU mode -> SrvLike access (no UAV
// is ever modeled), GPU mode -> UavLike access as a stat/flag; no RHI
// object is created and no GPU command is issued. With no
// MorphBufferState passed to apply, evaluation is the plain path.

/// Which modeled morph path owns the output buffer this frame.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum MorphBufferMode {
    /// CPU-blended morphs: buffer is read back through an SRV-like view.
    #[default]
    Cpu,
    /// GPU-blended morphs: UAV-like access, modeled as a stat/flag only.
    Gpu,
}

/// Modeled access state for the buffer. Telemetry, not an RHI handle.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u32)]
pub enum MorphBufferAccess {
    #[default]
    None = 0,
    /// CPU path: read-only resource view; no UAV is created.
    SrvLike,
    /// GPU path: unordered access view; stat only, no real RHI object.
    UavLike,
}

/// Frame-entry settings. The state owns a mutable copy plus a snapshot
/// taken by `begin_frame()`; mutating the source after frame entry does
/// not change the current solve.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MorphBufferSettings {
    pub mode: MorphBufferMode,
    pub force_update: bool,
    /// Minimum |weight| that counts as an authored target for this guard.
    pub weight_threshold: f32,
}
impl Default for MorphBufferSettings {
    fn default() -> Self {
        Self {
            mode: MorphBufferMode::Cpu,
            force_update: false,
            weight_threshold: K_MORPH_EPSILON,
        }
    }
}

/// Additive counters. These never affect evaluation; they exist so
/// tests and telemetry can observe which modeled path ran.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MorphBufferStats {
    /// Guard consulted on an apply call.
    pub guard_frames: u32,
    /// CPU explicit-zero writes performed.
    pub initial_zero_fills: u32,
    /// Modeled GPU clear paths taken.
    pub initial_gpu_clears: u32,
    /// No-target frames that left the buffer untouched.
    pub steady_frames_preserved: u32,
    /// First real update that carried active targets.
    pub first_updates_with_targets: u32,
    /// begin_frame() calls.
    pub settings_snapshots: u32,
    /// Guard frames with no captured snapshot.
    pub live_settings_frames: u32,
    /// clear()/mesh-switch re-arms.
    pub rearm_count: u32,
    /// Frames recorded as SrvLike.
    pub srv_access_frames: u32,
    /// Frames recorded as UavLike.
    pub uav_access_frames: u32,
}

/// The CPU morph-buffer first-update guard state. With no instance
/// passed to the apply path the v1 behavior is byte-for-byte unchanged.
#[derive(Clone, Debug)]
pub struct MorphBufferState {
    settings: MorphBufferSettings,
    snapshot: MorphBufferSettings,
    snapshot_valid: bool,
    needs_initial_clear: bool,
    has_been_updated: bool,
    access: MorphBufferAccess,
    stats: MorphBufferStats,
}
impl Default for MorphBufferState {
    fn default() -> Self {
        Self {
            settings: MorphBufferSettings::default(),
            snapshot: MorphBufferSettings::default(),
            snapshot_valid: false,
            needs_initial_clear: true,
            has_been_updated: false,
            access: MorphBufferAccess::None,
            stats: MorphBufferStats::default(),
        }
    }
}

impl MorphBufferState {
    /// Re-arm after a clear or a mesh switch. The next first update
    /// zero-fills (CPU) or models a clear (GPU) again. Settings are
    /// kept, but the snapshot is invalidated so the next frame
    /// re-captures the current source values.
    pub fn clear(&mut self) {
        self.needs_initial_clear = true;
        self.has_been_updated = false;
        self.access = MorphBufferAccess::None;
        self.snapshot_valid = false;
        self.stats.rearm_count += 1;
    }

    /// Alias used by mesh-switch call sites.
    pub fn on_mesh_switch(&mut self) {
        self.clear();
    }

    /// Full reset including the settings source.
    pub fn reset(&mut self) {
        self.settings = MorphBufferSettings::default();
        self.snapshot = MorphBufferSettings::default();
        self.snapshot_valid = false;
        self.needs_initial_clear = true;
        self.has_been_updated = false;
        self.access = MorphBufferAccess::None;
        self.stats = MorphBufferStats::default();
    }

    pub fn reset_stats(&mut self) {
        self.stats = MorphBufferStats::default();
    }

    /// The mutable source. Callers may change it at any time; only
    /// values captured by `begin_frame` affect the current solve.
    pub fn settings(&self) -> &MorphBufferSettings {
        &self.settings
    }
    pub fn settings_mut(&mut self) -> &mut MorphBufferSettings {
        &mut self.settings
    }

    /// Capture once at frame entry.
    pub fn begin_frame(&mut self) {
        self.snapshot = self.settings;
        self.snapshot_valid = true;
        self.record_access(self.snapshot.mode);
        self.stats.settings_snapshots += 1;
    }

    pub fn begin_frame_from(&mut self, source: MorphBufferSettings) {
        self.settings = source;
        self.begin_frame();
    }

    pub fn snapshot_valid(&self) -> bool {
        self.snapshot_valid
    }
    pub fn snapshot(&self) -> &MorphBufferSettings {
        &self.snapshot
    }

    /// Snapshot when captured; otherwise fall back to live settings.
    pub fn current_settings(&self) -> &MorphBufferSettings {
        if self.snapshot_valid {
            &self.snapshot
        } else {
            &self.settings
        }
    }

    pub fn needs_initial_clear(&self) -> bool {
        self.needs_initial_clear
    }
    pub fn has_been_updated(&self) -> bool {
        self.has_been_updated
    }
    pub fn access(&self) -> MorphBufferAccess {
        self.access
    }
    pub fn stats(&self) -> &MorphBufferStats {
        &self.stats
    }

    /// Consumes the already-selected active set. Returns true when the
    /// guard fully handled the frame (the ordinary selected
    /// apply/renormalize pass must be skipped), false when the caller
    /// should run the normal apply.
    pub fn guard_update(
        &mut self,
        active: &MorphActiveSet,
        vertices: &mut [MorphVertex],
        stats: &mut MorphApplyStats,
    ) -> bool {
        let settings = *self.current_settings();
        if !self.snapshot_valid {
            self.stats.live_settings_frames += 1;
        }
        self.stats.guard_frames += 1;

        let has_authored_target = active
            .weights
            .iter()
            .any(|&weight| weight.is_finite() && weight.abs() > settings.weight_threshold);
        if has_authored_target {
            return false; // normal apply writes the deltas; finish_update() flips flags.
        }

        self.record_access(settings.mode);
        stats.buffer_access = self.access as u32;

        // v1 semantics: once updated, a no-target frame leaves the live
        // buffer alone. force_update re-arms the initial clear for
        // this frame only.
        if !self.needs_initial_clear && !settings.force_update {
            self.stats.steady_frames_preserved += 1;
            return true;
        }

        match settings.mode {
            MorphBufferMode::Cpu => {
                // Explicit zero deltas, because the deformer reads the
                // buffer every frame even when nothing is authored.
                // Renormalization is skipped by the caller so these
                // zeros survive verbatim.
                for vertex in vertices.iter_mut() {
                    *vertex = MorphVertex {
                        position: Vec3::zero(),
                        normal: Vec3::zero(),
                        tangent: Vec3::zero(),
                    };
                }
                self.stats.initial_zero_fills += 1;
                stats.buffer_zero_fills = 1;
            }
            MorphBufferMode::Gpu => {
                // Modeled GPU clear: no CPU zero-write and no RHI call.
                // The buffer is intentionally left untouched on the CPU side.
                self.stats.initial_gpu_clears += 1;
                stats.buffer_gpu_clears = 1;
            }
        }

        self.needs_initial_clear = false;
        self.has_been_updated = true;
        true
    }

    /// Called after a normal (target-carrying) apply flips the
    /// lifecycle flags on the first update. No effect on later frames.
    pub fn finish_update(&mut self, stats: &mut MorphApplyStats) {
        let settings = *self.current_settings();
        self.record_access(settings.mode);
        stats.buffer_access = self.access as u32;
        if self.needs_initial_clear || !self.has_been_updated {
            self.needs_initial_clear = false;
            self.has_been_updated = true;
            self.stats.first_updates_with_targets += 1;
        }
    }

    fn record_access(&mut self, mode: MorphBufferMode) {
        self.access = match mode {
            MorphBufferMode::Cpu => MorphBufferAccess::SrvLike,
            MorphBufferMode::Gpu => MorphBufferAccess::UavLike,
        };
        match self.access {
            MorphBufferAccess::SrvLike => self.stats.srv_access_frames += 1,
            MorphBufferAccess::UavLike => self.stats.uav_access_frames += 1,
            MorphBufferAccess::None => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn delta(px: f32) -> MorphDelta {
        MorphDelta {
            position: Vec3::new(px, 0.0, 0.0),
            normal: Vec3::zero(),
            tangent: Vec3::zero(),
        }
    }

    fn two_target_set() -> MorphSet {
        let mut set = MorphSet {
            vertex_count: 4,
            targets: vec![
                MorphTarget {
                    name: "jaw_open".to_string(),
                    name_hash: hash_name("jaw_open"),
                    vertex_offset: 0,
                    deltas: vec![delta(1.0), delta(2.0)],
                    lod_mask: 0xFF,
                },
                MorphTarget {
                    name: "brow_up".to_string(),
                    name_hash: hash_name("brow_up"),
                    vertex_offset: 2,
                    deltas: vec![delta(0.5)],
                    lod_mask: 0x01,
                },
            ],
        };
        set.targets[0].deltas[0].normal = Vec3::new(0.0, 1.0, 0.0);
        set
    }

    #[test]
    fn validate_and_find() {
        let set = two_target_set();
        assert!(validate_morph_set(&set).is_ok());
        assert_eq!(set.find_name("jaw_open"), 0);
        assert_eq!(set.find_name("nope"), -1);
        assert_eq!(set.active_count(0), 2);
        assert_eq!(set.active_count(1), 1);

        let mut bad = two_target_set();
        bad.targets[1].name_hash = 12345;
        assert!(validate_morph_set(&bad).is_err());
    }

    #[test]
    fn apply_morphs_moves_vertices_and_counts() {
        let set = two_target_set();
        let mut vertices = vec![MorphVertex::default(); 4];
        let (ok, stats) = apply_morphs(&set, &[1.0, 2.0], &mut vertices, 0, false, false);
        assert!(ok);
        assert_eq!(stats.applied_targets, 2);
        assert_eq!(vertices[0].position.x, 1.0);
        assert_eq!(vertices[1].position.x, 2.0);
        assert_eq!(vertices[2].position.x, 1.0);

        // LOD 1 drops the second target.
        let mut vertices = vec![MorphVertex::default(); 4];
        let (_, stats) = apply_morphs(&set, &[1.0, 2.0], &mut vertices, 1, false, false);
        assert_eq!(stats.applied_targets, 1);
        assert_eq!(stats.skipped_targets, 1);
    }

    #[test]
    fn combine_and_clamp_weights() {
        let mut out = vec![0.0f32; 3];
        combine_morph_weights(
            &[0.5, f32::NAN],
            &[0.4, 0.3, 9.0],
            MorphCombine::Additive,
            &mut out,
            0.0,
            1.0,
        );
        assert!((out[0] - 0.9).abs() < 1e-6);
        assert!((out[1] - 0.3).abs() < 1e-6);
        assert_eq!(out[2], 1.0);

        combine_morph_weights(
            &[0.5, 0.5],
            &[0.9],
            MorphCombine::Override,
            &mut out,
            0.0,
            1.0,
        );
        assert!((out[0] - 0.9).abs() < 1e-6);
        assert!((out[1] - 0.5).abs() < 1e-6);
    }

    #[test]
    fn sparse_weight_sets_apply_in_order() {
        let mut weights = vec![0.0f32; 2];
        let set = MorphWeightSet {
            name: "layer".to_string(),
            keys: vec![
                MorphWeightKey { target: 0, weight: 0.5 },
                MorphWeightKey { target: 0, weight: 0.25 },
                MorphWeightKey { target: 9, weight: 1.0 },
            ],
        };
        let stats = apply_morph_weight_set(&set, &mut weights, MorphCombine::Additive, 0.0, 1.0);
        assert_eq!(stats.applied_keys, 2);
        assert_eq!(stats.dropped_keys, 1);
        assert!((weights[0] - 0.75).abs() < 1e-6);
        assert!(validate_morph_weight_set(&set, 2).is_err()); // target 9 out of range
    }

    #[test]
    fn correctives_read_snapshot_not_output() {
        let set = two_target_set();
        let correctives = MorphCorrectiveSet {
            name: "fixes".to_string(),
            correctives: vec![MorphCorrective {
                name: "jaw_fix".to_string(),
                output_target: 1,
                driver_a: 0,
                driver_b: 0,
                mode: MorphCorrectiveMode::Single,
                threshold_a: 0.5,
                band_a: 0.0,
                threshold_b: 0.5,
                band_b: 0.2,
                scale: 0.5,
                lod_mask: 0xFF,
            }],
        };
        assert!(validate_morph_corrective_set(&set, &correctives).is_ok());
        let mut out = vec![0.0f32; 2];
        let stats = evaluate_morph_correctives(&set, &correctives, &[1.0, 0.0], &mut out, 0, 1.0);
        assert_eq!(stats.activated, 1);
        assert!((out[1] - 0.5).abs() < 1e-6);
    }

    #[test]
    fn selection_ranks_by_magnitude_then_index() {
        let set = two_target_set();
        let budget = MorphActiveBudget {
            max_active_targets: 1,
            max_delta_ops: u64::MAX,
        };
        let active = select_active_morphs(&set, &[0.2, 0.9], 0, &budget);
        assert_eq!(active.targets, vec![1]);
        assert_eq!(active.dropped_targets, 1);
    }

    #[test]
    fn selected_apply_and_lod_range() {
        let mut set = two_target_set();
        set_morph_lod_range(&mut set.targets[1], 2, 3);
        assert_eq!(set.targets[1].lod_mask, 0b1100);
        let active = MorphActiveSet {
            targets: vec![0],
            weights: vec![1.0],
            dropped_targets: 0,
            delta_ops: 0,
        };
        let mut vertices = vec![MorphVertex::default(); 4];
        let (ok, stats) = apply_morphs_selected(&set, &active, &mut vertices, false, false, None);
        assert!(ok);
        assert_eq!(stats.applied_targets, 1);
        assert_eq!(vertices[0].position.x, 1.0);
    }

    #[test]
    fn buffer_guard_zero_fills_first_no_target_frame() {
        let mut state = MorphBufferState::default();
        let active = MorphActiveSet::default();
        let mut vertices = vec![MorphVertex::default(); 2];
        vertices[0].position = Vec3::new(5.0, 0.0, 0.0);
        let mut stats = MorphApplyStats::default();
        assert!(state.guard_update(&active, &mut vertices, &mut stats));
        assert_eq!(vertices[0].position, Vec3::zero());
        assert_eq!(stats.buffer_zero_fills, 1);
        assert_eq!(state.stats().initial_zero_fills, 1);

        // Steady frame: buffer preserved verbatim.
        vertices[0].position = Vec3::new(7.0, 0.0, 0.0);
        assert!(state.guard_update(&active, &mut vertices, &mut stats));
        assert_eq!(vertices[0].position.x, 7.0);
        assert_eq!(state.stats().steady_frames_preserved, 1);
    }

    #[test]
    fn material_fallback_caches_decisions() {
        let set = two_target_set();
        let mut fallback = MorphMaterialFallback::default();
        fallback.configure(
            MorphMaterialFallbackConfig {
                default_material: "fallback_mat".to_string(),
            },
            Some(Box::new(|material: &str| material == "good_mat")),
        );
        let sections = vec![
            MorphMaterialSection {
                range: MorphSubmeshRange {
                    vertex_offset: 0,
                    vertex_count: 2,
                },
                material: "bad_mat".to_string(),
                material_slot: 0,
            },
            MorphMaterialSection {
                range: MorphSubmeshRange {
                    vertex_offset: 0,
                    vertex_count: 2,
                },
                material: "good_mat".to_string(),
                material_slot: 1,
            },
        ];
        fallback.begin_update(&[0], &set, &sections);
        assert_eq!(fallback.stats().pending_sections, 2);
        fallback.update();
        assert!(fallback.complete());
        assert_eq!(fallback.resolve("bad_mat"), "fallback_mat");
        assert_eq!(fallback.resolve("good_mat"), "good_mat");
        assert_eq!(fallback.stats().fallback_materials, 1);
        assert_eq!(fallback.stats().checked_materials, 2);
        // Second frame: everything decided, nothing pending.
        fallback.begin_update(&[0], &set, &sections);
        assert_eq!(fallback.stats().pending_sections, 0);
    }
}
