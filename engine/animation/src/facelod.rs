//! Face/hair level-of-detail selection and the one-frame morph/LOD
//! composition solver.
//!
//! The LOD rule is a screen-error bound, not a distance heuristic: every
//! level declares the world-space geometric error introduced by its
//! simplification. The selector projects that error to pixels with the
//! current vertical field of view and chooses the coarsest level below
//! the tolerance. A hysteresis band keeps the choice from oscillating at
//! a threshold, and a per-level morph budget caps the CPU morph work the
//! level may request. All arithmetic is pure and deterministic; there is
//! no hidden time or random state.
//!
//! The frame solver evaluates correctives and LOD selection as a fixed
//! point: evaluate correctives with the candidate level, count the
//! targets that carry a non-zero weight, run the selector for that
//! count, and repeat if the selector picked a different level. The
//! final corrective pass is always evaluated at the selected level,
//! which is also the level passed to
//! [`crate::morph::select_active_morphs`].

use crate::morph::{
    evaluate_morph_correctives, select_active_morphs, MorphActiveBudget, MorphActiveSet,
    MorphCorrectiveSet, MorphSet, K_MORPH_EPSILON,
};

pub const K_FACE_LOD_MAX_LEVELS: usize = 4;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FaceLodLevel {
    /// World-space simplification error of this level relative to level 0.
    pub geometry_error: f32,
    /// Hard cap on morph targets this level may evaluate.
    pub morph_target_budget: u32,
    /// Hard cap on position + normal + tangent delta applications.
    pub morph_delta_budget: u64,
    /// Draw one hair card out of every `hair_card_stride`.
    pub hair_card_stride: u32,
}
impl Default for FaceLodLevel {
    fn default() -> Self {
        Self {
            geometry_error: 0.0,
            morph_target_budget: 48,
            morph_delta_budget: 2_000_000,
            hair_card_stride: 1,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FaceLodModel {
    pub levels: [FaceLodLevel; K_FACE_LOD_MAX_LEVELS],
    /// Screen-space error the coarsest acceptable level may introduce.
    pub tolerance_px: f32,
    /// Multiplicative band on the tolerance for the coarsen -> refine edge.
    pub hysteresis: f32,
}
impl Default for FaceLodModel {
    fn default() -> Self {
        Self {
            levels: [FaceLodLevel::default(); K_FACE_LOD_MAX_LEVELS],
            tolerance_px: 1.0,
            hysteresis: 0.15,
        }
    }
}
impl FaceLodModel {
    pub fn max_pop_px(&self) -> f32 {
        self.tolerance_px * (1.0 + self.hysteresis)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FaceLodInput {
    /// Camera distance to the face bounds centre.
    pub distance: f32,
    /// World-space radius of the face bounding sphere.
    pub bounds_radius: f32,
    pub screen_height_px: f32,
    pub vertical_fov_radians: f32,
    /// Number of targets that currently have a non-zero weight.
    pub active_morph_targets: u32,
    /// Vertices in the face mesh.
    pub vertex_count: u32,
}
impl Default for FaceLodInput {
    fn default() -> Self {
        Self {
            distance: 0.75,
            bounds_radius: 0.175,
            screen_height_px: 720.0,
            vertical_fov_radians: 0.837758, // 48 degrees
            active_morph_targets: 0,
            vertex_count: 0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FaceLodDecision {
    pub lod: u32,
    pub screen_error_px: f32,
    pub projected_radius_px: f32,
    pub morph_target_budget: f32,
    pub morph_delta_budget: u64,
    /// Estimated delta applications for this frame.
    pub morph_cost_ops: u64,
    pub hair_card_stride: u32,
    /// Targets the active set had to drop because even level 0 is at its cap.
    pub dropped_targets: u32,
    pub budget_limited: bool,
    pub changed: bool,
}
impl Default for FaceLodDecision {
    fn default() -> Self {
        Self {
            lod: 0,
            screen_error_px: 0.0,
            projected_radius_px: 0.0,
            morph_target_budget: 0.0,
            morph_delta_budget: 0,
            morph_cost_ops: 0,
            hair_card_stride: 1,
            dropped_targets: 0,
            budget_limited: false,
            changed: false,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct FaceLodState {
    pub lod: u32,
    pub initialized: bool,
}

pub fn default_face_lod_model() -> FaceLodModel {
    // The authored face has ~2.3k triangles. Coarser levels trade
    // triangle count for a bounded world-space error measured against
    // the level-0 mesh.
    let mut model = FaceLodModel::default();
    model.levels[0] = FaceLodLevel {
        geometry_error: 0.0,
        morph_target_budget: 48,
        morph_delta_budget: 2_000_000,
        hair_card_stride: 1,
    };
    model.levels[1] = FaceLodLevel {
        geometry_error: 0.0012,
        morph_target_budget: 32,
        morph_delta_budget: 1_000_000,
        hair_card_stride: 1,
    };
    model.levels[2] = FaceLodLevel {
        geometry_error: 0.0035,
        morph_target_budget: 20,
        morph_delta_budget: 500_000,
        hair_card_stride: 2,
    };
    model.levels[3] = FaceLodLevel {
        geometry_error: 0.0090,
        morph_target_budget: 12,
        morph_delta_budget: 250_000,
        hair_card_stride: 3,
    };
    model.tolerance_px = 1.0;
    model.hysteresis = 0.15;
    model
}

fn finite_non_negative(value: f32, fallback: f32) -> f32 {
    if value.is_finite() && value >= 0.0 {
        value
    } else {
        fallback
    }
}

fn pixels_per_world_unit(input: &FaceLodInput) -> f32 {
    let height = finite_non_negative(input.screen_height_px, 720.0).max(1.0);
    let distance = finite_non_negative(input.distance, 0.0).max(1.0e-4);
    let fov = finite_non_negative(input.vertical_fov_radians, 0.837758).clamp(0.05, 3.0);
    height / (2.0 * (fov * 0.5).tan() * distance)
}

fn level_error(model: &FaceLodModel, lod: u32) -> f32 {
    if (lod as usize) >= model.levels.len() {
        return 0.0;
    }
    finite_non_negative(model.levels[lod as usize].geometry_error, 0.0)
}

/// Projects `geometry_error` of `lod` to pixels at the given camera parameters.
pub fn face_lod_screen_error(model: &FaceLodModel, input: &FaceLodInput, lod: u32) -> f32 {
    level_error(model, lod) * pixels_per_world_unit(input)
}

/// Updates `state` in place and fills `out`. Deterministic for a fixed
/// (model, input, state) triple.
pub fn select_face_lod(
    model: &FaceLodModel,
    input: &FaceLodInput,
    state: &mut FaceLodState,
    out: &mut FaceLodDecision,
) {
    *out = FaceLodDecision::default();
    let pixels_per_unit = pixels_per_world_unit(input);
    let radius = finite_non_negative(input.bounds_radius, 0.175);
    out.projected_radius_px = radius * pixels_per_unit;

    let tolerance = finite_non_negative(model.tolerance_px, 1.0).max(0.0);
    let hysteresis = finite_non_negative(model.hysteresis, 0.0).clamp(0.0, 1.0);

    // Coarsest level whose projected error is inside the tolerance.
    let mut desired = 0u32;
    for lod in 0..model.levels.len() {
        let error = level_error(model, lod as u32) * pixels_per_unit;
        if error <= tolerance {
            desired = lod as u32;
        }
    }

    let last_level = (model.levels.len() - 1) as u32;
    let previous = if state.initialized {
        state.lod.min(last_level)
    } else {
        0
    };
    let mut candidate = desired;
    if state.initialized {
        if desired > previous {
            // Coarsening is accepted as soon as the rule asks for it.
            candidate = desired;
        } else if desired < previous {
            // Refining needs a clear margin: keep the current level
            // until it is worse than tolerance * (1 + hysteresis). This
            // bounds the pop.
            let current_error = level_error(model, previous) * pixels_per_unit;
            candidate = if current_error > tolerance * (1.0 + hysteresis) {
                desired
            } else {
                previous
            };
        } else {
            candidate = previous;
        }
    }

    // Bounded morph update cost. If the active set does not fit the
    // level's target cap, step toward level 0 (which carries the widest
    // cap) rather than silently dropping expression shapes.
    let mut lod = candidate;
    let active = input.active_morph_targets;
    while lod > 0 && active > model.levels[lod as usize].morph_target_budget {
        lod -= 1;
    }
    let selected = model.levels[lod as usize];
    let evaluated_targets = active.min(selected.morph_target_budget);
    let per_target_ops = u64::from(input.vertex_count) * 3;
    let requested_ops = per_target_ops * u64::from(evaluated_targets);
    let capped_ops = requested_ops.min(selected.morph_delta_budget);

    out.lod = lod;
    out.screen_error_px = level_error(model, lod) * pixels_per_unit;
    out.morph_target_budget = selected.morph_target_budget as f32;
    out.morph_delta_budget = selected.morph_delta_budget;
    out.morph_cost_ops = capped_ops;
    out.hair_card_stride = selected.hair_card_stride.max(1);
    out.dropped_targets = active.saturating_sub(selected.morph_target_budget);
    out.budget_limited =
        active > selected.morph_target_budget || requested_ops > selected.morph_delta_budget;
    out.changed = !state.initialized || lod != previous;
    state.lod = lod;
    state.initialized = true;
}

// ---------------------------------------------------------------------------
// One morph/LOD frame
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FaceMorphFrameStats {
    /// Corrective passes run while solving the LOD fixed point.
    pub lod_iterations: u32,
    /// Level the last corrective pass used. Always equals the selected
    /// LOD when `lod_settled` is true.
    pub evaluated_lod: u32,
    pub active_targets: u32,
    /// Targets the active set dropped (level-0 cap or delta-op cap).
    /// Mirrors FaceLodDecision::dropped_targets unless the delta-op
    /// budget is the limit.
    pub dropped_targets: u32,
    pub corrective_activated: u32,
    /// False only if the fixed point was not reached inside the
    /// iteration cap; the correctives are still re-evaluated at the
    /// selected level.
    pub lod_settled: bool,
}
impl Default for FaceMorphFrameStats {
    fn default() -> Self {
        Self {
            lod_iterations: 0,
            evaluated_lod: 0,
            active_targets: 0,
            dropped_targets: 0,
            corrective_activated: 0,
            lod_settled: true,
        }
    }
}

fn count_active_weights(morphs: &MorphSet, weights: &[f32], lod: u32) -> u32 {
    let mut count = 0u32;
    let limit = weights.len().min(morphs.targets.len());
    for (index, target) in morphs.targets.iter().take(limit).enumerate() {
        // A target masked out at this LOD contributes no work, so it
        // must not force the selector to keep the finer level.
        if !target.active_at_lod(lod) {
            continue;
        }
        let weight = weights[index];
        if weight.is_finite() && weight.abs() > K_MORPH_EPSILON {
            count += 1;
        }
    }
    count
}

/// Solves one morph/LOD frame as a fixed point (see the module docs).
/// `budget` supplies the fallback caps; the selected level's caps
/// always win. `corrected_weights` must have the same size as
/// `base_weights`.
pub fn solve_face_morph_frame(
    model: &FaceLodModel,
    morphs: &MorphSet,
    correctives: &MorphCorrectiveSet,
    base_weights: &[f32],
    corrected_weights: &mut [f32],
    input: &FaceLodInput,
    budget: &MorphActiveBudget,
    lod_state: &mut FaceLodState,
    lod_decision: &mut FaceLodDecision,
    active: &mut MorphActiveSet,
) -> FaceMorphFrameStats {
    let mut stats = FaceMorphFrameStats::default();
    let level_count = model.levels.len() as u32;
    let mut lod = if lod_state.initialized {
        lod_state.lod.min(level_count - 1)
    } else {
        0
    };
    let mut evaluated_lod = lod;

    let mut frame_input = *input;
    // kFaceLodMaxLevels refinements plus one confirmation pass; extra
    // headroom keeps a custom (non-monotone) mask set from consuming
    // the whole budget.
    for _attempt in 0..(K_FACE_LOD_MAX_LEVELS as u32 + 2) {
        evaluated_lod = lod;
        let corrective_stats = evaluate_morph_correctives(
            morphs,
            correctives,
            base_weights,
            corrected_weights,
            lod,
            1.0,
        );
        stats.corrective_activated = corrective_stats.activated;
        frame_input.active_morph_targets =
            count_active_weights(morphs, corrected_weights, lod);
        select_face_lod(model, &frame_input, lod_state, lod_decision);
        stats.lod_iterations += 1;
        if lod_decision.lod == lod {
            break;
        }
        lod = lod_decision.lod;
    }

    stats.lod_settled = lod_decision.lod == evaluated_lod;
    if !stats.lod_settled || evaluated_lod != lod_decision.lod {
        // The correctives must still describe the selected level.
        // Re-running the pass at that level is cheap and keeps the mask
        // contract intact.
        let corrective_stats = evaluate_morph_correctives(
            morphs,
            correctives,
            base_weights,
            corrected_weights,
            lod_decision.lod,
            1.0,
        );
        stats.corrective_activated = corrective_stats.activated;
        evaluated_lod = lod_decision.lod;
    }
    stats.evaluated_lod = evaluated_lod;

    let level = model.levels[lod_decision.lod.min(level_count - 1) as usize];
    let frame_budget = MorphActiveBudget {
        max_active_targets: level.morph_target_budget,
        max_delta_ops: level.morph_delta_budget,
    };
    let _ = budget;
    *active = select_active_morphs(morphs, corrected_weights, lod_decision.lod, &frame_budget);

    stats.active_targets = active.targets.len() as u32;
    stats.dropped_targets = active.dropped_targets;
    stats
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::morph::{
        MorphCorrective, MorphCorrectiveMode, MorphCorrectiveSet, MorphSet, MorphTarget,
    };

    fn two_target_set() -> MorphSet {
        MorphSet {
            vertex_count: 4,
            targets: vec![
                MorphTarget {
                    name: "jaw".to_string(),
                    name_hash: crate::skeleton::hash_name("jaw"),
                    vertex_offset: 0,
                    deltas: vec![crate::morph::MorphDelta::default()],
                    lod_mask: 0xFF,
                },
                MorphTarget {
                    name: "brow".to_string(),
                    name_hash: crate::skeleton::hash_name("brow"),
                    vertex_offset: 1,
                    deltas: vec![crate::morph::MorphDelta::default()],
                    lod_mask: 0xFF,
                },
            ],
        }
    }

    #[test]
    fn default_model_levels_are_monotone() {
        let model = default_face_lod_model();
        assert_eq!(model.levels[0].geometry_error, 0.0);
        assert!(model.levels[3].geometry_error > model.levels[2].geometry_error);
        assert!((model.max_pop_px() - 1.15).abs() < 1e-6);
    }

    #[test]
    fn selector_picks_coarsest_within_tolerance() {
        let model = default_face_lod_model();
        let input = FaceLodInput {
            distance: 0.75,
            bounds_radius: 0.175,
            screen_height_px: 720.0,
            vertical_fov_radians: 0.837758,
            active_morph_targets: 0,
            vertex_count: 2300,
        };
        let mut state = FaceLodState::default();
        let mut decision = FaceLodDecision::default();
        select_face_lod(&model, &input, &mut state, &mut decision);
        // Close camera: even level 1's error exceeds 1px, so LOD 0.
        assert_eq!(decision.lod, 0);
        assert!(decision.changed);

        let far = FaceLodInput {
            distance: 30.0,
            ..input
        };
        let mut decision2 = FaceLodDecision::default();
        select_face_lod(&model, &far, &mut state, &mut decision2);
        assert!(decision2.lod > 0, "far camera should allow a coarser level");
    }

    #[test]
    fn frame_solver_settles_on_stable_lod() {
        let model = default_face_lod_model();
        let morphs = two_target_set();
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
        let base = [1.0f32, 0.0];
        let mut corrected = [0.0f32; 2];
        let input = FaceLodInput {
            distance: 30.0,
            vertex_count: 4,
            ..FaceLodInput::default()
        };
        let mut lod_state = FaceLodState::default();
        let mut decision = FaceLodDecision::default();
        let mut active = MorphActiveSet::default();
        let stats = solve_face_morph_frame(
            &model,
            &morphs,
            &correctives,
            &base,
            &mut corrected,
            &input,
            &MorphActiveBudget::default(),
            &mut lod_state,
            &mut decision,
            &mut active,
        );
        assert!(stats.lod_settled);
        assert_eq!(stats.evaluated_lod, decision.lod);
        assert!(stats.lod_iterations >= 1);
        assert!((corrected[1] - 0.5).abs() < 1e-6);
    }
}
