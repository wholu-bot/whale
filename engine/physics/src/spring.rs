//! Spring motion with momentum, two flavours.
//!
//! 1. A physical damped spring ([`integrate`]): Hooke force
//!    `-k (x - target) - c v` over mass, semi-implicit Euler (velocity
//!    first, then position — stable where explicit Euler explodes),
//!    sub-stepped so a big frame `dt` cannot tunnel through the
//!    oscillation. Undamped springs ring forever; critical damping
//!    `c = 2*sqrt(k*m)` settles fastest without overshoot.
//! 2. [`smooth_damp`]: the critically-damped exponential approach used
//!    for camera/UI smoothing — given a smooth time it glides to the
//!    target with the analytic critically-damped step (polynomial
//!    stand-in for `exp(-omega*dt)`), optionally speed-capped, and
//!    never overshoots.
//!
//! All times are caller-fed seconds; nothing here reads a clock.

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SpringState {
    pub value: f64,
    pub velocity: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SpringParams {
    /// `k`, force per unit displacement.
    pub stiffness: f64,
    /// `c`, force per unit velocity (critical = `2*sqrt(k*m)`).
    pub damping: f64,
    pub mass: f64,
}
impl Default for SpringParams {
    fn default() -> Self {
        Self {
            stiffness: 64.0,
            damping: 16.0,
            mass: 1.0,
        }
    }
}
impl SpringParams {
    pub fn critical_damping(&self) -> f64 {
        2.0 * (self.stiffness.max(0.0) * self.mass.max(0.0)).sqrt()
    }
}

fn finite_or_zero(value: f64) -> f64 {
    if value.is_finite() {
        value
    } else {
        0.0
    }
}

/// Advances the spring toward `target` by `dt` seconds (sub-stepped at
/// most 1/240 s per step, capped at 1000 substeps). Non-finite or
/// non-positive `dt` is a no-op; mass <= 0 reads as 1, negative
/// stiffness/damping clamp to 0.
pub fn integrate(state: &mut SpringState, target: f64, params: &SpringParams, dt: f64) {
    let step_total = finite_or_zero(dt);
    if !(step_total > 0.0) {
        return;
    }
    let goal = finite_or_zero(target);
    let stiffness = finite_or_zero(params.stiffness).max(0.0);
    let damping = finite_or_zero(params.damping).max(0.0);
    let mut mass = finite_or_zero(params.mass);
    if !(mass > 0.0) {
        mass = 1.0;
    }

    const MAX_SUBSTEP: f64 = 1.0 / 240.0;
    let substeps = (step_total / MAX_SUBSTEP).ceil().clamp(1.0, 1000.0) as i32;
    let h = step_total / f64::from(substeps);

    state.value = finite_or_zero(state.value);
    state.velocity = finite_or_zero(state.velocity);
    for _ in 0..substeps {
        let acceleration =
            (stiffness * (goal - state.value) - damping * state.velocity) / mass;
        state.velocity += acceleration * h;
        state.value += state.velocity * h;
    }
}

/// Critically-damped smoothing step (see the module docs). `velocity`
/// is carried in/out. `smooth_time <= 0` snaps to the target with zero
/// velocity; `dt <= 0` returns `current` unchanged. `max_speed` caps
/// the approach speed.
pub fn smooth_damp(
    current: f64,
    target: f64,
    velocity: &mut f64,
    smooth_time: f64,
    dt: f64,
    max_speed: f64,
) -> f64 {
    let start = finite_or_zero(current);
    let goal = finite_or_zero(target);
    let step = finite_or_zero(dt);
    if !(step > 0.0) {
        return start;
    }
    let smoothing = finite_or_zero(smooth_time);
    if !(smoothing > 0.0) {
        *velocity = 0.0;
        return goal;
    }
    let mut speed_cap = finite_or_zero(max_speed);
    if !max_speed.is_finite() || !(speed_cap > 0.0) {
        speed_cap = f64::INFINITY;
    }

    let omega = 2.0 / smoothing;
    let x = omega * step;
    let decay = 1.0 / (1.0 + x + 0.48 * x * x + 0.235 * x * x * x);

    let mut change = start - goal;
    let max_change = speed_cap * smoothing;
    change = change.clamp(-max_change, max_change);
    let adjusted_target = start - change;

    let temp = (*velocity + omega * change) * step;
    *velocity = (*velocity - omega * temp) * decay;
    let mut output = adjusted_target + (change + temp) * decay;

    // Never overshoot the target.
    if ((goal - start) > 0.0) == (output > goal) {
        output = goal;
        *velocity = 0.0;
    }
    output
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn integrate_settles_at_target() {
        let mut state = SpringState::default();
        let params = SpringParams {
            stiffness: 64.0,
            damping: 16.0,
            mass: 1.0,
        };
        for _ in 0..480 {
            integrate(&mut state, 1.0, &params, 1.0 / 240.0);
        }
        assert!((state.value - 1.0).abs() < 1e-3, "value={}", state.value);
        assert!(state.velocity.abs() < 1e-2, "velocity={}", state.velocity);
    }

    #[test]
    fn integrate_undamped_rings_and_bad_dt_is_noop() {
        let params = SpringParams {
            stiffness: 100.0,
            damping: 0.0,
            mass: 1.0,
        };
        let mut state = SpringState::default();
        integrate(&mut state, 1.0, &params, 0.1);
        let snapshot = state;
        integrate(&mut state, 1.0, &params, 0.0);
        integrate(&mut state, 1.0, &params, f64::NAN);
        integrate(&mut state, 1.0, &params, -1.0);
        assert_eq!(state, snapshot);
    }

    #[test]
    fn critical_damping_formula() {
        let params = SpringParams {
            stiffness: 25.0,
            damping: 0.0,
            mass: 4.0,
        };
        assert!((params.critical_damping() - 20.0).abs() < 1e-12);
    }

    #[test]
    fn smooth_damp_glides_and_never_overshoots() {
        let mut velocity = 0.0;
        let mut current = 0.0;
        // Two seconds at a 0.5s smooth time: the critically-damped response
        // (1 - (1+wt)e^-wt with wt=8) lands within 0.05 of the target.
        for _ in 0..480 {
            current = smooth_damp(current, 10.0, &mut velocity, 0.5, 1.0 / 240.0, f64::INFINITY);
            assert!(current <= 10.0);
        }
        assert!((current - 10.0).abs() < 0.05, "current={current}");

        // Zero smooth time snaps to the target with zero velocity.
        let mut v = 3.0;
        assert_eq!(smooth_damp(1.0, 5.0, &mut v, 0.0, 0.016, f64::INFINITY), 5.0);
        assert_eq!(v, 0.0);
    }
}
