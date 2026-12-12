//! C ABI bridge for the PCG32 generator, stateless over the (state,
//! increment) pair the C++ `Pcg32` object already owns. The C++ scalar
//! methods (`seed`/`next_*`/`range*`) delegate here when
//! `WHALE_PARTICLES_RUST_BRIDGE` is enabled; the Vec3 sampling methods
//! stay on the reference implementation. Every entry point is wrapped
//! in `catch_unwind`.

#![allow(unsafe_code)]

use crate::rng::{Pcg32, mix_particle_seed};
use std::panic::{AssertUnwindSafe, catch_unwind};

fn with_state<R>(
    state: *mut u64,
    increment: u64,
    fallback: R,
    f: impl FnOnce(&mut Pcg32) -> R,
) -> R {
    if state.is_null() {
        return fallback;
    }
    // SAFETY: the caller passes a valid writable state slot.
    let mut rng = Pcg32::from_state(unsafe { *state }, increment);
    let result = f(&mut rng);
    // SAFETY: same slot as above.
    unsafe { *state = rng.state() };
    result
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_particles_pcg32_seeded_state(seed: u64, stream: u64) -> u64 {
    catch_unwind(AssertUnwindSafe(|| Pcg32::new(seed, stream).state())).unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_particles_pcg32_increment(stream: u64) -> u64 {
    catch_unwind(AssertUnwindSafe(|| Pcg32::new(0, stream).increment())).unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_particles_pcg32_next_u32(state: *mut u64, increment: u64) -> u32 {
    catch_unwind(AssertUnwindSafe(|| {
        with_state(state, increment, 0, Pcg32::next_u32)
    }))
    .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_particles_pcg32_next_u64(state: *mut u64, increment: u64) -> u64 {
    catch_unwind(AssertUnwindSafe(|| {
        with_state(state, increment, 0, Pcg32::next_u64)
    }))
    .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_particles_pcg32_next_f32(state: *mut u64, increment: u64) -> f32 {
    catch_unwind(AssertUnwindSafe(|| {
        with_state(state, increment, 0.0, Pcg32::next_f32)
    }))
    .unwrap_or(0.0)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_particles_pcg32_range(
    state: *mut u64,
    increment: u64,
    min: f32,
    max: f32,
) -> f32 {
    catch_unwind(AssertUnwindSafe(|| {
        with_state(state, increment, min, |rng| rng.range(min, max))
    }))
    .unwrap_or(min)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_particles_pcg32_range_u32(
    state: *mut u64,
    increment: u64,
    min: u32,
    max: u32,
) -> u32 {
    catch_unwind(AssertUnwindSafe(|| {
        with_state(state, increment, min, |rng| rng.range_u32(min, max))
    }))
    .unwrap_or(min)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_particles_mix_seed(seed: u64, emitter_id: u64) -> u64 {
    mix_particle_seed(seed, emitter_id)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stateless_calls_match_the_generator() {
        let mut reference = Pcg32::new(42, 7);
        let mut state = whale_particles_pcg32_seeded_state(42, 7);
        assert_eq!(state, reference.state());
        let increment = whale_particles_pcg32_increment(7);
        assert_eq!(increment, reference.increment());

        for _ in 0..8 {
            assert_eq!(
                whale_particles_pcg32_next_u32(&mut state, increment),
                reference.next_u32()
            );
        }
        assert_eq!(state, reference.state());
        assert_eq!(
            whale_particles_pcg32_next_f32(&mut state, increment),
            reference.next_f32()
        );
        let ranged = whale_particles_pcg32_range(&mut state, increment, 2.0, 3.0);
        assert_eq!(ranged, reference.range(2.0, 3.0));
        let ranged_int = whale_particles_pcg32_range_u32(&mut state, increment, 5, 9);
        assert_eq!(ranged_int, reference.range_u32(5, 9));
        assert_eq!(state, reference.state());
        assert_eq!(whale_particles_mix_seed(9, 3), mix_particle_seed(9, 3));
        assert_eq!(
            whale_particles_pcg32_next_u32(std::ptr::null_mut(), increment),
            0
        );
    }
}
