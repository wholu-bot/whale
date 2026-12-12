//! Whale cloth port: XPBD distance cloth with colliders, tethers and
//! animation goals, plus procedural cape/capsule helpers.

#![deny(unsafe_code)]
#![allow(non_upper_case_globals)]
// Negated float comparisons mirror the C++ `!(dt > 0)` fail-closed guards.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub mod ffi;

pub mod character;
pub mod cloth;
pub mod math;
pub mod types;

pub use character::{CapeDesc, make_cape, make_character_capsule};
pub use cloth::Cloth;
pub use math::{Mat4, Vec2, Vec3};
pub use types::{
    BendConstraint, ClothDesc, ClothParams, ClothStats, Collider, ColliderKind, Constraint,
    ConstraintKind, SkinBinding,
};

#[cfg(test)]
mod tests;
