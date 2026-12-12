//! Whale particles port: PCG32, curves, emitter assets (binary v1.1),
//! CPU simulation, budget allocation, render packets, playback resolver.
//! Scene-system bridge (`ParticleSceneSystem`) needs the scene crate and
//! is represented only by the `ParticleEmitterComponent` value type.

#![deny(unsafe_code)]
#![allow(non_upper_case_globals)]
// Negated float comparisons mirror the C++ fail-closed guards.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub mod asset;
pub mod budget;
pub mod components;
pub mod curve;
pub mod ffi;
pub mod math;
pub mod playback;
pub mod render;
pub mod rng;
pub mod scenesystem;
pub mod system;

pub use asset::{
    EmissionShape, EmitterAsset, K_EMITTER_ASSET_MAJOR, K_EMITTER_ASSET_MINOR, K_EMITTER_MAGIC,
    ParticleBurst, ParticleRenderMode, ParticleSortMode, decode_emitter_asset, emission_shape_name,
    encode_emitter_asset, normalize_emitter_asset, validate_emitter_asset,
};
pub use budget::{ParticleBudget, ParticleBudgetLimits, ParticleBudgetRequest};
pub use components::ParticleEmitterComponent;
pub use curve::{
    ColorGradient, ColorKey, CurveInterpolation, ScalarCurve, ScalarCurveKey, ScalarRange,
    curve_interpolation_valid,
};
pub use math::{Aabb, Mat4, Vec2, Vec3, Vec4};
pub use playback::{
    EmitterPlaybackResult, PlaybackMode, PlaybackReason, PlaybackResolution, ResolvedPlaybackType,
    playback_mode_name, refresh_playback_resolution, resolve_asset_playback_type,
    resolve_playback_type,
};
pub use render::{
    ParticleBillboardVertex, ParticleDrawBatch, ParticleMeshInstance, ParticleRenderContext,
    ParticleRenderPacket, append_particle_render_packet, build_particle_render_data,
};
pub use rng::{Pcg32, mix_particle_seed};
pub use scenesystem::{
    ParticleSceneSystem, PublishRebuildStats, publish_rebuild_enabled, publish_rebuild_stats,
    reset_publish_rebuild_stats, set_publish_rebuild_enabled,
};
pub use system::{
    K_MAX_PARTICLE_SUBSTEPS, Particle, ParticleBurstRuntime, ParticleSystem, ParticleSystemStats,
};

#[cfg(test)]
mod tests;
