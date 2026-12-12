//! Small per-entity component value (scene registry lives elsewhere):
//! persistent instancing fields only, mirroring `ParticleComponents.h`.

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ParticleEmitterComponent {
    pub asset_id: u64,
    pub seed: u64,
    pub playing: bool,
    pub time_scale: f32,
    pub priority: u32,
    pub max_particles_override: u32,
}
impl ParticleEmitterComponent {
    pub fn new(asset_id: u64) -> Self {
        Self {
            asset_id,
            seed: 1,
            playing: true,
            time_scale: 1.0,
            ..Default::default()
        }
    }
}
