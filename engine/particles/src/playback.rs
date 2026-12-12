//! Playback-type resolver, ported (core rules) from
//! `ParticlePlaybackType.cpp`: Auto infers OneShot only for a finite
//! non-looping clock with provably finite positive lifetime; explicit
//! mode overrides; undecidable falls back to Continuous.

use crate::asset::EmitterAsset;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum PlaybackMode {
    #[default]
    Auto = 0,
    OneShot = 1,
    Continuous = 2,
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ResolvedPlaybackType {
    #[default]
    Undefined = 0,
    OneShot = 1,
    Continuous = 2,
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum PlaybackReason {
    #[default]
    None = 0,
    ModeOverride,
    FiniteLifetime,
    EmitterInfiniteLoop,
    EmitterOutlivesSystem,
    ParticlesNeverDie,
    ParticlesMayNeverDie,
    CompleteIfUnused,
    NoEnabledEmitters,
    WaitingOnSystem,
    NonFiniteDuration,
    NonFiniteLifetime,
    EmptyBursts,
    InvalidRange,
    InvalidPriority,
}
pub const K_INVALID_PLAYBACK_PRIORITY: u32 = u32::MAX;

pub fn playback_mode_name(m: PlaybackMode) -> &'static str {
    match m {
        PlaybackMode::Auto => "Auto",
        PlaybackMode::OneShot => "OneShot",
        PlaybackMode::Continuous => "Continuous",
    }
}

#[derive(Clone, Debug, Default)]
pub struct EmitterPlaybackResult {
    pub emitter_index: usize,
    pub ty: ResolvedPlaybackType,
    pub reason: PlaybackReason,
    pub secondary_reason: PlaybackReason,
}
#[derive(Clone, Debug)]
pub struct PlaybackResolution {
    pub ty: ResolvedPlaybackType,
    pub fallback_type: ResolvedPlaybackType,
    pub mode: PlaybackMode,
    pub reason: PlaybackReason,
    pub emitters: Vec<EmitterPlaybackResult>,
    pub warning: String,
    pub valid: bool,
}
impl Default for PlaybackResolution {
    fn default() -> Self {
        Self {
            ty: ResolvedPlaybackType::Undefined,
            fallback_type: ResolvedPlaybackType::Continuous,
            mode: PlaybackMode::Auto,
            reason: PlaybackReason::None,
            emitters: Vec::new(),
            warning: String::new(),
            valid: false,
        }
    }
}
impl PlaybackResolution {
    pub fn effective_type(&self) -> ResolvedPlaybackType {
        if self.ty == ResolvedPlaybackType::Undefined {
            self.fallback_type
        } else {
            self.ty
        }
    }
}

fn auto_resolve_one(asset: &EmitterAsset) -> (ResolvedPlaybackType, PlaybackReason) {
    if !asset.duration.is_finite() {
        return (
            ResolvedPlaybackType::Undefined,
            PlaybackReason::NonFiniteDuration,
        );
    }
    if !asset.lifetime.min.is_finite() || !asset.lifetime.max.is_finite() {
        return (
            ResolvedPlaybackType::Undefined,
            PlaybackReason::NonFiniteLifetime,
        );
    }
    if asset.lifetime.max < asset.lifetime.min {
        return (
            ResolvedPlaybackType::Undefined,
            PlaybackReason::InvalidRange,
        );
    }
    if asset.priority == K_INVALID_PLAYBACK_PRIORITY {
        return (
            ResolvedPlaybackType::Undefined,
            PlaybackReason::InvalidPriority,
        );
    }
    // Endless drivers first.
    if asset.looping || asset.duration <= 0.0 {
        return (
            ResolvedPlaybackType::Continuous,
            PlaybackReason::EmitterInfiniteLoop,
        );
    }
    for burst in &asset.bursts {
        if burst.cycles == 0 {
            return (
                ResolvedPlaybackType::Continuous,
                PlaybackReason::EmitterOutlivesSystem,
            );
        }
    }
    if asset.lifetime.curve_enabled {
        return (
            ResolvedPlaybackType::Continuous,
            PlaybackReason::ParticlesMayNeverDie,
        );
    }
    if asset.lifetime.min <= 0.0 {
        return (
            ResolvedPlaybackType::Continuous,
            PlaybackReason::ParticlesNeverDie,
        );
    }
    // Finite non-looping clock + finite positive lifetime => OneShot.
    (
        ResolvedPlaybackType::OneShot,
        PlaybackReason::FiniteLifetime,
    )
}

pub fn resolve_playback_type(asset: &EmitterAsset, mode: PlaybackMode) -> PlaybackResolution {
    let (auto_type, auto_reason) = auto_resolve_one(asset);
    let mut res = PlaybackResolution {
        mode,
        emitters: vec![EmitterPlaybackResult {
            emitter_index: 0,
            ty: auto_type,
            reason: auto_reason,
            secondary_reason: PlaybackReason::None,
        }],
        ..Default::default()
    };
    match mode {
        PlaybackMode::Auto => {
            res.ty = auto_type;
            res.reason = auto_reason;
            res.valid = auto_type != ResolvedPlaybackType::Undefined;
            if !res.valid {
                res.warning = format!("playback unresolved: {auto_reason:?}");
            }
        }
        PlaybackMode::OneShot | PlaybackMode::Continuous => {
            res.ty = if mode == PlaybackMode::OneShot {
                ResolvedPlaybackType::OneShot
            } else {
                ResolvedPlaybackType::Continuous
            };
            res.reason = PlaybackReason::ModeOverride;
            res.valid = true;
            res.emitters[0].secondary_reason = auto_reason;
            res.emitters[0].ty = res.ty;
            res.emitters[0].reason = PlaybackReason::ModeOverride;
        }
    }
    res
}

pub fn resolve_asset_playback_type(asset: &EmitterAsset) -> PlaybackResolution {
    resolve_playback_type(asset, asset.playback_mode)
}

pub fn refresh_playback_resolution(asset: &mut EmitterAsset) {
    let res = resolve_asset_playback_type(asset);
    asset.resolved_playback_type = res.ty;
    asset.playback_reason = res.reason;
    asset.playback_warning = res.warning.clone();
}
