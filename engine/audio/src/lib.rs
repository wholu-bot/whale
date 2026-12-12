//! Whale audio port, split by concern:
//! `types`, `spsc` (realtime ring), `dsp` (gain/EQ/comp/limiter/reverb/delay),
//! `convolution` (direct + partitioned FFT), `spatial`, `busgraph`,
//! `clip` (WAV clips + store), `mixer` (voices + commands), `loudness`,
//! `hrtf` (HRTF-lite), `soundclass`, `cadence` (+ player), `stream`,
//! `system` (AudioSystemCore bridge), `synth`, `convolution_blend`,
//! `convolution_stereo`, `buffer_lifetime`, `slot_pages`,
//! `pending_release`, `hrtf_ir`, `hrir` (dataset/bake/manifest),
//! `ir_stream`, `device` (null backend + guards).

#![deny(unsafe_code)]
#![allow(non_upper_case_globals)]

pub mod ffi;

pub mod buffer_lifetime;
pub mod busgraph;
pub mod cadence;
pub mod cadence_player;
pub mod clip;
pub mod convolution;
pub mod convolution_blend;
pub mod convolution_stereo;
pub mod device;
pub mod dsp;
pub mod hrir;
pub mod hrtf;
pub mod hrtf_ir;
pub mod ir_stream;
pub mod loudness;
pub mod mixer;
pub mod pending_release;
pub mod slot_pages;
pub mod soundclass;
pub mod spatial;
pub mod spsc;
pub mod stream;
pub mod synth;
pub mod system;
pub mod types;

pub use buffer_lifetime::{
    AudioAbsenceStats, AudioBufferLifetimeGuard, K_AUDIO_SHARED_SILENCE_FRAMES, K_POISON_BITS,
    audio_absence_stats, audio_buffer_absence_guard_enabled, audio_poison_nan,
    audio_shared_silence, bounded_silence_frames, reset_audio_absence_stats,
    set_audio_buffer_absence_guard,
};
pub use busgraph::{
    AudioBusGraph, audio_bus_graph_index, kAudioBusGraphCount, kAudioBusGraphDelayReturn,
    kAudioBusGraphMaster, kAudioBusGraphReverbReturn, kAudioGraphNoBus, kAudioMaxBusEffects,
};
pub use cadence::{
    Cadence, K_INVALID_SOUND_PARAM, K_INVALID_VARIATION, K_MAX_CADENCE_BINDINGS,
    K_MAX_CADENCE_LAYERS, K_MAX_CADENCE_PARAMETERS, SoundContainerMode, SoundLayer, SoundParamId,
    SoundParameter, SoundParameterBinding, SoundParameterTarget, SoundVariation,
    SoundVariationPicker, sound_parameter_id,
};
pub use cadence_player::{
    CadenceInstanceInfo, CadenceLayerInfo, CadencePlayOptions, CadencePlayer, K_CADENCE_VOICE_TAG,
};
pub use clip::{AudioClip, AudioClipInfo, AudioClipStore, AudioError, AudioStorage};
pub use convolution::{
    AudioConvolution, kAudioConvolutionBlockFrames, kAudioConvolutionDirectMaxFrames,
    kAudioConvolutionMaxChannels, kAudioConvolutionMaxIrFrames,
};
pub use convolution_blend::{AudioConvolutionBlend, ConvolutionBlendSettings};
pub use convolution_stereo::{
    AudioConvolutionStereo, StereoSlot, set_audio_convolution_stereo_test_reject_next_install,
};
pub use device::{
    AudioDeviceConfig, AudioDeviceHealthReason, AudioDeviceHealthStats, AudioRenderGenerationStats,
    IAudioDevice, K_AUDIO_BACKENDS, NullAudioDevice, audio_device_health_stats,
    audio_device_health_watchdog_enabled, audio_render_generation,
    audio_render_generation_guard_enabled, audio_render_generation_stats,
    audio_render_generation_test_drive, bump_render_generation, create_audio_device,
    create_null_audio_device, parse_audio_backend, poll_audio_device_health,
    report_audio_device_health, report_audio_device_loss, reset_audio_device_health_stats,
    reset_audio_render_generation_stats, set_audio_device_health_watchdog,
    set_audio_render_generation_guard,
};
pub use dsp::{
    AudioBiquad, AudioDspNode, AudioDspParams, AudioDspType, kAudioDspMaxDelaySeconds,
    kAudioDspMaxFrequencyHz, kAudioDspMaxPreDelaySeconds, kAudioDspMinCutoffHz,
    kAudioDspReverbAllpasses, kAudioDspReverbCombs,
};
pub use hrir::{
    AudioHrirDataset, HrirDirection, HrirManifest, bake_hrir_dataset, load_hrir_manifest,
    write_mono_wav,
};
pub use hrtf::{
    AudioHrtfLite, HrtfBiquad, K_AUDIO_HRTF_MAX_DELAY_FRAMES, K_AUDIO_HRTF_MAX_ITD_SECONDS,
};
pub use hrtf_ir::{
    AudioHrtfIr, HrirIrSet, K_HRTF_IR_FRAMES, K_MAX_ITD_SECONDS, synthesize_hrir_irs,
};
pub use ir_stream::{
    AudioIrStream, AudioIrStreamGenerationStats, audio_ir_stream_generation_guard_enabled,
    audio_ir_stream_generation_stats, audio_ir_stream_test_decode_entered,
    audio_ir_stream_test_hold_decode, reset_audio_ir_stream_generation_stats,
    set_audio_ir_stream_generation_guard,
};
pub use loudness::{
    LoudnessAccumulator, LoudnessBlockEvent, LoudnessBlockMeter, LoudnessConfig, LoudnessStats,
};
pub use mixer::{
    AudioCommand, AudioCommandType, AudioEvent, AudioEventKind, AudioMixer, AudioMixerConfig,
};
pub use pending_release::PendingReleaseSlotPool;
pub use slot_pages::{AudioSlotPages, K_MAX_SLOTS_PER_PAGE, SlotRef};
pub use soundclass::{
    K_INVALID_SOUND_CLASS, ResolvedSoundClass, SoundClassProperties, SoundClassRegistry,
};
pub use spatial::{
    AudioOccluder, AudioOccluderMaterial, AudioOccluderMaterialInfo, AudioOccluderShape,
    AudioSpatialConfig, AudioSpatialSource, AudioSpatialState, kAudioMaxOccluders,
    occluder_material_info, occluder_material_overridden, reset_occluder_material_overrides,
    set_occluder_material_info,
};
pub use spsc::SpscRing;
pub use stream::{
    K_STREAM_CAPACITY_FRAMES, StreamSeekDeferStats, StreamSource, reset_stream_seek_defer_stats,
    set_stream_deferred_seek_policy, stream_deferred_seek_policy_enabled, stream_seek_defer_stats,
};
pub use synth::{AudioSynth, AudioSynthParams, AudioSynthWaveform, K_AUDIO_SYNTH_MAX_VOICES};
pub use system::{
    AudioSystemCore, AuthoredSource, K_COMPONENTLESS_AUDIO_ID_BASE, K_INVALID_AUDIO_SOURCE_ID,
    ListenerCandidate, OcclusionTraceSettings, ReverbZoneAuthored, ReverbZoneShape, SourceSnapshot,
    create_componentless_audio_id, is_componentless_audio_id,
};
pub use types::{
    AudioAttenuationCurve, AudioAttenuationCurveData, AudioAttenuationPoint, AudioBus,
    AudioListener, AudioPlayParams, AudioStats, AudioStatsSnapshot, AudioTransform, Quat, Vec3,
    attenuation_gain, attenuation_gain_curve, attenuation_gain_curve_data, audio_bus_name,
    db_to_linear, doppler_rate, equal_power_pan, flush_denormal, linear_to_db, occlusion_cutoff_hz,
    soft_clip, source_azimuth,
};

#[cfg(test)]
mod tests;
