//! C ABI bridge for the pure audio math helpers in AudioTypes: gain
//! conversions, attenuation/occlusion curves, pan law, denormal flushing
//! and bus naming/indexing. The C++ free functions in AudioTypes.h
//! delegate here when `WHALE_AUDIO_RUST_BRIDGE` is enabled. Every entry
//! point is wrapped in `catch_unwind`.

#![allow(unsafe_code)]

use crate::types::{
    attenuation_gain, db_to_linear, doppler_rate, equal_power_pan, flush_denormal, linear_to_db,
    occlusion_cutoff_hz, soft_clip,
};
use std::ffi::CStr;
use std::panic::{AssertUnwindSafe, catch_unwind};

#[unsafe(no_mangle)]
pub extern "C" fn whale_audio_db_to_linear(db: f32) -> f32 {
    catch_unwind(AssertUnwindSafe(|| db_to_linear(db))).unwrap_or(0.0)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_audio_linear_to_db(linear: f32) -> f32 {
    catch_unwind(AssertUnwindSafe(|| linear_to_db(linear))).unwrap_or(-120.0)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_audio_attenuation_gain(
    distance: f32,
    ref_distance: f32,
    max_distance: f32,
    rolloff: f32,
) -> f32 {
    catch_unwind(AssertUnwindSafe(|| {
        attenuation_gain(distance, ref_distance, max_distance, rolloff)
    }))
    .unwrap_or(0.0)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_audio_occlusion_cutoff_hz(occlusion: f32) -> f32 {
    catch_unwind(AssertUnwindSafe(|| occlusion_cutoff_hz(occlusion))).unwrap_or(20000.0)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_audio_soft_clip(sample: f32) -> f32 {
    catch_unwind(AssertUnwindSafe(|| soft_clip(sample))).unwrap_or(0.0)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_audio_flush_denormal(sample: f32) -> f32 {
    catch_unwind(AssertUnwindSafe(|| flush_denormal(sample))).unwrap_or(0.0)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_audio_doppler_rate(relative_radial_velocity: f32, pitch: f32) -> f32 {
    catch_unwind(AssertUnwindSafe(|| {
        doppler_rate(relative_radial_velocity, pitch)
    }))
    .unwrap_or(1.0)
}

/// Writes the equal-power pan pair through the out-pointers (either may
/// be null to skip that channel).
#[unsafe(no_mangle)]
pub extern "C" fn whale_audio_equal_power_pan(
    azimuth: f32,
    out_left: *mut f32,
    out_right: *mut f32,
) {
    fn pan_impl(azimuth: f32, out_left: *mut f32, out_right: *mut f32) {
        let (left, right) = equal_power_pan(azimuth);
        // SAFETY: out-pointers are either null (skipped) or writable slots.
        unsafe {
            if !out_left.is_null() {
                *out_left = left;
            }
            if !out_right.is_null() {
                *out_right = right;
            }
        }
    }

    let _ = catch_unwind(AssertUnwindSafe(|| pan_impl(azimuth, out_left, out_right)));
}

/// Static bus name for a raw `AudioBus` tag (empty for out-of-range).
/// The returned pointer must NOT be freed.
#[unsafe(no_mangle)]
pub extern "C" fn whale_audio_bus_name(raw: u8) -> *const std::ffi::c_char {
    let name: &CStr = match raw {
        0 => c"Music",
        1 => c"SFX",
        2 => c"UI",
        3 => c"Ambient",
        4 => c"Voice",
        _ => c"",
    };
    name.as_ptr()
}

/// Graph index of a raw `AudioBus` tag (1 + tag, 0 when out of range).
#[unsafe(no_mangle)]
pub extern "C" fn whale_audio_bus_graph_index(raw: u8) -> u32 {
    catch_unwind(AssertUnwindSafe(|| {
        if raw <= 4 {
            crate::busgraph::audio_bus_graph_index(match raw {
                0 => crate::types::AudioBus::Music,
                1 => crate::types::AudioBus::Sfx,
                2 => crate::types::AudioBus::Ui,
                3 => crate::types::AudioBus::Ambient,
                _ => crate::types::AudioBus::Voice,
            })
        } else {
            0
        }
    }))
    .unwrap_or(0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn conversions_match_the_rust_helpers() {
        assert_eq!(whale_audio_db_to_linear(-120.0), db_to_linear(-120.0));
        assert_eq!(whale_audio_linear_to_db(0.5), linear_to_db(0.5));
        assert_eq!(
            whale_audio_attenuation_gain(10.0, 1.0, 100.0, 1.0),
            attenuation_gain(10.0, 1.0, 100.0, 1.0)
        );
        assert_eq!(
            whale_audio_occlusion_cutoff_hz(0.5),
            occlusion_cutoff_hz(0.5)
        );
        assert_eq!(whale_audio_soft_clip(2.0), soft_clip(2.0));
        assert_eq!(whale_audio_flush_denormal(1e-45), flush_denormal(1e-45));
        assert_eq!(whale_audio_doppler_rate(10.0, 1.0), doppler_rate(10.0, 1.0));

        let (mut left, mut right) = (0.0f32, 0.0f32);
        whale_audio_equal_power_pan(0.25, &mut left, &mut right);
        assert_eq!((left, right), equal_power_pan(0.25));
        whale_audio_equal_power_pan(0.25, std::ptr::null_mut(), std::ptr::null_mut());

        // SAFETY: bus names are static string literals.
        let name = unsafe { CStr::from_ptr(whale_audio_bus_name(1)) }
            .to_str()
            .unwrap();
        assert_eq!(name, "SFX");
        assert_eq!(whale_audio_bus_graph_index(1), 2);
        assert_eq!(whale_audio_bus_graph_index(99), 0);
    }
}
