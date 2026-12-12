//! C ABI bridge for the animation free helpers: clip-time wrapping,
//! retarget time mapping, bone-name hashing and motion-tag naming. The
//! C++ implementations in Sampler.cpp / Retarget.cpp / Skeleton.cpp /
//! MotionDatabase.cpp stay as the bridge-off path and fallback. Every
//! entry point is wrapped in `catch_unwind`.

#![allow(unsafe_code)]

use crate::motion::{motion_tag_from_name, motion_tag_list, motion_tag_name};
use crate::retarget::retarget_time;
use crate::sampler::wrap_clip_time;
use std::ffi::{CStr, CString, c_char};
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::ptr;
use std::slice;

fn name_bytes<'a>(data: *const u8, len: usize) -> &'a [u8] {
    if len == 0 || data.is_null() || len > isize::MAX as usize {
        return &[];
    }
    // SAFETY: the caller guarantees `len` readable bytes at `data`.
    unsafe { slice::from_raw_parts(data, len) }
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_animation_wrap_clip_time(time: f32, duration: f32, loop_: bool) -> f32 {
    catch_unwind(AssertUnwindSafe(|| wrap_clip_time(time, duration, loop_))).unwrap_or(0.0)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_animation_retarget_time(
    normalized: f32,
    duration: f32,
    loop_: bool,
) -> f32 {
    catch_unwind(AssertUnwindSafe(|| {
        retarget_time(normalized, duration, loop_)
    }))
    .unwrap_or(0.0)
}

/// FNV-1a hash of the exact name bytes (mirrors `hash_name` in
/// skeleton.rs, which folds the same bytes for valid UTF-8 names).
#[unsafe(no_mangle)]
pub extern "C" fn whale_animation_hash_name(data: *const u8, len: usize) -> u32 {
    catch_unwind(AssertUnwindSafe(|| {
        name_bytes(data, len)
            .iter()
            .fold(2166136261u32, |hash, byte| {
                (hash ^ u32::from(*byte)).wrapping_mul(16777619)
            })
    }))
    .unwrap_or(0)
}

/// Static motion-tag name for one bit (empty string for unknown bits),
/// mirroring `motion_tag_name`. Must NOT be freed.
#[unsafe(no_mangle)]
pub extern "C" fn whale_animation_motion_tag_name(bit: u32) -> *const c_char {
    let name: &CStr = match motion_tag_name(bit) {
        "idle" => c"idle",
        "walk" => c"walk",
        "run" => c"run",
        "sprint" => c"sprint",
        "turn" => c"turn",
        "crouch" => c"crouch",
        "jump" => c"jump",
        "strafe" => c"strafe",
        "mirror" => c"mirror",
        _ => c"",
    };
    name.as_ptr()
}

/// Motion-tag bit for a name, or 0 when unknown.
#[unsafe(no_mangle)]
pub extern "C" fn whale_animation_motion_tag_from_name(data: *const u8, len: usize) -> u32 {
    catch_unwind(AssertUnwindSafe(|| {
        match std::str::from_utf8(name_bytes(data, len)) {
            Ok(text) => motion_tag_from_name(text),
            Err(_) => 0,
        }
    }))
    .unwrap_or(0)
}

fn free_string_impl(ptr: *mut c_char) {
    if !ptr.is_null() {
        // SAFETY: strings are only created by string_to_c below.
        drop(unsafe { CString::from_raw(ptr) });
    }
}

fn string_to_c(text: &str) -> *mut c_char {
    match CString::new(text) {
        Ok(value) => value.into_raw(),
        Err(_) => ptr::null_mut(),
    }
}

/// Comma-joined tag list for a mask (`"none"` when no known bit is set),
/// as a heap C string freed by `whale_animation_free_string`.
#[unsafe(no_mangle)]
pub extern "C" fn whale_animation_motion_tag_list(mask: u32) -> *mut c_char {
    catch_unwind(AssertUnwindSafe(|| string_to_c(&motion_tag_list(mask))))
        .unwrap_or(ptr::null_mut())
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_animation_free_string(ptr: *mut c_char) {
    let _ = catch_unwind(AssertUnwindSafe(|| free_string_impl(ptr)));
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::skeleton::hash_name as rust_hash_name;

    fn text_of(ptr: *const c_char) -> String {
        assert!(!ptr.is_null());
        // SAFETY: tag names are static string literals.
        unsafe { CStr::from_ptr(ptr) }.to_str().unwrap().to_string()
    }

    #[test]
    fn helpers_match_the_rust_implementations() {
        assert_eq!(
            whale_animation_wrap_clip_time(5.0, 2.0, true),
            wrap_clip_time(5.0, 2.0, true)
        );
        assert_eq!(
            whale_animation_wrap_clip_time(-0.5, 2.0, false),
            wrap_clip_time(-0.5, 2.0, false)
        );
        assert_eq!(
            whale_animation_retarget_time(1.5, 2.0, true),
            retarget_time(1.5, 2.0, true)
        );
        assert_eq!(
            whale_animation_hash_name(b"hips".as_ptr(), 4),
            rust_hash_name("hips")
        );
        assert_eq!(
            text_of(whale_animation_motion_tag_name(motion_tag_from_name(
                "walk"
            ))),
            "walk"
        );
        assert_eq!(
            whale_animation_motion_tag_from_name(b"run".as_ptr(), 3),
            motion_tag_from_name("run")
        );
        assert_eq!(whale_animation_motion_tag_from_name(b"nope".as_ptr(), 4), 0);

        let list = whale_animation_motion_tag_list(
            motion_tag_from_name("idle") | motion_tag_from_name("run"),
        );
        assert!(!list.is_null());
        // SAFETY: list is a heap C string from string_to_c.
        let text = unsafe { CStr::from_ptr(list) }
            .to_str()
            .unwrap()
            .to_string();
        whale_animation_free_string(list);
        assert_eq!(
            text,
            motion_tag_list(motion_tag_from_name("idle") | motion_tag_from_name("run"))
        );
    }
}
