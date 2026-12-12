//! C ABI bridge for the scene-JSON discrimination helpers
//! (`is_scene_json` / `count_scene_json_entities`). Both are pure
//! text-in/text-out checks over a candidate scene document, so the
//! bridge is a direct pass-through with UTF-8 validation (invalid UTF-8
//! simply is not a scene document, matching the C++ full-parse gate).
//! Every entry point is wrapped in `catch_unwind`.

#![allow(unsafe_code)]

use crate::json_scene::{count_scene_json_entities, is_scene_json};
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::slice;

fn text_of<'a>(data: *const u8, len: usize) -> Option<&'a str> {
    if len > isize::MAX as usize || (data.is_null() && len > 0) {
        return None;
    }
    // SAFETY: the caller guarantees `len` readable bytes at `data`.
    let bytes: &[u8] = if len == 0 {
        &[]
    } else {
        unsafe { slice::from_raw_parts(data, len) }
    };
    std::str::from_utf8(bytes).ok()
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_scene_is_scene_json(data: *const u8, len: usize) -> bool {
    catch_unwind(AssertUnwindSafe(|| {
        text_of(data, len).is_some_and(is_scene_json)
    }))
    .unwrap_or(false)
}

/// Writes the entity count through `out` and returns true when the text
/// is a scene document (mirrors `count_scene_json_entities`).
#[unsafe(no_mangle)]
pub extern "C" fn whale_scene_count_json_entities(
    data: *const u8,
    len: usize,
    out_count: *mut u32,
) -> bool {
    fn count_impl(data: *const u8, len: usize, out_count: *mut u32) -> bool {
        if out_count.is_null() {
            return false;
        }
        let Some(text) = text_of(data, len) else {
            return false;
        };
        let Some(count) = count_scene_json_entities(text) else {
            return false;
        };
        // SAFETY: the caller passes a valid writable u32 slot.
        unsafe { *out_count = count };
        true
    }

    catch_unwind(AssertUnwindSafe(|| count_impl(data, len, out_count))).unwrap_or(false)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn discrimination_matches_the_rust_checks() {
        // Minimal well-formed scene document shell: is_scene_json needs
        // the full structural checks, so reuse a saved scene instead of
        // hand-writing one.
        let mut scene = crate::Scene::new();
        let entity = scene.create();
        let _ = entity;
        let saved = crate::json_scene::save_scene_json(
            &scene,
            &crate::SceneSerializationOptions::default(),
        );
        assert!(whale_scene_is_scene_json(saved.as_ptr(), saved.len()));
        let mut count = 0u32;
        assert!(whale_scene_count_json_entities(
            saved.as_ptr(),
            saved.len(),
            &mut count
        ));
        assert_eq!(Some(count), count_scene_json_entities(&saved));

        assert!(!whale_scene_is_scene_json(b"{}".as_ptr(), 2));
        assert!(!whale_scene_count_json_entities(
            b"{}".as_ptr(),
            2,
            &mut count
        ));
        assert!(!whale_scene_is_scene_json(std::ptr::null(), 3));
    }
}
