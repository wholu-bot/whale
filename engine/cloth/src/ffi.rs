//! C ABI bridge for procedural cape generation. `make_cape` ingests a
//! plain-data `CapeDesc` view, builds the garment in Rust, and the C++
//! side pulls the resulting arrays back through the count/copy
//! accessors. Any failure falls back to the C++ reference
//! implementation in ClothCharacter.cpp. Every entry point is wrapped
//! in `catch_unwind`.

#![allow(unsafe_code)]

use crate::character::{CapeDesc, make_cape};
use crate::math::Vec3;
use crate::types::ClothDesc;
use std::ffi::c_void;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::ptr;

type Handle = *mut c_void;

fn desc_ref(handle: *const c_void) -> Option<&'static ClothDesc> {
    if handle.is_null() {
        return None;
    }
    // SAFETY: handles are only created by whale_cloth_make_cape and freed
    // by whale_cloth_desc_free.
    Some(unsafe { &*(handle as *const ClothDesc) })
}

/// Plain-data mirror of `CapeDesc` crossing the bridge.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct WhaleClothCapeDesc {
    pub columns: u32,
    pub rows: u32,
    pub width: f32,
    pub length: f32,
    pub top_center: [f32; 3],
    pub right: [f32; 3],
    pub down: [f32; 3],
    pub pinned_rows: u32,
    pub upper_joint: u32,
    pub lower_joint: u32,
    pub blend_rows: f32,
}

fn cape_desc(view: &WhaleClothCapeDesc) -> CapeDesc {
    CapeDesc {
        columns: view.columns,
        rows: view.rows,
        width: view.width,
        length: view.length,
        top_center: Vec3::new(view.top_center[0], view.top_center[1], view.top_center[2]),
        right: Vec3::new(view.right[0], view.right[1], view.right[2]),
        down: Vec3::new(view.down[0], view.down[1], view.down[2]),
        pinned_rows: view.pinned_rows,
        upper_joint: view.upper_joint,
        lower_joint: view.lower_joint,
        blend_rows: view.blend_rows,
    }
}

fn make_cape_impl(view: *const WhaleClothCapeDesc) -> Handle {
    if view.is_null() {
        return ptr::null_mut();
    }
    // SAFETY: the caller passes a valid view for the call duration.
    let desc = cape_desc(unsafe { &*view });
    Box::into_raw(Box::new(make_cape(&desc))) as Handle
}

/// Builds a cape garment from the view. Returns a handle (free with
/// `whale_cloth_desc_free`), or null for a null view.
#[unsafe(no_mangle)]
pub extern "C" fn whale_cloth_make_cape(view: *const WhaleClothCapeDesc) -> Handle {
    catch_unwind(AssertUnwindSafe(|| make_cape_impl(view))).unwrap_or(ptr::null_mut())
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_cloth_desc_free(handle: *mut c_void) {
    if !handle.is_null() {
        // SAFETY: see desc_ref.
        let drop_desc =
            AssertUnwindSafe(|| drop(unsafe { Box::from_raw(handle as *mut ClothDesc) }));
        let _ = catch_unwind(drop_desc);
    }
}

fn copy_f32s(values: &[f32], out: *mut f32, cap: usize) -> usize {
    if !out.is_null() && cap > 0 {
        let written = values.len().min(cap);
        // SAFETY: `out` is writable for `cap` floats per the contract.
        unsafe { ptr::copy_nonoverlapping(values.as_ptr(), out, written) };
    }
    values.len()
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_cloth_desc_rest_count(handle: *const c_void) -> usize {
    catch_unwind(AssertUnwindSafe(|| {
        desc_ref(handle).map_or(0, |desc| desc.rest_positions.len())
    }))
    .unwrap_or(0)
}

/// Copies rest positions as xyz floats; returns the total float count needed.
#[unsafe(no_mangle)]
pub extern "C" fn whale_cloth_desc_rest_copy(
    handle: *const c_void,
    out: *mut f32,
    cap: usize,
) -> usize {
    catch_unwind(AssertUnwindSafe(|| {
        desc_ref(handle).map_or(0, |desc| {
            let flat: Vec<f32> = desc
                .rest_positions
                .iter()
                .flat_map(|p| [p.x, p.y, p.z])
                .collect();
            copy_f32s(&flat, out, cap)
        })
    }))
    .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_cloth_desc_index_count(handle: *const c_void) -> usize {
    catch_unwind(AssertUnwindSafe(|| {
        desc_ref(handle).map_or(0, |desc| desc.indices.len())
    }))
    .unwrap_or(0)
}

fn index_copy_impl(handle: *const c_void, out: *mut u32, cap: usize) -> usize {
    desc_ref(handle).map_or(0, |desc| {
        if !out.is_null() && cap > 0 {
            let written = desc.indices.len().min(cap);
            // SAFETY: `out` is writable for `cap` u32s per the contract.
            unsafe { ptr::copy_nonoverlapping(desc.indices.as_ptr(), out, written) };
        }
        desc.indices.len()
    })
}

fn pinned_copy_impl(handle: *const c_void, out: *mut u8, cap: usize) -> usize {
    desc_ref(handle).map_or(0, |desc| {
        if !out.is_null() && cap > 0 {
            let written = desc.pinned.len().min(cap);
            // SAFETY: `out` is writable for `cap` bytes per the contract.
            unsafe { ptr::copy_nonoverlapping(desc.pinned.as_ptr(), out, written) };
        }
        desc.pinned.len()
    })
}

/// Copies triangle indices; returns the total count needed.
#[unsafe(no_mangle)]
pub extern "C" fn whale_cloth_desc_index_copy(
    handle: *const c_void,
    out: *mut u32,
    cap: usize,
) -> usize {
    catch_unwind(AssertUnwindSafe(|| index_copy_impl(handle, out, cap))).unwrap_or(0)
}

/// Copies UVs as uv float pairs; returns the total float count needed.
#[unsafe(no_mangle)]
pub extern "C" fn whale_cloth_desc_uv_copy(
    handle: *const c_void,
    out: *mut f32,
    cap: usize,
) -> usize {
    catch_unwind(AssertUnwindSafe(|| {
        desc_ref(handle).map_or(0, |desc| {
            let flat: Vec<f32> = desc.uvs.iter().flat_map(|uv| [uv.x, uv.y]).collect();
            copy_f32s(&flat, out, cap)
        })
    }))
    .unwrap_or(0)
}

/// Copies the pin mask bytes; returns the total count needed.
#[unsafe(no_mangle)]
pub extern "C" fn whale_cloth_desc_pinned_copy(
    handle: *const c_void,
    out: *mut u8,
    cap: usize,
) -> usize {
    catch_unwind(AssertUnwindSafe(|| pinned_copy_impl(handle, out, cap))).unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_cloth_desc_skin_count(handle: *const c_void) -> usize {
    catch_unwind(AssertUnwindSafe(|| {
        desc_ref(handle).map_or(0, |desc| desc.skin.len())
    }))
    .unwrap_or(0)
}

/// Writes skin binding `index` (joint/weight lanes; either may be null).
/// Returns false when the index is out of range.
#[unsafe(no_mangle)]
pub extern "C" fn whale_cloth_desc_skin_at(
    handle: *const c_void,
    index: usize,
    out_joint: *mut u32,
    out_weight: *mut f32,
) -> bool {
    fn skin_at_impl(
        handle: *const c_void,
        index: usize,
        out_joint: *mut u32,
        out_weight: *mut f32,
    ) -> bool {
        let Some(binding) = desc_ref(handle).and_then(|desc| desc.skin.get(index)) else {
            return false;
        };
        // SAFETY: out-pointers are either null (skipped) or writable slots
        // for four elements each, per the caller contract.
        unsafe {
            if !out_joint.is_null() {
                ptr::copy_nonoverlapping(binding.joint.as_ptr(), out_joint, 4);
            }
            if !out_weight.is_null() {
                ptr::copy_nonoverlapping(binding.weight.as_ptr(), out_weight, 4);
            }
        }
        true
    }

    catch_unwind(AssertUnwindSafe(|| {
        skin_at_impl(handle, index, out_joint, out_weight)
    }))
    .unwrap_or(false)
}

/// Copies animation weights; returns the total count needed.
#[unsafe(no_mangle)]
pub extern "C" fn whale_cloth_desc_animation_weights_copy(
    handle: *const c_void,
    out: *mut f32,
    cap: usize,
) -> usize {
    catch_unwind(AssertUnwindSafe(|| {
        desc_ref(handle).map_or(0, |desc| copy_f32s(&desc.animation_weights, out, cap))
    }))
    .unwrap_or(0)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_view() -> WhaleClothCapeDesc {
        WhaleClothCapeDesc {
            columns: 4,
            rows: 3,
            width: 0.9,
            length: 1.2,
            top_center: [0.0, 1.5, -0.1],
            right: [1.0, 0.0, 0.0],
            down: [0.0, -1.0, 0.0],
            pinned_rows: 1,
            upper_joint: 0,
            lower_joint: 1,
            blend_rows: 1.0,
        }
    }

    #[test]
    fn make_cape_round_trips_through_the_c_abi() {
        let view = sample_view();
        let handle = whale_cloth_make_cape(&view);
        assert!(!handle.is_null());

        let direct = make_cape(&cape_desc(&view));
        assert_eq!(
            whale_cloth_desc_rest_count(handle),
            direct.rest_positions.len()
        );
        assert_eq!(whale_cloth_desc_rest_count(handle), 12);
        let mut rest = vec![0.0f32; 36];
        assert_eq!(
            whale_cloth_desc_rest_copy(handle, rest.as_mut_ptr(), rest.len()),
            36
        );
        for (index, position) in direct.rest_positions.iter().enumerate() {
            assert_eq!(
                &rest[index * 3..index * 3 + 3],
                &[position.x, position.y, position.z]
            );
        }

        let mut indices = vec![0u32; direct.indices.len()];
        assert_eq!(
            whale_cloth_desc_index_copy(handle, indices.as_mut_ptr(), indices.len()),
            direct.indices.len()
        );
        assert_eq!(indices, direct.indices);

        let mut pinned = vec![0u8; direct.pinned.len()];
        assert_eq!(
            whale_cloth_desc_pinned_copy(handle, pinned.as_mut_ptr(), pinned.len()),
            direct.pinned.len()
        );
        assert_eq!(pinned, direct.pinned);

        assert_eq!(whale_cloth_desc_skin_count(handle), direct.skin.len());
        let mut joint = [0u32; 4];
        let mut weight = [0.0f32; 4];
        assert!(whale_cloth_desc_skin_at(
            handle,
            0,
            joint.as_mut_ptr(),
            weight.as_mut_ptr()
        ));
        assert_eq!(joint, direct.skin[0].joint);
        assert_eq!(weight, direct.skin[0].weight);
        assert!(!whale_cloth_desc_skin_at(
            handle,
            9999,
            joint.as_mut_ptr(),
            weight.as_mut_ptr()
        ));

        let mut weights = vec![0.0f32; direct.animation_weights.len()];
        assert_eq!(
            whale_cloth_desc_animation_weights_copy(handle, weights.as_mut_ptr(), weights.len()),
            direct.animation_weights.len()
        );
        assert_eq!(weights, direct.animation_weights);

        whale_cloth_desc_free(handle);
        assert!(whale_cloth_make_cape(std::ptr::null()).is_null());
        assert_eq!(whale_cloth_desc_rest_count(std::ptr::null()), 0);
    }
}
