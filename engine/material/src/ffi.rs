//! C ABI bridge for the stable material hashing helpers. The C++
//! `MaterialHash.h` inline functions delegate here when
//! `WHALE_MATERIAL_RUST_BRIDGE` is enabled (the define is PUBLIC on
//! `whale_material` because the helpers live in the header). Hashing is
//! pure FNV-1a over caller bytes, so the bridge is a direct pass-through;
//! every entry point is wrapped in `catch_unwind`.

#![allow(unsafe_code)]

use crate::hash::{hash_bool, hash_bytes, hash_f32, hash_u32, hash_u64};
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::slice;

fn byte_slice<'a>(data: *const u8, len: usize) -> Option<&'a [u8]> {
    if len == 0 {
        return Some(&[]);
    }
    if data.is_null() || len > isize::MAX as usize {
        return None;
    }
    // SAFETY: the caller guarantees `len` readable bytes at `data`.
    Some(unsafe { slice::from_raw_parts(data, len) })
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_material_hash_bytes(seed: u64, data: *const u8, len: usize) -> u64 {
    catch_unwind(AssertUnwindSafe(|| {
        byte_slice(data, len).map_or(seed, |bytes| hash_bytes(seed, bytes))
    }))
    .unwrap_or(seed)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_material_hash_u64(seed: u64, value: u64) -> u64 {
    catch_unwind(AssertUnwindSafe(|| hash_u64(seed, value))).unwrap_or(seed)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_material_hash_u32(seed: u64, value: u32) -> u64 {
    catch_unwind(AssertUnwindSafe(|| hash_u32(seed, value))).unwrap_or(seed)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_material_hash_f32(seed: u64, value: f32) -> u64 {
    catch_unwind(AssertUnwindSafe(|| hash_f32(seed, value))).unwrap_or(seed)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_material_hash_string(seed: u64, data: *const u8, len: usize) -> u64 {
    catch_unwind(AssertUnwindSafe(|| {
        byte_slice(data, len).map_or(seed, |bytes| {
            hash_bytes(hash_u64(seed, bytes.len() as u64), bytes)
        })
    }))
    .unwrap_or(seed)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_material_hash_bool(seed: u64, value: bool) -> u64 {
    catch_unwind(AssertUnwindSafe(|| hash_bool(seed, value))).unwrap_or(seed)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hashes_match_the_fnv_walk() {
        // Independent FNV-1a walk written straight from the definition.
        let expected = b"abc".iter().fold(14695981039346656037u64, |hash, byte| {
            (hash ^ u64::from(*byte)).wrapping_mul(1099511628211)
        });
        assert_eq!(
            whale_material_hash_bytes(14695981039346656037, b"abc".as_ptr(), 3),
            expected
        );
        assert_eq!(whale_material_hash_bytes(7, std::ptr::null(), 0), 7);
        assert_eq!(
            whale_material_hash_string(7, b"abc".as_ptr(), 3),
            hash_bytes(hash_u64(7, 3), b"abc")
        );
        assert_eq!(
            whale_material_hash_bool(9, true),
            whale_material_hash_u32(9, 1)
        );
        assert_eq!(
            whale_material_hash_f32(9, 1.5),
            whale_material_hash_u32(9, 1.5f32.to_bits())
        );
    }
}
