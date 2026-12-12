//! C ABI bridge for the terrain page-key hash. The C++ `PageKeyHash`
//! functor in PagedHeightfield.h delegates here when
//! `WHALE_CORE_RUST_BRIDGE` is enabled (the define is PUBLIC on
//! `whale_core` because the functor is header-inline).

#![allow(unsafe_code)]

use crate::{PageKey, page_key_hash};
use std::panic::{AssertUnwindSafe, catch_unwind};

#[unsafe(no_mangle)]
pub extern "C" fn whale_core_page_key_hash(level: u32, x: i32, z: i32) -> u64 {
    catch_unwind(AssertUnwindSafe(|| {
        page_key_hash(&PageKey { level, x, z })
    }))
    .unwrap_or(0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hash_matches_the_cpp_mix() {
        let key = PageKey {
            level: 2,
            x: -3,
            z: 5,
        };
        let mut expected = 2u64.wrapping_mul(0x9E37_79B9_7F4A_7C15);
        expected ^= u64::from((-3i32) as u32).wrapping_mul(0xC2B2_AE3D_27D4_EB4F);
        expected ^= u64::from(5u32).wrapping_mul(0x1656_67B1_9E37_79F9);
        expected ^= expected >> 29;
        assert_eq!(whale_core_page_key_hash(2, -3, 5), expected);
        assert_eq!(page_key_hash(&key), expected);
    }
}
