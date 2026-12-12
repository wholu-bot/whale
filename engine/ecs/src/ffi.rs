//! C ABI bridge for ECS entity handles: validity plus a packed
//! (serial, index) word. `EntityHandle::is_valid` in Ecs.h delegates
//! here when `WHALE_ECS_RUST_BRIDGE` is enabled (PUBLIC define, since
//! the check is header-inline); the pack/unpack helpers are new
//! Whale-native conveniences for transports that carry handles as one
//! word. Every entry point is wrapped in `catch_unwind`.

#![allow(unsafe_code)]

use crate::types::EntityHandle;
use std::panic::{AssertUnwindSafe, catch_unwind};

/// Mirrors `EntityHandle::is_valid`: index must not be the invalid
/// sentinel and serial must be nonzero.
#[unsafe(no_mangle)]
pub extern "C" fn whale_ecs_entity_is_valid(index: u32, serial: u32) -> bool {
    catch_unwind(AssertUnwindSafe(|| {
        EntityHandle { index, serial }.is_valid()
    }))
    .unwrap_or(false)
}

/// Packs (serial, index) into one word: serial in the high half.
#[unsafe(no_mangle)]
pub extern "C" fn whale_ecs_entity_pack(index: u32, serial: u32) -> u64 {
    catch_unwind(AssertUnwindSafe(|| {
        (u64::from(serial) << 32) | u64::from(index)
    }))
    .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_ecs_entity_unpack_index(packed: u64) -> u32 {
    catch_unwind(AssertUnwindSafe(|| packed as u32)).unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_ecs_entity_unpack_serial(packed: u64) -> u32 {
    catch_unwind(AssertUnwindSafe(|| (packed >> 32) as u32)).unwrap_or(0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::kInvalidIndex;

    #[test]
    fn validity_and_packing_round_trip() {
        assert!(whale_ecs_entity_is_valid(3, 7));
        assert!(!whale_ecs_entity_is_valid(kInvalidIndex, 7));
        assert!(!whale_ecs_entity_is_valid(3, 0));

        let packed = whale_ecs_entity_pack(3, 7);
        assert_eq!(packed, (7u64 << 32) | 3);
        assert_eq!(whale_ecs_entity_unpack_index(packed), 3);
        assert_eq!(whale_ecs_entity_unpack_serial(packed), 7);
        assert!(whale_ecs_entity_is_valid(
            whale_ecs_entity_unpack_index(packed),
            whale_ecs_entity_unpack_serial(packed)
        ));
    }
}
