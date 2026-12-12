//! Entity handle packing, ported from `Entity.h`: 20-bit index +
//! 12-bit generation in 32 bits, all-zero is invalid.

pub type Entity = u32;
pub const K_INVALID_ENTITY: Entity = 0;
pub const K_ENTITY_INDEX_BITS: u32 = 20;
pub const K_ENTITY_INDEX_MASK: u32 = (1 << K_ENTITY_INDEX_BITS) - 1;
pub const K_ENTITY_VERSION_BITS: u32 = 12;
pub const K_ENTITY_VERSION_MASK: u32 = (1 << K_ENTITY_VERSION_BITS) - 1;
pub const K_ENTITY_MAX_INDEX: u32 = K_ENTITY_INDEX_MASK - 1;
pub const K_ENTITY_FIRST_VERSION: u32 = 1;
pub const K_ENTITY_LAST_VERSION: u32 = K_ENTITY_VERSION_MASK - 1;
pub const K_ENTITY_NO_INDEX: u32 = 0xFFFF_FFFF;

pub const fn pack_entity(index: u32, version: u32) -> Entity {
    (version << K_ENTITY_INDEX_BITS) | (index & K_ENTITY_INDEX_MASK)
}
pub const fn entity_index(entity: Entity) -> u32 {
    entity & K_ENTITY_INDEX_MASK
}
pub const fn entity_version(entity: Entity) -> u32 {
    entity >> K_ENTITY_INDEX_BITS & K_ENTITY_VERSION_MASK
}
pub const fn entity_is_null(entity: Entity) -> bool {
    entity == K_INVALID_ENTITY
}
pub const fn next_entity_version(version: u32) -> u32 {
    let mut next = (version + 1) & K_ENTITY_VERSION_MASK;
    if next == 0 || next == K_ENTITY_VERSION_MASK {
        next = K_ENTITY_FIRST_VERSION;
    }
    next
}

/// Serial id sentinel for "entity not in this document" (see
/// `ComponentRegistry.h`); serial 0 is a valid first id.
pub const K_INVALID_SERIAL_ENTITY: u32 = 0xFFFF_FFFF;
