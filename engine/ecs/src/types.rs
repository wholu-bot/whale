//! Shared vocabulary of the ported ECS. Mirrors `engine/ecs/include/whale/ecs/Ecs.h`.

use std::any::TypeId as RustTypeId;
use std::collections::hash_map::DefaultHasher;
use std::hash::{Hash, Hasher};

/// Stable-within-a-build component id. The C++ side mints ids in registration
/// order; here a component's id follows from its Rust type, so a typo in the
/// type parameter cannot silently land in a different column.
pub type TypeId = u64;

pub const kInvalidType: TypeId = u64::MAX;
pub const kInvalidIndex: u32 = u32::MAX;
pub const kInvalidSlot: u32 = u32::MAX;
pub const kMaxFragmentsPerArchetype: usize = 32;
pub const kDefaultChunkMemory: u32 = 128 * 1024;
pub const kMinEntitiesPerChunk: u32 = 1;
pub const kEntitiesPerPage: u32 = 1024;
pub const kMaxPages: u32 = 1024;

/// An entity handle. A recycled index carries a new serial, so a stale handle
/// can never address the new entity. Same contract as the C++ `EntityHandle`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct EntityHandle {
    pub index: u32,
    pub serial: u32,
}

impl EntityHandle {
    #[must_use]
    pub const fn is_valid(self) -> bool {
        self.index != kInvalidIndex && self.serial != 0
    }
}

/// Component id of `T`. `DefaultHasher` has fixed keys, so the value is stable
/// across runs of one build and never depends on registration order.
#[must_use]
pub fn type_of<T: 'static>() -> TypeId {
    let mut hasher = DefaultHasher::new();
    RustTypeId::of::<T>().hash(&mut hasher);
    hasher.finish()
}
