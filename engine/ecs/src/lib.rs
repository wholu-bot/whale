//! A safe Rust port of Whale's archetype ECS core.
//!
//! Ported from the C++ sources under `engine/ecs`:
//!   `Ecs.h/.cpp`, `ConcurrentStore.h/.cpp`, `Query.h/.cpp`,
//!   `Observers.h/.cpp`, `CommandBuffer.h/.cpp`.
//!
//! Every module is a direct translation of the old behavior contract:
//! generation-carrying handles, one archetype per sorted composition,
//! fixed-budget chunks, swap-remove with record repair, deferred structural
//! changes with an iteration budget, observer delivery ordering, and the
//! query invalidation/chunk-atomic limiter rules. The implementation differs
//! where the C++ relies on raw bytes: typed columns replace `memcpy`/`memmove`
//! so a component with heap ownership cannot be double-freed.

#![deny(unsafe_code)]
// Keep the C++ constant names (`kInvalidIndex`, ...) so the port can be read
// side by side with the source it replaces.
#![allow(non_upper_case_globals)]

pub mod ffi;

pub mod command;
pub mod manager;
pub mod observer;
pub mod query;
pub mod store;
pub mod types;

pub use command::{Command, CommandBuffer, Kind};
pub use manager::{Archetype, Chunk, Column, EntityManager};
pub use observer::{ObservedOperation, ObserverManager, ObserverNotification};
pub use query::{EntityVisitor, Query};
pub use store::{ConcurrentStore, ReuseStats};
pub use types::{EntityHandle, TypeId};

#[cfg(test)]
mod integration_tests {
    use super::*;
    use std::sync::Arc;
    use std::sync::atomic::{AtomicUsize, Ordering};

    #[derive(Default, Clone, Copy)]
    struct Position(f32);
    #[allow(dead_code)]
    #[derive(Default, Clone, Copy)]
    struct Velocity(f32);
    #[allow(dead_code)]
    #[derive(Default, Clone, Copy)]
    struct Health(u32);

    fn register_all(_manager: &mut EntityManager, _id: u32) {
        // The registry is idempotent: registering a column twice is a no-op,
        // so one closure can serve every archetype a command creates.
        // (The individual components are registered by the tests below.)
    }

    fn register_position(manager: &mut EntityManager, id: u32) {
        manager.register::<Position>(id);
    }
    fn register_all_types(manager: &mut EntityManager, id: u32) {
        manager.register::<Position>(id);
        manager.register::<Velocity>(id);
        manager.register::<Health>(id);
    }

    #[test]
    fn deferred_commands_flush_in_order_and_notify_at_request_time() {
        let mut manager = EntityManager::new();
        let observers = ObserverManager::new();
        let delivered = Arc::new(AtomicUsize::new(0));
        let counter = Arc::clone(&delivered);
        let _ = observers.add_observer(
            types::type_of::<Velocity>(),
            ObservedOperation::AddFragment,
            Arc::new(move |_| {
                counter.fetch_add(1, Ordering::Relaxed);
            }),
        );
        let fragments = [types::type_of::<Position>()];
        let entity = manager.create_entity_with(&fragments, 0, register_position);

        {
            let mut commands = CommandBuffer::new(&mut manager, Some(&observers));
            commands.push_add(entity, types::type_of::<Velocity>());
            commands.push_add(entity, types::type_of::<Velocity>()); // duplicate: queued once
            commands.push_add(entity, types::type_of::<Health>());
            assert_eq!(commands.pending_count(), 2);
            // Only the Velocity push has a registered observer; Health has
            // none. Notifications are delivered at request time, not flush.
            assert_eq!(delivered.load(Ordering::Relaxed), 1);
            let fp = commands.stream_fingerprint();
            assert_eq!(fp.matches(';').count(), 2);
            assert!(commands.flush_with(8, &register_all_types));
            assert_eq!(commands.pending_count(), 0);
            assert_eq!(commands.last_flush_executed(), 2);
        }
        assert!(manager.has_fragment(entity, types::type_of::<Velocity>()));
        assert!(manager.has_fragment(entity, types::type_of::<Health>()));
        assert_eq!(manager.get::<Position>(entity).map(|p| p.0), Some(0.0));
    }

    #[test]
    fn concurrent_handles_and_empty_chunk_reclaim() {
        let mut manager = EntityManager::new();
        manager.enable_concurrent_handles();
        let fragments = [types::type_of::<Position>()];
        let budget = 4 * (size_of::<Position>() as u32 + size_of::<EntityHandle>() as u32);
        let handle = manager.create_entity_with(&fragments, budget, register_position);
        assert_eq!(manager.handle_store_live_count(), 1);
        assert!(manager.destroy_entity(handle));
        assert_eq!(manager.handle_store_live_count(), 0);
        assert_eq!(manager.release_empty_chunks(0), budget as u64);
        assert!(manager.chunk_is_free(0));
        let reused = manager.create_entity_with(&fragments, budget, register_position);
        assert_eq!(reused.index, handle.index);
        assert_ne!(reused.serial, handle.serial);
    }

    #[test]
    fn registration_is_idempotent_across_archetypes() {
        let mut manager = EntityManager::new();
        let fragments = [types::type_of::<Position>()];
        let first = manager.archetype_id_for_with(&fragments, 0, register_position);
        manager.register::<Position>(first);
        manager.register::<Position>(first);
        assert_eq!(manager.archetype(first).types.len(), 1);
        // Registering a type must not silently add it to another composition:
        // this is the distinction between a global registry and the archetype.
        let other = manager.archetype_id_for_with(&[], 0, register_all);
        assert_eq!(manager.archetype(other).types.len(), 0);
    }
}
