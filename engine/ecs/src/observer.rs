//! Observers ported from `engine/ecs/{include,src}/Observers.*`.
//!
//! The C++ version juggles a buffer mutex, a recursive drain mutex and a
//! re-entry depth counter. Here the buffer and observer table share one mutex
//! that is always released before a callback runs; the depth is an atomic, so
//! a callback may safely push another command (which re-enters `notify`) or
//! remove its own observer without tearing down the function while it runs.

use std::sync::Mutex;
use std::sync::atomic::{AtomicU32, Ordering};

use crate::types::{EntityHandle, TypeId, kInvalidType};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ObservedOperation {
    AddFragment = 0,
    RemoveFragment = 1,
    CreateEntity = 2,
    DestroyEntity = 3,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ObserverNotification {
    pub operation: ObservedOperation,
    pub ty: TypeId,
    pub entity: EntityHandle,
}

pub type ObserverCallback = dyn Fn(&ObserverNotification) + Send + Sync + 'static;

pub type CallbackId = u64;

struct ObserverEntry {
    id: CallbackId,
    ty: TypeId,
    operation: ObservedOperation,
    callback: std::sync::Arc<ObserverCallback>,
}

#[derive(Default)]
struct Inner {
    observers: Vec<ObserverEntry>,
    buffer: Vec<ObserverNotification>,
    lock_count: u32,
    next_id: CallbackId,
    delivered: u32,
}

/// Scope that buffers additive notifications and defers removals to the last
/// holder, as in the C++ `ObserverManager::Lock`.
pub struct ObserverLock<'a> {
    manager: &'a ObserverManager,
    released: bool,
}

impl<'a> ObserverLock<'a> {
    #[must_use]
    pub fn new(manager: &'a ObserverManager) -> Self {
        manager
            .inner
            .lock()
            .expect("observer lock poisoned")
            .lock_count += 1;
        Self {
            manager,
            released: false,
        }
    }
}

impl Drop for ObserverLock<'_> {
    fn drop(&mut self) {
        if self.released {
            return;
        }
        self.released = true;
        let last = {
            let mut inner = self.manager.inner.lock().expect("observer lock poisoned");
            inner.lock_count -= 1;
            inner.lock_count == 0
        };
        self.manager.drain(last);
    }
}

/// Inherent alias, mirroring `ObserverManager::Lock` in the C++ header.
pub type Lock<'a> = ObserverLock<'a>;

#[derive(Clone)]
pub struct ObserverManager {
    inner: std::sync::Arc<Mutex<Inner>>,
    depth: std::sync::Arc<AtomicU32>,
}

impl Default for ObserverManager {
    fn default() -> Self {
        Self::new()
    }
}

impl ObserverManager {
    #[must_use]
    pub fn new() -> Self {
        Self {
            inner: std::sync::Arc::new(Mutex::new(Inner {
                next_id: 1,
                ..Inner::default()
            })),
            depth: std::sync::Arc::new(AtomicU32::new(0)),
        }
    }

    #[must_use]
    pub fn add_observer(
        &self,
        ty: TypeId,
        operation: ObservedOperation,
        callback: std::sync::Arc<ObserverCallback>,
    ) -> CallbackId {
        let mut inner = self.inner.lock().expect("observer lock poisoned");
        let id = inner.next_id;
        inner.next_id += 1;
        inner.observers.push(ObserverEntry {
            id,
            ty,
            operation,
            callback,
        });
        id
    }

    pub fn remove_observer(&self, id: CallbackId) {
        let mut inner = self.inner.lock().expect("observer lock poisoned");
        inner.observers.retain(|entry| entry.id != id);
    }

    #[must_use]
    pub fn live_lock_count(&self) -> u32 {
        self.inner
            .lock()
            .expect("observer lock poisoned")
            .lock_count
    }

    #[must_use]
    pub fn pending_count(&self) -> u32 {
        self.inner
            .lock()
            .expect("observer lock poisoned")
            .buffer
            .len() as u32
    }

    #[must_use]
    pub fn delivered_count(&self) -> u32 {
        self.inner.lock().expect("observer lock poisoned").delivered
    }

    pub fn notify(&self, operation: ObservedOperation, types: &[TypeId], entity: EntityHandle) {
        let drain_now = {
            let mut inner = self.inner.lock().expect("observer lock poisoned");
            let entity_wide = matches!(
                operation,
                ObservedOperation::CreateEntity | ObservedOperation::DestroyEntity
            );
            if entity_wide {
                inner.buffer.push(ObserverNotification {
                    operation,
                    ty: kInvalidType,
                    entity,
                });
            } else {
                for ty in types {
                    inner.buffer.push(ObserverNotification {
                        operation,
                        ty: *ty,
                        entity,
                    });
                }
            }
            inner.lock_count == 0 && !inner.buffer.is_empty()
        };
        if drain_now {
            self.drain(true);
        }
    }

    fn deliver_one(&self, notification: &ObserverNotification) {
        let additive = matches!(
            notification.operation,
            ObservedOperation::AddFragment | ObservedOperation::CreateEntity
        );
        let matched: Vec<std::sync::Arc<ObserverCallback>> = {
            let inner = self.inner.lock().expect("observer lock poisoned");
            inner
                .observers
                .iter()
                .filter(|entry| {
                    entry.operation == notification.operation
                        && (!additive || entry.ty == notification.ty)
                })
                .map(|entry| std::sync::Arc::clone(&entry.callback))
                .collect()
        };
        for callback in matched {
            callback(notification);
            let mut inner = self.inner.lock().expect("observer lock poisoned");
            inner.delivered += 1;
        }
    }

    fn drain(&self, deliver_removals: bool) {
        if self.depth.fetch_add(1, Ordering::AcqRel) != 0 {
            self.depth.fetch_sub(1, Ordering::AcqRel);
            return; // a callback re-entered: the outer loop delivers the new entries
        }
        loop {
            let (additive, removals) = {
                let mut inner = self.inner.lock().expect("observer lock poisoned");
                if inner.buffer.is_empty() {
                    break;
                }
                let mut additive = Vec::with_capacity(inner.buffer.len());
                let mut removals = Vec::with_capacity(inner.buffer.len());
                for notification in inner.buffer.drain(..) {
                    let is_additive = matches!(
                        notification.operation,
                        ObservedOperation::AddFragment | ObservedOperation::CreateEntity
                    );
                    if is_additive {
                        additive.push(notification);
                    } else {
                        removals.push(notification);
                    }
                }
                if !deliver_removals {
                    inner.buffer = removals.clone(); // removals wait for the last holder
                }
                (additive, removals)
            };
            for notification in &additive {
                self.deliver_one(notification);
            }
            if !deliver_removals {
                break;
            }
            for notification in &removals {
                self.deliver_one(notification);
            }
        }
        self.depth.fetch_sub(1, Ordering::AcqRel);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::AtomicUsize;

    #[test]
    fn add_is_delivered_before_remove_and_fifo() {
        let manager = ObserverManager::new();
        let order = std::sync::Arc::new(Mutex::new(Vec::new()));
        let operation_order = std::sync::Arc::clone(&order);
        let removal_order = std::sync::Arc::clone(&order);
        let _ = manager.add_observer(
            7,
            ObservedOperation::AddFragment,
            std::sync::Arc::new(move |_| operation_order.lock().unwrap().push("add")),
        );
        let _ = manager.add_observer(
            7,
            ObservedOperation::RemoveFragment,
            std::sync::Arc::new(move |_| removal_order.lock().unwrap().push("remove")),
        );
        {
            let _lock = Lock::new(&manager);
            manager.notify(
                ObservedOperation::RemoveFragment,
                &[7],
                EntityHandle::default(),
            );
            manager.notify(
                ObservedOperation::AddFragment,
                &[7],
                EntityHandle::default(),
            );
            assert_eq!(manager.delivered_count(), 0);
        }
        assert_eq!(*order.lock().unwrap(), vec!["add", "remove"]);
        assert_eq!(manager.delivered_count(), 2);
    }

    #[test]
    fn callback_can_register_and_remove_observers() {
        let manager = ObserverManager::new();
        let count = std::sync::Arc::new(AtomicUsize::new(0));
        let counter = std::sync::Arc::clone(&count);
        let self_id = std::sync::Arc::new(Mutex::new(None));
        let id_slot = std::sync::Arc::clone(&self_id);
        let id = manager.add_observer(
            1,
            ObservedOperation::AddFragment,
            std::sync::Arc::new(move |_| {
                counter.fetch_add(1, Ordering::Relaxed);
                if let Some(id) = *id_slot.lock().unwrap() {
                    // Removal during delivery is safe: the callback is cloned
                    // out before invocation.
                    REMOVE.with(|remove| remove.borrow()(id));
                }
            }),
        );
        *self_id.lock().unwrap() = Some(id);
        let manager_clone = manager.clone();
        REMOVE.with(|slot| {
            *slot.borrow_mut() = Box::new(move |id| manager_clone.remove_observer(id));
        });
        manager.notify(
            ObservedOperation::AddFragment,
            &[1],
            EntityHandle::default(),
        );
        manager.notify(
            ObservedOperation::AddFragment,
            &[1],
            EntityHandle::default(),
        );
        assert_eq!(count.load(Ordering::Relaxed), 1);
    }

    thread_local! {
        static REMOVE: std::cell::RefCell<Box<dyn Fn(CallbackId)>> =
            std::cell::RefCell::new(Box::new(|_| {}));
    }
}
