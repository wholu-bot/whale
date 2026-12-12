//! C ABI bridge for the relay tick lifecycle.
//!
//! The C++ `RelayManager`/`Lane`/`Stream` classes stay the default path.
//! This module exposes the Rust manager behind opaque handles for callers
//! that link the opt-in staticlib (`WHALE_RELAY_RUST_BRIDGE`): create a
//! manager, open/close lane ticks, subscribe streams, create/release
//! entities, write components, and read back retained ticks. The
//! process-wide `slot_reuse` diagnostics are deliberately NOT bridged here:
//! that block is duplicated between Relay.h and ConcurrentStore.h so ECS
//! and Relay share one counter set in C++, and splitting it across two
//! staticlibs would break that invariant.
//!
//! Ownership: every `create`/`subscribe`/`create_entity` returns a boxed
//! handle freed by the matching `free_*` function. Handles are only valid
//! until freed; the manager may be freed while stream/entity handles live
//! (they own shared state, mirroring the Rust handles).
//!
//! Every entry point is wrapped in `catch_unwind`: a panic (including a
//! poisoned lock) becomes a null/false/sentinel result instead of
//! unwinding across the C boundary.

#![allow(unsafe_code)]

use crate::{
    ConsumerFrame, EntityHandle, RelayManager, Stream, kInvalidLane, kInvalidSlot, kInvalidTick,
    kMaxLanes,
};
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::ptr;
use std::slice;

type Handle = *mut std::ffi::c_void;

fn manager_ref(handle: *const std::ffi::c_void) -> Option<&'static RelayManager> {
    if handle.is_null() {
        return None;
    }
    // SAFETY: handles are only created by whale_relay_manager_create and
    // freed by whale_relay_free_manager; callers must not use a handle
    // after freeing it.
    Some(unsafe { &*(handle as *const RelayManager) })
}

fn stream_ref(handle: *const std::ffi::c_void) -> Option<&'static Stream> {
    if handle.is_null() {
        return None;
    }
    // SAFETY: handles are only created by whale_relay_subscribe and freed
    // by whale_relay_free_stream.
    Some(unsafe { &*(handle as *const Stream) })
}

fn entity_ref(handle: *const std::ffi::c_void) -> Option<&'static EntityHandle> {
    if handle.is_null() {
        return None;
    }
    // SAFETY: handles are only created by whale_relay_stream_create_entity
    // and freed by whale_relay_free_entity.
    Some(unsafe { &*(handle as *const EntityHandle) })
}

fn frame_ref(handle: *const std::ffi::c_void) -> Option<&'static ConsumerFrame<'static>> {
    if handle.is_null() {
        return None;
    }
    // SAFETY: handles are only created by whale_relay_consumer_frame_create
    // and freed by whale_relay_free_consumer_frame. The frame borrows the
    // manager, so the caller must free frames before the manager.
    Some(unsafe { &*(handle as *const ConsumerFrame<'static>) })
}

fn frame_mut_ref(handle: *mut std::ffi::c_void) -> Option<&'static mut ConsumerFrame<'static>> {
    if handle.is_null() {
        return None;
    }
    // SAFETY: same handle contract as frame_ref.
    Some(unsafe { &mut *(handle as *mut ConsumerFrame<'static>) })
}

fn entity_mut_ref(handle: *mut std::ffi::c_void) -> Option<&'static mut EntityHandle> {
    if handle.is_null() {
        return None;
    }
    // SAFETY: same handle contract as entity_ref; release is not called
    // concurrently with readers on the C++ side.
    Some(unsafe { &mut *(handle as *mut EntityHandle) })
}

// ---- manager / lane lifecycle ----------------------------------------------

#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_manager_create() -> Handle {
    catch_unwind(AssertUnwindSafe(|| {
        Box::into_raw(Box::new(RelayManager::new())) as Handle
    }))
    .unwrap_or(ptr::null_mut())
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_free_manager(handle: *mut std::ffi::c_void) {
    if !handle.is_null() {
        // SAFETY: see manager_ref.
        let drop_manager =
            AssertUnwindSafe(|| drop(unsafe { Box::from_raw(handle as *mut RelayManager) }));
        let _ = catch_unwind(drop_manager);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_lane_count(handle: *const std::ffi::c_void) -> u32 {
    catch_unwind(AssertUnwindSafe(|| {
        manager_ref(handle).map_or(0, RelayManager::lane_count)
    }))
    .unwrap_or(0)
}

fn with_lane<R>(
    handle: *const std::ffi::c_void,
    lane_id: u32,
    fallback: R,
    f: impl FnOnce(&mut crate::Lane) -> R,
) -> R {
    let Some(manager) = manager_ref(handle) else {
        return fallback;
    };
    if lane_id >= kMaxLanes {
        return fallback;
    }
    let mut lane = manager.lane(lane_id);
    if !lane.is_valid() {
        return fallback;
    }
    f(&mut lane)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_lane_begin_tick(
    handle: *const std::ffi::c_void,
    lane_id: u32,
) -> bool {
    catch_unwind(AssertUnwindSafe(|| {
        with_lane(handle, lane_id, false, |lane| {
            lane.begin_tick();
            true
        })
    }))
    .unwrap_or(false)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_lane_end_tick(
    handle: *const std::ffi::c_void,
    lane_id: u32,
    time: f64,
    force: bool,
) -> bool {
    catch_unwind(AssertUnwindSafe(|| {
        with_lane(handle, lane_id, false, |lane| lane.end_tick(time, force))
    }))
    .unwrap_or(false)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_lane_is_open(handle: *const std::ffi::c_void, lane_id: u32) -> bool {
    catch_unwind(AssertUnwindSafe(|| {
        with_lane(handle, lane_id, false, |lane| lane.is_open())
    }))
    .unwrap_or(false)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_lane_open_index(
    handle: *const std::ffi::c_void,
    lane_id: u32,
) -> u32 {
    catch_unwind(AssertUnwindSafe(|| {
        with_lane(handle, lane_id, kInvalidTick, |lane| lane.open_index())
    }))
    .unwrap_or(kInvalidTick)
}

/// Test seam mirroring `Lane::retire_below_for_test`: drops retained ticks
/// below `floor` on the lane's streams immediately, outside the consumer
/// floor machinery that drives retirement at tick close.
#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_lane_retire_below_for_test(
    handle: *const std::ffi::c_void,
    lane_id: u32,
    floor: u32,
) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        with_lane(handle, lane_id, (), |lane| {
            lane.retire_below_for_test(floor)
        });
    }));
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_lane_fused(handle: *const std::ffi::c_void, lane_id: u32) -> bool {
    catch_unwind(AssertUnwindSafe(|| {
        with_lane(handle, lane_id, false, |lane| lane.fused())
    }))
    .unwrap_or(false)
}

// ---- consumer floors ---------------------------------------------------------

/// Adds a consumer pinned at `floor`. Returns the consumer id, or
/// `kInvalidLane` (the same sentinel the Rust `Lane::add_consumer` uses)
/// for an invalid/full lane.
#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_lane_add_consumer(
    handle: *const std::ffi::c_void,
    lane_id: u32,
    floor: u32,
) -> u32 {
    catch_unwind(AssertUnwindSafe(|| {
        with_lane(handle, lane_id, kInvalidLane, |lane| {
            lane.add_consumer(floor)
        })
    }))
    .unwrap_or(kInvalidLane)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_lane_remove_consumer(
    handle: *const std::ffi::c_void,
    lane_id: u32,
    consumer_id: u32,
) -> bool {
    catch_unwind(AssertUnwindSafe(|| {
        with_lane(handle, lane_id, false, |lane| {
            lane.remove_consumer(consumer_id)
        })
    }))
    .unwrap_or(false)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_lane_set_consumer_floor(
    handle: *const std::ffi::c_void,
    lane_id: u32,
    consumer_id: u32,
    floor: u32,
) -> bool {
    catch_unwind(AssertUnwindSafe(|| {
        with_lane(handle, lane_id, false, |lane| {
            lane.set_consumer_floor(consumer_id, floor)
        })
    }))
    .unwrap_or(false)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_lane_oldest_consumer_floor(
    handle: *const std::ffi::c_void,
    lane_id: u32,
) -> u32 {
    catch_unwind(AssertUnwindSafe(|| {
        with_lane(handle, lane_id, 0, |lane| lane.oldest_consumer_floor())
    }))
    .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_lane_consumer_count(
    handle: *const std::ffi::c_void,
    lane_id: u32,
) -> u32 {
    catch_unwind(AssertUnwindSafe(|| {
        with_lane(handle, lane_id, 0, |lane| lane.consumer_count())
    }))
    .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_lane_stream_count(
    handle: *const std::ffi::c_void,
    lane_id: u32,
) -> u32 {
    catch_unwind(AssertUnwindSafe(|| {
        with_lane(handle, lane_id, 0, |lane| lane.stream_count())
    }))
    .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_lane_has_stream(
    handle: *const std::ffi::c_void,
    lane_id: u32,
    stream_id: u64,
) -> bool {
    catch_unwind(AssertUnwindSafe(|| {
        with_lane(handle, lane_id, false, |lane| {
            lane.find_stream(stream_id).is_valid()
        })
    }))
    .unwrap_or(false)
}

// ---- streams / entities ------------------------------------------------------

#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_subscribe(
    handle: *const std::ffi::c_void,
    lane_id: u32,
    stream_id: u64,
) -> Handle {
    catch_unwind(AssertUnwindSafe(|| {
        let Some(manager) = manager_ref(handle) else {
            return ptr::null_mut();
        };
        if lane_id >= kMaxLanes || stream_id == crate::kInvalidStream {
            return ptr::null_mut();
        }
        let stream = manager.subscribe(lane_id, stream_id);
        if stream.is_valid() {
            Box::into_raw(Box::new(stream)) as Handle
        } else {
            ptr::null_mut()
        }
    }))
    .unwrap_or(ptr::null_mut())
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_free_stream(handle: *mut std::ffi::c_void) {
    if !handle.is_null() {
        // SAFETY: see stream_ref.
        let drop_stream =
            AssertUnwindSafe(|| drop(unsafe { Box::from_raw(handle as *mut Stream) }));
        let _ = catch_unwind(drop_stream);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_stream_is_valid(handle: *const std::ffi::c_void) -> bool {
    catch_unwind(AssertUnwindSafe(|| {
        stream_ref(handle).is_some_and(Stream::is_valid)
    }))
    .unwrap_or(false)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_stream_create_entity(handle: *const std::ffi::c_void) -> Handle {
    catch_unwind(AssertUnwindSafe(|| match stream_ref(handle) {
        Some(stream) => Box::into_raw(Box::new(stream.create_entity())) as Handle,
        None => ptr::null_mut(),
    }))
    .unwrap_or(ptr::null_mut())
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_free_entity(handle: *mut std::ffi::c_void) {
    if !handle.is_null() {
        // SAFETY: see entity_ref.
        let drop_entity =
            AssertUnwindSafe(|| drop(unsafe { Box::from_raw(handle as *mut EntityHandle) }));
        let _ = catch_unwind(drop_entity);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_entity_is_valid(handle: *const std::ffi::c_void) -> bool {
    catch_unwind(AssertUnwindSafe(|| {
        entity_ref(handle).is_some_and(EntityHandle::is_valid)
    }))
    .unwrap_or(false)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_entity_slot(handle: *const std::ffi::c_void) -> u32 {
    catch_unwind(AssertUnwindSafe(|| {
        entity_ref(handle).map_or(kInvalidSlot, EntityHandle::slot)
    }))
    .unwrap_or(kInvalidSlot)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_entity_generation(handle: *const std::ffi::c_void) -> u32 {
    catch_unwind(AssertUnwindSafe(|| {
        entity_ref(handle).map_or(0, EntityHandle::generation)
    }))
    .unwrap_or(0)
}

/// Releases the entity. Returns whether it was valid before the release.
#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_entity_release(handle: *mut std::ffi::c_void) -> bool {
    catch_unwind(AssertUnwindSafe(|| match entity_mut_ref(handle) {
        Some(entity) => {
            let was_valid = entity.is_valid();
            entity.release();
            was_valid
        }
        None => false,
    }))
    .unwrap_or(false)
}

fn release_entity_impl(stream: *const std::ffi::c_void, entity: *mut std::ffi::c_void) -> bool {
    let Some(stream) = stream_ref(stream) else {
        return false;
    };
    if entity.is_null() {
        return false;
    }
    // SAFETY: the caller transfers ownership of a create_entity handle;
    // it is consumed here and must not be freed or used afterwards.
    let boxed = unsafe { Box::from_raw(entity as *mut EntityHandle) };
    stream.release_entity(*boxed)
}

/// Releases an entity through its stream, consuming the entity handle
/// (mirrors Rust `Stream::release_entity` taking the handle by value).
/// On success the handle must NOT be passed to `whale_relay_free_entity`;
/// on failure (null/invalid stream) ownership stays with the caller.
#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_stream_release_entity(
    stream: *const std::ffi::c_void,
    entity: *mut std::ffi::c_void,
) -> bool {
    catch_unwind(AssertUnwindSafe(|| release_entity_impl(stream, entity))).unwrap_or(false)
}

fn set_component_impl(
    stream: *const std::ffi::c_void,
    entity: *const std::ffi::c_void,
    ty: u32,
    payload: *const u8,
    len: usize,
) -> bool {
    let (Some(stream), Some(entity)) = (stream_ref(stream), entity_ref(entity)) else {
        return false;
    };
    if payload.is_null() && len > 0 {
        return false;
    }
    if len > isize::MAX as usize {
        return false;
    }
    // SAFETY: the caller guarantees `len` readable bytes at `payload`.
    let bytes: &[u8] = if len == 0 {
        &[]
    } else {
        unsafe { slice::from_raw_parts(payload, len) }
    };
    stream.set_component(entity, ty, bytes)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_stream_set_component(
    stream: *const std::ffi::c_void,
    entity: *const std::ffi::c_void,
    ty: u32,
    payload: *const u8,
    len: usize,
) -> bool {
    catch_unwind(AssertUnwindSafe(|| {
        set_component_impl(stream, entity, ty, payload, len)
    }))
    .unwrap_or(false)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_stream_oldest_retained(handle: *const std::ffi::c_void) -> u32 {
    catch_unwind(AssertUnwindSafe(|| {
        stream_ref(handle).map_or(kInvalidTick, Stream::oldest_retained)
    }))
    .unwrap_or(kInvalidTick)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_stream_newest_retained(handle: *const std::ffi::c_void) -> u32 {
    catch_unwind(AssertUnwindSafe(|| {
        stream_ref(handle).map_or(kInvalidTick, Stream::newest_retained)
    }))
    .unwrap_or(kInvalidTick)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_stream_retained_count(handle: *const std::ffi::c_void) -> u32 {
    catch_unwind(AssertUnwindSafe(|| {
        stream_ref(handle).map_or(0, Stream::retained_count)
    }))
    .unwrap_or(0)
}

/// Copies the newest component payload at or below `index` into `out`
/// (at most `cap` bytes) and stores the full payload size in `*needed`.
/// Returns false when no such component exists in the retained window.
#[allow(clippy::too_many_arguments)]
#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_stream_component_at(
    stream: *const std::ffi::c_void,
    index: u32,
    slot: u32,
    generation: u32,
    ty: u32,
    out: *mut u8,
    cap: usize,
    needed: *mut usize,
) -> bool {
    catch_unwind(AssertUnwindSafe(|| {
        component_at_impl(stream, index, slot, generation, ty, out, cap, needed)
    }))
    .unwrap_or(false)
}

// The C ABI parameter list is the contract; grouping it into a struct for
// one call site would not make the boundary any clearer.
#[allow(clippy::too_many_arguments)]
fn component_at_impl(
    stream: *const std::ffi::c_void,
    index: u32,
    slot: u32,
    generation: u32,
    ty: u32,
    out: *mut u8,
    cap: usize,
    needed: *mut usize,
) -> bool {
    if needed.is_null() {
        return false;
    }
    // SAFETY: the caller passes a valid writable `usize` slot.
    unsafe { *needed = 0 };
    let Some(stream) = stream_ref(stream) else {
        return false;
    };
    let Some(payload) = stream.component_at(index, slot, generation, ty) else {
        return false;
    };
    // SAFETY: `needed` was checked above.
    unsafe { *needed = payload.len() };
    if !out.is_null() && cap > 0 {
        let written = payload.len().min(cap);
        // SAFETY: `out` is writable for `cap` bytes per the contract.
        unsafe { ptr::copy_nonoverlapping(payload.as_ptr(), out, written) };
    }
    true
}

// ---- entity window queries ---------------------------------------------------

#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_stream_entity_present_at(
    handle: *const std::ffi::c_void,
    index: u32,
    slot: u32,
    generation: u32,
) -> bool {
    catch_unwind(AssertUnwindSafe(|| {
        stream_ref(handle).is_some_and(|s| s.entity_present_at(index, slot, generation))
    }))
    .unwrap_or(false)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_stream_entity_created_at(
    handle: *const std::ffi::c_void,
    index: u32,
    slot: u32,
    generation: u32,
) -> bool {
    catch_unwind(AssertUnwindSafe(|| {
        stream_ref(handle).is_some_and(|s| s.entity_created_at(index, slot, generation))
    }))
    .unwrap_or(false)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_stream_entity_released_at(
    handle: *const std::ffi::c_void,
    index: u32,
    slot: u32,
    generation: u32,
) -> bool {
    catch_unwind(AssertUnwindSafe(|| {
        stream_ref(handle).is_some_and(|s| s.entity_released_at(index, slot, generation))
    }))
    .unwrap_or(false)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_stream_entity_version_at(
    handle: *const std::ffi::c_void,
    index: u32,
    slot: u32,
    generation: u32,
) -> u32 {
    catch_unwind(AssertUnwindSafe(|| {
        stream_ref(handle).map_or(0, |s| s.entity_version_at(index, slot, generation))
    }))
    .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_stream_entity_generation_at(
    handle: *const std::ffi::c_void,
    slot: u32,
) -> u32 {
    catch_unwind(AssertUnwindSafe(|| {
        stream_ref(handle).map_or(0, |s| s.entity_generation_at(slot))
    }))
    .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_stream_entity_capacity(handle: *const std::ffi::c_void) -> u32 {
    catch_unwind(AssertUnwindSafe(|| {
        stream_ref(handle).map_or(0, Stream::entity_capacity)
    }))
    .unwrap_or(0)
}

// ---- closed-tick inspection --------------------------------------------------

/// Plain-data view of one component delta inside a closed tick. Mirrors the
/// C++ `ComponentDelta` header fields (the payload itself is copied out
/// separately).
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct WhaleRelayComponentDeltaView {
    pub ty: u32,
    pub slot: u32,
    pub generation: u32,
    pub version: u32,
    pub payload_len: u32,
}

/// Looks up one closed tick by index. On success writes its producer time
/// and delta count through the out-pointers (either may be null to skip).
#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_stream_tick_at(
    handle: *const std::ffi::c_void,
    index: u32,
    out_time: *mut f64,
    out_delta_count: *mut u32,
) -> bool {
    tick_at_impl(handle, index, out_time, out_delta_count)
}

fn tick_at_impl(
    handle: *const std::ffi::c_void,
    index: u32,
    out_time: *mut f64,
    out_delta_count: *mut u32,
) -> bool {
    catch_unwind(AssertUnwindSafe(|| {
        let Some(stream) = stream_ref(handle) else {
            return false;
        };
        let Some(closed) = stream.tick_at(index) else {
            return false;
        };
        // SAFETY: out-pointers are either null (skipped) or writable slots
        // owned by the caller for the duration of the call.
        unsafe {
            if !out_time.is_null() {
                *out_time = closed.tick.time;
            }
            if !out_delta_count.is_null() {
                *out_delta_count = closed.deltas.len() as u32;
            }
        }
        true
    }))
    .unwrap_or(false)
}

/// Copies one delta of a closed tick: metadata into `view` (may be null)
/// and up to `cap` payload bytes into `out`, with the full payload size in
/// `*needed` (may be null). Returns false when the tick or delta is absent.
#[allow(clippy::too_many_arguments)]
#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_stream_tick_delta(
    handle: *const std::ffi::c_void,
    index: u32,
    delta_index: u32,
    view: *mut WhaleRelayComponentDeltaView,
    out: *mut u8,
    cap: usize,
    needed: *mut usize,
) -> bool {
    tick_delta_impl(handle, index, delta_index, view, out, cap, needed)
}

#[allow(clippy::too_many_arguments)]
fn tick_delta_impl(
    handle: *const std::ffi::c_void,
    index: u32,
    delta_index: u32,
    view: *mut WhaleRelayComponentDeltaView,
    out: *mut u8,
    cap: usize,
    needed: *mut usize,
) -> bool {
    catch_unwind(AssertUnwindSafe(|| {
        let Some(stream) = stream_ref(handle) else {
            return false;
        };
        let Some(closed) = stream.tick_at(index) else {
            return false;
        };
        let Some(delta) = closed.deltas.get(delta_index as usize) else {
            return false;
        };
        // SAFETY: out-pointers are either null (skipped) or writable slots
        // owned by the caller for the duration of the call.
        unsafe {
            if !view.is_null() {
                *view = WhaleRelayComponentDeltaView {
                    ty: delta.ty,
                    slot: delta.slot,
                    generation: delta.generation,
                    version: delta.version,
                    payload_len: delta.payload.len() as u32,
                };
            }
            if !needed.is_null() {
                *needed = delta.payload.len();
            }
            if !out.is_null() && cap > 0 {
                let written = delta.payload.len().min(cap);
                ptr::copy_nonoverlapping(delta.payload.as_ptr(), out, written);
            }
        }
        true
    }))
    .unwrap_or(false)
}

// ---- consumer frames -----------------------------------------------------------

/// Creates a consumer frame borrowing the manager. The frame must be
/// freed before the manager.
#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_consumer_frame_create(handle: *const std::ffi::c_void) -> Handle {
    catch_unwind(AssertUnwindSafe(|| {
        match manager_ref(handle) {
            // SAFETY: the boxed manager never moves; the caller contract
            // (free frames before the manager) keeps the borrow valid.
            Some(manager) => {
                let frame: ConsumerFrame<'static> = ConsumerFrame::new(manager);
                Box::into_raw(Box::new(frame)) as Handle
            }
            None => ptr::null_mut(),
        }
    }))
    .unwrap_or(ptr::null_mut())
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_free_consumer_frame(handle: *mut std::ffi::c_void) {
    if !handle.is_null() {
        // SAFETY: see frame_ref.
        let drop_frame = AssertUnwindSafe(|| {
            drop(unsafe { Box::from_raw(handle as *mut ConsumerFrame<'static>) })
        });
        let _ = catch_unwind(drop_frame);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_consumer_frame_subscribe(
    handle: *mut std::ffi::c_void,
    lane_id: u32,
    stream_id: u64,
) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if let Some(frame) = frame_mut_ref(handle) {
            frame.subscribe(lane_id, stream_id);
        }
    }));
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_consumer_frame_reserve(
    handle: *mut std::ffi::c_void,
    lane_id: u32,
    stream_id: u64,
) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if let Some(frame) = frame_mut_ref(handle) {
            frame.reserve(lane_id, stream_id);
        }
    }));
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_consumer_frame_unsubscribe(
    handle: *mut std::ffi::c_void,
    lane_id: u32,
    stream_id: u64,
) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if let Some(frame) = frame_mut_ref(handle) {
            frame.unsubscribe(lane_id, stream_id);
        }
    }));
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_consumer_frame_begin(handle: *mut std::ffi::c_void) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if let Some(frame) = frame_mut_ref(handle) {
            frame.begin_frame();
        }
    }));
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_consumer_frame_end(handle: *mut std::ffi::c_void) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if let Some(frame) = frame_mut_ref(handle) {
            frame.end_frame();
        }
    }));
}

/// Writes the pinned tick for `lane_id` (defaults to time 0 / invalid
/// index when the lane is unknown or nothing is retained yet). Returns
/// false in that case, matching `Tick::is_valid` on the Rust side.
#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_consumer_frame_pinned(
    handle: *const std::ffi::c_void,
    lane_id: u32,
    out_time: *mut f64,
    out_index: *mut u32,
) -> bool {
    pinned_impl(handle, lane_id, out_time, out_index)
}

fn pinned_impl(
    handle: *const std::ffi::c_void,
    lane_id: u32,
    out_time: *mut f64,
    out_index: *mut u32,
) -> bool {
    catch_unwind(AssertUnwindSafe(|| {
        let Some(frame) = frame_ref(handle) else {
            return false;
        };
        let tick = frame.pinned_tick(lane_id);
        // SAFETY: out-pointers are either null (skipped) or writable slots.
        unsafe {
            if !out_time.is_null() {
                *out_time = tick.time;
            }
            if !out_index.is_null() {
                *out_index = tick.index;
            }
        }
        tick.is_valid()
    }))
    .unwrap_or(false)
}

/// Writes the interpolation target (oldest pinned time across lanes).
/// Returns false when no lane has a valid pinned tick.
#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_consumer_frame_target(
    handle: *const std::ffi::c_void,
    out_time: *mut f64,
    out_index: *mut u32,
) -> bool {
    target_impl(handle, out_time, out_index)
}

fn target_impl(handle: *const std::ffi::c_void, out_time: *mut f64, out_index: *mut u32) -> bool {
    catch_unwind(AssertUnwindSafe(|| {
        let Some(frame) = frame_ref(handle) else {
            return false;
        };
        let tick = frame.target();
        // SAFETY: out-pointers are either null (skipped) or writable slots.
        unsafe {
            if !out_time.is_null() {
                *out_time = tick.time;
            }
            if !out_index.is_null() {
                *out_index = tick.index;
            }
        }
        tick.index != kInvalidTick
    }))
    .unwrap_or(false)
}

/// Marks (creating if needed) a stream so it closes the currently open
/// tick even if it was created inside it. Returns a boxed stream handle
/// (free with `whale_relay_free_stream`), or null for an invalid lane.
#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_reserve(
    handle: *const std::ffi::c_void,
    lane_id: u32,
    stream_id: u64,
) -> Handle {
    catch_unwind(AssertUnwindSafe(|| {
        let Some(manager) = manager_ref(handle) else {
            return ptr::null_mut();
        };
        if lane_id >= kMaxLanes || stream_id == crate::kInvalidStream {
            return ptr::null_mut();
        }
        let stream = manager.reserve(lane_id, stream_id);
        if stream.is_valid() {
            Box::into_raw(Box::new(stream)) as Handle
        } else {
            ptr::null_mut()
        }
    }))
    .unwrap_or(ptr::null_mut())
}

/// Entity visitor for `whale_relay_consumer_frame_for_each`: called once
/// per selected entity with (slot, generation, version, pinned tick
/// index). Must not unwind across the boundary.
pub type WhaleRelayEntityVisitor = extern "C" fn(*mut std::ffi::c_void, u32, u32, u32, u32);

/// Visits the entities of one subscription in `window` (0=Valid, 1=Dirty,
/// 2=Created, 3=Deleted) at the frame's pinned tick. Returns how many
/// entities were visited. A null visitor or unknown window returns 0.
#[allow(clippy::too_many_arguments)]
#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_consumer_frame_for_each(
    handle: *mut std::ffi::c_void,
    lane_id: u32,
    stream_id: u64,
    window: u8,
    visitor: Option<WhaleRelayEntityVisitor>,
    ctx: *mut std::ffi::c_void,
) -> u32 {
    catch_unwind(AssertUnwindSafe(|| {
        let (Some(frame), Some(visitor)) = (frame_ref(handle), visitor) else {
            return 0;
        };
        let window = match window {
            0 => crate::EntityWindow::Valid,
            1 => crate::EntityWindow::Dirty,
            2 => crate::EntityWindow::Created,
            3 => crate::EntityWindow::Deleted,
            _ => return 0,
        };
        let visited = std::cell::Cell::new(0u32);
        frame.for_each(
            lane_id,
            stream_id,
            window,
            |slot, generation, version, tick| {
                visitor(ctx, slot, generation, version, tick);
                visited.set(visited.get() + 1);
            },
        );
        visited.get()
    }))
    .unwrap_or(0)
}

/// Raises the stream's retained-floor marker. Like the C++ original this
/// only records the floor; retirement itself is driven by consumer floors
/// at tick close, so retained queries are unaffected by the call alone.
#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_stream_set_retained_floor(
    handle: *const std::ffi::c_void,
    floor: u32,
) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if let Some(stream) = stream_ref(handle) {
            stream.set_retained_floor(floor);
        }
    }));
}

/// Lane id sentinel re-exported for smoke checks (`kInvalidLane`).
#[unsafe(no_mangle)]
pub extern "C" fn whale_relay_invalid_lane() -> u32 {
    kInvalidLane
}

#[cfg(test)]
mod tests {
    use super::*;

    extern "C" fn collect_visited(
        ctx: *mut std::ffi::c_void,
        slot: u32,
        generation: u32,
        version: u32,
        tick: u32,
    ) {
        // SAFETY: ctx points at the Vec owned by the calling test.
        let visited = unsafe { &mut *(ctx as *mut Vec<(u32, u32, u32, u32)>) };
        visited.push((slot, generation, version, tick));
    }

    #[test]
    fn manager_tick_lifecycle_over_the_c_abi() {
        let manager = whale_relay_manager_create();
        assert!(!manager.is_null());
        assert_eq!(whale_relay_lane_count(manager), 0);
        assert!(!whale_relay_lane_begin_tick(manager, 999));
        assert!(!whale_relay_lane_is_open(manager, 999));

        // Subscribe before opening the tick: a stream created inside an
        // open tick does not close that tick (created_in_open), mirroring
        // the Rust/C++ lane semantics.
        let stream = whale_relay_subscribe(manager, 1, 42);
        assert!(!stream.is_null());
        assert!(whale_relay_stream_is_valid(stream));
        assert_eq!(whale_relay_stream_oldest_retained(stream), kInvalidTick);
        assert_eq!(whale_relay_lane_stream_count(manager, 1), 1);
        assert!(whale_relay_lane_has_stream(manager, 1, 42));
        assert!(!whale_relay_lane_has_stream(manager, 1, 43));

        assert!(whale_relay_lane_begin_tick(manager, 1));
        assert_eq!(whale_relay_lane_count(manager), 1);
        assert!(whale_relay_lane_is_open(manager, 1));
        assert_eq!(whale_relay_lane_open_index(manager, 1), 1);
        assert!(!whale_relay_lane_fused(manager, 1));

        let entity = whale_relay_stream_create_entity(stream);
        assert!(!entity.is_null());
        assert!(whale_relay_entity_is_valid(entity));
        assert_eq!(whale_relay_entity_slot(entity), 0);
        assert_eq!(whale_relay_entity_generation(entity), 1);

        let payload = [9u8, 8, 7];
        assert!(whale_relay_stream_set_component(
            stream,
            entity,
            7,
            payload.as_ptr(),
            payload.len()
        ));
        assert!(!whale_relay_stream_set_component(
            stream,
            entity,
            7,
            ptr::null(),
            3
        ));

        let consumer = whale_relay_lane_add_consumer(manager, 1, 2);
        assert_ne!(consumer, kInvalidLane);
        assert_eq!(whale_relay_lane_consumer_count(manager, 1), 1);
        assert_eq!(whale_relay_lane_oldest_consumer_floor(manager, 1), 2);
        assert!(whale_relay_lane_set_consumer_floor(manager, 1, consumer, 1));
        assert_eq!(whale_relay_lane_oldest_consumer_floor(manager, 1), 1);
        assert!(!whale_relay_lane_set_consumer_floor(manager, 1, 9999, 0));

        assert!(whale_relay_lane_end_tick(manager, 1, 1.5, false));
        assert!(!whale_relay_lane_is_open(manager, 1));
        assert_eq!(whale_relay_lane_open_index(manager, 1), kInvalidTick);
        assert_eq!(whale_relay_stream_oldest_retained(stream), 1);
        assert_eq!(whale_relay_stream_newest_retained(stream), 1);
        assert_eq!(whale_relay_stream_retained_count(stream), 1);

        // Marker-only in both implementations: raising the floor alone
        // does not retire anything (consumer floors drive retirement).
        whale_relay_stream_set_retained_floor(stream, 5);
        assert_eq!(whale_relay_stream_retained_count(stream), 1);

        let mut out = [0u8; 8];
        let mut needed = 0usize;
        assert!(whale_relay_stream_component_at(
            stream,
            1,
            0,
            1,
            7,
            out.as_mut_ptr(),
            out.len(),
            &mut needed
        ));
        assert_eq!(needed, 3);
        assert_eq!(&out[..3], &payload);
        assert!(!whale_relay_stream_component_at(
            stream,
            1,
            0,
            1,
            8,
            out.as_mut_ptr(),
            out.len(),
            &mut needed
        ));

        assert!(whale_relay_stream_entity_present_at(stream, 1, 0, 1));
        assert!(whale_relay_stream_entity_created_at(stream, 1, 0, 1));
        assert!(!whale_relay_stream_entity_released_at(stream, 1, 0, 1));
        assert_eq!(whale_relay_stream_entity_version_at(stream, 1, 0, 1), 1);
        assert_eq!(whale_relay_stream_entity_generation_at(stream, 0), 1);
        assert_eq!(whale_relay_stream_entity_capacity(stream), 1);
        assert!(!whale_relay_stream_entity_present_at(stream, 1, 0, 99));

        assert!(whale_relay_entity_release(entity));
        assert!(!whale_relay_entity_is_valid(entity));
        // The port stamps the release with the stream's last open index (1,
        // still recorded on the stream after the tick closed).
        assert!(whale_relay_stream_entity_released_at(stream, 1, 0, 1));
        assert!(!whale_relay_stream_entity_present_at(stream, 1, 0, 1));

        assert!(whale_relay_lane_remove_consumer(manager, 1, consumer));
        assert_eq!(whale_relay_lane_consumer_count(manager, 1), 0);
        assert!(!whale_relay_lane_remove_consumer(manager, 1, consumer));

        let mut tick_time = 0.0f64;
        let mut delta_count = 0u32;
        assert!(whale_relay_stream_tick_at(
            stream,
            1,
            &mut tick_time,
            &mut delta_count
        ));
        assert_eq!(tick_time, 1.5);
        assert_eq!(delta_count, 1);
        assert!(!whale_relay_stream_tick_at(
            stream,
            99,
            &mut tick_time,
            &mut delta_count
        ));

        let mut view = WhaleRelayComponentDeltaView::default();
        let mut delta_payload = [0u8; 8];
        let mut delta_needed = 0usize;
        assert!(whale_relay_stream_tick_delta(
            stream,
            1,
            0,
            &mut view,
            delta_payload.as_mut_ptr(),
            delta_payload.len(),
            &mut delta_needed
        ));
        assert_eq!(view.ty, 7);
        assert_eq!(view.slot, 0);
        assert_eq!(view.generation, 1);
        assert_eq!(view.version, 1);
        assert_eq!(view.payload_len, 3);
        assert_eq!(delta_needed, 3);
        assert_eq!(&delta_payload[..3], &payload);
        assert!(!whale_relay_stream_tick_delta(
            stream,
            1,
            9,
            &mut view,
            delta_payload.as_mut_ptr(),
            delta_payload.len(),
            &mut delta_needed
        ));

        let frame = whale_relay_consumer_frame_create(manager);
        assert!(!frame.is_null());
        whale_relay_consumer_frame_subscribe(frame, 1, 42);
        whale_relay_consumer_frame_begin(frame);
        let (mut pinned_time, mut pinned_index) = (0.0f64, 0u32);
        assert!(whale_relay_consumer_frame_pinned(
            frame,
            1,
            &mut pinned_time,
            &mut pinned_index
        ));
        assert_eq!(pinned_index, 1);
        assert_eq!(pinned_time, 1.5);
        assert!(whale_relay_consumer_frame_target(
            frame,
            &mut pinned_time,
            &mut pinned_index
        ));
        assert_eq!(pinned_index, 1);

        // Entity was created, written and released inside tick 1, so at
        // the pinned tick: Valid=0 (released at 1), Dirty/Created/Deleted=1.
        for (window, expected) in [(0u8, 0u32), (1, 1), (2, 1), (3, 1)] {
            let mut visited: Vec<(u32, u32, u32, u32)> = Vec::new();
            let count = whale_relay_consumer_frame_for_each(
                frame,
                1,
                42,
                window,
                Some(collect_visited),
                (&mut visited as *mut Vec<(u32, u32, u32, u32)>).cast(),
            );
            assert_eq!(count, expected, "window {window}");
            assert_eq!(visited.len() as u32, expected, "window {window}");
            if expected == 1 {
                assert_eq!(visited[0], (0, 1, 1, 1), "window {window}");
            }
        }
        assert_eq!(
            whale_relay_consumer_frame_for_each(
                frame,
                1,
                42,
                99,
                Some(collect_visited),
                ptr::null_mut()
            ),
            0
        );

        assert!(!whale_relay_consumer_frame_pinned(
            frame,
            7,
            &mut pinned_time,
            &mut pinned_index
        ));
        whale_relay_consumer_frame_end(frame);
        whale_relay_consumer_frame_unsubscribe(frame, 1, 42);
        whale_relay_consumer_frame_begin(frame);
        assert!(!whale_relay_consumer_frame_target(
            frame,
            &mut pinned_time,
            &mut pinned_index
        ));
        whale_relay_free_consumer_frame(frame);
        assert_eq!(whale_relay_entity_slot(entity), kInvalidSlot);

        whale_relay_free_entity(entity);
        whale_relay_free_stream(stream);
        whale_relay_free_manager(manager);
    }

    #[test]
    fn reserve_closes_a_stream_created_inside_the_tick() {
        let manager = whale_relay_manager_create();
        assert!(!manager.is_null());
        assert!(whale_relay_lane_begin_tick(manager, 3));

        // Reserved inside the open tick: still closes this tick.
        let stream = whale_relay_reserve(manager, 3, 9);
        assert!(!stream.is_null());
        assert!(whale_relay_stream_is_valid(stream));

        let entity = whale_relay_stream_create_entity(stream);
        assert!(whale_relay_entity_is_valid(entity));
        let payload = [4u8, 5];
        assert!(whale_relay_stream_set_component(
            stream,
            entity,
            3,
            payload.as_ptr(),
            payload.len()
        ));
        assert!(whale_relay_lane_end_tick(manager, 3, 2.5, false));
        assert_eq!(whale_relay_stream_retained_count(stream), 1);
        assert_eq!(whale_relay_stream_newest_retained(stream), 1);

        whale_relay_lane_retire_below_for_test(manager, 3, 2);
        assert_eq!(whale_relay_stream_retained_count(stream), 0);
        assert_eq!(whale_relay_stream_oldest_retained(stream), kInvalidTick);

        whale_relay_free_entity(entity);
        whale_relay_free_stream(stream);
        whale_relay_free_manager(manager);
    }

    #[test]
    fn stream_release_entity_consumes_the_handle() {
        let manager = whale_relay_manager_create();
        assert!(!manager.is_null());
        let stream = whale_relay_subscribe(manager, 0, 5);
        assert!(!stream.is_null());
        assert!(whale_relay_lane_begin_tick(manager, 0));

        let entity = whale_relay_stream_create_entity(stream);
        assert!(whale_relay_entity_is_valid(entity));
        // Consuming release: the handle is gone after this call and must
        // not be freed or used again.
        assert!(whale_relay_stream_release_entity(stream, entity));
        assert!(whale_relay_lane_end_tick(manager, 0, 0.5, false));
        assert!(!whale_relay_stream_entity_present_at(stream, 1, 0, 1));
        assert!(whale_relay_stream_entity_released_at(stream, 1, 0, 1));

        whale_relay_free_stream(stream);
        whale_relay_free_manager(manager);
    }

    #[test]
    fn null_handles_are_safe_defaults() {
        let null = ptr::null();
        assert_eq!(whale_relay_lane_count(null), 0);
        assert!(!whale_relay_lane_begin_tick(null, 0));
        assert!(!whale_relay_lane_end_tick(null, 0, 0.0, false));
        assert!(!whale_relay_lane_is_open(null, 0));
        assert_eq!(whale_relay_lane_open_index(null, 0), kInvalidTick);
        assert!(!whale_relay_lane_fused(null, 0));
        assert!(whale_relay_subscribe(null, 0, 1).is_null());
        assert!(!whale_relay_stream_is_valid(null));
        assert!(whale_relay_stream_create_entity(null).is_null());
        assert!(!whale_relay_entity_is_valid(null));
        assert_eq!(whale_relay_entity_slot(null), kInvalidSlot);
        assert_eq!(whale_relay_entity_generation(null), 0);
        assert!(!whale_relay_entity_release(ptr::null_mut()));
        assert_eq!(whale_relay_stream_oldest_retained(null), kInvalidTick);
        assert_eq!(whale_relay_stream_newest_retained(null), kInvalidTick);
        assert_eq!(whale_relay_stream_retained_count(null), 0);
        let mut needed = 0usize;
        assert!(!whale_relay_stream_component_at(
            null,
            0,
            0,
            0,
            0,
            ptr::null_mut(),
            0,
            &mut needed
        ));
        assert_eq!(whale_relay_lane_add_consumer(null, 0, 0), kInvalidLane);
        assert!(!whale_relay_lane_remove_consumer(null, 0, 0));
        assert!(!whale_relay_lane_set_consumer_floor(null, 0, 0, 0));
        assert_eq!(whale_relay_lane_oldest_consumer_floor(null, 0), 0);
        assert_eq!(whale_relay_lane_consumer_count(null, 0), 0);
        assert!(!whale_relay_stream_entity_present_at(null, 0, 0, 0));
        assert!(!whale_relay_stream_entity_created_at(null, 0, 0, 0));
        assert!(!whale_relay_stream_entity_released_at(null, 0, 0, 0));
        assert_eq!(whale_relay_stream_entity_version_at(null, 0, 0, 0), 0);
        assert_eq!(whale_relay_stream_entity_generation_at(null, 0), 0);
        assert_eq!(whale_relay_stream_entity_capacity(null), 0);
        assert!(!whale_relay_stream_tick_at(
            null,
            0,
            ptr::null_mut(),
            ptr::null_mut()
        ));
        assert!(!whale_relay_stream_tick_delta(
            null,
            0,
            0,
            ptr::null_mut(),
            ptr::null_mut(),
            0,
            ptr::null_mut()
        ));
        assert!(whale_relay_consumer_frame_create(null).is_null());
        whale_relay_consumer_frame_subscribe(ptr::null_mut(), 0, 1);
        whale_relay_consumer_frame_begin(ptr::null_mut());
        whale_relay_consumer_frame_end(ptr::null_mut());
        assert!(!whale_relay_consumer_frame_pinned(
            null,
            0,
            ptr::null_mut(),
            ptr::null_mut()
        ));
        assert!(!whale_relay_consumer_frame_target(
            null,
            ptr::null_mut(),
            ptr::null_mut()
        ));
        whale_relay_free_consumer_frame(ptr::null_mut());
        assert!(whale_relay_reserve(null, 0, 1).is_null());
        assert_eq!(
            whale_relay_consumer_frame_for_each(ptr::null_mut(), 0, 1, 0, None, ptr::null_mut()),
            0
        );
        assert_eq!(whale_relay_lane_stream_count(null, 0), 0);
        assert!(!whale_relay_lane_has_stream(null, 0, 1));
        whale_relay_stream_set_retained_floor(null, 3);
        assert!(!whale_relay_stream_release_entity(null, ptr::null_mut()));
        whale_relay_lane_retire_below_for_test(null, 0, 1);
        assert_eq!(whale_relay_invalid_lane(), kInvalidLane);
        whale_relay_free_manager(ptr::null_mut());
        whale_relay_free_stream(ptr::null_mut());
        whale_relay_free_entity(ptr::null_mut());
    }
}
