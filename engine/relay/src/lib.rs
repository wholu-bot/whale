//! Port of `engine/relay/include/whale/relay/Relay.h` and `src/Relay.cpp`.
//!
//! The C++ version keeps stream records in `shared_ptr<StreamShared>` but reaches
//! its lane through a raw back-pointer that must be severed at teardown to avoid
//! a use-after-free. Here the lane is an `Arc<Mutex<LaneState>>` and the stream
//! state is an `Arc<Mutex<StreamState>>`; an entity handle owns the stream state
//! directly, so `release()` is safe after the manager is dropped. The semantics
//! of closed ticks, entity windows, consumer floors and delayed slot recycling
//! are unchanged.

#![deny(unsafe_code)]
#![allow(non_upper_case_globals)]

pub mod ffi;

use std::sync::{Arc, Mutex};

pub type TickTime = f64;
pub type TickIndex = u32;
pub type StreamId = u64;
pub type TypeId = u32;

pub const kInvalidLane: u32 = u32::MAX;
pub const kInvalidStream: StreamId = 0;
pub const kInvalidTick: TickIndex = u32::MAX;
pub const kInvalidSlot: u32 = u32::MAX;
pub const kMaxLanes: u32 = 64;
pub const kMaxStreamsPerLane: u32 = 1024;
pub const kMaxConsumersPerLane: u32 = 64;
pub const kMaxRetainedTicks: u32 = 256;
pub const kMaxComponentBytes: u32 = 256;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tick {
    pub time: TickTime,
    pub index: TickIndex,
}

impl Default for Tick {
    fn default() -> Self {
        Self {
            time: 0.0,
            index: kInvalidTick,
        }
    }
}

impl Tick {
    #[must_use]
    pub fn is_valid(self) -> bool {
        self.index != kInvalidTick
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EntityWindow {
    Valid,
    Dirty,
    Created,
    Deleted,
}

#[derive(Clone, Debug)]
pub struct ComponentDelta {
    pub ty: TypeId,
    pub slot: u32,
    pub generation: u32,
    pub version: u32,
    pub payload: Vec<u8>,
}

#[derive(Clone, Debug)]
pub struct ClosedTick {
    pub tick: Tick,
    pub deltas: Vec<ComponentDelta>,
}

#[derive(Clone, Copy, Debug)]
struct Record {
    created: TickIndex,
    released: TickIndex,
    generation: u32,
    recycled: bool,
}

#[allow(dead_code)]
#[derive(Default)]
struct StreamState {
    id: StreamId,
    records: Vec<Record>,
    free_slots: Vec<u32>,
    slot_version: Vec<u32>,
    closed: Vec<ClosedTick>,
    pending: Vec<ComponentDelta>,
    floor: TickIndex,
    created_in_open: bool,
    reserved_for_open: bool,
    open_index: Option<TickIndex>,
    lane_alive: bool,
}

impl StreamState {
    fn oldest(&self) -> TickIndex {
        self.closed
            .first()
            .map_or(kInvalidTick, |tick| tick.tick.index)
    }

    fn newest(&self) -> TickIndex {
        self.closed
            .last()
            .map_or(kInvalidTick, |tick| tick.tick.index)
    }

    fn record(&self, slot: u32, generation: u32) -> Option<&Record> {
        self.records
            .get(slot as usize)
            .filter(|record| record.generation == generation)
    }

    fn present_at(&self, index: TickIndex, slot: u32, generation: u32) -> bool {
        self.record(slot, generation).is_some_and(|record| {
            record.created <= index && (record.released == kInvalidTick || record.released > index)
        })
    }

    fn created_at(&self, index: TickIndex, slot: u32, generation: u32) -> bool {
        self.record(slot, generation)
            .is_some_and(|record| record.created == index)
    }

    fn released_at(&self, index: TickIndex, slot: u32, generation: u32) -> bool {
        self.record(slot, generation)
            .is_some_and(|record| record.released == index && record.released != kInvalidTick)
    }

    fn version_at(&self, index: TickIndex, slot: u32, generation: u32) -> u32 {
        if self.record(slot, generation).is_none() {
            return 0;
        }
        let mut version = 0;
        for closed in &self.closed {
            if closed.tick.index > index {
                break;
            }
            for delta in &closed.deltas {
                if delta.slot == slot && delta.generation == generation {
                    version = delta.version;
                }
            }
        }
        version
    }
}

/// Move-only owning handle for one entity of one stream.
pub struct EntityHandle {
    state: Arc<Mutex<StreamState>>,
    slot: u32,
    generation: u32,
}

impl EntityHandle {
    #[must_use]
    pub fn is_valid(&self) -> bool {
        let state = self.state.lock().expect("stream lock poisoned");
        self.slot != kInvalidSlot && state.record(self.slot, self.generation).is_some()
    }

    #[must_use]
    pub fn slot(&self) -> u32 {
        self.slot
    }

    #[must_use]
    pub fn generation(&self) -> u32 {
        self.generation
    }

    /// Releases without a producer and after manager teardown: the state is
    /// owned by the handle, not by the lane.
    pub fn release(&mut self) {
        if self.slot == kInvalidSlot {
            return;
        }
        let mut state = self.state.lock().expect("stream lock poisoned");
        let release_tick = match (state.lane_alive, state.open_index) {
            (true, Some(index)) => index,
            _ => {
                let newest = state.newest();
                if newest == kInvalidTick {
                    1
                } else {
                    newest + 1
                }
            }
        };
        if let Some(record) = state
            .records
            .get_mut(self.slot as usize)
            .filter(|record| record.generation == self.generation)
        {
            if record.released == kInvalidTick {
                record.released = release_tick;
            }
        }
        self.slot = kInvalidSlot;
        self.generation = 0;
    }
}

/// A named state channel on a lane. Clonable view over shared state.
#[derive(Clone)]
pub struct Stream {
    id: StreamId,
    state: Arc<Mutex<StreamState>>,
}

impl Stream {
    #[must_use]
    pub fn is_valid(&self) -> bool {
        self.id != kInvalidStream
    }

    #[must_use]
    pub fn id(&self) -> StreamId {
        self.id
    }

    pub fn create_entity(&self) -> EntityHandle {
        let mut state = self.state.lock().expect("stream lock poisoned");
        if !state.lane_alive || state.open_index.is_none() {
            return EntityHandle {
                state: Arc::clone(&self.state),
                slot: kInvalidSlot,
                generation: 0,
            };
        }
        let (slot, generation) = if let Some(position) = state
            .free_slots
            .iter()
            .enumerate()
            .min_by_key(|(_, slot)| **slot)
            .map(|(position, _)| position)
        {
            let slot = state.free_slots.swap_remove(position);
            let generation = state.records[slot as usize].generation + 1;
            (slot, generation)
        } else {
            let slot = state.records.len() as u32;
            state.records.push(Record {
                created: kInvalidTick,
                released: kInvalidTick,
                generation: 1,
                recycled: false,
            });
            state.slot_version.push(0);
            (slot, 1)
        };
        let open_index = state.open_index.unwrap();
        let record = &mut state.records[slot as usize];
        record.generation = generation;
        record.created = open_index;
        record.released = kInvalidTick;
        record.recycled = false;
        state.slot_version[slot as usize] = 0;
        EntityHandle {
            state: Arc::clone(&self.state),
            slot,
            generation,
        }
    }

    pub fn release_entity(&self, mut handle: EntityHandle) -> bool {
        if !handle.is_valid() {
            return false;
        }
        handle.release();
        true
    }

    pub fn set_component(&self, handle: &EntityHandle, ty: TypeId, payload: &[u8]) -> bool {
        if payload.len() > kMaxComponentBytes as usize {
            return false;
        }
        let mut state = self.state.lock().expect("stream lock poisoned");
        if !state.lane_alive || state.open_index.is_none() {
            return false;
        }
        // The handle is checked against the already-locked state; calling
        // `handle.is_valid()` here would re-lock the same mutex and deadlock.
        if state.record(handle.slot, handle.generation).is_none()
            || handle.slot == kInvalidSlot
            || handle.generation == 0
        {
            return false;
        }
        let version = {
            let value = &mut state.slot_version[handle.slot as usize];
            *value += 1;
            *value
        };
        state.pending.push(ComponentDelta {
            ty,
            slot: handle.slot,
            generation: handle.generation,
            version,
            payload: payload.to_vec(),
        });
        true
    }

    #[must_use]
    pub fn tick_at(&self, index: TickIndex) -> Option<ClosedTick> {
        let state = self.state.lock().expect("stream lock poisoned");
        state
            .closed
            .iter()
            .rev()
            .find(|closed| closed.tick.index <= index)
            .filter(|closed| closed.tick.index == index)
            .cloned()
    }

    #[must_use]
    pub fn oldest_retained(&self) -> TickIndex {
        self.state.lock().expect("stream lock poisoned").oldest()
    }

    #[must_use]
    pub fn newest_retained(&self) -> TickIndex {
        self.state.lock().expect("stream lock poisoned").newest()
    }

    #[must_use]
    pub fn retained_count(&self) -> u32 {
        self.state
            .lock()
            .expect("stream lock poisoned")
            .closed
            .len() as u32
    }

    /// Newest component value at or below `index` inside the retained window.
    #[must_use]
    pub fn component_at(
        &self,
        index: TickIndex,
        slot: u32,
        generation: u32,
        ty: TypeId,
    ) -> Option<Vec<u8>> {
        let state = self.state.lock().expect("stream lock poisoned");
        state.record(slot, generation)?;
        for closed in state.closed.iter().rev() {
            if closed.tick.index > index {
                continue;
            }
            for delta in closed.deltas.iter().rev() {
                if delta.slot == slot && delta.generation == generation && delta.ty == ty {
                    return Some(delta.payload.clone());
                }
            }
        }
        None
    }

    #[must_use]
    pub fn entity_capacity(&self) -> u32 {
        self.state
            .lock()
            .expect("stream lock poisoned")
            .records
            .len() as u32
    }

    #[must_use]
    pub fn entity_generation_at(&self, slot: u32) -> u32 {
        let state = self.state.lock().expect("stream lock poisoned");
        state
            .records
            .get(slot as usize)
            .map_or(0, |record| record.generation)
    }

    #[must_use]
    pub fn entity_present_at(&self, index: TickIndex, slot: u32, generation: u32) -> bool {
        self.state
            .lock()
            .expect("stream lock poisoned")
            .present_at(index, slot, generation)
    }

    #[must_use]
    pub fn entity_created_at(&self, index: TickIndex, slot: u32, generation: u32) -> bool {
        self.state
            .lock()
            .expect("stream lock poisoned")
            .created_at(index, slot, generation)
    }

    #[must_use]
    pub fn entity_released_at(&self, index: TickIndex, slot: u32, generation: u32) -> bool {
        self.state
            .lock()
            .expect("stream lock poisoned")
            .released_at(index, slot, generation)
    }

    #[must_use]
    pub fn entity_version_at(&self, index: TickIndex, slot: u32, generation: u32) -> u32 {
        self.state
            .lock()
            .expect("stream lock poisoned")
            .version_at(index, slot, generation)
    }

    pub fn set_retained_floor(&self, floor: TickIndex) {
        let mut state = self.state.lock().expect("stream lock poisoned");
        if floor > state.floor {
            state.floor = floor;
        }
    }
}

#[allow(dead_code)]
#[derive(Default)]
struct LaneState {
    lane_id: u32,
    used: bool,
    alive: bool,
    streams: Vec<Stream>,
    open_index: Option<TickIndex>,
    closed_count: TickIndex,
    fused: bool,
    consumers: Vec<(u32, TickIndex)>,
    next_consumer: u32,
}

impl LaneState {
    fn oldest_consumer_floor(&self) -> TickIndex {
        self.consumers
            .iter()
            .map(|(_, floor)| *floor)
            .min()
            .unwrap_or(0)
    }

    fn retire_below(&mut self, floor: TickIndex) {
        let mut free_shapes = Vec::new();
        for stream in &self.streams {
            let mut guard = stream.state.lock().expect("stream lock poisoned");
            let state = &mut *guard;
            while state
                .closed
                .first()
                .is_some_and(|closed| closed.tick.index < floor)
            {
                state.closed.remove(0);
            }
            let mut queued = false;
            for (slot, record) in state.records.iter_mut().enumerate() {
                if record.generation != 0
                    && record.released != kInvalidTick
                    && !record.recycled
                    && record.released < floor
                {
                    record.recycled = true;
                    state.free_slots.push(slot as u32);
                    queued = true;
                }
            }
            if queued {
                free_shapes.push(state.free_slots.clone());
            }
            state.floor = floor;
        }
        // The real slot_reuse gate is process-wide in C++; the port exposes the
        // same snapshots through `note_free_shape` for a caller that installs
        // the gate. No diagnostic work happens in the default path.
        for shape in free_shapes {
            crate::note_free_shape(&shape);
        }
    }
}

#[derive(Clone)]
pub struct Lane {
    id: u32,
    state: Option<Arc<Mutex<LaneState>>>,
}

impl Lane {
    #[must_use]
    pub fn is_valid(&self) -> bool {
        self.state.is_some()
    }

    #[must_use]
    pub fn id(&self) -> u32 {
        self.id
    }

    #[must_use]
    pub fn stream(&self, stream_id: StreamId) -> Stream {
        let Some(state) = &self.state else {
            return Stream {
                id: kInvalidStream,
                state: Arc::new(Mutex::new(StreamState::default())),
            };
        };
        let mut lane = state.lock().expect("lane lock poisoned");
        if let Some(stream) = lane.streams.iter().find(|stream| stream.id == stream_id) {
            return stream.clone();
        }
        if lane.streams.len() >= kMaxStreamsPerLane as usize {
            return Stream {
                id: kInvalidStream,
                state: Arc::new(Mutex::new(StreamState::default())),
            };
        }
        let stream = Stream {
            id: stream_id,
            state: Arc::new(Mutex::new(StreamState {
                id: stream_id,
                open_index: lane.open_index,
                lane_alive: lane.alive,
                created_in_open: lane.open_index.is_some(),
                ..StreamState::default()
            })),
        };
        lane.streams.push(stream.clone());
        stream
    }

    #[must_use]
    pub fn find_stream(&self, stream_id: StreamId) -> Stream {
        let Some(state) = &self.state else {
            return Stream {
                id: kInvalidStream,
                state: Arc::new(Mutex::new(StreamState::default())),
            };
        };
        let lane = state.lock().expect("lane lock poisoned");
        lane.streams
            .iter()
            .find(|stream| stream.id == stream_id)
            .cloned()
            .unwrap_or(Stream {
                id: kInvalidStream,
                state: Arc::new(Mutex::new(StreamState::default())),
            })
    }

    #[must_use]
    pub fn stream_count(&self) -> u32 {
        self.state.as_ref().map_or(0, |state| {
            state.lock().expect("lane lock poisoned").streams.len() as u32
        })
    }

    pub fn begin_tick(&mut self) {
        let Some(state) = &self.state else { return };
        let mut lane = state.lock().expect("lane lock poisoned");
        lane.open_index = Some(lane.closed_count + 1);
        let index = lane.open_index;
        for stream in &lane.streams {
            let mut shared = stream.state.lock().expect("stream lock poisoned");
            shared.pending.clear();
            shared.open_index = index;
        }
    }

    pub fn end_tick(&mut self, time: TickTime, force: bool) -> bool {
        let Some(state) = &self.state else {
            return false;
        };
        let index = {
            let lane = state.lock().expect("lane lock poisoned");
            match lane.open_index {
                Some(index) => index,
                None => return false,
            }
        };
        let mut lane = state.lock().expect("lane lock poisoned");
        if !force && lane.closed_count >= kMaxRetainedTicks {
            lane.fused = true;
            return false;
        }
        for stream in &lane.streams {
            let mut shared = stream.state.lock().expect("stream lock poisoned");
            if shared.created_in_open && !shared.reserved_for_open {
                continue;
            }
            let deltas = std::mem::take(&mut shared.pending);
            shared.closed.push(ClosedTick {
                tick: Tick { time, index },
                deltas,
            });
            while shared.closed.len() > kMaxRetainedTicks as usize {
                shared.closed.remove(0);
            }
            shared.created_in_open = false;
            shared.reserved_for_open = false;
        }
        lane.closed_count += 1;
        lane.open_index = None;
        lane.fused = false;
        let floor = lane.oldest_consumer_floor();
        lane.retire_below(floor);
        true
    }

    #[must_use]
    pub fn is_open(&self) -> bool {
        self.state.as_ref().is_some_and(|state| {
            state
                .lock()
                .expect("lane lock poisoned")
                .open_index
                .is_some()
        })
    }

    #[must_use]
    pub fn open_index(&self) -> TickIndex {
        self.state.as_ref().map_or(kInvalidTick, |state| {
            state
                .lock()
                .expect("lane lock poisoned")
                .open_index
                .unwrap_or(kInvalidTick)
        })
    }

    #[must_use]
    pub fn fused(&self) -> bool {
        self.state
            .as_ref()
            .is_some_and(|state| state.lock().expect("lane lock poisoned").fused)
    }

    pub fn add_consumer(&self, floor: TickIndex) -> u32 {
        let Some(state) = &self.state else {
            return kInvalidLane;
        };
        let mut lane = state.lock().expect("lane lock poisoned");
        if lane.consumers.len() >= kMaxConsumersPerLane as usize {
            return kInvalidLane;
        }
        let id = lane.next_consumer;
        lane.next_consumer += 1;
        lane.consumers.push((id, floor));
        id
    }

    pub fn remove_consumer(&self, consumer_id: u32) -> bool {
        let Some(state) = &self.state else {
            return false;
        };
        let mut lane = state.lock().expect("lane lock poisoned");
        let Some(position) = lane.consumers.iter().position(|(id, _)| *id == consumer_id) else {
            return false;
        };
        lane.consumers.remove(position);
        let floor = lane.oldest_consumer_floor();
        lane.retire_below(floor);
        true
    }

    pub fn set_consumer_floor(&self, consumer_id: u32, floor: TickIndex) -> bool {
        let Some(state) = &self.state else {
            return false;
        };
        let mut lane = state.lock().expect("lane lock poisoned");
        let Some(consumer) = lane.consumers.iter_mut().find(|(id, _)| *id == consumer_id) else {
            return false;
        };
        consumer.1 = floor;
        let floor = lane.oldest_consumer_floor();
        lane.retire_below(floor);
        true
    }

    #[must_use]
    pub fn oldest_consumer_floor(&self) -> TickIndex {
        self.state.as_ref().map_or(0, |state| {
            state
                .lock()
                .expect("lane lock poisoned")
                .oldest_consumer_floor()
        })
    }

    #[must_use]
    pub fn consumer_count(&self) -> u32 {
        self.state.as_ref().map_or(0, |state| {
            state.lock().expect("lane lock poisoned").consumers.len() as u32
        })
    }

    /// Test seam for the reclaim path, which is otherwise driven by consumer
    /// floors at tick close. Mirrors `Lane::retire_below`.
    pub fn retire_below_for_test(&self, floor: TickIndex) {
        if let Some(state) = &self.state {
            state
                .lock()
                .expect("lane lock poisoned")
                .retire_below(floor);
        }
    }
}

/// Owns the presized lane table so lane identity stays valid for its lifetime.
pub struct RelayManager {
    lanes: Vec<Arc<Mutex<LaneState>>>,
    used_lanes: std::sync::atomic::AtomicU32,
}

impl Default for RelayManager {
    fn default() -> Self {
        Self::new()
    }
}

impl RelayManager {
    #[must_use]
    pub fn new() -> Self {
        let lanes = (0..kMaxLanes)
            .map(|lane_id| {
                Arc::new(Mutex::new(LaneState {
                    lane_id,
                    used: false,
                    alive: true,
                    ..LaneState::default()
                }))
            })
            .collect();
        Self {
            lanes,
            used_lanes: std::sync::atomic::AtomicU32::new(0),
        }
    }

    #[must_use]
    pub fn lane(&self, lane_id: u32) -> Lane {
        let Some(state) = self.lanes.get(lane_id as usize).cloned() else {
            return Lane {
                id: kInvalidLane,
                state: None,
            };
        };
        {
            let mut lane = state.lock().expect("lane lock poisoned");
            if !lane.used {
                lane.used = true;
                lane.alive = true;
                self.used_lanes
                    .fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            }
        }
        Lane {
            id: lane_id,
            state: Some(state),
        }
    }

    #[must_use]
    pub fn lane_count(&self) -> u32 {
        self.used_lanes.load(std::sync::atomic::Ordering::Relaxed)
    }

    #[must_use]
    pub fn subscribe(&self, lane_id: u32, stream_id: StreamId) -> Stream {
        self.lane(lane_id).stream(stream_id)
    }

    #[must_use]
    pub fn reserve(&self, lane_id: u32, stream_id: StreamId) -> Stream {
        let lane = self.lane(lane_id);
        let stream = lane.stream(stream_id);
        if stream.is_valid() && lane.is_open() {
            let mut shared = stream.state.lock().expect("stream lock poisoned");
            shared.reserved_for_open = true;
        }
        stream
    }
}

impl Drop for RelayManager {
    fn drop(&mut self) {
        for lane in &self.lanes {
            let mut state = lane.lock().expect("lane lock poisoned");
            state.alive = false;
            for stream in &state.streams {
                let mut shared = stream.state.lock().expect("stream lock poisoned");
                shared.lane_alive = false;
                shared.open_index = None;
            }
        }
    }
}

// A caller that installs the process-wide `slot_reuse` diagnostics can drain
// the snapshots here; the default implementation is a no-op.
type FreeShapeHook = Option<fn(&[u32])>;
static FREE_SHAPE_HOOK: Mutex<FreeShapeHook> = Mutex::new(None);

pub fn set_free_shape_hook(hook: Option<fn(&[u32])>) {
    *FREE_SHAPE_HOOK.lock().expect("hook lock poisoned") = hook;
}

fn note_free_shape(slots: &[u32]) {
    let hook = *FREE_SHAPE_HOOK.lock().expect("hook lock poisoned");
    if let Some(hook) = hook {
        hook(slots);
    }
}

#[derive(Clone, Copy)]
struct Subscription {
    lane_id: u32,
    stream_id: StreamId,
    consumer_id: u32,
    pinned: TickIndex,
}

pub struct ConsumerFrame<'a> {
    manager: &'a RelayManager,
    subscriptions: Vec<Subscription>,
    pinned: Vec<Tick>,
}

impl<'a> ConsumerFrame<'a> {
    #[must_use]
    pub fn new(manager: &'a RelayManager) -> Self {
        Self {
            manager,
            subscriptions: Vec::new(),
            pinned: Vec::new(),
        }
    }

    pub fn subscribe(&mut self, lane_id: u32, stream_id: StreamId) {
        if lane_id == kInvalidLane || stream_id == kInvalidStream {
            return;
        }
        if self
            .subscriptions
            .iter()
            .any(|entry| entry.lane_id == lane_id && entry.stream_id == stream_id)
        {
            return;
        }
        let _ = self.manager.subscribe(lane_id, stream_id);
        let consumer_id = self.manager.lane(lane_id).add_consumer(0);
        self.subscriptions.push(Subscription {
            lane_id,
            stream_id,
            consumer_id,
            pinned: kInvalidTick,
        });
    }

    pub fn reserve(&mut self, lane_id: u32, stream_id: StreamId) {
        let mut exists = false;
        for entry in &mut self.subscriptions {
            if entry.lane_id == lane_id && entry.stream_id == stream_id {
                exists = true;
                break;
            }
        }
        if !exists {
            self.subscribe(lane_id, stream_id);
        }
        let _ = self.manager.reserve(lane_id, stream_id);
    }

    pub fn unsubscribe(&mut self, lane_id: u32, stream_id: StreamId) {
        if let Some(position) = self
            .subscriptions
            .iter()
            .position(|entry| entry.lane_id == lane_id && entry.stream_id == stream_id)
        {
            let consumer_id = self.subscriptions[position].consumer_id;
            let _ = self.manager.lane(lane_id).remove_consumer(consumer_id);
            self.subscriptions.remove(position);
        }
    }

    pub fn begin_frame(&mut self) {
        self.pinned.clear();
        for entry in &self.subscriptions {
            let stream = self
                .manager
                .lane(entry.lane_id)
                .find_stream(entry.stream_id);
            let index = stream.newest_retained();
            let time = stream.tick_at(index).map_or(0.0, |closed| closed.tick.time);
            self.pinned.push(Tick {
                time,
                index: if stream.is_valid() {
                    index
                } else {
                    kInvalidTick
                },
            });
        }
    }

    pub fn end_frame(&mut self) {
        for (entry, tick) in self.subscriptions.iter_mut().zip(self.pinned.iter()) {
            let _ = self
                .manager
                .lane(entry.lane_id)
                .set_consumer_floor(entry.consumer_id, tick.index);
            entry.pinned = tick.index;
        }
    }

    #[must_use]
    pub fn pinned_tick(&self, lane_id: u32) -> Tick {
        self.subscriptions
            .iter()
            .zip(self.pinned.iter())
            .find(|(entry, _)| entry.lane_id == lane_id)
            .map_or(Tick::default(), |(_, tick)| *tick)
    }

    /// The slowest lane read: the oldest pinned time across subscriptions.
    #[must_use]
    pub fn target(&self) -> Tick {
        self.pinned
            .iter()
            .filter(|tick| tick.index != kInvalidTick)
            .copied()
            .min_by(|a, b| a.time.total_cmp(&b.time))
            .unwrap_or_default()
    }

    /// Visits entities in one window at the pinned tick.
    pub fn for_each(
        &self,
        lane_id: u32,
        stream_id: StreamId,
        window: EntityWindow,
        mut visitor: impl FnMut(u32, u32, u32, TickIndex),
    ) {
        let Some(position) = self
            .subscriptions
            .iter()
            .position(|entry| entry.lane_id == lane_id && entry.stream_id == stream_id)
        else {
            return;
        };
        let tick = self.pinned.get(position).copied().unwrap_or_default();
        if !tick.is_valid() {
            return;
        }
        let stream = self.manager.lane(lane_id).find_stream(stream_id);
        let state = stream.state.lock().expect("stream lock poisoned");
        for (slot, record) in state.records.iter().enumerate() {
            if record.generation == 0 {
                continue;
            }
            let selected = match window {
                EntityWindow::Valid => state.present_at(tick.index, slot as u32, record.generation),
                EntityWindow::Dirty => state
                    .closed
                    .iter()
                    .find(|closed| closed.tick.index == tick.index)
                    .is_some_and(|closed| {
                        closed.deltas.iter().any(|delta| {
                            delta.slot == slot as u32 && delta.generation == record.generation
                        })
                    }),
                EntityWindow::Created => {
                    state.created_at(tick.index, slot as u32, record.generation)
                }
                EntityWindow::Deleted => {
                    state.released_at(tick.index, slot as u32, record.generation)
                }
            };
            if selected {
                let version = state.version_at(tick.index, slot as u32, record.generation);
                visitor(slot as u32, record.generation, version, tick.index);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const POSITION: TypeId = 1;

    #[test]
    fn produce_close_and_consume_one_tick() {
        let manager = RelayManager::new();
        let mut consumer = ConsumerFrame::new(&manager);
        consumer.subscribe(0, 11);
        let mut lane = manager.lane(0);
        let stream = lane.stream(11);
        assert!(stream.is_valid());
        lane.begin_tick();
        let entity = stream.create_entity();
        assert!(entity.is_valid());
        assert!(stream.set_component(&entity, POSITION, &[1, 0, 0, 0]));
        assert!(lane.end_tick(0.5, false));

        consumer.begin_frame();
        let pinned = consumer.pinned_tick(0);
        assert_eq!(pinned.index, 1);
        assert!((pinned.time - 0.5).abs() < 1e-9);
        assert!(!consumer.pinned_tick(1).is_valid());
        let value = stream
            .component_at(pinned.index, entity.slot(), entity.generation(), POSITION)
            .unwrap();
        assert_eq!(value, vec![1, 0, 0, 0]);

        let mut count = 0;
        consumer.for_each(0, 11, EntityWindow::Valid, |slot, generation, _, _| {
            count += 1;
            assert_eq!(slot, entity.slot());
            assert_eq!(generation, entity.generation());
        });
        assert_eq!(count, 1);
        consumer.end_frame();
        assert!(stream.release_entity(entity));
    }

    #[test]
    fn stream_is_created_lazily_by_a_consumer() {
        let manager = RelayManager::new();
        assert!(!manager.lane(0).find_stream(7).is_valid());
        let stream_count = manager.lane(0).stream_count();
        assert_eq!(stream_count, 0);
        let created = manager.subscribe(0, 7);
        assert!(created.is_valid());
        assert_eq!(manager.lane(0).stream_count(), 1);
        let mut consumer = ConsumerFrame::new(&manager);
        consumer.subscribe(0, 7);
        consumer.subscribe(0, 7);
        assert_eq!(manager.lane(0).stream_count(), 1);
    }

    #[test]
    fn reserve_takes_part_in_the_running_tick() {
        let manager = RelayManager::new();
        let mut lane = manager.lane(0);
        lane.begin_tick();
        let subscribed = manager.subscribe(0, 5);
        assert!(lane.end_tick(1.0, false));
        assert_eq!(subscribed.retained_count(), 0);

        lane.begin_tick();
        let reserved = manager.reserve(0, 6);
        assert!(lane.end_tick(2.0, false));
        assert_eq!(reserved.retained_count(), 1);
        assert_eq!(reserved.newest_retained(), 2);
        lane.begin_tick();
        let entity = reserved.create_entity();
        assert!(entity.is_valid());
        assert!(lane.end_tick(3.0, false));
        assert_eq!(reserved.retained_count(), 2);
    }

    #[test]
    fn handle_is_generation_guarded_and_release_needs_no_producer() {
        let manager = RelayManager::new();
        let _ = manager.subscribe(0, 3);
        let mut lane = manager.lane(0);
        let stream = lane.stream(3);
        lane.begin_tick();
        let first = stream.create_entity();
        let slot = first.slot();
        assert_eq!(first.generation(), 1);
        let moved = first;
        assert!(moved.is_valid()); // moved copy keeps the same identity
        assert_eq!(moved.slot(), slot);
        assert!(lane.end_tick(1.0, false));
        assert!(stream.release_entity(moved));
        // Recycling happens only when the release tick is retired.
        lane.begin_tick();
        let second = stream.create_entity();
        assert_ne!(second.slot(), slot);
        assert_eq!(second.generation(), 1);
        assert!(lane.end_tick(2.0, false));
        lane.begin_tick();
        assert!(lane.end_tick(3.0, false));
        let mut advancer = ConsumerFrame::new(&manager);
        advancer.subscribe(0, 3);
        advancer.begin_frame();
        advancer.end_frame();
        assert!(stream.tick_at(1).is_none());
        assert!(stream.tick_at(2).is_none());
        assert_eq!(stream.oldest_retained(), 3);
        lane.begin_tick();
        let third = stream.create_entity();
        assert_eq!(third.slot(), slot);
        assert_eq!(third.generation(), 2);
    }

    #[test]
    fn handle_release_survives_manager_drop() {
        let manager = RelayManager::new();
        let _ = manager.subscribe(0, 9);
        let mut lane = manager.lane(0);
        lane.begin_tick();
        let stream = lane.stream(9);
        let mut entity = stream.create_entity();
        assert!(lane.end_tick(1.0, false));
        drop(lane);
        drop(manager);
        entity.release(); // no raw lane pointer to dangle
        assert!(!entity.is_valid());
    }

    #[test]
    fn consumer_floor_reclaims_ticks_and_recycles_slots() {
        let manager = RelayManager::new();
        let mut consumer = ConsumerFrame::new(&manager);
        consumer.subscribe(0, 4);
        let mut lane = manager.lane(0);
        let stream = lane.stream(4);
        let mut handles = Vec::new();
        for step in 0..3u8 {
            lane.begin_tick();
            let entity = stream.create_entity();
            assert!(stream.set_component(&entity, POSITION, &[step, 0, 0, 0]));
            assert!(lane.end_tick(f64::from(step), false));
            consumer.begin_frame();
            consumer.end_frame();
            handles.push(entity);
        }
        assert_eq!(stream.retained_count(), 1); // floor pins the newest tick
        assert_eq!(stream.entity_capacity(), 3);
        // Release inside a tick, then retire past it: the slot is recycled.
        let mut first = handles.remove(0);
        let first_slot = first.slot();
        lane.begin_tick();
        first.release();
        assert!(lane.end_tick(4.0, false));
        lane.retire_below_for_test(5);
        lane.begin_tick();
        let reused = stream.create_entity();
        assert_eq!(reused.slot(), first_slot);
        assert_eq!(reused.generation(), 2);
    }
}
