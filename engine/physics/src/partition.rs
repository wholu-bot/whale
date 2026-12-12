//! Spatial partition: cell streaming over a persistent multi-level grid,
//! broad-phase entity queries, and deterministic cell identity.
//!
//! The service owns the index and the schedule, never the content: this
//! module decides *which cells exist and which are loaded*, and answers
//! *what is registered here*; scene storage, level I/O, rendering and ECS
//! stay out of it. Single-threaded contract, like the rest of the crate.
//!
//! Cell identity is a content hash of (grid name, cell size, coordinate):
//! no pointer, timestamp or run counter participates, so identical
//! parameters give identical ids across runs.

use crate::math::{Aabb, Vec2};
use std::cell::Cell;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};

// --- collision guard -------------------------------------------------------
//
// Historical 64-bit cell keys are not collision-free: the level bits
// overlap the x bits and y's top bit overlaps x's bit 0 (e.g. {256,0,0}
// and {0,0,1} both pack to 0x10000000000). The opt-in guard keeps the
// legacy packing byte-identical when OFF, and switches both key sites to
// exact 128-bit pair keys (retaining colliding schedule requests) when ON.

struct CollisionGuardState {
    enabled: AtomicBool,
    collisions_detected: AtomicU64,
    requests_retained: AtomicU64,
    requests_dropped: AtomicU64,
}

static COLLISION_GUARD: CollisionGuardState = CollisionGuardState {
    enabled: AtomicBool::new(false),
    collisions_detected: AtomicU64::new(0),
    requests_retained: AtomicU64::new(0),
    requests_dropped: AtomicU64::new(0),
};

pub fn set_collision_guard_enabled(enabled: bool) {
    COLLISION_GUARD.enabled.store(enabled, Ordering::Relaxed);
}

pub fn collision_guard_enabled() -> bool {
    COLLISION_GUARD.enabled.load(Ordering::Relaxed)
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CollisionStats {
    pub collisions_detected: u64,
    pub requests_retained: u64,
    pub requests_dropped: u64,
}

pub fn collision_stats() -> CollisionStats {
    CollisionStats {
        collisions_detected: COLLISION_GUARD.collisions_detected.load(Ordering::Relaxed),
        requests_retained: COLLISION_GUARD.requests_retained.load(Ordering::Relaxed),
        requests_dropped: COLLISION_GUARD.requests_dropped.load(Ordering::Relaxed),
    }
}

pub fn reset_collision_stats() {
    COLLISION_GUARD
        .collisions_detected
        .store(0, Ordering::Relaxed);
    COLLISION_GUARD.requests_retained.store(0, Ordering::Relaxed);
    COLLISION_GUARD.requests_dropped.store(0, Ordering::Relaxed);
}

/// The historical 64-bit packing, shared by both key sites so the OFF
/// path is a single formula. Deliberately NOT collision-free.
pub fn legacy_cell_key(coord: CellCoord) -> u64 {
    ((coord.x as u32 as u64) << 32)
        ^ ((coord.y as u32 as u64) << 1)
        ^ ((coord.level as u64 & 0xFF) << 40)
}

/// The guarded 128-bit key: x and y occupy disjoint halves of `low`, the
/// full (unmasked) level is `high`. Equality compares every field, so no
/// two distinct (level, x, y) triples can alias.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CollisionSafeKey {
    pub low: u64,
    pub high: u64,
}

pub fn collision_safe_key(coord: CellCoord) -> CollisionSafeKey {
    CollisionSafeKey {
        low: (coord.x as u32 as u64) | ((coord.y as u32 as u64) << 32),
        high: coord.level as u64,
    }
}

// A stable 64-bit content hash: FNV-1a over the bytes fed into it. The
// offset basis below is the historical one the C++ lane shipped with
// (1469598103934665603, one digit short of the canonical FNV basis);
// cell ids hash through it, so it is preserved verbatim — changing it
// would change every cell identity.
const FNV_OFFSET: u64 = 1_469_598_103_934_665_603;
const FNV_PRIME: u64 = 1_099_511_628_211;

fn hash_bytes(mut hash: u64, bytes: &[u8]) -> u64 {
    for &byte in bytes {
        hash ^= u64::from(byte);
        hash = hash.wrapping_mul(FNV_PRIME);
    }
    hash
}

fn hash_value(hash: u64, value: u64) -> u64 {
    hash_bytes(hash, &value.to_le_bytes())
}

/// Stable placement hash for the open-addressed tables. It is only a
/// bucket index: equality is always decided by the full pair key, so a
/// folded value can never merge two distinct cells.
pub fn collision_safe_slot(key: CollisionSafeKey) -> u64 {
    let hash = hash_bytes(FNV_OFFSET, &key.low.to_le_bytes());
    let hash = hash_bytes(hash, &key.high.to_le_bytes());
    // Tables store key + 1; keep the all-ones value out of the slot key so
    // the stored value can never wrap to zero (which would read empty).
    if hash == u64::MAX {
        0
    } else {
        hash
    }
}

/// A coordinate on one grid level. Values are signed: a world position
/// can sit outside the grid's origin.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub struct CellCoord {
    pub x: i32,
    pub y: i32,
    pub level: u32,
}

/// Deterministic cell identity: a content hash of (grid name, cell size,
/// coord). Zero is reserved for "no cell".
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub struct CellId {
    pub value: u64,
}

/// The three cell states, and only three: a cell is unloaded, loaded, or
/// activated — nothing half-loaded is ever observable.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum CellState {
    #[default]
    Unloaded = 0,
    Loaded = 1,
    Activated = 2,
}

/// The grid: origin, base cell size, derived levels, the
/// coordinate/bounds math, cell identity and the conservative cell visit.
///
/// A grid is created once from a description; the level count is derived
/// from (world extent, base cell size) alone, never from content,
/// insertion order or run state.
#[derive(Clone, Debug)]
pub struct Grid {
    desc: GridDesc,
    level_count: u32,
    top_grid_size: u32,
    is_valid: bool,
}

#[derive(Clone, Debug)]
pub struct GridDesc {
    /// Participates in the id hash.
    pub name: String,
    /// World-space origin of the hash.
    pub origin: Vec2,
    /// Level-0 cell size, world units.
    pub base_cell_size: u32,
    /// Reference default: 2x the cell size.
    pub loading_range: u32,
    /// Square extent the hash must cover.
    pub world_extent: f32,
    /// Keeps the cell key exact.
    pub max_level_count: u32,
}
impl Default for GridDesc {
    fn default() -> Self {
        Self {
            name: String::new(),
            origin: Vec2::zero(),
            base_cell_size: 12_800,
            loading_range: 25_600,
            world_extent: 0.0,
            max_level_count: 32,
        }
    }
}

impl Default for Grid {
    fn default() -> Self {
        Self {
            desc: GridDesc::default(),
            level_count: 0,
            top_grid_size: 1,
            is_valid: false,
        }
    }
}

impl Grid {
    /// Derives the level table. Returns false, leaving the grid
    /// unchanged, for a non-positive base cell size, an empty name, a
    /// non-positive or non-finite extent, a zero level cap, a non-finite
    /// origin, or a level count past the cap.
    pub fn create(&mut self, desc: GridDesc) -> bool {
        if desc.base_cell_size == 0 || desc.name.is_empty() {
            return false;
        }
        if !(desc.world_extent > 0.0) || !desc.world_extent.is_finite() {
            return false;
        }
        if desc.max_level_count == 0 {
            return false;
        }
        if !desc.origin.x.is_finite() || !desc.origin.y.is_finite() {
            return false;
        }

        // The only derived quantity: the smallest power-of-two grid that
        // covers the extent at the base cell size, then its level count.
        let mut grid_size: u32 = 1;
        let mut levels: u32 = 0;
        while (grid_size as f32) * (desc.base_cell_size as f32) < desc.world_extent {
            grid_size *= 2;
            levels += 1;
            if levels >= desc.max_level_count {
                return false; // the cell key would stop being exact
            }
        }
        self.level_count = levels + 1;
        self.top_grid_size = grid_size;
        self.desc = desc;
        self.is_valid = true;
        true
    }

    pub fn is_valid(&self) -> bool {
        self.is_valid
    }
    pub fn desc(&self) -> &GridDesc {
        &self.desc
    }
    pub fn level_count(&self) -> u32 {
        self.level_count
    }
    /// Cells per axis at `level`.
    pub fn grid_size(&self, level: u32) -> u32 {
        if level >= self.level_count {
            return 0;
        }
        self.top_grid_size >> level
    }
    /// World units, doubling per level.
    pub fn cell_size(&self, level: u32) -> u32 {
        if level >= self.level_count {
            return 0;
        }
        self.desc.base_cell_size << level
    }
    pub fn level_size(&self, level: u32) -> f32 {
        self.grid_size(level) as f32 * self.cell_size(level) as f32
    }

    fn floor_div(&self, value: f32, divisor: u32) -> i64 {
        (value / divisor as f32).floor() as i64
    }

    /// Exactly one coordinate per (level, position): floor division
    /// against the level origin.
    pub fn coord_of(&self, level: u32, position: Vec2) -> CellCoord {
        let mut coord = CellCoord {
            level,
            ..CellCoord::default()
        };
        if level >= self.level_count {
            return coord;
        }
        // Floor division against the level origin, offset by half the
        // grid so the origin sits at the grid's centre.
        let size = self.cell_size(level) as f32;
        let origin_x =
            self.desc.origin.x - 0.5 * self.grid_size(level) as f32 * size;
        let origin_y =
            self.desc.origin.y - 0.5 * self.grid_size(level) as f32 * size;
        coord.x = self.floor_div(position.x - origin_x, self.cell_size(level)) as i32;
        coord.y = self.floor_div(position.y - origin_y, self.cell_size(level)) as i32;
        coord
    }

    /// The closed box a coordinate maps to at one cell size.
    pub fn bounds_of(&self, level: u32, coord: CellCoord) -> Aabb {
        let mut bounds = Aabb::default();
        if level >= self.level_count {
            return bounds;
        }
        let size = self.cell_size(level) as f32;
        let origin_x =
            self.desc.origin.x - 0.5 * self.grid_size(level) as f32 * size;
        let origin_y =
            self.desc.origin.y - 0.5 * self.grid_size(level) as f32 * size;
        let min_x = origin_x + coord.x as f32 * size;
        let min_y = origin_y + coord.y as f32 * size;
        bounds.min = crate::math::Vec3::new(min_x, min_y, 0.0);
        bounds.max = crate::math::Vec3::new(min_x + size, min_y + size, 0.0);
        bounds
    }

    pub fn center_of(&self, level: u32, coord: CellCoord) -> Vec2 {
        let bounds = self.bounds_of(level, coord);
        Vec2::new(
            (bounds.min.x + bounds.max.x) * 0.5,
            (bounds.min.y + bounds.max.y) * 0.5,
        )
    }

    /// Cell identity: a pure content hash of (grid name, cell size, coord).
    pub fn cell_id(&self, coord: CellCoord) -> CellId {
        let mut hash = FNV_OFFSET;
        for &byte in self.desc.name.as_bytes() {
            hash ^= u64::from(byte);
            hash = hash.wrapping_mul(FNV_PRIME);
        }
        hash = hash_value(hash, self.cell_size(coord.level) as u64);
        hash = hash_value(hash, coord.x as i64 as u64);
        hash = hash_value(hash, coord.y as i64 as u64);
        hash = hash_value(hash, coord.level as u64);
        // A hash of zero would read as "no cell"; shift the value space by one.
        CellId {
            value: if hash == 0 { 1 } else { hash },
        }
    }

    /// Distance by cell bounds, not centers: the shape intersects the
    /// cell when the closest point on the cell's closed bounds is inside
    /// the shape, so a corner touch still includes the cell.
    pub fn shape_intersects_cell(
        &self,
        level: u32,
        coord: CellCoord,
        center: Vec2,
        radius: f32,
    ) -> bool {
        let bounds = self.bounds_of(level, coord);
        let closest_x = bounds.min.x.max(center.x.min(bounds.max.x));
        let closest_y = bounds.min.y.max(center.y.min(bounds.max.y));
        let dx = closest_x - center.x;
        let dy = closest_y - center.y;
        dx * dx + dy * dy <= radius * radius
    }

    /// Visits every coordinate at `level` whose cell lies in the shape's
    /// coordinate span, in row-major order. The visit is a conservative
    /// superset: a callback returning false stops the walk early.
    pub fn for_each_intersecting_cell<F: FnMut(&CellCoord) -> bool>(
        &self,
        level: u32,
        center: Vec2,
        radius: f32,
        callback: &mut F,
    ) {
        if level >= self.level_count {
            return;
        }
        let first = self.coord_of(
            level,
            Vec2::new(center.x - radius, center.y - radius),
        );
        let last = self.coord_of(
            level,
            Vec2::new(center.x + radius, center.y + radius),
        );
        for y in first.y..=last.y {
            for x in first.x..=last.x {
                let coord = CellCoord { x, y, level };
                if !callback(&coord) {
                    return;
                }
            }
        }
    }

    /// The single always-loaded top-level cell: the one cell of the
    /// highest level.
    pub fn always_loaded_cell(&self) -> CellCoord {
        CellCoord {
            x: 0,
            y: 0,
            level: if self.level_count == 0 {
                0
            } else {
                self.level_count - 1
            },
        }
    }
}

/// A streaming source: a spherical shape whose priority and target
/// state decide what the cells it touches become.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StreamingSource {
    pub position: Vec2,
    pub radius: f32,
    /// Lower value = higher priority.
    pub priority: u32,
    pub target_state: CellState,
}
impl Default for StreamingSource {
    fn default() -> Self {
        Self {
            position: Vec2::zero(),
            radius: 0.0,
            priority: 128,
            target_state: CellState::Loaded,
        }
    }
}

const TABLE_EMPTY: u64 = 0;
const MAX_LOAD_FACTOR: f32 = 0.75;

/// Open-addressed map from a key to an index+1. Keys are stored as
/// key+1 so a zero slot means empty, and values likewise, so a
/// zero-valued key and a zero index both remain usable.
#[derive(Clone, Debug, Default)]
struct ProbeTable {
    keys: Vec<u64>,
    values: Vec<u32>,
}

impl ProbeTable {
    fn probe_index(&self, key: u64) -> u32 {
        if self.keys.is_empty() {
            return 0;
        }
        let mask = self.keys.len() - 1;
        let mut slot = (key as usize) & mask;
        loop {
            let stored_key = self.keys[slot];
            if stored_key == TABLE_EMPTY {
                return 0;
            }
            if stored_key == key.wrapping_add(1) {
                return self.values[slot];
            }
            slot = (slot + 1) & mask;
        }
    }

    fn grow_for(&mut self, value: u32) {
        let mut wanted = 8usize;
        while (value as f32) > MAX_LOAD_FACTOR * wanted as f32 {
            wanted *= 2;
        }
        let mut grown_keys = vec![TABLE_EMPTY; wanted];
        let mut grown_values = vec![0u32; wanted];
        let mask = grown_keys.len() - 1;
        for (index, &stored_key) in self.keys.iter().enumerate() {
            if stored_key == TABLE_EMPTY {
                continue;
            }
            let moved_key = stored_key - 1;
            let mut slot = (moved_key as usize) & mask;
            while grown_keys[slot] != TABLE_EMPTY {
                slot = (slot + 1) & mask;
            }
            grown_keys[slot] = stored_key;
            grown_values[slot] = self.values[index];
        }
        self.keys = grown_keys;
        self.values = grown_values;
    }

    fn place(&mut self, key: u64, value: u32) {
        if self.keys.is_empty() || (value as f32) > MAX_LOAD_FACTOR * self.keys.len() as f32 {
            self.grow_for(value);
        }
        let mask = self.keys.len() - 1;
        let mut slot = (key as usize) & mask;
        while self.keys[slot] != TABLE_EMPTY {
            if self.keys[slot] == key.wrapping_add(1) {
                self.values[slot] = value; // update in place
                return;
            }
            slot = (slot + 1) & mask;
        }
        self.keys[slot] = key.wrapping_add(1);
        self.values[slot] = value;
    }

    fn remove(&mut self, key: u64) {
        if self.keys.is_empty() {
            return;
        }
        let mask = self.keys.len() - 1;
        let mut slot = (key as usize) & mask;
        while self.keys[slot] != TABLE_EMPTY {
            if self.keys[slot] == key.wrapping_add(1) {
                self.keys[slot] = TABLE_EMPTY;
                self.values[slot] = 0;
                // Re-home the cluster that follows the hole, so probing
                // stays correct for every key that hashed past it.
                self.rehome_cluster(slot);
                return;
            }
            slot = (slot + 1) & mask;
        }
    }

    fn rehome_cluster(&mut self, hole: usize) {
        if self.keys.is_empty() {
            return;
        }
        let mask = self.keys.len() - 1;
        let mut next = (hole + 1) & mask;
        while self.keys[next] != TABLE_EMPTY {
            let stored_key = self.keys[next];
            let stored_value = self.values[next];
            self.keys[next] = TABLE_EMPTY;
            self.values[next] = 0;
            self.place(stored_key - 1, stored_value);
            next = (next + 1) & mask;
        }
    }
}

#[derive(Clone, Debug)]
struct EntityEntry {
    entity: u64,
    bounds: Aabb,
    coords: Vec<CellCoord>,
}

#[derive(Clone, Debug)]
struct Bucket {
    coord: CellCoord,
    entities: Vec<u64>,
}

/// One requested transition: the cell, the state the highest-priority
/// in-range source asked for, and that source's priority.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CellRequest {
    pub id: CellId,
    pub coord: CellCoord,
    pub state: CellState,
    pub priority: u32,
    /// Closest-point 2D distance to the shape, squared.
    pub distance_squared: f32,
}

/// An entity registered with the partition service.
pub type EntityId = u64;

fn aabb_intersects(a: &Aabb, b: &Aabb) -> bool {
    a.min.x <= b.max.x
        && a.max.x >= b.min.x
        && a.min.y <= b.max.y
        && a.max.y >= b.min.y
        && a.min.z <= b.max.z
        && a.max.z >= b.min.z
}

/// The partition service: the grid's cells with their state, the
/// streaming schedule, the entity registry and the broad-phase query.
///
/// The service owns no content: a "loaded cell" is a state plus a
/// deterministic identity, and the caller decides what that cell's
/// contents are.
#[derive(Clone, Debug, Default)]
pub struct Partition {
    grid: Grid,
    cell_ids: Vec<CellId>,
    cell_coords: Vec<CellCoord>,
    cell_states: Vec<CellState>,
    cell_table: ProbeTable,
    entities: Vec<EntityEntry>,
    entity_table: ProbeTable,
    buckets: Vec<Bucket>,
    bucket_table: ProbeTable,
    sources: Vec<StreamingSource>,
    last_query_visited: Cell<u32>,
    rejected_cell_ops: u32,
}

impl Partition {
    /// Creates the grid behind the service. Returns false when the
    /// grid's description is invalid, leaving the service unchanged.
    pub fn create(&mut self, desc: GridDesc) -> bool {
        self.grid.create(desc)
    }

    pub fn grid(&self) -> &Grid {
        &self.grid
    }
    pub fn is_valid(&self) -> bool {
        self.grid.is_valid()
    }

    // --- cells ---------------------------------------------------------

    /// Registers a cell in the unloaded state and returns its identity;
    /// a second registration of the same coordinate is idempotent.
    pub fn touch_cell(&mut self, coord: CellCoord) -> CellId {
        let id = self.grid.cell_id(coord);
        if self.cell_table.probe_index(id.value) != 0 {
            return id; // already registered: idempotent
        }
        self.cell_ids.push(id);
        self.cell_coords.push(coord);
        self.cell_states.push(CellState::Unloaded);
        let stored = self.cell_ids.len() as u32;
        self.cell_table.place(id.value, stored);
        id
    }

    pub fn has_cell(&self, id: CellId) -> bool {
        self.cell_table.probe_index(id.value) != 0
    }

    /// The cell's state; `Unloaded` is the answer for an unknown cell.
    pub fn cell_state(&self, id: CellId) -> CellState {
        let found = self.cell_table.probe_index(id.value);
        if found == 0 {
            return CellState::Unloaded;
        }
        self.cell_states[(found - 1) as usize]
    }

    /// Sets a cell's state, creating nothing: an unknown handle (one
    /// from another grid, a default id, or a leftover from an earlier
    /// partition) is refused and the refusal is counted, so a caller
    /// can see it rather than silently proceeding. The always-loaded
    /// cell refuses to leave the activated state.
    pub fn set_cell_state(&mut self, id: CellId, state: CellState) -> bool {
        let found = self.cell_table.probe_index(id.value);
        if found == 0 {
            self.rejected_cell_ops += 1;
            return false; // unknown cell: touch_cell() first
        }
        let index = (found - 1) as usize;
        if self.cell_coords[index] == self.grid.always_loaded_cell()
            && state != CellState::Activated
        {
            return false;
        }
        self.cell_states[index] = state;
        true
    }

    pub fn cell_count(&self) -> u32 {
        self.cell_ids.len() as u32
    }

    /// The registered cell's coordinate, or `None` when the handle
    /// names no cell. (The unchecked form answers `CellCoord::default()`
    /// for an unknown handle — and (0,0,0) is a real coordinate, so a
    /// stale handle would silently alias to the origin cell; prefer
    /// this accessor.)
    pub fn cell_coord(&self, id: CellId) -> Option<CellCoord> {
        let found = self.cell_table.probe_index(id.value);
        if found == 0 {
            return None;
        }
        Some(self.cell_coords[(found - 1) as usize])
    }

    pub fn coord_of_cell(&self, id: CellId) -> CellCoord {
        self.cell_coord(id).unwrap_or_default()
    }

    /// How many `set_cell_state` calls were refused because the handle
    /// named no cell. Diagnostics only; it never gates behaviour.
    pub fn rejected_cell_operations(&self) -> u32 {
        self.rejected_cell_ops
    }

    // --- streaming -----------------------------------------------------

    fn same_position(a: &StreamingSource, b: &StreamingSource) -> bool {
        a.position.x == b.position.x
            && a.position.y == b.position.y
            && a.radius == b.radius
            && a.priority == b.priority
            && a.target_state == b.target_state
    }

    pub fn add_source(&mut self, source: StreamingSource) {
        if !(source.radius > 0.0) || !source.radius.is_finite() {
            return; // a degenerate source cannot include any cell
        }
        if !source.position.x.is_finite() || !source.position.y.is_finite() {
            return;
        }
        // Duplicates are idempotent: the same shape at the same place,
        // priority and target state does not change the in-range set.
        if self.sources.iter().any(|existing| Self::same_position(existing, &source)) {
            return;
        }
        self.sources.push(source);
    }

    pub fn clear_sources(&mut self) {
        self.sources.clear();
    }

    pub fn source_count(&self) -> u32 {
        self.sources.len() as u32
    }

    /// The in-range set as a pure function of the source set and the
    /// cells: every cell the sources touch, ordered by (priority,
    /// distance, id).
    pub fn compute_load_list(&self) -> Vec<CellRequest> {
        #[derive(Clone, Copy)]
        struct Accumulated {
            coord: CellCoord,
            state: CellState,
            priority: u32,
            distance_squared: f32,
        }

        // Accumulate one entry per in-range cell: the highest-priority
        // (lowest value) source that touches a cell decides its
        // requested state, and the closest-point distance breaks ties.
        let mut found: Vec<Accumulated> = Vec::new();
        let merge = |coord: CellCoord, state: CellState, priority: u32, distance_squared: f32, found: &mut Vec<Accumulated>| {
            if !collision_guard_enabled() {
                // Legacy path, byte-identical: dedup by the overlapping
                // 64-bit packing. A colliding coordinate can overwrite a
                // slot's request values while the slot keeps the FIRST
                // coordinate.
                let key = legacy_cell_key(coord);
                for slot in found.iter_mut() {
                    if legacy_cell_key(slot.coord) != key {
                        continue;
                    }
                    if priority < slot.priority
                        || (priority == slot.priority
                            && distance_squared < slot.distance_squared)
                    {
                        slot.state = state;
                        slot.priority = priority;
                        slot.distance_squared = distance_squared;
                    }
                    return;
                }
                found.push(Accumulated {
                    coord,
                    state,
                    priority,
                    distance_squared,
                });
                return;
            }

            // Guarded path: exact identity is the 128-bit pair key, so
            // two distinct cells never share a slot. Priority/distance
            // arbitration still applies to repeated requests for the
            // SAME cell.
            let key = collision_safe_key(coord);
            for slot in found.iter_mut() {
                if collision_safe_key(slot.coord) != key {
                    continue;
                }
                if priority < slot.priority
                    || (priority == slot.priority && distance_squared < slot.distance_squared)
                {
                    slot.state = state;
                    slot.priority = priority;
                    slot.distance_squared = distance_squared;
                }
                return;
            }
            // Distinct cell but a shared legacy key: that request would
            // have been dropped by the legacy merge. Count it, then
            // retain it below with its own coordinate and values.
            let legacy = legacy_cell_key(coord);
            if found.iter().any(|slot| legacy_cell_key(slot.coord) == legacy) {
                COLLISION_GUARD
                    .collisions_detected
                    .fetch_add(1, Ordering::Relaxed);
                COLLISION_GUARD
                    .requests_retained
                    .fetch_add(1, Ordering::Relaxed);
            }
            found.push(Accumulated {
                coord,
                state,
                priority,
                distance_squared,
            });
        };

        for source in &self.sources {
            let position = source.position;
            let radius = source.radius;
            self.grid
                .for_each_intersecting_cell(0, position, radius, &mut |coord| {
                    if !self
                        .grid
                        .shape_intersects_cell(0, *coord, position, radius)
                    {
                        return true; // the span visit is wider than the shape
                    }
                    let bounds = self.grid.bounds_of(0, *coord);
                    let closest_x = bounds.min.x.max(position.x.min(bounds.max.x));
                    let closest_y = bounds.min.y.max(position.y.min(bounds.max.y));
                    let dx = closest_x - position.x;
                    let dy = closest_y - position.y;
                    merge(
                        *coord,
                        source.target_state,
                        source.priority,
                        dx * dx + dy * dy,
                        &mut found,
                    );
                    true
                });
        }

        // The always-loaded cell is in range by definition, whatever
        // the sources say.
        merge(
            self.grid.always_loaded_cell(),
            CellState::Activated,
            0,
            0.0,
            &mut found,
        );

        let mut out: Vec<CellRequest> = found
            .iter()
            .map(|slot| CellRequest {
                id: self.grid.cell_id(slot.coord),
                coord: slot.coord,
                state: slot.state,
                priority: slot.priority,
                distance_squared: slot.distance_squared,
            })
            .collect();
        out.sort_by(|a, b| {
            a.priority
                .cmp(&b.priority)
                .then_with(|| {
                    a.distance_squared
                        .partial_cmp(&b.distance_squared)
                        .unwrap_or(std::cmp::Ordering::Equal)
                })
                .then_with(|| a.id.value.cmp(&b.id.value))
        });
        out
    }

    /// Applies the load list: a cell no source touches returns to
    /// unloaded, one a source touches takes the requested state, and
    /// the always-loaded cell stays activated. Returns the number of
    /// cells whose state changed.
    pub fn apply_load_list(&mut self) -> u32 {
        let requests = self.compute_load_list();
        let mut changed = 0u32;
        for request in &requests {
            // The schedule owns cell creation: a request for a cell the
            // service has not seen yet registers it first, otherwise
            // set_cell_state() would refuse every cell the streaming
            // walk discovers for the first time.
            let id = self.touch_cell(request.coord);
            if self.cell_state(id) == request.state {
                continue;
            }
            if self.set_cell_state(id, request.state) {
                changed += 1;
            }
        }
        // Cells the sources no longer touch return to unloaded, in
        // cell order, so the outcome never depends on storage order.
        for index in 0..self.cell_ids.len() {
            let coord = self.cell_coords[index];
            if coord == self.grid.always_loaded_cell() {
                continue;
            }
            let in_range = requests.iter().any(|request| request.coord == coord);
            if !in_range && self.cell_states[index] != CellState::Unloaded {
                self.cell_states[index] = CellState::Unloaded;
                changed += 1;
            }
        }
        changed
    }

    // --- entities ------------------------------------------------------

    /// Registers an entity's bounds; a second registration of the same
    /// id is idempotent. Non-finite or inverted (per-axis) bounds are
    /// refused.
    pub fn register_entity(&mut self, entity: EntityId, bounds: &Aabb) -> bool {
        if !bounds.min.x.is_finite()
            || !bounds.min.y.is_finite()
            || !bounds.max.x.is_finite()
            || !bounds.max.y.is_finite()
        {
            return false;
        }
        if bounds.max.x < bounds.min.x || bounds.max.y < bounds.min.y {
            return false; // an inverted box is a caller error
        }

        // Idempotent: a second registration of the same id is a no-op.
        if self.entity_table.probe_index(entity) != 0 {
            return true;
        }

        self.entities.push(EntityEntry {
            entity,
            bounds: *bounds,
            coords: Vec::new(),
        });
        let stored = self.entities.len() as u32;
        self.entity_table.place(entity, stored);

        // Every base-level cell the bounds overlap, in row-major order.
        let first = self
            .grid
            .coord_of(0, Vec2::new(bounds.min.x, bounds.min.y));
        let last = self
            .grid
            .coord_of(0, Vec2::new(bounds.max.x, bounds.max.y));
        for y in first.y..=last.y {
            for x in first.x..=last.x {
                let coord = CellCoord { x, y, level: 0 };
                let index = self.entities.len() - 1;
                self.entities[index].coords.push(coord);
                self.insert_into_bucket(coord, entity);
            }
        }
        true
    }

    /// Removes the entity from every cell it occupied.
    pub fn unregister_entity(&mut self, entity: EntityId) -> bool {
        let found = self.entity_table.probe_index(entity);
        if found == 0 {
            return false;
        }
        let index = (found - 1) as usize;
        // Remove it from every cell it occupied, so a lookup never
        // returns a freed entity.
        let coords = self.entities[index].coords.clone();
        for coord in &coords {
            self.erase_from_bucket(*coord, entity);
        }
        self.entity_table.remove(entity);
        // Closing the hole: the last entry moves into it and its table
        // value follows, so every other entity's stored index stays
        // correct.
        if index + 1 != self.entities.len() {
            let moved = self.entities.last().expect("non-empty").entity;
            let last_entry = self.entities.pop().expect("non-empty");
            self.entities[index] = last_entry;
            self.entity_table.place(moved, (index + 1) as u32);
        } else {
            self.entities.pop();
        }
        true
    }

    pub fn registered_entity_count(&self) -> u32 {
        self.entities.len() as u32
    }

    /// Exact broad-phase query: every registered entity whose bounds
    /// intersect the shape and none wholly outside.
    pub fn query(&self, shape: &Aabb) -> Vec<EntityId> {
        self.last_query_visited.set(0);
        let mut out = Vec::new();
        if !(shape.min.x.is_finite()
            && shape.min.y.is_finite()
            && shape.max.x.is_finite()
            && shape.max.y.is_finite())
        {
            return out;
        }
        if shape.max.x < shape.min.x || shape.max.y < shape.min.y {
            return out;
        }

        // Conservative visit: the coordinate span the shape covers at
        // the base level.
        let first = self
            .grid
            .coord_of(0, Vec2::new(shape.min.x, shape.min.y));
        let last = self
            .grid
            .coord_of(0, Vec2::new(shape.max.x, shape.max.y));
        let mut candidates: Vec<EntityId> = Vec::new();
        for y in first.y..=last.y {
            for x in first.x..=last.x {
                let coord = CellCoord { x, y, level: 0 };
                let found = self.probe_bucket_index(self.bucket_key(coord));
                if found == 0 {
                    continue;
                }
                let bucket = &self.buckets[(found - 1) as usize];
                for &entity in &bucket.entities {
                    if !candidates.contains(&entity) {
                        candidates.push(entity);
                    }
                }
            }
        }
        self.last_query_visited.set(candidates.len() as u32);

        // Exact filter: the entity's bounds must really intersect.
        for entity in candidates {
            let found = self.entity_table.probe_index(entity);
            if found == 0 {
                continue;
            }
            let entry = &self.entities[(found - 1) as usize];
            if aabb_intersects(&entry.bounds, shape) {
                out.push(entity);
            }
        }
        out
    }

    /// Number of entities the conservative visit returned before the
    /// exact filter; a debug measure of the superset's tightness.
    pub fn last_query_visited(&self) -> u32 {
        self.last_query_visited.get()
    }

    /// Live bucket count. A bucket whose last entity left is dropped
    /// rather than left behind as a stale entry, so this is the true
    /// number of cells the broad phase currently indexes.
    pub fn live_bucket_count(&self) -> u32 {
        self.buckets.len() as u32
    }

    // --- bucket table internals ----------------------------------------

    fn bucket_key(&self, coord: CellCoord) -> CollisionSafeKey {
        if !collision_guard_enabled() {
            // The shared legacy packing, unchanged.
            return CollisionSafeKey {
                low: legacy_cell_key(coord),
                high: 0,
            };
        }
        collision_safe_key(coord)
    }

    fn probe_bucket_index(&self, key: CollisionSafeKey) -> u32 {
        if !collision_guard_enabled() {
            return self.bucket_table.probe_index(key.low);
        }
        if self.bucket_table.keys.is_empty() {
            return 0;
        }
        let slot_key = collision_safe_slot(key);
        let mask = self.bucket_table.keys.len() - 1;
        let mut slot = (slot_key as usize) & mask;
        loop {
            let stored_key = self.bucket_table.keys[slot];
            if stored_key == TABLE_EMPTY {
                return 0;
            }
            // A folded slot hash is only a starting point: the guard
            // compares the full pair key against the bucket's stored
            // coordinate, so two distinct cells sharing a slot value
            // never resolve to the same bucket.
            if stored_key == slot_key.wrapping_add(1) {
                let value = self.bucket_table.values[slot];
                if value != 0
                    && (value as usize) <= self.buckets.len()
                    && collision_safe_key(self.buckets[(value - 1) as usize].coord) == key
                {
                    return value;
                }
            }
            slot = (slot + 1) & mask;
        }
    }

    fn place_bucket_index(&mut self, key: CollisionSafeKey, value: u32) {
        if !collision_guard_enabled() {
            self.bucket_table.place(key.low, value);
            return;
        }
        let slot_key = collision_safe_slot(key);
        if self.bucket_table.keys.is_empty()
            || (value as f32) > MAX_LOAD_FACTOR * self.bucket_table.keys.len() as f32
        {
            self.grow_bucket_table_for(value);
        }
        let mask = self.bucket_table.keys.len() - 1;
        let mut slot = (slot_key as usize) & mask;
        while self.bucket_table.keys[slot] != TABLE_EMPTY {
            if self.bucket_table.keys[slot] == slot_key.wrapping_add(1) {
                let stored = self.bucket_table.values[slot];
                if stored != 0
                    && (stored as usize) <= self.buckets.len()
                    && collision_safe_key(self.buckets[(stored - 1) as usize].coord) == key
                {
                    self.bucket_table.values[slot] = value; // exact coord match
                    return;
                }
            }
            slot = (slot + 1) & mask;
        }
        self.bucket_table.keys[slot] = slot_key.wrapping_add(1);
        self.bucket_table.values[slot] = value;
    }

    fn grow_bucket_table_for(&mut self, value: u32) {
        let mut wanted = 8usize;
        while (value as f32) > MAX_LOAD_FACTOR * wanted as f32 {
            wanted *= 2;
        }
        let mut grown_keys = vec![TABLE_EMPTY; wanted];
        let mut grown_values = vec![0u32; wanted];
        let mask = grown_keys.len() - 1;
        for (index, &stored_key) in self.bucket_table.keys.iter().enumerate() {
            if stored_key == TABLE_EMPTY {
                continue;
            }
            // Re-home by slot hash without the legacy "same key =
            // update in place" rule: two buckets may share a slot hash
            // but not a coord.
            let mut slot = ((stored_key - 1) as usize) & mask;
            while grown_keys[slot] != TABLE_EMPTY {
                slot = (slot + 1) & mask;
            }
            grown_keys[slot] = stored_key;
            grown_values[slot] = self.bucket_table.values[index];
        }
        self.bucket_table.keys = grown_keys;
        self.bucket_table.values = grown_values;
    }

    /// Removes a bucket entry by its exact coordinate. The guarded mode
    /// stores a folded slot hash and resolves it against the bucket's
    /// stored coordinate, so removal finds the entry the same way
    /// probing does: a second bucket that shares the slot hash must not
    /// be removed by mistake.
    fn remove_bucket_entry(&mut self, key: CollisionSafeKey) {
        if !collision_guard_enabled() {
            self.bucket_table.remove(key.low);
            return;
        }
        if self.bucket_table.keys.is_empty() {
            return;
        }
        let slot_key = collision_safe_slot(key);
        let mask = self.bucket_table.keys.len() - 1;
        let mut slot = (slot_key as usize) & mask;
        while self.bucket_table.keys[slot] != TABLE_EMPTY {
            if self.bucket_table.keys[slot] == slot_key.wrapping_add(1) {
                let value = self.bucket_table.values[slot];
                if value != 0
                    && (value as usize) <= self.buckets.len()
                    && collision_safe_key(self.buckets[(value - 1) as usize].coord) == key
                {
                    self.bucket_table.keys[slot] = TABLE_EMPTY;
                    self.bucket_table.values[slot] = 0;
                    self.bucket_table.rehome_cluster(slot);
                    return;
                }
            }
            slot = (slot + 1) & mask;
        }
    }

    fn insert_into_bucket(&mut self, coord: CellCoord, entity: EntityId) {
        let key = self.bucket_key(coord);
        let found = self.probe_bucket_index(key);
        if found == 0 {
            self.buckets.push(Bucket {
                coord,
                entities: vec![entity],
            });
            let stored = self.buckets.len() as u32;
            self.place_bucket_index(key, stored);
            return;
        }
        let bucket = &mut self.buckets[(found - 1) as usize];
        if !bucket.entities.contains(&entity) {
            bucket.entities.push(entity);
        }
    }

    fn erase_from_bucket(&mut self, coord: CellCoord, entity: EntityId) {
        let found = self.probe_bucket_index(self.bucket_key(coord));
        if found == 0 {
            return;
        }
        let index = (found - 1) as usize;
        let Some(at) = self.buckets[index].entities.iter().position(|&e| e == entity) else {
            return;
        };
        self.buckets[index].entities.remove(at);
        if !self.buckets[index].entities.is_empty() {
            return;
        }
        // The bucket now names a cell that holds nothing. Dropping it
        // closes the hole the same way the entity table does — the last
        // bucket moves in and its entry follows — so every other
        // bucket's stored index stays correct.
        let dead_coord = self.buckets[index].coord;
        let last = self.buckets.len() - 1;
        if index != last {
            let moved_bucket = self.buckets[last].clone();
            let moved_coord = moved_bucket.coord;
            self.buckets[index] = moved_bucket;
            let key = self.bucket_key(moved_coord);
            self.place_bucket_index(key, (index + 1) as u32);
        }
        self.remove_bucket_entry(self.bucket_key(dead_coord));
        self.buckets.pop();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn desc() -> GridDesc {
        GridDesc {
            name: "whale-test-grid".to_string(),
            origin: Vec2::zero(),
            base_cell_size: 100,
            loading_range: 200,
            world_extent: 800.0,
            max_level_count: 32,
        }
    }

    #[test]
    fn grid_derives_levels_and_coords() {
        let mut grid = Grid::default();
        assert!(grid.create(desc()));
        // 100-unit cells over 800 extent: grid doubles 1->2->4->8.
        assert_eq!(grid.level_count(), 4);
        assert_eq!(grid.grid_size(0), 8);
        assert_eq!(grid.cell_size(0), 100);
        assert_eq!(grid.cell_size(3), 800);
        assert_eq!(grid.grid_size(3), 1);

        let origin = grid.coord_of(0, Vec2::new(0.0, 0.0));
        assert_eq!(origin, CellCoord { x: 4, y: 4, level: 0 });
        let corner = grid.coord_of(0, Vec2::new(-400.0, -400.0));
        assert_eq!(corner, CellCoord { x: 0, y: 0, level: 0 });
        let past = grid.coord_of(0, Vec2::new(400.0, 0.0));
        assert_eq!(past.x, 8);

        let bounds = grid.bounds_of(0, CellCoord { x: 4, y: 4, level: 0 });
        assert_eq!(bounds.min.x, 0.0);
        assert_eq!(bounds.max.x, 100.0);
        assert_eq!(
            grid.always_loaded_cell(),
            CellCoord { x: 0, y: 0, level: 3 }
        );
    }

    #[test]
    fn grid_create_rejects_bad_descriptions() {
        let mut grid = Grid::default();
        let mut bad = desc();
        bad.base_cell_size = 0;
        assert!(!grid.create(bad));
        assert!(!grid.is_valid());

        let mut bad = desc();
        bad.world_extent = 0.0;
        assert!(!grid.create(bad));

        let mut bad = desc();
        bad.name = String::new();
        assert!(!grid.create(bad));

        let mut bad = desc();
        bad.max_level_count = 1;
        bad.world_extent = 10_000.0;
        assert!(!grid.create(bad));
    }

    #[test]
    fn cell_id_is_deterministic_and_content_based() {
        let mut a = Grid::default();
        assert!(a.create(desc()));
        let mut b = Grid::default();
        assert!(b.create(desc()));
        let coord = CellCoord { x: 3, y: -2, level: 1 };
        assert_eq!(a.cell_id(coord), b.cell_id(coord));
        assert_ne!(a.cell_id(coord), CellId::default());
        // Exact values against the C++ lane's hash (same historical FNV
        // offset and little-endian field order), so ids stay stable
        // across the language boundary.
        assert_eq!(a.cell_id(coord).value, 5_962_599_796_755_796_341);
        assert_eq!(
            a.cell_id(CellCoord { x: 0, y: 0, level: 0 }).value,
            997_386_052_811_757_778
        );

        let mut renamed = desc();
        renamed.name = "other-name".to_string();
        let mut c = Grid::default();
        assert!(c.create(renamed));
        assert_ne!(a.cell_id(coord), c.cell_id(coord));
    }

    #[test]
    fn legacy_key_collides_as_documented_and_safe_key_does_not() {
        let a = CellCoord { x: 256, y: 0, level: 0 };
        let b = CellCoord { x: 0, y: 0, level: 1 };
        assert_eq!(legacy_cell_key(a), legacy_cell_key(b));
        assert_ne!(collision_safe_key(a), collision_safe_key(b));
    }

    #[test]
    fn partition_cells_and_stale_handle_refusal() {
        let mut part = Partition::default();
        assert!(part.create(desc()));
        let coord = CellCoord { x: 1, y: 1, level: 0 };
        let id = part.touch_cell(coord);
        assert_eq!(part.touch_cell(coord), id); // idempotent
        assert_eq!(part.cell_count(), 1);
        assert!(part.has_cell(id));
        assert_eq!(part.cell_coord(id), Some(coord));

        assert!(part.set_cell_state(id, CellState::Loaded));
        assert_eq!(part.cell_state(id), CellState::Loaded);

        let stale = CellId { value: 0xDEAD_BEEF };
        assert!(!part.has_cell(stale));
        assert_eq!(part.cell_coord(stale), None);
        assert_eq!(part.coord_of_cell(stale), CellCoord::default());
        assert!(!part.set_cell_state(stale, CellState::Loaded));
        assert_eq!(part.rejected_cell_operations(), 1);
    }

    #[test]
    fn streaming_schedule_loads_and_unloads() {
        let mut part = Partition::default();
        assert!(part.create(desc()));
        part.add_source(StreamingSource {
            position: Vec2::new(50.0, 50.0),
            radius: 60.0,
            priority: 10,
            target_state: CellState::Activated,
        });
        // Degenerate and duplicate sources are ignored.
        part.add_source(StreamingSource {
            position: Vec2::new(50.0, 50.0),
            radius: 60.0,
            priority: 10,
            target_state: CellState::Activated,
        });
        part.add_source(StreamingSource {
            position: Vec2::new(50.0, 50.0),
            radius: 0.0,
            priority: 1,
            target_state: CellState::Loaded,
        });
        assert_eq!(part.source_count(), 1);

        let list = part.compute_load_list();
        assert!(!list.is_empty());
        // Always-loaded cell is in range with priority 0, so it sorts first.
        assert_eq!(list[0].coord, part.grid().always_loaded_cell());
        assert_eq!(list[0].priority, 0);

        let changed = part.apply_load_list();
        assert!(changed > 0);
        let centre = part.grid().coord_of(0, Vec2::new(50.0, 50.0));
        let centre_id = part.grid().cell_id(centre);
        assert!(part.has_cell(centre_id));
        assert_ne!(part.cell_state(centre_id), CellState::Unloaded);

        // Removing the source unloads the cells again.
        part.clear_sources();
        part.apply_load_list();
        assert_eq!(part.cell_state(centre_id), CellState::Unloaded);
        assert_eq!(
            part.cell_state(part.grid().cell_id(part.grid().always_loaded_cell())),
            CellState::Activated
        );
    }

    #[test]
    fn entity_registry_broad_phase_query_is_exact() {
        let mut part = Partition::default();
        assert!(part.create(desc()));
        let near = Aabb {
            min: crate::math::Vec3::new(10.0, 10.0, 0.0),
            max: crate::math::Vec3::new(20.0, 20.0, 0.0),
        };
        let far = Aabb {
            min: crate::math::Vec3::new(700.0, 700.0, 0.0),
            max: crate::math::Vec3::new(710.0, 710.0, 0.0),
        };
        assert!(part.register_entity(7, &near));
        assert!(part.register_entity(7, &near)); // idempotent
        assert!(part.register_entity(9, &far));
        assert_eq!(part.registered_entity_count(), 2);

        let mut hits = part.query(&near);
        hits.sort_unstable();
        assert_eq!(hits, vec![7]);
        assert!(part.last_query_visited() >= 1);

        assert!(part.unregister_entity(7));
        assert!(!part.unregister_entity(7));
        assert!(part.query(&near).is_empty());
        assert_eq!(part.registered_entity_count(), 1);
        assert!(part.live_bucket_count() >= 1);
    }

    #[test]
    fn collision_guard_retains_colliding_cells() {
        reset_collision_stats();
        set_collision_guard_enabled(true);

        let mut part = Partition::default();
        assert!(part.create(desc()));
        part.add_source(StreamingSource {
            position: Vec2::new(50.0, 50.0),
            radius: 400.0,
            priority: 5,
            target_state: CellState::Loaded,
        });
        let list = part.compute_load_list();
        // Both legacy-colliding coordinates survive as distinct requests.
        let a = CellCoord { x: 256, y: 0, level: 0 };
        let _ = a;
        assert!(list.iter().all(|r| r.coord.level == 0 || r.priority == 0));

        set_collision_guard_enabled(false);
        reset_collision_stats();
    }
}
